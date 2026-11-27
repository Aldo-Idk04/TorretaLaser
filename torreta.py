"""
Torreta láser · PASO 3: programa principal (cámara + ESP32)

Une los dos pasos anteriores:
  - deteccion_persona.py  detecta el torso, con umbral de confianza y filtro
                          de persistencia temporal.
  - enlace_esp32.py       conexión TCP por WiFi con el ESP32 y latido (HB).
Los tres archivos deben estar en la MISMA carpeta.

Qué hace en cada cuadro:
  1. Detecta a la persona y obtiene la posición x (suavizada) de su torso.
  2. Si la persona está CONFIRMADA, convierte x en un ángulo del servo y manda
     TRACK:<ángulo> (solo si cambió al menos ZONA_MUERTA grados).
  3. Si la persona se PIERDE, manda IDLE.
  4. Compara lo que quiere con el estado que reporta el ESP32 (STATE:...) y lo
     corrige si no coinciden (por ejemplo, después de una reconexión).
  5. Si se cae el WiFi, sigue mostrando la cámara y se reconecta solo.
     Mientras tanto el ESP32 entra en SAFE por su cuenta (fail-safe).

Teclas (con la ventana de la cámara seleccionada):
  q  salir                 p  pausar / reanudar el seguimiento
  r  RESET (sacar al ESP32 de ERROR)
  i  invertir el sentido de giro
  [  ]  campo de visión -/+ 2°       a  d  ángulo central -/+ 1°
  g  guardar la calibración en calibracion.json

Uso:  conecta la laptop a la red "ESP32-Torreta" y ejecuta
      python torreta.py                 (ESP32 en 192.168.4.1)
      python torreta.py 192.168.1.50    (si el ESP32 tiene otra IP)
"""

import json
import math
import sys
import threading
import time
from pathlib import Path

import cv2

from deteccion_persona import (
    ESPEJO, MODEL_PATH, DetectorPersona, SeguidorPersona,
    abrir_camara, asegurar_modelo, dibujar,
)
from enlace_esp32 import IP_ESP32, PUERTO, EnlaceESP32

BASE_DIR = Path(__file__).resolve().parent
ARCHIVO_CALIBRACION = BASE_DIR / "calibracion.json"

# ---------------------------------------------------------------------------
# Configuración
# ---------------------------------------------------------------------------
CALIBRACION_INICIAL = {
    "campo_vision": 65.0,   # grados que ve la cámara de lado a lado (se ajusta con [ y ])
    "angulo_centro": 90,    # ángulo del servo que apunta al centro de la imagen (a y d)
    "invertir": False,      # True si el servo gira al lado contrario (i)
}
LIMITE_MIN, LIMITE_MAX = 30, 150   # deben coincidir con el sketch del ESP32
ZONA_MUERTA = 1                    # grados mínimos de cambio para mandar otro TRACK
PERIODO_CORRECCION = 0.25          # s entre reenvíos si el ESP32 no está en el estado deseado
PERIODO_STATUS = 1.0               # s entre consultas STATUS (comprueban que el ESP32 responde)
SIN_RESPUESTA = 3.0                # s sin recibir nada del ESP32 = enlace perdido
PERIODO_RECONEXION = 2.0           # s entre intentos de reconexión

VENTANA = "Torreta laser - Paso 3"
INICIO = time.monotonic()


def log(texto):
    print(f"[{time.monotonic() - INICIO:7.2f} s] {texto}", flush=True)


# ---------------------------------------------------------------------------
# Calibración: posición en la imagen -> ángulo del servo
# ---------------------------------------------------------------------------
def cargar_calibracion():
    cal = dict(CALIBRACION_INICIAL)
    if ARCHIVO_CALIBRACION.exists():
        try:
            cal.update(json.loads(ARCHIVO_CALIBRACION.read_text(encoding="utf-8")))
            log(f"Calibración cargada de {ARCHIVO_CALIBRACION.name}: {cal}")
        except (OSError, ValueError) as e:
            log(f"No se pudo leer {ARCHIVO_CALIBRACION.name} ({e}); se usan los valores iniciales")
    return cal


def guardar_calibracion(cal):
    ARCHIVO_CALIBRACION.write_text(json.dumps(cal, indent=2), encoding="utf-8")
    log(f"Calibración guardada en {ARCHIVO_CALIBRACION.name}: {cal}")


def x_a_angulo(x, cal):
    """Convierte la posición horizontal (0 = borde izquierdo, 1 = borde derecho)
    en el ángulo del servo, con el modelo de cámara estenopeica:
        desvío = atan( (x - 0.5) · 2 · tan(campo_vision / 2) )
    En el borde de la imagen el desvío es exactamente la mitad del campo de visión."""
    mitad = math.radians(cal["campo_vision"] / 2)
    desvio = math.degrees(math.atan((x - 0.5) * 2 * math.tan(mitad)))
    if cal["invertir"]:
        desvio = -desvio
    angulo = round(cal["angulo_centro"] + desvio)
    return max(LIMITE_MIN, min(LIMITE_MAX, angulo))


# ---------------------------------------------------------------------------
# Conexión con el ESP32: reconexión automática y vigilancia
# ---------------------------------------------------------------------------
class GestorEnlace:
    def __init__(self, ip):
        self.ip = ip
        self.enlace = None
        self._conectando = False
        self._ultimo_intento = -PERIODO_RECONEXION
        self._t_conexion = 0.0
        self._ultimo_status = 0.0
        self._aviso_fallo = False
        self._ultimo_estado = None

    @property
    def conectado(self):
        return self.enlace is not None and self.enlace.conectado

    @property
    def estado_esp32(self):
        return self.enlace.estado_esp32 if self.conectado else None

    def enviar(self, mensaje):
        return self.conectado and self.enlace.enviar(mensaje)

    def sin_respuesta(self, ahora):
        """Segundos desde el último mensaje recibido del ESP32."""
        if not self.conectado:
            return 0.0
        return ahora - max(self.enlace.ultimo_recibido, self._t_conexion)

    def mantener(self, ahora):
        """Se llama en cada cuadro: vigila el enlace o intenta reconectar."""
        if self.conectado:
            if self.sin_respuesta(ahora) > SIN_RESPUESTA:
                log(f"El ESP32 no responde desde hace {SIN_RESPUESTA:.0f} s: se cierra el enlace")
                self.enlace.cerrar()
                return
            if ahora - self._ultimo_status >= PERIODO_STATUS:
                self._ultimo_status = ahora
                self.enlace.enviar("STATUS")
            return
        if self.enlace is not None:          # se acaba de perder
            log("Enlace con el ESP32 PERDIDO (el ESP32 pasará a SAFE). Reintentando...")
            self.enlace = None
        if not self._conectando and ahora - self._ultimo_intento >= PERIODO_RECONEXION:
            self._ultimo_intento = ahora
            self._conectando = True
            threading.Thread(target=self._conectar, daemon=True).start()

    def _conectar(self):
        nuevo = EnlaceESP32(self.ip, PUERTO, al_recibir=self._al_recibir)
        self._ultimo_estado = None
        try:
            nuevo.conectar()
            self._t_conexion = time.monotonic()
            self._ultimo_status = self._t_conexion
            self.enlace = nuevo
            self._aviso_fallo = False
            log(f"Enlace CONECTADO con {self.ip}:{PUERTO}")
        except OSError as e:
            if not self._aviso_fallo:
                log(f"No se pudo conectar con {self.ip}:{PUERTO} ({e}). "
                    "¿La laptop está en la red ESP32-Torreta? Sigo intentando...")
                self._aviso_fallo = True
        finally:
            self._conectando = False

    def _al_recibir(self, linea):
        if linea.startswith("STATE:"):
            if linea != self._ultimo_estado:   # las respuestas a STATUS repiten el estado
                self._ultimo_estado = linea
                log(f"ESP32 -> {linea}")
        elif linea.startswith("ERR:"):
            log(f"ESP32 -> {linea}")

    def cerrar(self):
        if self.enlace is not None:
            self.enlace.cerrar()


# ---------------------------------------------------------------------------
# Decisión: qué mandarle al ESP32 en este cuadro
# ---------------------------------------------------------------------------
class Control:
    def __init__(self, gestor):
        self.gestor = gestor
        self.ultimo_angulo = None      # último ángulo enviado en TRACK
        self.ultimo_forzado = 0.0      # último reenvío por estado desincronizado
        self.pausado = False

    def actualizar(self, presente, x, cal, ahora):
        g = self.gestor
        estado = g.estado_esp32
        if not g.conectado or estado == "ERROR":
            self.ultimo_angulo = None      # al reconectar o tras RESET se reenvía todo
            return

        if presente and not self.pausado and x is not None:
            angulo = x_a_angulo(x, cal)
            cambio = self.ultimo_angulo is None or abs(angulo - self.ultimo_angulo) >= ZONA_MUERTA
            desincronizado = estado != "ACTIVE" and ahora - self.ultimo_forzado >= PERIODO_CORRECCION
            if cambio or desincronizado:
                if g.enviar(f"TRACK:{angulo}"):
                    self.ultimo_angulo = angulo
                    if desincronizado:
                        self.ultimo_forzado = ahora
        else:
            if estado == "ACTIVE" and ahora - self.ultimo_forzado >= PERIODO_CORRECCION:
                if g.enviar("IDLE"):
                    self.ultimo_forzado = ahora
            self.ultimo_angulo = None


# ---------------------------------------------------------------------------
# Pantalla
# ---------------------------------------------------------------------------
COLOR_ESTADO = {"IDLE": (200, 200, 200), "ACTIVE": (0, 200, 0), "SAFE": (0, 165, 255),
                "ERROR": (0, 0, 255), None: (130, 130, 130)}


def dibujar_panel(frame, gestor, control, cal, ahora):
    h, w = frame.shape[:2]
    y0 = h - 78
    cv2.rectangle(frame, (0, y0), (w, h - 30), (40, 40, 40), -1)

    silencio = gestor.sin_respuesta(ahora)
    if gestor.conectado and silencio > 1.5:
        estado = gestor.estado_esp32
        texto_enlace = f"WiFi: SIN RESPUESTA ({silencio:.1f} s)"
        color_enlace = (0, 165, 255)
    elif gestor.conectado:
        estado = gestor.estado_esp32
        texto_enlace = "WiFi: CONECTADO"
        color_enlace = (0, 200, 0)
    else:
        estado = None
        texto_enlace = "WiFi: SIN CONEXION (reintentando)"
        color_enlace = (0, 165, 255)
    cv2.putText(frame, texto_enlace, (10, y0 + 19), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color_enlace, 1, cv2.LINE_AA)
    cv2.putText(frame, f"ESP32: {estado or '--'}", (w // 2 - 20, y0 + 19), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                COLOR_ESTADO.get(estado, (200, 200, 200)), 1, cv2.LINE_AA)
    ang = f"{control.ultimo_angulo}" if control.ultimo_angulo is not None else "--"
    cv2.putText(frame, f"servo {ang}", (w - 110, y0 + 19), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (255, 255, 255), 1, cv2.LINE_AA)

    giro = "invertido" if cal["invertir"] else "normal"
    calib = f"FOV {cal['campo_vision']:.0f}  centro {cal['angulo_centro']}  giro {giro}"
    if control.pausado:
        calib += "   [PAUSA]"
    cv2.putText(frame, calib, (10, y0 + 40), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1, cv2.LINE_AA)

    # Ayuda de teclas en la parte superior derecha
    ayuda = "q salir  p pausa  r reset  i invertir  [ ] FOV  a d centro  g guardar"
    (tw, _), _ = cv2.getTextSize(ayuda, cv2.FONT_HERSHEY_SIMPLEX, 0.4, 1)
    cv2.putText(frame, ayuda, (w - tw - 8, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (230, 230, 230), 1, cv2.LINE_AA)

    if estado == "ERROR":
        cv2.rectangle(frame, (0, h // 2 - 28), (w, h // 2 + 22), (0, 0, 180), -1)
        cv2.putText(frame, "ESP32 EN ERROR - presiona r para RESET", (20, h // 2 + 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)


# ---------------------------------------------------------------------------
# Programa principal
# ---------------------------------------------------------------------------
def atender_tecla(tecla, cal, control, gestor):
    """Devuelve False si hay que salir."""
    if tecla == ord("q"):
        return False
    if tecla == ord("p"):
        control.pausado = not control.pausado
        log("Seguimiento PAUSADO (se manda IDLE)" if control.pausado else "Seguimiento REANUDADO")
    elif tecla == ord("r"):
        if gestor.enviar("RESET"):
            log("RESET enviado")
    elif tecla == ord("i"):
        cal["invertir"] = not cal["invertir"]
        control.ultimo_angulo = None
        log(f"Giro {'invertido' if cal['invertir'] else 'normal'}")
    elif tecla in (ord("["), ord("]")):
        paso = -2 if tecla == ord("[") else 2
        cal["campo_vision"] = max(30.0, min(120.0, cal["campo_vision"] + paso))
        control.ultimo_angulo = None
        log(f"Campo de visión = {cal['campo_vision']:.0f}°")
    elif tecla in (ord("a"), ord("d")):
        paso = -1 if tecla == ord("a") else 1
        cal["angulo_centro"] = max(LIMITE_MIN, min(LIMITE_MAX, cal["angulo_centro"] + paso))
        control.ultimo_angulo = None
        log(f"Ángulo central = {cal['angulo_centro']}°")
    elif tecla == ord("g"):
        guardar_calibracion(cal)
    return True


def main():
    ip = sys.argv[1] if len(sys.argv) > 1 else IP_ESP32
    cal = cargar_calibracion()
    asegurar_modelo()
    cap = abrir_camara()

    gestor = GestorEnlace(ip)
    control = Control(gestor)
    seguidor = SeguidorPersona()
    presente_anterior = False
    t_prev = time.monotonic()
    fps = 0.0

    log(f"Buscando al ESP32 en {ip}:{PUERTO} y personas en la cámara... (q para salir)")
    with DetectorPersona(MODEL_PATH) as detector:
        try:
            while True:
                ok, frame = cap.read()
                if not ok:
                    log("No se pudo leer la cámara: se detiene el programa")
                    break
                if ESPEJO:
                    frame = cv2.flip(frame, 1)

                ahora = time.monotonic()
                torsos = detector.detectar(frame, ahora * 1000)
                presente = seguidor.actualizar(torsos, ahora)
                if presente != presente_anterior:
                    if presente:
                        log(f"Persona CONFIRMADA (x = {seguidor.x:.2f}, ángulo {x_a_angulo(seguidor.x, cal)})")
                    else:
                        log("Persona PERDIDA")
                    presente_anterior = presente

                gestor.mantener(ahora)
                control.actualizar(presente, seguidor.x, cal, ahora)

                dt = ahora - t_prev
                t_prev = ahora
                if dt > 0:
                    fps = 1 / dt if fps == 0 else 0.9 * fps + 0.1 / dt

                dibujar(frame, torsos, seguidor, ahora, fps)
                dibujar_panel(frame, gestor, control, cal, ahora)
                cv2.imshow(VENTANA, frame)

                tecla = cv2.waitKey(1) & 0xFF
                if tecla != 255 and not atender_tecla(tecla, cal, control, gestor):
                    break
                if cv2.getWindowProperty(VENTANA, cv2.WND_PROP_VISIBLE) < 1:
                    break
        finally:
            # Salida segura: avisar que ya no hay persona y cerrar el enlace.
            # Al cerrarse la conexión, el ESP32 pasa a SAFE y estaciona el servo.
            gestor.enviar("IDLE")
            time.sleep(0.1)
            gestor.cerrar()
            cap.release()
            cv2.destroyAllWindows()
            log("Programa terminado. El ESP32 pasará a SAFE.")


if __name__ == "__main__":
    main()
