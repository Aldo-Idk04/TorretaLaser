"""
Torreta láser · PASO 2: enlace con el ESP32 por WiFi (TCP) y prueba de la FSM

Contiene:
  - EnlaceESP32: la conexión con el ESP32. Lee en segundo plano lo que manda
    el ESP32 y envía un latido (HB) cada PERIODO_LATIDO segundos si no se ha
    enviado nada más, para que el fail-safe del ESP32 no se dispare.
    En el paso 3 la usará el programa de la cámara.
  - Un programa de prueba (sin cámara) con dos modos:
      1) Manual: escribes las órdenes y ves las respuestas.
      2) Prueba automática: recorre todas las transiciones de la FSM y
         dice cuáles pasaron.

Uso:  conecta la PC a la red WiFi "ESP32-Torreta" y ejecuta
      python enlace_esp32.py                (usa 192.168.4.1)
      python enlace_esp32.py 192.168.1.50   (si el ESP32 tiene otra IP)
No necesita librerías extra.
"""

import queue
import socket
import sys
import threading
import time

IP_ESP32 = "192.168.4.1"
PUERTO = 5000
PERIODO_LATIDO = 0.2     # s: si no se envió nada en este tiempo, se manda HB
TIMEOUT_CONEXION = 5     # s para conectarse
TIMEOUT_ESP32 = 1.0      # s: debe coincidir con TIMEOUT_MS del sketch


class EnlaceESP32:
    def __init__(self, ip=IP_ESP32, puerto=PUERTO, al_recibir=None, latido=True):
        self.ip = ip
        self.puerto = puerto
        self.al_recibir = al_recibir    # función(linea) que se llama con cada mensaje recibido
        self.latido_activo = latido     # False = dejar de mandar HB (para probar el timeout)
        self.estado_esp32 = None        # último estado informado por el ESP32 (STATE:...)
        self.ultimo_error = None        # último ERR:... recibido
        self.ultimo_recibido = 0.0      # time.monotonic() del último mensaje recibido
        self.recibidos = queue.Queue(maxsize=1000)
        self._sock = None
        self._lock = threading.Lock()
        self._ultimo_envio = 0.0
        self._vivo = False

    @property
    def conectado(self):
        return self._vivo

    def conectar(self):
        self._sock = socket.create_connection((self.ip, self.puerto), timeout=TIMEOUT_CONEXION)
        self._sock.settimeout(None)
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._vivo = True
        threading.Thread(target=self._leer, daemon=True).start()
        threading.Thread(target=self._latir, daemon=True).start()

    def enviar(self, mensaje):
        """Envía una línea (se le agrega el '\\n'). Devuelve False si falló."""
        if not self._vivo:
            return False
        try:
            with self._lock:
                self._sock.sendall((mensaje + "\n").encode())
                self._ultimo_envio = time.monotonic()
            return True
        except OSError:
            self._vivo = False
            return False

    def cerrar(self):
        self._vivo = False
        if self._sock:
            try:
                self._sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            self._sock.close()

    # --- Utilidades para las pruebas ---
    def vaciar(self):
        while not self.recibidos.empty():
            self.recibidos.get_nowait()

    def esperar(self, esperado, timeout):
        """Espera hasta 'timeout' s a recibir exactamente la línea 'esperado'."""
        limite = time.monotonic() + timeout
        while True:
            restante = limite - time.monotonic()
            if restante <= 0:
                return False
            try:
                if self.recibidos.get(timeout=restante) == esperado:
                    return True
            except queue.Empty:
                return False

    # --- Hilos en segundo plano ---
    def _latir(self):
        while self._vivo:
            if self.latido_activo and time.monotonic() - self._ultimo_envio >= PERIODO_LATIDO:
                self.enviar("HB")
            time.sleep(0.02)

    def _leer(self):
        archivo = self._sock.makefile("r", encoding="utf-8", errors="ignore", newline="\n")
        try:
            for linea in archivo:
                linea = linea.strip()
                if not linea:
                    continue
                self.ultimo_recibido = time.monotonic()
                if linea.startswith("STATE:"):
                    self.estado_esp32 = linea[6:]
                elif linea.startswith("ERR:"):
                    self.ultimo_error = linea[4:]
                try:
                    self.recibidos.put_nowait(linea)
                except queue.Full:
                    pass
                if self.al_recibir:
                    self.al_recibir(linea)
        except (OSError, ValueError):
            pass
        self._vivo = False


# ---------------------------------------------------------------------------
# Modo manual
# ---------------------------------------------------------------------------
AYUDA = """
Órdenes:
  <número>  TRACK:<número>  (ej. 120)
  i         IDLE
  s         STATUS
  r         RESET
  hb        activar / desactivar el latido (para probar el timeout)
  x         mandar un mensaje inválido (3 en menos de 5 s llevan a ERROR)
  q         salir
Cualquier otro texto se envía tal cual.
"""


def modo_manual(enlace):
    print(AYUDA)
    while enlace.conectado:
        try:
            txt = input("> ").strip()
        except EOFError:
            break
        if not txt:
            continue
        if txt == "q":
            break
        if txt.isdigit():
            enlace.enviar(f"TRACK:{txt}")
        elif txt == "i":
            enlace.enviar("IDLE")
        elif txt == "s":
            enlace.enviar("STATUS")
        elif txt == "r":
            enlace.enviar("RESET")
        elif txt == "hb":
            enlace.latido_activo = not enlace.latido_activo
            if enlace.latido_activo:
                print("  Latido ACTIVADO")
            else:
                print(f"  Latido DESACTIVADO: en ~{TIMEOUT_ESP32:.0f} s el ESP32 debe pasar a SAFE")
        elif txt == "x":
            enlace.enviar("HOLA")
        else:
            enlace.enviar(txt)
        time.sleep(0.2)   # dar tiempo a que llegue la respuesta antes del siguiente ">"
    if not enlace.conectado:
        print("Se perdió la conexión con el ESP32.")


# ---------------------------------------------------------------------------
# Prueba automática de la FSM
# ---------------------------------------------------------------------------
def prueba_automatica(enlace):
    resultados = []

    def paso(descripcion, accion, esperado, timeout=2.0):
        enlace.vaciar()
        t0 = time.monotonic()
        accion()
        ok = enlace.esperar(esperado, timeout)
        ms = (time.monotonic() - t0) * 1000
        resultados.append(ok)
        detalle = f"{esperado}  ({ms:.0f} ms)" if ok else f"no llegó {esperado}"
        print(f"  {'OK   ' if ok else 'FALLA'} {descripcion:<52} {detalle}")
        return ok

    print("\nPrueba automática de la máquina de estados\n")

    # 1) Saludo: al conectarse, el ESP32 informa su estado
    try:
        saludo = enlace.recibidos.get(timeout=3)
    except queue.Empty:
        saludo = None
    ok = saludo is not None and saludo.startswith("STATE:")
    resultados.append(ok)
    print(f"  {'OK   ' if ok else 'FALLA'} {'Al conectarse, el ESP32 informa su estado':<52} {saludo}")
    if not ok:
        print("\nEl ESP32 no respondió. Revisa que la PC esté en la red ESP32-Torreta.")
        return

    # 2) Llevarlo a IDLE
    if saludo == "STATE:ERROR":
        paso("Estaba en ERROR: RESET lo regresa a IDLE", lambda: enlace.enviar("RESET"), "STATE:IDLE")
    else:
        paso("SAFE -> IDLE con el primer latido", lambda: enlace.enviar("HB"), "STATE:IDLE")
    enlace.latido_activo = True

    # 3) Seguimiento
    paso("IDLE -> ACTIVE con TRACK:100", lambda: enlace.enviar("TRACK:100"), "STATE:ACTIVE")
    enlace.enviar("TRACK:120")
    paso("Otro TRACK mueve el servo sin cambiar de estado", lambda: enlace.enviar("STATUS"), "STATE:ACTIVE")
    paso("ACTIVE -> IDLE con IDLE", lambda: enlace.enviar("IDLE"), "STATE:IDLE")

    # 4) Fail-safe por timeout
    def quitar_latido():
        enlace.latido_activo = False

    paso(f"Sin mensajes por más de {TIMEOUT_ESP32:.0f} s: IDLE -> SAFE", quitar_latido, "STATE:SAFE", timeout=3)

    def poner_latido():
        enlace.latido_activo = True

    paso("Al volver el latido: SAFE -> IDLE", poner_latido, "STATE:IDLE")

    # 5) Errores
    def tres_invalidos():
        for _ in range(3):
            enlace.enviar("HOLA")

    paso("3 mensajes inválidos en menos de 5 s: IDLE -> ERROR", tres_invalidos, "STATE:ERROR")
    paso("En ERROR se ignoran las órdenes", lambda: enlace.enviar("TRACK:90"), "ERR:BLOQUEADO")
    paso("RESET: ERROR -> IDLE", lambda: enlace.enviar("RESET"), "STATE:IDLE")
    paso("TRACK:250 (fuera de 0-180) se rechaza", lambda: enlace.enviar("TRACK:250"), "ERR:ANGULO")
    paso("Un mensaje demasiado largo se rechaza", lambda: enlace.enviar("TRACK:" + "9" * 40), "ERR:LARGO")

    # 6) Latencia de ida y vuelta
    tiempos = []
    for _ in range(20):
        enlace.vaciar()
        t0 = time.monotonic()
        enlace.enviar("STATUS")
        if enlace.esperar("STATE:IDLE", 1.0):
            tiempos.append((time.monotonic() - t0) * 1000)
    if tiempos:
        print(f"\n  Latencia ida y vuelta por WiFi (20 STATUS): promedio {sum(tiempos) / len(tiempos):.1f} ms,"
              f" máxima {max(tiempos):.1f} ms")

    print(f"\nResultado: {sum(resultados)} de {len(resultados)} pruebas correctas.")
    print("Al cerrar este programa, el ESP32 debe pasar a SAFE (revisa el Monitor Serie).")


# ---------------------------------------------------------------------------
def main():
    ip = sys.argv[1] if len(sys.argv) > 1 else IP_ESP32
    opcion = input("1) Modo manual   2) Prueba automática de la FSM  > ").strip()
    automatica = opcion == "2"

    def mostrar(linea):
        print(f"  ESP32 -> PC: {linea}")

    enlace = EnlaceESP32(ip, PUERTO, al_recibir=None if automatica else mostrar,
                         latido=not automatica)
    print(f"Conectando a {ip}:{PUERTO} ...")
    try:
        enlace.conectar()
    except OSError as e:
        print(f"No se pudo conectar: {e}")
        print("Revisa que la PC esté conectada a la red WiFi del ESP32 y que la IP sea correcta.")
        return
    print("Conectado.")

    try:
        if automatica:
            prueba_automatica(enlace)
        else:
            modo_manual(enlace)
    except KeyboardInterrupt:
        pass
    finally:
        enlace.cerrar()
        print("Conexión cerrada.")


if __name__ == "__main__":
    main()
