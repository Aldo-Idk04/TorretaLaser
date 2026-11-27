"""
Torreta láser · PASO 1: detección de persona con MediaPipe Pose

Qué hace:
  - Toma la cámara de la laptop y busca personas con MediaPipe Pose Landmarker
    (misma API "Tasks" que el proyecto de detección facial).
  - De cada persona calcula el CENTRO DEL TORSO con los hombros y las caderas.
  - UMBRAL DE CONFIANZA: una persona solo cuenta si sus dos hombros se ven con
    una visibilidad mínima (UMBRAL_CONFIANZA).
  - FILTRO DE PERSISTENCIA TEMPORAL: la persona debe detectarse de forma continua
    durante TIEMPO_CONFIRMAR segundos para confirmarse, y dejar de verse durante
    TIEMPO_PERDER segundos para darse por perdida. Así un cuadro aislado no dispara
    nada y un parpadeo de la detección no la pierde.
  - Muestra todo en pantalla. Todavía NO se comunica con el ESP32 (pasos siguientes).

Requisitos:  pip install mediapipe opencv-python
El modelo (pose_landmarker_lite.task) se descarga solo la primera vez y se
guarda junto a este archivo.

Teclas:  q = salir (o cerrar la ventana)
"""

import time
import urllib.request
from dataclasses import dataclass
from pathlib import Path

import cv2
import mediapipe as mp
from mediapipe.tasks import python
from mediapipe.tasks.python import vision

# ---------------------------------------------------------------------------
# Configuración
# ---------------------------------------------------------------------------
BASE_DIR = Path(__file__).resolve().parent

MODELO = "lite"  # "lite" = más rápido, "full" = más preciso
MODEL_PATH = BASE_DIR / f"pose_landmarker_{MODELO}.task"
MODEL_URL = (
    "https://storage.googleapis.com/mediapipe-models/pose_landmarker/"
    f"pose_landmarker_{MODELO}/float16/latest/pose_landmarker_{MODELO}.task"
)

INDICE_CAMARA = 0
RESOLUCION = None   # None = la de la cámara. Ej. (1280, 720) si tu cámara es panorámica
ESPEJO = True       # voltear la imagen como espejo (también cambia el sentido de x)

MAX_PERSONAS = 2         # cuántas personas busca MediaPipe a la vez
UMBRAL_CONFIANZA = 0.6   # visibilidad mínima de AMBOS hombros (0 a 1)
TIEMPO_CONFIRMAR = 0.4   # s que la persona debe verse seguido para confirmarse
TIEMPO_PERDER = 0.8      # s sin verla para darla por perdida
ALFA = 0.35              # suavizado de la posición (0-1): más bajo = más suave pero más lento

# Índices de MediaPipe Pose (33 puntos del cuerpo)
HOMBRO_IZQ, HOMBRO_DER = 11, 12
CADERA_IZQ, CADERA_DER = 23, 24

VENTANA = "Torreta - Paso 1: deteccion de persona"


# ---------------------------------------------------------------------------
# Torso de una persona
# ---------------------------------------------------------------------------
@dataclass
class Torso:
    x: float           # centro horizontal: 0 = borde izquierdo, 1 = borde derecho
    y: float           # centro vertical:   0 = arriba,          1 = abajo
    confianza: float   # visibilidad del hombro MENOS visible (0 a 1)
    ancho: float       # distancia entre hombros: más grande = persona más cerca
    puntos: list       # [(x, y), ...] hombros y caderas visibles, para dibujar
    valido: bool       # True si pasa el umbral de confianza


def visibilidad(punto):
    """Probabilidad (0 a 1) de que el punto esté visible en la imagen."""
    return punto.visibility if punto.visibility is not None else 0.0


def extraer_torso(puntos_cuerpo):
    """Calcula el torso de una persona a partir de sus 33 puntos."""
    hombros = [puntos_cuerpo[HOMBRO_IZQ], puntos_cuerpo[HOMBRO_DER]]
    confianza = min(visibilidad(p) for p in hombros)

    # Las caderas solo se usan si se ven bien (con la cámara a la altura del
    # torso pueden quedar fuera de la imagen cuando la persona está cerca).
    caderas = [
        p for p in (puntos_cuerpo[CADERA_IZQ], puntos_cuerpo[CADERA_DER])
        if visibilidad(p) >= UMBRAL_CONFIANZA
    ]
    puntos = hombros + caderas

    return Torso(
        x=sum(p.x for p in puntos) / len(puntos),
        y=sum(p.y for p in puntos) / len(puntos),
        confianza=confianza,
        ancho=abs(hombros[0].x - hombros[1].x),
        puntos=[(p.x, p.y) for p in puntos],
        valido=confianza >= UMBRAL_CONFIANZA,
    )


def elegir_objetivo(torsos, x_anterior):
    """Elige a quién seguir entre las personas válidas."""
    if not torsos:
        return None
    if x_anterior is None:
        return max(torsos, key=lambda t: t.ancho)          # la más cercana
    return min(torsos, key=lambda t: abs(t.x - x_anterior))  # la que ya seguíamos


# ---------------------------------------------------------------------------
# Filtro de persistencia temporal
# ---------------------------------------------------------------------------
class FiltroPersistencia:
    """El estado (persona presente / ausente) solo cambia si la detección
    lo contradice de forma continua durante un tiempo mínimo."""

    def __init__(self, t_confirmar, t_perder):
        self.t_confirmar = t_confirmar
        self.t_perder = t_perder
        self.presente = False       # estado confirmado
        self.inicio_cambio = None   # desde cuándo la detección contradice al estado

    def actualizar(self, detectado, ahora):
        if detectado == self.presente:
            self.inicio_cambio = None            # todo coincide: no hay cambio pendiente
        else:
            if self.inicio_cambio is None:
                self.inicio_cambio = ahora       # empieza a contar
            espera = self.t_confirmar if detectado else self.t_perder
            if ahora - self.inicio_cambio >= espera:
                self.presente = detectado        # el cambio se sostuvo: se acepta
                self.inicio_cambio = None
        return self.presente

    def progreso(self, ahora):
        """Qué tan cerca está de cambiar de estado (0 a 1), para dibujarlo."""
        if self.inicio_cambio is None:
            return 0.0
        espera = self.t_perder if self.presente else self.t_confirmar
        return min(1.0, (ahora - self.inicio_cambio) / espera)


# ---------------------------------------------------------------------------
# Seguidor: umbral + elección de objetivo + persistencia + suavizado
# ---------------------------------------------------------------------------
class SeguidorPersona:
    """Su salida (presente, x) es lo que en los siguientes pasos se
    convertirá en ángulo y se enviará al ESP32."""

    def __init__(self):
        self.filtro = FiltroPersistencia(TIEMPO_CONFIRMAR, TIEMPO_PERDER)
        self.x = None          # posición suavizada del objetivo (0 a 1), None = nadie
        self.objetivo = None   # Torso elegido en el cuadro actual (o None)

    def actualizar(self, torsos, ahora):
        validos = [t for t in torsos if t.valido]
        self.objetivo = elegir_objetivo(validos, self.x)
        presente = self.filtro.actualizar(self.objetivo is not None, ahora)

        if self.objetivo is not None:
            if self.x is None:
                self.x = self.objetivo.x
            else:
                self.x = ALFA * self.objetivo.x + (1 - ALFA) * self.x
        elif not presente:
            self.x = None      # nadie a la vista y nada confirmado: se olvida la posición
        # Si está presente pero no se vio en este cuadro, se conserva la última x.
        return presente

    @property
    def presente(self):
        return self.filtro.presente

    def estado(self):
        """Texto del estado para la pantalla (sin acentos: OpenCV no los dibuja)."""
        if self.presente:
            return "SIGUIENDO" if self.objetivo is not None else "PERDIENDO"
        return "CONFIRMANDO" if self.objetivo is not None else "BUSCANDO"


# ---------------------------------------------------------------------------
# Detector (MediaPipe Pose Landmarker, modo VIDEO)
# ---------------------------------------------------------------------------
class DetectorPersona:
    def __init__(self, ruta_modelo):
        opciones = vision.PoseLandmarkerOptions(
            base_options=python.BaseOptions(model_asset_path=str(ruta_modelo)),
            running_mode=vision.RunningMode.VIDEO,  # un resultado por cada cuadro
            num_poses=MAX_PERSONAS,
        )
        self._landmarker = vision.PoseLandmarker.create_from_options(opciones)
        self._ultimo_ms = -1

    def detectar(self, frame_bgr, t_ms):
        """Devuelve la lista de Torso encontrados en el cuadro (válidos o no)."""
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        imagen = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        t_ms = max(int(t_ms), self._ultimo_ms + 1)   # MediaPipe exige tiempos crecientes
        self._ultimo_ms = t_ms
        resultado = self._landmarker.detect_for_video(imagen, t_ms)
        return [extraer_torso(p) for p in resultado.pose_landmarks]

    def close(self):
        self._landmarker.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


# ---------------------------------------------------------------------------
# Utilidades
# ---------------------------------------------------------------------------
def asegurar_modelo():
    """Descarga el modelo la primera vez."""
    if MODEL_PATH.exists():
        return
    print(f"Descargando {MODEL_PATH.name} (solo la primera vez)...")
    temporal = MODEL_PATH.with_suffix(".descargando")
    try:
        urllib.request.urlretrieve(MODEL_URL, temporal)
        temporal.replace(MODEL_PATH)
    except Exception as e:
        temporal.unlink(missing_ok=True)
        raise SystemExit(
            f"No se pudo descargar el modelo: {e}\n"
            f"Descárgalo manualmente desde:\n  {MODEL_URL}\n"
            f"y guárdalo en: {MODEL_PATH}"
        )


def abrir_camara():
    cap = cv2.VideoCapture(INDICE_CAMARA)
    if not cap.isOpened():
        raise SystemExit("No se pudo abrir la cámara.")
    if RESOLUCION:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, RESOLUCION[0])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, RESOLUCION[1])
    ancho = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    alto = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f"Cámara abierta: {ancho}x{alto}")
    return cap


COLORES = {  # BGR
    "BUSCANDO": (130, 130, 130),
    "CONFIRMANDO": (0, 200, 255),
    "SIGUIENDO": (0, 200, 0),
    "PERDIENDO": (0, 120, 255),
}


def dibujar(frame, torsos, seguidor, ahora, fps):
    h, w = frame.shape[:2]
    estado = seguidor.estado()
    color = COLORES[estado]

    # Torsos detectados: objetivo en color del estado, otros válidos en amarillo,
    # los que no pasan el umbral en gris con su confianza.
    for t in torsos:
        if t is seguidor.objetivo:
            c = color
        elif t.valido:
            c = (0, 255, 255)
        else:
            c = (110, 110, 110)
        pts = [(int(px * w), int(py * h)) for px, py in t.puntos]
        cv2.line(frame, pts[0], pts[1], c, 2)                    # hombros
        if len(pts) == 4:
            cv2.line(frame, pts[2], pts[3], c, 2)                # caderas
            cv2.line(frame, pts[0], pts[2], c, 2)
            cv2.line(frame, pts[1], pts[3], c, 2)
        for p in pts:
            cv2.circle(frame, p, 5, c, -1)
        centro = (int(t.x * w), int(t.y * h))
        cv2.circle(frame, centro, 7, c, 2)
        texto = f"conf {t.confianza:.2f}"
        (tw, th), _ = cv2.getTextSize(texto, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        ex = min(p[0] for p in pts)
        ey = max(50, min(p[1] for p in pts) - 12)
        cv2.rectangle(frame, (ex - 3, ey - th - 5), (ex + tw + 3, ey + 5), (25, 25, 25), -1)
        cv2.putText(frame, texto, (ex, ey), cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 1, cv2.LINE_AA)

    # Línea de puntería: la posición suavizada que seguirá el láser
    if seguidor.x is not None:
        xp = int(min(max(seguidor.x, 0.0), 1.0) * w)
        cv2.line(frame, (xp, 0), (xp, h), color, 2 if seguidor.presente else 1)

    # Barra de estado
    cv2.rectangle(frame, (0, 0), (w, 36), (25, 25, 25), -1)
    cv2.putText(frame, estado, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2, cv2.LINE_AA)
    progreso = seguidor.filtro.progreso(ahora)
    if progreso > 0:
        x0, x1 = 200, min(w - 10, 380)
        cv2.rectangle(frame, (x0, 12), (x1, 26), (80, 80, 80), 1)
        cv2.rectangle(frame, (x0, 12), (x0 + int((x1 - x0) * progreso), 26), color, -1)

    # Datos
    texto_x = f"x = {seguidor.x:.2f}" if seguidor.x is not None else "x = --"
    info = f"{texto_x}   umbral {UMBRAL_CONFIANZA:.2f}   personas {len(torsos)}   {fps:.0f} FPS"
    cv2.rectangle(frame, (0, h - 30), (w, h), (25, 25, 25), -1)
    cv2.putText(frame, info, (10, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (255, 255, 255), 1, cv2.LINE_AA)


# ---------------------------------------------------------------------------
# Programa principal
# ---------------------------------------------------------------------------
def main():
    asegurar_modelo()
    cap = abrir_camara()
    seguidor = SeguidorPersona()
    estado_anterior = None
    inicio = time.monotonic()
    t_prev = inicio
    fps = 0.0

    print("Buscando personas... (q para salir)")
    with DetectorPersona(MODEL_PATH) as detector:
        try:
            while True:
                ok, frame = cap.read()
                if not ok:
                    print("No se pudo leer la cámara.")
                    break
                if ESPEJO:
                    frame = cv2.flip(frame, 1)

                ahora = time.monotonic()
                torsos = detector.detectar(frame, ahora * 1000)
                seguidor.actualizar(torsos, ahora)

                # Avisar en la terminal cuando cambia el estado confirmado
                if seguidor.presente != estado_anterior:
                    t = ahora - inicio
                    if seguidor.presente:
                        print(f"[{t:7.2f} s] Persona CONFIRMADA  (x = {seguidor.x:.2f})")
                    elif estado_anterior is not None:
                        print(f"[{t:7.2f} s] Persona PERDIDA")
                    estado_anterior = seguidor.presente

                dt = ahora - t_prev
                t_prev = ahora
                if dt > 0:
                    fps = 1 / dt if fps == 0 else 0.9 * fps + 0.1 / dt

                dibujar(frame, torsos, seguidor, ahora, fps)
                cv2.imshow(VENTANA, frame)
                tecla = cv2.waitKey(1) & 0xFF
                if tecla == ord("q") or cv2.getWindowProperty(VENTANA, cv2.WND_PROP_VISIBLE) < 1:
                    break
        finally:
            cap.release()
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
