/*
  Torreta láser · PASO 2: ESP32 con Máquina de Estados Finitos (FSM)

  El ESP32 crea su propia red WiFi y espera a la PC como servidor TCP (puerto 5000).
  Recibe órdenes de texto terminadas en '\n', mueve el servomotor y aplica una
  política Fail-Safe: si pasan TIMEOUT_MS sin recibir un mensaje válido, entra en
  SAFE y estaciona el servo apuntando a un lugar seguro.

  ESTADOS
    SAFE    Sin comunicación: al encender, al desconectarse la PC o por timeout.
            Servo en ANGULO_SEGURO. Vuelve a IDLE con el primer mensaje válido.
    IDLE    Comunicación activa, sin persona. Servo en ANGULO_REPOSO.
    ACTIVE  Siguiendo a una persona: el servo va al ángulo de cada TRACK.
    ERROR   Falla grave: el WiFi no inicia, o llegan MAX_INVALIDOS mensajes
            inválidos en menos de VENTANA_INVALIDOS_MS. Servo en ANGULO_SEGURO
            y se ignoran las órdenes hasta recibir RESET (o reiniciar la placa).

  CONTRATO DE MENSAJES (una línea por mensaje, terminada en '\n')
    PC -> ESP32   HB              latido: "sigo aquí" (renueva el timeout)
                  TRACK:<0-180>   seguir: mover el servo a ese ángulo
                  IDLE            ya no hay persona
                  STATUS          pedir el estado actual (no cambia nada)
                  RESET           salir del estado ERROR
    ESP32 -> PC   STATE:<estado>  al conectarse la PC, en cada cambio de estado
                                  y como respuesta a STATUS
                  ERR:<motivo>    mensaje rechazado: FORMATO, ANGULO, LARGO o BLOQUEADO

  LED INTEGRADO (GPIO 2)
    IDLE = un destello por segundo   ACTIVE = encendido fijo
    SAFE = parpadeo rápido           ERROR  = doble destello

  Conexiones (igual que antes): servo SG90 naranja a GPIO18, rojo a VIN/5V, café a GND
  Librería necesaria: ESP32Servo
*/

#include <WiFi.h>
#include <ESP32Servo.h>

// ---------------- Configuración de red ----------------
const bool MODO_AP = true;                  // true = el ESP32 crea su propia red WiFi
const char* AP_SSID = "ESP32-Torreta";
const char* AP_PASS = "torreta123";         // mínimo 8 caracteres
const char* RED_SSID = "NombreDeTuRed";     // solo si MODO_AP = false (red de 2.4 GHz)
const char* RED_PASS = "ContrasenaDeTuRed";
const uint16_t PUERTO_TCP = 5000;

// ---------------- Pines ----------------
const int PIN_SERVO = 18;
const int PIN_LED = 2;                      // LED integrado en la mayoría de las placas

// ---------------- Servo ----------------
const int ANGULO_REPOSO = 90;               // IDLE: al centro
const int ANGULO_SEGURO = 10;               // SAFE y ERROR: hacia una pared donde no pase gente
const int LIMITE_MIN = 30;                  // área de trabajo: TRACK nunca sale de aquí
const int LIMITE_MAX = 150;

// ---------------- Fail-Safe ----------------
const unsigned long TIMEOUT_MS = 1000;      // sin mensajes válidos por más de esto -> SAFE
const int MAX_INVALIDOS = 3;                // esta cantidad de mensajes inválidos...
const unsigned long VENTANA_INVALIDOS_MS = 5000;  // ...en menos de este tiempo -> ERROR
const unsigned int MAX_LARGO = 32;          // largo máximo de un mensaje
const bool MOSTRAR_MENSAJES = true;         // imprimir lo que llega (excepto los HB)

// ---------------- Máquina de estados ----------------
enum Estado { EST_IDLE, EST_ACTIVE, EST_SAFE, EST_ERROR };
const char* NOMBRE_ESTADO[] = { "IDLE", "ACTIVE", "SAFE", "ERROR" };
const char* PATRON_LED[] = { "1000000000", "1", "10", "1010000000" };  // pasos de 100 ms

Servo servo;
WiFiServer servidor(PUERTO_TCP);
WiFiClient cliente;

Estado estado = EST_SAFE;          // nace en estado seguro: todavía no hay comunicación
bool hayCliente = false;
unsigned long ultimoMensaje = 0;   // millis() del último mensaje válido
int invalidosRecientes = 0;        // mensajes inválidos dentro de la ventana actual
unsigned long inicioVentana = 0;   // millis() del primer inválido de la ventana
int anguloActual = ANGULO_SEGURO;
String buffer = "";
bool descartando = false;          // ignorando el resto de una línea demasiado larga

// ---------------------------------------------------------------------------
void moverServo(int angulo) {
  anguloActual = angulo;
  servo.write(angulo);
}

void enviar(const String& linea) {
  if (hayCliente && cliente.connected()) {
    cliente.print(linea + "\n");
  }
}

void cambiarEstado(Estado nuevo, const char* motivo) {
  if (nuevo == estado) return;
  Serial.printf("[%lu ms] %s -> %s (%s)\n", millis(),
                NOMBRE_ESTADO[estado], NOMBRE_ESTADO[nuevo], motivo);
  estado = nuevo;

  // Acción de entrada de cada estado
  if (estado == EST_IDLE) {
    moverServo(ANGULO_REPOSO);
  } else if (estado == EST_SAFE || estado == EST_ERROR) {
    moverServo(ANGULO_SEGURO);
  }
  // En ACTIVE el ángulo lo pone cada mensaje TRACK

  enviar(String("STATE:") + NOMBRE_ESTADO[estado]);
}

bool esNumero(const String& texto) {
  if (texto.length() == 0 || texto.length() > 3) return false;
  for (unsigned int i = 0; i < texto.length(); i++) {
    if (!isDigit(texto[i])) return false;
  }
  return true;
}

void mensajeInvalido(const char* motivo) {
  unsigned long ahora = millis();
  if (invalidosRecientes == 0 || ahora - inicioVentana > VENTANA_INVALIDOS_MS) {
    invalidosRecientes = 0;                      // empieza una ventana nueva
    inicioVentana = ahora;
  }
  invalidosRecientes++;
  enviar(String("ERR:") + motivo);
  Serial.printf("Mensaje invalido (%s): %d de %d\n", motivo, invalidosRecientes, MAX_INVALIDOS);
  if (invalidosRecientes >= MAX_INVALIDOS && estado != EST_ERROR) {
    invalidosRecientes = 0;
    cambiarEstado(EST_ERROR, "demasiados mensajes invalidos");
  }
}

void procesarMensaje(String msg) {
  msg.trim();
  if (msg.length() == 0) return;                 // línea vacía: se ignora
  if (MOSTRAR_MENSAJES && msg != "HB") {
    Serial.printf("PC -> ESP32: %s\n", msg.c_str());
  }

  // 1) Validar el formato
  int angulo = -1;
  bool esTrack = msg.startsWith("TRACK:");
  if (esTrack) {
    String numero = msg.substring(6);
    if (!esNumero(numero) || numero.toInt() > 180) {
      mensajeInvalido("ANGULO");
      return;
    }
    angulo = numero.toInt();
  } else if (msg != "HB" && msg != "IDLE" && msg != "STATUS" && msg != "RESET") {
    mensajeInvalido("FORMATO");
    return;
  }

  // 2) Mensaje válido: la comunicación está viva
  ultimoMensaje = millis();

  if (msg == "STATUS") {                         // consulta: no cambia el estado
    enviar(String("STATE:") + NOMBRE_ESTADO[estado]);
    return;
  }

  // 3) Transiciones de la máquina de estados
  switch (estado) {
    case EST_SAFE:
      cambiarEstado(EST_IDLE, "comunicacion restablecida");
      break;

    case EST_IDLE:
    case EST_ACTIVE:
      if (esTrack) {
        cambiarEstado(EST_ACTIVE, "persona detectada");   // si ya estaba en ACTIVE no hace nada
        moverServo(constrain(angulo, LIMITE_MIN, LIMITE_MAX));
      } else if (msg == "IDLE") {
        cambiarEstado(EST_IDLE, "persona perdida");
      }
      break;                                     // HB y RESET solo renuevan el timeout

    case EST_ERROR:
      if (msg == "RESET") {
        invalidosRecientes = 0;
        cambiarEstado(EST_IDLE, "RESET recibido");
      } else if (msg != "HB") {
        enviar("ERR:BLOQUEADO");                 // en ERROR no se obedece nada más
        Serial.println("Orden ignorada: el sistema esta en ERROR (envia RESET)");
      }
      break;
  }
}

void leerMensajes() {
  while (hayCliente && cliente.available()) {
    char c = cliente.read();
    if (c == '\n') {
      if (!descartando) procesarMensaje(buffer);
      buffer = "";
      descartando = false;
    } else if (!descartando) {
      buffer += c;
      if (buffer.length() > MAX_LARGO) {         // línea demasiado larga: se descarta completa
        buffer = "";
        descartando = true;
        mensajeInvalido("LARGO");
      }
    }
  }
}

void atenderConexion() {
  // Conexión nueva: la más reciente reemplaza a la anterior
  // (por si la anterior quedó "colgada" después de un corte de WiFi).
  // Perder al cliente anterior cuenta como desconexión: pasa a SAFE.
  WiFiClient nuevo = servidor.accept();
  if (nuevo) {
    if (hayCliente) {
      cliente.stop();
      hayCliente = false;
      Serial.println("Conexion anterior reemplazada");
      if (estado == EST_IDLE || estado == EST_ACTIVE) {
        cambiarEstado(EST_SAFE, "conexion reemplazada");
      }
    }
    cliente = nuevo;
    cliente.setNoDelay(true);
    hayCliente = true;
    buffer = "";
    descartando = false;
    invalidosRecientes = 0;
    Serial.print("PC conectada desde ");
    Serial.println(cliente.remoteIP());
    enviar(String("STATE:") + NOMBRE_ESTADO[estado]);   // saludo: estado actual
  }

  // ¿Se desconectó la PC?
  if (hayCliente && !cliente.connected()) {
    cliente.stop();
    hayCliente = false;
    Serial.println("PC desconectada");
    if (estado == EST_IDLE || estado == EST_ACTIVE) {
      cambiarEstado(EST_SAFE, "PC desconectada");
    }
  }
}

void revisarTimeout() {
  // Fail-Safe: solo aplica cuando el sistema está operando (IDLE o ACTIVE)
  if ((estado == EST_IDLE || estado == EST_ACTIVE) && millis() - ultimoMensaje > TIMEOUT_MS) {
    cambiarEstado(EST_SAFE, "timeout: sin mensajes de la PC");
  }
}

void actualizarLed() {
  const char* patron = PATRON_LED[estado];
  size_t paso = (millis() / 100) % strlen(patron);
  digitalWrite(PIN_LED, patron[paso] == '1' ? HIGH : LOW);
}

bool iniciarWiFi() {
  if (MODO_AP) {
    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(AP_SSID, AP_PASS)) return false;
    Serial.printf("Red WiFi creada: %s  (contrasena: %s)\n", AP_SSID, AP_PASS);
    Serial.print("IP del ESP32: ");
    Serial.println(WiFi.softAPIP());             // normalmente 192.168.4.1
  } else {
    WiFi.mode(WIFI_STA);
    WiFi.begin(RED_SSID, RED_PASS);
    Serial.printf("Conectando a %s", RED_SSID);
    unsigned long inicio = millis();
    while (WiFi.status() != WL_CONNECTED) {
      if (millis() - inicio > 20000) return false;
      delay(500);
      Serial.print(".");
    }
    Serial.print("\nConectado. IP del ESP32: ");
    Serial.println(WiFi.localIP());
  }
  servidor.begin();
  servidor.setNoDelay(true);
  Serial.printf("Servidor TCP en el puerto %u\n", (unsigned int)PUERTO_TCP);
  return true;
}

// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Serial.println("\n=== Torreta laser: ESP32 con FSM ===");
  pinMode(PIN_LED, OUTPUT);
  servo.setPeriodHertz(50);
  servo.attach(PIN_SERVO, 500, 2400);
  moverServo(ANGULO_SEGURO);                     // nace en estado seguro

  if (!iniciarWiFi()) {
    cambiarEstado(EST_ERROR, "no se pudo iniciar el WiFi");
    return;
  }
  Serial.println("Estado inicial: SAFE (esperando a la PC)");
}

void loop() {
  atenderConexion();
  leerMensajes();
  revisarTimeout();
  actualizarLed();
}
