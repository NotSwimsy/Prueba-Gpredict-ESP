#include <Arduino.h>
#include <WiFi.h>
#include <AccelStepper.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

//la posicion es una ESTIMACION por pulsos emitidos
//los finales tienn q actuar ANTES del tope duro, dejando sobrecarrera.
//NC: COM a GND, NC a GPIO ... Reposo LOW; accionado/cable abierto HIGH.
//NO conectar 5/12/24 V a las entradas del esp
const char *ssid = "CESJT";
const char *password = "itisjtsmg";
WiFiServer server(5000);
WiFiClient client;

constexpr int STEP_AZ = 23, DIR_AZ = 22, ENA_AZ = 26;
constexpr int STEP_EL = 19, DIR_EL = 18;
constexpr int MIN_AZ = 16, MAX_AZ = 17;
constexpr int MIN_EL = 25, MAX_EL = 27;
constexpr bool INVERTIR_AZ = false, INVERTIR_EL = false;
constexpr int NIVEL_FINAL_ACTIVO = HIGH; //NC a GND
constexpr int NIVEL_ENA_ACTIVO = LOW; //verificar con TB6600

constexpr long PASOS_MOTOR = 200;
constexpr long MICROSTEP = 8; //tiene q coincidir con los DIP del driver
//vueltas de motor por UNA vuelta del eje. por ej reduccion 5:1... 5.0
//configurar ANTES del homing, se usa para limitar busqueda y velocidades
constexpr float REDUCCION_AZ = 1.0f, REDUCCION_EL = 1.0f;
//angulos FISICOS entre puntos de activacion de los finales
constexpr float RANGO_AZ = 360.0f, RANGO_EL = 90.0f;
constexpr float VELOCIDAD_GRADOS_S = 4.0f;
constexpr float ACELERACION_GRADOS_S2 = 2.0f;
constexpr float HOMING_GRADOS_S = 2.0f;
constexpr float HOMING_LENTO_GRADOS_S = 0.5f;
constexpr float RETIRO_GRADOS = 2.0f;
constexpr float LIBERACION_MAX_GRADOS = 10.0f;
constexpr uint32_t TIMEOUT_FASE_MS = 600000; //10 min por fase
constexpr uint32_t REBOTE_MS = 20;

AccelStepper motorAZ(AccelStepper::DRIVER, STEP_AZ, DIR_AZ);
AccelStepper motorEL(AccelStepper::DRIVER, STEP_EL, DIR_EL);
struct Eje {
  const char *nombre;
  AccelStepper *motor;
  int minimo, maximo;
  float rango, nominal;
  long recorrido;
  bool referenciado;
};
Eje az = {"AZ", &motorAZ, MIN_AZ, MAX_AZ, RANGO_AZ,
          PASOS_MOTOR * MICROSTEP * REDUCCION_AZ / 360.0f, 0, false};
Eje el = {"EL", &motorEL, MIN_EL, MAX_EL, RANGO_EL,
          PASOS_MOTOR * MICROSTEP * REDUCCION_EL / 360.0f, 0, false};
bool listo = false, fallo = false;
char linea[96];
size_t longitud = 0;
bool desbordada = false;
uint32_t ultimoInforme = 0;

bool activo(int pin) { return digitalRead(pin) == NIVEL_FINAL_ACTIVO; }
void detener(Eje &e) {
  //parada inmediata de pulsos, sin desacelerar contra un final
  e.motor->setCurrentPosition(e.motor->currentPosition());
}
void errorSistema(const char *mensaje) {
  detener(az); detener(el);
  listo = false; fallo = true;
  az.referenciado = el.referenciado = false;
  Serial.printf("\nFALLO: %s. Corregir y enviar H por serie.\n", mensaje);
  //mantener los drivers energizados para sostener elevacion
}
bool cancelarHoming() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'S' || c == 's') {
      errorSistema("Homing cancelado"); return true;
    }
  }
  return false;
}

//movimiento de homing a velocidad constante y baja.limites de pasos/tiempo
//permite abandonar el final opuesto si estaba accionado al comenzar
bool buscarFinal(Eje &e, int sentido, float velocidad) {
  const int destino = sentido < 0 ? e.minimo : e.maximo;
  const int opuesto = sentido < 0 ? e.maximo : e.minimo;
  const long inicio = e.motor->currentPosition();
  const long limite = lroundf(e.nominal * (e.rango * 1.25f + 15.0f));
  const long liberacion = lroundf(e.nominal * LIBERACION_MAX_GRADOS);
  bool opuestoLiberado = !activo(opuesto);
  uint32_t inicioTiempo = millis();
  uint32_t contactoDesde = 0;
  bool contacto = false;
  e.motor->setSpeed(sentido * velocidad * e.nominal);
  for (;;) {
    if (cancelarHoming()) return false;
    long distancia = labs(e.motor->currentPosition() - inicio);
    if (millis() - inicioTiempo > TIMEOUT_FASE_MS || distancia > limite) {
      errorSistema("No se encontro el final dentro del limite"); return false;
    }
    if (!activo(opuesto)) opuestoLiberado = true;
    if (activo(opuesto) && (opuestoLiberado || distancia > liberacion)) {
      errorSistema("Final opuesto activo o no libera"); return false;
    }
    if (activo(destino)) {
      //frenar al PRIMER contacto; confirmar sin emitir mas pulsos (creo)
      if (!contacto) { contacto = true; contactoDesde = millis(); }
      if (millis() - contactoDesde >= REBOTE_MS) {
        detener(e); return true;
      }
    } else {
      contacto = false;
      e.motor->runSpeed();
    }
    delay(0);
  }
}

bool retirarFinal(Eje &e, int sentido) {
  int origen = sentido > 0 ? e.minimo : e.maximo;
  int opuesto = sentido > 0 ? e.maximo : e.minimo;
  long inicio = e.motor->currentPosition();
  long limite = lroundf(e.nominal * LIBERACION_MAX_GRADOS);
  long extra = max(1L, lroundf(e.nominal * RETIRO_GRADOS));
  long puntoLibre = 0;
  bool libre = false;
  uint32_t tiempo = millis();
  e.motor->setSpeed(sentido * HOMING_GRADOS_S * e.nominal);
  for (;;) {
    if (cancelarHoming()) return false;
    if (activo(opuesto)) { errorSistema("Final opuesto al retirarse"); return false; }
    if (labs(e.motor->currentPosition() - inicio) > limite ||
        millis() - tiempo > TIMEOUT_FASE_MS) {
      errorSistema("Final no libera"); return false;
    }
    if (!activo(origen)) {
      if (!libre) { libre = true; puntoLibre = e.motor->currentPosition(); }
      if (labs(e.motor->currentPosition() - puntoLibre) >= extra) {
        detener(e); return true;
      }
    } else libre = false;
    e.motor->runSpeed();
    delay(0);
  }
}

bool homingEje(Eje &e) {
  Serial.printf("\nHOMING %s: buscando MIN...\n", e.nombre);
  if (activo(e.minimo) && activo(e.maximo)) {
    errorSistema("Ambos finales del mismo eje activos"); return false;
  }
  if (!buscarFinal(e, -1, HOMING_GRADOS_S)) return false;
  if (!retirarFinal(e, +1)) return false;
  if (!buscarFinal(e, -1, HOMING_LENTO_GRADOS_S)) return false;
  e.motor->setCurrentPosition(0);
  Serial.printf("%s: MIN = 0 grados; buscando MAX...\n", e.nombre);
  if (!buscarFinal(e, +1, HOMING_GRADOS_S)) return false;
  if (!retirarFinal(e, -1)) return false;
  if (!buscarFinal(e, +1, HOMING_LENTO_GRADOS_S)) return false;
  long recorrido = e.motor->currentPosition();
  float esperado = e.nominal * e.rango;
  // Diagnostico basico: no aceptar recorridos incompatibles con la mecanica.
  if (recorrido < 10 || recorrido < esperado * 0.75f || recorrido > esperado * 1.25f) {
    errorSistema("Recorrido incompatible: revisar reduccion, finales o pasos perdidos");
    return false;
  }
  e.recorrido = recorrido;
  Serial.printf("%s: %ld pulsos entre 0 y %.1f grados; %.6f grados/pulso\n",
                e.nombre, e.recorrido, e.rango, e.rango / e.recorrido);
  //regresar al MIN y confirmar de nuevo a baja velocidad
  if (!buscarFinal(e, -1, HOMING_GRADOS_S)) return false;
  if (!retirarFinal(e, +1)) return false;
  if (!buscarFinal(e, -1, HOMING_LENTO_GRADOS_S)) return false;
  //comprobar repetibilidad del recorrido completo antes de fijar cero
  if (labs(e.motor->currentPosition()) > max(2L, lroundf(e.nominal * 0.5f))) {
    errorSistema("Homing no repetible: revisar mecanica y velocidad"); return false;
  }
  e.motor->setCurrentPosition(0);
  e.motor->setMaxSpeed(VELOCIDAD_GRADOS_S * e.recorrido / e.rango);
  e.motor->setAcceleration(ACELERACION_GRADOS_S2 * e.recorrido / e.rango);
  e.referenciado = true;
  return true;
}

void hacerHoming() {
  listo = false; fallo = false;
  detener(az); detener(el);
  az.referenciado = el.referenciado = false;
  //evitar comandos pendientes de gpredict despues del barrido
  if (client) client.stop();
  longitud = 0; desbordada = false;
  Serial.println("Homing automatico: EL y luego AZ. S por serie cancela.");
  if (!homingEje(el) || !homingEje(az)) return;
  listo = true;
  Serial.println("LISTO: AZ=0 grados / EL=0 grados. Posicion estimada por pulsos.");
}

float grados(Eje &e) {
  if (!e.referenciado || e.recorrido <= 0) return NAN;
  return e.motor->currentPosition() * e.rango / e.recorrido;
}
bool mover(float a, float b) {
  if (!listo || fallo) return false;
  if (!isfinite(a) || !isfinite(b) || a < 0 || a > RANGO_AZ || b < 0 || b > RANGO_EL)
    return false;
  //***no**** normalizar 360 a 0 ni usar diferencia corta ya q hay topes fisicos
  az.motor->moveTo(lroundf(a * az.recorrido / az.rango));
  el.motor->moveTo(lroundf(b * el.recorrido / el.rango));
  return true;
}

void atenderEje(Eje &e) {
  if (!listo) return;
  if (activo(e.minimo) && activo(e.maximo)) {
    errorSistema("Ambos finales activos durante seguimiento"); return;
  }
  // speed() refleja la direccion REAL, incluso si s cambia el objetivo
  // durante una desaceleracion..revisar tambien distancia si esta parado
  float velocidad = e.motor->speed();
  int sentido = velocidad > 0 ? 1 : velocidad < 0 ? -1 :
                e.motor->distanceToGo() > 0 ? 1 : e.motor->distanceToGo() < 0 ? -1 : 0;
  bool toca = (sentido < 0 && activo(e.minimo)) || (sentido > 0 && activo(e.maximo));
  if (toca) {
    long extremo = sentido < 0 ? 0 : e.recorrido;
    long diferencia = labs(e.motor->currentPosition() - extremo);
    detener(e);
    if (diferencia > max(2L, lroundf(e.recorrido / e.rango * 0.5f))) {
      errorSistema("Final accionado lejos de la posicion esperada"); return;
    }
    //no reajustar coordenadas durante seguimiento: conservar el contador
    //el cero solo se redefine mediante homing.
    return;
  }
  if (e.motor->currentPosition() < 0 || e.motor->currentPosition() > e.recorrido) {
    errorSistema("Posicion fuera del recorrido calibrado"); return;
  }
  e.motor->run();
}

void informe() {
  if (millis() - ultimoInforme < 1000) return;
  ultimoInforme = millis();
  if (!listo) return;
  Serial.printf("AZ: %ld/%ld pulsos = %.2f grados -> %.2f | EL: %ld/%ld = %.2f grados -> %.2f\n",
    az.motor->currentPosition(), az.recorrido, grados(az),
    az.motor->targetPosition() * az.rango / az.recorrido,
    el.motor->currentPosition(), el.recorrido, grados(el),
    el.motor->targetPosition() * el.rango / el.recorrido);
}
//--------------------------------------------------------------
//subconjunto del protocolo simple rotctld: P, p, S, q y nombres largos.
// RPRT 0 confirma objetivo aceptado, no movimiento terminado.
//--------------------------------------------------------------
void comandoRed(char *texto) {
  float a, b;
  char extra;
  if (!strcmp(texto, "p") || !strcmp(texto, "\\get_pos")) {
    if (!listo) client.print("RPRT -9\n");
    else client.printf("%.3f\n%.3f\n", grados(az), grados(el));
  } else if (!strcmp(texto, "S") || !strcmp(texto, "\\stop")) {
    detener(az); detener(el); client.print("RPRT 0\n");
  } else if (!strcmp(texto, "q") || !strcmp(texto, "\\quit")) {
    detener(az); detener(el); client.stop();
  } else if (sscanf(texto, "P %f %f %c", &a, &b, &extra) == 2 ||
             sscanf(texto, "\\set_pos %f %f %c", &a, &b, &extra) == 2) {
    if (!listo) client.print("RPRT -9\n");
    else client.print(mover(a, b) ? "RPRT 0\n" : "RPRT -1\n");
  } else client.print("RPRT -4\n");
}
void atenderRed() {
  if (!client || !client.connected()) {
    if (client) client.stop();
    //al perder conexion, congelar el objetivo actual inmediatamente
    detener(az); detener(el);
    WiFiClient nuevo = server.available();
    if (nuevo) {
      client = nuevo; client.setNoDelay(true);
      longitud = 0; desbordada = false;
      Serial.println("Gpredict conectado.");
    }
    return;
  }
  //iteracion para seguir atendiendo los dos motores
  for (int n = 0; n < 32 && client.available(); ++n) {
    char c = client.read();
    if (c == '\r') continue;
    if (c == '\n') {
      linea[longitud] = '\0';
      if (desbordada) client.print("RPRT -1\n");
      else if (longitud) comandoRed(linea);
      longitud = 0; desbordada = false;
    } else if (longitud < sizeof(linea) - 1) linea[longitud++] = c;
    else desbordada = true;
    atenderEje(az); atenderEje(el);
  }
}

void setup() {
  Serial.begin(115200);
  const int finales[] = {MIN_AZ, MAX_AZ, MIN_EL, MAX_EL};
  for (int pin : finales) pinMode(pin, INPUT_PULLUP);
  pinMode(ENA_AZ, OUTPUT);
  digitalWrite(ENA_AZ, NIVEL_ENA_ACTIVO);
  //elevación no tenia ENA en el circuito original asi q tiene q quedar habilitado en hardware
  motorAZ.setPinsInverted(INVERTIR_AZ, false, false);
  motorEL.setPinsInverted(INVERTIR_EL, false, false);
  motorAZ.setMinPulseWidth(10); motorEL.setMinPulseWidth(10);
  motorAZ.setMaxSpeed(1000); motorEL.setMaxSpeed(1000);
  motorAZ.setAcceleration(100); motorEL.setAcceleration(100);
  Serial.println("\nATLAS - Rotor sin encoders. H=homing; S=parada.");
  hacerHoming();
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);
  server.begin();
}
void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'H' || c == 'h') hacerHoming();
    if (c == 'S' || c == 's') errorSistema("Parada manual por serie");
  }
  static bool wifiInformada = false;
  if (WiFi.status() == WL_CONNECTED) {
    if (!wifiInformada) {
      Serial.print("IP ESP32: "); Serial.print(WiFi.localIP());
      Serial.println(" Puerto: 5000"); wifiInformada = true;
    }
  } else wifiInformada = false;
  atenderEje(az); atenderEje(el);
  atenderRed();
  informe();
  delay(0);
}