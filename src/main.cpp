#include <WiFi.h>
#include <Arduino.h>

// =========================
// WIFI
// =========================

const char* ssid = "CESJT";
const char* password = "itisjtsmg";

WiFiServer server(5000);

// =========================
// TB6600 AZIMUTH
// =========================

#define STEP_PIN_AZ 23
#define DIR_PIN_AZ 22
#define ENA_PIN_AZ 21

// =========================
// CONFIG MOTOR
// =========================

const int pasosPorVuelta = 200;
const int microstep = 8;

// pasos totales por vuelta
const int pasosTotales = pasosPorVuelta * microstep;

// grados actuales
float azimuth = 0.0;

// =========================
// FUNCION MOTOR
// =========================

void moverMotor(
  int stepPin,
  int dirPin,
  float actual,
  float objetivo
) {

  float diferencia = objetivo - actual;

  int pasos = abs(diferencia) * pasosTotales / 360.0;

  // direccion
  if (diferencia > 0)
    digitalWrite(dirPin, HIGH);
  else
    digitalWrite(dirPin, LOW);

  for (int i = 0; i < pasos; i++) {

    digitalWrite(stepPin, HIGH);
    delayMicroseconds(500);

    digitalWrite(stepPin, LOW);
    delayMicroseconds(500);
  }
}

void setup() {

  Serial.begin(115200);

  // =========================
  // PINES
  // =========================

  pinMode(STEP_PIN_AZ, OUTPUT);
  pinMode(DIR_PIN_AZ, OUTPUT);
  pinMode(ENA_PIN_AZ, OUTPUT);

  digitalWrite(ENA_PIN_AZ, LOW);

  // =========================
  // WIFI
  // =========================

  WiFi.begin(ssid, password);

  Serial.println("Conectando a WiFi...");

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nWiFi conectado!");

  Serial.print("HOST (IP del ESP32): ");
  Serial.println(WiFi.localIP());

  Serial.print("PORT: ");
  Serial.println(5000);

  server.begin();

  Serial.println("Listo para recibir datos de Gpredict");
}

void loop() {

  WiFiClient client = server.available();

  if (client) {

    Serial.println("\nCliente conectado");

    String cmd = "";

    while (client.connected()) {

      while (client.available()) {

        char c = client.read();

        cmd += c;

        if (c == '\n') {

          cmd.trim();

          cmd.replace(',', '.');

          Serial.print("RECIBIDO: ");
          Serial.println(cmd);

          // =========================
          // CONSULTA POSICION
          // =========================

          if (cmd == "p") {

            Serial.println("Consulta de posicion");

            client.println(azimuth);
            client.println(0.0);
          }

          else {

            float az, el;

            // =========================
            // NUEVA POSICION
            // =========================

            if (sscanf(cmd.c_str(), "P %f %f", &az, &el) == 2) {

              Serial.print("AZ NUEVO = ");
              Serial.println(az);

              // mover azimuth
              moverMotor(
                STEP_PIN_AZ,
                DIR_PIN_AZ,
                azimuth,
                az
              );

              // actualizar posicion actual
              azimuth = az;

              client.println("RPRT 0");
            }

            // =========================
            // STOP
            // =========================

            else if (cmd == "S") {

              Serial.println("STOP");

              if (client.connected())
                client.println("RPRT 0");
            }

            // =========================
            // QUIT
            // =========================

            else if (cmd == "q") {

              Serial.println("QUIT");

              break;
            }
          }

          cmd = "";
        }
      }

      delay(1);
    }

    client.stop();

    Serial.println("Cliente desconectado");
  }
}
