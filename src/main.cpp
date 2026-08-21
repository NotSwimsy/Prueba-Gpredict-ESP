#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <AS5600.h>

// WIFI
const char* ssid = "CESJT";
const char* password = "itisjtsmg";

WiFiServer server(5000);



// TB6600 - AZIMUT

#define STEP_PIN_AZ 23
#define DIR_PIN_AZ  22
#define ENA_PIN_AZ  26



// TB6600 - ELEVACION

#define STEP_PIN_EL 19
#define DIR_PIN_EL  18



// I2C - AS5600 AZIMUT

#define SDA_AZ 16
#define SCL_AZ 17



// I2C-AS5600 ELEVACION


#define SDA_EL 25
#define SCL_EL 27



// BUSES I2C


TwoWire I2C_AZ = TwoWire(0);
TwoWire I2C_EL = TwoWire(1);



// AS5600


AS5600 encoderAZ(&I2C_AZ);
AS5600 encoderEL(&I2C_EL);



// CONFIGURACION MOTORES


const int pasosPorVuelta = 200;
const int microstep = 8;

const int pasosTotales = pasosPorVuelta * microstep;



// POSICIONES

float azimuth = 0.0;
float elevation = 0.0;

float azimuthReal = 0.0;
float elevationReal = 0.0;


//---- CONFIGURACION DE POSICIONES-----


// Posicion inicial de los encoders
float azimuthInicial = 0.0;
float elevationInicial = 0.0;

bool encodersInicializados = false;


// LEER ANGULO RAW DEL AS5600 AZIMUT


float leerAzimutRaw()
{
  uint16_t raw = encoderAZ.rawAngle();

  float grados = (raw * 360.0) / 4096.0;

  return grados;
}



// LEER ANGULO RAW DEL AS5600 ELEVACION


float leerElevacionRaw()
{
  uint16_t raw = encoderEL.rawAngle();

  float grados = (raw * 360.0) / 4096.0;

  return grados;
}


// NORMALIZAR ANGULO 0-360


float normalizar360(float angulo)
{
  while (angulo >= 360.0)
    angulo -= 360.0;

  while (angulo < 0.0)
    angulo += 360.0;

  return angulo;
}



// CALCULAR AZIMUT RELATIVO
//
// convierte la lectura absoluta del AS5600 en un
// azimut tomando como referencia la posicion inicial
//
// por ej:
//
// AS5600 inicial=120°
// AS5600 actual =150°
//
// azimut = +30°
//

float calcularAzimut()
{
  float actual = leerAzimutRaw();

  float diferencia = actual - azimuthInicial;

  if (diferencia > 180.0)
    diferencia -= 360.0;

  if (diferencia < -180.0)
    diferencia += 360.0;

  return diferencia;
}


//
// la elevacion se limita posteriormente entre 0 y 180°
//


float calcularElevacion()
{
  float actual = leerElevacionRaw();

  float diferencia = actual - elevationInicial;

  diferencia = constrain(diferencia, 0.0, 180.0);

  return diferencia;
}


// ACTUALIZAR POSICIONES REALES


void actualizarEncoders()
{
  azimuthReal = calcularAzimut();

  elevationReal = calcularElevacion();
}



// INICIALIZAR POSICION DE REFERENCIA


void inicializarPosicion()
{
  delay(500);

  azimuthInicial = leerAzimutRaw();
  elevationInicial = leerElevacionRaw();

  azimuthReal = 0.0;
  elevationReal = 0.0;

  encodersInicializados = true;

  Serial.println();
  Serial.println("=================================");
  Serial.println(" ENCODERS INICIALIZADOS");
  Serial.println("=================================");

  Serial.print("AZ inicial = ");
  Serial.print(azimuthInicial, 2);
  Serial.println("°");

  Serial.print("EL inicial = ");
  Serial.print(elevationInicial, 2);
  Serial.println("°");

  Serial.println();
}


// SETUP
/

void setup()
{
  Serial.begin(115200);

  delay(1000);

  Serial.println();
  Serial.println("======================================");
  Serial.println("       ATLAS - ROTOR SATELITAL");
  Serial.println("======================================");


  // I2C AZIMUT
 

  Serial.println();
  Serial.println("Inicializando I2C AZIMUT...");

  I2C_AZ.begin(SDA_AZ, SCL_AZ, 400000);

  delay(100);

  if (encoderAZ.begin())
  {
    Serial.println("AS5600 AZIMUT: OK");
  }
  else
  {
    Serial.println("AS5600 AZIMUT: ERROR");
  }


  
  // I2C ELEVACION


  Serial.println();
  Serial.println("Inicializando I2C ELEVACION...");

  I2C_EL.begin(SDA_EL, SCL_EL, 400000);

  delay(100);

  if (encoderEL.begin())
  {
    Serial.println("AS5600 ELEVACION: OK");
  }
  else
  {
    Serial.println("AS5600 ELEVACION: ERROR");
  }



  // POSICION INICIAL
  inicializarPosicion();


  // CONFIGURAR TB6600 AZIMUT
  pinMode(STEP_PIN_AZ, OUTPUT);
  pinMode(DIR_PIN_AZ, OUTPUT);
  pinMode(ENA_PIN_AZ, OUTPUT);

  digitalWrite(STEP_PIN_AZ, LOW);
  digitalWrite(DIR_PIN_AZ, LOW);

  // Habilitar TB6600
  digitalWrite(ENA_PIN_AZ, LOW);



  //TB6600 ELEVACION


  pinMode(STEP_PIN_EL, OUTPUT);
  pinMode(DIR_PIN_EL, OUTPUT);

  digitalWrite(STEP_PIN_EL, LOW);
  digitalWrite(DIR_PIN_EL, LOW);


  //WIFI
  

  Serial.println();
  Serial.println("Conectando a WiFi...");

  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED)
  {
    delay(500);

    Serial.print(".");
  }

  Serial.println();
  Serial.println("WiFi conectado!");

  Serial.print("IP del ESP32: ");
  Serial.println(WiFi.localIP());

  Serial.print("Puerto Gpredict: ");
  Serial.println(5000);


 
  //SERVER
  
  server.begin();

  Serial.println();
  Serial.println("======================================");
  Serial.println("       SISTEMA LISTO");
  Serial.println("======================================");

  Serial.println();
  Serial.println("Esperando conexion de Gpredict...");
}


//LIMITES DE ELEVACION


//CAMBIAR ESTOS VALORES CUANDO MIDAMOS EL RANGO REAL DEL ROTOR
const float ELEVACION_MIN = 0.0;
const float ELEVACION_MAX = 175.0;

// CALCULAR DIFERENCIA CORTA DE AZIMUT


float diferenciaAzimut(float actual, float objetivo)
{
  float diferencia = objetivo - actual;

  //si conviene girar hacia atras
  if (diferencia > 180.0)
    diferencia -= 360.0;

  //si conviene girar hacia adelante
  if (diferencia < -180.0)
    diferencia += 360.0;

  return diferencia;
}


//MOVER AZIMUT


void moverAzimut(float objetivo)
{
  //normalizar objetivo
  objetivo = normalizar360(objetivo);

  //leer posicion REAL
  actualizarEncoders();

  float actual = azimuthReal;

  //calcular camino mas corto
  float diferencia = diferenciaAzimut(actual, objetivo);

  Serial.println();
  Serial.println("----- MOVIMIENTO AZIMUT -----");

  Serial.print("Actual: ");
  Serial.println(actual, 2);

  Serial.print("Objetivo: ");
  Serial.println(objetivo, 2);

  Serial.print("Diferencia: ");
  Serial.println(diferencia, 2);


  //ya estamos en posicion.......
 

  if (abs(diferencia) < 1.0)
  {
    Serial.println("AZ ya esta en posicion");
    return;
  }


  //direccion


  if (diferencia > 0)
  {
    digitalWrite(DIR_PIN_AZ, HIGH);

    Serial.println("Direccion AZ: +");
  }
  else
  {
    digitalWrite(DIR_PIN_AZ, LOW);

    Serial.println("Direccion AZ: -");
  }


  //cantidad de pasos
 

  int pasos = abs(diferencia) * pasosTotales / 360.0;

  Serial.print("Pasos: ");
  Serial.println(pasos);


  //ejecutar pasos
  for (int i = 0; i < pasos; i++)
  {
    digitalWrite(STEP_PIN_AZ, HIGH);

    delayMicroseconds(500);

    digitalWrite(STEP_PIN_AZ, LOW);

    delayMicroseconds(500);
  }

  Serial.println("Movimiento AZ terminado");
}


//MOVER ELEVACION
void moverElevacion(float objetivo)
{

  // limitar al rango mecanico

  objetivo = constrain(
    objetivo,
    ELEVACION_MIN,
    ELEVACION_MAX
  );


  //leer posicion REAL
  actualizarEncoders();

  float actual = elevationReal;

  float diferencia = objetivo - actual;


  Serial.println();
  Serial.println("----- MOVIMIENTO ELEVACION -----");

  Serial.print("Actual: ");
  Serial.println(actual, 2);

  Serial.print("Objetivo: ");
  Serial.println(objetivo, 2);

  Serial.print("Diferencia: ");
  Serial.println(diferencia, 2);


 
  // Ya estamos en posicion


  if (abs(diferencia) < 1.0)
  {
    Serial.println("EL ya esta en posicion");
    return;
  }

  //direccion
 

  if (diferencia > 0)
  {
    digitalWrite(DIR_PIN_EL, HIGH);

    Serial.println("Direccion EL: +");
  }
  else
  {
    digitalWrite(DIR_PIN_EL, LOW);

    Serial.println("Direccion EL: -");
  }


//cantidad de pasos

  int pasos = abs(diferencia) * pasosTotales / 360.0;

  Serial.print("Pasos: ");
  Serial.println(pasos);

//ejecutar pasos

  for (int i = 0; i < pasos; i++)
  {
    digitalWrite(STEP_PIN_EL, HIGH);

    delayMicroseconds(500);

    digitalWrite(STEP_PIN_EL, LOW);

    delayMicroseconds(500);
  }

  Serial.println("Movimiento EL terminado");
}

