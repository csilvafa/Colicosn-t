#include <Arduino.h>
#include <math.h>

// ESP32-S3 Super Mini y MAX6675
const int PIN_ADC = 1;
const int PIN_SCK = 4;
const int PIN_CS = 5;
const int PIN_SO = 6;
const int PIN_CALEFACTOR = 2;

// Driver MOSFET activo en HIGH.
const bool HABILITAR_DRIVER = true;
const float ENCENDIDO_C = 27.0f;
const float APAGADO_C = 45.0f;

const unsigned long VENTANA_MS = 2000;
const unsigned long PULSO_MS = 400;           // 20 % de potencia media
const unsigned long MAX_CALENTAMIENTO_MS = 600000;  // 10 minutos

const int MUESTRAS_ADC = 32;
const unsigned long INTERVALO_MS = 500;

const double OLVIDO = 0.995;
const int MIN_MUESTRAS = 20;
const double MIN_VARIANZA = 1e-4;

double coefA = -100.0;
double coefB = 130.0;
double sw = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
unsigned long nMuestras = 0;

bool calentando = false;
bool falla = false;
unsigned long inicioCalentamiento = 0;
unsigned long ultimaMedicion = 0;

float leerVoltaje() {
  uint32_t totalMv = 0;
  for (int i = 0; i < MUESTRAS_ADC; i++) {
    totalMv += analogReadMilliVolts(PIN_ADC);
    delayMicroseconds(200);
  }
  return totalMv / (1000.0f * MUESTRAS_ADC);
}

bool leerMAX6675(float &temperatura) {
  uint16_t dato = 0;
  digitalWrite(PIN_CS, LOW);
  delayMicroseconds(10);

  for (int i = 0; i < 16; i++) {
    digitalWrite(PIN_SCK, HIGH);
    delayMicroseconds(5);
    dato = (dato << 1) | digitalRead(PIN_SO);
    digitalWrite(PIN_SCK, LOW);
    delayMicroseconds(5);
  }

  digitalWrite(PIN_CS, HIGH);

  if (dato & 0x04) return false;  // Termopar abierto.

  temperatura = ((dato >> 3) & 0x0FFF) * 0.25f;
  return true;
}

void actualizarCalibracion(float voltaje, float referencia) {
  double x = log((double)voltaje);

  sw  = OLVIDO * sw  + 1.0;
  sx  = OLVIDO * sx  + x;
  sy  = OLVIDO * sy  + referencia;
  sxx = OLVIDO * sxx + x * x;
  sxy = OLVIDO * sxy + x * referencia;
  nMuestras++;

  if (nMuestras < MIN_MUESTRAS) return;

  double mediaX = sx / sw;
  double varianza = sxx / sw - mediaX * mediaX;
  if (varianza < MIN_VARIANZA) return;

  double denominador = sw * sxx - sx * sx;
  coefA = (sw * sxy - sx * sy) / denominador;
  coefB = (sy - coefA * sx) / sw;
}

void reiniciarCalibracion() {
  sw = sx = sy = sxx = sxy = 0;
  nMuestras = 0;
  coefA = -100.0;
  coefB = 130.0;
}

void apagarCalefactor() {
  calentando = false;
  digitalWrite(PIN_CALEFACTOR, LOW);
}

void actualizarSalida(unsigned long ahora) {
  unsigned long tiempoCalentando = ahora - inicioCalentamiento;

  if (calentando && tiempoCalentando >= MAX_CALENTAMIENTO_MS) {
    falla = true;
    apagarCalefactor();
  }

  bool pulsoActivo = HABILITAR_DRIVER && calentando && !falla &&
                    (tiempoCalentando % VENTANA_MS < PULSO_MS);
  digitalWrite(PIN_CALEFACTOR, pulsoActivo ? HIGH : LOW);
}

void setup() {
  pinMode(PIN_CALEFACTOR, OUTPUT);
  apagarCalefactor();

  Serial.begin(115200);

  pinMode(PIN_SCK, OUTPUT);
  pinMode(PIN_CS, OUTPUT);
  pinMode(PIN_SO, INPUT);
  digitalWrite(PIN_SCK, LOW);
  digitalWrite(PIN_CS, HIGH);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_ADC, ADC_11db);

  delay(500);
}

void loop() {
  unsigned long ahora = millis();
  actualizarSalida(ahora);

  if (Serial.available() && Serial.read() == 'r') {
    reiniciarCalibracion();
  }

  if (ahora - ultimaMedicion < INTERVALO_MS) return;
  ultimaMedicion = ahora;

  float referencia = NAN;
  bool termoparValido = leerMAX6675(referencia);

  // Una lectura de 0 °C se trata como falla en este banco.
  termoparValido = termoparValido &&
                   referencia >= 5.0f && referencia <= 60.0f;

  if (!termoparValido) {
    falla = true;
    apagarCalefactor();
  } else if (referencia >= APAGADO_C) {
    apagarCalefactor();
  } else if (HABILITAR_DRIVER && !falla && !calentando &&
             referencia <= ENCENDIDO_C) {
    inicioCalentamiento = ahora;
    calentando = true;
  }

  actualizarSalida(millis());

  float voltaje = leerVoltaje();
  bool voltajeValido = voltaje > 0.01f;

  if (termoparValido && voltajeValido) {
    actualizarCalibracion(voltaje, referencia);
  }

  float temperaturaNTC = voltajeValido
      ? coefA * log((double)voltaje) + coefB
      : NAN;

  float potencia = calentando && !falla
      ? 100.0f * PULSO_MS / VENTANA_MS
      : 0.0f;

  Serial.print("Temp_NTC_cal:");
  Serial.print(temperaturaNTC, 2);
  Serial.print(",Temp_MAX6675:");
  Serial.print(termoparValido ? referencia : NAN, 2);
  Serial.print(",Potencia_pct:");
  Serial.print(potencia, 1);
  Serial.print(",Falla:");
  Serial.println(falla ? 1 : 0);
}
