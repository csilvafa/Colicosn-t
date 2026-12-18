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
const unsigned long PULSO_MS = 400;                 // 20 % de potencia media
const unsigned long MAX_CALENTAMIENTO_MS = 600000;  // 10 minutos

const int MUESTRAS_ADC = 32;
const unsigned long INTERVALO_MS = 250;

// --- Parámetros del divisor resistivo del NTC ---
// Ajusta estos tres valores a tu montaje real:
const float V_DIVISOR = 3.3f;          // Tensión real que alimenta el divisor (V)
const float R_DIVISOR_OHM = 10000.0f;  // Resistencia fija en serie (ohmios)
// true:  V_DIVISOR --[R_DIVISOR]--+--[NTC]-- GND  (coincide con coefA < 0 original)
// false: V_DIVISOR --[NTC]--+--[R_DIVISOR]-- GND
const bool NTC_A_GND = true;

// Temperatura de referencia para R0 (estándar: 25 °C)
const double T0_C = 25.0;
const double T0_K = T0_C + 273.15;

// OLVIDO = 1.0 conserva toda la rampa de temperatura (27 -> 45 °C) sin olvidar
// los puntos fríos. Baja a 0.995 solo si buscas seguimiento adaptativo continuo.
const double OLVIDO = 1.0;
const int MIN_MUESTRAS = 20;
const double MIN_VARIANZA = 5e-4;  // Exige ~2 °C de variación mínima en ln(R_NTC)

// Modelo lineal: (1/T_K - 1/T0_K) = coefM * ln(R_NTC) + coefB
// donde coefM = 1 / Beta  y  coefB = -ln(R0) / Beta
double coefM = 0.0;
double coefB = 0.0;
double betaNTC = 0.0;
double r0NTC = 0.0;
bool calibracionLista = false;

double sw = 0.0, sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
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

bool calcularResistenciaNTC(float voltaje, float &rNTC) {
  if (voltaje <= 0.01f || voltaje >= (V_DIVISOR - 0.01f)) {
    return false;
  }

  if (NTC_A_GND) {
    rNTC = R_DIVISOR_OHM * (voltaje / (V_DIVISOR - voltaje));
  } else {
    rNTC = R_DIVISOR_OHM * ((V_DIVISOR - voltaje) / voltaje);
  }

  return rNTC > 0.0f && isfinite(rNTC);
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

void actualizarCalibracion(float rNTC, float referenciaC) {
  double x = log((double)rNTC);
  double tempK = (double)referenciaC + 273.15;
  double y = (1.0 / tempK) - (1.0 / T0_K);

  sw  = OLVIDO * sw  + 1.0;
  sx  = OLVIDO * sx  + x;
  sy  = OLVIDO * sy  + y;
  sxx = OLVIDO * sxx + x * x;
  sxy = OLVIDO * sxy + x * y;
  nMuestras++;

  if (nMuestras < MIN_MUESTRAS) return;

  double mediaX = sx / sw;
  double varianzaX = sxx / sw - mediaX * mediaX;
  if (varianzaX < MIN_VARIANZA) return;

  double denominador = sw * sxx - sx * sx;
  if (denominador <= 0.0) return;

  double m = (sw * sxy - sx * sy) / denominador;
  double b = (sy - m * sx) / sw;

  // En un NTC real m = 1 / Beta debe ser positivo.
  // Rango amplio (Beta entre 100 K y 100000 K) para filtrar ruido inicial.
  if (m <= 1e-5 || m >= 1e-2) return;

  double logR0 = -b / m;
  if (!isfinite(logR0) || logR0 <= 0.0 || logR0 >= 20.0) return;

  coefM = m;
  coefB = b;
  betaNTC = 1.0 / m;
  r0NTC = exp(logR0);
  calibracionLista = true;
}

void reiniciarCalibracion() {
  sw = sx = sy = sxx = sxy = 0.0;
  nMuestras = 0;
  coefM = 0.0;
  coefB = 0.0;
  betaNTC = 0.0;
  r0NTC = 0.0;
  calibracionLista = false;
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
  float rNTC = NAN;
  bool rValida = calcularResistenciaNTC(voltaje, rNTC);

  if (termoparValido && rValida) {
    actualizarCalibracion(rNTC, referencia);
  }

  float temperaturaNTC = NAN;
  if (rValida && calibracionLista) {
    double invT = (1.0 / T0_K) + coefM * log((double)rNTC) + coefB;
    if (invT > 0.0) {
      temperaturaNTC = (float)((1.0 / invT) - 273.15);
    }
  }

  float potencia = calentando && !falla
      ? 100.0f * PULSO_MS / VENTANA_MS
      : 0.0f;

  Serial.print("Temp_NTC_cal:");
  Serial.print(temperaturaNTC, 2);
  Serial.print(",Temp_MAX6675:");
  Serial.print(termoparValido ? referencia : NAN, 2);
  Serial.print(",R_NTC_ohm:");
  Serial.print(rValida ? rNTC : NAN, 1);
  Serial.print(",Beta_K:");
  Serial.print(calibracionLista ? betaNTC : (double)NAN, 1);
  Serial.print(",R0_25C_ohm:");
  Serial.print(calibracionLista ? r0NTC : (double)NAN, 1);
  Serial.print(",Cal_lista:");
  Serial.print(calibracionLista ? 1 : 0);
  Serial.print(",Potencia_pct:");
  Serial.print(potencia, 1);
  Serial.print(",Falla:");
  Serial.println(falla ? 1 : 0);
}
