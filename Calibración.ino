#include <Arduino.h>
#include <math.h>

// ESP32-S3 Super Mini y MAX6675
const int PIN_ADC = 1;
const int PIN_SCK = 4;
const int PIN_CS = 5;
const int PIN_SO = 6;
const int PIN_CALEFACTOR = 2;

// --- Configuración del driver MOSFET con LÓGICA NEGADA ---
// LOGICA_NEGADA = true  -> LOW enciende el calefactor (5 V, 1 A) y HIGH lo apaga.
// LOGICA_NEGADA = false -> HIGH enciende y LOW apaga.
const bool HABILITAR_DRIVER = true;
const bool LOGICA_NEGADA = true;
const uint8_t NIVEL_ON  = LOGICA_NEGADA ? LOW  : HIGH;
const uint8_t NIVEL_OFF = LOGICA_NEGADA ? HIGH : LOW;

// Tiempo máximo continuo para llegar desde el inicio hasta 50 °C (15 min)
const unsigned long MAX_CALENTAMIENTO_MS = 900000UL;

// --- Parámetros del divisor resistivo del NTC (NTCM-1K-B3950) ---
// Topología: V_DIVISOR --[NTC]--+--[R_DIVISOR]-- GND
//                               |
//                            PIN_ADC
// Reemplaza por tus valores reales medidos con multímetro.
// Si a 50 °C el nodo se acerca a 3.0 V (p. ej. con 470 Ω a 5 V), baja R_DIVISOR_OHM a 330 Ω
// o alimenta desde 3V3 con R_DIVISOR_OHM = 1000.0f.
const float V_DIVISOR = 5.0f;
const float R_DIVISOR_OHM = 470.0f;
const bool NTC_A_GND = false;
const float V_ADC_MAX_SEGURA = 3.0f;

// --- Límites térmicos ---
const float TEMP_APAGADO_ACTUADOR_C = 50.0f;  // Al llegar a 50 °C pasa a HIGH fijo
const float TEMP_CORTE_EMERGENCIA_C = 55.0f;  // Falla si supera 55 °C

// --- Secuencia: 6 puntos de subida + 5 de bajada cada 5 °C ---
enum FaseCal : uint8_t {
  FASE_SUBIDA = 0,
  FASE_BAJADA = 1
};

struct PuntoObjetivo {
  FaseCal fase;
  float tempC;
};

const PuntoObjetivo PUNTOS[] = {
  {FASE_SUBIDA, 25.0f},
  {FASE_SUBIDA, 30.0f},
  {FASE_SUBIDA, 35.0f},
  {FASE_SUBIDA, 40.0f},
  {FASE_SUBIDA, 45.0f},
  {FASE_SUBIDA, 50.0f},  // Pico: apaga actuador (HIGH) fijo y toma 30 muestras
  {FASE_BAJADA, 45.0f},
  {FASE_BAJADA, 40.0f},
  {FASE_BAJADA, 35.0f},
  {FASE_BAJADA, 30.0f},
  {FASE_BAJADA, 25.0f}
};
constexpr int NUM_PUNTOS = sizeof(PUNTOS) / sizeof(PUNTOS[0]);
const int MUESTRAS_POR_PUNTO = 30;
constexpr int MAX_TOTAL_MUESTRAS = NUM_PUNTOS * MUESTRAS_POR_PUNTO;  // 330 muestras

const int MUESTRAS_ADC = 32;              // Sobremuestreo del ADC por cada fila
const unsigned long INTERVALO_MS = 250;   // ≥220 ms para conversión fresca del MAX6675

// Temperatura de referencia para R0 (estándar: 25 °C)
const double T0_C = 25.0;
const double T0_K = T0_C + 273.15;

// --- Estados y almacenamiento en RAM ---
enum EstadoCal {
  ESPERANDO_SUBIDA,
  ESPERANDO_BAJADA,
  CAPTURANDO,
  COMPLETADO,
  ERROR_FALLA
};

struct Muestra {
  uint8_t fase;
  uint8_t puntoNum;
  uint8_t muestraNum;
  float objetivoC;
  float tempRefC;
  float vAdc;
  float rNtc;
};

struct ResultadoAjuste {
  int n;
  bool valido;
  double betaK;
  double r0Ohm;
  double r2;
  double rmseC;
};

Muestra registros[MAX_TOTAL_MUESTRAS];
int totalRegistros = 0;

EstadoCal estado = ESPERANDO_SUBIDA;
int indicePunto = 0;
int muestrasEnPunto = 0;
bool enBajada = false;  // Cuando es true, bloquea la salida en NIVEL_OFF (HIGH)
bool calentando = false;
bool falla = false;
unsigned long inicioCalentamiento = 0;
unsigned long ultimaMedicion = 0;
unsigned long ultimoMsgEstado = 0;

const char* nombreFase(uint8_t fase) {
  return (fase == FASE_SUBIDA) ? "SUBIDA" : "BAJADA";
}

float leerVoltaje() {
  uint32_t totalMv = 0;
  for (int i = 0; i < MUESTRAS_ADC; i++) {
    totalMv += analogReadMilliVolts(PIN_ADC);
    delayMicroseconds(200);
  }
  return totalMv / (1000.0f * MUESTRAS_ADC);
}

bool calcularResistenciaNTC(float voltaje, float &rNTC) {
  if (voltaje <= 0.01f || voltaje >= V_ADC_MAX_SEGURA ||
      voltaje >= (V_DIVISOR - 0.01f)) {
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

void apagarCalefactor() {
  calentando = false;
  digitalWrite(PIN_CALEFACTOR, NIVEL_OFF);  // HIGH con lógica negada
}

void encenderCalefactor(unsigned long ahora) {
  if (!HABILITAR_DRIVER || falla || enBajada) {
    apagarCalefactor();
    return;
  }
  if (!calentando) {
    inicioCalentamiento = ahora;
    calentando = true;
  }
  digitalWrite(PIN_CALEFACTOR, NIVEL_ON);  // LOW con lógica negada
}

void actualizarSalida(unsigned long ahora) {
  if (enBajada || falla || !HABILITAR_DRIVER || !calentando) {
    digitalWrite(PIN_CALEFACTOR, NIVEL_OFF);
    return;
  }

  if (ahora - inicioCalentamiento >= MAX_CALENTAMIENTO_MS) {
    falla = true;
    estado = ERROR_FALLA;
    apagarCalefactor();
    Serial.println("# FALLA: tiempo maximo de calentamiento excedido sin llegar a 50 C.");
    return;
  }

  digitalWrite(PIN_CALEFACTOR, NIVEL_ON);
}

void imprimirEncabezadoCSV() {
  Serial.println("fase,punto,muestra,objetivo_C,Temp_MAX6675_C,V_ADC_V,R_NTC_ohm");
}

void imprimirResumenPunto(int puntoNum) {
  int n = 0;
  double sumT = 0.0, sumV = 0.0, sumR = 0.0;
  float obj = 0.0f;
  uint8_t fase = FASE_SUBIDA;

  for (int i = 0; i < totalRegistros; i++) {
    if (registros[i].puntoNum == puntoNum) {
      fase = registros[i].fase;
      obj = registros[i].objetivoC;
      sumT += registros[i].tempRefC;
      sumV += registros[i].vAdc;
      sumR += registros[i].rNtc;
      n++;
    }
  }

  if (n == 0) return;

  double meanT = sumT / n;
  double meanV = sumV / n;
  double meanR = sumR / n;

  double varT = 0.0, varR = 0.0;
  if (n > 1) {
    for (int i = 0; i < totalRegistros; i++) {
      if (registros[i].puntoNum == puntoNum) {
        double dT = registros[i].tempRefC - meanT;
        double dR = registros[i].rNtc - meanR;
        varT += dT * dT;
        varR += dR * dR;
      }
    }
    varT /= (n - 1);
    varR /= (n - 1);
  }

  Serial.print("# RESUMEN_PUNTO,fase=");
  Serial.print(nombreFase(fase));
  Serial.print(",p=");
  Serial.print(puntoNum);
  Serial.print(",n=");
  Serial.print(n);
  Serial.print(",obj_C=");
  Serial.print(obj, 1);
  Serial.print(",T_media_C=");
  Serial.print(meanT, 3);
  Serial.print(",T_std_C=");
  Serial.print(sqrt(varT), 3);
  Serial.print(",V_media_V=");
  Serial.print(meanV, 4);
  Serial.print(",R_media_ohm=");
  Serial.print(meanR, 2);
  Serial.print(",R_std_ohm=");
  Serial.print(sqrt(varR), 2);
  if (fabs(meanT - obj) > 1.5) {
    Serial.print(fase == FASE_SUBIDA ? ",AVISO=desvio_subida" : ",AVISO=desvio_bajada");
  }
  Serial.println();
}

// filtroFase: FASE_SUBIDA (0), FASE_BAJADA (1), o -1 para todos los datos
ResultadoAjuste calcularRegresion(int filtroFase) {
  ResultadoAjuste res = {0, false, 0.0, 0.0, NAN, NAN};

  double sx = 0.0, sy = 0.0;
  for (int i = 0; i < totalRegistros; i++) {
    if (filtroFase != -1 && registros[i].fase != filtroFase) continue;
    double x = log((double)registros[i].rNtc);
    double tempK = (double)registros[i].tempRefC + 273.15;
    double y = (1.0 / tempK) - (1.0 / T0_K);
    sx += x;
    sy += y;
    res.n++;
  }

  if (res.n < 2) return res;

  double mx = sx / res.n;
  double my = sy / res.n;

  double sxx = 0.0, sxy = 0.0, syy = 0.0;
  for (int i = 0; i < totalRegistros; i++) {
    if (filtroFase != -1 && registros[i].fase != filtroFase) continue;
    double dx = log((double)registros[i].rNtc) - mx;
    double tempK = (double)registros[i].tempRefC + 273.15;
    double dy = ((1.0 / tempK) - (1.0 / T0_K)) - my;
    sxx += dx * dx;
    sxy += dx * dy;
    syy += dy * dy;
  }

  if (sxx < 1e-9) return res;

  double m = sxy / sxx;
  double b = my - m * mx;
  if (m <= 1e-5 || m >= 1e-2) return res;

  double logR0 = -b / m;
  if (!isfinite(logR0) || logR0 <= 0.0 || logR0 >= 20.0) return res;

  res.betaK = 1.0 / m;
  res.r0Ohm = exp(logR0);

  double ssRes = 0.0;
  double sumErr2C = 0.0;
  int nRmse = 0;
  for (int i = 0; i < totalRegistros; i++) {
    if (filtroFase != -1 && registros[i].fase != filtroFase) continue;
    double x = log((double)registros[i].rNtc);
    double tempK = (double)registros[i].tempRefC + 273.15;
    double y = (1.0 / tempK) - (1.0 / T0_K);
    double yPred = m * x + b;
    double errY = y - yPred;
    ssRes += errY * errY;

    double invT = (1.0 / T0_K) + yPred;
    if (invT > 0.0) {
      double tPredC = (1.0 / invT) - 273.15;
      double errC = tPredC - (double)registros[i].tempRefC;
      sumErr2C += errC * errC;
      nRmse++;
    }
  }

  res.r2 = (syy > 0.0) ? (1.0 - ssRes / syy) : NAN;
  res.rmseC = (nRmse > 0) ? sqrt(sumErr2C / nRmse) : NAN;
  res.valido = true;
  return res;
}

void imprimirAjuste(const char* etiqueta, const ResultadoAjuste &res) {
  Serial.print("# AJUSTE_");
  Serial.print(etiqueta);
  Serial.print(" (n=");
  Serial.print(res.n);
  Serial.print("): ");
  if (!res.valido) {
    Serial.println("datos insuficientes o fuera de rango.");
    return;
  }
  Serial.print("Beta_K=");
  Serial.print(res.betaK, 2);
  Serial.print(", R0_25C_ohm=");
  Serial.print(res.r0Ohm, 2);
  Serial.print(", R2=");
  Serial.print(res.r2, 6);
  Serial.print(", RMSE_C=");
  Serial.println(res.rmseC, 3);
}

void imprimirResultadosFinales() {
  Serial.println("# === CALIBRACION COMPLETADA (SUBIDA Y BAJADA) ===");
  Serial.print("# Total muestras anotadas: ");
  Serial.println(totalRegistros);

  imprimirAjuste("SUBIDA", calcularRegresion(FASE_SUBIDA));
  imprimirAjuste("BAJADA", calcularRegresion(FASE_BAJADA));
  imprimirAjuste("COMBINADO", calcularRegresion(-1));
  Serial.println("# Comandos: 't' reimprimir tabla completa, 'r' reiniciar.");
}

void imprimirTablaCompleta() {
  Serial.println("# === TABLA COMPLETA REGISTRADA ===");
  imprimirEncabezadoCSV();
  for (int i = 0; i < totalRegistros; i++) {
    const Muestra &m = registros[i];
    Serial.print(nombreFase(m.fase));
    Serial.print(',');
    Serial.print(m.puntoNum);
    Serial.print(',');
    Serial.print(m.muestraNum);
    Serial.print(',');
    Serial.print(m.objetivoC, 2);
    Serial.print(',');
    Serial.print(m.tempRefC, 2);
    Serial.print(',');
    Serial.print(m.vAdc, 4);
    Serial.print(',');
    Serial.println(m.rNtc, 2);
  }

  for (int p = 1; p <= NUM_PUNTOS; p++) {
    imprimirResumenPunto(p);
  }
  if (totalRegistros >= 2) {
    imprimirResultadosFinales();
  }
}

void avanzarAlSiguientePunto() {
  muestrasEnPunto = 0;
  indicePunto++;

  if (indicePunto >= NUM_PUNTOS) {
    estado = COMPLETADO;
    enBajada = true;
    apagarCalefactor();
    imprimirResultadosFinales();
    return;
  }

  const PuntoObjetivo &sig = PUNTOS[indicePunto];
  if (sig.fase == FASE_BAJADA) {
    enBajada = true;
    apagarCalefactor();
    estado = ESPERANDO_BAJADA;
  } else {
    // En subida NO se apaga el calefactor: sigue en LOW continuo hasta 50 °C
    estado = ESPERANDO_SUBIDA;
  }

  Serial.print("# Avanzando al punto ");
  Serial.print(indicePunto + 1);
  Serial.print("/");
  Serial.print(NUM_PUNTOS);
  Serial.print(" [");
  Serial.print(nombreFase(sig.fase));
  Serial.print("] (");
  Serial.print(sig.tempC, 1);
  Serial.println(" C)");
}

void reiniciarCalibracion() {
  apagarCalefactor();
  falla = false;
  enBajada = false;
  estado = ESPERANDO_SUBIDA;
  indicePunto = 0;
  muestrasEnPunto = 0;
  totalRegistros = 0;
  inicioCalentamiento = 0;
  ultimoMsgEstado = 0;

  Serial.println("# === CALIBRACION LOGICA NEGADA (SUBIDA 25->50 C, BAJADA 45->25 C) ===");
  Serial.println("# Actuador continuo: ON = LOW hasta 50 C, OFF = HIGH fijo en toda la bajada.");
  Serial.println("# Comandos: 'r' reiniciar | 's' saltar punto actual | 't' imprimir tabla");
  imprimirEncabezadoCSV();
  Serial.print("# Punto 1/");
  Serial.print(NUM_PUNTOS);
  Serial.print(" [SUBIDA] objetivo: ");
  Serial.print(PUNTOS[0].tempC, 1);
  Serial.println(" C");
}

void setup() {
  // Escribir NIVEL_OFF (HIGH) ANTES de pinMode evita un pulso LOW breve al arrancar
  digitalWrite(PIN_CALEFACTOR, NIVEL_OFF);
  pinMode(PIN_CALEFACTOR, OUTPUT);
  apagarCalefactor();

  Serial.begin(115200);
  delay(1500);  // Da tiempo al puerto USB nativo del ESP32-S3

  pinMode(PIN_SCK, OUTPUT);
  pinMode(PIN_CS, OUTPUT);
  pinMode(PIN_SO, INPUT);
  digitalWrite(PIN_SCK, LOW);
  digitalWrite(PIN_CS, HIGH);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_ADC, ADC_11db);

  reiniciarCalibracion();
}

void loop() {
  unsigned long ahora = millis();
  actualizarSalida(ahora);

  while (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 'r' || cmd == 'R') {
      reiniciarCalibracion();
    } else if (cmd == 't' || cmd == 'T') {
      imprimirTablaCompleta();
    } else if ((cmd == 's' || cmd == 'S') &&
               estado != COMPLETADO && estado != ERROR_FALLA) {
      Serial.print("# Punto ");
      Serial.print(indicePunto + 1);
      Serial.println(" omitido por el usuario.");
      avanzarAlSiguientePunto();
    }
  }

  if (estado == COMPLETADO || estado == ERROR_FALLA) {
    apagarCalefactor();
    return;
  }

  if (ahora - ultimaMedicion < INTERVALO_MS) return;
  ultimaMedicion = ahora;

  float referencia = NAN;
  bool termoparValido = leerMAX6675(referencia);
  termoparValido = termoparValido && referencia >= 5.0f && referencia <= 60.0f;

  float voltaje = leerVoltaje();
  bool adcSaturado = voltaje >= V_ADC_MAX_SEGURA;

  if (!termoparValido || adcSaturado || referencia >= TEMP_CORTE_EMERGENCIA_C) {
    falla = true;
    estado = ERROR_FALLA;
    apagarCalefactor();
    Serial.print("# FALLA: termoparValido=");
    Serial.print(termoparValido ? 1 : 0);
    Serial.print(", T=");
    Serial.print(referencia, 2);
    Serial.print(" C, V_ADC=");
    Serial.println(voltaje, 3);
    return;
  }

  float rNTC = NAN;
  bool rValida = calcularResistenciaNTC(voltaje, rNTC);

  FaseCal faseActual = PUNTOS[indicePunto].fase;
  float objetivo = PUNTOS[indicePunto].tempC;

  // Al tocar 50 °C: apaga permanentemente (HIGH) y comienza a anotar las 30 muestras del pico
  if (!enBajada && referencia >= TEMP_APAGADO_ACTUADOR_C) {
    enBajada = true;
    apagarCalefactor();

    if (faseActual == FASE_SUBIDA && objetivo < TEMP_APAGADO_ACTUADOR_C) {
      if (muestrasEnPunto > 0) {
        imprimirResumenPunto(indicePunto + 1);
      }
      for (int k = indicePunto; k < NUM_PUNTOS; k++) {
        if (PUNTOS[k].fase == FASE_SUBIDA &&
            PUNTOS[k].tempC >= TEMP_APAGADO_ACTUADOR_C) {
          indicePunto = k;
          break;
        }
      }
      faseActual = PUNTOS[indicePunto].fase;
      objetivo = PUNTOS[indicePunto].tempC;
    }

    estado = CAPTURANDO;
    muestrasEnPunto = 0;
    Serial.println("# 50 C alcanzados: actuador APAGADO fijo (HIGH). Anotando 30 muestras del pico...");
  }

  switch (estado) {
    case ESPERANDO_SUBIDA:
      // Mantiene encendido continuo (LOW) desde el primer ciclo válido hasta 50 °C
      encenderCalefactor(ahora);
      if (objetivo < TEMP_APAGADO_ACTUADOR_C && referencia >= objetivo) {
        estado = CAPTURANDO;
        muestrasEnPunto = 0;
        Serial.print("# Punto ");
        Serial.print(indicePunto + 1);
        Serial.print(" [SUBIDA] (");
        Serial.print(objetivo, 1);
        Serial.println(" C): anotando 30 muestras mientras sigue calentando...");
      }
      break;

    case ESPERANDO_BAJADA:
      apagarCalefactor();
      if (referencia <= objetivo) {
        estado = CAPTURANDO;
        muestrasEnPunto = 0;
        Serial.print("# Punto ");
        Serial.print(indicePunto + 1);
        Serial.print(" [BAJADA] (");
        Serial.print(objetivo, 1);
        Serial.println(" C): anotando 30 muestras mientras enfria...");
      }
      break;

    case CAPTURANDO:
      if (enBajada) {
        apagarCalefactor();
      } else {
        encenderCalefactor(ahora);
      }

      if (rValida && totalRegistros < MAX_TOTAL_MUESTRAS) {
        Muestra &m = registros[totalRegistros];
        m.fase = faseActual;
        m.puntoNum = indicePunto + 1;
        m.muestraNum = muestrasEnPunto + 1;
        m.objetivoC = objetivo;
        m.tempRefC = referencia;
        m.vAdc = voltaje;
        m.rNtc = rNTC;

        Serial.print(nombreFase(m.fase));
        Serial.print(',');
        Serial.print(m.puntoNum);
        Serial.print(',');
        Serial.print(m.muestraNum);
        Serial.print(',');
        Serial.print(m.objetivoC, 2);
        Serial.print(',');
        Serial.print(m.tempRefC, 2);
        Serial.print(',');
        Serial.print(m.vAdc, 4);
        Serial.print(',');
        Serial.println(m.rNtc, 2);

        totalRegistros++;
        muestrasEnPunto++;

        if (muestrasEnPunto >= MUESTRAS_POR_PUNTO) {
          imprimirResumenPunto(indicePunto + 1);
          avanzarAlSiguientePunto();
        }
      }
      break;

    default:
      apagarCalefactor();
      break;
  }

  actualizarSalida(millis());

  if (estado != CAPTURANDO && estado != COMPLETADO &&
      ahora - ultimoMsgEstado >= 1000) {
    ultimoMsgEstado = ahora;
    Serial.print("# Estado=");
    Serial.print(estado == ESPERANDO_SUBIDA ? "ESPERANDO_SUBIDA" : "ESPERANDO_BAJADA");
    Serial.print(", fase=");
    Serial.print(nombreFase(faseActual));
    Serial.print(", obj=");
    Serial.print(objetivo, 1);
    Serial.print(" C, T_MAX6675=");
    Serial.print(referencia, 2);
    Serial.print(" C, V_ADC=");
    Serial.print(voltaje, 3);
    Serial.print(" V, R_NTC=");
    Serial.print(rValida ? rNTC : NAN, 1);
    Serial.print(" ohm, calefactor=");
    Serial.println((calentando && !enBajada) ? "ON(LOW)" : "OFF(HIGH)");
  }
}
