#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <PubSubClient.h>
#include <math.h>

const char* AP_SSID = "Colicosnt-Banda";
const char* AP_PASS = "banda1234";

const char* WIFI_SSID = "iPhone de Paulina";
const char* WIFI_PASS = "123456.8";

const char* MQTT_HOST = "broker.hivemq.com";
const uint16_t MQTT_PORT = 1883;
const char* MQTT_BASE = "colicosnt/banda-proyectosensores";

WiFiClient netClient;
PubSubClient mqtt(netClient);
uint32_t lastMqttTry = 0, lastMqttPub = 0;

IPAddress local_IP(192, 168, 4, 1);
IPAddress gateway(192, 168, 4, 1);
IPAddress subnet(255, 255, 255, 0);

const int PIN_LED = 48;
const int PIN_BTN = 0;
const int PIN_M1 = 4;
const int PIN_M2 = 6;

const uint8_t DUTY_VIB[4] = {0, 70, 110, 140};
const uint32_t VIB_KICK_MS = 50;

const bool SIMULAR = true;
const float SIM_AMB = 25.0f;
const float SIM_GAIN = 35.0f;
const float SIM_TAU = 90.0f;
float simT = 25.0f;
bool simFalla = false;

const float TEMP_FIJA = 42.0f;
const float T_CUTOFF = 47.0f;
const uint32_t AUTO_OFF_MS = 30UL * 60UL * 1000UL;

float Kp = 40.0f, Ki = 0.4f, Kd = 0.0f;
const float TS = 1.0f;

WebServer server(80);
float tempC = 25.0f, setpoint = TEMP_FIJA, integ = 0.0f, prevErr = 0.0f;
bool sensorOK = true, heaterOn = false;
uint8_t heaterDuty = 0;
int vibLevel = 0;
uint32_t heaterStart = 0, lastCtl = 0;
const char* aviso = "";

const int LOG_N = 1800;
float logT[LOG_N], logS[LOG_N];
uint8_t logP[LOG_N];
uint32_t logCount = 0;

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="es"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="theme-color" content="#bea5a5">
<title>Colicosn’t</title>
<style>
:root{--bg:#f4f0ef;--band:#ebe4e2;--card:#fff;--ink:#2e2d2b;--mute:#7b7470;--line:#e4dcda;--mauve:#bea5a5;--on-mauve:#2e2d2b;--heat:#a8434f;--ok:#4f7a5a;--warn:#a5651a}
@media(prefers-color-scheme:dark){:root{--bg:#1f1d1c;--band:#2b2827;--card:#2a2827;--ink:#f1ecea;--mute:#a79f9b;--line:#3b3836;--mauve:#bea5a5;--on-mauve:#2e2d2b;--heat:#e2828c;--ok:#7fb48b;--warn:#e0b45c}}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.4 "Avenir Next","Montserrat","Segoe UI",system-ui,sans-serif}
main{max-width:30rem;margin:0 auto;padding:1rem 1rem 2.5rem}
.top{display:flex;justify-content:space-between;align-items:center;background:var(--band);border-radius:22px;padding:1.4rem 1.4rem 1.3rem}
h1{margin:0;font-size:2.5rem;line-height:1;font-weight:800;letter-spacing:-.03em}
.top p{margin:.45rem 0 0;font-size:1rem;font-weight:300;letter-spacing:.06em;color:var(--mute)}
.star{width:3.6rem;height:3.6rem;flex:none}
.state{display:flex;justify-content:space-between;align-items:center;margin-top:1.4rem}
.pill{font-size:.85rem;padding:.3rem .8rem;border-radius:99px;background:var(--line);color:var(--mute)}
.pill.on{background:var(--heat);color:#fff}.pill.ok{background:var(--ok);color:#fff}
.reading{padding:.4rem 0 .6rem}
.big{font-size:5.4rem;font-weight:200;line-height:1;font-variant-numeric:tabular-nums}
.big small{font-size:1.6rem;color:var(--mute);margin-left:.2rem;font-weight:300}
.sub{margin:.5rem 0 0;color:var(--mute)}
.sub b{color:var(--ink);font-weight:600;font-variant-numeric:tabular-nums}
section.card{background:var(--card);border:1px solid var(--line);border-radius:16px;padding:1rem;margin-top:1rem}
h2{font-size:.95rem;margin:0 0 .7rem;font-weight:600;color:var(--mute)}
button{font:inherit;color:var(--ink);background:var(--bg);border:1px solid var(--line);border-radius:12px;padding:.7rem 1rem;min-height:3rem;cursor:pointer}
button:focus-visible{outline:2px solid var(--heat);outline-offset:2px}
.wide{width:100%}
.wide.active{background:var(--heat);border-color:var(--heat);color:#fff}
.seg{display:grid;grid-template-columns:repeat(4,1fr);gap:.4rem}
.seg button{padding:.7rem .2rem}
.seg button.active{background:var(--mauve);border-color:var(--mauve);color:var(--on-mauve);font-weight:600}
canvas{width:100%;height:auto;display:block}
#aviso{display:none;margin-top:1rem;padding:.7rem .9rem;border-radius:12px;border:1px solid var(--warn);color:var(--warn)}
a{color:var(--heat)}
.foot{margin:.7rem 0 0;font-size:.9rem;color:var(--mute)}
</style></head><body><main>
<header class="top">
  <div><h1>Colicosn’t</h1><p>Banda anticólicos</p></div>
  <svg class="star" viewBox="0 0 100 100" aria-hidden="true"><polygon points="50,4 61,37 96,37 68,58 79,92 50,71 21,92 32,58 4,37 39,37" fill="#bea5a5"/></svg>
</header>
<div class="state"><span id="estado" class="pill">Conectando…</span></div>
<div class="reading">
  <div class="big"><span id="temp">--.-</span><small>°C</small></div>
  <p class="sub">Temperatura fija en <b id="set">--</b> °C</p>
  <p class="sub">Potencia del calefactor <b id="pwm">0</b> %</p>
</div>
<div id="aviso" role="alert"></div>
<section class="card"><h2>Calor</h2>
  <button class="wide" id="calor">Encender calor</button>
  <p class="foot" id="resta"></p>
</section>
<section class="card"><h2>Masaje</h2>
  <div class="seg">
    <button data-n="0">Apagado</button><button data-n="1">Suave</button>
    <button data-n="2">Medio</button><button data-n="3">Fuerte</button>
  </div>
</section>
<section class="card"><h2>Temperatura, últimos 5 minutos</h2>
  <canvas id="graf" width="600" height="240"></canvas>
</section>
<p class="foot"><a href="/log.csv">Descargar registro (CSV)</a></p>
</main>
<script>
const $=id=>document.getElementById(id);
const MAXH=300;
let S=null,H=[];
async function api(p){
  try{const r=await fetch(p,{cache:'no-store'});S=await r.json();
    if(S.temp!==null){H.push({t:S.temp,s:S.set});if(H.length>MAXH)H.shift();}
  }catch(e){S=null;}
  render();
}
function render(){
  const el=$('estado');
  if(!S){el.textContent='Sin conexión';el.className='pill';return;}
  $('temp').textContent=S.temp===null?'--.-':S.temp.toFixed(1);
  $('set').textContent=S.set.toFixed(1);
  $('pwm').textContent=S.pwm;
  if(!S.heater){el.textContent='Calor apagado';el.className='pill';}
  else if(S.temp!==null&&Math.abs(S.temp-S.set)<=0.5){el.textContent='En temperatura';el.className='pill ok';}
  else{el.textContent='Calentando';el.className='pill on';}
  const b=$('calor');b.textContent=S.heater?'Apagar calor':'Encender calor';b.classList.toggle('active',S.heater);
  document.querySelectorAll('[data-n]').forEach(x=>x.classList.toggle('active',+x.dataset.n===S.vib));
  const a=$('aviso');a.style.display=S.aviso?'block':'none';a.textContent=S.aviso;
  $('resta').textContent=S.heater?'Se apaga solo en '+Math.ceil(S.resta/60)+' min.':'';
  draw();
}
function draw(){
  const c=$('graf'),x=c.getContext('2d'),w=c.width,h=c.height,css=getComputedStyle(document.documentElement);
  x.clearRect(0,0,w,h);
  if(H.length<2)return;
  let lo=Math.min(...H.map(p=>Math.min(p.t,p.s))),hi=Math.max(...H.map(p=>Math.max(p.t,p.s)));
  lo=Math.floor(lo-1);hi=Math.ceil(hi+1);if(hi-lo<6)hi=lo+6;
  const X=i=>44+(w-56)*(i+MAXH-H.length)/(MAXH-1),Y=v=>h-24-(h-40)*(v-lo)/(hi-lo);
  x.font='20px system-ui';x.fillStyle=css.getPropertyValue('--mute');x.strokeStyle=css.getPropertyValue('--line');x.lineWidth=1;
  for(let v=lo;v<=hi;v+=Math.ceil((hi-lo)/4)){x.beginPath();x.moveTo(44,Y(v));x.lineTo(w-8,Y(v));x.stroke();x.fillText(v,4,Y(v)+6);}
  x.setLineDash([8,6]);x.strokeStyle=css.getPropertyValue('--mute');x.beginPath();
  H.forEach((p,i)=>i?x.lineTo(X(i),Y(p.s)):x.moveTo(X(i),Y(p.s)));x.stroke();
  x.setLineDash([]);x.strokeStyle=css.getPropertyValue('--heat');x.lineWidth=3;x.beginPath();
  H.forEach((p,i)=>i?x.lineTo(X(i),Y(p.t)):x.moveTo(X(i),Y(p.t)));x.stroke();
}
$('calor').onclick=()=>S&&api('/api/calor?on='+(S.heater?0:1));
document.querySelectorAll('[data-n]').forEach(b=>b.onclick=()=>api('/api/vib?n='+b.dataset.n));
api('/api/estado');setInterval(()=>api('/api/estado'),1000);
</script></body></html>
)rawliteral";

float readTempC() {
  if (SIMULAR) {
    if (simFalla) return NAN;
    simT += ((SIM_AMB + SIM_GAIN * heaterDuty / 255.0f) - simT) / SIM_TAU * TS;
    return simT + random(-50, 51) / 1000.0f;
  }
  return NAN;
}

void setVib(int lvl) {
  lvl = constrain(lvl, 0, 3);
  if (lvl > 0 && vibLevel == 0) {
    ledcWrite(PIN_M1, DUTY_VIB[3]);
    ledcWrite(PIN_M2, DUTY_VIB[3]);
    delay(VIB_KICK_MS);
  }
  ledcWrite(PIN_M1, DUTY_VIB[lvl]);
  ledcWrite(PIN_M2, DUTY_VIB[lvl]);
  vibLevel = lvl;
}

void handleButton() {
  static bool last = true;
  static uint32_t t0 = 0;
  bool s = digitalRead(PIN_BTN);
  if (last && !s && millis() - t0 > 250) {
    t0 = millis();
    setVib((vibLevel + 1) % 4);
  }
  last = s;
}

void controlStep() {
  float t = readTempC();
  sensorOK = !isnan(t);
  if (sensorOK) tempC = t;

  if (heaterOn && !sensorOK) {
    heaterOn = false;
    aviso = "Sensor desconectado: calor apagado";
  }
  if (heaterOn && tempC >= T_CUTOFF) {
    heaterOn = false;
    aviso = "Sobretemperatura: calor apagado";
  }
  if (heaterOn && millis() - heaterStart >= AUTO_OFF_MS) {
    heaterOn = false;
    aviso = "Tiempo máximo cumplido: calor apagado";
  }

  if (heaterOn) {
    float err = setpoint - tempC;
    float u = Kp * err + integ + Kd * (err - prevErr) / TS;
    bool sat = (u > 255 && err > 0) || (u < 0 && err < 0);
    if (!sat) integ += Ki * err * TS;
    integ = constrain(integ, 0.0f, 255.0f);
    prevErr = err;
    heaterDuty = (uint8_t)constrain(u, 0.0f, 255.0f);
  } else {
    heaterDuty = 0;
    integ = 0;
    prevErr = 0;
  }

  ledcWrite(PIN_LED, heaterDuty);

  uint32_t k = logCount % LOG_N;
  logT[k] = sensorOK ? tempC : NAN;
  logS[k] = setpoint;
  logP[k] = heaterDuty;
  logCount++;
}

void buildState(char* buf, size_t n) {
  char tbuf[16];
  if (sensorOK) snprintf(tbuf, sizeof(tbuf), "%.2f", tempC);
  else snprintf(tbuf, sizeof(tbuf), "null");

  uint32_t resta = heaterOn ? (AUTO_OFF_MS - (millis() - heaterStart)) / 1000 : 0;

  snprintf(buf, n,
           "{\"temp\":%s,\"set\":%.1f,\"pwm\":%d,\"heater\":%s,\"vib\":%d,\"aviso\":\"%s\",\"resta\":%lu}",
           tbuf, setpoint, heaterDuty * 100 / 255, heaterOn ? "true" : "false", vibLevel, aviso, (unsigned long)resta);
}

void sendState() {
  char buf[256];
  buildState(buf, sizeof(buf));
  server.send(200, "application/json", buf);
}

void setHeater(bool on) {
  aviso = "";
  if (on && !sensorOK) aviso = "No se puede encender: sensor desconectado";
  else if (on && tempC >= T_CUTOFF - 3.0f) aviso = "Espera a que baje la temperatura";
  else {
    if (on && !heaterOn) {
      heaterStart = millis();
      integ = 0;
      prevErr = 0;
    }
    heaterOn = on;
  }
}

void handleHeater() {
  setHeater(server.arg("on") == "1");
  sendState();
}

String topic(const char* suf) {
  return String(MQTT_BASE) + suf;
}

void mqttCallback(char* tp, byte* payload, unsigned int len) {
  String msg;
  for (unsigned int i = 0; i < len; i++) msg += (char)payload[i];
  msg.trim();
  msg.toLowerCase();
  String t = String(tp);

  Serial.print("MQTT recibido -> ");
  Serial.print(t);
  Serial.print(" = ");
  Serial.println(msg);

  if (t == topic("/cmd/calor")) {
    if (msg == "encendido" || msg == "1") setHeater(true);
    else if (msg == "apagado" || msg == "0") setHeater(false);
    else {
      Serial.println("Comando de calor no valido (usa: encendido o apagado)");
      return;
    }
    Serial.print("Calor: ");
    Serial.println(heaterOn ? "ENCENDIDO" : "APAGADO");
  }
  else if (t == topic("/cmd/vib")) {
    int n = -1;
    if (msg == "apagado" || msg == "0") n = 0;
    else if (msg == "suave" || msg == "1") n = 1;
    else if (msg == "medio" || msg == "2") n = 2;
    else if (msg == "fuerte" || msg == "3") n = 3;

    if (n < 0) {
      Serial.println("Comando de vibracion no valido (usa: apagado, suave, medio o fuerte)");
      return;
    }

    setVib(n);
    const char* nombres[4] = {"APAGADO", "SUAVE", "MEDIO", "FUERTE"};
    Serial.print("Vibracion: ");
    Serial.println(nombres[vibLevel]);
  }
}

void mqttStep() {
  if (WiFi.getMode() == WIFI_AP || WiFi.status() != WL_CONNECTED) return;

  if (!mqtt.connected()) {
    if (millis() - lastMqttTry < 5000) return;
    lastMqttTry = millis();

    String id = "colicosnt-" + String((uint32_t)ESP.getEfuseMac(), HEX);
    String lwt = topic("/disponible");

    if (mqtt.connect(id.c_str(), nullptr, nullptr, lwt.c_str(), 0, true, "offline")) {
      mqtt.publish(lwt.c_str(), "online", true);
      mqtt.subscribe(topic("/cmd/calor").c_str());
      mqtt.subscribe(topic("/cmd/vib").c_str());
      Serial.println("MQTT conectado");
    } else {
      Serial.print("MQTT fallo, rc=");
      Serial.println(mqtt.state());
      return;
    }
  }

  mqtt.loop();

  if (millis() - lastMqttPub >= 2000) {
    lastMqttPub = millis();
    char buf[256];
    buildState(buf, sizeof(buf));
    mqtt.publish(topic("/estado").c_str(), buf);

    if (sensorOK) {
      char tb[12];
      snprintf(tb, sizeof(tb), "%.2f", tempC);
      mqtt.publish(topic("/temp").c_str(), tb);
    }
  }
}

void handleVib() {
  if (server.hasArg("n")) setVib(server.arg("n").toInt());
  sendState();
}

void handleFalla() {
  simFalla = server.arg("on") == "1";
  sendState();
}

void handleCsv() {
  server.sendHeader("Content-Disposition", "attachment; filename=registro_banda.csv");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "");
  server.sendContent("t_s,temp_C,objetivo_C,potencia_pct\n");

  uint32_t n = logCount < (uint32_t)LOG_N ? logCount : (uint32_t)LOG_N;
  String chunk;
  chunk.reserve(1100);

  for (uint32_t i = 0; i < n; i++) {
    uint32_t seq = logCount - n + i, k = seq % LOG_N;
    chunk += String(seq) + ",";

    if (!isnan(logT[k])) chunk += String(logT[k], 2);

    chunk += "," + String(logS[k], 1) + "," + String(logP[k] * 100 / 255) + "\n";

    if (chunk.length() > 900) {
      server.sendContent(chunk);
      chunk = "";
    }
  }

  if (chunk.length()) server.sendContent(chunk);
  server.sendContent("");
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_BTN, INPUT_PULLUP);

  ledcAttach(PIN_LED, 1000, 8);
  ledcWrite(PIN_LED, 0);

  ledcAttach(PIN_M1, 1000, 8);
  ledcAttach(PIN_M2, 1000, 8);
  ledcWrite(PIN_M1, 0);
  ledcWrite(PIN_M2, 0);

  WiFi.mode(WIFI_STA);
  if (strlen(WIFI_SSID) > 0) WiFi.begin(WIFI_SSID, WIFI_PASS);

  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(250);

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Conectado. Abre http://");
    Serial.println(WiFi.localIP());
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    Serial.print("Red propia. Conéctate a ");
    Serial.print(AP_SSID);
    Serial.print(" y abre http://");
    Serial.println(WiFi.softAPIP());
  }

  WiFi.setSleep(false);

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(mqttCallback);
  mqtt.setBufferSize(384);

  MDNS.begin("banda");

  server.on("/", []() {
    server.send(200, "text/html; charset=utf-8", INDEX_HTML);
  });

  server.on("/api/estado", sendState);
  server.on("/api/calor", handleHeater);
  server.on("/api/vib", handleVib);
  server.on("/api/falla", handleFalla);
  server.on("/log.csv", handleCsv);

  server.begin();
  lastCtl = millis();
}

void loop() {
  server.handleClient();
  handleButton();
  mqttStep();

  uint32_t now = millis();

  if (now - lastCtl >= 1000) {
    lastCtl = now;
    controlStep();
  }
}
