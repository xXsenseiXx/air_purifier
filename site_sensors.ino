/*
 * ═══════════════════════════════════════════════════════════
 *  Air Quality Station — ESP32  (v2 – offline-safe SVG gauges)
 *  Fix: removed Chart.js CDN → pure SVG arcs, zero dependencies
 * ═══════════════════════════════════════════════════════════
 *
 *  Libraries needed (Library Manager):
 *    Adafruit HTU21DF Library · Adafruit PM25 AQI Sensor · Adafruit BusIO
 *
 *  Wiring:
 *    HTU21D  → I2C  (SDA=21, SCL=22)
 *    PMS5003 → UART2 (RX=16, TX=17)   sensor-TX → ESP32-RX
 *    Peltier MOSFET gate → GPIO 25
 *    Intake  MOSFET gate → GPIO 26
 *
 *  Connect: Wi-Fi "AirQuality-Station" / "12345678"
 *  Open:    http://192.168.4.1
 */

#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include "Adafruit_HTU21DF.h"
#include "Adafruit_PM25AQI.h"

// ── Wi-Fi AP credentials ─────────────────────────────────────────────────────
const char* AP_SSID = "AirQuality-Station";
const char* AP_PASS = "12345678";

// ── MOSFET pins ───────────────────────────────────────────────────────────────
#define PIN_PELTIER_FAN  25
#define PIN_INTAKE_FAN   26

// ── Sensors ───────────────────────────────────────────────────────────────────
Adafruit_HTU21DF htu;
HardwareSerial   pmSerial(2);
Adafruit_PM25AQI aqi;

// ── Web server ────────────────────────────────────────────────────────────────
WebServer server(80);

// ── Global state ──────────────────────────────────────────────────────────────
volatile float g_temp    = 0.0f;
volatile float g_hum     = 0.0f;
volatile int   g_pm25    = 0;
volatile bool  g_dustOk  = false;
volatile bool  g_peltier = false;
volatile bool  g_intake  = false;

// ═══════════════════════════════════════════════════════════════════════════════
//  HTML — 100 % self-contained, no CDN, no internet required
//  Gauges are drawn with SVG <path> arcs computed in vanilla JS
// ═══════════════════════════════════════════════════════════════════════════════
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Air Quality Station</title>
<style>
  :root {
    --bg:     #0d1117;
    --card:   #161b22;
    --border: #21262d;
    --border2:#2d333b;
    --accent: #58a6ff;
    --green:  #3fb950;
    --red:    #f85149;
    --yellow: #d29922;
    --orange: #db6d28;
    --purple: #bc8cff;
    --text:   #c9d1d9;
    --muted:  #6e7681;
    --r:      14px;
  }
  *, *::before, *::after { box-sizing: border-box; margin: 0; padding: 0; }

  body {
    background: var(--bg);
    color: var(--text);
    font-family: -apple-system, 'Segoe UI', system-ui, sans-serif;
    min-height: 100vh;
    padding: 20px 14px 40px;
  }

  /* ── Header ── */
  header {
    display: flex; align-items: center; justify-content: center;
    gap: 10px; margin-bottom: 26px;
  }
  h1 {
    font-size: 1.1rem; font-weight: 700;
    letter-spacing: 3px; text-transform: uppercase;
    color: var(--accent);
  }

  /* ── Section label ── */
  .lbl {
    max-width: 820px; margin: 0 auto 10px;
    font-size: 0.6rem; letter-spacing: 2.5px;
    text-transform: uppercase; color: var(--muted);
  }

  /* ── Sensor grid ── */
  .grid {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(190px, 1fr));
    gap: 12px; max-width: 820px; margin: 0 auto 20px;
  }
  .card {
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: var(--r);
    padding: 18px 12px 14px;
    display: flex; flex-direction: column;
    align-items: center; gap: 4px;
  }
  .card-title {
    font-size: 0.6rem; letter-spacing: 2.5px;
    text-transform: uppercase; color: var(--muted); font-weight: 600;
    margin-bottom: 6px;
  }

  /* ── SVG gauge ── */
  .gauge svg { display: block; overflow: visible; }
  .gauge-unit {
    font-size: 0.6rem; letter-spacing: 2px;
    text-transform: uppercase; color: var(--muted); margin-top: 2px;
  }

  /* ── AQI badge ── */
  .badge {
    font-size: 0.58rem; font-weight: 700;
    letter-spacing: 1.5px; text-transform: uppercase;
    padding: 3px 10px; border-radius: 20px;
    border: 1px solid transparent;
    background: #21262d; color: var(--muted);
    transition: all .4s;
  }

  /* ── Controls ── */
  .ctrl-grid {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(180px, 1fr));
    gap: 12px; max-width: 820px; margin: 0 auto;
  }
  .ctrl-card {
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: var(--r);
    padding: 20px 16px;
    display: flex; flex-direction: column;
    align-items: center; gap: 12px;
    transition: border-color .3s;
  }
  .ctrl-card.on { border-color: var(--accent); }

  .ctrl-icon {
    width: 44px; height: 44px; border-radius: 50%;
    display: flex; align-items: center; justify-content: center;
    font-size: 1.4rem;
    background: #1f2937;
    transition: background .3s, box-shadow .3s;
  }
  .ctrl-card.on .ctrl-icon {
    background: #172554;
    box-shadow: 0 0 20px #58a6ff44;
  }
  .ctrl-title {
    font-size: 0.65rem; letter-spacing: 1.5px;
    text-transform: uppercase; color: var(--muted);
    font-weight: 600; text-align: center;
  }

  /* ── Toggle switch ── */
  .sw { position: relative; display: inline-block; width: 54px; height: 28px; }
  .sw input { opacity: 0; width: 0; height: 0; }
  .sl {
    position: absolute; inset: 0; cursor: pointer;
    background: #21262d; border-radius: 28px;
    border: 1px solid var(--border2); transition: .3s;
  }
  .sl::before {
    content: ""; position: absolute;
    width: 20px; height: 20px; left: 3px; top: 3px;
    background: var(--muted); border-radius: 50%;
    transition: transform .3s, background .3s;
  }
  input:checked + .sl { background: var(--accent); border-color: var(--accent); }
  input:checked + .sl::before { transform: translateX(26px); background: #fff; }

  .ctrl-status { display: flex; align-items: center; gap: 6px; }
  .dot {
    width: 7px; height: 7px; border-radius: 50%;
    background: var(--border2);
    transition: background .3s, box-shadow .3s;
  }
  .dot.on { background: var(--green); box-shadow: 0 0 8px var(--green); }
  .ctrl-lbl { font-size: 0.68rem; color: var(--muted); }

  /* ── Footer ── */
  footer {
    max-width: 820px; margin: 18px auto 0;
    display: flex; justify-content: space-between;
    font-size: 0.58rem; color: var(--muted); letter-spacing: 1px;
  }
  .pulse {
    display: inline-block;
    width: 6px; height: 6px; border-radius: 50%;
    background: var(--green); margin-right: 5px;
    animation: blink 2s infinite;
  }
  @keyframes blink { 0%,100%{opacity:1} 50%{opacity:.25} }
</style>
</head>
<body>

<header>
  <!-- inline pin-drop SVG icon, no CDN needed -->
  <svg width="20" height="20" viewBox="0 0 24 24" fill="none"
       stroke="#58a6ff" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">
    <path d="M12 2a7 7 0 0 1 7 7c0 5-7 13-7 13S5 14 5 9a7 7 0 0 1 7-7z"/>
    <circle cx="12" cy="9" r="2.5"/>
  </svg>
  <h1>Air Quality Station</h1>
</header>

<div class="lbl">Live Readings</div>
<div class="grid">

  <!-- Temperature -->
  <div class="card">
    <div class="card-title">Temperature</div>
    <div class="gauge">
      <!-- viewBox: 160 wide × 95 tall showing top half of a 160×160 circle -->
      <svg viewBox="0 0 160 95" width="160" height="95">
        <!-- background track -->
        <path d="M 12 84 A 68 68 0 0 1 148 84"
              fill="none" stroke="#21262d" stroke-width="11" stroke-linecap="round"/>
        <!-- coloured fill arc -->
        <path id="arcTemp" d="" fill="none"
              stroke="#58a6ff" stroke-width="11" stroke-linecap="round"/>
        <!-- value text -->
        <text id="valTemp" x="80" y="80" text-anchor="middle"
              font-family="-apple-system,system-ui,sans-serif"
              font-size="26" font-weight="700" fill="#58a6ff">--</text>
      </svg>
    </div>
    <div class="gauge-unit">°C</div>
  </div>

  <!-- Humidity -->
  <div class="card">
    <div class="card-title">Humidity</div>
    <div class="gauge">
      <svg viewBox="0 0 160 95" width="160" height="95">
        <path d="M 12 84 A 68 68 0 0 1 148 84"
              fill="none" stroke="#21262d" stroke-width="11" stroke-linecap="round"/>
        <path id="arcHum" d="" fill="none"
              stroke="#3fb950" stroke-width="11" stroke-linecap="round"/>
        <text id="valHum" x="80" y="80" text-anchor="middle"
              font-family="-apple-system,system-ui,sans-serif"
              font-size="26" font-weight="700" fill="#3fb950">--</text>
      </svg>
    </div>
    <div class="gauge-unit">Relative %</div>
  </div>

  <!-- PM2.5 -->
  <div class="card">
    <div class="card-title">Dust PM2.5</div>
    <div class="gauge">
      <svg viewBox="0 0 160 95" width="160" height="95">
        <path d="M 12 84 A 68 68 0 0 1 148 84"
              fill="none" stroke="#21262d" stroke-width="11" stroke-linecap="round"/>
        <path id="arcDust" d="" fill="none"
              stroke="#d29922" stroke-width="11" stroke-linecap="round"/>
        <text id="valDust" x="80" y="80" text-anchor="middle"
              font-family="-apple-system,system-ui,sans-serif"
              font-size="26" font-weight="700" fill="#d29922">--</text>
      </svg>
    </div>
    <div class="gauge-unit">µg / m³</div>
    <span class="badge" id="aqiBadge">–</span>
  </div>

</div><!-- /grid -->

<div class="lbl" style="margin-top:4px">Output Controls</div>
<div class="ctrl-grid">

  <div class="ctrl-card" id="cardPeltier">
    <div class="ctrl-icon" id="iconPeltier">❄️</div>
    <div class="ctrl-title">Peltier + Fan</div>
    <label class="sw">
      <input type="checkbox" id="togPeltier" onchange="toggle('peltier',this.checked)">
      <span class="sl"></span>
    </label>
    <div class="ctrl-status">
      <span class="dot" id="dotPeltier"></span>
      <span class="ctrl-lbl" id="lblPeltier">OFF</span>
    </div>
  </div>

  <div class="ctrl-card" id="cardIntake">
    <div class="ctrl-icon" id="iconIntake">🌀</div>
    <div class="ctrl-title">Intake Fan</div>
    <label class="sw">
      <input type="checkbox" id="togIntake" onchange="toggle('intake',this.checked)">
      <span class="sl"></span>
    </label>
    <div class="ctrl-status">
      <span class="dot" id="dotIntake"></span>
      <span class="ctrl-lbl" id="lblIntake">OFF</span>
    </div>
  </div>

</div>

<footer>
  <span><span class="pulse"></span>Auto-refresh 2 s</span>
  <span id="ts">–</span>
</footer>

<script>
// ── AQI colour table ──────────────────────────────────────────────────────────
const AQI = [
  { max:  12, label:'Good',        color:'#3fb950' },
  { max:  35, label:'Moderate',    color:'#d29922' },
  { max:  55, label:'Unhealthy·S', color:'#db6d28' },
  { max: 150, label:'Unhealthy',   color:'#f85149' },
  { max: 250, label:'Very Bad',    color:'#bc8cff' },
  { max:9999, label:'Hazardous',   color:'#8b0000' },
];
function aqiInfo(v) { return AQI.find(l => v <= l.max); }

// ── SVG arc path ──────────────────────────────────────────────────────────────
// Draws top-semicircle arc from left end-point to a fraction (0..1) of the way.
// Gauge: cx=80, cy=84, r=68  →  left=(12,84)  right=(148,84)
const CX = 80, CY = 84, R = 68;

function arcPath(frac) {
  if (frac <= 0) return '';
  // clamp to avoid degenerate full-circle at frac=1
  const p   = Math.min(frac, 0.9999);
  // angle sweeps from π (left) toward 0 (right) through the top
  const ang = Math.PI * (1 - p);
  const ex  = CX + R * Math.cos(ang);
  const ey  = CY - R * Math.sin(ang);   // SVG y is inverted
  // sweep-flag=0 → counterclockwise in screen space = through the top ✓
  return `M ${CX - R} ${CY} A ${R} ${R} 0 0 1 ${ex.toFixed(2)} ${ey.toFixed(2)}`;
}

function setGauge(arcId, valId, value, max, color) {
  document.getElementById(arcId).setAttribute('d', arcPath(value / max));
  document.getElementById(arcId).setAttribute('stroke', color);
  document.getElementById(valId).textContent = (value % 1 === 0) ? value : value.toFixed(1);
  document.getElementById(valId).setAttribute('fill', color);
}

// ── Control sync ──────────────────────────────────────────────────────────────
function syncCtrl(Name, on) {
  document.getElementById('tog'  + Name).checked = on;
  document.getElementById('dot'  + Name).className = 'dot' + (on ? ' on' : '');
  document.getElementById('lbl'  + Name).textContent = on ? 'ON' : 'OFF';
  document.getElementById('card' + Name).classList.toggle('on', on);
}

// ── Fetch & render ────────────────────────────────────────────────────────────
async function refresh() {
  try {
    const r = await fetch('/data');
    if (!r.ok) return;
    const d = await r.json();

    // Temperature  range 0–60 °C
    setGauge('arcTemp', 'valTemp', d.temp, 60, '#58a6ff');

    // Humidity  range 0–100 %
    setGauge('arcHum',  'valHum',  d.hum,  100, '#3fb950');

    // PM2.5  range 0–300 µg/m³  (colour tracks AQI)
    const badge = document.getElementById('aqiBadge');
    if (d.dust_ok) {
      const info = aqiInfo(d.pm25);
      setGauge('arcDust', 'valDust', d.pm25, 300, info.color);
      badge.textContent = info.label;
      badge.style.background   = info.color + '20';
      badge.style.color        = info.color;
      badge.style.borderColor  = info.color + '60';
    } else {
      document.getElementById('valDust').textContent = 'ERR';
      badge.textContent = 'No data';
      badge.style.cssText = '';
    }

    syncCtrl('Peltier', d.peltier);
    syncCtrl('Intake',  d.intake);

    document.getElementById('ts').textContent = new Date().toLocaleTimeString();
  } catch(e) { /* network blip, will retry */ }
}

async function toggle(dev, state) {
  // Optimistic UI
  syncCtrl(dev.charAt(0).toUpperCase() + dev.slice(1), state);
  try { await fetch('/control?device=' + dev + '&state=' + (state ? 1 : 0)); }
  catch(e) { /* will resync on next poll */ }
}

refresh();
setInterval(refresh, 2000);
</script>
</body>
</html>
)rawliteral";

// ═══════════════════════════════════════════════════════════════════════════════
//  HTTP handlers
// ═══════════════════════════════════════════════════════════════════════════════

void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleData() {
  char buf[180];
  snprintf(buf, sizeof(buf),
    "{\"temp\":%.1f,\"hum\":%.1f,\"pm25\":%d,"
    "\"dust_ok\":%s,\"peltier\":%s,\"intake\":%s}",
    (float)g_temp, (float)g_hum, (int)g_pm25,
    g_dustOk  ? "true" : "false",
    g_peltier ? "true" : "false",
    g_intake  ? "true" : "false"
  );
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "application/json", buf);
}

void handleControl() {
  if (!server.hasArg("device") || !server.hasArg("state")) {
    server.send(400, "text/plain", "Bad Request");
    return;
  }
  String dev   = server.arg("device");
  bool   state = (server.arg("state") == "1");

  if (dev == "peltier") {
    g_peltier = state;
    digitalWrite(PIN_PELTIER_FAN, state ? HIGH : LOW);
    Serial.printf("[CTRL] Peltier+Fan -> %s\n", state ? "ON" : "OFF");
  } else if (dev == "intake") {
    g_intake = state;
    digitalWrite(PIN_INTAKE_FAN, state ? HIGH : LOW);
    Serial.printf("[CTRL] Intake Fan  -> %s\n", state ? "ON" : "OFF");
  } else {
    server.send(400, "text/plain", "Unknown device");
    return;
  }
  server.send(200, "text/plain", "OK");
}

// ═══════════════════════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);
  Serial.println("\n=== Air Quality Station v2 ===");

  pinMode(PIN_PELTIER_FAN, OUTPUT); digitalWrite(PIN_PELTIER_FAN, LOW);
  pinMode(PIN_INTAKE_FAN,  OUTPUT); digitalWrite(PIN_INTAKE_FAN,  LOW);
  Serial.println("[OK] MOSFET pins");

  if (!htu.begin()) {
    Serial.println("[ERR] HTU21D not found! Check SDA=21 SCL=22");
    while (1) delay(100);
  }
  Serial.println("[OK] HTU21D");

  pmSerial.begin(9600, SERIAL_8N1, 16, 17);
  if (!aqi.begin_UART(&pmSerial)) {
    Serial.println("[ERR] PMS5003 not found! Check RX=16 TX=17");
    while (1) delay(100);
  }
  Serial.println("[OK] PMS5003");

  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("[OK] AP '%s' — open http://%s\n",
                AP_SSID, WiFi.softAPIP().toString().c_str());

  server.on("/",        HTTP_GET, handleRoot);
  server.on("/data",    HTTP_GET, handleData);
  server.on("/control", HTTP_GET, handleControl);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();
  Serial.println("[OK] HTTP server started");
}

// ═══════════════════════════════════════════════════════════════════════════════
void loop() {
  server.handleClient();

  static unsigned long lastRead = 0;
  if (millis() - lastRead >= 2000UL) {
    lastRead = millis();

    g_temp = htu.readTemperature();
    g_hum  = htu.readHumidity();
    if (g_hum > 100.0f) g_hum = 100.0f;

    PM25_AQI_Data dust;
    g_dustOk = aqi.read(&dust);
    if (g_dustOk) g_pm25 = dust.pm25_env;

    Serial.printf("[DATA] T=%.1f°C  H=%.1f%%  PM2.5=%d µg/m³\n",
                  (float)g_temp, (float)g_hum, (int)g_pm25);
  }
}
