/*
 * ═══════════════════════════════════════════════════════════
 *  PURTIECO Air Quality Station — ESP32  (v3, fixed)
 *
 *  Your v3 is unchanged in look and features:
 *    • PURTIECO brand header + teal accent, gauge cards
 *    • tap a gauge → per-sensor history graph (400 slots × 10 s)
 *    • GET /history      → JSON for the graph
 *    • GET /history.csv  → CSV download (purtieco_log.csv)
 *
 *  Fixes:
 *    • /history and /history.csv are STREAMED in small chunks.
 *      v3 built a 10–13 KB String per request (plus hundreds of temporaries)
 *      every 10 s while a graph was open → heap fragmentation → big reserve()
 *      fails → graph stops drawing.  Now: zero heap, 640 B of stack.
 *    • NaN from a failed sensor read became "nan" in the JSON (invalid → browser
 *      silently stopped).  Now it is null (graph gap / empty CSV cell).
 *    • PMS5003 UART drained on every loop pass (256-byte RX buffer used to
 *      fill with stale frames because we only read once per 2 s).
 *    • Missing sensor no longer freezes boot (while(1)); site is ALWAYS hosted.
 *    • DEBUG_MODE: per-sensor health panel that says WHY a sensor is failing.
 *    • I2C auto-recovery, task watchdog, heap / min-heap / uptime / reset reason.
 *    • Browser: fetch timeouts, no request pile-up, "offline" indicator.
 *    • /control is POST; Peltier auto-off safety timer.
 *    • "µg/m³" no longer rendered as "MG/M³" (CSS uppercased the µ).
 *    • AQI breakpoints = 2024 EPA PM2.5 table.
 *
 *  Libraries (unchanged):
 *    Adafruit HTU21DF Library · Adafruit PM25 AQI Sensor · Adafruit BusIO
 *
 *  Wiring (unchanged):
 *    HTU21D  → I2C  (SDA=21, SCL=22)
 *    PMS5003 → UART2 (RX=16, TX=17)   sensor-TX → ESP32-RX
 *    Peltier MOSFET gate → GPIO 25
 *    Intake  MOSFET gate → GPIO 26
 *
 *  Connect: Wi-Fi "AirQuality-Station" / "12345678"
 *  Open:    http://192.168.4.1
 * ═══════════════════════════════════════════════════════════
 */

#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include "Adafruit_HTU21DF.h"
#include "Adafruit_PM25AQI.h"

// ── Wi-Fi AP ──────────────────────────────────────────────────────────────────
const char* AP_SSID = "AirQuality-Station";
const char* AP_PASS = "12345678";

// ── Config ────────────────────────────────────────────────────────────────────
#define DEBUG_MODE       1      // 1 = diagnostics panel always visible + verbose serial
                                // 0 = panel only appears when a sensor is faulty
#define HTU_ADDR         0x40

#define PIN_SDA          21
#define PIN_SCL          22
#define PIN_PM_RX        16
#define PIN_PM_TX        17
#define PIN_PELTIER_FAN  25
#define PIN_INTAKE_FAN   26

const uint32_t HTU_PERIOD_MS  = 2000;
const uint32_t DUST_STALE_MS  = 5000;                 // PM value older than this = "no data"
const uint32_t PELTIER_MAX_MS = 30UL * 60UL * 1000UL; // auto-off after 30 min (0 = never)
const uint32_t WDT_TIMEOUT_S  = 10;

// ── Sensor objects ────────────────────────────────────────────────────────────
Adafruit_HTU21DF htu;
HardwareSerial   pmSerial(2);
Adafruit_PM25AQI aqi;

// ── HTTP server ───────────────────────────────────────────────────────────────
WebServer server(80);

// ── Live state (all touched only from the Arduino loop task → no locking) ────
static float    g_temp = NAN, g_hum = NAN;
static int      g_pm25 = 0;
static uint32_t g_dustAt = 0;             // millis() of last valid PMS frame (0 = never)
static bool     g_peltier = false, g_intake = false;
static uint32_t g_peltierSince = 0;
static const char* g_rst = "?";

static uint8_t  g_htuFails = 0;
static uint32_t g_htuReads = 0;
static bool     g_htuAck = false;         // device answers at HTU_ADDR
static uint32_t g_htuSame = 0;            // consecutive identical readings
static float    g_lastT = NAN, g_lastH = NAN;
static uint32_t g_pmOk = 0, g_pmBad = 0;  // valid / invalid PMS frames
static uint32_t g_pmLastByteAt = 0;       // millis() when the UART last had any byte
static char     g_i2c[48] = "none";       // boot-time I2C scan result

// Health levels are plain uint8_t on purpose: custom types in function signatures break the
// Arduino IDE auto-prototype step if anything is placed above them.
#define L_OK   0
#define L_WARN 1
#define L_FAIL 2

// ═══════════════════════════════════════════════════════════════════════════════
//  History ring buffer  (static array → no heap, no fragmentation)
//  400 records × 10 s = 66.7 min retention,  400 × 16 B = 6.4 KB
// ═══════════════════════════════════════════════════════════════════════════════
#define HIST_SIZE     400
#define HIST_INTERVAL 10000UL   // ms between history samples

struct HistRecord {
  float    temp;       // °C   (NAN = sensor had no valid reading)
  float    hum;        // %RH  (NAN = sensor had no valid reading)
  uint16_t pm25;       // µg/m³
  uint8_t  dust_ok;    // 1 = PMS5003 reading valid
  uint32_t uptime_s;   // seconds since boot
};

static HistRecord histBuf[HIST_SIZE];
static int histHead  = 0;   // next write index
static int histCount = 0;   // filled entries (0 … HIST_SIZE)

// Chronological index: i=0 → oldest, i=histCount-1 → newest
static inline int histIdx(int i) {
  return (histCount < HIST_SIZE) ? i : (histHead + i) % HIST_SIZE;
}

static void histPush(float t, float h, uint16_t p, bool dok) {
  HistRecord& r = histBuf[histHead];
  r.temp     = t;
  r.hum      = h;
  r.pm25     = p;
  r.dust_ok  = dok ? 1u : 0u;
  r.uptime_s = (uint32_t)(millis() / 1000UL);
  histHead   = (histHead + 1) % HIST_SIZE;
  if (histCount < HIST_SIZE) histCount++;
}

static const char* resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "power-on";
    case ESP_RST_EXT:       return "external";
    case ESP_RST_SW:        return "software";
    case ESP_RST_PANIC:     return "crash";
    case ESP_RST_INT_WDT:   return "int-wdt";
    case ESP_RST_TASK_WDT:  return "task-wdt";
    case ESP_RST_WDT:       return "wdt";
    case ESP_RST_DEEPSLEEP: return "deepsleep";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    default:                return "other";
  }
}

// ═══════════════════════════════════════════════════════════════════════════════
//  HTML — single-page app, 100 % self-contained, zero CDN dependencies
//  (const data → lives in flash, never copied to SRAM)
// ═══════════════════════════════════════════════════════════════════════════════
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>PURTIECO — Air Quality</title>
<style>
:root{
  --bg:#0d1117;--card:#161b22;--border:#21262d;--border2:#2d333b;
  --accent:#3ECFC1;--green:#3fb950;--red:#f85149;--yellow:#d29922;
  --orange:#db6d28;--purple:#bc8cff;--text:#c9d1d9;--muted:#6e7681;--r:14px;
}
*,*::before,*::after{box-sizing:border-box;margin:0;padding:0}
body{background:var(--bg);color:var(--text);
  font-family:-apple-system,'Segoe UI',system-ui,sans-serif;
  min-height:100vh;padding:20px 14px 40px}

/* Brand header */
header{text-align:center;margin-bottom:28px}
.brand-name{font-size:2rem;font-weight:900;letter-spacing:6px;
  color:var(--accent);line-height:1;text-transform:uppercase}
.brand-tag{font-size:0.65rem;letter-spacing:3px;color:var(--muted);
  margin-top:4px;text-transform:uppercase}
.station-label{font-size:0.52rem;letter-spacing:3px;text-transform:uppercase;
  color:var(--border2);margin-top:6px}

/* Section label */
.lbl{max-width:820px;margin:0 auto 10px;font-size:0.6rem;
  letter-spacing:2.5px;text-transform:uppercase;color:var(--muted)}

/* Gauge cards */
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(190px,1fr));
  gap:12px;max-width:820px;margin:0 auto 20px}
.card{background:var(--card);border:1px solid var(--border);
  border-radius:var(--r);padding:18px 12px 14px;
  display:flex;flex-direction:column;align-items:center;gap:4px;
  cursor:pointer;transition:border-color .25s,transform .15s;
  -webkit-tap-highlight-color:transparent}
.card:hover{border-color:var(--accent)}
.card:active{transform:scale(0.97)}
.card.bad{border-color:var(--red)}
.card-title{font-size:0.6rem;letter-spacing:2.5px;text-transform:uppercase;
  color:var(--muted);font-weight:600;margin-bottom:6px}
.card-hint{font-size:0.52rem;letter-spacing:1.5px;color:var(--border2);
  text-transform:uppercase;margin-top:4px}
.gauge svg{display:block;overflow:visible}
.gauge-unit{font-size:0.6rem;letter-spacing:2px;text-transform:uppercase;
  color:var(--muted);margin-top:2px}
.badge{font-size:0.58rem;font-weight:700;letter-spacing:1.5px;
  text-transform:uppercase;padding:3px 10px;border-radius:20px;
  border:1px solid transparent;background:#21262d;color:var(--muted);
  transition:all .4s}

/* Sensor diagnostics */
.diag{max-width:820px;margin:0 auto 20px}
.dgbox{background:var(--card);border:1px solid var(--border);border-radius:var(--r);
  padding:14px 16px;display:flex;flex-direction:column;gap:10px}
.dg{display:flex;align-items:flex-start;gap:10px;font-size:.72rem}
.dg b{min-width:64px;font-size:.65rem;letter-spacing:1px;text-transform:uppercase;padding-top:1px}
.dg .msg{color:var(--muted);flex:1;word-break:break-word}
.led{width:9px;height:9px;border-radius:50%;margin-top:3px;flex:none;background:var(--border2)}
.led.ok{background:var(--green);box-shadow:0 0 8px var(--green)}
.led.warn{background:var(--yellow);box-shadow:0 0 8px var(--yellow)}
.led.fail{background:var(--red);box-shadow:0 0 8px var(--red)}
#dgx{font-size:.58rem;color:var(--muted);letter-spacing:.5px;border-top:1px solid var(--border);padding-top:8px}

/* Controls */
.ctrl-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(180px,1fr));
  gap:12px;max-width:820px;margin:0 auto}
.ctrl-card{background:var(--card);border:1px solid var(--border);
  border-radius:var(--r);padding:20px 16px;
  display:flex;flex-direction:column;align-items:center;gap:12px;
  transition:border-color .3s}
.ctrl-card.on{border-color:var(--accent)}
.ctrl-icon{width:44px;height:44px;border-radius:50%;
  display:flex;align-items:center;justify-content:center;
  font-size:1.4rem;background:#1f2937;
  transition:background .3s,box-shadow .3s}
.ctrl-card.on .ctrl-icon{background:#0d2a26;box-shadow:0 0 20px #3ECFC144}
.ctrl-title{font-size:0.65rem;letter-spacing:1.5px;text-transform:uppercase;
  color:var(--muted);font-weight:600;text-align:center}
.sw{position:relative;display:inline-block;width:54px;height:28px}
.sw input{opacity:0;width:0;height:0}
.sl{position:absolute;inset:0;cursor:pointer;background:#21262d;
  border-radius:28px;border:1px solid var(--border2);transition:.3s}
.sl::before{content:"";position:absolute;width:20px;height:20px;
  left:3px;top:3px;background:var(--muted);border-radius:50%;
  transition:transform .3s,background .3s}
input:checked+.sl{background:var(--accent);border-color:var(--accent)}
input:checked+.sl::before{transform:translateX(26px);background:#fff}
.ctrl-status{display:flex;align-items:center;gap:6px}
.dot{width:7px;height:7px;border-radius:50%;background:var(--border2);
  transition:background .3s,box-shadow .3s}
.dot.on{background:var(--green);box-shadow:0 0 8px var(--green)}
.ctrl-lbl{font-size:0.68rem;color:var(--muted)}

/* Graph view */
#graphView{display:none;max-width:820px;margin:0 auto}
.graph-header{display:flex;align-items:center;gap:14px;margin-bottom:20px}
.btn-back{background:var(--card);border:1px solid var(--border);
  color:var(--text);border-radius:8px;padding:8px 16px;cursor:pointer;
  font-size:0.8rem;letter-spacing:1px;flex-shrink:0;
  transition:border-color .2s,color .2s}
.btn-back:hover{border-color:var(--accent);color:var(--accent)}
#graphTitle{font-size:1rem;font-weight:700;letter-spacing:3px}
.graph-card{background:var(--card);border:1px solid var(--border);
  border-radius:var(--r);padding:20px 16px 16px;margin-bottom:14px}
#graphSVG{width:100%;display:block}
.graph-meta{display:flex;justify-content:space-between;align-items:center;
  margin-top:10px;font-size:0.58rem;color:var(--muted);letter-spacing:1px}
.btn-csv{display:inline-block;background:var(--card);
  border:1px solid var(--accent);color:var(--accent);border-radius:8px;
  padding:10px 24px;font-size:0.75rem;letter-spacing:2px;
  text-transform:uppercase;text-decoration:none;transition:background .2s}
.btn-csv:hover{background:#0d2a26}

/* Footer */
footer{max-width:820px;margin:18px auto 0;display:flex;
  justify-content:space-between;font-size:0.58rem;
  color:var(--muted);letter-spacing:1px}
#dbg{max-width:820px;margin:6px auto 0;text-align:center;font-size:0.58rem;
  color:var(--muted);letter-spacing:1px;opacity:.7}
.pulse{display:inline-block;width:6px;height:6px;border-radius:50%;
  background:var(--green);margin-right:5px;animation:blink 2s infinite}
.pulse.off{background:var(--red);animation:none}
@keyframes blink{0%,100%{opacity:1}50%{opacity:.25}}
</style>
</head>
<body>

<!-- ═══════════════════════════ MAIN VIEW ═══════════════════════════ -->
<div id="mainView">

<header>
  <div class="brand-name">PURTIECO</div>
  <div class="brand-tag">Finally, Breathe Deep.</div>
  <div class="station-label">Air Quality Station</div>
</header>

<div class="lbl">Live Readings — tap card to view history</div>
<div class="grid">

  <div class="card" id="cardTemp" onclick="showGraph('temp')">
    <div class="card-title">Temperature</div>
    <div class="gauge">
      <svg viewBox="0 0 160 95" width="160" height="95">
        <path d="M 12 84 A 68 68 0 0 1 148 84"
              fill="none" stroke="#21262d" stroke-width="11" stroke-linecap="round"/>
        <path id="arcTemp" d="" fill="none"
              stroke="#3ECFC1" stroke-width="11" stroke-linecap="round"/>
        <text id="valTemp" x="80" y="80" text-anchor="middle"
              font-family="-apple-system,system-ui,sans-serif"
              font-size="26" font-weight="700" fill="#6e7681">--</text>
      </svg>
    </div>
    <div class="gauge-unit">°C</div>
    <div class="card-hint">↗ view history</div>
  </div>

  <div class="card" id="cardHum" onclick="showGraph('hum')">
    <div class="card-title">Humidity</div>
    <div class="gauge">
      <svg viewBox="0 0 160 95" width="160" height="95">
        <path d="M 12 84 A 68 68 0 0 1 148 84"
              fill="none" stroke="#21262d" stroke-width="11" stroke-linecap="round"/>
        <path id="arcHum" d="" fill="none"
              stroke="#3fb950" stroke-width="11" stroke-linecap="round"/>
        <text id="valHum" x="80" y="80" text-anchor="middle"
              font-family="-apple-system,system-ui,sans-serif"
              font-size="26" font-weight="700" fill="#6e7681">--</text>
      </svg>
    </div>
    <div class="gauge-unit">Relative %</div>
    <div class="card-hint">↗ view history</div>
  </div>

  <div class="card" id="cardDust" onclick="showGraph('pm25')">
    <div class="card-title">Dust PM2.5</div>
    <div class="gauge">
      <svg viewBox="0 0 160 95" width="160" height="95">
        <path d="M 12 84 A 68 68 0 0 1 148 84"
              fill="none" stroke="#21262d" stroke-width="11" stroke-linecap="round"/>
        <path id="arcDust" d="" fill="none"
              stroke="#d29922" stroke-width="11" stroke-linecap="round"/>
        <text id="valDust" x="80" y="80" text-anchor="middle"
              font-family="-apple-system,system-ui,sans-serif"
              font-size="26" font-weight="700" fill="#6e7681">--</text>
      </svg>
    </div>
    <div class="gauge-unit" style="text-transform:none">µg / m³</div>
    <span class="badge" id="aqiBadge">–</span>
    <div class="card-hint">↗ view history</div>
  </div>

</div><!-- /grid -->

<div class="diag" id="diag" style="display:none">
  <div class="lbl">Sensor Diagnostics</div>
  <div class="dgbox">
    <div class="dg"><span class="led" id="ledHtu"></span><b>HTU21D</b><span class="msg" id="msgHtu">–</span></div>
    <div class="dg"><span class="led" id="ledPms"></span><b>PMS5003</b><span class="msg" id="msgPms">–</span></div>
    <div id="dgx"></div>
  </div>
</div>

<div class="lbl" style="margin-top:4px">Output Controls</div>
<div class="ctrl-grid">

  <div class="ctrl-card" id="cardPeltier">
    <div class="ctrl-icon">❄️</div>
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
    <div class="ctrl-icon">🌀</div>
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
  <span><span class="pulse off" id="pulse"></span><span id="link">Connecting…</span></span>
  <span id="ts">–</span>
</footer>
<div id="dbg"></div>

</div><!-- /mainView -->

<!-- ═══════════════════════════ GRAPH VIEW ═══════════════════════════ -->
<div id="graphView">

  <div class="graph-header">
    <button class="btn-back" onclick="showMain()">← Back</button>
    <span id="graphTitle"></span>
  </div>

  <div class="graph-card">
    <!-- viewBox fixed: width=PL+PW+20=480  height=PT+PH+PB=200 -->
    <svg id="graphSVG" viewBox="0 0 480 200" style="width:100%;height:auto">
      <text x="240" y="105" text-anchor="middle"
            font-family="-apple-system,system-ui,sans-serif"
            fill="#6e7681" font-size="13">Collecting data…</text>
    </svg>
    <div class="graph-meta">
      <span id="graphMeta">–</span>
      <span><span class="pulse"></span>Refresh · 10 s</span>
    </div>
  </div>

  <a class="btn-csv" href="/history.csv" download>↓ Download CSV</a>

  <footer style="margin-top:14px">
    <span>PURTIECO · Air Quality Station</span>
    <span id="graphTs">–</span>
  </footer>

</div><!-- /graphView -->

<script>
const $=id=>document.getElementById(id);

// ── AQI table (2024 EPA PM2.5 breakpoints, µg/m³) ───────────────────────────
const AQI=[
  {max:9,   label:'Good',        color:'#3fb950'},
  {max:35,  label:'Moderate',    color:'#d29922'},
  {max:55,  label:'Unhealthy·S', color:'#db6d28'},
  {max:125, label:'Unhealthy',   color:'#f85149'},
  {max:225, label:'Very Bad',    color:'#bc8cff'},
  {max:9999,label:'Hazardous',   color:'#8b0000'},
];
const aqiInfo=v=>AQI.find(l=>v<=l.max);

// ── Per-sensor config ─────────────────────────────────────────────────────────
const SENS={
  temp:{label:'Temperature', unit:'°C',    color:'#3ECFC1', min:0,  max:60,  key:'temp'},
  hum: {label:'Humidity',    unit:'%',     color:'#3fb950', min:0,  max:100, key:'hum'},
  pm25:{label:'PM2.5',       unit:'µg/m³', color:'#d29922', min:0,  max:300, key:'pm25'},
};

// ── Semicircle gauge arc ──────────────────────────────────────────────────────
const CX=80,CY=84,R=68;
function arcPath(f){
  if(!(f>0))return'';                       // also catches NaN
  const p=Math.min(f,0.9999),a=Math.PI*(1-p);
  return`M ${CX-R} ${CY} A ${R} ${R} 0 0 1 ${(CX+R*Math.cos(a)).toFixed(2)} ${(CY-R*Math.sin(a)).toFixed(2)}`;
}
// val === null → sensor has no valid reading → grey "--"
function setGauge(name,val,max,col){
  const ok=(val!==null&&val!==undefined);
  $('arc'+name).setAttribute('d',ok?arcPath(val/max):'');
  $('arc'+name).setAttribute('stroke',col);
  $('val'+name).textContent=ok?(Number.isInteger(val)?val:val.toFixed(1)):'--';
  $('val'+name).setAttribute('fill',ok?col:'#6e7681');
}

// fetch with a hard timeout: a stalled socket can never hang the UI
async function api(url,opts,ms){
  const ac=new AbortController();
  const t=setTimeout(()=>ac.abort(),ms||3000);
  try{
    const r=await fetch(url,Object.assign({signal:ac.signal,cache:'no-store'},opts));
    if(!r.ok)throw new Error('HTTP '+r.status);
    return await r.json();
  }finally{clearTimeout(t);}
}

// ── Dashboard ─────────────────────────────────────────────────────────────────
function fmtUp(s){return Math.floor(s/3600)+'h '+Math.floor(s%3600/60)+'m';}

function render(d){
  setGauge('Temp',d.temp,60,'#3ECFC1');
  setGauge('Hum', d.hum,100,'#3fb950');
  const b=$('aqiBadge');
  if(d.pm25===null){
    setGauge('Dust',null,300,'#6e7681');
    b.textContent='No data';b.style.cssText='';
  }else{
    const i=aqiInfo(d.pm25);
    setGauge('Dust',d.pm25,300,i.color);
    b.textContent=i.label;
    b.style.background=i.color+'20';
    b.style.color=i.color;
    b.style.borderColor=i.color+'60';
  }
  syncCtrl('Peltier',d.peltier);
  syncCtrl('Intake', d.intake);
  renderDiag(d);
  $('ts').textContent=new Date().toLocaleTimeString();
  $('dbg').textContent=`heap ${(d.heap/1024)|0} kB (min ${(d.minheap/1024)|0}) · up ${fmtUp(d.up)} · last reset: ${d.rst}`;
}

function renderDiag(d){
  let bad=false;
  for(const [k,s] of [['Htu',d.htu],['Pms',d.pms]]){
    $('led'+k).className='led '+s.s;
    $('msg'+k).textContent=s.m;
    if(s.s!=='ok')bad=true;
  }
  $('cardTemp').classList.toggle('bad',d.htu.s==='fail');
  $('cardHum').classList.toggle('bad', d.htu.s==='fail');
  $('cardDust').classList.toggle('bad',d.pms.s==='fail');
  $('diag').style.display=(d.dbg||bad)?'':'none';
  $('dgx').style.display=d.dbg?'':'none';
  $('dgx').textContent=`I2C scan at boot: ${d.i2c} · PMS frames ok ${d.pmok} / bad ${d.pmbad}`;
}

function setLink(ok){
  $('pulse').className='pulse'+(ok?'':' off');
  $('link').textContent=ok?'Live · 2 s':'Offline — retrying';
}

function syncCtrl(N,on){
  $('tog'+N).checked=on;
  $('dot'+N).className='dot'+(on?' on':'');
  $('lbl'+N).textContent=on?'ON':'OFF';
  $('card'+N).classList.toggle('on',on);
}

async function toggle(dev,state){
  try{render(await api('/control?device='+dev+'&state='+(state?1:0),{method:'POST'}));}
  catch(e){refresh();}                       // snap the switch back to the real state
}

let fails=0;
async function refresh(){
  try{render(await api('/data'));fails=0;setLink(true);}
  catch(e){if(++fails>=2)setLink(false);}
}
// chained timeout (not setInterval) → never more than one request in flight
async function loop(){
  if(!document.hidden)await refresh();
  setTimeout(loop,fails?4000:2000);
}

// ── Graph view ────────────────────────────────────────────────────────────────
let activeSensor=null,graphTimer=null,graphBusy=false;

function showGraph(s){
  activeSensor=s;
  const c=SENS[s];
  $('mainView').style.display='none';
  $('graphView').style.display='block';
  const t=$('graphTitle');
  t.textContent=c.label.toUpperCase()+' ('+c.unit+')';
  t.style.color=c.color;
  drawGraph();
  clearInterval(graphTimer);
  graphTimer=setInterval(drawGraph,10000);
}

function showMain(){
  clearInterval(graphTimer);graphTimer=null;activeSensor=null;
  $('graphView').style.display='none';
  $('mainView').style.display='block';
}

// Plot area constants (must match viewBox="0 0 480 200")
const PL=50,PT=15,PW=410,PH=150,PB=35;

async function drawGraph(){
  if(!activeSensor||graphBusy)return;
  graphBusy=true;
  try{await drawGraphNow();}catch(e){/* retry on next tick */}
  finally{graphBusy=false;}
}

async function drawGraphNow(){
  const sensor=activeSensor,cfg=SENS[sensor];
  const d=await api('/history',undefined,8000);
  if(sensor!==activeSensor)return;           // user went back / switched meanwhile

  const svg=$('graphSVG'),meta=$('graphMeta');
  const FF='font-family="-apple-system,system-ui,sans-serif"';

  if(d.count<2){
    svg.innerHTML=`<text x="240" y="105" text-anchor="middle" ${FF}
      fill="#6e7681" font-size="13">Collecting data… (${d.count} point${d.count===1?'':'s'})</text>`;
    meta.textContent='–';
    return;
  }

  const times=d.t,vals=d[cfg.key],dok=d.dok;
  const t0=times[0],tLast=times[d.count-1];
  const tSpan=Math.max(tLast-t0,10);

  const xOf=t=>(PL+(t-t0)/tSpan*PW);
  const yOf=v=>(PT+PH-(Math.max(cfg.min,Math.min(cfg.max,v))-cfg.min)/(cfg.max-cfg.min)*PH);

  // ── Y grid + labels (5 even ticks) ───────────────────────────────────────
  let grid='';
  for(let k=0;k<=4;k++){
    const v=cfg.min+(cfg.max-cfg.min)*k/4;
    const y=yOf(v).toFixed(1);
    grid+=`<line x1="${PL}" y1="${y}" x2="${PL+PW}" y2="${y}" stroke="#21262d" stroke-width="1"/>`;
    grid+=`<text x="${PL-6}" y="${(+y+4).toFixed(1)}" text-anchor="end" ${FF} fill="#6e7681" font-size="10">${Math.round(v)}</text>`;
  }

  // ── X labels (5 ticks, growing axis) ─────────────────────────────────────
  let xLbls='';
  for(let k=0;k<=4;k++){
    const t=t0+tSpan*k/4;
    const x=xOf(t).toFixed(1);
    const sec=Math.round(t-t0);
    const lbl=sec<60?sec+'s':Math.round(sec/60)+'m';
    xLbls+=`<text x="${x}" y="${PT+PH+20}" text-anchor="middle" ${FF} fill="#6e7681" font-size="10">${lbl}</text>`;
  }

  // ── Line segments (a null / invalid sample breaks the line) ──────────────
  const segs=[];let cur=[],lastX=null,lastY=null;
  for(let i=0;i<d.count;i++){
    const v=vals[i];
    if(v===null||(sensor==='pm25'&&!dok[i])){
      if(cur.length)segs.push(cur);
      cur=[];continue;
    }
    const x=xOf(times[i]).toFixed(1),y=yOf(v).toFixed(1);
    cur.push([x,y]);lastX=x;lastY=y;
  }
  if(cur.length)segs.push(cur);

  if(!segs.length){
    svg.innerHTML=`<text x="240" y="105" text-anchor="middle" ${FF}
      fill="#6e7681" font-size="13">No valid ${cfg.label} readings yet</text>`;
    return;
  }

  const by=PT+PH;
  let shapes='';
  for(const s of segs){
    const pts=s.map(p=>p[0]+','+p[1]).join(' ');
    if(s.length>1){
      shapes+=`<polygon points="${pts} ${s[s.length-1][0]},${by} ${s[0][0]},${by}" fill="url(#ag)"/>`+
              `<polyline points="${pts}" fill="none" stroke="${cfg.color}" stroke-width="2" stroke-linejoin="round" stroke-linecap="round"/>`;
    }else{
      shapes+=`<circle cx="${s[0][0]}" cy="${s[0][1]}" r="2" fill="${cfg.color}"/>`;
    }
  }

  svg.innerHTML=`
    <defs>
      <linearGradient id="ag" x1="0" y1="0" x2="0" y2="1">
        <stop offset="0%"   stop-color="${cfg.color}" stop-opacity="0.28"/>
        <stop offset="100%" stop-color="${cfg.color}" stop-opacity="0.02"/>
      </linearGradient>
    </defs>
    ${grid}
    ${xLbls}
    <line x1="${PL}" y1="${PT}"  x2="${PL}"    y2="${by}" stroke="#2d333b" stroke-width="1.5"/>
    <line x1="${PL}" y1="${by}" x2="${PL+PW}" y2="${by}" stroke="#2d333b" stroke-width="1.5"/>
    ${shapes}
    <circle cx="${lastX}" cy="${lastY}" r="7" fill="${cfg.color}" opacity="0.25"/>
    <circle cx="${lastX}" cy="${lastY}" r="4" fill="${cfg.color}"/>`;

  const elapsedMin=Math.round(tSpan/60);
  meta.textContent=`${d.count} samples · ${elapsedMin<1?'<1':elapsedMin} min elapsed`;
  $('graphTs').textContent=new Date().toLocaleTimeString();
}

// ── Boot ──────────────────────────────────────────────────────────────────────
loop();
</script>
</body>
</html>
)rawliteral";

// ═══════════════════════════════════════════════════════════════════════════════
//  Helpers
// ═══════════════════════════════════════════════════════════════════════════════
static void setOutput(uint8_t pin, bool &flag, bool on) {
  flag = on;
  digitalWrite(pin, on ? HIGH : LOW);
}

static void setPeltier(bool on) {
  setOutput(PIN_PELTIER_FAN, g_peltier, on);
  if (on) g_peltierSince = millis();
  Serial.printf("[CTRL] Peltier+Fan -> %s\n", on ? "ON" : "OFF");
}

static void fnum(char *out, size_t n, float v, const char *fmt) {
  if (isnan(v) || isinf(v)) snprintf(out, n, "null");
  else                      snprintf(out, n, fmt, v);
}

static bool dustFresh() {
  return g_dustAt && (millis() - g_dustAt < DUST_STALE_MS);
}

// ── Sensors ───────────────────────────────────────────────────────────────────
// Called every loop pass. The PMS5003 pushes a 32-byte frame ~1/s; if we only
// read every 2 s the 256-byte RX buffer fills with stale frames and drops bytes
// mid-frame. Drain it, keep the newest valid frame.
static void pollDust() {
  PM25_AQI_Data d;
  if (pmSerial.available() > 0) g_pmLastByteAt = millis();   // any activity on RX at all?
  for (uint8_t i = 0; i < 16 && pmSerial.available() >= 32; i++) {
    if (aqi.read(&d)) {
      g_pm25   = d.pm25_env;
      g_dustAt = millis();
      g_pmOk++;
    } else {
      g_pmBad++;
    }
  }
}

static void recoverI2C() {
  Wire.end();
  Wire.begin(PIN_SDA, PIN_SCL);
  htu.begin();
}

static bool probeHtu() {
  Wire.beginTransmission(HTU_ADDR);
  return Wire.endTransmission() == 0;
}

static void scanI2C() {
  size_t n = 0;
  g_i2c[0] = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0 && n + 6 < sizeof g_i2c)
      n += snprintf(g_i2c + n, sizeof g_i2c - n, "%s0x%02X", n ? "," : "", a);
  }
  if (!n) snprintf(g_i2c, sizeof g_i2c, "none");
}

static void readHtu() {
  g_htuAck = probeHtu();             // no ACK -> don't call the library (old versions can block forever)
  float t = NAN, h = NAN;
  if (g_htuAck) {
    t = htu.readTemperature();       // ~50 ms blocking each
    h = htu.readHumidity();
  }
  g_htuReads++;
  bool ok = !isnan(t) && !isnan(h) && t > -40.0f && t < 125.0f;
  if (ok) {
    g_temp = t;
    g_hum  = constrain(h, 0.0f, 100.0f);
    g_htuFails = 0;
    if (t == g_lastT && h == g_lastH) g_htuSame++; else g_htuSame = 0;
    g_lastT = t; g_lastH = h;
  } else {
    if (g_htuFails < 255) g_htuFails++;
    if (g_htuFails >= 3) {           // ~6 s of garbage → show "--" and reinit the bus
      g_temp = NAN; g_hum = NAN;
      recoverI2C();
    }
  }
}

// ── Diagnostics: level + human-readable reason (no quotes/backslashes: goes into JSON) ──
static uint8_t diagHtu(char *m, size_t n) {
  if (g_htuReads == 0 && millis() < 4000) { snprintf(m, n, "starting..."); return L_WARN; }
  if (!g_htuAck) {
    snprintf(m, n, "no ACK at 0x%02X - check SDA/SCL wiring, 3.3V, GND, pull-ups (boot scan: %s)", HTU_ADDR, g_i2c);
    return L_FAIL;
  }
  if (g_htuFails >= 3) {
    snprintf(m, n, "answers on I2C but readings invalid (%u bad in a row) - damaged sensor or noisy bus", (unsigned)g_htuFails);
    return L_FAIL;
  }
  if (g_htuFails > 0) { snprintf(m, n, "intermittent read errors (%u)", (unsigned)g_htuFails); return L_WARN; }
  if (g_htuSame >= 150) {
    snprintf(m, n, "readings frozen for %lu min - sensor may be hung", (unsigned long)(g_htuSame / 30));
    return L_WARN;
  }
  snprintf(m, n, "OK");
  return L_OK;
}

static uint8_t diagPms(char *m, size_t n) {
  uint32_t now = millis();
  bool fresh    = dustFresh();
  bool bytesNow = g_pmLastByteAt && (now - g_pmLastByteAt < 3000);
  if (fresh) {
    snprintf(m, n, "OK - frames ok %lu, bad %lu", (unsigned long)g_pmOk, (unsigned long)g_pmBad);
    return L_OK;
  }
  if (!g_dustAt) {                    // never had a valid frame
    if (now < 8000) { snprintf(m, n, "waiting for first frame..."); return L_WARN; }
    if (!g_pmLastByteAt) {
      snprintf(m, n, "no bytes on UART2 RX (GPIO%d) - check sensor TX->GPIO%d, 5V power, common GND", PIN_PM_RX, PIN_PM_RX);
      return L_FAIL;
    }
    snprintf(m, n, "bytes arrive but no valid frame (%lu bad) - noise, floating RX, or wrong baud", (unsigned long)g_pmBad);
    return L_FAIL;
  }
  if (!bytesNow) {
    snprintf(m, n, "stopped sending %lus ago - lost power or wire", (unsigned long)((now - g_dustAt) / 1000UL));
    return L_FAIL;
  }
  snprintf(m, n, "frames invalid for %lus (%lu bad)", (unsigned long)((now - g_dustAt) / 1000UL), (unsigned long)g_pmBad);
  return L_FAIL;
}

static const char* lvlJson(uint8_t l) { return l == L_OK ? "ok" : (l == L_WARN ? "warn" : "fail"); }
static const char* lvlTxt (uint8_t l) { return l == L_OK ? "OK"  : (l == L_WARN ? "WARN" : "FAIL"); }

// Serial report: on every level change, and (force) as a full dump
static void reportDiag(bool force) {
  static int8_t lastH = -1, lastP = -1;
  char mh[128], mp[128];
  uint8_t lh = diagHtu(mh, sizeof mh);
  uint8_t lp = diagPms(mp, sizeof mp);
  if (force || lh != lastH) Serial.printf("[DIAG] HTU21D  %-4s %s\n", lvlTxt(lh), mh);
  if (force || lp != lastP) Serial.printf("[DIAG] PMS5003 %-4s %s\n", lvlTxt(lp), mp);
  lastH = lh; lastP = lp;
}

// ═══════════════════════════════════════════════════════════════════════════════
//  HTTP handlers
// ═══════════════════════════════════════════════════════════════════════════════
static void handleRoot() {
  server.sendHeader("Cache-Control", "no-cache");
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

// GET /data  (also the reply to POST /control, so the UI syncs immediately)
static void sendState() {
  char t[12], h[12], p[12], mh[128], mp[128], buf[800];
  fnum(t, sizeof t, g_temp, "%.1f");
  fnum(h, sizeof h, g_hum,  "%.1f");
  if (dustFresh()) snprintf(p, sizeof p, "%d", g_pm25); else snprintf(p, sizeof p, "null");
  uint8_t lh = diagHtu(mh, sizeof mh);
  uint8_t lp = diagPms(mp, sizeof mp);

  snprintf(buf, sizeof buf,
    "{\"temp\":%s,\"hum\":%s,\"pm25\":%s,\"peltier\":%s,\"intake\":%s,"
    "\"heap\":%u,\"minheap\":%u,\"up\":%lu,\"rst\":\"%s\","
    "\"dbg\":%s,\"i2c\":\"%s\",\"pmok\":%lu,\"pmbad\":%lu,"
    "\"htu\":{\"s\":\"%s\",\"m\":\"%s\"},\"pms\":{\"s\":\"%s\",\"m\":\"%s\"}}",
    t, h, p,
    g_peltier ? "true" : "false",
    g_intake  ? "true" : "false",
    (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(),
    (unsigned long)(millis() / 1000UL), g_rst,
    DEBUG_MODE ? "true" : "false", g_i2c,
    (unsigned long)g_pmOk, (unsigned long)g_pmBad,
    lvlJson(lh), mh, lvlJson(lp), mp);

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buf);
}

static void handleControl() {
  if (!server.hasArg("device") || !server.hasArg("state")) {
    server.send(400, "text/plain", "Bad Request");
    return;
  }
  String dev   = server.arg("device");
  bool   state = (server.arg("state") == "1");

  if (dev == "peltier") {
    setPeltier(state);
  } else if (dev == "intake") {
    setOutput(PIN_INTAKE_FAN, g_intake, state);
    Serial.printf("[CTRL] Intake Fan  -> %s\n", state ? "ON" : "OFF");
  } else {
    server.send(400, "text/plain", "Unknown device");
    return;
  }
  sendState();
}

// ── Chunked streaming helpers: no big String, ~640 B of stack ────────────────
// A chunk is flushed whenever fewer than 56 bytes remain; every element written
// between flushes is far smaller than that, so snprintf can never overrun.
static const size_t CHUNK_CAP = 640;

static size_t chunkFlush(char *c, size_t n, bool force) {
  if (n && (force || n > CHUNK_CAP - 56)) {
    server.sendContent(c, n);
    esp_task_wdt_reset();            // a slow client must not trip the watchdog
    return 0;
  }
  return n;
}

// ",value" / "value" for JSON arrays; NaN -> null
static size_t putJsonF(char *c, size_t n, int i, float v) {
  const char *sep = i ? "," : "";
  if (isnan(v) || isinf(v)) return n + snprintf(c + n, CHUNK_CAP - n, "%snull", sep);
  return n + snprintf(c + n, CHUNK_CAP - n, "%s%.1f", sep, v);
}

// ── GET /history — compact JSON ──────────────────────────────────────────────
// {"count":N,"t":[...],"temp":[...],"hum":[...],"pm25":[...],"dok":[...]}
// temp/hum are null where the HTU21D had no valid reading; "dok" = PMS valid flag.
static void handleHistory() {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "application/json", "");

  char c[CHUNK_CAP];
  size_t n = snprintf(c, sizeof c, "{\"count\":%d,\"t\":[", histCount);

  for (int i = 0; i < histCount; i++) {
    n += snprintf(c + n, CHUNK_CAP - n, "%s%lu", i ? "," : "", (unsigned long)histBuf[histIdx(i)].uptime_s);
    n = chunkFlush(c, n, false);
  }
  n += snprintf(c + n, CHUNK_CAP - n, "],\"temp\":[");
  for (int i = 0; i < histCount; i++) { n = putJsonF(c, n, i, histBuf[histIdx(i)].temp); n = chunkFlush(c, n, false); }
  n += snprintf(c + n, CHUNK_CAP - n, "],\"hum\":[");
  for (int i = 0; i < histCount; i++) { n = putJsonF(c, n, i, histBuf[histIdx(i)].hum);  n = chunkFlush(c, n, false); }
  n += snprintf(c + n, CHUNK_CAP - n, "],\"pm25\":[");
  for (int i = 0; i < histCount; i++) {
    n += snprintf(c + n, CHUNK_CAP - n, "%s%u", i ? "," : "", (unsigned)histBuf[histIdx(i)].pm25);
    n = chunkFlush(c, n, false);
  }
  n += snprintf(c + n, CHUNK_CAP - n, "],\"dok\":[");
  for (int i = 0; i < histCount; i++) {
    n += snprintf(c + n, CHUNK_CAP - n, "%s%u", i ? "," : "", (unsigned)histBuf[histIdx(i)].dust_ok);
    n = chunkFlush(c, n, false);
  }
  n += snprintf(c + n, CHUNK_CAP - n, "]}");
  chunkFlush(c, n, true);
  server.sendContent("");            // end of chunked response
}

// ── GET /history.csv — triggers browser download ─────────────────────────────
static void handleHistoryCSV() {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.sendHeader("Cache-Control", "no-cache");
  server.sendHeader("Content-Disposition", "attachment; filename=\"purtieco_log.csv\"");
  server.send(200, "text/csv", "");

  char c[CHUNK_CAP];
  size_t n = snprintf(c, sizeof c, "Elapsed (s),Temperature (C),Humidity (%%),PM2.5 (ug/m3)\r\n");

  for (int i = 0; i < histCount; i++) {
    const HistRecord &r = histBuf[histIdx(i)];
    n += snprintf(c + n, CHUNK_CAP - n, "%lu,", (unsigned long)r.uptime_s);
    if (!isnan(r.temp)) n += snprintf(c + n, CHUNK_CAP - n, "%.1f", r.temp);   // empty cell = no reading
    n += snprintf(c + n, CHUNK_CAP - n, ",");
    if (!isnan(r.hum))  n += snprintf(c + n, CHUNK_CAP - n, "%.1f", r.hum);
    n += snprintf(c + n, CHUNK_CAP - n, ",");
    if (r.dust_ok)      n += snprintf(c + n, CHUNK_CAP - n, "%d", (int)r.pm25); // empty when sensor not ready
    n += snprintf(c + n, CHUNK_CAP - n, "\r\n");
    n = chunkFlush(c, n, false);
  }
  chunkFlush(c, n, true);
  server.sendContent("");
}

// ═══════════════════════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  delay(300);                         // no "while(!Serial)": hangs forever on USB-CDC boards
  g_rst = resetReason();
  Serial.printf("\n=== PURTIECO Air Quality Station v3 ===\n[BOOT] last reset: %s\n", g_rst);

  pinMode(PIN_PELTIER_FAN, OUTPUT); digitalWrite(PIN_PELTIER_FAN, LOW);
  pinMode(PIN_INTAKE_FAN,  OUTPUT); digitalWrite(PIN_INTAKE_FAN,  LOW);
  Serial.println("[OK]  MOSFET pins");

  // Sensors: report problems but keep running, so the web UI can show the fault
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setTimeOut(100);
  scanI2C();
  Serial.printf("[I2C] devices found: %s\n", g_i2c);
  g_htuAck = probeHtu();
  if (htu.begin()) Serial.println("[OK]  HTU21D");
  else             Serial.println("[ERR] HTU21D not found (SDA=21 SCL=22) — continuing");

  pmSerial.setRxBufferSize(512);
  pmSerial.begin(9600, SERIAL_8N1, PIN_PM_RX, PIN_PM_TX);
  aqi.begin_UART(&pmSerial);          // always returns true; the real check is "do frames arrive?"
  Serial.println("[OK]  PMS5003 UART (watch the diagnostics line to confirm frames arrive)");

  WiFi.mode(WIFI_AP);
  bool apOk = false;                  // channel 1, visible, max 4 clients
  for (int i = 0; i < 3 && !apOk; i++) { apOk = WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4); if (!apOk) delay(500); }
  if (!apOk) { Serial.println("[ERR] softAP failed 3x - rebooting"); delay(200); ESP.restart(); }
  Serial.printf("[OK]  AP '%s' — http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());

  server.on("/",            HTTP_GET,  handleRoot);
  server.on("/data",        HTTP_GET,  sendState);
  server.on("/control",     HTTP_POST, handleControl);
  server.on("/history",     HTTP_GET,  handleHistory);
  server.on("/history.csv", HTTP_GET,  handleHistoryCSV);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();
  Serial.println("[OK]  HTTP server — routes: / /data /control /history /history.csv");

  // Watchdog on the loop task: any hang (I2C lockup, etc.) → reboot, reason shows on the page
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wdt = { .timeout_ms = WDT_TIMEOUT_S * 1000, .idle_core_mask = 0, .trigger_panic = true };
  esp_task_wdt_reconfigure(&wdt);
#else
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
#endif
  esp_task_wdt_add(NULL);
}

// ═══════════════════════════════════════════════════════════════════════════════
void loop() {
  esp_task_wdt_reset();
  server.handleClient();
  pollDust();

  static uint32_t tHtu = 0, tHist = 0, tDiag = 0, tLog = 0;
  const uint32_t now = millis();

  // ── Sensor read every 2 s ──────────────────────────────────────────────────
  if (now - tHtu >= HTU_PERIOD_MS) {
    tHtu = now;
    readHtu();
    Serial.printf("[DATA] T=%.1f C  H=%.1f%%  PM2.5=%d ug/m3\n",
                  g_temp, g_hum, g_pm25);
  }

  // ── History sample every 10 s ──────────────────────────────────────────────
  // First sample fires ~10 s after boot. Invalid readings are stored as NaN /
  // dust_ok=0 so the graph shows a gap instead of a fake value.
  if (now - tHist >= HIST_INTERVAL) {
    tHist = now;
    histPush(g_temp, g_hum, (uint16_t)g_pm25, dustFresh());
    Serial.printf("[HIST] #%d  T=%.1f  H=%.1f  PM25=%d  dok=%d\n",
                  histCount, g_temp, g_hum, g_pm25, (int)dustFresh());
  }

  if (now - tDiag >= 1000UL) {        // prints only when a sensor's health level changes
    tDiag = now;
    reportDiag(false);
  }

  if (PELTIER_MAX_MS && g_peltier && now - g_peltierSince >= PELTIER_MAX_MS) {
    Serial.println("[SAFE] Peltier max run time reached");
    setPeltier(false);
  }

  if (now - tLog >= 10000UL) {
    tLog = now;
    Serial.printf("[SYS]  heap free=%u min=%u maxblk=%u\n",
                  (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(),
                  (unsigned)ESP.getMaxAllocHeap());
#if DEBUG_MODE
    reportDiag(true);                 // full sensor dump every 10 s
#endif
  }

  delay(2);
}
