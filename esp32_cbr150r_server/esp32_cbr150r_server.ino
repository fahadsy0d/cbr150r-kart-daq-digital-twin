/*
 * esp32_cbr150r_server.ino — Honda CBR150R Go-Kart Standalone Telemetry Server
 * Target: Any ESP32 (ESP32, ESP32-S3, ESP32-C3) — Uses ONLY built-in ESP32 Core libraries
 *
 * Works with ZERO external Wi-Fi router or internet:
 *   1) Standalone Server (Wi-Fi SoftAP): ESP32 creates network "CBR150R-PITWALL"
 *      and serves a live pit-wall telemetry page at http://192.168.4.1/
 *   2) Zero-Wireless USB Serial: Simultaneously streams 28 Hz NDJSON @ 115200 baud
 *      compatible with cbr150r_kart_digital_twin.html ("USB Uno" Web Serial button).
 *
 * Note: This is an initial unhardened test build before adding Phase 2 security measures.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>
#include <string.h>

// ==================== STANDALONE AP SETTINGS ====================
static const char* AP_SSID = "CBR150R-PITWALL";
static const char* AP_PASS = "kart150r"; // Min 8 chars for WPA2-PSK
WebServer server(80);

// ==================== VERIFIED CBR150R & KART CONSTANTS ====================
static const float CBR_PRIMARY      = 3.260f;
static const float CBR_GEARS[7]     = { 0.0f, 3.083f, 1.941f, 1.500f, 1.227f, 1.041f, 0.923f };
static const float CBR_FINAL_DRIVE  = 3.00f;
static const float KART_TIRE_R      = 0.146f;
static const float KART_TIRE_CIRC   = 2.0f * 3.14159265f * KART_TIRE_R;
static const float KART_WHEELBASE   = 1.197f;
static const float KART_MASS_KG     = 150.0f;
static const float MAX_STEER_RAD    = 0.5585f;

static const float CBR_IDLE_RPM     = 1400.0f;
static const float CBR_SHIFT_RPM    = 10200.0f;
static const float CBR_DOWN_RPM     = 5200.0f;
static const float CBR_REDLINE_RPM  = 11400.0f;

// ==================== TELEMETRY & SIM STATE ====================
enum SimMode : uint8_t { MODE_AUTO = 0, MODE_MANUAL = 1 };
enum FaultCode : uint8_t { FLT_NONE = 0, FLT_SLIP = 1, FLT_HEAT = 2, FLT_LOCK = 3 };

static SimMode   simMode       = MODE_AUTO;
static FaultCode activeFault   = FLT_NONE;
static float     pitLimiterRpm = 0.0f;

static float   simSpeedMs    = 0.0f;
static float   simRpm        = CBR_IDLE_RPM;
static float   simWrpm       = 0.0f;
static uint8_t simGear       = 1;
static float   simThr        = 0.0f;
static float   simBrk        = 0.0f;
static float   simClt        = 0.0f;
static float   simStr        = 0.0f;
static float   simEct        = 82.0f;
static float   simGx         = 0.0f;
static float   simGy         = 0.0f;
static float   lapProgress   = 0.0f;
static float   shiftCltTimer = 0.0f;

static float   manThr  = 0.0f;
static float   manBrk  = 0.0f;
static float   manStr  = 0.0f;
static uint8_t manGear = 1;

static uint32_t simResetMs = 0;
static uint32_t lastPhysMs = 0;
static uint32_t lastTxMs   = 0;

static char    cmdBuf[64];
static uint8_t cmdLen = 0;

// Compact track profile (steer %, target speed m/s) for standalone demo loop
struct TrackPt { int8_t strPct; uint8_t spdDm; };
static const TrackPt TRACK[16] = {
  {   0, 185 }, {   0, 190 }, {  10, 145 }, {  75,  64 },
  {  20, 110 }, { -45, 102 }, {  35, 106 }, {   0, 172 },
  { -25, 138 }, {  65,  70 }, { -70,  68 }, {   0, 160 },
  {  38, 112 }, { -55,  84 }, {   0, 168 }, {   0, 182 }
};

// ==================== EMBEDDED MATTE MOTORSPORT PIT-WALL UI ====================
static const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>CBR150R // KART SERVER</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: #090a0c; color: #edf0f5; font-family: ui-monospace, SFMono-Regular, Menlo, monospace; padding: 12px; }
  .bar { display: flex; justify-content: space-between; align-items: center; background: #15181e; border: 1px solid #252a34; padding: 8px 10px; margin-bottom: 8px; font-size: 12px; }
  .badge { padding: 2px 6px; border: 1px solid #10b981; color: #a7f3d0; background: #064e3b; font-size: 10px; }
  .badge.off { border-color: #ef4444; color: #fecaca; background: #450a0a; }
  .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(150px, 1fr)); gap: 6px; margin-bottom: 8px; }
  .cell { background: #111317; border: 1px solid #252a34; padding: 10px; }
  .lbl { font-size: 10px; color: #646d7d; letter-spacing: 0.08em; margin-bottom: 4px; }
  .val { font-size: 24px; font-weight: 700; color: #edf0f5; }
  .sub { font-size: 11px; color: #9aa3b2; margin-top: 2px; }
  .amber { color: #f59e0b; } .cyan { color: #38bdf8; } .green { color: #10b981; } .red { color: #ef4444; }
  .track { height: 6px; background: #1b1f27; border: 1px solid #252a34; margin-top: 6px; }
  .fill-g { height: 100%; background: #10b981; width: 0%; }
  .fill-r { height: 100%; background: #ef4444; width: 0%; }
  .ctrls { display: flex; flex-wrap: wrap; gap: 6px; background: #111317; border: 1px solid #252a34; padding: 8px; }
  button { background: #1b1f27; border: 1px solid #252a34; color: #edf0f5; padding: 6px 10px; font: inherit; font-size: 11px; cursor: pointer; text-transform: uppercase; }
  button:hover { border-color: #38bdf8; }
</style>
</head>
<body>
  <div class="bar">
    <div><strong>CBR150R // ON-KART SERVER</strong> <span style="color:#646d7d">192.168.4.1</span></div>
    <div><span id="link" class="badge off">CONNECTING</span> <span id="rate" style="color:#9aa3b2;margin-left:6px">0 Hz</span></div>
  </div>
  <div class="grid">
    <div class="cell"><div class="lbl">GEAR</div><div id="gear" class="val amber">1</div><div class="sub">CBR150R 6-SPD</div></div>
    <div class="cell"><div class="lbl">ENGINE RPM</div><div id="rpm" class="val cyan">1400</div><div class="sub">REDLINE 11400</div></div>
    <div class="cell"><div class="lbl">SPEED (KM/H)</div><div id="spd" class="val">0.0</div><div id="wrpm" class="sub">WRPM 0</div></div>
    <div class="cell"><div class="lbl">COOLANT (ECT)</div><div id="ect" class="val">82.0 C</div><div id="flt" class="sub green">FAULT: NONE</div></div>
    <div class="cell">
      <div class="lbl">THROTTLE</div><div id="thr" class="val green">0%</div>
      <div class="track"><div id="bar-thr" class="fill-g"></div></div>
    </div>
    <div class="cell">
      <div class="lbl">REAR BRAKE</div><div id="brk" class="val red">0%</div>
      <div class="track"><div id="bar-brk" class="fill-r"></div></div>
    </div>
    <div class="cell"><div class="lbl">STEER / CLUTCH</div><div id="str" class="val">0 deg</div><div id="clt" class="sub">CLUTCH 0%</div></div>
    <div class="cell"><div class="lbl">G-LOAD (LON / LAT)</div><div id="gxy" class="val">0.00 / 0.00</div><div id="uptime" class="sub">T+ 0.0 s</div></div>
  </div>
  <div class="ctrls">
    <button onclick="sendCmd('FLT:NONE')">Normal</button>
    <button onclick="sendCmd('FLT:SLIP')">Inject Slip</button>
    <button onclick="sendCmd('FLT:HEAT')">Inject Heat</button>
    <button onclick="sendCmd('FLT:LOCK')">Inject Lock</button>
    <button onclick="sendCmd('LIM:6000')">Pit Lim 6k</button>
    <button onclick="sendCmd('LIM:0')">Lim Off</button>
    <button onclick="sendCmd('RST')">Reset</button>
  </div>
<script>
let pkts = 0, lastSec = performance.now();
const fltNames = ['NONE','SLIP','HEAT','LOCK'];
async function poll() {
  try {
    const r = await fetch('/api/telemetry', { cache: 'no-store' });
    const d = await r.json();
    pkts++;
    document.getElementById('link').textContent = 'KART LINK LIVE';
    document.getElementById('link').className = 'badge';
    document.getElementById('gear').textContent = d.gear === 0 ? 'N' : d.gear;
    document.getElementById('rpm').textContent = d.rpm;
    const kmh = (d.wrpm * 2 * Math.PI * 0.146 / 60 * 3.6).toFixed(1);
    document.getElementById('spd').textContent = kmh;
    document.getElementById('wrpm').textContent = 'WRPM ' + d.wrpm;
    document.getElementById('ect').textContent = d.ect.toFixed(1) + ' C';
    document.getElementById('flt').textContent = 'FAULT: ' + (fltNames[d.flt] || d.flt);
    document.getElementById('flt').className = 'sub ' + (d.flt ? 'red' : 'green');
    const tp = Math.round(d.thr * 100), bp = Math.round(d.brk * 100);
    document.getElementById('thr').textContent = tp + '%';
    document.getElementById('bar-thr').style.width = tp + '%';
    document.getElementById('brk').textContent = bp + '%';
    document.getElementById('bar-brk').style.width = bp + '%';
    document.getElementById('str').textContent = Math.round(d.str * 32) + ' deg';
    document.getElementById('clt').textContent = 'CLUTCH ' + Math.round(d.clt * 100) + '%';
    document.getElementById('gxy').textContent = d.gx.toFixed(2) + ' / ' + d.gy.toFixed(2);
    document.getElementById('uptime').textContent = 'T+ ' + (d.t / 1000).toFixed(1) + ' s';
  } catch (e) {
    document.getElementById('link').textContent = 'LINK LOST';
    document.getElementById('link').className = 'badge off';
  }
  const now = performance.now();
  if (now - lastSec >= 1000) {
    document.getElementById('rate').textContent = pkts + ' Hz';
    pkts = 0; lastSec = now;
  }
  setTimeout(poll, 50); // 20 Hz polling
}
function sendCmd(c) { fetch('/api/cmd?c=' + encodeURIComponent(c), { method: 'POST' }); }
poll();
</script>
</body>
</html>)rawliteral";

// ==================== PHYSICS HELPERS ====================
static float clampf(float v, float lo, float hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static float cbrTorqueNm(float rpm) {
  if (rpm <= 1400.0f) return 7.50f;
  if (rpm < 4000.0f)  return 7.50f + (rpm - 1400.0f) * ((9.40f - 7.50f) / 2600.0f);
  if (rpm < 6500.0f)  return 9.40f + (rpm - 4000.0f) * ((11.20f - 9.40f) / 2500.0f);
  if (rpm < 8500.0f)  return 11.20f + (rpm - 6500.0f) * ((12.66f - 11.20f) / 2000.0f);
  if (rpm < 10500.0f) return 12.66f + (rpm - 8500.0f) * ((11.46f - 12.66f) / 2000.0f);
  if (rpm < 11400.0f) return 11.46f + (rpm - 10500.0f) * ((9.80f - 11.46f) / 900.0f);
  return 0.0f;
}

static void resetSimulation() {
  simResetMs = millis();
  simSpeedMs = 0.0f; simRpm = CBR_IDLE_RPM; simWrpm = 0.0f; simGear = 1;
  simThr = 0.0f; simBrk = 0.0f; simClt = 0.0f; simStr = 0.0f;
  simEct = 82.0f; simGx = 0.0f; simGy = 0.0f; lapProgress = 0.0f; shiftCltTimer = 0.0f;
  activeFault = FLT_NONE; pitLimiterRpm = 0.0f;
  manThr = 0.0f; manBrk = 0.0f; manStr = 0.0f; manGear = 1;
}

static void stepPhysics(float dt) {
  if (simMode == MODE_AUTO) {
    float fIdx = lapProgress * 16.0f;
    uint8_t i0 = ((uint8_t)fIdx) % 16;
    uint8_t i1 = (i0 + 1) % 16;
    float frac = fIdx - floorf(fIdx);
    float strTarget = ((float)TRACK[i0].strPct + ((float)TRACK[i1].strPct - (float)TRACK[i0].strPct) * frac) * 0.01f;
    float spdTarget = (float)TRACK[(i0 + 1) % 16].spdDm * 0.1f;

    simStr += (strTarget - simStr) * clampf(dt * 8.0f, 0.0f, 1.0f);
    float err = spdTarget - simSpeedMs;
    if (err < -0.6f) { simThr = 0.0f; simBrk = clampf((-err - 0.5f) * 0.28f, 0.15f, 0.95f); }
    else if (err > 0.4f) { simThr = clampf(0.55f + err * 0.25f, 0.55f, 1.0f); simBrk = 0.0f; }
    else { simThr = 0.42f; simBrk = 0.0f; }
  } else {
    simThr = manThr; simBrk = manBrk; simStr = manStr; simGear = manGear;
  }

  float maxRpm = (pitLimiterRpm > 1400.0f) ? pitLimiterRpm : CBR_REDLINE_RPM;
  float gRatio = (simGear >= 1 && simGear <= 6) ? CBR_GEARS[simGear] : 0.0f;
  float totalRatio = (gRatio > 0.0f) ? (CBR_PRIMARY * gRatio * CBR_FINAL_DRIVE) : 0.0f;

  if (shiftCltTimer > 0.0f) shiftCltTimer = fmaxf(0.0f, shiftCltTimer - dt);

  float wheelRpmTrue = (simSpeedMs / KART_TIRE_CIRC) * 60.0f;
  float coupledRpm   = (totalRatio > 0.0f) ? (wheelRpmTrue * totalRatio) : CBR_IDLE_RPM;
  float launchSlip   = (simGear == 1 && coupledRpm < 3600.0f && simThr > 0.05f)
                       ? clampf((3600.0f - coupledRpm) / 3600.0f, 0.0f, 0.85f) : 0.0f;
  simClt = (shiftCltTimer > 0.0f) ? clampf(shiftCltTimer / 0.12f, 0.0f, 0.70f) : launchSlip;

  float tEng = (simRpm < maxRpm) ? (cbrTorqueNm(fmaxf(CBR_IDLE_RPM, simRpm)) * simThr) : 0.0f;
  float fDrive = (totalRatio > 0.0f) ? ((tEng * totalRatio * 0.88f * (1.0f - 0.75f * simClt)) / KART_TIRE_R) : 0.0f;
  float aDrive = clampf(fDrive / KART_MASS_KG, 0.0f, 0.88f * 9.81f);
  float aBrake = simBrk * (0.82f * 9.81f);
  float fDrag  = (0.5f * 1.225f * 0.72f * simSpeedMs * simSpeedMs) + (0.015f * KART_MASS_KG * 9.81f);
  float aDrag  = (simSpeedMs > 0.15f) ? (fDrag / KART_MASS_KG) : 0.0f;
  float aNet   = aDrive - aBrake - aDrag;

  float vGearCap = (totalRatio > 0.0f) ? ((maxRpm / totalRatio) * KART_TIRE_CIRC / 60.0f) : 35.0f;
  simSpeedMs = clampf(simSpeedMs + aNet * dt, 0.0f, 35.0f);
  if (totalRatio > 0.0f && simSpeedMs > vGearCap && simClt < 0.25f) {
    simSpeedMs += (vGearCap - simSpeedMs) * clampf(dt * 10.0f, 0.0f, 1.0f);
    if (aNet > 0.0f) aNet = 0.0f;
  }

  wheelRpmTrue = (simSpeedMs / KART_TIRE_CIRC) * 60.0f;
  if (simMode == MODE_AUTO) {
    float checkRpm = wheelRpmTrue * totalRatio;
    if (checkRpm >= CBR_SHIFT_RPM && simGear < 6 && pitLimiterRpm <= 0.0f) { simGear++; shiftCltTimer = 0.12f; }
    else if (checkRpm <= CBR_DOWN_RPM && simGear > 1 && simBrk > 0.08f) { simGear--; shiftCltTimer = 0.10f; }
    gRatio = CBR_GEARS[simGear];
    totalRatio = CBR_PRIMARY * gRatio * CBR_FINAL_DRIVE;
  }

  float lockRpm = fmaxf(CBR_IDLE_RPM, wheelRpmTrue * totalRatio + simThr * 240.0f);
  float freeRpm = CBR_IDLE_RPM + simThr * (maxRpm - CBR_IDLE_RPM);
  float targetRpm = clampf(lockRpm * (1.0f - simClt) + freeRpm * simClt, CBR_IDLE_RPM, maxRpm);
  simRpm += (targetRpm - simRpm) * clampf(dt * 18.0f, 0.0f, 1.0f);

  simWrpm = wheelRpmTrue;
  if (activeFault == FLT_SLIP && simThr > 0.15f) simWrpm *= 0.74f;
  else if (activeFault == FLT_LOCK && (simBrk > 0.10f || simMode == MODE_AUTO)) simWrpm = 0.0f;

  simGx = clampf(aNet / 9.81f, -0.82f, 0.88f);
  simGy = clampf(((simSpeedMs * simSpeedMs * tanf(simStr * MAX_STEER_RAD)) / KART_WHEELBASE) / 9.81f, -1.35f, 1.35f);
  float targetEct = (activeFault == FLT_HEAT) ? 114.0f : (83.5f + simThr * 10.5f);
  simEct += (targetEct - simEct) * dt * ((activeFault == FLT_HEAT) ? 0.55f : 0.18f);

  lapProgress += (simSpeedMs * dt) / 520.0f;
  if (lapProgress >= 1.0f) lapProgress -= floorf(lapProgress);
}

// ==================== COMMAND HANDLER (SERIAL + HTTP) ====================
static void processCommand(char* line) {
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n' || line[len - 1] == ' ')) line[--len] = '\0';
  if (len == 0) return;

  if (strcmp(line, "MODE:AUTO") == 0) simMode = MODE_AUTO;
  else if (strcmp(line, "MODE:MAN") == 0) { simMode = MODE_MANUAL; manGear = simGear; }
  else if (strncmp(line, "DRV:", 4) == 0) {
    char* tok = strtok(line + 4, ",");
    if (tok) manThr = clampf(atof(tok), 0.0f, 1.0f);
    if ((tok = strtok(NULL, ","))) manBrk = clampf(atof(tok), 0.0f, 1.0f);
    if ((tok = strtok(NULL, ","))) manStr = clampf(atof(tok), -1.0f, 1.0f);
    if ((tok = strtok(NULL, ","))) { int g = atoi(tok); manGear = (uint8_t)constrain(g, 0, 6); }
    simMode = MODE_MANUAL;
  } else if (strcmp(line, "FLT:NONE") == 0) activeFault = FLT_NONE;
  else if (strcmp(line, "FLT:SLIP") == 0) activeFault = FLT_SLIP;
  else if (strcmp(line, "FLT:HEAT") == 0) activeFault = FLT_HEAT;
  else if (strcmp(line, "FLT:LOCK") == 0) activeFault = FLT_LOCK;
  else if (strncmp(line, "LIM:", 4) == 0) { int l = atoi(line + 4); pitLimiterRpm = (l > 1400) ? (float)l : 0.0f; }
  else if (strcmp(line, "RST") == 0) resetSimulation();
}

static int buildJsonPacket(char* buf, size_t cap, uint32_t nowMs) {
  return snprintf(
    buf, cap,
    "{\"t\":%lu,\"rpm\":%ld,\"wrpm\":%ld,\"gear\":%u,\"thr\":%.2f,\"brk\":%.2f,\"clt\":%.2f,\"str\":%.2f,\"ect\":%.1f,\"gx\":%.2f,\"gy\":%.2f,\"flt\":%u}",
    (unsigned long)(nowMs - simResetMs),
    lroundf(simRpm), lroundf(simWrpm), (unsigned int)simGear,
    simThr, simBrk, simClt, simStr, simEct, simGx, simGy, (unsigned int)activeFault
  );
}

// ==================== SETUP & MAIN LOOP ====================
void setup() {
  Serial.begin(115200);
  resetSimulation();

  // Start private on-kart Wi-Fi Access Point (no router or internet needed)
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", INDEX_HTML);
  });

  server.on("/api/telemetry", HTTP_GET, []() {
    char json[160];
    buildJsonPacket(json, sizeof(json), millis());
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "application/json", json);
  });

  server.on("/api/cmd", HTTP_POST, []() {
    if (server.hasArg("c")) {
      String c = server.arg("c");
      char buf[64];
      c.toCharArray(buf, sizeof(buf));
      processCommand(buf);
    }
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "text/plain", "OK");
  });

  server.begin();
  lastPhysMs = millis();
  lastTxMs   = lastPhysMs;
}

void loop() {
  server.handleClient();

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdLen > 0) { cmdBuf[cmdLen] = '\0'; processCommand(cmdBuf); cmdLen = 0; }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }

  uint32_t nowMs = millis();
  if ((nowMs - lastPhysMs) >= 10UL) {
    float dt = (float)(nowMs - lastPhysMs) * 0.001f;
    if (dt > 0.05f) dt = 0.05f;
    lastPhysMs = nowMs;
    stepPhysics(dt);
  }

  // Zero-Wi-Fi fallback: also stream 28 Hz NDJSON over USB Serial
  if ((nowMs - lastTxMs) >= 36UL) {
    lastTxMs = nowMs;
    char json[160];
    buildJsonPacket(json, sizeof(json), nowMs);
    Serial.println(json);
  }
}
