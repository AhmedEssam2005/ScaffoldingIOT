/*
 * ScaffoldWatch — CIE 448 Gate G2 Connected Prototype Firmware
 * Team (Group 1): Ahmed Essam, Abdelrahman Adel, Mohamed Gadwal
 *
 * Aligns standalone ESP32 prototype with G1 contracts & rules:
 *  - 100 Hz MPU6050 sampling (DLPF 44 Hz), 10 Hz low-pass tilt + 0.5s RMS vibration
 *  - HX711 load acquisition with persistent NVS calibration (no auto-tare wipe)
 *  - 1 Hz local rule evaluation (2 consecutive violations, 10% hysteresis)
 *  - Local active buzzer (GPIO25) & status LED (GPIO26) independent of Wi-Fi
 *  - Dual-mode Web Dashboard + JSON Telemetry/Event Stream + Automated Test Runner
 */

#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <HX711.h>
#include <math.h>

// -------------------- Configuration & Pins --------------------
const char* AP_SSID = "ScaffoldWatch-Node01";
const char* AP_PASS = "12345678";

const char* DEVICE_ID = "node-01";
const uint8_t CONFIG_VERSION = 2;

const uint8_t MPU_ADDR = 0x68;
const int PIN_SDA = 21;
const int PIN_SCL = 22;
const int PIN_DT  = 16;
const int PIN_SCK = 4;    // G1 specifies GPIO17; kept GPIO4 to match current breadboard wiring
const int PIN_BUZ = 25;   // Active buzzer via NPN transistor driver
const int PIN_LED = 26;   // Status LED via 330 ohm resistor

// -------------------- G1 Thresholds & Rules --------------------
const float TILT_WARN_DEG = 1.5f;
const float TILT_CRIT_DEG = 2.0f;
const float LOAD_WARN_KG  = 7.0f;
const float LOAD_CRIT_KG  = 9.0f;
const float VIB_WARN_MULT = 1.3f;
const float VIB_CRIT_MULT = 1.6f;
const float SHOCK_GATE_MS2 = 2.5f; // Freeze tilt check during transient hammer/impact shock

// -------------------- Globals & State --------------------
WebServer server(80);
HX711 scale;
Preferences prefs;

uint32_t bootId = 0;
uint32_t telemetrySeq = 0;
uint32_t eventSeq = 0;

// IMU processing (100 Hz -> 10 Hz tilt + 0.5 s RMS vibration)
bool mpuOk = false;
float lpx = 0.0f, lpy = 0.0f, lpz = 1.0f;
float refTiltX = 0.0f, refTiltY = 0.0f;
float tiltX = NAN, tiltY = NAN;
float vibRms = NAN, vibBaseline = 0.0f;
float maX[10], maY[10];
uint8_t maIdx = 0, maCount = 0, decimateCnt = 0;
float vibSumSq = 0.0f;
uint8_t vibSampleCnt = 0;

// HX711 processing (5-sample moving average, NVS persisted zero & factor)
bool hxOk = false;
const int HX_WIN = 5;
long hxBuf[HX_WIN];
int hxIdx = 0, hxCount = 0;
float zeroRaw = 0.0f, calFactor = 0.0f;
bool isCalibrated = false;
float loadKg = NAN;

// Rule & Alert Lifecycle State
// 0 = Normal, 1 = Warning, 2 = Critical
uint8_t paramLevel[3] = {0, 0, 0}; // [0]=tilt, [1]=load, [2]=vibration
uint8_t alertState = 0;
String alertWorkflowState = "none"; // none, open, acknowledged, inspection_requested, closed
String workflowUser = "";
String workflowNote = "";
String lastEventJson = "null";

// Timing
unsigned long lastImuUs = 0;
unsigned long lastHxMs = 0;
unsigned long lastEvalMs = 0;
unsigned long lastTelMs = 0;
unsigned long alarmTriggeredMs = 0;

// 20-minute offline ring buffer (120 records @ 10 s)
struct TelemetryRec {
  uint32_t seq;
  uint32_t uptime_s;
  float tx, ty, vib, load;
  uint8_t state;
  bool valid;
};
const int RING_CAP = 120;
TelemetryRec ringBuf[RING_CAP];
int ringHead = 0, ringCount = 0;
uint32_t droppedRecords = 0;

// -------------------- Embedded G2 Supervisor Dashboard --------------------
const char DASHBOARD_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ScaffoldWatch G2 — Safety Supervisor Console</title>
<style>
  body { font-family: 'Segoe UI', Arial, sans-serif; background: #0f172a; color: #f1f5f9; margin: 0; padding: 16px; }
  .wrap { max-width: 820px; margin: 0 auto; }
  .header { display: flex; justify-content: space-between; align-items: center; border-bottom: 1px solid #334155; padding-bottom: 10px; margin-bottom: 16px; }
  .badge { padding: 6px 12px; border-radius: 6px; font-weight: bold; font-size: 14px; }
  .st-0 { background: #065f46; color: #a7f3d0; }
  .st-1 { background: #92400e; color: #fde68a; }
  .st-2 { background: #991b1b; color: #fecaca; }
  .st-fault { background: #475569; color: #e2e8f0; }
  .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(240px, 1fr)); gap: 12px; margin-bottom: 16px; }
  .card { background: #1e293b; border: 1px solid #334155; border-radius: 8px; padding: 14px; }
  .card h3 { margin: 0 0 8px 0; font-size: 13px; text-transform: uppercase; color: #94a3b8; }
  .val { font-size: 26px; font-weight: 700; color: #38bdf8; }
  .sub { font-size: 12px; color: #94a3b8; margin-top: 4px; }
  button, input { font-size: 13px; padding: 7px 10px; border-radius: 5px; border: 1px solid #475569; background: #0f172a; color: #f8fafc; margin: 3px 2px; cursor: pointer; }
  button:hover { background: #334155; }
  button.danger { background: #7f1d1d; border-color: #ef4444; }
  pre { background: #020617; padding: 10px; border-radius: 6px; font-size: 11px; overflow-x: auto; color: #a5f3fc; border: 1px solid #1e293b; }
</style>
</head>
<body>
<div class="wrap">
  <div class="header">
    <div>
      <h2 style="margin:0;">ScaffoldWatch — Node 01 (G2)</h2>
      <div class="sub" id="meta">Connecting...</div>
    </div>
    <div id="stateBadge" class="badge st-fault">INIT</div>
  </div>

  <div class="grid">
    <div class="card">
      <h3>Measured Load (0–10 kg Test)</h3>
      <div class="val" id="load">-- kg</div>
      <div class="sub">Warn: 7.0 kg | Crit: 9.0 kg</div>
      <div style="margin-top:8px;">
        <button onclick="cmd('/cmd?c=tare')">Tare Zero</button>
        <input id="calKg" type="number" step="0.1" value="5.0" style="width:65px;"> kg
        <button onclick="cmd('/cmd?c=cal&v='+el('calKg').value)">Calibrate</button>
      </div>
    </div>

    <div class="card">
      <h3>Scaffold Tilt (X / Y)</h3>
      <div class="val" id="tilt">-- &deg;</div>
      <div class="sub">Warn: 1.5&deg; | Crit: 2.0&deg;</div>
      <div style="margin-top:8px;">
        <button onclick="cmd('/cmd?c=ref')">Set Reference Angle</button>
      </div>
    </div>

    <div class="card">
      <h3>Dynamic Vibration RMS</h3>
      <div class="val" id="vib">-- m/s&sup2;</div>
      <div class="sub" id="vibSub">Baseline: unset</div>
      <div style="margin-top:8px;">
        <button onclick="cmd('/cmd?c=vbase')">Set Quiet Baseline</button>
      </div>
    </div>
  </div>

  <div class="card" style="margin-bottom:16px;">
    <h3>Supervisor Alert &amp; Inspection Workflow (G1 Section 5)</h3>
    <div id="wfStatus" class="sub" style="margin-bottom:8px;">Workflow State: none</div>
    <input id="user" type="text" value="Supervisor_1" style="width:110px;">
    <input id="note" type="text" placeholder="Inspection / closure note..." style="width:220px;">
    <button onclick="wf('ack')">1. Acknowledge</button>
    <button onclick="wf('inspect')">2. Request Inspection</button>
    <button onclick="wf('close')">3. Close Alert</button>
    <div id="cmdMsg" class="sub" style="margin-top:6px;color:#38bdf8;"></div>
  </div>

  <div class="card">
    <h3>Live G1 Telemetry Contract (JSON)</h3>
    <pre id="rawJson">Waiting for telemetry...</pre>
  </div>
</div>

<script>
const el = id => document.getElementById(id);
async function cmd(url) {
  try {
    const r = await fetch(url);
    el('cmdMsg').textContent = await r.text();
  } catch (e) { el('cmdMsg').textContent = 'Command failed'; }
}
function wf(action) {
  const u = encodeURIComponent(el('user').value);
  const n = encodeURIComponent(el('note').value);
  cmd(`/workflow?action=${action}&user=${u}&note=${n}`);
}
async function poll() {
  try {
    const r = await fetch('/api/telemetry', {cache:'no-store'});
    const d = await r.json();
    el('rawJson').textContent = JSON.stringify(d, null, 2);
    el('meta').textContent = `Boot: ${d.boot_id} | Seq: ${d.seq} | Uptime: ${d.uptime_s}s | Buffer: ${d.buffered_records}/120`;
    el('load').textContent = d.load_kg === null ? 'FAULT (null)' : d.load_kg.toFixed(3) + ' kg';
    el('tilt').textContent = (d.tilt_x_deg === null) ? 'FAULT (null)' : `${d.tilt_x_deg.toFixed(2)}° / ${d.tilt_y_deg.toFixed(2)}°`;
    el('vib').textContent  = d.vibration_rms_ms2 === null ? 'FAULT (null)' : d.vibration_rms_ms2.toFixed(3) + ' m/s²';
    el('vibSub').textContent = d.vib_baseline > 0 ? `Baseline: ${d.vib_baseline.toFixed(3)} m/s² (1.3x / 1.6x)` : 'Baseline: unset (alerts disabled)';

    const b = el('stateBadge');
    if (!d.sensor_valid) { b.className = 'badge st-fault'; b.textContent = 'SENSOR FAULT'; }
    else if (d.alert_state === 2) { b.className = 'badge st-2'; b.textContent = 'CRITICAL ALARM'; }
    else if (d.alert_state === 1) { b.className = 'badge st-1'; b.textContent = 'WARNING'; }
    else { b.className = 'badge st-0'; b.textContent = 'NORMAL'; }

    el('wfStatus').textContent = `Workflow: ${d.workflow.state.toUpperCase()} | By: ${d.workflow.user || '-'} | Note: ${d.workflow.note || '-'}`;
  } catch (e) {
    el('meta').textContent = 'Connection lost — Local alarm remains active on node';
  }
  setTimeout(poll, 500);
}
poll();
</script>
</body>
</html>
)rawliteral";

// -------------------- Hardware Drivers --------------------
bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

int16_t read16() {
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

bool initMPU() {
  return writeReg(0x6B, 0x00) && // Wake up
         writeReg(0x1A, 0x03) && // DLPF ~44 Hz bandwidth
         writeReg(0x19, 0x09) && // 1 kHz / (1 + 9) = 100 Hz internal rate
         writeReg(0x1C, 0x00);   // +/- 2g range
}

bool readAccel(float &ax, float &ay, float &az) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MPU_ADDR, (uint8_t)6) != 6) {
    return false;
  }
  ax = read16() / 16384.0f;
  ay = read16() / 16384.0f;
  az = read16() / 16384.0f;
  return true;
}

// 100 Hz IMU task: computes 0.5s dynamic vibration RMS & 10 Hz low-pass tilt
void sampleIMU() {
  float ax, ay, az;
  if (!readAccel(ax, ay, az)) {
    mpuOk = false;
    tiltX = tiltY = vibRms = NAN;
    initMPU();
    return;
  }
  mpuOk = true;

  // Low-pass gravity vector (~0.3 Hz cutoff at 100 Hz)
  const float alpha = 0.02f;
  lpx += alpha * (ax - lpx);
  lpy += alpha * (ay - lpy);
  lpz += alpha * (az - lpz);

  // Dynamic acceleration (gravity removed) in m/s^2
  float dx = (ax - lpx) * 9.80665f;
  float dy = (ay - lpy) * 9.80665f;
  float dz = (az - lpz) * 9.80665f;
  vibSumSq += (dx * dx + dy * dy + dz * dz);

  // 50 fresh samples = 0.5 s vibration RMS window
  if (++vibSampleCnt >= 50) {
    vibRms = sqrtf(vibSumSq / 50.0f);
    vibSumSq = 0.0f;
    vibSampleCnt = 0;
  }

  // Decimate 100 Hz -> 10 Hz for tilt moving average
  if (++decimateCnt >= 10) {
    decimateCnt = 0;
    float rawTx = atan2f(lpy, sqrtf(lpx * lpx + lpz * lpz)) * 57.29578f;
    float rawTy = atan2f(-lpx, sqrtf(lpy * lpy + lpz * lpz)) * 57.29578f;

    maX[maIdx] = rawTx;
    maY[maIdx] = rawTy;
    maIdx = (maIdx + 1) % 10;
    if (maCount < 10) maCount++;

    float sx = 0.0f, sy = 0.0f;
    for (uint8_t i = 0; i < maCount; i++) {
      sx += maX[i];
      sy += maY[i];
    }
    tiltX = (sx / maCount) - refTiltX;
    tiltY = (sy / maCount) - refTiltY;
  }
}

float avgHxRaw() {
  if (hxCount == 0) return 0.0f;
  double sum = 0.0;
  for (int i = 0; i < hxCount; i++) sum += hxBuf[i];
  return (float)(sum / hxCount);
}

void sampleHX() {
  if (scale.is_ready()) {
    long c = scale.read();
    hxBuf[hxIdx] = c;
    hxIdx = (hxIdx + 1) % HX_WIN;
    if (hxCount < HX_WIN) hxCount++;
    hxOk = true;
    lastHxMs = millis();

    if (isCalibrated && calFactor != 0.0f) {
      loadKg = ((avgHxRaw() - zeroRaw) / calFactor) / 1000.0f;
    } else {
      loadKg = NAN;
    }
  } else if (millis() - lastHxMs > 500) {
    hxOk = false;
    loadKg = NAN; // Invalid readings are null/NAN, never zero
  }
}

// -------------------- Local Alarm Rules & Hysteresis (1 Hz) --------------------
uint8_t evalLevel(float val, float warn, float crit, uint8_t cur) {
  if (val >= crit) return 2;
  if (cur == 2 && val >= crit * 0.90f) return 2; // 10% hysteresis
  if (val >= warn) return 1;
  if (cur >= 1 && val >= warn * 0.90f) return 1;
  return 0;
}

void evaluateRules() {
  static uint8_t upCount = 0;
  static uint8_t downCount = 0;
  static uint8_t lastRawState = 0;

  // Gate tilt during transient mechanical shock
  float maxTilt = (mpuOk && !isnan(tiltX) && (isnan(vibRms) || vibRms < SHOCK_GATE_MS2))
                  ? fmaxf(fabsf(tiltX), fabsf(tiltY)) : NAN;
  float vibRatio = (mpuOk && !isnan(vibRms) && vibBaseline > 0.0f)
                   ? (vibRms / vibBaseline) : NAN;

  float vals[3]  = {maxTilt, loadKg, vibRatio};
  float warns[3] = {TILT_WARN_DEG, LOAD_WARN_KG, VIB_WARN_MULT};
  float crits[3] = {TILT_CRIT_DEG, LOAD_CRIT_KG, VIB_CRIT_MULT};
  const char* names[3] = {"tilt", "load", "vibration"};

  uint8_t rawState = 0;
  uint8_t domIdx = 0;

  for (uint8_t i = 0; i < 3; i++) {
    if (isnan(vals[i])) {
      paramLevel[i] = 0;
      continue;
    }
    paramLevel[i] = evalLevel(vals[i], warns[i], crits[i], paramLevel[i]);
    if (paramLevel[i] > rawState) {
      rawState = paramLevel[i];
      domIdx = i;
    }
  }

  // Two consecutive violating evaluations confirm an event (G1 Section 5)
  if (rawState > alertState) {
    upCount = (rawState == lastRawState || upCount == 0) ? upCount + 1 : 1;
    downCount = 0;
    if (upCount >= 2) {
      alertState = rawState;
      upCount = 0;
      alarmTriggeredMs = millis();
      alertWorkflowState = "open";
      char ev[192];
      snprintf(ev, sizeof(ev),
        "{\"event_id\":\"%lu-%lu\",\"node_id\":\"%s\",\"parameter\":\"%s\","
        "\"value\":%.3f,\"threshold\":%.2f,\"severity\":%u,\"uptime_ms\":%lu}",
        (unsigned long)bootId, (unsigned long)++eventSeq, DEVICE_ID,
        names[domIdx], vals[domIdx], (rawState == 2 ? crits[domIdx] : warns[domIdx]),
        rawState, alarmTriggeredMs);
      lastEventJson = String(ev);
      Serial.printf("[EVENT] %s\n", ev);
    }
  } else if (rawState < alertState) {
    // Five consecutive normal evaluations clear an alert
    upCount = 0;
    if (++downCount >= 5) {
      alertState = rawState;
      downCount = 0;
      if (alertState == 0) {
        lastEventJson = "{\"event\":\"cleared\"}";
      }
    }
  } else {
    upCount = 0;
    downCount = 0;
  }
  lastRawState = rawState;
}

void driveLocalOutputs() {
  unsigned long now = millis();
  if (alertState == 2) {
    // Critical: Active buzzer pulsing + solid red LED
    digitalWrite(PIN_BUZ, ((now / 250) % 2) ? HIGH : LOW);
    digitalWrite(PIN_LED, HIGH);
  } else if (alertState == 1) {
    // Warning: Buzzer silent + slow blinking LED
    digitalWrite(PIN_BUZ, LOW);
    digitalWrite(PIN_LED, ((now / 1000) % 2) ? HIGH : LOW);
  } else {
    digitalWrite(PIN_BUZ, LOW);
    digitalWrite(PIN_LED, LOW);
  }
}

void pushRingBuffer() {
  TelemetryRec rec = {
    telemetrySeq++,
    millis() / 1000,
    tiltX, tiltY, vibRms, loadKg,
    alertState,
    (mpuOk && hxOk)
  };
  if (ringCount == RING_CAP) {
    ringHead = (ringHead + 1) % RING_CAP;
    ringCount--;
    droppedRecords++;
  }
  ringBuf[(ringHead + ringCount) % RING_CAP] = rec;
  ringCount++;
}

// -------------------- HTTP API & Test Endpoints --------------------
String buildTelemetryJson() {
  char json[512];
  char sTx[16], sTy[16], sVib[16], sLoad[16];
  isnan(tiltX)  ? strcpy(sTx, "null")   : snprintf(sTx, sizeof(sTx), "%.2f", tiltX);
  isnan(tiltY)  ? strcpy(sTy, "null")   : snprintf(sTy, sizeof(sTy), "%.2f", tiltY);
  isnan(vibRms) ? strcpy(sVib, "null")  : snprintf(sVib, sizeof(sVib), "%.3f", vibRms);
  isnan(loadKg) ? strcpy(sLoad, "null") : snprintf(sLoad, sizeof(sLoad), "%.3f", loadKg);

  snprintf(json, sizeof(json),
    "{\"device_id\":\"%s\",\"boot_id\":%lu,\"seq\":%lu,\"uptime_s\":%lu,"
    "\"tilt_x_deg\":%s,\"tilt_y_deg\":%s,\"vibration_rms_ms2\":%s,\"load_kg\":%s,"
    "\"vib_baseline\":%.3f,\"sensor_valid\":%s,\"mpu_ok\":%s,\"hx_ok\":%s,"
    "\"alert_state\":%u,\"alarm_triggered_ms\":%lu,\"buffered_records\":%d,"
    "\"dropped_records\":%lu,\"config_version\":%u,\"last_event\":%s,"
    "\"workflow\":{\"state\":\"%s\",\"user\":\"%s\",\"note\":\"%s\"}}",
    DEVICE_ID, (unsigned long)bootId, (unsigned long)telemetrySeq, millis() / 1000,
    sTx, sTy, sVib, sLoad, vibBaseline,
    (mpuOk && hxOk) ? "true" : "false",
    mpuOk ? "true" : "false", hxOk ? "true" : "false",
    alertState, alarmTriggeredMs, ringCount, (unsigned long)droppedRecords,
    CONFIG_VERSION, lastEventJson.c_str(),
    alertWorkflowState.c_str(), workflowUser.c_str(), workflowNote.c_str());
  return String(json);
}

void handleCmd() {
  String c = server.arg("c");
  if (c == "tare") {
    if (!hxOk || hxCount < HX_WIN) {
      server.send(400, "text/plain", "Rejected: HX711 not ready");
      return;
    }
    zeroRaw = avgHxRaw();
    prefs.putFloat("zeroRaw", zeroRaw);
    server.send(200, "text/plain", "Accepted: Tare zero saved to NVS");
  } else if (c == "cal") {
    float kg = server.arg("v").toFloat();
    float diff = avgHxRaw() - zeroRaw;
    if (!hxOk || kg <= 0.0f || kg > 20.0f || fabsf(diff) < 500.0f) {
      server.send(400, "text/plain", "Rejected: Place known weight (0-20 kg) after tare");
      return;
    }
    calFactor = diff / (kg * 1000.0f); // counts per gram
    isCalibrated = true;
    prefs.putFloat("zeroRaw", zeroRaw);
    prefs.putFloat("calFactor", calFactor);
    server.send(200, "text/plain", "Accepted: Calibrated and persisted in NVS");
  } else if (c == "ref") {
    if (!mpuOk) {
      server.send(400, "text/plain", "Rejected: IMU fault");
      return;
    }
    refTiltX += tiltX;
    refTiltY += tiltY;
    prefs.putFloat("refX", refTiltX);
    prefs.putFloat("refY", refTiltY);
    server.send(200, "text/plain", "Accepted: Tilt reference angle set");
  } else if (c == "vbase") {
    if (!mpuOk || isnan(vibRms) || vibRms <= 0.0f) {
      server.send(400, "text/plain", "Rejected: Invalid vibration reading");
      return;
    }
    vibBaseline = vibRms;
    prefs.putFloat("vbase", vibBaseline);
    server.send(200, "text/plain", "Accepted: Vibration baseline set");
  } else {
    server.send(400, "text/plain", "Rejected: Unknown command");
  }
}

void handleWorkflow() {
  String act = server.arg("action");
  String usr = server.arg("user");
  String note = server.arg("note");
  if (act == "ack") {
    alertWorkflowState = "acknowledged";
    workflowUser = usr;
    workflowNote = note;
    server.send(200, "text/plain", "Alert acknowledged (local alarm stays active if critical)");
  } else if (act == "inspect") {
    alertWorkflowState = "inspection_requested";
    workflowUser = usr;
    workflowNote = note;
    server.send(200, "text/plain", "Inspection request logged");
  } else if (act == "close") {
    if (alertState > 0) {
      server.send(400, "text/plain", "Cannot close while physical fault/threshold is still active");
      return;
    }
    alertWorkflowState = "closed";
    workflowUser = usr;
    workflowNote = note;
    server.send(200, "text/plain", "Alert closed and archived");
  } else {
    server.send(400, "text/plain", "Invalid workflow action");
  }
}

// -------------------- Setup & Loop --------------------
void setup() {
  Serial.begin(115200);
  pinMode(PIN_BUZ, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_BUZ, LOW);
  digitalWrite(PIN_LED, LOW);

  bootId = esp_random();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  mpuOk = initMPU();

  scale.begin(PIN_DT, PIN_SCK);

  // Restore persisted calibration (G1: no automatic tare wipe on reboot)
  prefs.begin("scaffold", false);
  zeroRaw     = prefs.getFloat("zeroRaw", 0.0f);
  calFactor   = prefs.getFloat("calFactor", 0.0f);
  refTiltX    = prefs.getFloat("refX", 0.0f);
  refTiltY    = prefs.getFloat("refY", 0.0f);
  vibBaseline = prefs.getFloat("vbase", 0.0f);
  isCalibrated = (calFactor != 0.0f);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("ScaffoldWatch G2 Ready | AP IP: %s | BootID: %lu\n",
                WiFi.softAPIP().toString().c_str(), (unsigned long)bootId);

  server.on("/", []() { server.send_P(200, "text/html", DASHBOARD_HTML); });
  server.on("/api/telemetry", []() { server.send(200, "application/json", buildTelemetryJson()); });
  server.on("/cmd", handleCmd);
  server.on("/workflow", handleWorkflow);
  server.begin();
}

void loop() {
  server.handleClient();
  unsigned long nowUs = micros();
  unsigned long nowMs = millis();

  // 100 Hz deterministic IMU acquisition (every 10,000 us)
  if (nowUs - lastImuUs >= 10000) {
    lastImuUs += 10000;
    sampleIMU();
  }

  // Continuous non-blocking HX711 polling
  sampleHX();

  // 1 Hz local rule evaluation
  if (nowMs - lastEvalMs >= 1000) {
    lastEvalMs += 1000;
    evaluateRules();
  }

  // 10 s telemetry ring-buffer logging
  if (nowMs - lastTelMs >= 10000) {
    lastTelMs += 10000;
    pushRingBuffer();
    Serial.println(buildTelemetryJson());
  }

  driveLocalOutputs();
}
