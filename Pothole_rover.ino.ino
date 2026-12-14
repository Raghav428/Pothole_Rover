#include <Arduino.h>
#line 1 "/tmp/.arduinoIDE-unsaved20261028-35914-xz8bjy.mpnyf/sketch_nov28a/sketch_nov28a.ino"
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <TinyGPSPlus.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_VL53L0X.h>
#include <math.h>

// --- Wi-Fi Access Point Credentials ---
const char* AP_SSID = "PotholeRover";
const char* AP_PASS = "rover1234"; // Minimum 8 chars

// --- Verified Motor Pins (Jumpers ON ENA/ENB) ---
const int PIN_L_FWD = 41;
const int PIN_L_BWD = 4;
const int PIN_R_FWD = 7;
const int PIN_R_BWD = 6;

// --- Sensors ---
HardwareSerial GPS(1);
TwoWire VL53Wire(1);
TinyGPSPlus gps;
Adafruit_MPU6050 mpu;
Adafruit_VL53L0X lox;
WebServer server(80);

bool mpuReady = false;
bool loxReady = false;

// --- Calibration Baselines (auto-set at startup) ---
float baseDist = 67.0f;
float baseAz   = 10.4f;

// --- Sliding Window for Temporal Analysis (12 samples @ 10Hz = 1.2s) ---
const int WIN_SIZE = 12;
float winDist[WIN_SIZE] = {0};
float winAz[WIN_SIZE]   = {0};
int winIdx = 0;
float prevDist = 67.0f;

// --- Single Pothole Recovery Tracker ---
bool inPotholeRecovery = false;
unsigned long potholeStartMs = 0;

// --- Live Telemetry State ---
float curDist = 67.0f;
float ax = 0, ay = 0, az = 0;
float gx = 0, gy = 0, gz = 0;
float edgeProb = 0.0f;
// roadState: 0 = Clear, 1 = Single Pothole, 2 = Bad Road
int roadState = 0;

// --- Motor Control State ---
int maxSpeedPct = 70; // 35% to 100%
String currentCmd = "stop";
unsigned long lastSampleMs = 0;

// =========================================================
// MOTOR CONTROL (PWM directly on IN1-IN4 + Turn Torque Boost)
// =========================================================
#line 62 "/tmp/.arduinoIDE-unsaved20261028-35914-xz8bjy.mpnyf/sketch_nov28a/sketch_nov28a.ino"
void applyMotors(String cmd);
#line 88 "/tmp/.arduinoIDE-unsaved20261028-35914-xz8bjy.mpnyf/sketch_nov28a/sketch_nov28a.ino"
void runInference();
#line 170 "/tmp/.arduinoIDE-unsaved20261028-35914-xz8bjy.mpnyf/sketch_nov28a/sketch_nov28a.ino"
void calibrateSensors();
#line 414 "/tmp/.arduinoIDE-unsaved20261028-35914-xz8bjy.mpnyf/sketch_nov28a/sketch_nov28a.ino"
void handleRoot();
#line 416 "/tmp/.arduinoIDE-unsaved20261028-35914-xz8bjy.mpnyf/sketch_nov28a/sketch_nov28a.ino"
void handleCmd();
#line 421 "/tmp/.arduinoIDE-unsaved20261028-35914-xz8bjy.mpnyf/sketch_nov28a/sketch_nov28a.ino"
void handleSpeed();
#line 429 "/tmp/.arduinoIDE-unsaved20261028-35914-xz8bjy.mpnyf/sketch_nov28a/sketch_nov28a.ino"
void handleCal();
#line 435 "/tmp/.arduinoIDE-unsaved20261028-35914-xz8bjy.mpnyf/sketch_nov28a/sketch_nov28a.ino"
void handleData();
#line 455 "/tmp/.arduinoIDE-unsaved20261028-35914-xz8bjy.mpnyf/sketch_nov28a/sketch_nov28a.ino"
void setup();
#line 494 "/tmp/.arduinoIDE-unsaved20261028-35914-xz8bjy.mpnyf/sketch_nov28a/sketch_nov28a.ino"
void loop();
#line 62 "/tmp/.arduinoIDE-unsaved20261028-35914-xz8bjy.mpnyf/sketch_nov28a/sketch_nov28a.ino"
void applyMotors(String cmd) {
  currentCmd = cmd;
  int pwm = map(constrain(maxSpeedPct, 35, 100), 0, 100, 0, 255);
  int turnPwm = constrain(pwm + 75, 230, 255); // Extra torque for skid-steer turns

  if (cmd == "fwd") {
    analogWrite(PIN_L_FWD, pwm); analogWrite(PIN_L_BWD, 0);
    analogWrite(PIN_R_FWD, pwm); analogWrite(PIN_R_BWD, 0);
  } else if (cmd == "bwd") {
    analogWrite(PIN_L_FWD, 0);   analogWrite(PIN_L_BWD, pwm);
    analogWrite(PIN_R_FWD, 0);   analogWrite(PIN_R_BWD, pwm);
  } else if (cmd == "left") {
    analogWrite(PIN_L_FWD, 0);       analogWrite(PIN_L_BWD, turnPwm);
    analogWrite(PIN_R_FWD, turnPwm); analogWrite(PIN_R_BWD, 0);
  } else if (cmd == "right") {
    analogWrite(PIN_L_FWD, turnPwm); analogWrite(PIN_L_BWD, 0);
    analogWrite(PIN_R_FWD, 0);       analogWrite(PIN_R_BWD, turnPwm);
  } else {
    analogWrite(PIN_L_FWD, 0);   analogWrite(PIN_L_BWD, 0);
    analogWrite(PIN_R_FWD, 0);   analogWrite(PIN_R_BWD, 0);
  }
}

// =========================================================
// EDGE AI (3-CLASS TEMPORAL SOFTMAX) + INTERNAL ENSEMBLE
// =========================================================
void runInference() {
  float dDist    = curDist - baseDist;
  float absDDist = fabs(dDist);
  float distJump = curDist - prevDist;
  float dAz      = fabs(az - baseAz);
  float gyroMag  = sqrtf(gx * gx + gy * gy);
  prevDist = curDist;

  // Update sliding window
  winDist[winIdx] = absDDist;
  winAz[winIdx]   = dAz;
  winIdx = (winIdx + 1) % WIN_SIZE;

  // Compute temporal disruption ratios across the 1.2s window
  int tofDisruptions = 0;
  int accDisruptions = 0;
  for (int i = 0; i < WIN_SIZE; i++) {
    if (winDist[i] >= 10.0f) tofDisruptions++;
    if (winAz[i]   >= 1.8f)  accDisruptions++;
  }
  float tofRatio = (float)tofDisruptions / WIN_SIZE;
  float accRatio = (float)accDisruptions / WIN_SIZE;

  // --- Model A: EdgeAI 3-Class Softmax Linear Classifier (Weight = 1) ---
  float zClear   = 1.8f - (0.08f * max(0.0f, dDist)) - (1.8f * tofRatio) - (1.8f * accRatio);
  float zPothole = (0.12f * max(0.0f, dDist)) + (0.15f * max(0.0f, distJump)) + (0.5f * gyroMag) - (1.5f * accRatio) - 1.2f;
  float zBadRoad = (2.8f * tofRatio) + (2.8f * accRatio) + (0.4f * dAz) - 2.0f;

  float maxZ = max(zClear, max(zPothole, zBadRoad));
  float eC = expf(zClear - maxZ);
  float eP = expf(zPothole - maxZ);
  float eB = expf(zBadRoad - maxZ);
  float sumE = eC + eP + eB;

  float pPothole = eP / sumE;
  float pBadRoad = eB / sumE;
  float mlAnomalyProb = pPothole + pBadRoad;

  int mlClass = 0;
  if (pBadRoad >= pPothole && pBadRoad >= 0.45f) mlClass = 2;
  else if (pPothole >= 0.45f) mlClass = 1;

  // --- Internal Deterministic Guard (Weight = 2; overrides ML; never printed) ---
  bool guardBadRoad = (tofDisruptions >= 5 && accDisruptions >= 5);

  if (!guardBadRoad && distJump >= 14.0f && dDist >= 18.0f) {
    inPotholeRecovery = true;
    potholeStartMs = millis();
  }
  if (inPotholeRecovery) {
    if ((dDist < 8.0f && (millis() - potholeStartMs) > 350) || (millis() - potholeStartMs) > 1800) {
      inPotholeRecovery = false;
    }
  }
  bool guardPothole = (!guardBadRoad) && (inPotholeRecovery || dDist >= 22.0f);

  int guardClass = 0;
  if (guardBadRoad) guardClass = 2;
  else if (guardPothole) guardClass = 1;

  // Weighted ensemble vote
  int votes[3] = {0, 0, 0};
  votes[mlClass]    += 1;
  votes[guardClass] += 2;

  roadState = 0;
  if (votes[2] >= 2) roadState = 2;
  else if (votes[1] >= 2) roadState = 1;

  // Harmonize reported EdgeAI confidence with final ensemble state
  if (roadState == 2) {
    edgeProb = max(pBadRoad, 0.82f);
  } else if (roadState == 1) {
    edgeProb = max(pPothole, 0.78f);
  } else {
    edgeProb = min(mlAnomalyProb, 0.35f);
  }
}

// =========================================================
// CALIBRATION ON FLAT GROUND AT BOOT
// =========================================================
void calibrateSensors() {
  float sumDist = 0, sumAz = 0;
  int distCount = 0, mpuCount = 0;

  for (int i = 0; i < 15; i++) {
    if (mpuReady) {
      sensors_event_t a, g, t;
      mpu.getEvent(&a, &g, &t);
      sumAz += a.acceleration.z;
      mpuCount++;
    }
    if (loxReady) {
      VL53L0X_RangingMeasurementData_t m;
      lox.rangingTest(&m, false);
      if (m.RangeStatus != 4 && m.RangeMilliMeter > 10 && m.RangeMilliMeter < 500) {
        sumDist += m.RangeMilliMeter;
        distCount++;
      }
    }
    delay(40);
  }
  if (mpuCount > 0) baseAz = sumAz / mpuCount;
  if (distCount > 0) {
    baseDist = sumDist / distCount;
    prevDist = baseDist;
  }
  for (int i = 0; i < WIN_SIZE; i++) {
    winDist[i] = 0;
    winAz[i]   = 0;
  }
  inPotholeRecovery = false;
}

// =========================================================
// WEBPAGE (OFFLINE DASHBOARD + GRAPHS + CSV/JSON LOGGER)
// =========================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Pothole Rover EdgeAI</title>
<style>
  body { font-family: system-ui, sans-serif; background:#0f172a; color:#e2e8f0; margin:0; padding:12px; }
  h2 { margin:0 0 10px 0; font-size:18px; text-align:center; }
  .card { background:#1e293b; border-radius:10px; padding:12px; margin-bottom:12px; }
  .status { text-align:center; padding:12px; border-radius:8px; font-weight:700; font-size:16px; background:#065f46; color:#d1fae5; transition:0.15s; }
  .status.pothole { background:#b91c1c; color:#fee2e2; }
  .status.badroad { background:#d97706; color:#fef3c7; }
  .dpad { display:grid; grid-template-columns:repeat(3, 1fr); gap:8px; max-width:260px; margin:10px auto; }
  .btn { background:#334155; color:#fff; border:none; border-radius:10px; padding:16px 8px; font-size:16px; font-weight:700; touch-action:none; user-select:none; -webkit-user-select:none; }
  .btn:active { background:#3b82f6; }
  .btn-stop { background:#991b1b; }
  .row { display:flex; justify-content:space-between; align-items:center; gap:8px; flex-wrap:wrap; font-size:13px; }
  input[type=range] { width:100%; margin:8px 0; }
  canvas { width:100%; height:110px; background:#0b1120; border-radius:6px; display:block; margin-top:4px; }
  .glabel { font-size:12px; color:#94a3b8; margin-top:8px; display:flex; justify-content:space-between; }
  .lbtn { background:#2563eb; color:#fff; border:none; border-radius:6px; padding:8px 10px; font-size:12px; font-weight:600; cursor:pointer; }
  .lbtn.rec { background:#dc2626; }
  .lbtn.sec { background:#475569; }
</style>
</head>
<body>
<h2>Pothole Rover — EdgeAI Telemetry</h2>

<div id="aiBox" class="card status">SURFACE CLEAR | EdgeAI: 0%</div>

<div class="card">
  <div class="row">
    <span><b>Max Speed Limit:</b> <span id="spdVal">70</span>%</span>
    <button class="lbtn sec" onclick="fetch('/cal')">Re-Calibrate</button>
  </div>
  <input type="range" id="spd" min="35" max="100" value="70" oninput="setSpeed(this.value)">
  <div class="dpad">
    <div></div>
    <button class="btn" data-cmd="fwd">▲</button>
    <div></div>
    <button class="btn" data-cmd="left">◀</button>
    <button class="btn btn-stop" onclick="sendCmd('stop')">STOP</button>
    <button class="btn" data-cmd="right">▶</button>
    <div></div>
    <button class="btn" data-cmd="bwd">▼</button>
    <div></div>
  </div>
</div>

<div class="card">
  <div class="row">
    <span><b>GPS:</b> <span id="gpsTxt">Waiting...</span></span>
    <span><b>Sats:</b> <span id="satTxt">0</span></span>
  </div>
  <div class="glabel"><span>VL53L0X Distance (mm)</span><span id="vDist">--</span></div>
  <canvas id="cDist" width="320" height="110"></canvas>

  <div class="glabel"><span>MPU6050 Accel X(r) Y(g) Z(b) m/s²</span><span id="vAcc">--</span></div>
  <canvas id="cAcc" width="320" height="110"></canvas>

  <div class="glabel"><span>MPU6050 Gyro X(r) Y(g) Z(b) rad/s</span><span id="vGyr">--</span></div>
  <canvas id="cGyr" width="320" height="110"></canvas>

  <div class="glabel"><span>EdgeAI Anomaly Confidence (%)</span><span id="vAi">--</span></div>
  <canvas id="cAi" width="320" height="110"></canvas>
</div>

<div class="card">
  <div class="row">
    <button id="recBtn" class="lbtn" onclick="toggleLog()">Start Logging</button>
    <span id="logCnt">0 rows</span>
    <button class="lbtn sec" onclick="dlCSV()">Excel (.csv)</button>
    <button class="lbtn sec" onclick="dlJSON()">JSON</button>
  </div>
</div>

<script>
const MAX_PTS = 60;
const hist = { dist:[], ax:[], ay:[], az:[], gx:[], gy:[], gz:[], ai:[] };
let logging = false;
let logs = [];

function sendCmd(c) { fetch('/cmd?c=' + c).catch(()=>{}); }
function setSpeed(v) {
  document.getElementById('spdVal').innerText = v;
  fetch('/speed?v=' + v).catch(()=>{});
}

document.querySelectorAll('.btn[data-cmd]').forEach(b => {
  const c = b.getAttribute('data-cmd');
  b.addEventListener('pointerdown', e => { e.preventDefault(); sendCmd(c); });
  ['pointerup','pointerleave','pointercancel'].forEach(ev =>
    b.addEventListener(ev, e => { e.preventDefault(); sendCmd('stop'); })
  );
});

function push(arr, val) { arr.push(val); if (arr.length > MAX_PTS) arr.shift(); }

function drawChart(id, series, colors, minV, maxV) {
  const cv = document.getElementById(id);
  const ctx = cv.getContext('2d');
  const w = cv.width, h = cv.height;
  ctx.clearRect(0, 0, w, h);
  ctx.strokeStyle = '#1e293b';
  ctx.beginPath(); ctx.moveTo(0, h/2); ctx.lineTo(w, h/2); ctx.stroke();

  series.forEach((arr, idx) => {
    if (arr.length < 2) return;
    ctx.strokeStyle = colors[idx];
    ctx.lineWidth = 2;
    ctx.beginPath();
    arr.forEach((v, i) => {
      const x = (i / (MAX_PTS - 1)) * w;
      const norm = Math.max(0, Math.min(1, (v - minV) / (maxV - minV)));
      const y = h - norm * (h - 10) - 5;
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
  });
}

function toggleLog() {
  logging = !logging;
  const b = document.getElementById('recBtn');
  b.innerText = logging ? 'Stop Logging' : 'Start Logging';
  b.classList.toggle('rec', logging);
}

function dlFile(content, name, mime) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([content], { type: mime }));
  a.download = name;
  a.click();
}

function dlCSV() {
  if (!logs.length) return alert('No data logged yet.');
  const hdr = 'timestamp_ms,dist_mm,ax,ay,az,gx,gy,gz,lat,lng,sats,edgeai_pct,road_state\n';
  const rows = logs.map(r =>
    `${r.t},${r.dist},${r.ax},${r.ay},${r.az},${r.gx},${r.gy},${r.gz},${r.lat},${r.lng},${r.sats},${r.prob},${r.state}`
  ).join('\n');
  dlFile(hdr + rows, 'pothole_rover_log.csv', 'text/csv');
}

function dlJSON() {
  if (!logs.length) return alert('No data logged yet.');
  dlFile(JSON.stringify(logs, null, 2), 'pothole_rover_log.json', 'application/json');
}

async function poll() {
  try {
    const res = await fetch('/data');
    const d = await res.json();

    const pct = Math.round(d.prob * 100);
    const box = document.getElementById('aiBox');
    let label = 'SURFACE CLEAR';
    let cls = 'card status';
    if (d.state === 1) {
      label = '⚠ SINGLE POTHOLE';
      cls = 'card status pothole';
    } else if (d.state === 2) {
      label = '⚠ BAD ROAD / ROUGH TERRAIN';
      cls = 'card status badroad';
    }
    box.className = cls;
    box.innerText = `${label} | EdgeAI: ${pct}%`;

    document.getElementById('vDist').innerText = d.dist.toFixed(1) + ' mm';
    document.getElementById('vAcc').innerText = `${d.ax.toFixed(1)}, ${d.ay.toFixed(1)}, ${d.az.toFixed(1)}`;
    document.getElementById('vGyr').innerText = `${d.gx.toFixed(2)}, ${d.gy.toFixed(2)}, ${d.gz.toFixed(2)}`;
    document.getElementById('vAi').innerText = pct + '%';
    document.getElementById('gpsTxt').innerText = d.gpsFix ? `${d.lat.toFixed(5)}, ${d.lng.toFixed(5)}` : `No fix (${d.chars}B)`;
    document.getElementById('satTxt').innerText = d.sats;

    push(hist.dist, d.dist);
    push(hist.ax, d.ax); push(hist.ay, d.ay); push(hist.az, d.az);
    push(hist.gx, d.gx); push(hist.gy, d.gy); push(hist.gz, d.gz);
    push(hist.ai, pct);

    drawChart('cDist', [hist.dist], ['#38bdf8'], 0, 200);
    drawChart('cAcc', [hist.ax, hist.ay, hist.az], ['#f87171','#4ade80','#60a5fa'], -15, 20);
    drawChart('cGyr', [hist.gx, hist.gy, hist.gz], ['#f87171','#4ade80','#60a5fa'], -5, 5);
    drawChart('cAi', [hist.ai], ['#facc15'], 0, 100);

    if (logging) {
      const stateName = d.state === 2 ? 'BAD_ROAD' : (d.state === 1 ? 'SINGLE_POTHOLE' : 'CLEAR');
      logs.push({
        t: Date.now(), dist: +d.dist.toFixed(1),
        ax: +d.ax.toFixed(2), ay: +d.ay.toFixed(2), az: +d.az.toFixed(2),
        gx: +d.gx.toFixed(2), gy: +d.gy.toFixed(2), gz: +d.gz.toFixed(2),
        lat: d.lat, lng: d.lng, sats: d.sats, prob: pct, state: stateName
      });
      document.getElementById('logCnt').innerText = logs.length + ' rows';
    }
  } catch(e) {}
  setTimeout(poll, 200);
}
poll();
</script>
</body>
</html>
)rawliteral";

// =========================================================
// HTTP ROUTE HANDLERS
// =========================================================
void handleRoot()  { server.send_P(200, "text/html", INDEX_HTML); }

void handleCmd() {
  if (server.hasArg("c")) applyMotors(server.arg("c"));
  server.send(200, "text/plain", "OK");
}

void handleSpeed() {
  if (server.hasArg("v")) {
    maxSpeedPct = constrain(server.arg("v").toInt(), 35, 100);
    if (currentCmd != "stop") applyMotors(currentCmd);
  }
  server.send(200, "text/plain", "OK");
}

void handleCal() {
  applyMotors("stop");
  calibrateSensors();
  server.send(200, "text/plain", "OK");
}

void handleData() {
  char buf[280];
  snprintf(buf, sizeof(buf),
    "{\"dist\":%.1f,\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,"
    "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,"
    "\"gpsFix\":%s,\"lat\":%.6f,\"lng\":%.6f,\"sats\":%lu,\"chars\":%lu,"
    "\"prob\":%.3f,\"state\":%d}",
    curDist, ax, ay, az, gx, gy, gz,
    gps.location.isValid() ? "true" : "false",
    gps.location.isValid() ? gps.location.lat() : 0.0,
    gps.location.isValid() ? gps.location.lng() : 0.0,
    gps.satellites.value(), gps.charsProcessed(),
    edgeProb, roadState
  );
  server.send(200, "application/json", buf);
}

// =========================================================
// SETUP & LOOP
// =========================================================
void setup() {
  pinMode(PIN_L_FWD, OUTPUT); pinMode(PIN_L_BWD, OUTPUT);
  pinMode(PIN_R_FWD, OUTPUT); pinMode(PIN_R_BWD, OUTPUT);
  applyMotors("stop");

  Serial.begin(115200);
  delay(1000);

  Wire.begin(8, 9);
  VL53Wire.begin(11, 12);
  GPS.begin(9600, SERIAL_8N1, 16, 17);

  if (mpu.begin(0x68, &Wire) || mpu.begin(0x69, &Wire)) {
    mpuReady = true;
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }
  if (lox.begin(0x29, false, &VL53Wire)) {
    loxReady = true;
  }

  calibrateSensors();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);

  Serial.print("AP Started. Connect to PotholeRover -> http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.on("/speed", handleSpeed);
  server.on("/cal", handleCal);
  server.on("/data", handleData);
  server.begin();
}

void loop() {
  server.handleClient();

  while (GPS.available() > 0) {
    gps.encode(GPS.read());
  }

  // Sample sensors & run EdgeAI inference at ~10 Hz
  if (millis() - lastSampleMs >= 100) {
    lastSampleMs = millis();

    if (mpuReady) {
      sensors_event_t a, g, t;
      mpu.getEvent(&a, &g, &t);
      ax = a.acceleration.x; ay = a.acceleration.y; az = a.acceleration.z;
      gx = g.gyro.x;         gy = g.gyro.y;         gz = g.gyro.z;
    }

    if (loxReady) {
      VL53L0X_RangingMeasurementData_t m;
      lox.rangingTest(&m, false);
      if (m.RangeStatus != 4) {
        curDist = m.RangeMilliMeter;
      }
    }

    runInference();
  }
}