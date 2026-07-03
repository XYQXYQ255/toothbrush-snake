#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <math.h>

// ============ CONFIG ============
const char* AP_SSID = "ToothSnake";
const char* AP_PASS = "12345678";
const char* STA_SSID = "";
const char* STA_PASS = "";

// I2C
const int I2C_SDA = 41;
const int I2C_SCL = 42;
const uint8_t MPU6050_ADDR = 0x68;

// Vibration Motor (LEDC PWM)
const int MOTOR_PIN = 7;
const int MOTOR_CH   = 0;
const int MOTOR_FREQ = 1000;
const int MOTOR_RES  = 8;

// Calibration
const int CALIB_SAMPLES = 100;
const int CALIB_DELAY_MS = 20;

// ============ STATE ============
// Sensor
float imuPitch = 0, imuRoll = 0, imuYaw = 0;
float zeroPitch = 0, zeroRoll = 0;
bool calibrated = false;

// Direction
String currentDir = "NONE";
int deadZone = 5;  // degrees

// Game state (echoed back from frontend)
int gameScore = 0;
bool gameRunning = false;
int gameSpeed = 250;  // ms per tick

// Timing
unsigned long lastSensorRead = 0;
unsigned long lastCalibSample = 0;
unsigned long lastMotorCheck = 0;
int calibCount = 0;
bool calibrating = true;

// Motor state
bool motorActive = false;
unsigned long motorEnd = 0;
int motorIntensity = 200;  // 0-255
int motorPattern = 0;      // 0=off, 1=eat, 2=die, 3=wrap, 4=calib
int motorPulseCount = 0;
unsigned long motorPulseEnd = 0;
bool motorPulseHigh = false;

// ============ OBJECTS ============
WebServer server(80);

// ============ FORWARD DECLARATIONS ============
extern const char INDEX_HTML[] PROGMEM;
void handleRoot();
void handleAPIState();
void handleAPIControl();
bool i2cWriteByte(uint8_t addr, uint8_t reg, uint8_t val);
void readMPU6050();
void computeDirection();
void triggerVibration(int pattern);
void updateMotor();
String stateJson();

// ============ I2C HELPERS ============
bool i2cWriteByte(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

// ============ MPU6050 ============
void readMPU6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return;
  Wire.requestFrom(MPU6050_ADDR, (uint8_t)14);
  if (Wire.available() < 14) return;

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // skip temperature
  int16_t gx = (Wire.read() << 8) | Wire.read();
  int16_t gy = (Wire.read() << 8) | Wire.read();
  int16_t gz = (Wire.read() << 8) | Wire.read();

  float ax_g = ax / 8192.0f;
  float ay_g = ay / 8192.0f;
  float az_g = az / 8192.0f;

  float rawPitch = atan2(ay_g, az_g) * 180.0 / PI;
  float rawRoll  = atan2(-ax_g, sqrt(ay_g * ay_g + az_g * az_g)) * 180.0 / PI;

  if (calibrated) {
    imuPitch = rawPitch - zeroPitch;
    imuRoll  = rawRoll - zeroRoll;
  } else {
    imuPitch = rawPitch;
    imuRoll  = rawRoll;
  }

  // Yaw integration
  static float yawAccum = 0;
  static unsigned long lastGyro = 0;
  if (lastGyro == 0) lastGyro = millis();
  unsigned long dt = millis() - lastGyro;
  lastGyro = millis();
  yawAccum += gz / 131.0f * (dt / 1000.0f);
  imuYaw = yawAccum;
}

// ============ DIRECTION COMPUTATION ============
void computeDirection() {
  float absPitch = fabs(imuPitch);
  float absRoll  = fabs(imuRoll);

  if (absPitch < deadZone && absRoll < deadZone) {
    currentDir = "NONE";
    return;
  }

  if (absPitch > absRoll) {
    currentDir = imuPitch > 0 ? "DOWN" : "UP";
  } else {
    currentDir = imuRoll > 0 ? "RIGHT" : "LEFT";
  }
}

// ============ CALIBRATION ============
void startCalibration() {
  calibrating = true;
  calibCount = 0;
  calibrated = false;
  zeroPitch = 0;
  zeroRoll = 0;
}

void updateCalibration() {
  if (!calibrating) return;

  unsigned long now = millis();
  if (now - lastCalibSample < CALIB_DELAY_MS) return;
  lastCalibSample = now;

  // Read raw values without zero-offset
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return;
  Wire.requestFrom(MPU6050_ADDR, (uint8_t)14);
  if (Wire.available() < 14) return;

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  Wire.read(); Wire.read(); Wire.read(); Wire.read();

  float ax_g = ax / 8192.0f;
  float ay_g = ay / 8192.0f;
  float az_g = az / 8192.0f;

  zeroPitch += atan2(ay_g, az_g) * 180.0 / PI;
  zeroRoll  += atan2(-ax_g, sqrt(ay_g * ay_g + az_g * az_g)) * 180.0 / PI;
  calibCount++;

  if (calibCount >= CALIB_SAMPLES) {
    zeroPitch /= CALIB_SAMPLES;
    zeroRoll /= CALIB_SAMPLES;
    calibrated = true;
    calibrating = false;
    Serial.printf("Calibration done: zeroPitch=%.1f zeroRoll=%.1f\n", zeroPitch, zeroRoll);
    triggerVibration(4); // calibration-done pulse
  }
}

// ============ MOTOR CONTROL ============
void triggerVibration(int pattern) {
  // pattern: 1=eat(80ms), 2=die(300ms), 3=wrap(30ms), 4=calib(3x50ms)
  motorPattern = pattern;
  motorPulseCount = 0;
  motorPulseHigh = true;
  motorActive = true;

  switch (pattern) {
    case 1: // eat — short burst
      motorEnd = millis() + 80;
      ledcWrite(MOTOR_CH, motorIntensity);
      break;
    case 2: // die — long burst
      motorEnd = millis() + 300;
      ledcWrite(MOTOR_CH, motorIntensity);
      break;
    case 3: // wrap — quick tap
      motorEnd = millis() + 30;
      ledcWrite(MOTOR_CH, motorIntensity);
      break;
    case 4: // calib — 3 short pulses
      motorPulseEnd = millis() + 50;
      motorEnd = millis() + 350; // total pattern duration
      ledcWrite(MOTOR_CH, motorIntensity);
      break;
    default:
      motorActive = false;
      ledcWrite(MOTOR_CH, 0);
      break;
  }
}

void updateMotor() {
  if (!motorActive) return;
  unsigned long now = millis();

  if (motorPattern == 4) {
    // Pulsed pattern for calibration
    if (motorPulseHigh && now >= motorPulseEnd) {
      ledcWrite(MOTOR_CH, 0);
      motorPulseHigh = false;
      motorPulseCount++;
      if (motorPulseCount < 3) {
        motorPulseEnd = now + 50; // gap
      }
    } else if (!motorPulseHigh && now >= motorPulseEnd && motorPulseCount < 3) {
      ledcWrite(MOTOR_CH, motorIntensity);
      motorPulseHigh = true;
      motorPulseEnd = now + 50; // pulse
    }
    if (now >= motorEnd) {
      ledcWrite(MOTOR_CH, 0);
      motorActive = false;
      motorPattern = 0;
    }
  } else {
    // Simple timed patterns (1/2/3)
    if (now >= motorEnd) {
      ledcWrite(MOTOR_CH, 0);
      motorActive = false;
      motorPattern = 0;
    }
  }
}

// ============ JSON ============
String stateJson() {
  String s = "{";
  s += "\"pitch\":" + String(imuPitch, 1) + ",";
  s += "\"roll\":" + String(imuRoll, 1) + ",";
  s += "\"yaw\":" + String(imuYaw, 1) + ",";
  s += "\"dir\":\"" + currentDir + "\",";
  s += "\"calibrated\":" + String(calibrated ? "1" : "0") + ",";
  s += "\"calibrating\":" + String(calibrating ? "1" : "0") + ",";
  s += "\"motor\":" + String(motorActive ? "1" : "0") + ",";
  s += "\"deadZone\":" + String(deadZone) + ",";
  s += "\"game\":{";
  s += "\"score\":" + String(gameScore) + ",";
  s += "\"running\":" + String(gameRunning ? "1" : "0") + ",";
  s += "\"speed\":" + String(gameSpeed);
  s += "}}";
  return s;
}

// ============ HTTP HANDLERS ============
void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleAPIState() {
  server.send(200, "application/json", stateJson());
}

void handleAPIControl() {
  if (server.method() != HTTP_POST) {
    server.send(405, "text/plain", "Method Not Allowed");
    return;
  }

  for (int i = 0; i < server.args(); i++) {
    String key = server.argName(i);
    String val = server.arg(i);

    if (key == "calibrate" && val == "1") {
      startCalibration();
    }
    else if (key == "deadZone") {
      deadZone = val.toInt();
    }
    else if (key == "score") {
      gameScore = val.toInt();
    }
    else if (key == "running") {
      gameRunning = (val == "1");
    }
    else if (key == "speed") {
      gameSpeed = val.toInt();
    }
    else if (key == "vibrate") {
      int pattern = val.toInt();
      if (pattern >= 1 && pattern <= 4) triggerVibration(pattern);
    }
  }

  server.send(200, "application/json", "{\"ok\":1}");
}

// ============ HTML PAGE (PROGMEM) ============
const char INDEX_HTML[] PROGMEM = R"=====(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1.0,user-scalable=no">
<title>牙刷贪吃蛇</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
:root{--bg:#080d14;--surface:#0f1724;--elevated:#182232;--border:#1e3040;--text:#e2e8f0;--dim:#8ea0b4;--muted:#3d5266;--accent:#4fc3f7;--mint:#66bb6a;--rose:#f43f5e;--amber:#f59e0b;--warn:#e8792a;--radius:12px;--radius-sm:8px}
body{font-family:system-ui,-apple-system,sans-serif;background:var(--bg);color:var(--text);min-height:100dvh;padding:8px;max-width:960px;margin:0 auto;user-select:none;-webkit-user-select:none}
.topbar{display:flex;align-items:center;justify-content:space-between;padding:10px 14px;background:var(--surface);border:1px solid var(--border);border-radius:var(--radius);margin-bottom:8px}
.brand{display:flex;align-items:center;gap:8px}
.brand .icon{width:34px;height:34px;border-radius:8px;background:linear-gradient(135deg,#4fc3f7,#66bb6a);display:flex;align-items:center;justify-content:center;font-size:18px}
.brand h1{font-size:14px;font-weight:600}
.brand span{font-size:10px;color:var(--dim);display:block}
.status{display:flex;align-items:center;gap:6px;font-size:11px;padding:4px 10px;border-radius:14px;font-weight:500}
.status.on{background:rgba(16,185,129,.12);color:#22c55e}
.status.off{background:rgba(244,63,94,.12);color:var(--rose)}
.status .dot{width:7px;height:7px;border-radius:50%}
.status.on .dot{background:#22c55e}
.status.off .dot{background:var(--rose)}
.score-display{font-size:20px;font-weight:700;font-variant-numeric:tabular-nums;color:var(--mint);min-width:80px;text-align:right}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:8px}
@media(max-width:640px){.grid{grid-template-columns:1fr}}
.panel{background:var(--surface);border:1px solid var(--border);border-radius:var(--radius);padding:14px;margin-bottom:8px}
.panel h3{font-size:11px;font-weight:600;color:var(--dim);margin-bottom:10px;text-transform:uppercase;letter-spacing:.5px}

/* 3D Toothbrush */
.toothbrush3d-wrap{position:relative;width:100%;max-width:300px;margin:0 auto}
.toothbrush3d-wrap canvas{width:100%;display:block;border-radius:var(--radius-sm);background:var(--elevated)}
.imu-readouts{display:flex;gap:8px;justify-content:center;margin-top:8px;flex-wrap:wrap}
.imu-readout{padding:4px 10px;background:var(--elevated);border-radius:12px;font-size:11px;font-weight:600;font-variant-numeric:tabular-nums}
.imu-readout.ok{color:#22c55e}.imu-readout.warn{color:var(--warn)}.imu-readout.bad{color:var(--rose)}
.dir-indicator{text-align:center;margin-top:6px;font-size:14px;font-weight:700;color:var(--accent)}
.dir-indicator .arrow{font-size:24px;display:inline-block;transition:transform .15s}

/* Game Canvas */
.game-wrap{position:relative;width:100%;max-width:400px;margin:0 auto}
.game-wrap canvas{width:100%;display:block;border-radius:var(--radius-sm);background:var(--elevated);image-rendering:pixelated}
.game-overlay{position:absolute;top:50%;left:50%;transform:translate(-50%,-50%);text-align:center;pointer-events:none}
.game-overlay .go-title{font-size:28px;font-weight:800;color:var(--rose);margin-bottom:4px}
.game-overlay .go-score{font-size:14px;color:var(--dim)}
.game-controls{display:flex;gap:8px;align-items:center;margin-top:8px;flex-wrap:wrap}
.game-controls select,.game-controls button{font-family:inherit;font-size:11px;padding:6px 12px;border-radius:6px;border:1px solid var(--border);background:var(--elevated);color:var(--text);cursor:pointer}

/* D-Pad */
.dpad-wrap{display:flex;flex-direction:column;align-items:center;gap:4px}
.dpad-row{display:flex;gap:4px}
.dpad-btn{width:52px;height:52px;border-radius:var(--radius-sm);border:1px solid var(--border);background:var(--elevated);color:var(--text);font-size:22px;cursor:pointer;transition:all .1s;display:flex;align-items:center;justify-content:center;-webkit-tap-highlight-color:transparent}
.dpad-btn:active,.dpad-btn.pressed{background:var(--accent);border-color:var(--accent);color:#000;transform:scale(.93)}
.dpad-center{width:52px;height:52px;border-radius:var(--radius-sm);border:1px solid var(--border);background:var(--elevated);color:var(--dim);font-size:12px;cursor:pointer}
.dpad-center.paused{color:var(--mint);border-color:var(--mint)}

/* Controls Row */
.ctrl-row{display:flex;gap:8px;align-items:center;flex-wrap:wrap;justify-content:center;margin-top:10px}
.ctrl-row label{font-size:11px;color:var(--dim)}
.ctrl-row input[type=range]{width:80px;accent-color:var(--accent)}
.ctrl-row button{padding:6px 14px;border-radius:8px;border:1px solid var(--border);background:var(--elevated);color:var(--text);font-size:11px;font-weight:600;cursor:pointer;font-family:inherit;transition:all .2s}
.ctrl-row button:hover{border-color:var(--accent)}
.ctrl-row button.accent{background:var(--accent);border-color:var(--accent);color:#000}
.calib-badge{font-size:10px;padding:3px 8px;border-radius:10px;font-weight:600}
.calib-badge.ready{background:rgba(102,187,106,.15);color:var(--mint)}
.calib-badge.busy{background:rgba(245,158,11,.15);color:var(--amber)}

/* Progress Bar */
.progress-wrap{margin-top:10px}
.progress-label{display:flex;justify-content:space-between;font-size:11px;color:var(--dim);margin-bottom:4px}
.progress-bar{height:16px;border-radius:8px;background:var(--border);overflow:hidden;position:relative}
.progress-fill{height:100%;border-radius:8px;transition:width .4s;background:linear-gradient(90deg,#4fc3f7,#66bb6a,#f59e0b,#f43f5e)}
.progress-stars{display:flex;justify-content:space-between;margin-top:2px;padding:0 2px}
.progress-star{font-size:14px;opacity:.2;transition:opacity .3s}
.progress-star.earned{opacity:1;animation:pop .4s ease-out}
@keyframes pop{0%{transform:scale(1.6)}50%{transform:scale(.8)}100%{transform:scale(1)}}

/* Celebration */
.celebrate-overlay{position:fixed;top:0;left:0;width:100%;height:100%;pointer-events:none;z-index:100}
.celebrate-particle{position:absolute;font-size:28px;animation:fall 1.5s ease-out forwards}
@keyframes fall{0%{opacity:1;transform:translateY(0) rotate(0deg) scale(1)}100%{opacity:0;transform:translateY(100vh) rotate(720deg) scale(.3)}}

/* Voice Button */
.voice-btn{width:36px;height:36px;border-radius:50%;border:1px solid var(--border);background:var(--elevated);font-size:16px;cursor:pointer;display:flex;align-items:center;justify-content:center;transition:all .2s;flex-shrink:0}
.voice-btn.on{background:rgba(79,195,247,.15);border-color:var(--accent)}
.voice-btn.off{background:rgba(244,63,94,.08);border-color:var(--rose);opacity:.6}
</style>
</head>
<body>

<div class="topbar">
  <div class="brand"><div class="icon">🪥</div><div><h1>牙刷贪吃蛇</h1><span>MPU6050 陀螺仪 · 倾斜操控</span></div></div>
  <div style="display:flex;align-items:center;gap:6px">
    <button class="voice-btn on" id="voiceBtn" onclick="toggleVoice()" title="语音播报">🔊</button>
    <div class="status on" id="connStatus"><span class="dot"></span><span id="connText">已连接</span></div>
  </div>
  <div class="score-display" id="scoreDisplay">🍎 0</div>
</div>

<div class="grid">
  <!-- 3D Toothbrush -->
  <div class="panel">
    <h3>🪥 牙刷 3D 姿态</h3>
    <div class="toothbrush3d-wrap"><canvas id="tbCanvas" width="300" height="260"></canvas></div>
    <div class="imu-readouts">
      <span class="imu-readout ok" id="rPitch">俯仰 +0.0°</span>
      <span class="imu-readout ok" id="rRoll">横滚 +0.0°</span>
    </div>
    <div class="dir-indicator"><span class="arrow" id="dirArrow">⬤</span> <span id="dirText">等待校准</span></div>
    <div class="dir-indicator" id="motorInd" style="display:none;color:var(--amber);margin-top:4px;font-size:11px">📳 震动中...</div>
  </div>

  <!-- Game -->
  <div class="panel">
    <h3>🐍 贪吃蛇</h3>
    <div class="game-wrap">
      <canvas id="gameCanvas" width="400" height="400"></canvas>
      <div class="game-overlay" id="gameOverlay" style="display:none">
        <div class="go-title">游戏结束</div>
        <div class="go-score" id="goScore">得分: 0</div>
      </div>
    </div>
    <div class="game-controls">
      <button onclick="newGame()" id="btnNewGame">▶ 新游戏</button>
      <label>速度 <input type="range" min="120" max="500" value="250" id="speedSlider" oninput="setSpeed(this.value)"></label>
      <span style="font-size:10px;color:var(--dim)" id="speedLabel">250ms</span>
    </div>
  </div>
</div>

<!-- Cleanliness Progress -->
<div class="panel">
  <h3>🦷 刷牙洁净度</h3>
  <div class="progress-wrap">
    <div class="progress-bar"><div class="progress-fill" id="progressFill" style="width:0%"></div></div>
    <div class="progress-stars">
      <span class="progress-star" id="star1">⭐</span><span class="progress-star" id="star2">⭐</span>
      <span class="progress-star" id="star3">⭐</span><span class="progress-star" id="star4">⭐</span>
      <span class="progress-star" id="star5">🌟</span>
    </div>
    <div class="progress-label"><span id="progressText">拿起牙刷开始吧！</span><span id="progressPct">0%</span></div>
  </div>
</div>

<!-- D-Pad -->
<div class="panel">
  <h3>🎮 触屏方向键（调试 / 无陀螺仪备用）</h3>
  <div style="display:flex;align-items:center;gap:20px;flex-wrap:wrap;justify-content:center">
    <div class="dpad-wrap">
      <div class="dpad-row"><div class="dpad-btn" ontouchstart="dp('UP')" onmousedown="dp('UP')">↑</div></div>
      <div class="dpad-row">
        <div class="dpad-btn" ontouchstart="dp('LEFT')" onmousedown="dp('LEFT')">←</div>
        <div class="dpad-center" id="dpadPause" onclick="togglePause()">⏯</div>
        <div class="dpad-btn" ontouchstart="dp('RIGHT')" onmousedown="dp('RIGHT')">→</div>
      </div>
      <div class="dpad-row"><div class="dpad-btn" ontouchstart="dp('DOWN')" onmousedown="dp('DOWN')">↓</div></div>
    </div>
    <div style="display:flex;flex-direction:column;gap:8px;align-items:center">
      <button onclick="doCalibrate()" id="btnCalib" style="padding:6px 14px;border-radius:8px;border:1px solid var(--border);background:var(--elevated);color:var(--text);font-size:11px;font-weight:600;cursor:pointer;font-family:inherit">🔄 重新校准</button>
      <span class="calib-badge busy" id="calibBadge" style="display:none">⏳ 校准中...</span>
      <span class="calib-badge ready" id="calibReady">✅ 已就绪</span>
      <label style="font-size:10px;color:var(--dim)">死区 <input type="range" min="2" max="20" value="5" id="dzSlider" oninput="setDeadZone(this.value)"> <span id="dzLabel">5°</span></label>
    </div>
  </div>
</div>

<div class="celebrate-overlay" id="celebrateOverlay"></div>

<script>
// ============ GAME STATE ============
const GRID = 20, CELL = 20;
let snake = [], food = {x:10,y:10}, dir = 'RIGHT', nextDir = 'RIGHT';
let score = 0, running = false, paused = false, gameOver = false;
let speed = 250, gameLoop = null;
let gPitch = 0, gRoll = 0, gDir = 'NONE', gCalib = false, gCalibrating = false;
let lastGyroDir = 'NONE';
let pollTimer = null;
let voiceEnabled = true, lastMilestone = 0;
const TARGET_SCORE = 100;

// ============ GAME LOGIC ============
function initSnake() {
  snake = [{x:10,y:10},{x:9,y:10},{x:8,y:10}];
  dir = 'RIGHT'; nextDir = 'RIGHT';
  score = 0; gameOver = false;
  document.getElementById('gameOverlay').style.display = 'none';
  document.getElementById('scoreDisplay').textContent = '🍎 0';
}
function spawnFood() {
  let empty = [];
  for (let x = 0; x < GRID; x++)
    for (let y = 0; y < GRID; y++)
      if (!snake.some(s => s.x === x && s.y === y)) empty.push({x,y});
  if (empty.length > 0) food = empty[Math.floor(Math.random() * empty.length)];
}
function tick() {
  if (!running || paused || gameOver) return;
  dir = nextDir;
  let head = {x:snake[0].x, y:snake[0].y};
  if (dir === 'UP') head.y--;
  else if (dir === 'DOWN') head.y++;
  else if (dir === 'LEFT') head.x--;
  else if (dir === 'RIGHT') head.x++;
  // Wrap walls
  let wrapped = false;
  if (head.x < 0) { head.x = GRID - 1; wrapped = true; }
  if (head.x >= GRID) { head.x = 0; wrapped = true; }
  if (head.y < 0) { head.y = GRID - 1; wrapped = true; }
  if (head.y >= GRID) { head.y = 0; wrapped = true; }
  if (wrapped) vibrate(3);
  // Self collision
  if (snake.some(s => s.x === head.x && s.y === head.y)) { vibrate(2); endGame(); return; }
  snake.unshift(head);
  if (head.x === food.x && head.y === food.y) {
    vibrate(1);
    score += 10;
    document.getElementById('scoreDisplay').textContent = '🍎 ' + score;
    spawnFood();
    sendScore();
    updateProgress();
  } else {
    snake.pop();
  }
  drawGame();
}

function endGame() {
  running = false; gameOver = true;
  if (gameLoop) { clearInterval(gameLoop); gameLoop = null; }
  document.getElementById('gameOverlay').style.display = 'block';
  document.getElementById('goScore').textContent = '得分: ' + score;
  drawGame();
  sendState();
  let pct = Math.min(100, Math.round(score / TARGET_SCORE * 100));
  if (pct >= 100) speak('哎呀撞到了！不过牙齿已经满分干净了！');
  else if (pct >= 60) speak('哎呀小蛇撞到了！牙齿刷了大半，再来一次就满分啦！');
  else speak('哎呀撞到了！没关系，点击新游戏再来一次吧！');
}

function newGame() {
  if (gameLoop) clearInterval(gameLoop);
  initSnake(); spawnFood(); running = true; paused = false;
  document.getElementById('gameOverlay').style.display = 'none';
  document.getElementById('dpadPause').classList.remove('paused');
  document.getElementById('btnNewGame').textContent = '🔄 重新开始';
  resetProgress();
  gameLoop = setInterval(tick, speed);
  drawGame();
  sendState();
  speak('开始刷牙啦！倾斜牙刷控制小蛇，把牙齿刷干净！');
}

function togglePause() {
  if (!running) { newGame(); return; }
  paused = !paused;
  document.getElementById('dpadPause').classList.toggle('paused', paused);
  sendState();
}

function setSpeed(v) {
  speed = parseInt(v);
  document.getElementById('speedLabel').textContent = speed + 'ms';
  if (gameLoop) { clearInterval(gameLoop); gameLoop = setInterval(tick, speed); }
  sendSpeed();
}

function setDeadZone(v) {
  document.getElementById('dzLabel').textContent = v + '°';
  fetch('/api/control', {method:'POST',
    headers:{'Content-Type':'application/x-www-form-urlencoded'},
    body: new URLSearchParams({deadZone:v})
  }).catch(()=>{});
}

function doCalibrate() {
  fetch('/api/control', {method:'POST',
    headers:{'Content-Type':'application/x-www-form-urlencoded'},
    body: new URLSearchParams({calibrate:'1'})
  }).catch(()=>{});
}

// ============ DIRECTION INPUT ============
function dp(d) {
  if (!running || paused || gameOver) return;
  // Prevent 180° reversal
  const opp = {UP:'DOWN',DOWN:'UP',LEFT:'RIGHT',RIGHT:'LEFT'};
  if (opp[d] !== dir) nextDir = d;
}

// Keyboard support
document.addEventListener('keydown', e => {
  const map = {ArrowUp:'UP',ArrowDown:'DOWN',ArrowLeft:'LEFT',ArrowRight:'RIGHT',
               w:'UP',s:'DOWN',a:'LEFT',d:'RIGHT'};
  if (map[e.key]) { e.preventDefault(); dp(map[e.key]); }
  if (e.key === ' ' || e.key === 'p') { e.preventDefault(); togglePause(); }
  if (e.key === 'n' || e.key === 'r') { e.preventDefault(); newGame(); }
});

// Gyro direction override (higher priority than D-pad)
function applyGyroDir(d) {
  if (!running || paused || gameOver) return;
  if (d === 'NONE') return;
  const opp = {UP:'DOWN',DOWN:'UP',LEFT:'RIGHT',RIGHT:'LEFT'};
  if (opp[d] !== dir) nextDir = d;
  lastGyroDir = d;
}

// ============ DRAWING ============
function drawGame() {
  let c = document.getElementById('gameCanvas'), W = c.width, H = c.height;
  let ctx = c.getContext('2d');
  ctx.clearRect(0, 0, W, H);

  // Grid lines
  ctx.strokeStyle = '#1e3040'; ctx.lineWidth = 0.5;
  for (let i = 0; i <= GRID; i++) {
    ctx.beginPath(); ctx.moveTo(i*CELL,0); ctx.lineTo(i*CELL,H); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(0,i*CELL); ctx.lineTo(W,i*CELL); ctx.stroke();
  }

  // Food
  let fx = food.x * CELL + CELL/2, fy = food.y * CELL + CELL/2;
  ctx.fillStyle = '#f43f5e'; ctx.beginPath();
  ctx.arc(fx, fy, CELL/2 - 2, 0, Math.PI*2); ctx.fill();
  ctx.fillStyle = '#fff'; ctx.font = 'bold 12px system-ui';
  ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  ctx.fillText('🍎', fx, fy);

  // Snake
  snake.forEach((s, i) => {
    let sx = s.x * CELL + 1, sy = s.y * CELL + 1, sz = CELL - 2;
    let t = i / Math.max(snake.length - 1, 1);
    let r = Math.round(40 + (1-t) * 30);
    let g = Math.round(180 + (1-t) * 50);
    let b = Math.round(80 + (1-t) * 30);
    ctx.fillStyle = `rgb(${r},${g},${b})`;
    ctx.fillRect(sx, sy, sz, sz);
    // Eyes on head
    if (i === 0) {
      ctx.fillStyle = '#fff';
      let ex1, ey1, ex2, ey2;
      if (dir === 'RIGHT') { ex1=sx+12;ey1=sy+4; ex2=sx+12;ey2=sy+12; }
      else if (dir === 'LEFT') { ex1=sx+6;ey1=sy+4; ex2=sx+6;ey2=sy+12; }
      else if (dir === 'UP') { ex1=sx+4;ey1=sy+6; ex2=sx+12;ey2=sy+6; }
      else { ex1=sx+4;ey1=sy+12; ex2=sx+12;ey2=sy+12; }
      ctx.beginPath(); ctx.arc(ex1,ey1,2.5,0,Math.PI*2); ctx.fill();
      ctx.beginPath(); ctx.arc(ex2,ey2,2.5,0,Math.PI*2); ctx.fill();
      ctx.fillStyle = '#000';
      ctx.beginPath(); ctx.arc(ex1,ey1,1.2,0,Math.PI*2); ctx.fill();
      ctx.beginPath(); ctx.arc(ex2,ey2,1.2,0,Math.PI*2); ctx.fill();
    }
  });
}

function drawToothbrush() {
  let c = document.getElementById('tbCanvas'), W = c.width, H = c.height;
  let ctx = c.getContext('2d');
  ctx.clearRect(0, 0, W, H);

  let cx = W/2, cy = H/2 + 20, dist = 200;
  let pd = Math.max(-40, Math.min(40, gPitch)), rd = Math.max(-40, Math.min(40, gRoll));
  let pr = pd * Math.PI/180, rr = rd * Math.PI/180;

  const proj = (x, y, z) => { let s = dist/(dist+z+60); return [cx+x*s, cy-y*s]; };
  const rot = (x, y, z) => {
    let y1 = y*Math.cos(pr) - z*Math.sin(pr), z1 = y*Math.sin(pr) + z*Math.cos(pr);
    let x2 = x*Math.cos(rr) + z1*Math.sin(rr), z2 = -x*Math.sin(rr) + z1*Math.cos(rr);
    return [x2, y1, z2];
  };

  // Ground reference
  let gw=80, gd=50, gy=-20, gc=[[-gw,-gd,gy],[gw,-gd,gy],[gw,gd,gy],[-gw,gd,gy]];
  let gp=gc.map(([x,y,z])=>proj(x,y,z));
  ctx.fillStyle='rgba(45,60,80,.3)'; ctx.strokeStyle='rgba(60,80,100,.4)'; ctx.lineWidth=1;
  ctx.beginPath(); gp.forEach(([x,y],i)=>i===0?ctx.moveTo(x,y):ctx.lineTo(x,y));
  ctx.closePath(); ctx.fill(); ctx.stroke();

  // Toothbrush handle: elongated box
  let hl=70, hw=8, hh=6;
  let hpts = [
    [-hw,-hh,hl/2],[hw,-hh,hl/2],[hw,hh,hl/2],[-hw,hh,hl/2],
    [-hw,-hh,-hl/2],[hw,-hh,-hl/2],[hw,hh,-hl/2],[-hw,hh,-hl/2]
  ].map(([x,y,z])=>{ let[rx,ry,rz]=rot(x,y,z); let[px,py]=proj(rx,ry,rz); return{rx,ry,rz,px,py}; });
  let [h0,h1,h2,h3, h4,h5,h6,h7] = hpts;

  const quad = (a,b,c,d, fill, stroke, lw=1) => {
    ctx.fillStyle=fill; ctx.strokeStyle=stroke; ctx.lineWidth=lw;
    ctx.beginPath(); ctx.moveTo(a.px,a.py); ctx.lineTo(b.px,b.py);
    ctx.lineTo(c.px,c.py); ctx.lineTo(d.px,d.py);
    ctx.closePath(); ctx.fill(); ctx.stroke();
  };

  // Handle body
  quad(h0,h1,h2,h3, '#2a4a6a', '#3a6090'); // far face
  quad(h4,h5,h6,h7, '#1a3050', '#2a4a70'); // near face
  if (pd > -8) quad(h0,h1,h5,h4, '#1e3a5a', '#2e5880');
  if (pd < 8)  quad(h3,h2,h6,h7, '#1e3a5a', '#2e5880');
  if (rd > -8) quad(h0,h3,h7,h4, '#1e3a5a', '#2e5880');
  if (rd < 8)  quad(h1,h2,h6,h5, '#1e3a5a', '#2e5880');

  // Brush head
  let bw=14, bd=5, bh=24;
  let bx=0, by=0, bz=hl/2+bh/2;
  let bpts = [
    [bx-bw,by-bd,bz+bh/2],[bx+bw,by-bd,bz+bh/2],[bx+bw,by+bd,bz+bh/2],[bx-bw,by+bd,bz+bh/2],
    [bx-bw,by-bd,bz-bh/2],[bx+bw,by-bd,bz-bh/2],[bx+bw,by+bd,bz-bh/2],[bx-bw,by+bd,bz-bh/2]
  ].map(([x,y,z])=>{ let[rx,ry,rz]=rot(x,y,z); let[px,py]=proj(rx,ry,rz); return{rx,ry,rz,px,py}; });
  let [b0,b1,b2,b3, b4,b5,b6,b7] = bpts;

  quad(b0,b1,b2,b3, '#e8f4f8', '#c8e8f0', 1.2); // brush top
  quad(b4,b5,b6,b7, '#2a4a6a', '#3a6090'); // brush bottom
  if (pd > -8) quad(b0,b1,b5,b4, '#c0dce8', '#a0c8d8');
  if (pd < 8)  quad(b3,b2,b6,b7, '#c0dce8', '#a0c8d8');
  if (rd > -8) quad(b0,b3,b7,b4, '#c0dce8', '#a0c8d8');
  if (rd < 8)  quad(b1,b2,b6,b5, '#c0dce8', '#a0c8d8');

  // Bristles on top of brush head
  let bristleRows = 3, bristleCols = 6;
  for (let r = 0; r < bristleRows; r++) {
    for (let c = 0; c < bristleCols; c++) {
      let bx2 = bx - bw + 4 + c * (2*bw - 8) / (bristleCols - 1);
      let bz2 = bz - bh/2 + 4 + r * (bh - 8) / (bristleRows - 1);
      let [rx,ry,rz] = rot(bx2, by-bd, bz2);
      let [px,py] = proj(rx, ry, rz);
      let [rx2,ry2,rz2] = rot(bx2, by-bd-6, bz2);
      let [px2,py2] = proj(rx2, ry2, rz2);
      ctx.strokeStyle = 'rgba(255,255,255,0.7)';
      ctx.lineWidth = 0.8;
      ctx.beginPath(); ctx.moveTo(px, py); ctx.lineTo(px2, py2); ctx.stroke();
    }
  }

  // Center of gravity line
  let [crx,cry,crz] = rot(0, 0, 0);
  let [cpx,cpy] = proj(crx, cry, crz);
  ctx.setLineDash([3,5]);
  ctx.strokeStyle='rgba(255,255,255,.15)'; ctx.lineWidth=.8;
  ctx.beginPath(); ctx.moveTo(cpx,cpy); ctx.lineTo(cpx,cy+30); ctx.stroke();
  ctx.setLineDash([]);

  // Tilt warning
  let maxTilt = Math.max(Math.abs(pd), Math.abs(rd));
  if (maxTilt > 15) {
    let wa = Math.min(1, (maxTilt-15)/25);
    ctx.fillStyle = `rgba(244,63,94,${wa*.3})`;
    ctx.beginPath(); ctx.arc(cx, cy-30, 8, 0, Math.PI*2); ctx.fill();
    ctx.fillStyle='#f43f5e'; ctx.font='bold 12px system-ui'; ctx.textAlign='center';
    ctx.fillText('!', cx, cy-26);
  }

  // Readouts
  document.getElementById('rPitch').textContent = '俯仰 '+(gPitch>=0?'+':'')+gPitch.toFixed(1)+'°';
  document.getElementById('rRoll').textContent  = '横滚 '+(gRoll>=0?'+':'')+gRoll.toFixed(1)+'°';
  let absP=Math.abs(gPitch), absR=Math.abs(gRoll);
  document.getElementById('rPitch').className = 'imu-readout '+(absP>20?'bad':absP>10?'warn':'ok');
  document.getElementById('rRoll').className  = 'imu-readout '+(absR>20?'bad':absR>10?'warn':'ok');

  // Direction arrow
  let arrowMap = {UP:'⬆',DOWN:'⬇',LEFT:'⬅',RIGHT:'➡',NONE:'⬤'};
  let arrowEl = document.getElementById('dirArrow');
  arrowEl.textContent = arrowMap[gDir] || '⬤';
  document.getElementById('dirText').textContent = gDir === 'NONE' ? '静止中' : '方向 → ' + gDir;
}

// ============ API ============
function sendState() {
  fetch('/api/control', {method:'POST',
    headers:{'Content-Type':'application/x-www-form-urlencoded'},
    body: new URLSearchParams({running:running?'1':'0',score:score})
  }).catch(()=>{});
}
function sendScore() {
  fetch('/api/control', {method:'POST',
    headers:{'Content-Type':'application/x-www-form-urlencoded'},
    body: new URLSearchParams({score:score})
  }).catch(()=>{});
}
function sendSpeed() {
  fetch('/api/control', {method:'POST',
    headers:{'Content-Type':'application/x-www-form-urlencoded'},
    body: new URLSearchParams({speed:speed})
  }).catch(()=>{});
}
function vibrate(pattern) {
  fetch('/api/control', {method:'POST',
    headers:{'Content-Type':'application/x-www-form-urlencoded'},
    body: new URLSearchParams({vibrate:pattern})
  }).catch(()=>{});
}

// ============ VOICE & PROGRESS ============
function speak(text) {
  if (!voiceEnabled) return;
  try {
    let u = new SpeechSynthesisUtterance(text);
    u.lang = 'zh-CN'; u.rate = 0.9; u.pitch = 1.1;
    speechSynthesis.cancel();
    speechSynthesis.speak(u);
  } catch(e) {}
}
function toggleVoice() {
  voiceEnabled = !voiceEnabled;
  let b = document.getElementById('voiceBtn');
  b.textContent = voiceEnabled ? '🔊' : '🔇';
  b.className = 'voice-btn ' + (voiceEnabled ? 'on' : 'off');
  if (voiceEnabled) speak('语音播报已开启');
}

const MILESTONES = [
  {pct:20, stars:1, texts:['真棒！牙齿开始变干净啦！','加油！已经刷好一块区域了！','不错哦，继续倾斜牙刷！']},
  {pct:40, stars:2, texts:['太厉害了！快一半了！','牙齿越来越亮啦！','小蛇越来越长，牙齿越来越白！']},
  {pct:60, stars:3, texts:['超过一半了！坚持就是胜利！','你是刷牙小能手！','嘴巴里香香的！']},
  {pct:80, stars:4, texts:['只剩最后一点点了！','马上就要满分了！','牙齿闪闪发光呢！']},
  {pct:100,stars:5, texts:[]}
];

function updateProgress() {
  let pct = Math.min(100, Math.round(score / TARGET_SCORE * 100));
  document.getElementById('progressFill').style.width = pct + '%';
  document.getElementById('progressPct').textContent = pct + '%';

  // Stars
  for (let i = 1; i <= 5; i++) {
    let s = document.getElementById('star'+i);
    if (pct >= i * 20) s.classList.add('earned');
    else s.classList.remove('earned');
  }

  // Milestone voice
  for (let m of MILESTONES) {
    if (pct >= m.pct && lastMilestone < m.pct) {
      lastMilestone = m.pct;
      for (let i = 1; i <= m.stars; i++) {
        let s = document.getElementById('star'+i);
        s.classList.remove('earned');
        void s.offsetWidth;
        s.classList.add('earned');
      }
      if (m.pct < 100) {
        let txt = m.texts[Math.floor(Math.random() * m.texts.length)];
        document.getElementById('progressText').textContent = txt;
        speak(txt);
      } else {
        celebrate();
      }
      break;
    }
  }
}

function celebrate() {
  document.getElementById('progressText').textContent = '🎉 满分！牙齿亮晶晶！你是刷牙小冠军！🏆';
  speak('满分！牙齿亮晶晶！你是刷牙小冠军！');
  // Particle effect
  let overlay = document.getElementById('celebrateOverlay');
  let emojis = ['⭐','🌟','✨','💫','🎉','🏆','🦷','💎','🎊','🥇'];
  for (let i = 0; i < 30; i++) {
    let p = document.createElement('span');
    p.className = 'celebrate-particle';
    p.textContent = emojis[Math.floor(Math.random() * emojis.length)];
    p.style.left = Math.random() * 100 + '%';
    p.style.top = -(Math.random() * 40 + 10) + '%';
    p.style.animationDelay = Math.random() * .8 + 's';
    p.style.animationDuration = (Math.random() * 1 + 1.5) + 's';
    overlay.appendChild(p);
    setTimeout(() => p.remove(), 2500);
  }
  // Keep snake going (don't stop game)
}

function resetProgress() {
  lastMilestone = 0;
  document.getElementById('progressFill').style.width = '0%';
  document.getElementById('progressPct').textContent = '0%';
  document.getElementById('progressText').textContent = '拿起牙刷开始吧！';
  for (let i = 1; i <= 5; i++) document.getElementById('star'+i).classList.remove('earned');
}

function pollState() {
  fetch('/api/state').then(r=>r.json()).then(d=>{
    gPitch = d.pitch || 0; gRoll = d.roll || 0;
    gDir = d.dir || 'NONE'; gCalib = d.calibrated == 1; gCalibrating = d.calibrating == 1;
    drawToothbrush();
    applyGyroDir(gDir);
    // Motor indicator
    let motorOn = d.motor == 1;
    document.getElementById('motorInd').style.display = motorOn ? 'block' : 'none';
    // Calibration UI
    let badge = document.getElementById('calibBadge'), ready = document.getElementById('calibReady');
    if (gCalibrating) { badge.style.display='inline'; ready.style.display='none'; }
    else if (gCalib) { badge.style.display='none'; ready.style.display='inline'; ready.textContent='✅ 已就绪'; }
    else { badge.style.display='none'; ready.style.display='inline'; ready.textContent='⚠ 未校准'; }
    document.getElementById('connStatus').className='status on';
    document.getElementById('connText').textContent='已连接';
  }).catch(()=>{
    document.getElementById('connStatus').className='status off';
    document.getElementById('connText').textContent='未连接';
  });
}

// ============ INIT ============
function init() {
  initSnake(); spawnFood();
  drawGame(); drawToothbrush();
  pollTimer = setInterval(pollState, 200);
}
init();
</script>
</body>
</html>
)=====";

// ============ SETUP ============
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== 牙刷贪吃蛇 ESP32-S3 ===");

  // I2C Init
  Wire.begin(I2C_SDA, I2C_SCL);
  Serial.println("I2C0 (MPU): GPIO 41(SDA)/42(SCL)");

  // MPU6050
  Wire.beginTransmission(MPU6050_ADDR);
  if (Wire.endTransmission() == 0) {
    i2cWriteByte(MPU6050_ADDR, 0x6B, 0x00); // wake up
    i2cWriteByte(MPU6050_ADDR, 0x1C, 0x08); // accel ±4g
    i2cWriteByte(MPU6050_ADDR, 0x1B, 0x00); // gyro ±250°/s
    i2cWriteByte(MPU6050_ADDR, 0x1A, 0x04); // DLPF 21Hz
    Serial.println("MPU6050: OK (0x68)");
  } else {
    Serial.println("MPU6050: NOT FOUND");
  }

  // Motor PWM
  ledcSetup(MOTOR_CH, MOTOR_FREQ, MOTOR_RES);
  ledcAttachPin(MOTOR_PIN, MOTOR_CH);
  ledcWrite(MOTOR_CH, 0);
  Serial.println("Motor: GPIO 7 PWM ready");

  // Start calibration
  startCalibration();
  Serial.println("Calibrating... keep toothbrush still");

  // WiFi AP
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP SSID: "); Serial.println(AP_SSID);
  Serial.print("AP IP:   "); Serial.println(WiFi.softAPIP());

  if (strlen(STA_SSID) > 0) {
    WiFi.begin(STA_SSID, STA_PASS);
    int retry = 0;
    while (WiFi.status() != WL_CONNECTED && retry < 20) {
      delay(500); Serial.print("."); retry++;
    }
    Serial.println(WiFi.status() == WL_CONNECTED ? "\nSTA connected" : "\nSTA failed");
  }

  // HTTP Routes
  server.on("/", handleRoot);
  server.on("/api/state", handleAPIState);
  server.on("/api/control", handleAPIControl);
  server.begin();
  Serial.println("HTTP :80 → http://192.168.4.1");
}

// ============ LOOP ============
void loop() {
  server.handleClient();
  unsigned long now = millis();

  // Calibration sampling
  if (calibrating) {
    updateCalibration();
  }

  // Sensor reading + direction
  if (now - lastSensorRead >= 20) {
    lastSensorRead = now;
    readMPU6050();
    if (calibrated) computeDirection();
  }

  // Motor update (every 10ms)
  if (now - lastMotorCheck >= 10) {
    lastMotorCheck = now;
    updateMotor();
  }
}
