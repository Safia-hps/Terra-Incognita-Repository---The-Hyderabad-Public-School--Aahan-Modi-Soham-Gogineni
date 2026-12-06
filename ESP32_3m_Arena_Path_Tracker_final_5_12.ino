
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <math.h>

// ---------------- WIFI SETTINGS ----------------
const char* ssid = "ESP32-Tracker";
const char* password = "track1234";

WebServer server(80);

// ---------------- MPU6050 SETTINGS ----------------
#define MPU_ADDR 0x68

// ---------------- ARENA SETTINGS ----------------
const float ARENA_SIZE = 3.0;
const int GRID_SIZE = 30;

// Start point is at the centre of a 2x2-cell start zone,
// positioned one 10 cm cell away from the bottom and left boundaries.
const float START_X = 0.20;
const float START_Y = 0.20;

// Keep the estimated position at least one grid cell inside the arena.
const float TRACK_MIN = 0.10;
const float TRACK_MAX = 2.90;

// Estimated distance for each detected movement
float stepLength = 0.10;

// Return-to-start tolerance
const float RETURN_TOLERANCE = 0.15;

// Step detection sensitivity
const float STEP_HIGH = 1.08;
const float STEP_LOW = 0.98;
const unsigned long STEP_MIN_MS = 220;

// ---------------- ROBOT POSITION ----------------
float posX = START_X;
float posY = START_Y;

// Initial direction: facing right along the bottom edge
float heading = -PI / 2.0;

float gyroZOffset = 0;
float accelerationMagnitude = 1.0;

int totalSteps = 0;
float totalDistance = 0;

bool stepArmed = true;
bool returnedToStart = false;

unsigned long lastStepTime = 0;
unsigned long lastGyroTime = 0;

// ---------------- PATH STORAGE ----------------
const int MAX_POINTS = 600;

float pathX[MAX_POINTS];
float pathY[MAX_POINTS];
int pathCount = 0;

// ---------------- MPU6050 FUNCTIONS ----------------
void writeMPU(byte reg, byte value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

int16_t readMPU16(byte reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);

  Wire.requestFrom(MPU_ADDR, 2);

  int16_t value = Wire.read() << 8;
  value |= Wire.read();

  return value;
}

void readMPU() {
  // Read accelerometer values
  int16_t ax = readMPU16(0x3B);
  int16_t ay = readMPU16(0x3D);
  int16_t az = readMPU16(0x3F);

  // Convert to g
  float axg = ax / 16384.0;
  float ayg = ay / 16384.0;
  float azg = az / 16384.0;

  accelerationMagnitude =
    sqrt(axg * axg + ayg * ayg + azg * azg);

  // Read gyroscope Z
  int16_t gz = readMPU16(0x47);

  float gyroZ = gz / 131.0;
  gyroZ -= gyroZOffset;

  unsigned long now = millis();

  if (lastGyroTime == 0) {
    lastGyroTime = now;
  }

  float dt = (now - lastGyroTime) / 1000.0;
  lastGyroTime = now;

  // Integrate gyro to estimate direction
  heading += gyroZ * DEG_TO_RAD * dt;

  // Keep heading between -PI and PI
  while (heading > PI) heading -= 2 * PI;
  while (heading < -PI) heading += 2 * PI;

  // ---------------- STEP DETECTION ----------------
  if (accelerationMagnitude > STEP_HIGH && stepArmed) {

    if (now - lastStepTime > STEP_MIN_MS) {

      totalSteps++;
      totalDistance += stepLength;

      // Update estimated position
      posX += -stepLength * sin(heading);
      posY +=  stepLength * cos(heading);

      // Keep position inside arena
      posX = constrain(posX, TRACK_MIN, TRACK_MAX);
      posY = constrain(posY, TRACK_MIN, TRACK_MAX);

      lastStepTime = now;

      // Save new path point
      if (pathCount < MAX_POINTS) {
        pathX[pathCount] = posX;
        pathY[pathCount] = posY;
        pathCount++;
      }

      // Check whether robot has returned near start
      float dx = posX - START_X;
      float dy = posY - START_Y;
      float distanceFromStart = sqrt(dx * dx + dy * dy);

      if (totalSteps > 4 &&
          distanceFromStart <= RETURN_TOLERANCE) {
        returnedToStart = true;
      }
    }

    stepArmed = false;
  }

  if (accelerationMagnitude < STEP_LOW) {
    stepArmed = true;
  }
}

// ---------------- GYRO CALIBRATION ----------------
void calibrateGyro() {
  long total = 0;
  const int samples = 500;

  for (int i = 0; i < samples; i++) {
    total += readMPU16(0x47);
    delay(3);
  }

  gyroZOffset = (total / (float)samples) / 131.0;

  heading = -PI / 2.0;
  lastGyroTime = millis();
}

// ---------------- RESET TRACKING ----------------
void resetTracking() {
  posX = START_X;
  posY = START_Y;

  heading = -PI / 2.0;

  totalSteps = 0;
  totalDistance = 0;

  pathCount = 0;
  returnedToStart = false;

  stepArmed = true;
  lastStepTime = 0;
  lastGyroTime = millis();

  pathX[0] = START_X;
  pathY[0] = START_Y;
  pathCount = 1;
}

// ---------------- WEB PAGE ----------------
const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robot Path Tracker</title>

<style>
body {
  font-family: Arial;
  text-align: center;
  background: #f2f4f7;
  margin: 10px;
}

h2 {
  color: #222;
}

canvas {
  background: white;
  border: 2px solid #333;
  width: min(92vw, 600px);
  height: auto;
  max-width: 600px;
  aspect-ratio: 1 / 1;
}

.info {
  background: white;
  padding: 12px;
  margin: 10px auto;
  max-width: 580px;
  border-radius: 8px;
}

button {
  padding: 12px 18px;
  margin: 6px;
  font-size: 16px;
  border: none;
  border-radius: 6px;
  background: #1769aa;
  color: white;
}

#returnStatus {
  font-weight: bold;
  color: #16803c;
}
</style>
</head>

<body>

<h2>ESP32 Robot Path Tracker</h2>

<canvas id="map" width="600" height="600"></canvas>

<div class="info" style="display:flex;justify-content:center;gap:16px;flex-wrap:wrap;">
  <span><span style="color:#1769ff;font-weight:bold;">━━</span> Path</span>
  <span><span style="color:#8B4513;font-weight:bold;">■</span> Obstacle</span>
  <span><span style="color:#16803c;font-weight:bold;">■</span> Start zone</span>
  <span><span style="color:red;font-weight:bold;">●</span> Robot</span>
</div>

<div class="info">
  <p>Steps: <b id="steps">0</b></p>
  <p>Estimated Distance: <b id="distance">0</b> m</p>
  <p>Position X: <b id="x">0</b> m</p>
  <p>Position Y: <b id="y">0</b> m</p>
  <p>Heading: <b id="heading">0</b> degrees</p>
  <p id="returnStatus">Robot has not returned to start yet.</p>
</div>

<button onclick="resetTracker()">Reset Path</button>
<button onclick="calibrateTracker()">Calibrate Direction</button>

<script>
const canvas = document.getElementById("map");
const ctx = canvas.getContext("2d");

const SIZE = 600;
const ARENA = 3.0;
const GRID_COUNT = 30;

// Leave a clear margin around the arena drawing.
const PLOT_LEFT = 55;
const PLOT_TOP = 45;
const PLOT_SIZE = 500;
const CELL = PLOT_SIZE / GRID_COUNT;
const SCALE = PLOT_SIZE / ARENA;

// Central obstacle zone: 1 m x 1 m.
// On a 30 x 30 grid, this occupies columns 10-19 and rows 10-19
// (coordinates from 1.0 m to 2.0 m on both axes).

function screenX(x) {
  return PLOT_LEFT + x * SCALE;
}

function screenY(y) {
  return PLOT_TOP + PLOT_SIZE - y * SCALE;
}

function drawGrid() {
  ctx.clearRect(0, 0, SIZE, SIZE);

  // White arena with a light background outside it.
  ctx.fillStyle = "#ffffff";
  ctx.fillRect(PLOT_LEFT, PLOT_TOP, PLOT_SIZE, PLOT_SIZE);

  // Grid lines: 10 cm x 10 cm cells.
  ctx.strokeStyle = "#d9dee5";
  ctx.lineWidth = 1;

  for (let i = 0; i <= GRID_COUNT; i++) {
    const p = PLOT_LEFT + i * CELL;
    const q = PLOT_TOP + i * CELL;

    ctx.beginPath();
    ctx.moveTo(p, PLOT_TOP);
    ctx.lineTo(p, PLOT_TOP + PLOT_SIZE);
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(PLOT_LEFT, q);
    ctx.lineTo(PLOT_LEFT + PLOT_SIZE, q);
    ctx.stroke();
  }

  // Strong, clearly visible 3 m x 3 m arena boundary.
  ctx.strokeStyle = "#17212b";
  ctx.lineWidth = 4;
  ctx.strokeRect(PLOT_LEFT, PLOT_TOP, PLOT_SIZE, PLOT_SIZE);

  // Axis labels and dimensions.
  ctx.fillStyle = "#263238";
  ctx.font = "bold 13px Arial";
  ctx.textAlign = "center";
  ctx.fillText("3.0 m", PLOT_LEFT + PLOT_SIZE / 2, 27);
  ctx.fillText("3.0 m", PLOT_LEFT + PLOT_SIZE / 2, 575);
  ctx.save();
  ctx.translate(23, PLOT_TOP + PLOT_SIZE / 2);
  ctx.rotate(-Math.PI / 2);
  ctx.fillText("3.0 m", 0, 0);
  ctx.restore();
  ctx.textAlign = "left";
}

function drawObstacles() {
  // Fill the central 1 m x 1 m square (x=1.0..2.0 m, y=1.0..2.0 m).
  // This is exactly 10 x 10 grid cells.
  const firstCol = 10;
  const firstRow = 10;
  const cellCount = 10;

  const x = PLOT_LEFT + firstCol * CELL;
  const y = PLOT_TOP + PLOT_SIZE - (firstRow + cellCount) * CELL;
  const zoneSize = cellCount * CELL;

  ctx.fillStyle = "#8B4513";
  ctx.fillRect(x, y, zoneSize, zoneSize);

  // Subtle cell lines show the 10 cm grid within the obstacle zone.
  ctx.strokeStyle = "#5c2e0b";
  ctx.lineWidth = 1;
  for (let i = 0; i <= cellCount; i++) {
    const p = x + i * CELL;
    const q = y + i * CELL;

    ctx.beginPath();
    ctx.moveTo(p, y);
    ctx.lineTo(p, y + zoneSize);
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(x, q);
    ctx.lineTo(x + zoneSize, q);
    ctx.stroke();
  }

  ctx.strokeStyle = "#4a2509";
  ctx.lineWidth = 2;
  ctx.strokeRect(x, y, zoneSize, zoneSize);
}

function drawStart() {
  // Green 2x2-cell zone, one cell away from the bottom-left corner.
  const x = PLOT_LEFT + CELL;
  const y = PLOT_TOP + PLOT_SIZE - 3 * CELL;

  ctx.fillStyle = "rgba(34, 160, 75, 0.85)";
  ctx.fillRect(x, y, 2 * CELL, 2 * CELL);

  ctx.strokeStyle = "#08752f";
  ctx.lineWidth = 2;
  ctx.strokeRect(x, y, 2 * CELL, 2 * CELL);

  // Start point at the centre of the 2x2-cell zone (0.2 m, 0.2 m).
  const sx = screenX(0.20);
  const sy = screenY(0.20);

  ctx.beginPath();
  ctx.arc(sx, sy, 5, 0, Math.PI * 2);
  ctx.fillStyle = "#064d20";
  ctx.fill();

  ctx.fillStyle = "#064d20";
  ctx.font = "bold 12px Arial";
  ctx.fillText("START", x + 2 * CELL + 5, y + 2 * CELL - 3);
}

function drawPath(points) {
  if (!points || points.length < 2) return;

  ctx.beginPath();
  ctx.strokeStyle = "#1769ff";
  ctx.lineWidth = 4;
  ctx.lineJoin = "round";
  ctx.lineCap = "round";

  points.forEach((p, i) => {
    // Extra display-side clipping keeps drawing inside the arena.
    const px = Math.max(0, Math.min(ARENA, p[0]));
    const py = Math.max(0, Math.min(ARENA, p[1]));
    const x = screenX(px);
    const y = screenY(py);

    if (i === 0) {
      ctx.moveTo(x, y);
    } else {
      ctx.lineTo(x, y);
    }
  });

  ctx.stroke();
}

function drawCurrent(x, y) {
  // Keep the marker inside the visible arena.
  x = Math.max(0, Math.min(ARENA, x));
  y = Math.max(0, Math.min(ARENA, y));

  const sx = screenX(x);
  const sy = screenY(y);

  ctx.beginPath();
  ctx.arc(sx, sy, 7, 0, Math.PI * 2);
  ctx.fillStyle = "red";
  ctx.fill();
  ctx.strokeStyle = "#ffffff";
  ctx.lineWidth = 2;
  ctx.stroke();

  ctx.fillStyle = "#111111";
  ctx.font = "bold 12px Arial";
  ctx.fillText("ROBOT", sx + 10, sy - 9);
}

function drawReturnMarker() {
  const x = screenX(0.20);
  const y = screenY(0.20);

  ctx.beginPath();
  ctx.arc(x, y, 13, 0, Math.PI * 2);
  ctx.strokeStyle = "#00a84f";
  ctx.lineWidth = 3;
  ctx.stroke();
}

function drawMap(data) {
  drawGrid();
  drawObstacles();
  drawPath(data.path);
  drawStart();

  if (data.returned) {
    drawReturnMarker();
  }

  drawCurrent(data.x, data.y);
}

async function updateData() {
  try {
    const response = await fetch("/data");
    const data = await response.json();

    document.getElementById("steps").textContent = data.steps;
    document.getElementById("distance").textContent =
      data.distance.toFixed(2);

    document.getElementById("x").textContent =
      data.x.toFixed(2);

    document.getElementById("y").textContent =
      data.y.toFixed(2);

    document.getElementById("heading").textContent =
      data.heading.toFixed(1);

    if (data.returned) {
      document.getElementById("returnStatus").textContent =
        "Robot has returned close to the original starting position!";
    } else {
      document.getElementById("returnStatus").textContent =
        "Robot has not returned to start yet.";
    }

    drawMap(data);

  } catch (error) {
    console.log("Waiting for ESP32...");
  }
}

async function resetTracker() {
  await fetch("/reset");
  updateData();
}

async function calibrateTracker() {
  await fetch("/calib");
  updateData();
}

setInterval(updateData, 300);
updateData();
</script>

</body>
</html>
)rawliteral";

// ---------------- SEND TRACKING DATA ----------------
void sendData() {
  String json = "{";

  json += "\"x\":" + String(posX, 3) + ",";
  json += "\"y\":" + String(posY, 3) + ",";
  json += "\"steps\":" + String(totalSteps) + ",";
  json += "\"distance\":" + String(totalDistance, 3) + ",";
  json += "\"heading\":" + String(heading * RAD_TO_DEG, 1) + ",";
  json += "\"returned\":";
  json += returnedToStart ? "true" : "false";
  json += ",\"path\":[";

  for (int i = 0; i < pathCount; i++) {
    if (i > 0) json += ",";

    json += "[";
    json += String(pathX[i], 3);
    json += ",";
    json += String(pathY[i], 3);
    json += "]";
  }

  json += "]}";

  server.send(200, "application/json", json);
}

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(115200);

  Wire.begin(21, 22);

  // Wake up MPU6050
  writeMPU(0x6B, 0x00);

  // Gyroscope range: +/- 250 degrees/second
  writeMPU(0x1B, 0x00);

  // Accelerometer range: +/- 2g
  writeMPU(0x1C, 0x00);

  delay(500);

  Serial.println("Keep the robot stationary for calibration...");
  calibrateGyro();

  resetTracking();

  // Create ESP32 Wi-Fi access point
  WiFi.softAP(ssid, password);

  Serial.println("Wi-Fi Started");
  Serial.println(WiFi.softAPIP());

  server.on("/", []() {
    server.send_P(200, "text/html", PAGE);
  });

  server.on("/data", sendData);

  server.on("/reset", []() {
    resetTracking();
    server.send(200, "text/plain", "Path reset");
  });

  server.on("/calib", []() {
    calibrateGyro();
    server.send(200, "text/plain", "Direction calibrated");
  });

  server.begin();

  Serial.println("Path tracker ready!");
}

// ---------------- MAIN LOOP ----------------
void loop() {
  readMPU();
  server.handleClient();
}
