// ==========================================
// MOTOR DRIVER PINS (Verified)
// ==========================================
#define LEFT_MOTOR_FORWARD  5
#define LEFT_MOTOR_REVERSE  6
#define RIGHT_MOTOR_FORWARD 9
#define RIGHT_MOTOR_REVERSE 10

// ==========================================
// ULTRASONIC SENSOR PINS (Verified)
// ==========================================
#define TRIG_PIN 8
#define ECHO_PIN 7

// ==========================================
// 3m x 3m ARENA CONSTANTS (PROXIMITY & NO-PIN)
// ==========================================
const int BASE_SPEED         = 100;  // Snappy cruise speed
const int REVERSE_SPEED      = 95;   // Controlled reverse to back off walls cleanly
const int CRITICAL_CLOSE_CM  = 22;   // Too close / touching -> reverse back before turning
const int SAFE_DISTANCE      = 45;   // Stop forward motion & rotate in place
const int MIN_OPEN_SPACE_CM  = 58;   // Clear distance needed to advance into new path
const int MAX_ARENA_CM       = 280;  // Max arena dimension (~2.8m)

// In-Place G-Turn Settings (40 -> 80 -> 120 -> 160 deg)
const int BASE_STEP_DEG      = 40;   // Base left pivot step (40 deg)
const int MAX_LEFT_SWEEP_DEG = 160;  // Max cumulative left G-turn before escape
const float MS_PER_DEG_GTURN = 5.0f; // Tune on floor: ms per 1 degree of G-turn

// Timing & Stuck Watchdog (Tune on your arena floor)
const int REVERSE_STEP_MS    = 240;  // Reverse burst duration when too close / pinned
const int MS_PER_CELL_30CM   = 850;  // Time (ms) to advance ~30 cm forward
const unsigned long PIN_TIMEOUT_MS = 1800; // Detect if pinned/stalled near obstacle

// Motor balance trim & G-turn speed
const int LEFT_MOTOR_ADJUST  = 0;
const int RIGHT_MOTOR_ADJUST = 0;
const int GTURN_SPEED        = 135;

// ==========================================
// MAZE MEMORY & HEADING STATE
// ==========================================
const int GRID_SIZE = 10;
byte visitCount[GRID_SIZE][GRID_SIZE];

int robotX = 0;
int robotY = 0;
float headingDeg = 0.0f;     // 0=North, 90=East, 180=South, 270=West

unsigned long cellMoveTimer = 0;
unsigned long closeZoneStartMs = 0;
bool isMovingForward = false;
bool trackingCloseZone = false;

void setup() {
  pinMode(LEFT_MOTOR_FORWARD, OUTPUT);
  pinMode(LEFT_MOTOR_REVERSE, OUTPUT);
  pinMode(RIGHT_MOTOR_FORWARD, OUTPUT);
  pinMode(RIGHT_MOTOR_REVERSE, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  Serial.begin(9600);

  for (int x = 0; x < GRID_SIZE; x++) {
    for (int y = 0; y < GRID_SIZE; y++) {
      visitCount[x][y] = 0;
    }
  }
  visitCount[robotX][robotY] = 1;

  hardBrake();
  delay(800);
}

void loop() {
  int frontDist = getProximityDistance();

  // Track if robot is lingering in a close/tight zone (possible wall touch or pin)
  if (frontDist <= SAFE_DISTANCE + 5) {
    if (!trackingCloseZone) {
      trackingCloseZone = true;
      closeZoneStartMs = millis();
    }
  } else {
    trackingCloseZone = false;
  }

  bool isPinned = trackingCloseZone && (millis() - closeZoneStartMs >= PIN_TIMEOUT_MS);

  // 1. TOO CLOSE OR PINNED AGAINST WALL -> BACK UP BEHIND OBSTACLE FIRST
  if (frontDist <= CRITICAL_CLOSE_CM || isPinned) {
    hardBrake();
    isMovingForward = false;
    delay(40);

    // Reverse in bursts until clear of CRITICAL_CLOSE_CM (up to 3 bursts)
    for (int i = 0; i < 3; i++) {
      reverseBackward(REVERSE_SPEED, REVERSE_STEP_MS);
      hardBrake();
      delay(40);
      if (getProximityDistance() > CRITICAL_CLOSE_CM + 10) {
        break;
      }
    }

    trackingCloseZone = false;
    return;
  }

  // 2. FREE SPACE AHEAD -> MOVE FORWARD & MONITOR PROXIMITY
  if (frontDist > SAFE_DISTANCE) {
    if (!isMovingForward) {
      cellMoveTimer = millis();
      isMovingForward = true;
    }

    if (millis() - cellMoveTimer >= MS_PER_CELL_30CM) {
      advanceCoordinateByHeading();
      cellMoveTimer = millis();
    }

    // Scale forward speed smoothly with how close the obstacle ahead is
    int speedNow = BASE_SPEED;
    if (frontDist < SAFE_DISTANCE + 15) {
      speedNow = 60;
    } else if (frontDist < SAFE_DISTANCE + 35) {
      speedNow = 80;
    }

    moveForward(speedNow);
  }
  // 3. OBSTACLE IN RANGE -> STOP & ROTATE IN PLACE FROM CURRENT SPOT
  else {
    hardBrake();
    isMovingForward = false;
    delay(50);

    bool foundFreeSpace = false;
    int turnedLeftSoFar = 0;

    // Step left G-turn: 40 -> 80 -> 120 -> 160 deg
    for (int targetDeg = BASE_STEP_DEG; targetDeg <= MAX_LEFT_SWEEP_DEG; targetDeg += BASE_STEP_DEG) {
      int stepDeg = targetDeg - turnedLeftSoFar;
      int turnMs = (int)(stepDeg * MS_PER_DEG_GTURN);

      gTurnLeftDeg(stepDeg, turnMs);
      turnedLeftSoFar = targetDeg;

      // If a turn brings an obstacle too close to the front, back up slightly before continuing
      int checkDist = getProximityDistance();
      if (checkDist <= CRITICAL_CLOSE_CM) {
        reverseBackward(REVERSE_SPEED, REVERSE_STEP_MS);
        hardBrake();
        delay(40);
        checkDist = getProximityDistance();
      }

      if (checkDist > MIN_OPEN_SPACE_CM) {
        foundFreeSpace = true;
        break;
      }
    }

    // 4. IF LEFT SWEEP HAD NO FREE SPACE -> CHECK RIGHT OR DO 180 DEG IN-PLACE ESCAPE
    if (!foundFreeSpace) {
      int rightCheckDeg = 60;
      gTurnRightDeg(rightCheckDeg, (int)(rightCheckDeg * MS_PER_DEG_GTURN));

      if (getProximityDistance() <= MIN_OPEN_SPACE_CM) {
        int escapeDeg = 90;
        gTurnLeftDeg(escapeDeg, (int)(escapeDeg * MS_PER_DEG_GTURN));
      }
    }

    trackingCloseZone = false;
    delay(40);
  }
}

// ==========================================
// IN-PLACE G-TURN, REVERSE & MOTOR FUNCTIONS
// ==========================================
void gTurnLeftDeg(int deg, int durationMs) {
  int spd = constrain(GTURN_SPEED, 70, 255);
  analogWrite(LEFT_MOTOR_FORWARD, 0);
  analogWrite(LEFT_MOTOR_REVERSE, constrain(spd + LEFT_MOTOR_ADJUST, 0, 255));
  analogWrite(RIGHT_MOTOR_FORWARD, constrain(spd + RIGHT_MOTOR_ADJUST, 0, 255));
  analogWrite(RIGHT_MOTOR_REVERSE, 0);

  delay(durationMs);
  hardBrake();
  delay(45);

  headingDeg -= deg;
  while (headingDeg < 0.0f) headingDeg += 360.0f;
  while (headingDeg >= 360.0f) headingDeg -= 360.0f;
}

void gTurnRightDeg(int deg, int durationMs) {
  int spd = constrain(GTURN_SPEED, 70, 255);
  analogWrite(LEFT_MOTOR_FORWARD, constrain(spd + LEFT_MOTOR_ADJUST, 0, 255));
  analogWrite(LEFT_MOTOR_REVERSE, 0);
  analogWrite(RIGHT_MOTOR_FORWARD, 0);
  analogWrite(RIGHT_MOTOR_REVERSE, constrain(spd + RIGHT_MOTOR_ADJUST, 0, 255));

  delay(durationMs);
  hardBrake();
  delay(45);

  headingDeg += deg;
  while (headingDeg < 0.0f) headingDeg += 360.0f;
  while (headingDeg >= 360.0f) headingDeg -= 360.0f;
}

void moveForward(int speedVal) {
  analogWrite(LEFT_MOTOR_FORWARD, constrain(speedVal + LEFT_MOTOR_ADJUST, 0, 255));
  analogWrite(LEFT_MOTOR_REVERSE, 0);
  analogWrite(RIGHT_MOTOR_FORWARD, constrain(speedVal + RIGHT_MOTOR_ADJUST, 0, 255));
  analogWrite(RIGHT_MOTOR_REVERSE, 0);
}

void reverseBackward(int speedVal, int durationMs) {
  analogWrite(LEFT_MOTOR_FORWARD, 0);
  analogWrite(LEFT_MOTOR_REVERSE, constrain(speedVal + LEFT_MOTOR_ADJUST, 0, 255));
  analogWrite(RIGHT_MOTOR_FORWARD, 0);
  analogWrite(RIGHT_MOTOR_REVERSE, constrain(speedVal + RIGHT_MOTOR_ADJUST, 0, 255));

  delay(durationMs);
}

void hardBrake() {
  digitalWrite(LEFT_MOTOR_FORWARD, HIGH);
  digitalWrite(LEFT_MOTOR_REVERSE, HIGH);
  digitalWrite(RIGHT_MOTOR_FORWARD, HIGH);
  digitalWrite(RIGHT_MOTOR_REVERSE, HIGH);
  delay(30);
  digitalWrite(LEFT_MOTOR_FORWARD, LOW);
  digitalWrite(LEFT_MOTOR_REVERSE, LOW);
  digitalWrite(RIGHT_MOTOR_FORWARD, LOW);
  digitalWrite(RIGHT_MOTOR_REVERSE, LOW);
}

// ==========================================
// GRID & PROXIMITY ULTRASONIC HELPERS
// ==========================================
void advanceCoordinateByHeading() {
  int dir = ((int)(headingDeg + 45.0f) / 90) % 4;
  if (dir == 0) robotY += 1;
  else if (dir == 1) robotX += 1;
  else if (dir == 2) robotY -= 1;
  else if (dir == 3) robotX -= 1;

  robotX = constrain(robotX, 0, GRID_SIZE - 1);
  robotY = constrain(robotY, 0, GRID_SIZE - 1);

  if (visitCount[robotX][robotY] < 255) {
    visitCount[robotX][robotY]++;
  }
}

int getProximityDistance() {
  int a = readRawDistance();
  delayMicroseconds(400);
  int b = readRawDistance();
  delayMicroseconds(400);
  int c = readRawDistance();

  int minVal = min(a, min(b, c));

  if (a > b) { int t = a; a = b; b = t; }
  if (b > c) { int t = b; b = c; c = t; }
  if (a > b) { int t = a; a = b; b = t; }
  int medianVal = b;

  // Favor the closer reading when near an obstacle so wall-touching distance isn't missed
  if (minVal <= SAFE_DISTANCE + 10) {
    return minVal;
  }
  return medianVal;
}

int readRawDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 14000);
  if (duration == 0) return MAX_ARENA_CM;

  int distance = duration * 0.034 / 2;
  if (distance <= 2) return MAX_ARENA_CM;
  return distance;
}