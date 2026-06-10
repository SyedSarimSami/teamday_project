/*
  ACEBOTT QD001 ESP32 Smart Car Starter Kit
  QA052 ESP32 Car Shield basic movement demo

  Upload with Arduino IDE, then open Serial Monitor at 115200 baud.

  Commands:
    w = forward
    s = backward
    a = strafe left
    d = strafe right
    q = rotate left
    e = rotate right
    x = stop
    v = toggle QD003 AI Vision auto mode
    c = start challenge mode
    p = print trace/ultrasonic sensor values
    1-9 = speed level

  QD003 AI Vision wiring:
    QD003 TXD -> ESP32 RX pin below
    QD003 RXD -> ESP32 TX pin below
    QD003 5V  -> QA052 5V
    QD003 GND -> QA052 GND

  The QA052 shield UART port is labeled TX/RX/5V/GND. If your shield revision
  maps that UART to different ESP32 pins, update AI_RX_PIN and AI_TX_PIN.

  If a wheel spins the wrong way, swap that motor plug or swap its FWD/BACK
  bit constants below.
*/

#include <Arduino.h>

#define AI_USE_USB_SERIAL 0

const uint8_t SHCP_PIN = 18;  // 74HC595 shift clock
const uint8_t EN_PIN   = 16;  // motor driver enable, LOW = enabled
const uint8_t DATA_PIN = 5;   // 74HC595 serial data
const uint8_t STCP_PIN = 17;  // 74HC595 latch clock
const uint8_t PWM_PIN  = 19;  // motor speed PWM, per ACEBOTT sample

// QA052 shield defaults. Check the labels on your shield and change if needed.
const int TRACE_LEFT_PIN = 36;
const int TRACE_CENTER_PIN = 39;
const int TRACE_RIGHT_PIN = 34;
const int ULTRASONIC_TRIG_PIN = 13;
const int ULTRASONIC_ECHO_PIN = 14;
const int ARM_BASE_SERVO_PIN = 25;
const int ARM_LIFT_SERVO_PIN = 26;
const int ARM_CLAW_SERVO_PIN = 27;

const uint32_t AI_BAUD = 115200;
// Defaults target the QA052 TX/RX UART header. Change these if your shield
// labels the UART pins with different GPIO numbers, or set AI_USE_USB_SERIAL
// to 1 if the QD003 is wired to the same TX/RX pins as the USB serial port.
const int AI_RX_PIN = 3;
const int AI_TX_PIN = 1;

// Direction bits used by the ACEBOTT QA052 shield.
const uint8_t M1_FWD  = 0b10000000;
const uint8_t M1_BACK = 0b01000000;
const uint8_t M2_FWD  = 0b00100000;
const uint8_t M2_BACK = 0b00010000;
const uint8_t M3_FWD  = 0b00001000;
const uint8_t M3_BACK = 0b00000100;
const uint8_t M4_FWD  = 0b00000010;
const uint8_t M4_BACK = 0b00000001;

const unsigned long AI_COMMAND_TIMEOUT_MS = 900;
const unsigned long AI_BUFFER_TIMEOUT_MS = 80;

const bool LINE_DARK_IS_LOW = true;
const int TRACE_DARK_THRESHOLD = 1800;
const uint8_t LINE_FOLLOW_SPEED = 145;
const uint8_t LINE_SEARCH_SPEED = 120;
const uint8_t APPROACH_SPEED = 115;
const uint8_t TURN_SPEED = 135;
const uint8_t WALL_APPROACH_SPEED = 105;

const float LEFT_TURN_SETUP_WALL_CM = 18.0;
const float CUBE_SEEN_CM = 32.0;
const float CUBE_PICKUP_CM = 8.0;
const float BACK_WALL_SEEN_CM = 28.0;
const float DROP_WALL_CM = 9.0;
const float DISTANCE_TOLERANCE_CM = 1.0;

const unsigned long SENSOR_STABLE_MS = 80;
const unsigned long LEFT_TURN_MIN_MS = 350;
const unsigned long LEFT_TURN_TIMEOUT_MS = 2500;
const unsigned long TURN_180_MIN_MS = 900;
const unsigned long TURN_180_TIMEOUT_MS = 4500;
const unsigned long STATE_TIMEOUT_MS = 60000;

const int ARM_BASE_CENTER = 90;
const int ARM_LIFT_CARRY = 105;
const int ARM_LIFT_LOW = 35;
const int ARM_LIFT_DROP = 55;
const int ARM_CLAW_OPEN = 35;
const int ARM_CLAW_CLOSED = 95;

HardwareSerial aiVisionSerial(2);
Stream *aiPort = nullptr;
String aiBuffer;
bool aiVisionMode = false;
bool aiPortStarted = false;
uint8_t speedValue = 180;
unsigned long aiBufferUpdatedAt = 0;
unsigned long lastAiCommandAt = 0;
unsigned long timedMotionEndsAt = 0;

struct TraceReading {
  int left;
  int center;
  int right;
  bool leftDark;
  bool centerDark;
  bool rightDark;
  bool anyDark;
  bool allDark;
  bool allWhite;
};

enum ChallengeState {
  CH_IDLE,
  CH_FOLLOW_TO_T,
  CH_CLEAR_T,
  CH_FORWARD_TO_LEFT_TURN_SETUP,
  CH_TURN_LEFT_TO_BRANCH,
  CH_FOLLOW_TO_CUBE,
  CH_APPROACH_CUBE,
  CH_PICKUP,
  CH_TURN_180_FIND_SECOND_LINE,
  CH_RETURN_LINE_FOLLOW,
  CH_ALIGN_BACK_WALL,
  CH_DROP,
  CH_DONE,
  CH_ABORTED
};

ChallengeState challengeState = CH_IDLE;
bool challengeActive = false;
bool telemetryEnabled = false;
int lastLineError = 0;
unsigned long challengeStateStartedAt = 0;
unsigned long allDarkSince = 0;
unsigned long allWhiteSince = 0;
unsigned long objectSeenSince = 0;
unsigned long lineSeenSince = 0;
bool turnCrossingActive = false;
bool turnWasClear = false;
uint8_t turnLineCrossings = 0;

void writeMotors(uint8_t directionBits, uint8_t speed) {
  digitalWrite(EN_PIN, LOW);
  analogWrite(PWM_PIN, speed);

  digitalWrite(STCP_PIN, LOW);
  shiftOut(DATA_PIN, SHCP_PIN, MSBFIRST, directionBits);
  digitalWrite(STCP_PIN, HIGH);
}

void stopCar() {
  writeMotors(0, 0);
}

void forward() {
  writeMotors(M1_FWD | M2_FWD | M3_FWD | M4_FWD, speedValue);
}

void backward() {
  writeMotors(M1_BACK | M2_BACK | M3_BACK | M4_BACK, speedValue);
}

void strafeLeft() {
  writeMotors(M1_BACK | M2_FWD | M3_FWD | M4_BACK, speedValue);
}

void strafeRight() {
  writeMotors(M1_FWD | M2_BACK | M3_BACK | M4_FWD, speedValue);
}

void rotateLeft() {
  writeMotors(M1_BACK | M2_FWD | M3_BACK | M4_FWD, speedValue);
}

void rotateRight() {
  writeMotors(M1_FWD | M2_BACK | M3_FWD | M4_BACK, speedValue);
}

void forwardAt(uint8_t speed) {
  writeMotors(M1_FWD | M2_FWD | M3_FWD | M4_FWD, speed);
}

void backwardAt(uint8_t speed) {
  writeMotors(M1_BACK | M2_BACK | M3_BACK | M4_BACK, speed);
}

void rotateLeftAt(uint8_t speed) {
  writeMotors(M1_BACK | M2_FWD | M3_BACK | M4_FWD, speed);
}

void rotateRightAt(uint8_t speed) {
  writeMotors(M1_FWD | M2_BACK | M3_FWD | M4_BACK, speed);
}

void curveLeftAt(uint8_t speed) {
  writeMotors(M2_FWD | M4_FWD, speed);
}

void curveRightAt(uint8_t speed) {
  writeMotors(M1_FWD | M3_FWD, speed);
}

void runFor(void (*motion)(), unsigned long durationMs) {
  motion();
  timedMotionEndsAt = millis() + durationMs;
}

bool containsAny(const String &text, const char *a, const char *b = nullptr, const char *c = nullptr) {
  return text.indexOf(a) >= 0 ||
         (b != nullptr && text.indexOf(b) >= 0) ||
         (c != nullptr && text.indexOf(c) >= 0);
}

void setAiVisionMode(bool enabled) {
#if !AI_USE_USB_SERIAL
  if (enabled && !aiPortStarted) {
    aiVisionSerial.begin(AI_BAUD, SERIAL_8N1, AI_RX_PIN, AI_TX_PIN);
    aiPort = &aiVisionSerial;
    aiPortStarted = true;
  }
#endif

  aiVisionMode = enabled;
  aiBuffer = "";
  lastAiCommandAt = 0;
  timedMotionEndsAt = 0;
  stopCar();

  Serial.print("QD003 AI Vision mode ");
  Serial.println(aiVisionMode ? "ON" : "OFF");
}

void handleAiVisionMessage(String message) {
  message.trim();
  if (message.length() == 0) {
    return;
  }

  message.toUpperCase();
  message.replace('_', ' ');
  message.replace('-', ' ');
  message.replace(',', ' ');
  message.replace(':', ' ');

  Serial.print("AI Vision: ");
  Serial.println(message);

  // If your QD003 firmware sends numeric IDs instead of text labels, add
  // those ID mappings here after watching the "AI Vision:" output.
  lastAiCommandAt = millis();

  if (containsAny(message, "STOP", "RED", "NO ENTRY") ||
      containsAny(message, "NO THROUGH", "THROUGHOUT", "BLOCK")) {
    stopCar();
    timedMotionEndsAt = 0;
    return;
  }

  if (containsAny(message, "GREEN", "GO STRAIGHT", "STRAIGHT") ||
      message == "F" || message == "FORWARD" || message == "GO") {
    forward();
    timedMotionEndsAt = 0;
    return;
  }

  if (containsAny(message, "TURN AROUND", "U TURN", "AROUND")) {
    runFor(rotateRight, 850);
    return;
  }

  if (containsAny(message, "LEFT") || message == "L") {
    runFor(rotateLeft, 380);
    return;
  }

  if (containsAny(message, "RIGHT") || message == "R") {
    runFor(rotateRight, 380);
    return;
  }

  if (containsAny(message, "BACK", "REVERSE") || message == "B") {
    backward();
    timedMotionEndsAt = 0;
    return;
  }

  if (message.indexOf("30") >= 0) {
    speedValue = 120;
    forward();
    timedMotionEndsAt = 0;
    return;
  }

  if (message.indexOf("60") >= 0) {
    speedValue = 190;
    forward();
    timedMotionEndsAt = 0;
    return;
  }

  if (message.indexOf("90") >= 0) {
    speedValue = 240;
    forward();
    timedMotionEndsAt = 0;
  }
}

void processAiVisionSerial() {
  if (!aiVisionMode || aiPort == nullptr) {
    return;
  }

  while (aiPort->available()) {
    char ch = (char)aiPort->read();

    if (ch == '\r' || ch == '\n' || ch == ';') {
      handleAiVisionMessage(aiBuffer);
      aiBuffer = "";
      continue;
    }

    if (ch >= 32 && ch <= 126) {
      if (aiBuffer.length() < 80) {
        aiBuffer += ch;
        aiBufferUpdatedAt = millis();
      } else {
        aiBuffer = "";
      }
    }
  }

  if (aiBuffer.length() > 0 && millis() - aiBufferUpdatedAt > AI_BUFFER_TIMEOUT_MS) {
    handleAiVisionMessage(aiBuffer);
    aiBuffer = "";
  }

  if (timedMotionEndsAt != 0 && millis() >= timedMotionEndsAt) {
    stopCar();
    timedMotionEndsAt = 0;
  }

  if (lastAiCommandAt != 0 &&
      timedMotionEndsAt == 0 &&
      millis() - lastAiCommandAt > AI_COMMAND_TIMEOUT_MS) {
    stopCar();
    lastAiCommandAt = 0;
  }
}

bool isDarkValue(int value) {
  return LINE_DARK_IS_LOW ? value < TRACE_DARK_THRESHOLD : value > TRACE_DARK_THRESHOLD;
}

TraceReading readTrace() {
  TraceReading trace;
  trace.left = analogRead(TRACE_LEFT_PIN);
  trace.center = analogRead(TRACE_CENTER_PIN);
  trace.right = analogRead(TRACE_RIGHT_PIN);
  trace.leftDark = isDarkValue(trace.left);
  trace.centerDark = isDarkValue(trace.center);
  trace.rightDark = isDarkValue(trace.right);
  trace.anyDark = trace.leftDark || trace.centerDark || trace.rightDark;
  trace.allDark = trace.leftDark && trace.centerDark && trace.rightDark;
  trace.allWhite = !trace.anyDark;
  return trace;
}

float readDistanceCm() {
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ULTRASONIC_ECHO_PIN, HIGH, 30000);
  if (duration == 0) {
    return -1.0;
  }

  return duration / 58.0;
}

bool stableFor(bool condition, unsigned long &since, unsigned long stableMs) {
  if (!condition) {
    since = 0;
    return false;
  }

  if (since == 0) {
    since = millis();
  }

  return millis() - since >= stableMs;
}

void resetChallengeStableTimers() {
  allDarkSince = 0;
  allWhiteSince = 0;
  objectSeenSince = 0;
  lineSeenSince = 0;
}

const char *challengeStateName(ChallengeState state) {
  switch (state) {
    case CH_IDLE: return "idle";
    case CH_FOLLOW_TO_T: return "follow_to_t";
    case CH_CLEAR_T: return "clear_t";
    case CH_FORWARD_TO_LEFT_TURN_SETUP: return "forward_to_left_turn_setup";
    case CH_TURN_LEFT_TO_BRANCH: return "turn_left_to_branch";
    case CH_FOLLOW_TO_CUBE: return "follow_to_cube";
    case CH_APPROACH_CUBE: return "approach_cube";
    case CH_PICKUP: return "pickup";
    case CH_TURN_180_FIND_SECOND_LINE: return "turn_180_find_second_line";
    case CH_RETURN_LINE_FOLLOW: return "return_line_follow";
    case CH_ALIGN_BACK_WALL: return "align_back_wall";
    case CH_DROP: return "drop";
    case CH_DONE: return "done";
    case CH_ABORTED: return "aborted";
  }

  return "unknown";
}

void enterChallengeState(ChallengeState state) {
  challengeState = state;
  challengeStateStartedAt = millis();
  resetChallengeStableTimers();

  if (state == CH_TURN_180_FIND_SECOND_LINE) {
    turnCrossingActive = false;
    turnWasClear = false;
    turnLineCrossings = 0;
  }

  Serial.print("Challenge state: ");
  Serial.println(challengeStateName(state));
}

void startChallenge() {
  aiVisionMode = false;
  challengeActive = true;
  lastLineError = 0;
  turnCrossingActive = false;
  turnWasClear = false;
  turnLineCrossings = 0;
  stopCar();
  enterChallengeState(CH_FOLLOW_TO_T);
}

void abortChallenge() {
  challengeActive = false;
  enterChallengeState(CH_ABORTED);
  stopCar();
}

void finishChallenge() {
  challengeActive = false;
  enterChallengeState(CH_DONE);
  stopCar();
}

void followLineStep(uint8_t speed) {
  TraceReading trace = readTrace();

  if (trace.allDark || trace.centerDark) {
    forwardAt(speed);
    lastLineError = 0;
    return;
  }

  if (trace.leftDark && !trace.rightDark) {
    curveLeftAt(speed);
    lastLineError = -1;
    return;
  }

  if (trace.rightDark && !trace.leftDark) {
    curveRightAt(speed);
    lastLineError = 1;
    return;
  }

  if (trace.leftDark && trace.rightDark) {
    forwardAt(speed);
    return;
  }

  if (lastLineError < 0) {
    rotateLeftAt(LINE_SEARCH_SPEED);
  } else if (lastLineError > 0) {
    rotateRightAt(LINE_SEARCH_SPEED);
  } else {
    forwardAt(LINE_SEARCH_SPEED);
  }
}

bool moveForwardUntilDistance(float targetCm, uint8_t speed) {
  float distance = readDistanceCm();
  if (distance > 0 && distance <= targetCm + DISTANCE_TOLERANCE_CM) {
    stopCar();
    return true;
  }

  forwardAt(speed);
  return false;
}

int servoAngleToMicros(int angle) {
  angle = constrain(angle, 0, 180);
  return map(angle, 0, 180, 500, 2400);
}

void pulseServoPin(int pin, int pulseMicros) {
  digitalWrite(pin, HIGH);
  delayMicroseconds(pulseMicros);
  digitalWrite(pin, LOW);
}

void holdArmPose(int baseAngle, int liftAngle, int clawAngle, unsigned long holdMs) {
  int basePulse = servoAngleToMicros(baseAngle);
  int liftPulse = servoAngleToMicros(liftAngle);
  int clawPulse = servoAngleToMicros(clawAngle);
  unsigned long endAt = millis() + holdMs;

  while (millis() < endAt) {
    unsigned long frameStartedAt = micros();

    pulseServoPin(ARM_BASE_SERVO_PIN, basePulse);
    pulseServoPin(ARM_LIFT_SERVO_PIN, liftPulse);
    pulseServoPin(ARM_CLAW_SERVO_PIN, clawPulse);

    unsigned long elapsed = micros() - frameStartedAt;
    if (elapsed < 20000) {
      delayMicroseconds(20000 - elapsed);
    }
  }
}

void pickupArmSequence() {
  stopCar();
  holdArmPose(ARM_BASE_CENTER, ARM_LIFT_CARRY, ARM_CLAW_OPEN, 400);
  holdArmPose(ARM_BASE_CENTER, ARM_LIFT_LOW, ARM_CLAW_OPEN, 800);
  holdArmPose(ARM_BASE_CENTER, ARM_LIFT_LOW, ARM_CLAW_CLOSED, 700);
  holdArmPose(ARM_BASE_CENTER, ARM_LIFT_CARRY, ARM_CLAW_CLOSED, 900);
}

void dropArmSequence() {
  stopCar();
  holdArmPose(ARM_BASE_CENTER, ARM_LIFT_DROP, ARM_CLAW_CLOSED, 700);
  holdArmPose(ARM_BASE_CENTER, ARM_LIFT_DROP, ARM_CLAW_OPEN, 700);
  holdArmPose(ARM_BASE_CENTER, ARM_LIFT_CARRY, ARM_CLAW_OPEN, 700);
}

bool avoidBoltIfNeeded() {
  return false;
}

void printSensors() {
  TraceReading trace = readTrace();
  float distance = readDistanceCm();

  Serial.print("Trace L/C/R = ");
  Serial.print(trace.left);
  Serial.print("/");
  Serial.print(trace.center);
  Serial.print("/");
  Serial.print(trace.right);
  Serial.print(" dark=");
  Serial.print(trace.leftDark ? "L" : "-");
  Serial.print(trace.centerDark ? "C" : "-");
  Serial.print(trace.rightDark ? "R" : "-");
  Serial.print(" distance=");
  Serial.print(distance);
  Serial.println("cm");
}

void processChallenge() {
  if (!challengeActive) {
    return;
  }

  TraceReading trace = readTrace();
  float distance = readDistanceCm();

  if (telemetryEnabled && millis() % 500 < 25) {
    printSensors();
  }

  if (millis() - challengeStateStartedAt > STATE_TIMEOUT_MS &&
      challengeState != CH_TURN_180_FIND_SECOND_LINE) {
    Serial.println("Challenge timeout; aborting.");
    abortChallenge();
    return;
  }

  switch (challengeState) {
    case CH_FOLLOW_TO_T:
      followLineStep(LINE_FOLLOW_SPEED);
      if (stableFor(trace.allDark, allDarkSince, SENSOR_STABLE_MS)) {
        enterChallengeState(CH_CLEAR_T);
      }
      break;

    case CH_CLEAR_T:
      forwardAt(LINE_FOLLOW_SPEED);
      if (stableFor(trace.allWhite, allWhiteSince, SENSOR_STABLE_MS)) {
        enterChallengeState(CH_FORWARD_TO_LEFT_TURN_SETUP);
      }
      break;

    case CH_FORWARD_TO_LEFT_TURN_SETUP:
      if (moveForwardUntilDistance(LEFT_TURN_SETUP_WALL_CM, WALL_APPROACH_SPEED)) {
        enterChallengeState(CH_TURN_LEFT_TO_BRANCH);
      }
      break;

    case CH_TURN_LEFT_TO_BRANCH:
      rotateLeftAt(TURN_SPEED);
      if (millis() - challengeStateStartedAt > LEFT_TURN_MIN_MS &&
          stableFor(trace.centerDark || trace.allDark, lineSeenSince, SENSOR_STABLE_MS)) {
        stopCar();
        lastLineError = 0;
        enterChallengeState(CH_FOLLOW_TO_CUBE);
      } else if (millis() - challengeStateStartedAt > LEFT_TURN_TIMEOUT_MS) {
        Serial.println("Left branch line not found; aborting.");
        abortChallenge();
      }
      break;

    case CH_FOLLOW_TO_CUBE:
      followLineStep(LINE_FOLLOW_SPEED);
      if (distance > 0 && stableFor(distance <= CUBE_SEEN_CM, objectSeenSince, SENSOR_STABLE_MS)) {
        enterChallengeState(CH_APPROACH_CUBE);
      }
      break;

    case CH_APPROACH_CUBE:
      if (distance > 0 && distance <= CUBE_PICKUP_CM + DISTANCE_TOLERANCE_CM) {
        stopCar();
        enterChallengeState(CH_PICKUP);
      } else {
        followLineStep(APPROACH_SPEED);
      }
      break;

    case CH_PICKUP:
      pickupArmSequence();
      enterChallengeState(CH_TURN_180_FIND_SECOND_LINE);
      break;

    case CH_TURN_180_FIND_SECOND_LINE:
      rotateLeftAt(TURN_SPEED);

      if (trace.allWhite) {
        turnWasClear = true;
        turnCrossingActive = false;
      }

      if (turnWasClear && trace.anyDark && !turnCrossingActive) {
        turnCrossingActive = true;
        turnLineCrossings++;
        Serial.print("Turn line crossing ");
        Serial.println(turnLineCrossings);
      }

      if (millis() - challengeStateStartedAt > TURN_180_MIN_MS &&
          turnLineCrossings >= 2 &&
          stableFor(trace.centerDark || trace.allDark, lineSeenSince, SENSOR_STABLE_MS)) {
        stopCar();
        lastLineError = 0;
        enterChallengeState(CH_RETURN_LINE_FOLLOW);
      } else if (millis() - challengeStateStartedAt > TURN_180_TIMEOUT_MS) {
        Serial.println("Second return line not found; aborting.");
        abortChallenge();
      }
      break;

    case CH_RETURN_LINE_FOLLOW:
      if (!avoidBoltIfNeeded()) {
        followLineStep(LINE_FOLLOW_SPEED);
      }

      if (distance > 0 && stableFor(distance <= BACK_WALL_SEEN_CM, objectSeenSince, SENSOR_STABLE_MS)) {
        enterChallengeState(CH_ALIGN_BACK_WALL);
      }
      break;

    case CH_ALIGN_BACK_WALL:
      if (moveForwardUntilDistance(DROP_WALL_CM, WALL_APPROACH_SPEED)) {
        enterChallengeState(CH_DROP);
      }
      break;

    case CH_DROP:
      dropArmSequence();
      finishChallenge();
      break;

    case CH_IDLE:
    case CH_DONE:
    case CH_ABORTED:
      stopCar();
      challengeActive = false;
      break;
  }
}

void printHelp() {
  Serial.println();
  Serial.println("ACEBOTT QD001 starter controls:");
  Serial.println("  w forward, s backward, a/d strafe, q/e rotate, x stop");
  Serial.println("  v toggle QD003 AI Vision mode");
  Serial.println("  c start challenge, p print sensors, t toggle telemetry");
  Serial.println("  1-9 set speed");
  Serial.println("QD003 text tokens handled: STOP, RED, GREEN, LEFT, RIGHT,");
  Serial.println("  GO STRAIGHT, TURN AROUND, BACK, 30, 60, 90");
  Serial.println();
}

void setup() {
  Serial.begin(115200);

  pinMode(SHCP_PIN, OUTPUT);
  pinMode(EN_PIN, OUTPUT);
  pinMode(DATA_PIN, OUTPUT);
  pinMode(STCP_PIN, OUTPUT);
  pinMode(PWM_PIN, OUTPUT);
  pinMode(TRACE_LEFT_PIN, INPUT);
  pinMode(TRACE_CENTER_PIN, INPUT);
  pinMode(TRACE_RIGHT_PIN, INPUT);
  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);
  pinMode(ARM_BASE_SERVO_PIN, OUTPUT);
  pinMode(ARM_LIFT_SERVO_PIN, OUTPUT);
  pinMode(ARM_CLAW_SERVO_PIN, OUTPUT);

  stopCar();
  holdArmPose(ARM_BASE_CENTER, ARM_LIFT_CARRY, ARM_CLAW_OPEN, 500);

#if AI_USE_USB_SERIAL
  aiPort = &Serial;
  aiPortStarted = true;
#else
  aiPort = nullptr;
  aiPortStarted = false;
#endif

  printHelp();
}

void handleManualCommand(char command) {
  if (command == '\r' || command == '\n') {
    return;
  }

  if (challengeActive &&
      command != 'x' && command != 'X' &&
      command != '?' && command != 'p' && command != 'P' &&
      command != 't' && command != 'T') {
    return;
  }

  if (command >= '1' && command <= '9') {
    speedValue = map(command - '0', 1, 9, 70, 255);
    Serial.print("Speed = ");
    Serial.println(speedValue);
    return;
  }

  switch (command) {
    case 'w':
    case 'W':
      Serial.println("Forward");
      forward();
      break;
    case 's':
    case 'S':
      Serial.println("Backward");
      backward();
      break;
    case 'a':
    case 'A':
      Serial.println("Strafe left");
      strafeLeft();
      break;
    case 'd':
    case 'D':
      Serial.println("Strafe right");
      strafeRight();
      break;
    case 'q':
    case 'Q':
      Serial.println("Rotate left");
      rotateLeft();
      break;
    case 'e':
    case 'E':
      Serial.println("Rotate right");
      rotateRight();
      break;
    case 'x':
    case 'X':
      Serial.println("Stop");
      if (challengeActive) {
        abortChallenge();
      }
      stopCar();
      break;
    case 'v':
    case 'V':
      setAiVisionMode(!aiVisionMode);
      break;
    case 'c':
    case 'C':
      Serial.println("Starting challenge mode");
      startChallenge();
      break;
    case 'p':
    case 'P':
      printSensors();
      break;
    case 't':
    case 'T':
      telemetryEnabled = !telemetryEnabled;
      Serial.print("Telemetry ");
      Serial.println(telemetryEnabled ? "ON" : "OFF");
      break;
    case '?':
      printHelp();
      break;
  }
}

void processUsbSerial() {
  while (Serial.available()) {
    handleManualCommand((char)Serial.read());
  }
}

void loop() {
#if AI_USE_USB_SERIAL
  if (!aiVisionMode) {
    processUsbSerial();
  }
#else
  processUsbSerial();
#endif

  if (challengeActive) {
    processChallenge();
    return;
  }

  processAiVisionSerial();
}
