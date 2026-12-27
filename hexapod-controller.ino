// SWARM hexapod controller
// Arduino Mega 2560, two PCA9685 boards, 18 servos.
// Type keys in the Serial Monitor at 115200 baud to drive a tripod walk.
// The leg sizes and joint positions come from the robot's CAD model; see
// kinematics.h.

#include <Wire.h>
#include "config.h"
#include "pca9685.h"
#include "kinematics.h"
#include "gait.h"

static Pca9685 pca[PCA_COUNT];
static WalkCommand command = { 0.0f, 0.0f, 0.0f, GAIT_PERIOD_MS };
static GaitState gait;
static uint32_t lastControlMs = 0;
static bool mountPose = false;

static void printState() {
  Serial.print(F("cmd x="));
  Serial.print(command.x, 0);
  Serial.print(F(" z="));
  Serial.print(command.z, 0);
  Serial.print(F(" turn="));
  Serial.print(command.turn, 0);
  Serial.print(F(" period="));
  Serial.print(command.periodMs, 0);
  Serial.print(F(" ms  amp="));
  Serial.println(gait.amp, 2);
}

static void printHelp() {
  Serial.println(F(""));
  Serial.println(F("Keys (one character each, press again to toggle):"));
  Serial.println(F("  w / s : walk forward (+x) / back (-x)"));
  Serial.println(F("  a / d : strafe left (-z) / right (+z)"));
  Serial.println(F("  q / e : turn left (+yaw) / right (-yaw)"));
  Serial.println(F("  space or x : stop all motion"));
  Serial.println(F("  + or = : faster (shorter cycle)   - : slower (longer cycle)"));
  Serial.println(F("  r : stop and return all legs to rest"));
  Serial.println(F("  g : tripod or wave gait (wave: slower, five feet down)"));
  Serial.println(F("  m : CAD rest pose, for mounting the horns. Any other key ends it"));
  Serial.println(F("  h or ? : this help    p : current command"));
  Serial.println(F(""));
}

// Send the six leg angle sets to the 18 servos.
static void writeJoints(const LegAngles joints[6]) {
  const float usPerDeg = (SERVO_MAX_US - SERVO_MIN_US) / SERVO_TRAVEL_DEG;
  for (uint8_t leg = 0; leg < 6; leg++) {
    float dev[3] = { joints[leg].coxaDeg, joints[leg].femurDeg, joints[leg].kneeDeg };
    for (uint8_t j = 0; j < 3; j++) {
      const ServoCal &cal = SERVO_CAL[leg][j];
      float deg = cal.trimDeg + cal.dir * dev[j];
      if (deg < JOINT_MIN_DEG) {
        deg = JOINT_MIN_DEG;
      }
      if (deg > JOINT_MAX_DEG) {
        deg = JOINT_MAX_DEG;
      }
      float us = SERVO_CENTER_US + deg * usPerDeg;
      uint8_t board = boardForServo(leg, j);
      uint8_t channel = channelForServo(leg, j);
      pca[board].setPulseUs(channel, (uint16_t)(us + 0.5f));
    }
  }
}

static void handleKey(char c) {
  if (c == '\r' || c == '\n') {
    return;
  }
  mountPose = false;
  // Let capital letters work as well.
  if (c >= 'A' && c <= 'Z') {
    c = (char)(c - 'A' + 'a');
  }

  switch (c) {
    case 'w':
      command.x = (command.x > 0.0f) ? 0.0f : 1.0f;
      break;
    case 's':
      command.x = (command.x < 0.0f) ? 0.0f : -1.0f;
      break;
    case 'd':
      command.z = (command.z > 0.0f) ? 0.0f : 1.0f;
      break;
    case 'a':
      command.z = (command.z < 0.0f) ? 0.0f : -1.0f;
      break;
    case 'q':
      command.turn = (command.turn > 0.0f) ? 0.0f : 1.0f;
      break;
    case 'e':
      command.turn = (command.turn < 0.0f) ? 0.0f : -1.0f;
      break;
    case ' ':
    case 'x':
      command.x = 0.0f;
      command.z = 0.0f;
      command.turn = 0.0f;
      break;
    case '+':
    case '=':
      command.periodMs = command.periodMs * 0.85f;
      if (command.periodMs < GAIT_PERIOD_MIN_MS) {
        command.periodMs = GAIT_PERIOD_MIN_MS;
      }
      break;
    case '-':
    case '_':
      command.periodMs = command.periodMs / 0.85f;
      if (command.periodMs > GAIT_PERIOD_MAX_MS) {
        command.periodMs = GAIT_PERIOD_MAX_MS;
      }
      break;
    case 'r':
      command.x = 0.0f;
      command.z = 0.0f;
      command.turn = 0.0f;
      gaitReset(gait);
      Serial.println(F("reset to rest"));
      break;
    case 'g':
      // The feet stand elsewhere in the other gait, so only change it at rest.
      if (gait.amp > 0.0f) {
        Serial.println(F("stop first (space), then g"));
      } else {
        gait.wave = !gait.wave;
        Serial.println(gait.wave ? F("wave gait") : F("tripod gait"));
      }
      break;
    case 'm':
      command.x = 0.0f;
      command.z = 0.0f;
      command.turn = 0.0f;
      gaitReset(gait);
      mountPose = true;
      Serial.println(F("CAD rest pose: mount the horns now"));
      return;
    case 'h':
    case '?':
      printHelp();
      break;
    case 'p':
      printState();
      return;
    default:
      // Ignore CR, LF, tabs and any key we do not use.
      return;
  }
  printState();
}

static void handleSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    handleKey(c);
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  Wire.begin();
  Wire.setClock(400000);

  bool ok0 = pca[0].begin(PCA_ADDR_0);
  bool ok1 = pca[1].begin(PCA_ADDR_1);

  // Put every servo at the stance before anything moves.
  gaitReset(gait);
  LegAngles rest[6];
  gaitUpdate(0.0f, command, gait, rest);
  writeJoints(rest);

  delay(50);
  Serial.println();
  Serial.println(F("SWARM hexapod controller"));
  Serial.print(F("PCA9685 0x"));
  Serial.print(PCA_ADDR_0, HEX);
  if (ok0) {
    Serial.println(F(" ok"));
  } else {
    Serial.println(F(" NOT FOUND"));
  }
  Serial.print(F("PCA9685 0x"));
  Serial.print(PCA_ADDR_1, HEX);
  if (ok1) {
    Serial.println(F(" ok"));
  } else {
    Serial.println(F(" NOT FOUND"));
  }
  printHelp();
  printState();
  lastControlMs = millis();
}

void loop() {
  handleSerial();

  uint32_t now = millis();
  if ((uint32_t)(now - lastControlMs) >= CONTROL_PERIOD_MS) {
    float dt = (now - lastControlMs) / 1000.0f;
    lastControlMs = now;
    // After a long pause, step the gait by a small amount only.
    if (dt > 0.25f) {
      dt = 0.25f;
    }

    LegAngles joints[6];
    gaitUpdate(dt, command, gait, joints);
    if (mountPose) {
      for (uint8_t i = 0; i < 6; i++) {
        joints[i] = { 0.0f, 0.0f, 0.0f };
      }
    }
    writeJoints(joints);
  }
}
