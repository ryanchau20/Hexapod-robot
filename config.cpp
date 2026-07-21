#include "config.h"

uint8_t boardForServo(uint8_t leg, uint8_t joint) {
  return (uint8_t)((leg * 3 + joint) / 16);
}

uint8_t channelForServo(uint8_t leg, uint8_t joint) {
  return (uint8_t)((leg * 3 + joint) % 16);
}

// One row per leg, then coxa, femur, tibia. Start with dir = 1 and trim = 0.
// If a joint turns the wrong way, flip its dir. If it does not sit level at
// rest, adjust its trimDeg.
const ServoCal SERVO_CAL[6][3] = {
  // leg 0: front, +z side
  { { 1, 0.0f }, { 1, 0.0f }, { 1, 0.0f } },
  // leg 1: middle, +z side
  { { 1, 0.0f }, { 1, 0.0f }, { 1, 0.0f } },
  // leg 2: rear, +z side
  { { 1, 0.0f }, { 1, 0.0f }, { 1, 0.0f } },
  // leg 3: front, -z side
  { { 1, 0.0f }, { 1, 0.0f }, { 1, 0.0f } },
  // leg 4: middle, -z side
  { { 1, 0.0f }, { 1, 0.0f }, { 1, 0.0f } },
  // leg 5: rear, -z side
  { { 1, 0.0f }, { 1, 0.0f }, { 1, 0.0f } },
};
