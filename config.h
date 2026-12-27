// Settings for the hexapod controller: wiring, calibration and tuning.
#pragma once
#include <Arduino.h>

// ---- Serial keyboard ----
#define SERIAL_BAUD 115200

// ---- PCA9685 servo boards ----
#define PCA_COUNT 2
#define PCA_ADDR_0 0x40      // board 0: A0, A1 and A2 are open
#define PCA_ADDR_1 0x41      // board 1: A0 is tied to VCC, A1 and A2 are open
#define PCA_PWM_HZ 50        // servo frame rate

// ---- Servo outputs ----
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2500
#define SERVO_CENTER_US 1500
#define SERVO_TRAVEL_DEG 180.0f
// Software joint stops, measured from the rest pose.
#define JOINT_MIN_DEG -75.0f
#define JOINT_MAX_DEG 75.0f

// ---- Stance ----
// Joint angles while standing and in the middle of a step, measured from the CAD
// rest pose. With 0 and 0 a foot is 55 mm out from its femur servo. With these it
// is 30 mm out, and the body is 5 mm higher, so the servo carries about half.
#define STANCE_FEMUR_DEG -11.5f
#define STANCE_KNEE_DEG -15.0f

// ---- Gait ----
#define GAIT_DUTY 0.5f           // share of one cycle a foot stays on the ground
#define WAVE_DUTY 0.8333333f     // the same for the wave gait: one foot in the air at a time
#define WAVE_SLOWER 3.0f         // the wave gait takes this many times longer for a cycle
#define GAIT_PERIOD_MS 800.0f    // one full step cycle at start
#define GAIT_PERIOD_MIN_MS 400.0f
#define GAIT_PERIOD_MAX_MS 1600.0f
#define GAIT_STRIDE_MM 50.0f     // how far a foot moves on the ground in one step
#define GAIT_LIFT_MM 30.0f       // how high a foot lifts in swing
#define GAIT_TURN_DEG 12.0f      // how far the body turns in one step
#define GAIT_RAMP_MS 300.0f      // time to fade motion in, and back out

// ---- Control loop ----
#define CONTROL_PERIOD_MS 20     // 50 Hz: update the gait, then the servos

// A servo is picked by leg (0 to 5) and joint (0 coxa, 1 femur, 2 tibia).
// Servo number = leg * 3 + joint. Board 0 (0x40) takes servos 0 to 15, so
// legs 0 to 4 plus leg 5's coxa. Board 1 (0x41) takes servos 16 and 17:
// leg 5's femur and tibia.
uint8_t boardForServo(uint8_t leg, uint8_t joint);
uint8_t channelForServo(uint8_t leg, uint8_t joint);

// Calibration for one servo.
// dir is 1 or -1. Use -1 if the joint turns the wrong way.
// trimDeg shifts the rest angle, in degrees.
// The angle sent is trimDeg + dir * jointAngle.
struct ServoCal {
  int8_t dir;
  float trimDeg;
};
extern const ServoCal SERVO_CAL[6][3];   // [leg][0 coxa, 1 femur, 2 tibia]
