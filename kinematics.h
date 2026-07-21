// Forward and inverse kinematics for the six hexapod legs.
// All lengths are in millimetres.
//
// Body frame: +x runs along the tray's long axis, +y points up, and +z is
// x cross y. The origin is the tray origin, and the hip yaw axes sit at y = 0.
// Leg frame: the origin is the leg mount. +x points out along the leg, +y
// points up, and +z is the axis the femur and knee joints turn about.
#pragma once
#include <Arduino.h>

// The CAD model is in centimetres, so one CAD unit is 10 mm.
// The real parts only fit at this scale. The tray is 29.5 units (295 mm) and
// holds an Arduino Mega (101.5 x 53.3 mm). The Mega sits at z = -5.5 units in
// the CAD, so one unit must be at least 8.7 mm for its 53.3 mm width to stay
// inside the tray walls. The coxa is 43 mm long, which fits an SG90 servo
// (22.8 x 12.2 x 22.5 mm). If your printed robot is a different size, change
// this number only.
#define MM_PER_MODEL_UNIT 10.0f

// Link sizes, taken from the CAD parts and scaled to mm.
#define COXA_REACH_MM (4.060f * MM_PER_MODEL_UNIT)      // hip yaw axis to femur pivot, along x
#define COXA_RISE_MM (2.230f * MM_PER_MODEL_UNIT)       // the same point, along y
#define FEMUR_LEN_MM (5.9351f * MM_PER_MODEL_UNIT)      // femur pivot to knee
#define TIBIA_LEN_MM (6.5177f * MM_PER_MODEL_UNIT)      // knee to foot, in the leg plane
#define FOOT_OFFSET_Z_MM (0.6408f * MM_PER_MODEL_UNIT)  // foot sits a little to the side of the leg plane
#define GROUND_Y_MM (-1.9374f * MM_PER_MODEL_UNIT)      // foot height at rest
#define FEMUR_REST_DEG 23.3254f                         // femur points up this much at rest
#define KNEE_REST_DEG -112.8111f                        // knee angle at rest (tibia minus femur)

// Joint angles, measured from the rest pose.
struct LegAngles {
  float coxaDeg;    // coxa yaw about +y; positive turns the leg left seen from above
  float femurDeg;   // femur pitch; positive lifts the femur
  float kneeDeg;    // knee bend; positive straightens the leg
};

// One entry per leg: where the hip sits on the tray and which way the leg
// points. The rest foot position is not stored here; legFK() gives it.
struct LegGeometry {
  float mountX;
  float mountZ;
  float azimuthDeg;
};
extern const LegGeometry LEG_GEOMETRY[6];

// Work out the joint angles that put one foot at a target point in the body
// frame. Returns false if the target is too far away or too close. On false,
// the output is left alone.
bool legIK(uint8_t leg, float footX, float footY, float footZ, LegAngles &out);

// Work out where one foot is in the body frame for the given joint angles.
void legFK(uint8_t leg, const LegAngles &angles, float &footX, float &footY, float &footZ);
