#include "kinematics.h"
#include <math.h>

// Mount point and leg direction for each leg, in mm and degrees.
// Legs 0 to 2 are on the +z side. Legs 3 to 5 are on the -z side.
const LegGeometry LEG_GEOMETRY[6] = {
  {  127.0f,  59.0f,   45.0f },   // leg 0, front
  {  -14.0f,  73.0f,   90.0f },   // leg 1, middle
  { -127.0f,  59.0f,  135.0f },   // leg 2, rear
  {  127.0f, -59.0f,  -45.0f },   // leg 3, front
  {  -14.0f, -73.0f,  -90.0f },   // leg 4, middle
  { -127.0f, -59.0f, -135.0f },   // leg 5, rear
};

static float clampf(float v, float lo, float hi) {
  if (v < lo) {
    return lo;
  }
  if (v > hi) {
    return hi;
  }
  return v;
}

bool legIK(uint8_t leg, float footX, float footY, float footZ, LegAngles &out) {
  if (leg > 5) {
    return false;
  }
  const LegGeometry &g = LEG_GEOMETRY[leg];

  // Turn the foot target into the leg's own frame.
  float phi = g.azimuthDeg * PI / 180.0f;
  float c = cosf(phi);
  float s = sinf(phi);
  float dx = footX - g.mountX;
  float dz = footZ - g.mountZ;
  float rx = dx * c + dz * s;
  float ry = footY;
  float rz = -dx * s + dz * c;

  // Coxa yaw. The foot sits to the side of the leg plane, so take that
  // side offset out before working out the angle.
  float rr = rx * rx + rz * rz - FOOT_OFFSET_Z_MM * FOOT_OFFSET_Z_MM;
  if (rr < 0.0f) {
    rr = 0.0f;
  }
  float x = sqrtf(rr);
  float q1 = atan2f(-rz, rx) + atan2f(FOOT_OFFSET_Z_MM, x);

  // Femur and tibia form a two-link arm in the leg plane. The two joints and
  // the target make a triangle, so the cosine rule gives the angles.
  float u = x - COXA_REACH_MM;
  float w = ry - COXA_RISE_MM;
  float d = sqrtf(u * u + w * w);
  float dMin = fabsf(TIBIA_LEN_MM - FEMUR_LEN_MM);
  float dMax = FEMUR_LEN_MM + TIBIA_LEN_MM;
  if (d > dMax || d < dMin) {
    return false;
  }

  float cosAlpha = (FEMUR_LEN_MM * FEMUR_LEN_MM + d * d - TIBIA_LEN_MM * TIBIA_LEN_MM)
                   / (2.0f * FEMUR_LEN_MM * d);
  cosAlpha = clampf(cosAlpha, -1.0f, 1.0f);
  float gamma = atan2f(w, u);
  float alpha = acosf(cosAlpha);
  // The knee-up branch is the one that matches the rest pose.
  float theta2 = gamma + alpha;
  float theta3 = atan2f(w - FEMUR_LEN_MM * sinf(theta2), u - FEMUR_LEN_MM * cosf(theta2));

  // Report the angles from the rest pose, not from straight ahead.
  out.coxaDeg = q1 * 180.0f / PI;
  out.femurDeg = theta2 * 180.0f / PI - FEMUR_REST_DEG;
  out.kneeDeg = (theta3 - theta2) * 180.0f / PI - KNEE_REST_DEG;
  return true;
}

void legFK(uint8_t leg, const LegAngles &angles, float &footX, float &footY, float &footZ) {
  if (leg > 5) {
    leg = 0;
  }
  const LegGeometry &g = LEG_GEOMETRY[leg];

  float q1 = angles.coxaDeg * PI / 180.0f;
  float theta2 = (FEMUR_REST_DEG + angles.femurDeg) * PI / 180.0f;
  float theta3 = theta2 + (KNEE_REST_DEG + angles.kneeDeg) * PI / 180.0f;

  // Foot position in the leg plane first.
  float x = COXA_REACH_MM + FEMUR_LEN_MM * cosf(theta2) + TIBIA_LEN_MM * cosf(theta3);
  float y = COXA_RISE_MM + FEMUR_LEN_MM * sinf(theta2) + TIBIA_LEN_MM * sinf(theta3);
  float z = FOOT_OFFSET_Z_MM;

  // Turn the leg by the coxa yaw, then move it out to the mount point.
  float x1 = x * cosf(q1) + z * sinf(q1);
  float z1 = -x * sinf(q1) + z * cosf(q1);
  float phi = g.azimuthDeg * PI / 180.0f;
  float c = cosf(phi);
  float s = sinf(phi);
  footX = g.mountX + x1 * c - z1 * s;
  footY = y;
  footZ = g.mountZ + x1 * s + z1 * c;
}
