#include "gait.h"
#include <math.h>
#include "config.h"

static float frac(float v) {
  return v - floorf(v);
}

// Foot positions of the stance in the body frame. They come from the forward
// kinematics at the STANCE_ angles, so they are only written in one place.
static float restFeet[6][3];
static bool restFeetReady = false;

static void loadRestFeet() {
  if (restFeetReady) {
    return;
  }
  LegAngles stance = { 0.0f, STANCE_FEMUR_DEG, STANCE_KNEE_DEG };
  for (uint8_t i = 0; i < 6; i++) {
    legFK(i, stance, restFeet[i][0], restFeet[i][2], restFeet[i][1]);
  }
  restFeetReady = true;
}

static void setRest(LegAngles &a) {
  a.coxaDeg = 0.0f;
  a.femurDeg = STANCE_FEMUR_DEG;
  a.kneeDeg = STANCE_KNEE_DEG;
}

void gaitReset(GaitState &st) {
  st.phase = 0.0f;
  st.amp = 0.0f;
  for (uint8_t i = 0; i < 6; i++) {
    setRest(st.last[i]);
  }
}

void gaitUpdate(float dtSeconds, const WalkCommand &cmd, GaitState &st, LegAngles out[6]) {
  bool moving = fabsf(cmd.x) + fabsf(cmd.z) + fabsf(cmd.turn) > 0.001f;

  // Fade motion in when a key starts and out when it stops. The foot offsets
  // scale with amp, so the feet always slide back to the stance.
  float rampStep = dtSeconds * 1000.0f / GAIT_RAMP_MS;
  if (moving) {
    st.amp += rampStep;
  } else {
    st.amp -= rampStep;
  }
  if (st.amp < 0.0f) {
    st.amp = 0.0f;
  }
  if (st.amp > 1.0f) {
    st.amp = 1.0f;
  }

  if (st.amp <= 0.0f) {
    for (uint8_t i = 0; i < 6; i++) {
      setRest(st.last[i]);
      out[i] = st.last[i];
    }
    return;
  }

  float period = (cmd.periodMs > 1.0f) ? cmd.periodMs : GAIT_PERIOD_MS;
  float duty = GAIT_DUTY;
  if (st.wave) {
    period *= WAVE_SLOWER;
    duty = WAVE_DUTY;
  }
  st.phase = frac(st.phase + dtSeconds * 1000.0f / period);

  loadRestFeet();

  // How far the body moves while one foot is on the ground.
  float strideX = cmd.x * GAIT_STRIDE_MM;
  float strideZ = cmd.z * GAIT_STRIDE_MM;
  float sweep = cmd.turn * GAIT_TURN_DEG * PI / 180.0f;

  for (uint8_t i = 0; i < 6; i++) {
    // Tripod gait: legs 0, 2 and 4 move together, and legs 1, 3 and 5 are
    // half a cycle behind them.
    // Wave gait: one foot after the other, rear to front, right side then left.
    float offset = st.wave ? (i < 3 ? 2 - i : 8 - i) / -6.0f : (i & 1) ? 0.5f : 0.0f;
    float p = frac(st.phase + offset);

    float travel;   // -0.5 is the front of the step, +0.5 is the back
    float lift;     // height of the foot, in mm
    if (p < duty) {
      // Stance: the foot stays on the ground and slides back.
      float u = p / duty;
      travel = u - 0.5f;
      lift = 0.0f;
    } else {
      // Swing: the foot lifts and comes back to the front.
      float s = (p - duty) / (1.0f - duty);
      travel = 0.5f - s;
      lift = GAIT_LIFT_MM * sinf(PI * s);
    }

    float restX = restFeet[i][0];
    float restZ = restFeet[i][1];

    // When the body turns, a foot on the ground turns the other way in the
    // body frame.
    float ang = -travel * sweep;
    float ca = cosf(ang);
    float sa = sinf(ang);
    float rotX = restX * ca + restZ * sa;
    float rotZ = -restX * sa + restZ * ca;

    float targetX = restX + st.amp * ((rotX - restX) - travel * strideX);
    float targetZ = restZ + st.amp * ((rotZ - restZ) - travel * strideZ);
    float targetY = restFeet[i][2] + st.amp * lift;

    LegAngles solved;
    if (legIK(i, targetX, targetY, targetZ, solved)) {
      st.last[i] = solved;
    }
    // If the target was out of reach, keep the last good angle.
    out[i] = st.last[i];
  }
}
