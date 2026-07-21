#include "gait.h"
#include <math.h>
#include "config.h"

static float frac(float v) {
  return v - floorf(v);
}

// Rest foot positions in the body frame. They come from the forward
// kinematics at zero angles, so they are only written in one place.
static float restFeet[6][2];
static bool restFeetReady = false;

static void loadRestFeet() {
  if (restFeetReady) {
    return;
  }
  LegAngles zero = { 0.0f, 0.0f, 0.0f };
  for (uint8_t i = 0; i < 6; i++) {
    float y;
    legFK(i, zero, restFeet[i][0], y, restFeet[i][1]);
  }
  restFeetReady = true;
}

static void setRest(LegAngles &a) {
  a.coxaDeg = 0.0f;
  a.femurDeg = 0.0f;
  a.kneeDeg = 0.0f;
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
  // scale with amp, so the feet always slide back to the rest pose.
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
  st.phase = frac(st.phase + dtSeconds * 1000.0f / period);

  loadRestFeet();

  // How far the body moves in one whole cycle.
  float strideX = cmd.x * GAIT_STRIDE_MM;
  float strideZ = cmd.z * GAIT_STRIDE_MM;
  float sweep = cmd.turn * GAIT_TURN_DEG * PI / 180.0f;

  for (uint8_t i = 0; i < 6; i++) {
    // Tripod gait: legs 0, 2 and 4 move together, and legs 1, 3 and 5 are
    // half a cycle behind them.
    float offset = (i & 1) ? 0.5f : 0.0f;
    float p = frac(st.phase + offset);

    float travel;   // -0.5 is the front of the step, +0.5 is the back
    float lift;     // height of the foot, in mm
    if (p < GAIT_DUTY) {
      // Stance: the foot stays on the ground and slides back.
      float u = p / GAIT_DUTY;
      travel = u - 0.5f;
      lift = 0.0f;
    } else {
      // Swing: the foot lifts and comes back to the front.
      float s = (p - GAIT_DUTY) / (1.0f - GAIT_DUTY);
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
    float targetY = GROUND_Y_MM + st.amp * lift;

    LegAngles solved;
    if (legIK(i, targetX, targetY, targetZ, solved)) {
      st.last[i] = solved;
    }
    // If the target was out of reach, keep the last good angle.
    out[i] = st.last[i];
  }
}
