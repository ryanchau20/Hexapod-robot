// Tripod and wave gait: turn the walk command into six foot targets and leg angles.
#pragma once
#include "kinematics.h"

struct WalkCommand {
  float x;          // -1..1, +1 walks toward body +x (forward)
  float z;          // -1..1, +1 walks toward body +z (right)
  float turn;       // -1..1, +1 turns left (positive yaw about +y)
  float periodMs;   // stride cycle time, milliseconds
};

struct GaitState {
  float phase;            // 0..1 through one stride cycle
  float amp;              // 0..1 motion ramp; 0 = standing at rest
  bool wave;              // false: tripod, three feet down. true: wave, five feet down
  LegAngles last[6];      // last good angles per leg
};

// Stop the gait and put all legs at the stance (STANCE_ values in config.h).
void gaitReset(GaitState &st);

// Advance the gait by dtSeconds, then fill out[] with the six leg angles.
void gaitUpdate(float dtSeconds, const WalkCommand &cmd, GaitState &st, LegAngles out[6]);
