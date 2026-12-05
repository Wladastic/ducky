// Music -> groove (19.11.). The head's INMP441 hears music, its BeatTracker (cam/beat.h) finds tempo and beat phase and
// sends them over the UART link; dance_pose() here turns the beat into head and body commands for the walk policy (the
// groove walk, xgoduck_rl tasks/xgoduck_groove.py, was trained with exactly these moves), so he bobs to the music while
// walking or standing. Plain C++ (no Arduino).
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

namespace groove {

// ── the Dance task's moves (xgoduck_mf90_tricks.dance_pose), driven by the beat count ──
static float hash(float a, float b) { float v = sinf(a * 12.9898f + b * 78.233f) * 43758.5453f; return fabsf(v - floorf(v)); }

// head[4]: neck_pitch, head_pitch, head_yaw, head_roll; body[6]: x, y, z, roll, pitch, yaw (deltas from HOME)
static void dance_pose(float seed, double beat, float head[4], float body[6]) {
  const int MOVES = 6;
  auto move = [&](float bar, float h[4], float b[6]) {
    memset(h, 0, 4 * sizeof(float)); memset(b, 0, 6 * sizeof(float));
    int m = (int)floorf(hash(seed, bar) * MOVES);
    float a = 0.6f + 0.4f * hash(seed + 0.5f, bar);
    float dip = 0.5f - 0.5f * cosf(2 * M_PI * beat), side = sinf(M_PI * beat);
    if (m == 0) { b[2] += -0.025f * a * dip; h[0] += 0.15f * a * sinf(2 * M_PI * beat); }
    if (m == 1) { b[3] += 0.15f * a * side; h[3] += -0.2f * a * side; h[2] += 0.3f * a * side; }
    if (m == 2) { h[0] += 0.35f * a * dip; h[1] += -0.3f * a * dip; b[2] += -0.01f * a * dip; }
    if (m == 3) { h[2] += 0.7f * a * sinf(M_PI * beat / 2); b[4] += 0.08f * a * side; }
    if (m == 4) { b[2] += -0.02f * a * dip; b[3] += 0.1f * a * side; h[2] += 0.3f * a * side; }
  };
  float bar = floorf(beat / 4.0);
  float h1[4], b1[6], h0[4], b0[6];
  move(bar, h1, b1); move(bar - 1, h0, b0);
  float w = fminf(fmaxf((float)((beat - 4.0 * bar) / 0.5), 0.0f), 1.0f);
  for (int k = 0; k < 4; k++) head[k] = w * h1[k] + (1 - w) * h0[k];
  for (int k = 0; k < 6; k++) body[k] = w * b1[k] + (1 - w) * b0[k];
}

// walking: the groove walk was trained with head x 0.8 and body x 0.7, x/y/yaw of the body zero
static void walk_groove(float seed, double beat, float head[4], float body[6]) {
  dance_pose(seed, beat, head, body);
  for (int k = 0; k < 4; k++) head[k] *= 0.8f;
  for (int k = 0; k < 6; k++) body[k] *= 0.7f;
  body[0] = body[1] = body[5] = 0;
}

}  // namespace groove
