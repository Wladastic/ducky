// Policies on the trunk: walk and StandUp (19.11.), observation exactly as in the sim (tools/export_walk.py), int8
// networks, 50 Hz in their own task on core 1. Both have the same layout; the active one's weights are copied into
// one internal-RAM buffer when it starts. Included by trunk.ino after the servo/IMU globals.
// After a fall while walking he gets up with the StandUp policy and walks on (auto_standup, /api/standup).
//
// Mounting of the MPU-6050: IMU_MAP says which chip axis (1 = x, 2 = y, 3 = z, negative = flipped) is the trunk's
// x (forward), y (left), z (up). Check on the real duck: standing level, /api/status "gravity_trunk" must read
// about (0, 0, -1); nose down -> x goes negative... set it with /api/imu_map?x=1&y=2&z=3 (stored).
#pragma once
#include "policy_walk.h"
#include "policy_standup.h"

static void brain_head_commands(float head[4]);  // brain.h

struct Net {
  const char *name;
  const int *dims;
  const char *const *joints;
  const float *offset, *lo, *hi, *mean, *scale, *s[4], *b[4];
  const int8_t *w[4];
  const float *test_obs[2], *test_out[2];
};
static const Net NET_WALK = {"walk", WALK_DIMS, WALK_JOINTS, WALK_OFFSET, WALK_LO, WALK_HI, WALK_MEAN, WALK_SCALE,
                             {WALK_S0, WALK_S1, WALK_S2, WALK_S3}, {WALK_B0, WALK_B1, WALK_B2, WALK_B3},
                             {WALK_W0, WALK_W1, WALK_W2, WALK_W3}, {WALK_TEST_OBS0, WALK_TEST_OBS1}, {WALK_TEST_OUT0, WALK_TEST_OUT1}};
static const Net NET_STANDUP = {"standup", STANDUP_DIMS, STANDUP_JOINTS, STANDUP_OFFSET, STANDUP_LO, STANDUP_HI, STANDUP_MEAN,
                                STANDUP_SCALE, {STANDUP_S0, STANDUP_S1, STANDUP_S2, STANDUP_S3},
                                {STANDUP_B0, STANDUP_B1, STANDUP_B2, STANDUP_B3}, {STANDUP_W0, STANDUP_W1, STANDUP_W2, STANDUP_W3},
                                {STANDUP_TEST_OBS0, STANDUP_TEST_OBS1}, {STANDUP_TEST_OUT0, STANDUP_TEST_OUT1}};
static const Net *net = &NET_WALK;  // the one in the RAM buffer
static int8_t *net_ram = nullptr;
static size_t net_ram_size = 0;

static const int WALK_OBS = 113, WALK_ACT = 14, HIST = 5;
static int8_t imu_map[3] = {1, 2, 3};
static int walk_servo[WALK_ACT];           // policy joint -> index in JOINTS (same order in both policies)
static const int8_t *wq[4];                // int8 weights of the active net (internal RAM if it fits)
static volatile bool standing_up = false;  // StandUp policy running
static volatile bool auto_standup = true;  // after a fall while walking: get up and walk on
static bool walk_after_standup = false;
static float wbuf[2][512];
static float hist_gyro[HIST][3], hist_grav[HIST][3], hist_act[HIST][WALK_ACT];
static float last_act[WALK_ACT];
static volatile bool walking = false;
static volatile float cmd_vx = 0, cmd_vy = 0, cmd_wz = 0;
static volatile uint32_t cmd_at = 0;       // commands older than 1 s count as stop (lost Wi-Fi)
static float walk_ms = 0;                  // inference time
static String walk_stop_reason = "";
static float grav_trunk[3], gyro_trunk[3];

static void map_imu() {
  for (int k = 0; k < 3; k++) {
    int a = abs(imu_map[k]) - 1, s = imu_map[k] > 0 ? 1 : -1;
    gyro_trunk[k] = s * gyro[a];
    grav_trunk[k] = s * grav[a];
  }
}

static void layer(int k, const float *in, float *o) {
  const int ni = net->dims[k], no = net->dims[k + 1];
  const float *s = net->s[k], *b = net->b[k];
  for (int r = 0; r < no; r++) {
    const int8_t *row = wq[k] + r * ni;
    float acc = 0;
    for (int i = 0; i < ni; i++) acc += row[i] * in[i];
    float v = acc * s[r] + b[r];
    o[r] = (k < 3) ? (v > 0 ? v : expm1f(v)) : v;
  }
}

static void walk_forward(const float *obs, float *out) {
  float *in = wbuf[0], *o = wbuf[1];
  for (int i = 0; i < WALK_OBS; i++) in[i] = (obs[i] - net->mean[i]) * net->scale[i];
  for (int k = 0; k < 4; k++) { layer(k, in, o); float *t = in; in = o; o = t; }
  memcpy(out, in, WALK_ACT * sizeof(float));
}

static void walk_build_obs(float *obs) {
  int n = 0;
  for (int h = 0; h < HIST; h++) for (int k = 0; k < 3; k++) obs[n++] = hist_gyro[h][k];
  for (int h = 0; h < HIST; h++) for (int k = 0; k < 3; k++) obs[n++] = hist_grav[h][k];
  for (int h = 0; h < HIST; h++) for (int j = 0; j < WALK_ACT; j++) obs[n++] = hist_act[h][j];
  bool fresh = millis() - cmd_at < 1000 && net == &NET_WALK;
  obs[n++] = fresh ? cmd_vx : 0; obs[n++] = fresh ? cmd_vy : 0; obs[n++] = fresh ? cmd_wz : 0;
  float head[4] = {0, 0, 0, 0}, body[6] = {0, 0, 0, 0, 0, 0};
  if (net == &NET_WALK) { brain_head_commands(head); groove_commands(head, body); }  // looking around, bobbing to music
  for (int k = 0; k < 4; k++) obs[n++] = head[k];
  for (int k = 0; k < 6; k++) obs[n++] = body[k];
}

static void push(float (*h)[3], const float *v, bool fill) {
  if (fill) { for (int i = 0; i < HIST; i++) memcpy(h[i], v, 3 * sizeof(float)); return; }
  memmove(h[0], h[1], (HIST - 1) * 3 * sizeof(float));
  memcpy(h[HIST - 1], v, 3 * sizeof(float));
}

static void walk_targets(const float *act) {
  for (int j = 0; j < WALK_ACT; j++) {
    float rad = constrain(net->offset[j] + act[j], net->lo[j], net->hi[j]);
    int i = walk_servo[j];
    current_deg[i] = target_deg[i] = rad * RAD_TO_DEG;
    active[i] = true;
    servo_out(i);
  }
}

static void walk_step(bool first) {
  map_imu();
  push(hist_gyro, gyro_trunk, first);
  push(hist_grav, grav_trunk, first);
  if (first) { memset(hist_act, 0, sizeof(hist_act)); memset(last_act, 0, sizeof(last_act)); }
  else { memmove(hist_act[0], hist_act[1], (HIST - 1) * WALK_ACT * sizeof(float)); memcpy(hist_act[HIST - 1], last_act, sizeof(last_act)); }
  static float obs[WALK_OBS], act[WALK_ACT];
  walk_build_obs(obs);
  uint32_t t0 = micros();
  walk_forward(obs, act);
  walk_ms = (micros() - t0) / 1000.0f;
  memcpy(last_act, act, sizeof(act));
  walk_targets(act);
}

static void use_net(const Net *n) {  // copy its weights into the RAM buffer (one policy runs at a time)
  net = n;
  for (int k = 0, off = 0; k < 4; k++) {
    size_t sz = (size_t)n->dims[k] * n->dims[k + 1];
    if (net_ram) { memcpy(net_ram + off, n->w[k], sz); wq[k] = net_ram + off; off += sz; }
    else wq[k] = n->w[k];
  }
}

static void walk_stop(const char *why) {
  walking = false;
  walk_stop_reason = why;
  Log.printf("walk stopped: %s\n", why);
}

static void standup_start(bool then_walk) {
  walking = false;
  use_net(&NET_STANDUP);
  walk_after_standup = then_walk;
  standing_up = true;
  Log.println("standing up");
}

// 50 Hz control task (core 1, above loop()): IMU, servo ramps, and the active policy
static void control_task(void *) {
  TickType_t wake = xTaskGetTickCount();
  bool was_running = false;
  uint32_t fallen_since = 0, upright_since = 0, standup_since = 0;
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(LOOP_MS));
    imu_update();
    map_imu();
    if (walking && net != &NET_WALK) use_net(&NET_WALK);
    if (walking || standing_up) {
      if (!was_running) standup_since = millis();
      walk_step(!was_running);
      ramp_servos(LOOP_MS / 1000.0f);  // the joints outside the policy (beak) still follow their targets
      was_running = true;
      bool down = grav_trunk[2] > -0.64f;  // tilted more than ~50 deg
      if (walking) {
        if (!down) fallen_since = 0;
        else if (!fallen_since) fallen_since = millis();
        else if (millis() - fallen_since > 500) {
          fallen_since = 0;
          say("ouch");
          if (auto_standup) { walk_stop("fell over, getting up"); standup_start(true); was_running = false; }
          else { walk_stop("fell over"); all_off(); }
        }
      } else {  // standing up: done when level for 1.5 s; give up after 20 s
        bool level = grav_trunk[2] < -0.906f;  // within 25 deg
        if (!level) upright_since = 0;
        else if (!upright_since) upright_since = millis();
        if (upright_since && millis() - upright_since > 1500) {
          standing_up = false; upright_since = 0; was_running = false;
          use_net(&NET_WALK);
          if (walk_after_standup) { walk_stop_reason = ""; walking = true; Log.println("up again, walking"); }
          else { all_home(); Log.println("up again"); }
          say("proud");
        } else if (millis() - standup_since > 20000) {
          standing_up = false; was_running = false; all_off(); use_net(&NET_WALK);
          walk_stop_reason = "could not get up"; Log.println("could not get up"); say("sad");
        }
      }
    } else {
      was_running = false;
      ramp_servos(LOOP_MS / 1000.0f);
    }
  }
}

static bool net_selftest(const Net *n) {
  use_net(n);
  float out[WALK_ACT], worst = 0;
  for (int t = 0; t < 2; t++) {
    walk_forward(n->test_obs[t], out);
    for (int j = 0; j < WALK_ACT; j++) worst = fmaxf(worst, fabsf(out[j] - n->test_out[t][j]));
  }
  uint32_t t0 = micros();
  for (int r = 0; r < 10; r++) walk_forward(n->test_obs[0], out);
  walk_ms = (micros() - t0) / 10000.0f;
  Log.printf("%s policy: max error vs PC %.1e, %.1f ms per step\n", n->name, worst, walk_ms);
  return worst < 1e-3f;
}

static void walk_init() {
  for (int j = 0; j < WALK_ACT; j++) {
    walk_servo[j] = joint_index(WALK_JOINTS[j]);
    if (strcmp(WALK_JOINTS[j], STANDUP_JOINTS[j])) Log.printf("WARNING: joint order differs at %d\n", j);
  }
  for (const Net *n : {&NET_WALK, &NET_STANDUP}) {
    size_t total = 0;
    for (int k = 0; k < 4; k++) total += (size_t)n->dims[k] * n->dims[k + 1];
    net_ram_size = total > net_ram_size ? total : net_ram_size;
  }
  net_ram = (int8_t *)heap_caps_malloc(net_ram_size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  const char *where = "internal RAM";
  if (!net_ram) { net_ram = (int8_t *)ps_malloc(net_ram_size); where = "PSRAM"; }
  Log.printf("policy weights: %u KB buffer in %s\n", (unsigned)(net_ram_size / 1024), net_ram ? where : "flash");
  net_selftest(&NET_STANDUP);
  net_selftest(&NET_WALK);  // leaves the walk in the buffer
  xTaskCreatePinnedToCore(control_task, "control", 8192, nullptr, 5, nullptr, 1);
}
