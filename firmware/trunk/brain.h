// Ducky's brain (19.11.): a little pet that explores, plays, greets, dances and sleeps on its own.
// Off by default: /api/brain?on=1 or serial `brain on`. Runs at 10 Hz from loop(); included after walk.h.
//
// Moods: energy (drops while active, recovers asleep), joy (up with play, greetings, music; down after falls),
// boredom per thing (toy, person: 1 after a visit, gone after 40 s).
// Modes:
//   idle     stands (walk policy, no twist) and fools around: looks around, tilts the head, pecks, wiggles,
//            clacks the beak, chirps, hums a little dance; after 6-15 s: dance (music), sleep (tired) or explore
//   explore  the pet policy drives (claude-lab/xgoduck-explorer pet_env.py: ToF readings + camera detections ->
//            forward, turn, head yaw); a toy close and centred -> play, a person in front -> greet; 30-90 s
//   play     a few seconds: pecks at the toy, happy sounds, a wiggle
//   greet    stops, looks up at the person, greets, nods
//   dance    music heard: stands and grooves to the beat (groove.h), sings now and then; walks on when it stops
//   sleep    stands still, snores; wakes up rested (or when it gets loud)
// Falls are handled by the control task (StandUp policy, then he walks on); the brain waits meanwhile.
// His map of things: dead reckoning (walk command x 0.9 forward, IMU yaw rate) gives a rough pose; a toy the camera sees
// is put where its apparent size says (toys taken as 7 cm), merged within 40 cm, marked once played with (/api/things).
// It drifts (no wheel odometry), so it is a memory of "there was something over there", not a floor plan.
#pragma once
#include "policy_pet.h"

enum BrainMode { B_OFF, B_IDLE, B_EXPLORE, B_PLAY, B_GREET, B_DANCE, B_SLEEP };
static const char *BRAIN_NAMES[] = {"off", "idle", "explore", "play", "greet", "dance", "sleep"};
static volatile BrainMode brain_mode = B_OFF;
static uint32_t brain_since = 0, brain_until = 0;
static float energy = 1.0f, joy = 0.6f, bored[2] = {0, 0};
static float brain_head[4] = {0, 0, 0, 0};  // head command for the walk policy (deltas from HOME, rad)
static int trick = -1;
static uint32_t trick_t0 = 0, last_sound = 0, music_lost = 0;

static float head_yaw_now() { int i = joint_index("head_yaw"); return i >= 0 ? current_deg[i] * DEG_TO_RAD : 0; }

// ── his map of things ──
struct Thing { float x, y; uint16_t seen; bool played; char kind; };
static Thing things[24];
static int n_things = 0;
static float pose_x = 0, pose_y = 0, pose_yaw = 0;
static void odometry(float dt) {
  pose_yaw += gyro_trunk[2] * dt;
  if (walking && millis() - cmd_at < 1000 && cmd_vx > 0.1f) {
    pose_x += 0.9f * cmd_vx * cosf(pose_yaw) * dt;
    pose_y += 0.9f * cmd_vx * sinf(pose_yaw) * dt;
  }
}
static void remember(char kind, float bearing, float size) {  // bearing: + = left (rad)
  float dist = 0.07f / fmaxf(size, 0.02f), a = pose_yaw + head_yaw_now() + bearing;
  float x = pose_x + dist * cosf(a), y = pose_y + dist * sinf(a);
  for (int i = 0; i < n_things; i++)
    if (things[i].kind == kind && hypotf(things[i].x - x, things[i].y - y) < 0.4f) {
      uint16_t n = ++things[i].seen;
      things[i].x += (x - things[i].x) / n; things[i].y += (y - things[i].y) / n;
      return;
    }
  if (n_things < 24) { things[n_things++] = {x, y, 1, false, kind}; Log.printf("brain: found a %s at %.2f %.2f\n", kind == 't' ? "toy" : "person", x, y); }
}
static void played_here() {
  for (int i = 0; i < n_things; i++) if (hypotf(things[i].x - pose_x, things[i].y - pose_y) < 0.5f) things[i].played = true;
}
static String things_json() {
  String s = "{\"pose\":[" + String(pose_x, 2) + "," + String(pose_y, 2) + "," + String(pose_yaw, 2) + "],\"things\":[";
  for (int i = 0; i < n_things; i++)
    s += String(i ? "," : "") + "{\"kind\":\"" + (things[i].kind == 't' ? "toy" : "person") + "\",\"x\":" + String(things[i].x, 2) +
         ",\"y\":" + String(things[i].y, 2) + ",\"seen\":" + things[i].seen + ",\"played\":" + (things[i].played ? "true" : "false") + "}";
  return s + "]}";
}

// ── pet policy ──
static const int PET_OBS = 75, READINGS = 12;
static float tof_buf[READINGS][4];  // dist (m), valid, age (s), head yaw at the reading; [0] newest
static float cam_age[2] = {3, 3}, cam_bear[2] = {0, 0}, cam_size[2] = {0, 0};
static float pet_cmd[3] = {0, 0, 0};  // vx, wz, head yaw as commanded last step

static void pet_forward(const float *obs, float *out) {
  static float a[128], b[128];
  float in[PET_OBS];
  for (int i = 0; i < PET_OBS; i++) in[i] = fminf(fmaxf((obs[i] - PET_MEAN[i]) * PET_INV[i], -5.0f), 5.0f);
  const float *W[3] = {PET_W0, PET_W1, PET_W2}, *B[3] = {PET_B0, PET_B1, PET_B2};
  const float *x = in;
  float *y = a;
  for (int k = 0; k < 3; k++) {
    int ni = PET_DIMS[k], no = PET_DIMS[k + 1];
    float *dst = k == 2 ? out : y;
    for (int r = 0; r < no; r++) {
      float acc = B[k][r];
      const float *w = W[k] + r * ni;
      for (int i = 0; i < ni; i++) acc += w[i] * x[i];
      dst[r] = k < 2 ? (acc > 0 ? acc : expm1f(acc)) : tanhf(acc);
    }
    x = dst; y = (y == a) ? b : a;
  }
}


static void pet_sense(float dt) {  // called at 10 Hz: new ToF reading in front, camera from the head board
  for (int r = READINGS - 1; r > 0; r--) memcpy(tof_buf[r], tof_buf[r - 1], sizeof(tof_buf[0]));
  int mm = tof_ok[0] ? tof_mm[0] : -1;
  tof_buf[0][0] = mm < 0 ? 1.2f : mm / 1000.0f;
  tof_buf[0][1] = mm < 0 ? 0.0f : 1.0f;
  tof_buf[0][2] = 0;
  tof_buf[0][3] = head_yaw_now();
  for (int r = 1; r < READINGS; r++) tof_buf[r][2] += dt;
  for (int k = 0; k < 2; k++) {
    bool fresh = cam_det[k].ms && millis() - cam_det[k].ms < 150;
    if (fresh) {
      if (cam_age[k] > 0) remember(k == 0 ? 't' : 'p', -cam_det[k].bearing * 0.575f, cam_det[k].size);  // a new frame
      cam_age[k] = 0; cam_bear[k] = -cam_det[k].bearing; cam_size[k] = cam_det[k].size;  // image right = sim left-negative
    }
    else cam_age[k] += dt;
    bored[k] = fmaxf(bored[k] - dt / 40.0f, 0.0f);
  }
}

static void pet_step() {
  float obs[PET_OBS];
  int n = 0;
  for (int r = 0; r < READINGS; r++) {
    obs[n++] = tof_buf[r][0] / 1.2f; obs[n++] = tof_buf[r][1]; obs[n++] = fminf(tof_buf[r][2], 3.0f) / 3.0f;
    obs[n++] = sinf(tof_buf[r][3]); obs[n++] = cosf(tof_buf[r][3]);
  }
  obs[n++] = pet_cmd[0] / 0.25f; obs[n++] = pet_cmd[1] / 1.2f; obs[n++] = pet_cmd[2] / 0.6f;
  obs[n++] = head_yaw_now() / 0.6f; obs[n++] = gyro_trunk[2] / 1.2f;
  for (int k = 0; k < 2; k++) {
    bool seen = cam_age[k] < 0.15f;
    obs[n++] = seen; obs[n++] = cam_bear[k]; obs[n++] = fminf(cam_size[k], 1.5f);
    obs[n++] = fminf(cam_age[k], 3.0f) / 3.0f; obs[n++] = bored[k];
  }
  float a[3];
  pet_forward(obs, a);
  pet_cmd[0] = a[0] > 0 ? a[0] * 0.25f : a[0] * 0.15f;
  pet_cmd[1] = a[1] * 1.2f;
  pet_cmd[2] = a[2] * 0.6f;
}

static bool pet_selftest() {
  float out[3], worst = 0;
  const float *ins[2] = {PET_TEST_OBS0, PET_TEST_OBS1}, *outs[2] = {PET_TEST_OUT0, PET_TEST_OUT1};
  for (int t = 0; t < 2; t++) { pet_forward(ins[t], out); for (int j = 0; j < 3; j++) worst = fmaxf(worst, fabsf(out[j] - outs[t][j])); }
  Log.printf("pet policy: max error vs PC %.1e\n", worst);
  return worst < 1e-4f;
}

// ── helpers ──
static void drive(float vx, float wz) { cmd_vx = vx; cmd_vy = 0; cmd_wz = wz; cmd_at = millis(); }
static void head_cmd(float neck, float pitch, float yaw, float roll) { brain_head[0] = neck; brain_head[1] = pitch; brain_head[2] = yaw; brain_head[3] = roll; }
static void voice_now(const char *name, uint32_t min_gap_ms = 1500) {
  if (millis() - last_sound < min_gap_ms) return;
  last_sound = millis();
  say(name);
}
static void beak(float deg) { int i = joint_index("beak"); if (i >= 0) set_joint(i, deg); }
static void enter(BrainMode m, uint32_t ms) {
  brain_mode = m; brain_since = millis(); brain_until = millis() + ms; trick = -1;
  head_cmd(0, 0, 0, 0); drive(0, 0);
  Log.printf("brain: %s (energy %.2f, joy %.2f)\n", BRAIN_NAMES[m], energy, joy);
}
static uint32_t rnd(uint32_t lo, uint32_t hi) { return lo + esp_random() % (hi - lo + 1); }

// brain's head command into the walk policy (walk.h calls this before the groove)
static void brain_head_commands(float head[4]) {
  if (brain_mode == B_OFF) return;
  for (int k = 0; k < 4; k++) head[k] += brain_head[k];
}

// ── fooling around (idle tricks) ──
static void idle_trick(float t) {  // t: seconds into the trick; ends itself by setting trick = -1
  switch (trick) {
    case 0:  // look around
      head_cmd(0, 0.1f, 0.7f * sinf(t * 2.0f), 0);
      if (t < 0.1f) voice_now("curious");
      if (t > 3.2f) trick = -1;
      break;
    case 1:  // tilt the head, the other way, back
      head_cmd(0, 0.15f, 0, t < 1.0f ? 0.25f : t < 2.0f ? -0.25f : 0);
      if (t < 0.1f) voice_now("say:question:hm");
      if (t > 2.6f) trick = -1;
      break;
    case 2: {  // peck at the floor twice
      float p = fmaxf(sinf(t * 6.0f), 0.0f);
      head_cmd(0.35f * p, -0.3f * p, 0, 0);
      if (t < 0.1f || (t > 1.0f && t < 1.1f)) voice_now("peck", 300);
      if (t > 2.1f) trick = -1;
      break;
    }
    case 3:  // wiggle on the spot
      drive(0, t < 0.7f ? 1.0f : t < 1.4f ? -1.0f : 0);
      if (t < 0.1f) voice_now("chirp");
      if (t > 1.8f) trick = -1;
      break;
    case 4:  // beak clacks
      beak(((int)(t * 6)) % 2 ? 25 : 0);
      if (t < 0.1f) voice_now("chirp");
      if (t > 1.5f) { beak(0); trick = -1; }
      break;
    case 5: {  // hums a little bob without music
      float hb[4], bb[6];
      groove::walk_groove(3.0f, t * 110.0 / 60.0, hb, bb);
      head_cmd(hb[0], hb[1], hb[2], hb[3]);
      if (t < 0.1f) voice_now("sing");
      if (t > 4.5f) trick = -1;
      break;
    }
    default:  // grumble
      if (t < 0.1f) voice_now(joy < 0.4f ? "annoyed" : "coo");
      if (t > 1.5f) trick = -1;
  }
}

// ── 10 Hz ──
static void brain_tick() {
  static uint32_t last = millis();
  float dt = (millis() - last) / 1000.0f;
  last = millis();
  pet_sense(dt);
  odometry(dt);
  if (brain_mode == B_OFF) return;
  if (standing_up) { drive(0, 0); return; }               // the control task gets him up
  static uint32_t last_try = 0;
  if (!walking && !walk_pending) {  // gave up getting up, or someone stopped him: try again, or stand
    if (grav_trunk[2] > -0.64f) {   // lying
      if (millis() - last_try > 30000) { last_try = millis(); joy = fmaxf(joy - 0.2f, 0.0f); standup_start(true); }
      return;
    }
    all_home(); walk_pending = true;  // stand and hand over to the walk policy
  }
  uint32_t now = millis();
  bool music = beats.music;
  if (!music) { if (!music_lost) music_lost = now; } else music_lost = 0;
  bool active = brain_mode == B_EXPLORE || brain_mode == B_PLAY || brain_mode == B_DANCE;
  energy = fminf(fmaxf(energy + dt * (brain_mode == B_SLEEP ? 0.012f : active ? -0.0025f : -0.0006f), 0.0f), 1.0f);
  if (music) joy = fminf(joy + dt * 0.01f, 1.0f);

  switch (brain_mode) {
    case B_IDLE:
      drive(0, 0);
      if (trick < 0 && now - trick_t0 > rnd(1500, 4000)) { trick = esp_random() % 7; trick_t0 = now; }
      if (trick >= 0) idle_trick((now - trick_t0) / 1000.0f); else head_cmd(0, 0, 0, 0);
      if (music && energy > 0.15f) enter(B_DANCE, 600000);
      else if (now > brain_until && trick < 0) {
        if (energy < 0.2f) { voice_now("sleepy", 0); enter(B_SLEEP, 120000); }
        else enter(B_EXPLORE, rnd(30000, 90000));
      }
      break;
    case B_EXPLORE: {
      pet_step();
      drive(pet_cmd[0], pet_cmd[1]);
      head_cmd(0, 0, pet_cmd[2], 0);
      // a toy or a person in view that he is not bored of: steer to it on the camera bearing (the pet policy explores
      // but did not learn to approach, 19.11.); the person only up to greeting distance
      for (int k = 0; k < 2; k++) {
        if (cam_age[k] < 0.3f && bored[k] < 0.3f && cam_size[k] < (k == 0 ? 0.45f : 0.25f)) {
          float b = cam_bear[k] * 0.575f;  // rad, + = left
          bool too_close = tof_ok[0] && tof_mm[0] > 0 && tof_mm[0] < 120;
          drive(fabsf(b) < 0.35f && !(too_close && k == 1) ? 0.2f : 0.0f, fabsf(b) > 0.08f ? fminf(fmaxf(2.5f * b, -1.2f), 1.2f) : 0.0f);
          head_cmd(0, 0, fminf(fmaxf(b, -0.6f), 0.6f) * 0.5f, 0);
        }
      }
      bool toy_close = cam_age[0] < 0.3f && cam_size[0] > 0.45f && fabsf(cam_bear[0]) < 0.4f && bored[0] < 0.3f;
      bool person_front = cam_age[1] < 0.3f && cam_size[1] > 0.25f && fabsf(cam_bear[1]) < 0.3f && bored[1] < 0.3f;
      if (music && energy > 0.15f) enter(B_DANCE, 600000);
      else if (toy_close) { bored[0] = 1; joy = fminf(joy + 0.15f, 1.0f); played_here(); enter(B_PLAY, 3500); voice_now("happy", 0); }
      else if (person_front) { bored[1] = 1; joy = fminf(joy + 0.1f, 1.0f); enter(B_GREET, 3000); voice_now("greet", 0); }
      else if (now > brain_until || energy < 0.15f) enter(B_IDLE, rnd(6000, 15000));
      break;
    }
    case B_PLAY: {
      float t = (now - brain_since) / 1000.0f;
      float p = fmaxf(sinf(t * 7.0f), 0.0f);
      head_cmd(0.35f * p, -0.3f * p, 0, 0);
      drive(0, t > 2.2f && t < 3.0f ? 1.0f : 0);
      if (t > 1.0f && t < 1.1f) voice_now("peck", 0);
      if (t > 2.2f && t < 2.3f) voice_now("play", 0);
      if (now > brain_until) enter(B_EXPLORE, rnd(20000, 60000));
      break;
    }
    case B_GREET: {
      float t = (now - brain_since) / 1000.0f;
      head_cmd(-0.25f, 0.35f + 0.15f * sinf(t * 8.0f) * (t > 1.2f && t < 2.2f), 0, 0);  // looks up, nods
      drive(0, 0);
      if (now > brain_until) enter(B_EXPLORE, rnd(20000, 60000));
      break;
    }
    case B_DANCE:
      drive(0, 0);
      head_cmd(0, 0, 0, 0);  // the groove commands do the moves
      if (now - last_sound > rnd(8000, 14000)) voice_now(esp_random() % 3 ? "sing" : "wheee", 0);
      if (music_lost && now - music_lost > 3000) enter(B_IDLE, rnd(4000, 8000));
      else if (energy < 0.1f) { voice_now("sleepy", 0); enter(B_SLEEP, 120000); }
      break;
    case B_SLEEP:
      drive(0, 0);
      head_cmd(0.25f, -0.2f, 0, 0);  // head down
      if (now - last_sound > 9000) voice_now("snore", 0);
      if ((energy > 0.85f && now > brain_until) || (beats.level_avg > 0.05f && now - brain_since > 10000)) {
        voice_now("greet", 0); enter(B_IDLE, rnd(4000, 8000));
      }
      break;
    default: break;
  }
}

static void brain_set(bool on) {
  if (on && brain_mode == B_OFF) {
    if (!walking) { all_home(); walk_pending = true; }
    voice_now("greet", 0);
    enter(B_IDLE, rnd(4000, 8000));
  } else if (!on && brain_mode != B_OFF) {
    enter(B_IDLE, 0);
    brain_mode = B_OFF;
    head_cmd(0, 0, 0, 0); drive(0, 0); beak(0);
    Log.println("brain: off");
  }
}

static String brain_json() {
  return String("{\"mode\":\"") + BRAIN_NAMES[brain_mode] + "\",\"energy\":" + String(energy, 2) + ",\"joy\":" + String(joy, 2) +
         ",\"bored\":[" + String(bored[0], 2) + "," + String(bored[1], 2) + "],\"trick\":" + trick +
         ",\"pet_cmd\":[" + String(pet_cmd[0], 2) + "," + String(pet_cmd[1], 2) + "," + String(pet_cmd[2], 2) + "]}";
}
