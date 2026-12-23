#include <Preferences.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <Wire.h>
#include <VL53L0X.h>
#include "config.h"

class LogTee : public Print {
 public:
  static const uint32_t CAP = 16384;
  char ring[CAP];
  volatile uint32_t total = 0;
  portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t *b, size_t n) override {
    Serial.write(b, n);
    portENTER_CRITICAL(&mux);
    for (size_t i = 0; i < n; i++) ring[(total + i) % CAP] = b[i];
    total += n;
    portEXIT_CRITICAL(&mux);
    return n;
  }
};
static LogTee Log;
static void console_exec(String line);

static uint32_t voice_seed = 1911;
static bool beak_talks = true;
static int beak_joint = -1;
static String head_sounds;
#include "groove.h"
struct HeadBeat {
  bool music = false;
  double beat_at = 0;
  float bpm_ = 0, conf = 0, level_avg = 0;
  uint32_t at = 0;
  float bpm() const { return bpm_; }
  double beat() const { return beat_at + (millis() - at) / 60000.0 * bpm_; }
};
static HeadBeat beats;
static volatile bool groove_on = true;
static float groove_seed = 7.0f;
static void groove_commands(float head[4], float body[6]) {
  if (!groove_on || !beats.music) return;
  float h[4], b[6];
  groove::walk_groove(groove_seed, beats.beat(), h, b);
  for (int k = 0; k < 4; k++) head[k] += h[k];
  (void)b;
}

static void say(const String &name) {
  String n = name;
  n.replace("\n", " ");
  Serial1.printf("voice %u %s\n", (unsigned)voice_seed, n.c_str());
}
static void play(const String &name) { Serial1.printf("play %s\n", name.c_str()); }
static bool head_has_sound(const String &name) { return ("," + head_sounds + ",").indexOf("," + name + ",") >= 0; }

static const float RAMP_DEG_S = 240.0f;
static const uint32_t LOOP_MS = 20;

static Preferences prefs;
static WebServer server(80);
static bool ap_mode = false;

static float trim_deg[NJOINTS];
static int8_t joint_dir[NJOINTS] = {1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};
static float target_deg[NJOINTS], current_deg[NJOINTS];
static float ramp_speed[NJOINTS];
static bool active[NJOINTS];
static const uint32_t WAKE_STAGGER_MS = 250;
static uint32_t wake_at[NJOINTS], wake_next = 0;
static void wake_slot(int i, uint32_t stagger) {
  uint32_t now = millis();
  if ((int32_t)(wake_next - now) < 0) wake_next = now;
  wake_at[i] = wake_next;
  wake_next += stagger;
}
static uint32_t pca_osc = 25000000;
static bool pca_ok = false;

static SemaphoreHandle_t i2c_lock;

static void pca_write(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(reg);
  Wire.write(v);
  Wire.endTransmission();
}

static void pca_channel(int ch, uint16_t on, uint16_t off) {
  xSemaphoreTake(i2c_lock, portMAX_DELAY);
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x06 + 4 * ch);
  Wire.write(on & 0xFF); Wire.write(on >> 8); Wire.write(off & 0xFF); Wire.write(off >> 8);
  Wire.endTransmission();
  xSemaphoreGive(i2c_lock);
}

static void pca_init() {
  Wire.beginTransmission(PCA_ADDR);
  pca_ok = Wire.endTransmission() == 0;
  if (!pca_ok) return;
  pca_write(0x00, 0x10);
  pca_write(0xFE, (uint8_t)roundf(pca_osc / (4096.0f * 50.0f)) - 1);
  pca_write(0x00, 0xA0);
  delay(1);
  pca_write(0x01, 0x04);
  for (int ch = 0; ch < 16; ch++) pca_channel(ch, 0, 0x1000);
}

static int joint_index(const String &name) {
  for (int i = 0; i < NJOINTS; i++)
    if (name == JOINTS[i].name) return i;
  return -1;
}

static void servo_out(int i) {
  if (!pca_ok) return;
  if (!active[i] || (int32_t)(millis() - wake_at[i]) < 0) { pca_channel(JOINTS[i].channel, 0, 0x1000); return; }
  float us = constrain(US_CENTRE + (joint_dir[i] * current_deg[i] + trim_deg[i]) * US_PER_DEG, 600.0f, 2400.0f);
  pca_channel(JOINTS[i].channel, 0, (uint16_t)roundf(us / 20000.0f * 4096.0f));
}

static struct { char event[40]; uint32_t at_s; float vmin; uint32_t vmin_s; uint8_t servos; } bb = {"boot", 0, 99, 0, 0};
static bool bb_dirty = false;
static float bb_vmin_written = 99;

static void bb_note(const char *event) {
  if (strncmp(bb.event, event, sizeof(bb.event) - 1) == 0 && millis() / 1000 - bb.at_s < 5) return;
  strncpy(bb.event, event, sizeof(bb.event) - 1);
  bb.event[sizeof(bb.event) - 1] = 0;
  bb.at_s = millis() / 1000;
  bb_dirty = true;
}

static void bb_flush() {
  static uint32_t last = 0;
  if (!bb_dirty || millis() - last < 2000) return;
  last = millis();
  bb_dirty = false;
  bb_vmin_written = bb.vmin;
  prefs.begin("ducky", false);
  prefs.putBytes("bb", &bb, sizeof(bb));
  prefs.end();
}

static void bb_report_last() {
  decltype(bb) old;
  prefs.begin("ducky", true);
  size_t n = prefs.getBytes("bb", &old, sizeof(old));
  prefs.end();
  if (n != sizeof(old)) return;
  old.event[sizeof(old.event) - 1] = 0;
  Log.printf("last run: up %lu s, last event \"%s\" at %lu s, %u servos on, lowest battery %.2f V at %lu s\n",
             (unsigned long)max(old.at_s, old.vmin_s), old.event, (unsigned long)old.at_s, old.servos,
             old.vmin < 90 ? old.vmin : 0.0f, (unsigned long)old.vmin_s);
  bb_dirty = true;
}

static void set_joint(int i, float deg, float speed = RAMP_DEG_S) {
  deg = constrain(deg, JOINTS[i].min_deg, JOINTS[i].max_deg);
  ramp_speed[i] = constrain(speed, 5.0f, RAMP_DEG_S);
  if (!active[i]) {
    current_deg[i] = deg;
    wake_slot(i, WAKE_STAGGER_MS);
  }
  target_deg[i] = deg;
  active[i] = true;
  int n = 0;
  for (int k = 0; k < NJOINTS; k++) n += active[k];
  if (n != bb.servos) { bb.servos = n; bb_dirty = true; }
}

static void all_off() {
  for (int i = 0; i < NJOINTS; i++) { active[i] = false; servo_out(i); }
  bb.servos = 0;
  bb_note("all limp");
}

static void all_home(float speed = RAMP_DEG_S) {
  bb_note("stand pose");
  for (int i = 0; i < NJOINTS; i++) set_joint(i, JOINTS[i].home_deg, speed);
}

static float speed_arg() { return server.hasArg("speed") ? server.arg("speed").toFloat() : RAMP_DEG_S; }

static void ramp_servos(float dt) {
  for (int i = 0; i < NJOINTS; i++) {
    if (!active[i]) continue;
    float step = ramp_speed[i] * dt;
    float d = target_deg[i] - current_deg[i];
    current_deg[i] += constrain(d, -step, step);
    servo_out(i);
  }
}

static bool imu_ok = false;
static float gyro[3], grav[3], gyro_bias[3];
static float acc_ref = 16384, acc_g = 0;
static bool imu_still = false;

static bool imu_read_raw(int16_t *a, int16_t *g) {
  xSemaphoreTake(i2c_lock, portMAX_DELAY);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  bool ok = Wire.endTransmission(false) == 0 && Wire.requestFrom((int)MPU_ADDR, 14) == 14;
  if (ok) {
    for (int k = 0; k < 3; k++) a[k] = (Wire.read() << 8) | Wire.read();
    Wire.read(); Wire.read();
    for (int k = 0; k < 3; k++) g[k] = (Wire.read() << 8) | Wire.read();
  }
  xSemaphoreGive(i2c_lock);
  return ok;
}

static void imu_init() {
  Wire.beginTransmission(MPU_ADDR);
  imu_ok = Wire.endTransmission() == 0;
  if (!imu_ok) return;
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission();
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission();
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission();
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1C); Wire.write(0x00); Wire.endTransmission();
  int16_t a[3], g[3];
  float sum[3] = {0, 0, 0};
  int got = 0;
  float asum = 0;
  for (int n = 0; n < 100; n++) {
    if (imu_read_raw(a, g)) {
      for (int k = 0; k < 3; k++) sum[k] += g[k];
      asum += sqrtf((float)a[0] * a[0] + (float)a[1] * a[1] + (float)a[2] * a[2]);
      got++;
    }
    delay(10);
  }
  for (int k = 0; k < 3; k++) gyro_bias[k] = got ? sum[k] / got : 0;
  if (got && asum / got > 8000.0f) acc_ref = asum / got;
}

static uint32_t imu_resets = 0;
static uint8_t imu_reg(uint8_t r, bool *ok) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(r);
  bool good = Wire.endTransmission(false) == 0 && Wire.requestFrom((int)MPU_ADDR, 1) == 1;
  *ok = *ok && good;
  return good ? Wire.read() : 0;
}
static void imu_watchdog() {
  static uint8_t tick = 0;
  if (!imu_ok || ++tick % 5) return;
  bool ok = true;
  xSemaphoreTake(i2c_lock, portMAX_DELAY);
  uint8_t pwr = imu_reg(0x6B, &ok), cfg = imu_reg(0x1A, &ok), gcfg = imu_reg(0x1B, &ok), acfg = imu_reg(0x1C, &ok);
  bool changed = ok && (pwr != 0x00 || cfg != 0x03 || gcfg != 0x08 || acfg != 0x00);
  if (changed) {
    Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission();
    Wire.beginTransmission(MPU_ADDR); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission();
    Wire.beginTransmission(MPU_ADDR); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission();
    Wire.beginTransmission(MPU_ADDR); Wire.write(0x1C); Wire.write(0x00); Wire.endTransmission();
  }
  xSemaphoreGive(i2c_lock);
  if (changed) {
    imu_resets++;
    Log.printf("IMU registers changed (PWR %02X CFG %02X GYRO %02X ACCEL %02X): set up again\n", pwr, cfg, gcfg, acfg);
  }
}

static void imu_update() {
  if (!imu_ok) return;
  static bool started = false;
  static uint32_t last_us = 0;
  int16_t a[3], g[3];
  if (!imu_read_raw(a, g)) return;
  uint32_t now = micros();
  float dt = started ? min((now - last_us) * 1e-6f, 0.1f) : 0.0f;
  last_us = now;
  float n = sqrtf((float)a[0] * a[0] + (float)a[1] * a[1] + (float)a[2] * a[2]);
  if (n < 1000.0f) return;
  static float w_prev[3] = {0, 0, 0};
  static bool held = false;
  float w[3], acc[3], jump = 0;
  for (int k = 0; k < 3; k++) {
    w[k] = (g[k] - gyro_bias[k]) / 65.5f * DEG_TO_RAD;
    acc[k] = -a[k] / n;
    jump = max(jump, fabsf(w[k] - w_prev[k]));
  }
  if (started && jump > 2.0f && !held) { held = true; return; }
  held = false;
  for (int k = 0; k < 3; k++) w_prev[k] = gyro[k] = w[k];
  static float acc_prev[3] = {0, 0, -1};
  static int still = 0;
  acc_g = n / 16384.0f;
  float dev = fabsf(n / acc_ref - 1.0f), moved = 0;
  for (int k = 0; k < 3; k++) moved += fabsf(acc[k] - acc_prev[k]);
  if (moved < 0.03f) still++;
  else { still = 0; for (int k = 0; k < 3; k++) acc_prev[k] = acc[k]; }
  imu_still = still > 25;
  if (still > 25) {
    for (int k = 0; k < 3; k++) gyro_bias[k] += 0.02f * (g[k] - gyro_bias[k]);
    acc_ref += 0.01f * (n - acc_ref);
  }
  if (!started) {
    for (int k = 0; k < 3; k++) grav[k] = acc[k];
    started = true;
    return;
  }
  float p[3] = {grav[0] + dt * (grav[1] * gyro[2] - grav[2] * gyro[1]),
                grav[1] + dt * (grav[2] * gyro[0] - grav[0] * gyro[2]),
                grav[2] + dt * (grav[0] * gyro[1] - grav[1] * gyro[0])};
  float alpha = dev < 0.15f ? dt / 1.0f * (1.0f - dev / 0.15f) : 0.0f;
  for (int k = 0; k < 3; k++) p[k] += alpha * (acc[k] - p[k]);
  float m = sqrtf(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
  if (m > 0.5f) for (int k = 0; k < 3; k++) grav[k] = p[k] / m;
}

static VL53L0X tof[NTOFS];
static bool tof_ok[NTOFS];
static int tof_mm[NTOFS];

static void tof_init() {
  for (int k = 0; k < NTOFS; k++) if (TOFS[k].xshut >= 0) { pinMode(TOFS[k].xshut, OUTPUT); digitalWrite(TOFS[k].xshut, LOW); }
  delay(10);
  for (int k = 0; k < NTOFS; k++) {
    if (TOFS[k].xshut >= 0) { digitalWrite(TOFS[k].xshut, HIGH); delay(10); }
    tof[k].setBus(&Wire);
    tof[k].setTimeout(60);
    tof_ok[k] = tof[k].init();
    if (tof_ok[k] && NTOFS > 1) tof[k].setAddress(0x30 + k);
    if (tof_ok[k]) { tof[k].setMeasurementTimingBudget(33000); tof[k].startContinuous(); }
    tof_mm[k] = -1;
  }
}

static void tof_update() {
  for (int k = 0; k < NTOFS; k++) {
    if (!tof_ok[k]) continue;
    xSemaphoreTake(i2c_lock, portMAX_DELAY);
    uint16_t mm = tof[k].readRangeContinuousMillimeters();
    bool timeout = tof[k].timeoutOccurred();
    xSemaphoreGive(i2c_lock);
    tof_mm[k] = (timeout || mm >= 1200) ? -1 : mm;
  }
}

static float battery_v(float *lowest = nullptr) {
  uint32_t mv = 0, lo = UINT32_MAX;
  for (int k = 0; k < 8; k++) {
    uint32_t r = analogReadMilliVolts(PIN_BATTERY);
    mv += r;
    lo = min(lo, r);
  }
  float drop = mv > 8000 ? BATTERY_DIODE_V : 0.0f;
  if (lowest) *lowest = lo / 1000.0f * BATTERY_DIVIDER + drop;
  return mv / 8000.0f * BATTERY_DIVIDER + drop;
}

static const int BATLOG_N = 300;
static const uint32_t BATLOG_MAGIC = 0xBA7106A1;
struct BatLog {
  uint32_t magic;
  uint16_t head, count;
  struct { uint32_t ms; uint16_t mean_mv, min_mv; } e[BATLOG_N];
};
static RTC_NOINIT_ATTR BatLog batlog;
static BatLog batlog_last;

static void batlog_boot() {
  batlog_last.count = 0;
  if (batlog.magic == BATLOG_MAGIC && batlog.count <= BATLOG_N && batlog.head < BATLOG_N) batlog_last = batlog;
  batlog.magic = BATLOG_MAGIC;
  batlog.head = batlog.count = 0;
  if (!batlog_last.count) return;
  int lo = 0;
  for (int k = 1; k < batlog_last.count; k++) if (batlog_last.e[k].min_mv < batlog_last.e[lo].min_mv) lo = k;
  int newest = (batlog_last.head + BATLOG_N - 1) % BATLOG_N;
  Log.printf("battery log of that run (last %d s): lowest single sample %.2f V at %.1f s, last reading %.2f V at %.1f s\n",
             batlog_last.count / 10, batlog_last.e[lo].min_mv / 1000.0f, batlog_last.e[lo].ms / 1000.0f,
             batlog_last.e[newest].mean_mv / 1000.0f, batlog_last.e[newest].ms / 1000.0f);
}

static void batlog_add(float mean, float lowest) {
  auto &e = batlog.e[batlog.head];
  e.ms = millis();
  e.mean_mv = (uint16_t)(mean * 1000.0f);
  e.min_mv = (uint16_t)(lowest * 1000.0f);
  batlog.head = (batlog.head + 1) % BATLOG_N;
  if (batlog.count < BATLOG_N) batlog.count++;
}

static String batlog_csv(bool last) {
  const BatLog &b = last ? batlog_last : batlog;
  String s = "t_s,mean_v,min_v\n";
  s.reserve(24 * b.count + 20);
  for (int k = 0; k < b.count; k++) {
    auto &e = b.e[(b.head + BATLOG_N - b.count + k) % BATLOG_N];
    s += String(e.ms / 1000.0f, 1) + "," + String(e.mean_mv / 1000.0f, 2) + "," + String(e.min_mv / 1000.0f, 2) + "\n";
  }
  return s;
}
static float battery_shown = 0;
static float battery_display() { return battery_shown > 0 ? battery_shown : battery_v(); }

static String head_last;
static uint32_t head_seen = 0;

struct CamDet { float bearing, size, conf; uint32_t ms; };
static CamDet cam_det[2] = {{0, 0, 0, 0}, {0, 0, 0, 0}};
static const char *CAM_CLASSES[2] = {"toy", "person"};
static void head_line(const String &l) {
  if (l.startsWith("beak ")) {
    if (beak_talks && beak_joint >= 0) set_joint(beak_joint, l.substring(5).toFloat());
    return;
  }
  if (l.startsWith("music ")) {
    int m; double b; float bpm, conf, lvl;
    if (sscanf(l.c_str() + 6, "%d %lf %f %f %f", &m, &b, &bpm, &conf, &lvl) == 5) {
      if (m && !beats.music) groove_seed = (esp_random() % 10000) / 100.0f;
      beats.music = m; beats.beat_at = b; beats.bpm_ = bpm; beats.conf = conf; beats.level_avg = lvl; beats.at = millis();
    }
    return;
  }
  if (l.startsWith("sounds")) { head_sounds = l.length() > 7 ? l.substring(7) : ""; return; }
  if (!l.startsWith("det ")) { head_last = l; return; }
  char cls[16]; float b, s, c;
  if (sscanf(l.c_str() + 4, "%15s %f %f %f", cls, &b, &s, &c) == 4)
    for (int k = 0; k < 2; k++) if (!strcmp(cls, CAM_CLASSES[k])) cam_det[k] = {b, s, c, millis()};
}
static void head_poll() {
  static String buf;
  while (Serial1.available()) {
    char c = Serial1.read();
    if (c == '\n') { head_line(buf); head_seen = millis(); buf = ""; }
    else if (c != '\r' && buf.length() < 1000) buf += c;
  }
}

#include "walk.h"
static volatile bool walk_pending = false;
#include "brain.h"

static void load_prefs() {
  prefs.begin("ducky", true);
  for (int i = 0; i < NJOINTS; i++) {
    String ti = String("t") + i, di = String("d") + i, tn = String("t_") + JOINTS[i].name, dn = String("d_") + JOINTS[i].name;
    trim_deg[i] = prefs.isKey(ti.c_str()) ? prefs.getFloat(ti.c_str(), 0.0f) : tn.length() <= 15 ? prefs.getFloat(tn.c_str(), 0.0f) : 0.0f;
    joint_dir[i] = prefs.isKey(di.c_str()) ? prefs.getChar(di.c_str(), 1) : dn.length() <= 15 ? prefs.getChar(dn.c_str(), 1) : 1;
  }
  pca_osc = prefs.getUInt("osc", 25000000);
  voice_seed = prefs.getUInt("vseed", 1911);
  for (int k = 0; k < 3; k++) imu_map[k] = prefs.getChar((String("im") + k).c_str(), k + 1);
  for (int k = 0; k < 3; k++) level_ref[k] = prefs.getFloat((String("lv") + k).c_str(), k == 2 ? -1.0f : 0.0f);
  level_update();
  prefs.end();
}

static void save_trims() {
  prefs.begin("ducky", false);
  for (int i = 0; i < NJOINTS; i++) {
    prefs.putFloat((String("t") + i).c_str(), trim_deg[i]);
    prefs.putChar((String("d") + i).c_str(), joint_dir[i]);
  }
  prefs.putUInt("osc", pca_osc);
  for (int k = 0; k < 3; k++) prefs.putChar((String("im") + k).c_str(), imu_map[k]);
  for (int k = 0; k < 3; k++) prefs.putFloat((String("lv") + k).c_str(), level_ref[k]);
  prefs.end();
}

static void save_wifi(const String &ssid, const String &pass) {
  prefs.begin("ducky", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();
}

static String status_json() {
  String s = "{";
  s += "\"uptime_s\":" + String(millis() / 1000);
  s += ",\"wifi\":{\"mode\":\"" + String(ap_mode ? "ap" : "sta") + "\",\"ip\":\"" +
       (ap_mode ? WiFi.softAPIP().toString() : WiFi.localIP().toString()) + "\",\"rssi\":" + String(ap_mode ? 0 : WiFi.RSSI()) + "}";
  s += ",\"battery_v\":" + String(battery_display(), 2);
  s += ",\"pca\":" + String(pca_ok ? "true" : "false");
  s += ",\"tof\":{";
  for (int k = 0; k < NTOFS; k++) s += String(k ? "," : "") + "\"" + TOFS[k].name + "\":" + (tof_ok[k] ? String(tof_mm[k]) : String("null"));
  s += "}";
  s += ",\"imu\":" + String(imu_ok ? "true" : "false");
  s += ",\"imu_resets\":" + String(imu_resets) + ",\"acc_g\":" + String(acc_g, 3) + ",\"acc_ref_g\":" + String(acc_ref / 16384.0f, 3);
  s += ",\"gyro\":[" + String(gyro[0], 3) + "," + String(gyro[1], 3) + "," + String(gyro[2], 3) + "]";
  s += ",\"gravity\":[" + String(grav[0], 3) + "," + String(grav[1], 3) + "," + String(grav[2], 3) + "]";
  s += ",\"gravity_trunk\":[" + String(grav_trunk[0], 3) + "," + String(grav_trunk[1], 3) + "," + String(grav_trunk[2], 3) + "]";
  s += ",\"imu_map\":[" + String(imu_map[0]) + "," + String(imu_map[1]) + "," + String(imu_map[2]) + "]";
  s += ",\"imu_level\":[" + String(level_ref[0], 3) + "," + String(level_ref[1], 3) + "," + String(level_ref[2], 3) + "]";
  s += ",\"walk\":{\"on\":" + String(walking ? "true" : "false") + ",\"standing_up\":" + String(standing_up ? "true" : "false") + ",\"pending\":" + String(walk_pending ? "true" : "false") +
       ",\"ms\":" + String(walk_ms, 1) + ",\"cmd\":[" + String(cmd_vx, 2) + "," + String(cmd_vy, 2) + "," + String(cmd_wz, 2) +
       "],\"stopped\":\"" + walk_stop_reason + "\"}";
  s += ",\"head\":{\"seen_ms_ago\":" + String(head_seen ? millis() - head_seen : -1) + ",\"last\":\"" + head_last + "\"}";
  s += ",\"brain\":" + brain_json();
  s += ",\"music\":{\"on\":" + String(beats.music ? "true" : "false") + ",\"bpm\":" + String(beats.bpm(), 1) +
       ",\"confidence\":" + String(beats.conf, 2) + "}";
  s += ",\"camera\":{";
  for (int k = 0; k < 2; k++) {
    bool fresh = cam_det[k].ms && millis() - cam_det[k].ms < 1000;
    s += String(k ? "," : "") + "\"" + CAM_CLASSES[k] + "\":" + (fresh ? "{\"bearing\":" + String(cam_det[k].bearing, 3) +
         ",\"size\":" + String(cam_det[k].size, 3) + ",\"conf\":" + String(cam_det[k].conf, 2) + "}" : String("null"));
  }
  s += "}";
  s += ",\"joints\":[";
  for (int i = 0; i < NJOINTS; i++) {
    if (i) s += ",";
    s += "{\"name\":\"" + String(JOINTS[i].name) + "\",\"channel\":" + String(JOINTS[i].channel) + ",\"active\":" +
         String(active[i] ? "true" : "false") + ",\"deg\":" + String(current_deg[i], 1) + ",\"trim\":" + String(trim_deg[i], 1) +
         ",\"dir\":" + String(joint_dir[i]) + "}";
  }
  s += "],\"sounds\":[";
  for (int a = 0, n = 0; a < (int)head_sounds.length(); n++) {
    int b = head_sounds.indexOf(',', a);
    if (b < 0) b = head_sounds.length();
    s += String(n ? "," : "") + "\"" + head_sounds.substring(a, b) + "\"";
    a = b + 1;
  }
  s += "]}";
  return s;
}

static void reply(int code, const String &body) {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(code, "application/json", body);
}

static const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Ducky</title>
<style>body{font-family:sans-serif;background:#111;color:#ddd;margin:16px}button{margin:4px}
.j{display:flex;gap:8px;align-items:center}.j label{width:130px}input[type=range]{flex:1}</style></head>
<body><h2>Ducky</h2><div id="st">...</div>
<button onclick="go('/api/home')">Home pose</button><button onclick="go('/api/off')">All limp</button>
<button onclick="go('/api/save')">Save trims</button><div id="js"></div>
<script>
async function go(u){await fetch(u,{method:'POST'});}
async function load(){const s=await (await fetch('/api/status')).json();
st.textContent=`battery ${s.battery_v} V, IMU ${s.imu?'ok':'missing'}, PCA9685 ${s.pca?'ok':'missing'}, gravity ${s.gravity}`;
if(!js.children.length){for(const j of s.joints){const d=document.createElement('div');d.className='j';
d.innerHTML=`<label>${j.name}</label><input type=range min=-90 max=90 step=0.5 value=${j.deg}>`+
`<span>${j.deg}</span>`;const r=d.querySelector('input'),o=d.querySelector('span');
r.oninput=()=>{o.textContent=r.value;fetch(`/api/joint?name=${j.name}&deg=${r.value}`,{method:'POST'});};js.appendChild(d);}}}
load();setInterval(load,2000);
</script></body></html>)HTML";

static void setup_server() {
  server.on("/", HTTP_GET, [] { server.send_P(200, "text/html", PAGE); });
  server.on("/api/status", HTTP_GET, [] { reply(200, status_json()); });
  server.on("/api/joint", [] {
    int i = joint_index(server.arg("name"));
    if (i < 0) return reply(400, "{\"error\":\"unknown joint\"}");
    if (walking) walk_stop("manual joint command");
    walk_pending = false;
    set_joint(i, server.arg("deg").toFloat(), speed_arg());
    bb_note((String("servo ") + server.arg("name")).c_str());
    reply(200, "{\"ok\":true}");
  });
  server.on("/api/home", [] { if (walking) walk_stop("home"); walk_pending = false; all_home(speed_arg()); reply(200, "{\"ok\":true}"); });
  server.on("/api/off", [] { if (walking) walk_stop("off"); walk_pending = false; all_off(); reply(200, "{\"ok\":true}"); });
  server.on("/api/walk", [] {
    if (server.arg("on") == "1") {
      if (!pca_ok || !imu_ok) return reply(409, "{\"error\":\"PCA9685 or IMU missing\"}");
      cmd_vx = cmd_vy = cmd_wz = 0;
      all_home();
      walk_pending = true;
    } else {
      walk_pending = false;
      if (walking) walk_stop("asked");
      all_home();
    }
    reply(200, "{\"ok\":true}");
  });
  server.on("/api/cmd", [] {
    cmd_vx = constrain(server.arg("vx").toFloat(), -0.15f, 0.35f);
    cmd_vy = constrain(server.arg("vy").toFloat(), -0.2f, 0.2f);
    cmd_wz = constrain(server.arg("wz").toFloat(), -1.5f, 1.5f);
    cmd_at = millis();
    reply(200, "{\"ok\":true}");
  });
  server.on("/api/dir", [] {
    int i = joint_index(server.arg("name"));
    if (i < 0) return reply(400, "{\"error\":\"unknown joint\"}");
    joint_dir[i] = server.arg("sign").toInt() < 0 ? -1 : 1;
    reply(200, "{\"ok\":true}");
  });
  server.on("/api/imu_map", [] {
    const char *k[3] = {"x", "y", "z"};
    for (int a = 0; a < 3; a++) {
      int v = server.arg(k[a]).toInt();
      if (abs(v) < 1 || abs(v) > 3) return reply(400, "{\"error\":\"use 1..3 or -1..-3\"}");
      imu_map[a] = v;
    }
    level_ref[0] = level_ref[1] = 0; level_ref[2] = -1; level_update();
    reply(200, "{\"ok\":true}");
  });
  server.on("/api/imu_level", [] {
    float g[3], w[3];
    map_imu_raw(g, w);
    bool reset = server.arg("reset") == "1", given = server.hasArg("g");
    if (given) {
      String a = server.arg("g");
      int c1 = a.indexOf(','), c2 = a.indexOf(',', c1 + 1);
      if (c1 < 0 || c2 < 0) return reply(400, "{\"error\":\"g=x,y,z\"}");
      g[0] = a.substring(0, c1).toFloat(); g[1] = a.substring(c1 + 1, c2).toFloat(); g[2] = a.substring(c2 + 1).toFloat();
    } else if (!reset && !imu_still) {
      return reply(409, "{\"error\":\"IMU not steady: hold him still and try again\"}");
    }
    for (int k = 0; k < 3; k++) level_ref[k] = reset ? (k == 2 ? -1.0f : 0.0f) : g[k];
    level_update();
    reply(200, "{\"ok\":true}");
  });
  server.on("/api/trim", [] {
    int i = joint_index(server.arg("name"));
    if (i < 0) return reply(400, "{\"error\":\"unknown joint\"}");
    trim_deg[i] = constrain(server.arg("deg").toFloat(), -45.0f, 45.0f);
    servo_out(i);
    reply(200, "{\"ok\":true}");
  });
  server.on("/api/save", [] { save_trims(); reply(200, "{\"ok\":true}"); });
  server.on("/api/brain", [] {
    if (server.hasArg("on")) brain_set(server.arg("on") == "1");
    reply(200, brain_json());
  });
  server.on("/api/things", [] { reply(200, things_json()); });
  server.on("/api/standup", [] {
    if (server.hasArg("auto")) auto_standup = server.arg("auto") == "1";
    else standup_start(false);
    reply(200, String("{\"ok\":true,\"auto\":") + (auto_standup ? "true" : "false") + "}");
  });
  server.on("/api/groove", [] {
    if (server.hasArg("on")) groove_on = server.arg("on") == "1";
    reply(200, String("{\"on\":") + (groove_on ? "true" : "false") + ",\"music\":" + (beats.music ? "true" : "false") +
                ",\"bpm\":" + String(beats.bpm(), 1) + ",\"confidence\":" + String(beats.conf, 2) + "}");
  });
  server.on("/api/voice", [] {
    if (server.hasArg("seed")) {
      voice_seed = server.arg("seed").toInt();
      prefs.begin("ducky", false); prefs.putUInt("vseed", voice_seed); prefs.end();
    }
    if (server.hasArg("say")) say("say:" + (server.hasArg("mood") ? server.arg("mood") : String("neutral")) + ":" + server.arg("say"));
    else if (server.hasArg("name")) say(server.arg("name"));
    reply(200, String("{\"ok\":true,\"seed\":") + voice_seed + "}");
  });
  server.on("/api/sound", [] {
    if (!head_has_sound(server.arg("name"))) return reply(404, "{\"error\":\"no such sound on the head\"}");
    play(server.arg("name"));
    reply(200, "{\"ok\":true}");
  });
  server.on("/api/upload", [] { reply(410, "{\"error\":\"sounds live on the head: tools/upload_sounds.py --host ducky-cam.local\"}"); });
  server.on("/api/ota", HTTP_POST, [] {
              bool ok = !Update.hasError();
              reply(ok ? 200 : 500, ok ? "{\"ok\":true,\"restarting\":true}" : "{\"error\":\"update failed\"}");
              if (ok) { delay(300); ESP.restart(); }
            },
            [] {
              HTTPUpload &up = server.upload();
              if (up.status == UPLOAD_FILE_START) {
                if (walking) walk_stop("firmware update");
                walk_pending = false;
                all_off();
                Log.printf("OTA: %s\n", up.filename.c_str());
                Update.begin(UPDATE_SIZE_UNKNOWN);
              } else if (up.status == UPLOAD_FILE_WRITE) {
                Update.write(up.buf, up.currentSize);
              } else if (up.status == UPLOAD_FILE_END) {
                Log.printf(Update.end(true) ? "OTA: %u bytes ok\n" : "OTA failed\n", up.totalSize);
              } else if (up.status == UPLOAD_FILE_ABORTED) {
                Update.abort();
              }
            });
  server.on("/api/battery_log", [] {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "text/plain", batlog_csv(server.arg("run") == "last"));
  });
  server.on("/api/log", [] {
    uint32_t total = Log.total, since = server.hasArg("since") ? strtoul(server.arg("since").c_str(), nullptr, 10) : 0;
    if (since > total || total - since > LogTee::CAP) since = total > LogTee::CAP ? total - LogTee::CAP : 0;
    String out;
    out.reserve(total - since);
    for (uint32_t i = since; i < total; i++) out += Log.ring[i % LogTee::CAP];
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.sendHeader("X-Log-Next", String(total));
    server.send(200, "text/plain; charset=utf-8", out);
  });
  server.on("/api/console", [] {
    String line = server.arg("line");
    Log.printf("> %s\n", line.c_str());
    reply(200, "{\"ok\":true}");
    console_exec(line);
  });
  server.on("/api/delete", [] { reply(410, "{\"error\":\"sounds live on the head: http://ducky-cam.local/api/delete?name=NAME\"}"); });
  server.on("/api/wifi", [] {
    if (!server.hasArg("ssid")) return reply(400, "{\"error\":\"ssid missing\"}");
    save_wifi(server.arg("ssid"), server.arg("pass"));
    reply(200, "{\"ok\":true,\"restarting\":true}");
    delay(300);
    ESP.restart();
  });
  server.onNotFound([] { reply(404, "{\"error\":\"not found\"}"); });
  server.begin();
}

static void setup_wifi() {
  prefs.begin("ducky", true);
  String ssid = prefs.getString("ssid", ""), pass = prefs.getString("pass", "");
  prefs.end();
  WiFi.setHostname("ducky");
  if (ssid.length()) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid.c_str(), pass.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(200);
  }
  if (WiFi.status() == WL_CONNECTED) {
    ap_mode = false;
    Log.printf("Wi-Fi: %s, http://%s or http://ducky.local\n", ssid.c_str(), WiFi.localIP().toString().c_str());
  } else {
    ap_mode = true;
    WiFi.mode(ssid.length() ? WIFI_AP_STA : WIFI_AP);
    WiFi.softAP("Ducky-Setup", "quackquack");
    Log.printf("Wi-Fi: no network, own access point Ducky-Setup (quackquack), http://%s%s\n", WiFi.softAPIP().toString().c_str(),
               ssid.length() ? "; still trying the home network" : "");
  }
  if (MDNS.begin("ducky")) MDNS.addService("http", "tcp", 80);
}

static void wifi_retry() {
  static uint32_t last = 0;
  if (!ap_mode || WiFi.getMode() != WIFI_AP_STA) return;
  if (WiFi.status() == WL_CONNECTED) {
    ap_mode = false;
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_STA);
    MDNS.end();
    if (MDNS.begin("ducky")) MDNS.addService("http", "tcp", 80);
    Log.printf("Wi-Fi: joined later, http://%s or http://ducky.local\n", WiFi.localIP().toString().c_str());
    return;
  }
  if (millis() - last < 20000) return;
  last = millis();
  prefs.begin("ducky", true);
  String ssid = prefs.getString("ssid", ""), pass = prefs.getString("pass", "");
  prefs.end();
  if (ssid.length()) WiFi.begin(ssid.c_str(), pass.c_str());
}

static bool read_line(String &line) {
  static String buf;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (!buf.length()) continue;
      line = buf; buf = ""; line.trim();
      return true;
    }
    if (c == 8 || c == 127) { if (buf.length()) buf.remove(buf.length() - 1); }
    else buf += c;
  }
  return false;
}

static void console() {
  String line;
  if (read_line(line)) console_exec(line);
}

static void console_exec(String line) {
  line.trim();
  if (!line.length()) return;
  int sp = line.indexOf(' ');
  String cmd = sp < 0 ? line : line.substring(0, sp), rest = sp < 0 ? "" : line.substring(sp + 1);
  rest.trim();
  int sp2 = rest.indexOf(' ');
  String a1 = sp2 < 0 ? rest : rest.substring(0, sp2), a2 = sp2 < 0 ? "" : rest.substring(sp2 + 1);
  if (rest.startsWith("\"")) {
    int q = rest.indexOf('"', 1);
    if (q > 0) { a1 = rest.substring(1, q); a2 = rest.substring(q + 1); a2.trim(); }
  }
  if (cmd == "status") Log.println(status_json());
  else if (cmd == "j" || cmd == "trim") {
    int i = joint_index(a1);
    if (i < 0) { Log.println("unknown joint"); return; }
    if (cmd == "j") set_joint(i, a2.toFloat());
    else { trim_deg[i] = constrain(a2.toFloat(), -30.0f, 30.0f); servo_out(i); }
    Log.printf("%s %s %.1f\n", cmd.c_str(), JOINTS[i].name, a2.toFloat());
  } else if (cmd == "home") { if (walking) walk_stop("home"); walk_pending = false; all_home(); Log.println("home pose"); }
  else if (cmd == "off") { if (walking) walk_stop("off"); walk_pending = false; all_off(); Log.println("all limp"); }
  else if (cmd == "standup") { standup_start(false); }
  else if (cmd == "brain") { brain_set(a1 == "on"); Log.println(brain_json()); }
  else if (cmd == "walk") {
    if (a1 == "on") { cmd_vx = cmd_vy = cmd_wz = 0; all_home(); walk_pending = true; Log.println("ramping to HOME, then walking"); }
    else { walk_pending = false; if (walking) walk_stop("asked"); all_home(); }
  } else if (cmd == "cmd") {
    float v[3] = {0, 0, 0};
    sscanf(rest.c_str(), "%f %f %f", &v[0], &v[1], &v[2]);
    cmd_vx = constrain(v[0], -0.15f, 0.35f); cmd_vy = constrain(v[1], -0.2f, 0.2f); cmd_wz = constrain(v[2], -1.5f, 1.5f);
    cmd_at = millis();
  }
  else if (cmd == "save") { save_trims(); Log.println("trims saved"); }
  else if (cmd == "osc") { pca_osc = a1.toInt(); pca_init(); Log.printf("PCA9685 oscillator %u\n", pca_osc); }
  else if (cmd == "wifi") { save_wifi(a1, a2); Log.println("Wi-Fi saved, restarting"); delay(200); ESP.restart(); }
  else if (cmd == "l") {
    Log.printf("sounds on the head: %s\n", head_sounds.length() ? head_sounds.c_str() : "(none, or no head)");
  } else if (cmd == "v") {
    say(a1); Log.printf("voice %s\n", a1.c_str());
  } else if (cmd == "say") {
    say("say:" + a1 + ":" + a2); Log.printf("say (%s) %s\n", a1.c_str(), a2.c_str());
  } else if (cmd == "vseed") {
    voice_seed = a1.toInt();
    prefs.begin("ducky", false); prefs.putUInt("vseed", voice_seed); prefs.end();
    say("greet"); Log.printf("voice seed %u\n", (unsigned)voice_seed);
  } else if (cmd == "p") {
    if (!head_has_sound(a1)) { Log.println("no such sound on the head (l lists them)"); return; }
    play(a1);
    Log.printf("playing %s\n", a1.c_str());
  }
  else Log.println("status | j NAME DEG | home | off | trim NAME DEG | save | wifi SSID PASS | osc HZ | walk on|off | cmd VX VY WZ | l | p SOUND | standup | brain on|off | v NAME | say MOOD TEXT | vseed N");
}

static const char *reset_reason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power on (or the 5 V supply dropped out completely)";
    case ESP_RST_BROWNOUT: return "BROWNOUT: the supply dipped";
    case ESP_RST_PANIC: return "CRASH (panic)";
    case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "WATCHDOG (firmware hung)";
    case ESP_RST_SW: return "software restart";
    case ESP_RST_DEEPSLEEP: return "wake from deep sleep";
    case ESP_RST_EXT: return "reset button";
    default: return "unknown reset";
  }
}

void setup() {
  rgbLedWrite(48, 0, 0, 0);
  pinMode(38, OUTPUT);
  digitalWrite(38, LOW);
  Serial.begin(115200);
  delay(1000);
  Serial1.begin(115200, SERIAL_8N1, PIN_HEAD_RX, PIN_HEAD_TX);
  i2c_lock = xSemaphoreCreateMutex();
  Wire.begin(PIN_SDA, PIN_SCL, 100000);
  analogReadResolution(12);
  load_prefs();
  pca_init();
  imu_init();
  tof_init();
  Log.printf("Ducky trunk: started after %s\n", reset_reason());
  bb_report_last();
  batlog_boot();
  Log.printf("Ducky trunk: PCA9685 %s, IMU %s, ToF %s, battery %.2f V\n", pca_ok ? "ok" : "MISSING",
                imu_ok ? "ok" : "missing", tof_ok[0] ? "ok" : "missing", battery_v());
  walk_init();
  pet_selftest();
  beak_joint = joint_index("beak");
  say("greet");
  setup_wifi();
  setup_server();
}

static void pca_watchdog() {
  static uint8_t tick = 0;
  if (++tick % 5) return;
  xSemaphoreTake(i2c_lock, portMAX_DELAY);
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x00);
  bool ok = Wire.endTransmission(false) == 0 && Wire.requestFrom((int)PCA_ADDR, 1) == 1;
  uint8_t mode1 = ok ? Wire.read() : 0;
  xSemaphoreGive(i2c_lock);
  if (!ok) {
    if (pca_ok) Log.println("PCA9685 not answering (loose SDA/SCL/GND/3V3?)");
    pca_ok = false;
    return;
  }
  if (pca_ok && !(mode1 & 0x10)) return;
  Log.printf("PCA9685 %s: set up again, all servos limp\n", pca_ok ? "was reset (power dropout?)" : "back");
  if (walking) walk_stop("PCA9685 reset");
  walk_pending = false;
  pca_init();
  all_off();
}

static void battery_guard() {
  static float avg = 0;
  static uint32_t low_since = 0, empty_since = 0;
  static bool warned = false;
  float lowest;
  float v = battery_v(&lowest);
  batlog_add(v, lowest);
  if (v >= 3.0f && v < bb.vmin) {
    bb.vmin = v;
    bb.vmin_s = millis() / 1000;
    if (v < bb_vmin_written - 0.05f) bb_dirty = true;
  }
  battery_shown = v < 3.0f || battery_shown == 0 ? v : battery_shown + (v - battery_shown) * 0.1f;
  if (v < 3.0f) { avg = 0; low_since = empty_since = 0; return; }
  avg = avg == 0 ? v : avg + (v - avg) * 0.02f;
  uint32_t now = millis();
  low_since = avg < 6.4f ? (low_since ? low_since : now) : 0;
  empty_since = avg < 6.2f ? (empty_since ? empty_since : now) : 0;
  if (low_since && now - low_since > 10000 && !warned) {
    warned = true;
    Log.printf("battery low (%.2f V): stopping, please charge\n", avg);
    if (walking) walk_stop("battery low");
    walk_pending = false;
    brain_set(false);
    say("sleepy");
  }
  if (avg > 6.6f) warned = false;
  if (empty_since && now - empty_since > 10000) {
    Log.printf("battery empty (%.2f V): all limp, deep sleep. Switch him off and charge.\n", avg);
    bb_note("deep sleep: battery empty");
    bb_dirty = true;
    if (walking) walk_stop("battery empty");
    walk_pending = false;
    all_off();
    say("snore");
    delay(2500);
    prefs.begin("ducky", false); prefs.putBytes("bb", &bb, sizeof(bb)); prefs.end();
    esp_deep_sleep_start();
  }
}

void loop() {
  static uint32_t last = millis(), beat = 0;
  server.handleClient();
  wifi_retry();
  bb_flush();
  console();
  head_poll();
  uint32_t now = millis();
  if (now - last >= 100) {
    last = now;
    if (beats.music && now - beats.at > 1000) beats.music = false;
    tof_update(); brain_tick(); battery_guard(); pca_watchdog(); imu_watchdog();
  }
  if (walk_pending) {
    float worst = 0;
    for (int j = 0; j < WALK_ACT; j++) {
      int i = walk_servo[j];
      worst = fmaxf(worst, fabsf(target_deg[i] - current_deg[i]));
      if ((int32_t)(now - wake_at[i]) < 0) worst = 99;
    }
    if (worst < 0.5f) { walk_pending = false; walk_stop_reason = ""; walking = true; Log.println("walking"); bb_note("walking"); }
  }
  if (now - beat > 2000) {
    beat = now;
    Serial1.printf("trunk %lu %.2f\n", now / 1000, battery_display());
    static uint32_t wifi_sent = 0;
    if (!ap_mode && now - wifi_sent > 15000) {
      wifi_sent = now;
      prefs.begin("ducky", true);
      Serial1.printf("wifi %s\t%s\n", prefs.getString("ssid", "").c_str(), prefs.getString("pass", "").c_str());
      prefs.end();
    }
  }
}
