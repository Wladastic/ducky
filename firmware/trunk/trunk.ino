// Ducky trunk board (ESP32-S3 DevKit N16R8): servos over a PCA9685, IMU, battery, Wi-Fi API. Speaker and microphone sit
// in the head (cam/audio.h): voice and sounds are asked for over the UART link, the beat comes back from there.
// Walk policy at 50 Hz (walk.h): /api/walk?on=1, steer with /api/cmd?vx=&vy=&wz=.
//
// Wi-Fi: joins the network stored with `wifi SSID PASSWORD` or `wifi "SSID WITH SPACES" PASSWORD` (serial) or /api/wifi; without one (or if it is not
// reachable within 15 s) it opens its own access point "Ducky-Setup" (password quackquack, http://192.168.4.1).
// In the home network: http://ducky.local
//
// Servos stay limp until a joint gets a command; every move is ramped (max RAMP_DEG_S).
// Serial 115200, commands (Enter):  status | j NAME DEG | home | off | trim NAME DEG | save | wifi SSID PASS | osc HZ
//                                   | walk on|off | cmd VX VY WZ | l | p SOUND | v NAME | say MOOD TEXT | vseed N
#include <Preferences.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <Wire.h>
#include <VL53L0X.h>
#include "config.h"

// Everything printed goes to USB serial and into a 16 KB ring buffer: GET /api/log?since=N (Duck Menu's monitor),
// GET /api/console?line=... runs a console command like the serial monitor.
class LogTee : public Print {
 public:
  static const uint32_t CAP = 16384;
  char ring[CAP];
  volatile uint32_t total = 0;  // bytes ever written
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

// Voice and sounds play in the head (cam/audio.h, voice.h there): the trunk sends "voice SEED NAME" / "play NAME" over the
// UART link; while the head speaks it sends "beak DEG" and the beak servo opens with the voice.
static uint32_t voice_seed = 1911;  // personality seed, stored in NVS ("vseed")
static bool beak_talks = true;      // the beak servo opens with the voice
static int beak_joint = -1;         // set in setup()
static String head_sounds;          // sound files in the head's flash, "a,b,c" (head line "sounds ...")
// Music: the head's INMP441 and beat tracker (cam/beat.h) send "music M BEAT BPM CONF LEVEL" at 10 Hz; between the lines
// the beat runs on at the last tempo. groove.h turns it into the walk's head commands.
#include "groove.h"
struct HeadBeat {
  bool music = false;
  double beat_at = 0;  // beat count when the line came
  float bpm_ = 0, conf = 0, level_avg = 0;
  uint32_t at = 0;
  float bpm() const { return bpm_; }
  double beat() const { return beat_at + (millis() - at) / 60000.0 * bpm_; }
};
static HeadBeat beats;
static volatile bool groove_on = true;  // bob to music while walking (/api/groove?on=0 to stop)
static float groove_seed = 7.0f;        // which moves; changes with every new song
static void groove_commands(float head[4], float body[6]) {  // adds the beat's moves to the head/body commands
  if (!groove_on || !beats.music) return;
  float h[4], b[6];
  groove::walk_groove(groove_seed, beats.beat(), h, b);
  for (int k = 0; k < 4; k++) head[k] += h[k];
  (void)b;  // the body bob was not learned (groove walk 19.11.): only the head follows the beat
}

static void say(const String &name) {  // name: a tag/mood (happy, curious, ouch, ...) or "say:MOOD:text"
  String n = name;
  n.replace("\n", " ");
  Serial1.printf("voice %u %s\n", (unsigned)voice_seed, n.c_str());
}
static void play(const String &name) { Serial1.printf("play %s\n", name.c_str()); }
static bool head_has_sound(const String &name) { return ("," + head_sounds + ",").indexOf("," + name + ",") >= 0; }

static const float RAMP_DEG_S = 240.0f;   // servo target ramp
static const uint32_t LOOP_MS = 20;       // 50 Hz like the policy

static Preferences prefs;
static WebServer server(80);
static bool ap_mode = false;

// ── servos ──
static float trim_deg[NJOINTS];           // per joint: servo centre offset, stored in NVS
static int8_t joint_dir[NJOINTS] = {1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};  // +1 / -1, stored in NVS
static float target_deg[NJOINTS], current_deg[NJOINTS];
static bool active[NJOINTS];
// 01.12.: limp servos wake one after another. All 15 jumping to a pose at once (Home from limp) pulled the
// battery down so far that the DevKit reset. A joint woken from limp gets a slot WAKE_STAGGER_MS after the last one
// and stays limp until then.
static const uint32_t WAKE_STAGGER_MS = 60;
static uint32_t wake_at[NJOINTS], wake_next = 0;
static uint32_t pca_osc = 25000000;
static bool pca_ok = false;

static SemaphoreHandle_t i2c_lock;  // the control task and the web handlers both use the I2C bus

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
  pca_write(0x00, 0x10);  // sleep to set the prescaler
  pca_write(0xFE, (uint8_t)roundf(pca_osc / (4096.0f * 50.0f)) - 1);
  pca_write(0x00, 0xA0);  // restart, auto-increment
  delay(1);
  pca_write(0x01, 0x04);  // totem pole
  for (int ch = 0; ch < 16; ch++) pca_channel(ch, 0, 0x1000);  // all off (limp)
}

static int joint_index(const String &name) {
  for (int i = 0; i < NJOINTS; i++)
    if (name == JOINTS[i].name) return i;
  return -1;
}

static void servo_out(int i) {
  if (!pca_ok) return;
  if (!active[i] || (int32_t)(millis() - wake_at[i]) < 0) { pca_channel(JOINTS[i].channel, 0, 0x1000); return; }
  // current_deg is the joint angle as in the sim; joint_dir flips servos mounted the other way, trim is the servo centre
  float us = constrain(US_CENTRE + (joint_dir[i] * current_deg[i] + trim_deg[i]) * US_PER_DEG, 500.0f, 2500.0f);
  pca_channel(JOINTS[i].channel, 0, (uint16_t)roundf(us / 20000.0f * 4096.0f));
}

static void set_joint(int i, float deg) {
  deg = constrain(deg, JOINTS[i].min_deg, JOINTS[i].max_deg);
  if (!active[i]) {  // first command after limp: no ramp from an unknown angle, and wait for this joint's wake slot
    current_deg[i] = deg;
    uint32_t now = millis();
    if ((int32_t)(wake_next - now) < 0) wake_next = now;
    wake_at[i] = wake_next;
    wake_next += WAKE_STAGGER_MS;
  }
  target_deg[i] = deg;
  active[i] = true;
}

static void all_off() {
  for (int i = 0; i < NJOINTS; i++) { active[i] = false; servo_out(i); }
}

static void all_home() {
  for (int i = 0; i < NJOINTS; i++) set_joint(i, JOINTS[i].home_deg);
}

static void ramp_servos(float dt) {
  float step = RAMP_DEG_S * dt;
  for (int i = 0; i < NJOINTS; i++) {
    if (!active[i]) continue;
    float d = target_deg[i] - current_deg[i];
    current_deg[i] += constrain(d, -step, step);
    servo_out(i);
  }
}

// ── IMU (MPU-6050) ──
static bool imu_ok = false;
static float gyro[3], grav[3], gyro_bias[3];

static void imu_read_raw(int16_t *a, int16_t *g) {
  xSemaphoreTake(i2c_lock, portMAX_DELAY);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom((int)MPU_ADDR, 14);
  for (int k = 0; k < 3; k++) a[k] = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();  // temperature
  for (int k = 0; k < 3; k++) g[k] = (Wire.read() << 8) | Wire.read();
  xSemaphoreGive(i2c_lock);
}

static void imu_init() {
  Wire.beginTransmission(MPU_ADDR);
  imu_ok = Wire.endTransmission() == 0;
  if (!imu_ok) return;
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission();  // wake
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission();  // DLPF 44 Hz
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission();  // +-500 deg/s
  // gyro bias: 1 s still at boot
  int16_t a[3], g[3];
  float sum[3] = {0, 0, 0};
  for (int n = 0; n < 100; n++) {
    imu_read_raw(a, g);
    for (int k = 0; k < 3; k++) sum[k] += g[k];
    delay(10);
  }
  for (int k = 0; k < 3; k++) gyro_bias[k] = sum[k] / 100.0f;
}

static void imu_update() {
  if (!imu_ok) return;
  int16_t a[3], g[3];
  imu_read_raw(a, g);
  float n = sqrtf((float)a[0] * a[0] + (float)a[1] * a[1] + (float)a[2] * a[2]);
  for (int k = 0; k < 3; k++) {
    gyro[k] = (g[k] - gyro_bias[k]) / 65.5f * DEG_TO_RAD;  // rad/s at +-500 deg/s
    grav[k] = n > 0 ? -a[k] / n : 0;                         // gravity direction in the chip frame (flat: 0 0 -1)
  }
}

// ── distance sensors (VL53L0X) ──
static VL53L0X tof[NTOFS];
static bool tof_ok[NTOFS];
static int tof_mm[NTOFS];  // -1: nothing within range (or no reading)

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

static void tof_update() {  // 10 Hz from loop(); the sensors measure continuously
  for (int k = 0; k < NTOFS; k++) {
    if (!tof_ok[k]) continue;
    xSemaphoreTake(i2c_lock, portMAX_DELAY);
    uint16_t mm = tof[k].readRangeContinuousMillimeters();
    bool timeout = tof[k].timeoutOccurred();
    xSemaphoreGive(i2c_lock);
    tof_mm[k] = (timeout || mm >= 1200) ? -1 : mm;  // the VL53L0X reads 8190 when nothing is in range
  }
}

// ── battery ──
static float battery_v() {  // 8 readings averaged against ADC noise
  uint32_t mv = 0;
  for (int k = 0; k < 8; k++) mv += analogReadMilliVolts(PIN_BATTERY);
  return mv / 8000.0f * BATTERY_DIVIDER;
}
static float battery_shown = 0;  // for status and the head: smoothed over ~1 s in battery_guard (01.12.: the raw value jumped 7.1-7.4 V)
static float battery_display() { return battery_shown > 0 ? battery_shown : battery_v(); }

// ── head board link ──
static String head_last;
static uint32_t head_seen = 0;

// camera detections from the head (cam.ino): "det CLASS BEARING SIZE CONF" per class seen, then "det end MS"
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
      if (m && !beats.music) groove_seed = (esp_random() % 10000) / 100.0f;  // a new song: other moves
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
    else if (c != '\r' && buf.length() < 1000) buf += c;  // "sounds ..." can be long
  }
}

#include "walk.h"
static volatile bool walk_pending = false;  // ramping to HOME, then the policy takes over
#include "brain.h"

// ── storage ──
static void load_prefs() {
  prefs.begin("ducky", true);
  for (int i = 0; i < NJOINTS; i++) {
    trim_deg[i] = prefs.getFloat((String("t_") + JOINTS[i].name).c_str(), 0.0f);
    joint_dir[i] = prefs.getChar((String("d_") + JOINTS[i].name).c_str(), 1);
  }
  pca_osc = prefs.getUInt("osc", 25000000);
  voice_seed = prefs.getUInt("vseed", 1911);
  for (int k = 0; k < 3; k++) imu_map[k] = prefs.getChar((String("im") + k).c_str(), k + 1);
  prefs.end();
}

static void save_trims() {
  prefs.begin("ducky", false);
  for (int i = 0; i < NJOINTS; i++) {
    prefs.putFloat((String("t_") + JOINTS[i].name).c_str(), trim_deg[i]);
    prefs.putChar((String("d_") + JOINTS[i].name).c_str(), joint_dir[i]);
  }
  prefs.putUInt("osc", pca_osc);
  for (int k = 0; k < 3; k++) prefs.putChar((String("im") + k).c_str(), imu_map[k]);
  prefs.end();
}

static void save_wifi(const String &ssid, const String &pass) {
  prefs.begin("ducky", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();
}

// ── status JSON ──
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
  s += ",\"gyro\":[" + String(gyro[0], 3) + "," + String(gyro[1], 3) + "," + String(gyro[2], 3) + "]";
  s += ",\"gravity\":[" + String(grav[0], 3) + "," + String(grav[1], 3) + "," + String(grav[2], 3) + "]";
  s += ",\"gravity_trunk\":[" + String(grav_trunk[0], 3) + "," + String(grav_trunk[1], 3) + "," + String(grav_trunk[2], 3) + "]";
  s += ",\"imu_map\":[" + String(imu_map[0]) + "," + String(imu_map[1]) + "," + String(imu_map[2]) + "]";
  s += ",\"walk\":{\"on\":" + String(walking ? "true" : "false") + ",\"standing_up\":" + String(standing_up ? "true" : "false") + ",\"pending\":" + String(walk_pending ? "true" : "false") +
       ",\"ms\":" + String(walk_ms, 1) + ",\"cmd\":[" + String(cmd_vx, 2) + "," + String(cmd_vy, 2) + "," + String(cmd_wz, 2) +
       "],\"stopped\":\"" + walk_stop_reason + "\"}";
  s += ",\"head\":{\"seen_ms_ago\":" + String(head_seen ? millis() - head_seen : -1) + ",\"last\":\"" + head_last + "\"}";
  s += ",\"brain\":" + brain_json();
  s += ",\"music\":{\"on\":" + String(beats.music ? "true" : "false") + ",\"bpm\":" + String(beats.bpm(), 1) +
       ",\"confidence\":" + String(beats.conf, 2) + "}";
  s += ",\"camera\":{";  // newest detection per class, null when older than 1 s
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
  s += "],\"sounds\":[";  // in the head's flash
  for (int a = 0, n = 0; a < (int)head_sounds.length(); n++) {
    int b = head_sounds.indexOf(',', a);
    if (b < 0) b = head_sounds.length();
    s += String(n ? "," : "") + "\"" + head_sounds.substring(a, b) + "\"";
    a = b + 1;
  }
  s += "]}";
  return s;
}

// ── HTTP API ──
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
  server.on("/api/joint", [] {  // ?name=left_knee&deg=12.5
    int i = joint_index(server.arg("name"));
    if (i < 0) return reply(400, "{\"error\":\"unknown joint\"}");
    if (walking) walk_stop("manual joint command");
    walk_pending = false;
    set_joint(i, server.arg("deg").toFloat());
    reply(200, "{\"ok\":true}");
  });
  server.on("/api/home", [] { if (walking) walk_stop("home"); walk_pending = false; all_home(); reply(200, "{\"ok\":true}"); });
  server.on("/api/off", [] { if (walking) walk_stop("off"); walk_pending = false; all_off(); reply(200, "{\"ok\":true}"); });
  server.on("/api/walk", [] {  // ?on=1: ramp to HOME, then the walk policy; ?on=0: stop and hold HOME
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
  server.on("/api/cmd", [] {  // ?vx=0.2&vy=0&wz=0 (m/s, rad/s); resend at least every second, else he stops
    cmd_vx = constrain(server.arg("vx").toFloat(), -0.15f, 0.35f);
    cmd_vy = constrain(server.arg("vy").toFloat(), -0.2f, 0.2f);
    cmd_wz = constrain(server.arg("wz").toFloat(), -1.5f, 1.5f);
    cmd_at = millis();
    reply(200, "{\"ok\":true}");
  });
  server.on("/api/dir", [] {  // ?name=left_knee&sign=-1: the servo turns the other way than the sim joint
    int i = joint_index(server.arg("name"));
    if (i < 0) return reply(400, "{\"error\":\"unknown joint\"}");
    joint_dir[i] = server.arg("sign").toInt() < 0 ? -1 : 1;
    reply(200, "{\"ok\":true}");
  });
  server.on("/api/imu_map", [] {  // ?x=1&y=2&z=3: chip axis (1..3, minus = flipped) for trunk x (forward), y (left), z (up)
    const char *k[3] = {"x", "y", "z"};
    for (int a = 0; a < 3; a++) {
      int v = server.arg(k[a]).toInt();
      if (abs(v) < 1 || abs(v) > 3) return reply(400, "{\"error\":\"use 1..3 or -1..-3\"}");
      imu_map[a] = v;
    }
    reply(200, "{\"ok\":true}");
  });
  server.on("/api/trim", [] {  // ?name=left_knee&deg=-3 (servo centre offset; /api/save keeps it)
    int i = joint_index(server.arg("name"));
    if (i < 0) return reply(400, "{\"error\":\"unknown joint\"}");
    trim_deg[i] = constrain(server.arg("deg").toFloat(), -30.0f, 30.0f);
    servo_out(i);
    reply(200, "{\"ok\":true}");
  });
  server.on("/api/save", [] { save_trims(); reply(200, "{\"ok\":true}"); });
  server.on("/api/brain", [] {  // ?on=1|0: let him live on his own (explore, play, greet, dance, sleep)
    if (server.hasArg("on")) brain_set(server.arg("on") == "1");
    reply(200, brain_json());
  });
  server.on("/api/things", [] { reply(200, things_json()); });  // his map of things (dead reckoning, rough)
  server.on("/api/standup", [] {  // get up now (StandUp policy); ?auto=0|1: get up by itself after a fall while walking
    if (server.hasArg("auto")) auto_standup = server.arg("auto") == "1";
    else standup_start(false);
    reply(200, String("{\"ok\":true,\"auto\":") + (auto_standup ? "true" : "false") + "}");
  });
  server.on("/api/groove", [] {  // ?on=0|1
    if (server.hasArg("on")) groove_on = server.arg("on") == "1";
    reply(200, String("{\"on\":") + (groove_on ? "true" : "false") + ",\"music\":" + (beats.music ? "true" : "false") +
                ",\"bpm\":" + String(beats.bpm(), 1) + ",\"confidence\":" + String(beats.conf, 2) + "}");
  });
  server.on("/api/voice", [] {  // ?name=happy | ?say=hallo%20ducky&mood=happy | ?seed=N (stores the voice)
    if (server.hasArg("seed")) {
      voice_seed = server.arg("seed").toInt();
      prefs.begin("ducky", false); prefs.putUInt("vseed", voice_seed); prefs.end();
    }
    if (server.hasArg("say")) say("say:" + (server.hasArg("mood") ? server.arg("mood") : String("neutral")) + ":" + server.arg("say"));
    else if (server.hasArg("name")) say(server.arg("name"));
    reply(200, String("{\"ok\":true,\"seed\":") + voice_seed + "}");
  });
  server.on("/api/sound", [] {  // ?name=quack_1 (a file in the head's flash)
    if (!head_has_sound(server.arg("name"))) return reply(404, "{\"error\":\"no such sound on the head\"}");
    play(server.arg("name"));
    reply(200, "{\"ok\":true}");
  });
  // sound files live in the head's flash since 25.11.
  server.on("/api/upload", [] { reply(410, "{\"error\":\"sounds live on the head: tools/upload_sounds.py --host ducky-cam.local\"}"); });
  // firmware over Wi-Fi: curl -F "file=@build_trunk/trunk.ino.bin" http://ducky.local/api/ota  (servos go limp, then restart)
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
  server.on("/api/log", [] {  // ?since=N: text written since byte N; header X-Log-Next = N for the next call
    uint32_t total = Log.total, since = server.hasArg("since") ? strtoul(server.arg("since").c_str(), nullptr, 10) : 0;
    if (since > total || total - since > LogTee::CAP) since = total > LogTee::CAP ? total - LogTee::CAP : 0;
    String out;
    out.reserve(total - since);
    for (uint32_t i = since; i < total; i++) out += Log.ring[i % LogTee::CAP];
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.sendHeader("X-Log-Next", String(total));
    server.send(200, "text/plain; charset=utf-8", out);
  });
  server.on("/api/console", [] {  // ?line=status  (as typed in the serial monitor; output shows in /api/log)
    String line = server.arg("line");
    Log.printf("> %s\n", line.c_str());
    reply(200, "{\"ok\":true}");
    console_exec(line);
  });
  server.on("/api/delete", [] { reply(410, "{\"error\":\"sounds live on the head: http://ducky-cam.local/api/delete?name=NAME\"}"); });
  server.on("/api/wifi", [] {  // ?ssid=...&pass=...  then restart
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
    WiFi.mode(WIFI_AP);
    WiFi.softAP("Ducky-Setup", "quackquack");
    Log.printf("Wi-Fi: no network, own access point Ducky-Setup (quackquack), http://%s\n", WiFi.softAPIP().toString().c_str());
  }
  if (MDNS.begin("ducky")) MDNS.addService("http", "tcp", 80);
}

// ── serial console ──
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
  if (rest.startsWith("\"")) {  // "first argument with spaces" (e.g. wifi "My Network" password)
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
  } else if (cmd == "cmd") {  // cmd VX VY WZ (stays for 1 s, resend)
    float v[3] = {0, 0, 0};
    sscanf(rest.c_str(), "%f %f %f", &v[0], &v[1], &v[2]);
    cmd_vx = constrain(v[0], -0.15f, 0.35f); cmd_vy = constrain(v[1], -0.2f, 0.2f); cmd_wz = constrain(v[2], -1.5f, 1.5f);
    cmd_at = millis();
  }
  else if (cmd == "save") { save_trims(); Log.println("trims saved"); }
  else if (cmd == "osc") { pca_osc = a1.toInt(); pca_init(); Log.printf("PCA9685 oscillator %u\n", pca_osc); }
  else if (cmd == "wifi") { save_wifi(a1, a2); Log.println("Wi-Fi saved, restarting"); delay(200); ESP.restart(); }
  else if (cmd == "l") {  // list the sounds in the head's flash
    Log.printf("sounds on the head: %s\n", head_sounds.length() ? head_sounds.c_str() : "(none, or no head)");
  } else if (cmd == "v") {  // v NAME: computed voice (happy, curious, sad, sleepy, annoyed, startled, proud, ouch, play,
                             // greet, chirp, coo, peck, inquire, alarm, wheee, sing, snore)
    say(a1); Log.printf("voice %s\n", a1.c_str());
  } else if (cmd == "say") {  // say MOOD TEXT  (MOOD: neutral question happy sad angry excited)
    say("say:" + a1 + ":" + a2); Log.printf("say (%s) %s\n", a1.c_str(), a2.c_str());
  } else if (cmd == "vseed") {  // vseed N: another personality, stored
    voice_seed = a1.toInt();
    prefs.begin("ducky", false); prefs.putUInt("vseed", voice_seed); prefs.end();
    say("greet"); Log.printf("voice seed %u\n", (unsigned)voice_seed);
  } else if (cmd == "p") {  // p NAME: play a sound
    if (!head_has_sound(a1)) { Log.println("no such sound on the head (l lists them)"); return; }
    play(a1);
    Log.printf("playing %s\n", a1.c_str());
  }
  else Log.println("status | j NAME DEG | home | off | trim NAME DEG | save | wifi SSID PASS | osc HZ | walk on|off | cmd VX VY WZ | l | p SOUND | standup | brain on|off | v NAME | say MOOD TEXT | vseed N");
}

// 01.12.: why the board (re)started, so a reset from a supply dip shows in the log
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
  Serial.begin(115200);
  delay(1000);
  Serial1.begin(115200, SERIAL_8N1, PIN_HEAD_RX, PIN_HEAD_TX);
  i2c_lock = xSemaphoreCreateMutex();
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  analogReadResolution(12);
  load_prefs();
  pca_init();
  imu_init();
  tof_init();
  Log.printf("Ducky trunk: started after %s\n", reset_reason());
  Log.printf("Ducky trunk: PCA9685 %s, IMU %s, ToF %s, battery %.2f V\n", pca_ok ? "ok" : "MISSING",
                imu_ok ? "ok" : "missing", tof_ok[0] ? "ok" : "missing", battery_v());
  walk_init();  // self-test, then the 50 Hz control task (IMU, ramps, policy)
  pet_selftest();
  beak_joint = joint_index("beak");
  say("greet");
  setup_wifi();
  setup_server();
}

// ── low battery (2S NP-F: 8.4 V full, 7.2-7.4 nominal) ──
// The UBEC and the MP1584 do not switch off by themselves, so the firmware does: the voltage averaged over ~5 s (servo
// current dips do not count), below 6.4 V for 10 s: stop walking, brain off, "sleepy"; below 6.2 V for 10 s: all servos
// limp and deep sleep (the switch then has to go off: the head board and the MP1584 still draw ~150 mA).
// Below 3 V there is no battery (USB only): nothing happens.
// The PCA9685 wakes from a power dropout (loose 3V3/GND) asleep, with its default 200 Hz: outputs stop or come out
// wrong. Check MODE1 every 500 ms; after a reset set it up again and leave every servo limp (no jump back).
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
  if (pca_ok && !(mode1 & 0x10)) return;  // awake as we left it
  Log.printf("PCA9685 %s: set up again, all servos limp\n", pca_ok ? "was reset (power dropout?)" : "back");
  if (walking) walk_stop("PCA9685 reset");
  walk_pending = false;
  pca_init();
  all_off();
}

static void battery_guard() {  // every 100 ms
  static float avg = 0;
  static uint32_t low_since = 0, empty_since = 0;
  static bool warned = false;
  float v = battery_v();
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
  if (avg > 6.6f) warned = false;  // charged or swapped
  if (empty_since && now - empty_since > 10000) {
    Log.printf("battery empty (%.2f V): all limp, deep sleep. Switch him off and charge.\n", avg);
    if (walking) walk_stop("battery empty");
    walk_pending = false;
    all_off();
    say("snore");
    delay(2500);
    esp_deep_sleep_start();
  }
}

void loop() {
  static uint32_t last = millis(), beat = 0;
  server.handleClient();
  console();
  head_poll();
  uint32_t now = millis();
  if (now - last >= 100) {
    last = now;
    if (beats.music && now - beats.at > 1000) beats.music = false;  // head silent: no beat
    tof_update(); brain_tick(); battery_guard(); pca_watchdog();
  }
  if (walk_pending) {  // HOME reached (ramps done): hand over to the policy
    float worst = 0;
    for (int j = 0; j < WALK_ACT; j++) {
      int i = walk_servo[j];
      worst = fmaxf(worst, fabsf(target_deg[i] - current_deg[i]));
      if ((int32_t)(now - wake_at[i]) < 0) worst = 99;  // still waiting for its wake slot
    }
    if (worst < 0.5f) { walk_pending = false; walk_stop_reason = ""; walking = true; Log.println("walking"); }
  }
  if (now - beat > 2000) {  // the head board sees the trunk is alive
    beat = now;
    Serial1.printf("trunk %lu %.2f\n", now / 1000, battery_display());
    static uint32_t wifi_sent = 0;
    if (!ap_mode && now - wifi_sent > 15000) {  // the head takes our network (it stores it only when it changed)
      wifi_sent = now;
      prefs.begin("ducky", true);
      Serial1.printf("wifi %s\t%s\n", prefs.getString("ssid", "").c_str(), prefs.getString("pass", "").c_str());
      prefs.end();
    }
  }
}
