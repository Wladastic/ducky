// Ducky head board (ESP32-S3-CAM, OV3660; pins as CAMERA_MODEL_ESP32S3_EYE): camera stream over Wi-Fi,
// UART link to the trunk board, speaker and microphone (audio.h: voice, sound files, beat tracker).
//
// Wi-Fi: the trunk board sends its network over the UART link ("wifi SSID<TAB>PASS"), the head stores it, so only
// the trunk needs setting up. Serial command `wifi SSID PASS` works too. Without a network: access point
// "Ducky-Cam-Setup" (password quackquack). In the home network: http://ducky-cam.local
//   /         page with the live picture       /stream   MJPEG stream (one viewer at a time)
//   /capture  one JPEG                         /status   JSON
//   /det      the detector's last result (JSON), also sent to the trunk at 10 Hz as "det CLASS BEARING SIZE CONF"
//   POST /api/upload?name=NAME (raw body: 16-bit mono 22050 Hz), /api/delete?name=NAME   sound files (tools/upload_sounds.py)
//
// Detector (19.11.): the policy on the trunk does not get pixels but what a tiny detector finds, like in the sim
// (claude-lab/xgoduck-explorer/pet_env.py): the frame is decoded at 1/8 (80 x 60), every pixel classified by colour,
// and per class the widest blob gives bearing (-1 left .. 1 right over the 66 deg view), angular size (rad) and a
// confidence. Classes: toy (strongly coloured: balls, plushies), person (skin tones: hands, faces, bare feet;
// rough, a learned detector can replace it later).
#include <Preferences.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "img_converters.h"
#include "audio.h"

// CAMERA_MODEL_ESP32S3_EYE (from an Amazon review of this board; check the SD pins once it is here)
#define PWDN_GPIO_NUM -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 15
#define SIOD_GPIO_NUM 4
#define SIOC_GPIO_NUM 5
#define Y2_GPIO_NUM 11
#define Y3_GPIO_NUM 9
#define Y4_GPIO_NUM 8
#define Y5_GPIO_NUM 10
#define Y6_GPIO_NUM 12
#define Y7_GPIO_NUM 18
#define Y8_GPIO_NUM 17
#define Y9_GPIO_NUM 16
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM 7
#define PCLK_GPIO_NUM 13
static const int PIN_TRUNK_TX = 41, PIN_TRUNK_RX = 42;  // cross with the trunk's 18 (RX) / 17 (TX)

static Preferences prefs;
static bool cam_ok = false, ap_mode = false;
static String trunk_last;
static uint32_t trunk_seen = 0;
static httpd_handle_t httpd = nullptr;

static bool camera_init() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM; c.pin_d1 = Y3_GPIO_NUM; c.pin_d2 = Y4_GPIO_NUM; c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM; c.pin_d5 = Y7_GPIO_NUM; c.pin_d6 = Y8_GPIO_NUM; c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM; c.pin_pclk = PCLK_GPIO_NUM; c.pin_vsync = VSYNC_GPIO_NUM; c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM; c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_VGA;  // 640x480: enough for detection on the PC, light on Wi-Fi
  c.jpeg_quality = 12;
  c.fb_count = psramFound() ? 2 : 1;
  c.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;
  if (esp_camera_init(&c) != ESP_OK) return false;
  sensor_t *s = esp_camera_sensor_get();
  if (s && s->id.PID == OV3660_PID) { s->set_vflip(s, 1); s->set_brightness(s, 1); s->set_saturation(s, -1); }
  return true;
}

// ── detector ──
static const int DW = 80, DH = 60;
static const float HFOV = 1.15f;  // 66 deg
struct Det { bool seen; float bearing, size, conf; };
static Det det[2];
static const char *DET_NAME[2] = {"toy", "person"};
static uint32_t det_ms = 0, det_frames = 0;
static SemaphoreHandle_t det_lock;

static bool det_swap = true;  // jpg2rgb565 writes the high byte first; serial `swap` flips it if colours come out wrong
static int classify(uint16_t px) {  // RGB565 -> -1 none, 0 toy, 1 person
  if (det_swap) px = (px >> 8) | (px << 8);
  float r = ((px >> 11) & 31) / 31.0f, g = ((px >> 5) & 63) / 63.0f, b = (px & 31) / 31.0f;
  float mx = fmaxf(r, fmaxf(g, b)), mn = fminf(r, fminf(g, b)), d = mx - mn;
  if (mx < 0.25f || d < 0.08f) return -1;
  float sat = d / mx, h;
  if (mx == r) h = fmodf((g - b) / d, 6.0f); else if (mx == g) h = (b - r) / d + 2.0f; else h = (r - g) / d + 4.0f;
  h *= 60.0f; if (h < 0) h += 360.0f;
  if (sat > 0.55f && mx > 0.35f) return 0;                                  // vivid colour: a toy
  if (h > 5 && h < 45 && sat > 0.18f && sat < 0.55f && mx > 0.35f && r > g && g > b) return 1;  // skin
  return -1;
}

static void detect_task(void *) {
  static uint8_t rgb[DW * DH * 2];
  for (;;) {
    uint32_t t0 = millis();
    camera_fb_t *fb = cam_ok ? esp_camera_fb_get() : nullptr;
    if (!fb) { vTaskDelay(200); continue; }
    bool ok = fb->format == PIXFORMAT_JPEG && fb->width / 8 == DW && fb->height / 8 == DH &&
              jpg2rgb565(fb->buf, fb->len, rgb, JPG_SCALE_8X);
    esp_camera_fb_return(fb);
    if (ok) {
      Det out[2];
      for (int k = 0; k < 2; k++) {
        // column profile of the class, then the widest run of columns with enough of it
        int col[DW] = {0}, total = 0;
        for (int y = 0; y < DH; y++)
          for (int x = 0; x < DW; x++)
            if (classify(((uint16_t *)rgb)[y * DW + x]) == k) { col[x]++; total++; }
        int best_w = 0, best_x0 = 0, best_n = 0, x0 = -1, n = 0;
        for (int x = 0; x <= DW; x++) {
          bool on = x < DW && col[x] >= 2;
          if (on) { if (x0 < 0) { x0 = x; n = 0; } n += col[x]; }
          else if (x0 >= 0) { if (n > best_n) { best_n = n; best_w = x - x0; best_x0 = x0; } x0 = -1; }
        }
        bool seen = best_n >= 12;  // at least ~12 pixels of 4800
        float cx = best_x0 + best_w / 2.0f;
        out[k] = {seen, seen ? (cx / DW) * 2 - 1 : 0, seen ? best_w * HFOV / DW : 0, fminf(best_n / 60.0f, 1.0f)};
      }
      xSemaphoreTake(det_lock, portMAX_DELAY);
      det[0] = out[0]; det[1] = out[1]; det_ms = millis(); det_frames++;
      xSemaphoreGive(det_lock);
      for (int k = 0; k < 2; k++)
        if (out[k].seen) Serial1.printf("det %s %.3f %.3f %.2f\n", DET_NAME[k], out[k].bearing, out[k].size, out[k].conf);
      Serial1.printf("det end %lu\n", (unsigned long)(millis() - t0));
    }
    int wait = 100 - (int)(millis() - t0);
    vTaskDelay(wait > 5 ? wait : 5);
  }
}

static esp_err_t det_handler(httpd_req_t *req) {
  xSemaphoreTake(det_lock, portMAX_DELAY);
  String s = "{\"age_ms\":" + String(millis() - det_ms) + ",\"frames\":" + String(det_frames);
  for (int k = 0; k < 2; k++)
    s += ",\"" + String(DET_NAME[k]) + "\":" + (det[k].seen ? "{\"bearing\":" + String(det[k].bearing, 3) + ",\"size\":" +
         String(det[k].size, 3) + ",\"conf\":" + String(det[k].conf, 2) + "}" : String("null"));
  s += "}";
  xSemaphoreGive(det_lock);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, s.c_str(), s.length());
}

// ── HTTP ──
static const char PAGE[] = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Ducky cam</title>
<style>body{background:#111;color:#ddd;font-family:sans-serif;margin:12px}img{max-width:100%}</style></head>
<body><h3>Ducky cam</h3><img src="/stream"><pre id="s"></pre>
<script>setInterval(async()=>{s.textContent=JSON.stringify(await (await fetch('/status')).json(),null,1)},3000)</script>
</body></html>)HTML";

static esp_err_t page_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, PAGE, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t status_handler(httpd_req_t *req) {
  String s = "{\"camera\":" + String(cam_ok ? "true" : "false") + ",\"psram\":" + String(psramFound() ? "true" : "false") +
             ",\"wifi\":\"" + String(ap_mode ? "ap" : "sta") + "\",\"rssi\":" + String(ap_mode ? 0 : WiFi.RSSI()) +
             ",\"uptime_s\":" + String(millis() / 1000) + ",\"trunk\":{\"seen_ms_ago\":" +
             String(trunk_seen ? (long)(millis() - trunk_seen) : -1L) + ",\"last\":\"" + trunk_last + "\"}" +
             ",\"audio\":" + String(audio_ok ? "true" : "false") + ",\"music\":{\"on\":" + String(beats.music ? "true" : "false") +
             ",\"bpm\":" + String(beats.bpm(), 1) + ",\"confidence\":" + String(beats.conf, 2) + "}" +
             ",\"sounds\":\"" + sound_list() + "\",\"fs_free_kb\":" + String(fs_ok ? (LittleFS.totalBytes() - LittleFS.usedBytes()) / 1024 : 0) + "}";
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, s.c_str(), s.length());
}

static esp_err_t capture_handler(httpd_req_t *req) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) { httpd_resp_send_500(req); return ESP_FAIL; }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  esp_err_t r = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return r;
}

static esp_err_t stream_handler(httpd_req_t *req) {
  static const char *BOUNDARY = "\r\n--frame\r\n";
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=frame");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  char head[64];
  for (;;) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) return ESP_FAIL;
    int n = snprintf(head, sizeof(head), "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)fb->len);
    esp_err_t r = httpd_resp_send_chunk(req, BOUNDARY, strlen(BOUNDARY));
    if (r == ESP_OK) r = httpd_resp_send_chunk(req, head, n);
    if (r == ESP_OK) r = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (r != ESP_OK) return r;  // viewer gone
  }
}

static volatile bool sounds_changed = true;  // send the list to the trunk

static String query_name(httpd_req_t *req) {  // ?name=..., letters, digits, _ and - only
  char q[96], v[48];
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK || httpd_query_key_value(q, "name", v, sizeof(v)) != ESP_OK) return "";
  String n = v;
  for (char c : n) if (!isalnum((unsigned char)c) && c != '_' && c != '-') return "";
  return n;
}

static esp_err_t json_reply(httpd_req_t *req, const char *status, const String &body) {
  httpd_resp_set_status(req, status);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, body.c_str(), body.length());
}

static esp_err_t upload_handler(httpd_req_t *req) {
  String name = query_name(req);
  if (!fs_ok || !name.length()) return json_reply(req, "400 Bad Request", "{\"error\":\"no file system or bad ?name=\"}");
  String path = "/s/" + name + ".raw";
  File f = LittleFS.open(path, FILE_WRITE);
  if (!f) return json_reply(req, "500 Internal Server Error", "{\"error\":\"cannot write\"}");
  static char buf[2048];
  int left = req->content_len;
  while (left > 0) {
    int n = httpd_req_recv(req, buf, left < (int)sizeof(buf) ? left : sizeof(buf));
    if (n == HTTPD_SOCK_ERR_TIMEOUT) continue;
    if (n <= 0) { f.close(); LittleFS.remove(path); return ESP_FAIL; }
    if (f.write((uint8_t *)buf, n) != (size_t)n) {
      f.close(); LittleFS.remove(path);
      return json_reply(req, "507 Insufficient Storage", "{\"error\":\"flash full\"}");
    }
    left -= n;
  }
  f.close();
  sounds_changed = true;
  return json_reply(req, "200 OK", "{\"ok\":true}");
}

static esp_err_t delete_handler(httpd_req_t *req) {
  String name = query_name(req);
  bool ok = fs_ok && name.length() && LittleFS.remove("/s/" + name + ".raw");
  sounds_changed = true;
  return json_reply(req, ok ? "200 OK" : "404 Not Found", ok ? "{\"ok\":true}" : "{\"error\":\"no such sound\"}");
}

static void start_http() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.max_uri_handlers = 12;
  if (httpd_start(&httpd, &cfg) != ESP_OK) return;
  httpd_uri_t uris[] = {{"/", HTTP_GET, page_handler, nullptr}, {"/status", HTTP_GET, status_handler, nullptr}, {"/det", HTTP_GET, det_handler, nullptr},
                        {"/capture", HTTP_GET, capture_handler, nullptr}, {"/stream", HTTP_GET, stream_handler, nullptr},
                        {"/api/upload", HTTP_POST, upload_handler, nullptr}, {"/api/delete", HTTP_POST, delete_handler, nullptr},
                        {"/api/delete", HTTP_GET, delete_handler, nullptr}};
  for (auto &u : uris) httpd_register_uri_handler(httpd, &u);
}

// ── Wi-Fi ──
static void connect_wifi() {
  prefs.begin("ducky-cam", true);
  String ssid = prefs.getString("ssid", ""), pass = prefs.getString("pass", "");
  prefs.end();
  WiFi.setHostname("ducky-cam");
  WiFi.softAPdisconnect(true);
  if (ssid.length()) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid.c_str(), pass.c_str());
    WiFi.setSleep(false);  // steadier stream
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(200);
  }
  ap_mode = WiFi.status() != WL_CONNECTED;
  if (ap_mode) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP("Ducky-Cam-Setup", "quackquack");
  }
  MDNS.end();
  if (MDNS.begin("ducky-cam")) MDNS.addService("http", "tcp", 80);
  Serial.printf("Wi-Fi: %s, http://%s\n", ap_mode ? "own access point Ducky-Cam-Setup" : ssid.c_str(),
                (ap_mode ? WiFi.softAPIP() : WiFi.localIP()).toString().c_str());
}

static void store_wifi(const String &ssid, const String &pass) {
  prefs.begin("ducky-cam", false);
  bool same = prefs.getString("ssid", "") == ssid && prefs.getString("pass", "") == pass;
  if (!same) { prefs.putString("ssid", ssid); prefs.putString("pass", pass); }
  prefs.end();
  if (!same || ap_mode) connect_wifi();
}

// ── links: trunk over UART, PC over USB serial ──
static void handle_line(const String &line, bool from_trunk) {
  if (line.startsWith("wifi ")) {
    String rest = line.substring(5);
    int sep = rest.indexOf(from_trunk ? '\t' : ' ');
    store_wifi(sep < 0 ? rest : rest.substring(0, sep), sep < 0 ? "" : rest.substring(sep + 1));
  } else if (from_trunk) {
    if (!audio_line(line)) trunk_last = line;
  } else if (line == "status") {
    Serial.printf("audio %s, flash %s, camera %s, PSRAM %s, Wi-Fi %s %s, trunk seen %ld ms ago: %s\n", audio_ok ? "ok" : "FAILED",
                  fs_ok ? "ok" : "FAILED", cam_ok ? "ok" : "FAILED",
                  psramFound() ? "yes" : "no", ap_mode ? "AP" : "STA", (ap_mode ? WiFi.softAPIP() : WiFi.localIP()).toString().c_str(),
                  trunk_seen ? (long)(millis() - trunk_seen) : -1L, trunk_last.c_str());
  } else if (line == "swap") {
    det_swap = !det_swap;
    Serial.printf("detector byte swap %s\n", det_swap ? "on" : "off");
  } else if (line == "det") {
    for (int k = 0; k < 2; k++)
      Serial.printf("%s: %s bearing %.2f size %.3f conf %.2f\n", DET_NAME[k], det[k].seen ? "seen" : "-", det[k].bearing, det[k].size, det[k].conf);
  } else if (line.startsWith("v ")) {  // v NAME: computed voice with the default seed
    audio_line("voice 1911 " + line.substring(2));
  } else if (line.startsWith("p ")) {  // p NAME: a sound file
    audio_line("play " + line.substring(2));
  } else if (line == "l") {
    Serial.printf("sounds: %s\n", sound_list().c_str());
  } else if (line == "music") {
    Serial.printf("music %s, %.1f BPM, confidence %.2f, level %.4f\n", beats.music ? "yes" : "no", beats.bpm(), beats.conf, beats.level_avg);
  } else {
    Serial.println("status | det | swap | wifi SSID PASS | v NAME | p SOUND | l | music");
  }
}

static void poll(Stream &port, String &buf, bool from_trunk) {
  while (port.available()) {
    char c = port.read();
    if (c == '\r' || c == '\n') {
      if (buf.length()) {
        if (from_trunk) trunk_seen = millis();
        String line = buf;
        buf = "";
        line.trim();
        handle_line(line, from_trunk);
      }
    } else if (buf.length() < 200) {
      buf += c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial1.begin(115200, SERIAL_8N1, PIN_TRUNK_RX, PIN_TRUNK_TX);
  cam_ok = camera_init();
  det_lock = xSemaphoreCreateMutex();
  if (cam_ok) xTaskCreatePinnedToCore(detect_task, "detect", 8192, nullptr, 1, nullptr, 0);
  audio_init();
  Serial.printf("Ducky cam: camera %s, PSRAM %s, audio %s, flash %s\n", cam_ok ? "ok" : "FAILED", psramFound() ? "yes" : "no",
                audio_ok ? "ok" : "FAILED", fs_ok ? "ok" : "FAILED");
  connect_wifi();
  start_http();
}

void loop() {
  static String usb, uart;
  static uint32_t beat = 0, music_sent = 0, sounds_sent = 0;
  poll(Serial, usb, false);
  poll(Serial1, uart, true);
  if (audio_ok && millis() - music_sent >= 100) {  // the beat for the trunk's groove (it extrapolates between lines)
    music_sent = millis();
    Serial1.printf("music %d %.3f %.1f %.2f %.4f\n", beats.music ? 1 : 0, beats.beat, beats.bpm(), beats.conf, beats.level_avg);
  }
  if (sounds_changed || millis() - sounds_sent > 10000) {  // the trunk lists them in its /api/status
    sounds_changed = false;
    sounds_sent = millis();
    Serial1.printf("sounds %s\n", sound_list().c_str());
  }
  if (millis() - beat > 2000) {  // the trunk sees the head is alive and where its stream is
    beat = millis();
    Serial1.printf("cam %s %s %d\n", cam_ok ? "ok" : "nocam", (ap_mode ? WiFi.softAPIP() : WiFi.localIP()).toString().c_str(),
                   ap_mode ? 0 : (int)WiFi.RSSI());
  }
  delay(5);
}
