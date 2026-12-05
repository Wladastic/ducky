// Head audio (25.11.: mic and speaker sit in the head, not at the trunk's DevKit). MAX98357A amp and INMP441 mic share
// one I2S port in full duplex, BCLK and WS wired to both: 22050 Hz, 32-bit stereo slots (the INMP441 needs 64 clocks per
// frame; the amp takes the same). Pins: IO14, IO21, IO46, IO2 go only to the headers (board schematic ESP32CAM_V1.1: camera
// on 4-18, white LED on IO1, TF slot on 38-40, trunk link 41/42; IO0 and IO45 are boot straps, U0R/U0T flash the board).
//
// The trunk asks over the UART link: "voice SEED NAME" (computed voice, voice.h) or "play NAME" (a sound file); the head
// answers with the beak opening while it speaks ("beak DEG") and, at 10 Hz, the beat it hears ("music M BEAT BPM CONF LEVEL").
// Sound files live in the head's flash (LittleFS on the 9.9 MB "spiffs" partition, cam/partitions.csv): /s/NAME.raw, 16-bit mono 22050 Hz,
// uploaded with tools/upload_sounds.py (POST /api/upload?name=NAME, raw body).
#pragma once
#include <ESP_I2S.h>
#include <LittleFS.h>
#include "voice.h"
#include "beat.h"

static const int PIN_I2S_BCLK = 14, PIN_I2S_WS = 21, PIN_AMP_DIN = 46, PIN_MIC_SD = 2;
static const uint32_t AUDIO_RATE = 22050;  // = voice::SR and the rate of the sound files
// The head's 5 V comes from one TSR 1-2450 (1 A) that also feeds the board, camera and Wi-Fi; the amp draws 0.5 A and more
// in peaks at full scale, so the samples go out at half amplitude (a quarter of the power).
static const float AMP_GAIN = 0.5f;

static I2SClass i2s;
static bool audio_ok = false, fs_ok = false;
static SemaphoreHandle_t audio_lock;
static String audio_request;  // "voice:SEED:NAME" or "/s/NAME.raw"; a new request cuts the playing one off
static groove::BeatTracker beats;

static void audio_ask(const String &r) {
  xSemaphoreTake(audio_lock, portMAX_DELAY);
  audio_request = r;
  xSemaphoreGive(audio_lock);
}
static bool audio_cut() {  // a new request is waiting
  xSemaphoreTake(audio_lock, portMAX_DELAY);
  bool next = audio_request.length() > 0;
  xSemaphoreGive(audio_lock);
  return next;
}

static void amp_write(const int16_t *pcm, size_t n) {  // mono 16-bit -> the same sample in both 32-bit slots
  static int32_t st[2 * 256];
  for (size_t i = 0; i < n;) {
    size_t m = 0;
    for (; m < 256 && i < n; m++, i++) st[2 * m] = st[2 * m + 1] = (int32_t)(pcm[i] * AMP_GAIN) * 65536;
    i2s.write((uint8_t *)st, m * 8);
  }
}

static String sound_list() {  // "quack_1,quack_2"
  String s;
  if (!fs_ok) return s;
  File dir = LittleFS.open("/s");
  for (File f = dir ? dir.openNextFile() : File(); f; f = dir.openNextFile()) {
    String n = f.name();
    if (n.endsWith(".raw")) s += (s.length() ? "," : "") + n.substring(0, n.length() - 4);
  }
  return s;
}

static void sound_task(void *) {
  static int16_t pcm[512];
  static voice::P duck(1911);
  for (;;) {
    xSemaphoreTake(audio_lock, portMAX_DELAY);
    String req = audio_request;
    audio_request = "";
    xSemaphoreGive(audio_lock);
    if (!req.length()) { vTaskDelay(10); continue; }
    if (req.startsWith("voice:")) {
      int c = req.indexOf(':', 6);
      uint32_t seed = req.substring(6, c).toInt();
      if (duck.seed != seed) duck = voice::P(seed);
      voice::Buf v;
      if (c > 0 && voice::render(duck, req.c_str() + c + 1, esp_random() % 1000, v)) {
        for (size_t i = 0; i < v.size();) {
          size_t n = 0;
          float pk = 0;
          for (; n < 512 && i < v.size(); n++, i++) { pcm[n] = (int16_t)constrain(v[i] * 32767.0f, -32768.0f, 32767.0f); pk = fmaxf(pk, fabsf(v[i])); }
          amp_write(pcm, n);
          Serial1.printf("beak %.0f\n", fminf(pk * 45.0f, 28.0f));  // the trunk opens the beak with the voice
          if (audio_cut()) break;
        }
        Serial1.print("beak 0\n");
      }
      continue;
    }
    File f = fs_ok ? LittleFS.open(req) : File();
    while (f && f.available()) {
      size_t n = f.read((uint8_t *)pcm, sizeof(pcm)) / 2;
      amp_write(pcm, n);
      if (audio_cut()) break;
    }
    if (f) f.close();
  }  // silence between sounds: the I2S driver clears its buffers (auto_clear)
}

static void mic_task(void *) {
  static int32_t raw[2 * 128];
  float lp = 0;
  double sum = 0;
  int count = 0, frame = 0;
  for (;;) {
    size_t got = i2s.readBytes((char *)raw, sizeof(raw)) / 8;
    if (!got) { vTaskDelay(10); continue; }
    for (size_t i = 0; i < got; i++) {
      float x = (raw[2 * i] >> 8) / 8388608.0f;  // left slot (L/R at GND), 24-bit sample in the top of the 32-bit slot
      lp += (x - lp) * 0.042f;                  // ~150 Hz low-pass at 22.05 kHz: kick and bass
      sum += fabsf(lp);
      if (++count == (frame % 2 ? 221 : 220)) {  // 10 ms frames (220.5 samples)
        beats.feed(sum / count);
        sum = 0; count = 0; frame++;
      }
    }
  }
}

static void audio_init() {
  audio_lock = xSemaphoreCreateMutex();
  fs_ok = LittleFS.begin(true);  // formats the "spiffs" partition on first use
  if (fs_ok && !LittleFS.exists("/s")) LittleFS.mkdir("/s");
  i2s.setPins(PIN_I2S_BCLK, PIN_I2S_WS, PIN_AMP_DIN, PIN_MIC_SD);
  audio_ok = i2s.begin(I2S_MODE_STD, AUDIO_RATE, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO);
  if (!audio_ok) return;
  // core 1: the detector and Wi-Fi run on core 0
  xTaskCreatePinnedToCore(sound_task, "sound", 12288, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(mic_task, "mic", 4096, nullptr, 1, nullptr, 1);
}

// trunk line "voice SEED NAME" / "play NAME"; returns false if it was neither
static bool audio_line(const String &line) {
  if (line.startsWith("voice ")) {
    int sp = line.indexOf(' ', 6);
    if (sp > 0) audio_ask("voice:" + line.substring(6, sp) + ":" + line.substring(sp + 1));
    return true;
  }
  if (line.startsWith("play ")) {
    audio_ask("/s/" + line.substring(5) + ".raw");
    return true;
  }
  return false;
}
