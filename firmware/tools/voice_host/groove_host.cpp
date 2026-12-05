// Host check of cam/beat.h: synthetic music at a few tempos and plain noise -> tempo, confidence, music flag.
// g++ -O2 -o groove_host.bin groove_host.cpp
#include <cstdio>
#include <cstdlib>
#include <random>
#include "../../cam/beat.h"
int main() {
  std::mt19937 rng(1);
  std::normal_distribution<float> nz(0, 1);
  const int SR = 16000, FR = SR / 100;
  for (float bpm : {90.f, 100.f, 120.f, 128.f, 150.f, 0.f}) {
    groove::BeatTracker bt;
    double beat_len = bpm > 0 ? 60.0 / bpm : 1e9;
    int frames = 12 * 100;
    double phase_err = 0; int nerr = 0;
    for (int f = 0; f < frames; f++) {
      double lvl = 0;
      static double lp = 0;
      for (int i = 0; i < FR; i++) {
        double t = (f * FR + i) / (double)SR;
        double tb = fmod(t, beat_len), th = fmod(t + beat_len / 2, beat_len);
        double kick = bpm > 0 ? exp(-tb * 25) * sin(2 * M_PI * 60 * tb) : 0;
        double hat = bpm > 0 ? 0.3 * exp(-th * 60) * nz(rng) : 0;
        double pad = 0.1 * sin(2 * M_PI * 220 * t) * (bpm > 0) + 0.05 * nz(rng) * (bpm == 0 ? 3 : 1);
        double x = 0.3 * (kick + hat + pad);
        lp += (x - lp) * 0.057;  // one-pole low-pass ~150 Hz at 16 kHz, as in the firmware
        lvl += fabs(lp);
      }
      bt.feed(lvl / FR);
      if (bpm > 0 && f > 800) {  // after 8 s: beat phase vs the true beat
        double tb = (f * 0.01) / beat_len, e = (bt.beat - floor(bt.beat)) - (tb - floor(tb));
        e -= round(e); phase_err += fabs(e); nerr++;
      }
    }
    printf("true %5.0f BPM: tracked %6.1f BPM, conf %.2f, music %s, phase error %.2f beats\n", bpm, bt.bpm(), bt.conf,
           bt.music ? "yes" : "no", nerr ? phase_err / nerr : 0.0);
  }
}
