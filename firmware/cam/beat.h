#pragma once
#include <math.h>
#include <stdint.h>

namespace groove {

struct BeatTracker {
  static const int FPS = 100, N = 600, LAG_MIN = 35, LAG_MAX = 86;
  float onset[N] = {0};
  int head = 0, frames = 0;
  float prev_log = 0, slow = 0, level_avg = 0;
  float period = 50, conf = 0;
  double beat = 0;
  bool music = false;

  void feed(float level) {
    float lg = log10f(level + 1e-4f);
    float d = lg - prev_log; prev_log = lg;
    float o = d > 0 ? d : 0;
    slow += (o - slow) * 0.02f;
    float on = fmaxf(o - slow, 0.0f);
    onset[head] = on; head = (head + 1) % N; frames++;
    level_avg += (level - level_avg) * 0.01f;
    if (frames % 50 == 0 && frames >= N / 2) tempo();
    beat += 1.0 / period;
    double frac = beat - floor(beat);
    double err = frac < 0.5 ? -frac : 1.0 - frac;
    if (on > 0.02f && fabs(err) < 0.25) beat += 0.15 * err * fminf(on * 10.0f, 1.0f);
    music = conf > 0.35f && level_avg > 0.002f;
  }
  float at(int back) const { return onset[(head - 1 - back + 2 * N) % N]; }
  void tempo() {
    int n = frames < N ? frames : N;
    double e0 = 0;
    for (int i = 0; i < n; i++) e0 += at(i) * at(i);
    if (e0 < 1e-9) { conf = 0; return; }
    double best = 0; int lag = 50;
    for (int L = LAG_MIN; L <= LAG_MAX; L++) {
      double s = 0;
      for (int i = 0; i + L < n; i++) s += at(i) * at(i + L);
      s /= (n - L);
      double w = 1.0 - 0.25 * fabs(log2(6000.0 / L / 120.0));
      if (s * w > best) { best = s * w; lag = L; }
    }
    auto ac = [&](int L) { double s = 0; for (int i = 0; i + L < n; i++) s += at(i) * at(i + L); return s / (n - L); };
    double a = ac(lag - 1), b = ac(lag), c = ac(lag + 1), den = a - 2 * b + c;
    double fl = lag + (fabs(den) > 1e-12 ? 0.5 * (a - c) / den : 0.0);
    period += (fl - period) * 0.5;
    conf = fminf((float)(b / (e0 / n)), 1.0f);
    int P = (int)lround(period), best_off = 0; double best_sum = -1;
    for (int off = 0; off < P; off++) {
      double s = 0;
      for (int k = 0; k < 4; k++) { int i = off + k * P; if (i < n) s += at(i) + 0.5 * (i > 0 ? at(i - 1) : 0) + 0.5 * at(i + 1); }
      if (s > best_sum) { best_sum = s; best_off = off; }
    }
    double want = best_off / period, frac = beat - floor(beat), e = want - frac;
    e -= floor(e + 0.5);
    beat += 0.5 * e;
  }
  float bpm() const { return 60.0f * FPS / period; }
};

}
