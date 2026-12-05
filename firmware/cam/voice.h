// Ducky's voice, computed on the board (19.11.). C++ twin of tools/duck_voice.py, which is a port of MicroDuck's
// sound synth (microduck/sounds, Apache-2.0, from apirrone/microduck_sounds). One seed = one personality; every tag
// has variants. Tags: alarm greet inquire peck chirp coo wheee sing snore, moods: happy curious sad sleepy annoyed
// startled proud ouch play, and babble(text, mood): duck gibberish that follows the vowels of a phrase.
// voice_render(...) fills a float buffer at VOICE_SR; the caller converts and plays it.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

#include <string>
#include <vector>

namespace voice {

static const int SR = 22050;
static const double TAU = 6.283185307179586;
typedef std::vector<float> Buf;

struct Rng {
  uint64_t s[4];
  bool has_spare = false;
  double spare = 0;
  explicit Rng(uint64_t seed) {
    uint64_t x = seed;
    for (int i = 0; i < 4; i++) {
      x += 0x9E3779B97F4A7C15ull;
      uint64_t z = x;
      z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
      z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
      s[i] = z ^ (z >> 31);
    }
  }
  static uint64_t rotl(uint64_t v, int k) { return (v << k) | (v >> (64 - k)); }
  uint64_t u64() {
    uint64_t r = rotl(s[0] + s[3], 23) + s[0], t = s[1] << 17;
    s[2] ^= s[0]; s[3] ^= s[1]; s[1] ^= s[2]; s[0] ^= s[3]; s[2] ^= t;
    s[3] = rotl(s[3], 45);
    return r;
  }
  double random() { return (u64() >> 11) * (1.0 / 9007199254740992.0); }
  double uniform(double lo, double hi) { return lo + (hi - lo) * random(); }
  int integers(int lo, int hi) { return lo + (int)floor(random() * (hi - lo)); }
  double normal() {
    if (has_spare) { has_spare = false; return spare; }
    double r = 1.0 - random(), th = TAU * random(), mag = sqrt(-2.0 * log(r));
    spare = mag * sin(th); has_spare = true;
    return mag * cos(th);
  }
};

static uint32_t crc32(const char *b) {
  uint32_t crc = 0xFFFFFFFFu;
  for (; *b; b++) {
    crc ^= (uint8_t)*b;
    for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(crc & 1)));
  }
  return crc ^ 0xFFFFFFFFu;
}

struct P {
  uint32_t seed;
  double reg, pitch, spread, glide, brightness, tilt, nasal, skew;
  int formant_n;
  double formant_gain, vib_rate, vib_depth, jitter, breath, quack, am_rate, am_depth, warble_hz, warble_depth, sharp, speed;
  explicit P(uint32_t sd = 1911) {
    Rng r(sd);
    seed = sd;
    const double regs[4] = {-1, 0, 0, 1};
    reg = regs[r.integers(0, 4)] + r.uniform(-0.4, 0.4);
    double base = r.uniform(160, 380);
    pitch = fmin(fmax(base * pow(2.0, reg * 0.45), 110), 620);
    spread = r.uniform(0.4, 1.2); glide = r.uniform(-1, 1);
    brightness = r.uniform(0.05, 0.55); tilt = r.uniform(1.4, 2.8); nasal = r.uniform(0.1, 1.0); skew = r.uniform(-1, 1);
    formant_n = r.integers(1, 6); formant_gain = r.uniform(0, 1.4);
    vib_rate = r.uniform(3.5, 9.5); vib_depth = r.uniform(0, 0.7); jitter = r.uniform(0.03, 0.35); breath = r.uniform(0, 0.30);
    quack = r.uniform(0.2, 1.0); am_rate = r.uniform(18, 55); am_depth = r.uniform(0.15, 0.70);
    warble_hz = r.uniform(7, 18); warble_depth = r.uniform(0, 1.4); sharp = r.uniform(0, 1); speed = r.uniform(0.82, 1.22);
  }
  Rng rng(const char *tag, uint32_t v) const {
    uint64_t h = ((uint64_t)seed * 1000003ull) ^ (uint64_t)crc32(tag) ^ ((uint64_t)v * 2654435761ull);
    return Rng(h & 0xFFFFFFFFull);
  }
  void harmonics(std::vector<double> &w, int nh) const {
    w.assign(nh, 0);
    for (int n = 1; n <= nh; n++) {
      double base = 1.0 / pow(n, tilt), lift = brightness * pow((double)n / nh, 1.5);
      double nas = nasal * ((n == 2 || n == 3) ? 0.6 : 0.0);
      double sk = skew >= 0 ? skew * (n % 2 == 0 ? 0.4 : -0.2) : -skew * (n % 2 == 0 ? -0.3 : 0.4);
      double fm = n == formant_n ? formant_gain : 0.0;
      w[n - 1] = fmax(base + lift + nas + sk + fm * base * 1.5, 0.0);
    }
    w[0] = fmax(w[0], 0.7);
  }
};

// ── blocks ──
struct Pt { double x, y; };
static int nsamp(double d) { int n = (int)lround(d * SR); return n < 1 ? 1 : n; }
static float tt(int i) { return (float)i / SR; }
static float lerp(float x, const std::vector<Pt> &p) {
  if (x <= p[0].x) return p[0].y;
  for (size_t k = 1; k < p.size(); k++)
    if (x <= p[k].x) return p[k].x <= p[k - 1].x ? p[k].y : p[k - 1].y + (p[k].y - p[k - 1].y) * (x - p[k - 1].x) / (p[k].x - p[k - 1].x);
  return p.back().y;
}
static Buf curve(int n, const std::vector<Pt> &p) { Buf o(n); for (int i = 0; i < n; i++) o[i] = lerp(tt(i), p); return o; }
static Buf expdecay(int n, double a, double d) {
  Buf o(n); a = fmax(a, 1e-4); d = fmax(d, 1e-4);
  for (int i = 0; i < n; i++) { double x = tt(i); o[i] = fmin(fmax(x / a, 0.0), 1.0) * exp(-fmax(x - a, 0.0) / d); }
  return o;
}
static Buf bell(int n, double a, double rel) {
  Buf o(n); double total = tt(n - 1);
  for (int i = 0; i < n; i++) {
    double x = tt(i), v = 1;
    if (x < a) v = x / fmax(a, 1e-4);
    if (x > total - rel) v = fmax(1 - (x - (total - rel)) / fmax(rel, 1e-4), 0.0);
    o[i] = fmin(fmax(v, 0.0), 1.0);
  }
  return o;
}
static Buf pink(int n, Rng &r) {
  Buf o(n); double leak = 0, pk = 1e-9;
  for (int i = 0; i < n; i++) { leak = 0.985 * leak + r.normal(); o[i] = leak; pk = fmax(pk, fabs(leak)); }
  for (auto &v : o) v /= pk;
  return o;
}
static Buf click(int n, Rng &r, int len) {
  Buf o(n, 0.f);
  for (int i = 0; i < len && i < n; i++) { double f = 1.0 - (double)i / len; o[i] = r.uniform(-1, 1) * f * f; }
  return o;
}
static void normalise(Buf &x, double db) {
  double pk = 1e-9; for (float v : x) pk = fmax(pk, fabs(v));
  float g = pow(10.0, db / 20) / pk; for (auto &v : x) v *= g;
}
static void mul(Buf &x, const Buf &e) { for (size_t i = 0; i < x.size(); i++) x[i] *= e[i]; }
static Buf zeros(double s) { return Buf(nsamp(s) > 1 ? nsamp(s) : 0, 0.f); }
static void append(Buf &a, const Buf &b) { a.insert(a.end(), b.begin(), b.end()); }
static double attack(const P &p, double dur, double snappy) {
  double soft = 0.04 * dur, sharp = 0.003 * dur;
  return fmax(soft + (sharp - soft) * p.sharp * snappy, 0.001);
}

static Buf voice_core(const P &p, const Buf &freq, Rng &r, double am_scale, double breath_scale, int nh = 7) {
  int n = freq.size();
  double vph = r.uniform(0, TAU);
  // jitter: smoothed gaussian noise (64-sample moving average, centred)
  Buf raw(n); for (int i = 0; i < n; i++) raw[i] = r.normal();
  Buf jit(n, 0.f);
  if (p.jitter > 0) {
    const int k = 64, off = (k - 1) / 2; double acc = 0; int hi = 0, lo = 0;
    for (int i = 0; i < n; i++) {
      int want_hi = i + off + 1 < n ? i + off + 1 : n;
      while (hi < want_hi) acc += raw[hi++];
      int want_lo = i + off + 1 - k; if (want_lo < 0) want_lo = 0;
      while (lo < want_lo) acc -= raw[lo++];
      jit[i] = acc / k;
    }
  }
  std::vector<double> w; p.harmonics(w, nh);
  Buf out(n); double ph = 0;
  for (int i = 0; i < n; i++) {
    double x = tt(i), f = freq[i];
    if (p.vib_rate > 0 && p.vib_depth > 0) f *= pow(2.0, p.vib_depth * sin(TAU * p.vib_rate * x + vph) / 12);
    if (p.jitter > 0) f *= pow(2.0, p.jitter * jit[i] / 12);
    ph += f;
    float a = TAU * ph / SR, s = 0;
    for (int h = 0; h < nh; h++) if (w[h] != 0 && (h + 1) * f < SR / 2) s += w[h] * sinf((h + 1) * a);
    out[i] = s;
  }
  double am_d = p.am_depth * am_scale * p.quack;
  if (am_d > 0.01) for (int i = 0; i < n; i++) out[i] *= 1 - am_d * (0.5 + 0.5 * sin(TAU * p.am_rate * tt(i)));
  double b = p.breath * breath_scale;
  if (b > 0) { Buf pn = pink(n, r); for (int i = 0; i < n; i++) out[i] += b * pn[i]; }
  return out;
}

// ── MicroDuck recipes ──
static Buf alarm(const P &p, uint32_t v) {
  Rng r = p.rng("alarm", v);
  double dur = (0.20 + 0.12 * r.random()) / p.speed; int n = nsamp(dur);
  double f0 = p.pitch * (1.25 + 0.35 * p.spread) * (0.94 + 0.12 * r.random());
  double peak = 1.15 + 0.25 * p.spread + 0.10 * r.random(), fall = 0.75 + 0.20 * (1 - p.spread);
  Buf env = expdecay(n, attack(p, dur, 1), dur * (0.40 + 0.20 * r.random()));
  Buf s = voice_core(p, curve(n, {{0, f0}, {0.05 * dur, f0 * peak}, {dur, f0 * fall}}), r, 0.5, 1.0);
  mul(s, env);
  double cr = 0.04 + 0.10 * p.brightness;
  for (int i = 0; i < n; i++) s[i] += cr * r.normal() * env[i];
  normalise(s, -3); return s;
}
static Buf greet_syl(const P &p, Rng &r, double ds, double fs) {
  double dur = (0.32 + 0.25 * r.random()) * ds / p.speed; int n = nsamp(dur);
  double f0 = p.pitch * (0.9 + 0.15 * r.random()) * fs, bend = 0.10 + 0.15 * p.spread;
  double st = f0 * (1 - p.glide * bend * 0.5), mid = f0 * (1 + p.glide * bend), en = f0 * (1 - p.glide * bend * 0.3) * (0.92 + 0.08 * r.random());
  Buf s = voice_core(p, curve(n, {{0, st}, {0.18 * dur, mid}, {dur, en}}), r, 1, 1);
  mul(s, expdecay(n, attack(p, dur, 0.5), dur * 0.7)); return s;
}
static Buf greet(const P &p, uint32_t v) {
  Rng r = p.rng("greet", v);
  Buf s = greet_syl(p, r, 1, 1);
  if (r.random() < 0.4) { append(s, zeros((0.05 + 0.06 * r.random()) / p.speed)); double fs = 0.95 + 0.06 * r.random(); append(s, greet_syl(p, r, 0.8, fs)); }
  normalise(s, -3); return s;
}
static Buf inquire(const P &p, uint32_t v) {
  Rng r = p.rng("inquire", v);
  double dur = (0.42 + 0.25 * r.random()) / p.speed; int n = nsamp(dur);
  double f0 = p.pitch * (0.88 + 0.10 * r.random());
  double rise = 1.15 + 0.50 * p.spread + 0.20 * fmax(p.glide, 0.0) + 0.10 * r.random();
  Buf env = bell(n, dur * (0.06 + 0.10 * (1 - p.sharp)), dur * 0.32);
  Buf s = voice_core(p, curve(n, {{0, f0 * 0.92}, {0.30 * dur, f0 * 0.95}, {dur, f0 * rise}}), r, 0.6, 1);
  mul(s, env); normalise(s, -3); return s;
}
static Buf peck(const P &p, uint32_t v) {
  Rng r = p.rng("peck", v);
  double dur = (0.16 + 0.12 * r.random()) / p.speed; int n = nsamp(dur);
  double f0 = p.pitch * (0.45 + 0.20 * r.random());
  Buf s = voice_core(p, curve(n, {{0, f0 * 1.5}, {0.04 * dur, f0}, {dur, f0 * 0.8}}), r, 0.3, 0.5);
  mul(s, expdecay(n, attack(p, dur, 1), dur * 0.35));
  Buf c = click(n, r, (int)((0.003 + 0.006 * p.sharp) * SR));
  for (int i = 0; i < n; i++) s[i] += (0.4 + 0.4 * p.sharp) * c[i];
  normalise(s, -3); return s;
}
static Buf chirp_syl(const P &p, Rng &r, double f0, double dur, std::vector<Pt> contour) {
  int n = nsamp(dur); double wph = r.uniform(0, TAU);
  Buf f(n);
  for (int i = 0; i < n; i++) {
    double w = (p.warble_hz > 0 && p.warble_depth > 0) ? pow(2.0, p.warble_depth * sin(TAU * p.warble_hz * tt(i) + wph) / 12) : 1;
    f[i] = f0 * lerp(tt(i), contour) * w;
  }
  P soft = p; soft.quack *= 0.2; soft.brightness *= 0.5; soft.formant_gain *= 0.5;
  Buf s = voice_core(soft, f, r, 1, 0.4); mul(s, expdecay(n, attack(p, dur, 0.7), dur * 0.55)); return s;
}
static Buf chirp(const P &p, uint32_t v) {
  Rng r = p.rng("chirp", v);
  int shape = v % 4; double f0 = p.pitch * (0.95 + 0.75 * r.random());
  Buf s;
  if (shape == 0) { double d = (0.10 + 0.10 * r.random()) / p.speed, pk = 1.12 + 0.10 * r.random(); s = chirp_syl(p, r, f0, d, {{0, 0.88}, {0.5 * d, pk}, {d, 1.05}}); }
  else if (shape == 1) { double d = (0.10 + 0.10 * r.random()) / p.speed, st = 1.12 + 0.10 * r.random(); s = chirp_syl(p, r, f0, d, {{0, st}, {0.3 * d, 1.0}, {d, 0.78}}); }
  else if (shape == 2) { double d = (0.22 + 0.14 * r.random()) / p.speed; P q = p; q.warble_depth = fmax(p.warble_depth, 0.7) * 1.6; s = chirp_syl(q, r, f0, d, {{0, 1.0}, {0.5 * d, 1.06}, {d, 0.94}}); }
  else {
    double d = (0.08 + 0.05 * r.random()) / p.speed;
    s = chirp_syl(p, r, f0, d, {{0, 0.95}, {0.4 * d, 1.10}, {d, 0.88}});
    append(s, zeros((0.03 + 0.03 * r.random()) / p.speed));
    double db = d * 0.9, fb = f0 * (0.92 + 0.10 * r.random());
    append(s, chirp_syl(p, r, fb, db, {{0, 0.95}, {0.4 * db, 1.10}, {db, 0.88}}));
  }
  normalise(s, -6); return s;
}
static Buf coo(const P &p, uint32_t v) {
  Rng r = p.rng("coo", v);
  double dur = (0.85 + 0.55 * r.random()) / p.speed; int n = nsamp(dur);
  double f0 = p.pitch * (0.42 + 0.15 * (1 - p.sharp)) * (0.94 + 0.12 * r.random());
  double drift = 1.0 + 0.05 * r.random() + 0.04 * p.glide;
  Buf env = bell(n, dur * (0.18 + 0.10 * (1 - p.sharp)), dur * 0.30);
  P q = p; q.breath = fmax(p.breath, 0.12) + 0.10; q.quack *= 0.25; q.am_rate *= 0.30; q.vib_rate *= 0.45; q.vib_depth *= 0.7;
  Buf s = voice_core(q, curve(n, {{0, f0 * 0.94}, {dur * 0.5, f0 * drift}, {dur, f0 * 0.90}}), r, 1, 1);
  mul(s, env); normalise(s, -5); return s;
}
static Buf wheee(const P &p, uint32_t v) {
  Rng r = p.rng("wheee", v);
  double d1 = (0.80 + 0.30 * r.random()) / p.speed, d2 = (1.0 + 0.4 * r.random()) / p.speed, d3 = (0.55 + 0.25 * r.random()) / p.speed;
  double total = d1 + d2 + d3, t1 = d1, t2 = d1 + d2; int n = nsamp(total);
  double f0 = p.pitch * (0.95 + 0.10 * r.random()), top = 1.6 + 0.5 * p.spread + 0.25 * r.random();
  double wob = 4.5 + 3.0 * r.random();
  std::vector<Pt> base = {{0, f0 * 0.85}, {0.15 * d1, f0}, {t1, f0 * top}, {t2, f0 * top}, {t2 + 0.25 * d3, f0 * top * 1.04}, {total, f0 * 0.6}};
  std::vector<Pt> sw = {{0, 0.15}, {t1, 1.0}, {total, 1.0}};
  Buf f(n); for (int i = 0; i < n; i++) f[i] = lerp(tt(i), base) * pow(2.0, 0.5 * lerp(tt(i), sw) * sin(TAU * wob * tt(i)) / 12);
  P q = p; q.vib_depth *= 0.5; q.quack *= 0.5;
  Buf s = voice_core(q, f, r, 0.5, 0.5);
  mul(s, curve(n, {{0, 0}, {fmin(0.06, 0.5 * d1), 1}, {t2 + 0.40 * d3, 1}, {total, 0}}));
  normalise(s, -4); return s;
}

// ── babble ──
struct Vowel { char c; float f1, f2; };
static const Vowel VOWELS[] = {{'a', 850, 1350}, {'e', 560, 2100}, {'i', 350, 2500}, {'o', 560, 950}, {'u', 380, 850}, {'y', 380, 1900}};
static const Vowel *vowel(char c) { for (auto &v : VOWELS) if (v.c == c) return &v; return nullptr; }
struct Syl { char onset, vow, coda; };

static std::string simplify(const char *text) {
  std::string s;
  for (const char *c = text; *c; c++) {
    unsigned char u = *c;
    if (u == 0xC3 && c[1]) {  // ä ö ü ß in UTF-8
      unsigned char d = (unsigned char)*++c;
      s += (d == 0xA4 || d == 0x84) ? 'e' : (d == 0xB6 || d == 0x96) ? 'e' : (d == 0xBC || d == 0x9C) ? 'y' : 's';
    } else s += (char)tolower(u);
  }
  auto rep = [&](const char *a, const char *b) { size_t k; while ((k = s.find(a)) != std::string::npos) s.replace(k, strlen(a), b); };
  rep("sch", "s"); rep("ch", "h"); rep("ie", "i"); rep("ei", "a"); rep("au", "a");
  return s;
}
static std::vector<Syl> syllables(const char *text) {
  std::string s = simplify(text);
  std::vector<Syl> out; char onset = 0;
  for (size_t i = 0; i < s.size();) {
    char c = s[i];
    if (vowel(c)) {
      size_t j = i + 1; std::string coda;
      while (j < s.size() && isalpha((unsigned char)s[j]) && !vowel(s[j])) coda += s[j++];
      bool nxt = j < s.size() && vowel(s[j]) && coda.size();
      char last = coda.empty() ? 0 : coda.back();
      out.push_back({onset, c, nxt ? (coda.size() > 1 ? coda[coda.size() - 2] : (char)0) : last});
      onset = nxt ? last : 0; i = j;
    } else { if (isalpha((unsigned char)c)) onset = c; else onset = 0; i++; }
  }
  if (out.empty()) out.push_back({0, 'a', 0});
  return out;
}
static Buf bandpass(const Buf &x, const Buf &f, double q) {
  Buf y(x.size()); double x1 = 0, x2 = 0, y1 = 0, y2 = 0;
  for (size_t n = 0; n < x.size(); n++) {
    double w = TAU * f[n] / SR, al = sin(w) / (2 * q), a0 = 1 + al;
    double b0 = al / a0, b2 = -al / a0, a1 = -2 * cos(w) / a0, a2 = (1 - al) / a0;
    double yn = b0 * x[n] + b2 * x2 - a1 * y1 - a2 * y2;
    x2 = x1; x1 = x[n]; y2 = y1; y1 = yn; y[n] = yn;
  }
  return y;
}
static bool in(char c, const char *set) { return c && strchr(set, c); }
struct Mood { const char *name; double pf, m0, m1, spd, bounce; };
static const Mood MOODS[] = {{"neutral", 1.0, 0, -2, 1.0, 0}, {"question", 1.0, -1, 5, 1.0, 0}, {"happy", 1.15, 2, 0, 1.2, 2.5},
                             {"sad", 0.85, 0, -5, 0.75, 0}, {"angry", 0.9, 1, -3, 1.3, 0}, {"excited", 1.25, 3, 2, 1.4, 3.0}};

static Buf babble(const P &p, const char *text, const char *mood_name, uint32_t v) {
  const Mood *m = &MOODS[0];
  for (auto &mm : MOODS) if (!strcmp(mm.name, mood_name)) m = &mm;
  std::string tag = std::string("babble:") + text + mood_name;
  Rng r = p.rng(tag.c_str(), v);
  std::vector<Syl> syl = syllables(text);
  int k = syl.size(); Buf out;
  P g = p; g.am_depth *= 0.5; g.tilt = 1.3; g.brightness = 0; g.nasal = 0; g.skew = 0; g.formant_gain = 0;
  for (int i = 0; i < k; i++) {
    double frac = (double)i / (k > 1 ? k - 1 : 1);
    double semi = m->m0 + (m->m1 - m->m0) * pow(frac, 1.5) + m->bounce * (i % 2 ? 1 : -1) * 0.5 + r.uniform(-0.6, 0.6);
    double f0 = p.pitch * m->pf * pow(2.0, semi / 12);
    double dur = (0.11 + 0.07 * r.random()) / (p.speed * m->spd) + (i == k - 1 ? 0.05 : 0.0);
    int n = nsamp(dur);
    bool q_end = i == k - 1 && !strcmp(m->name, "question");
    Buf src = voice_core(g, curve(n, {{0, f0 * 1.03}, {dur, f0 * (q_end ? 1.08 : 0.97)}}), r, 0.6, 0.3, 24);
    const Vowel *V = vowel(syl[i].vow), *Pv = i ? vowel(syl[i - 1].vow) : V;
    double reg = p.reg > 0.5 ? 1.1 : 1.0;
    Buf f1 = curve(n, {{0, (Pv->f1 + V->f1) / 2 * reg}, {0.3 * dur, V->f1 * reg}, {dur, V->f1 * reg}});
    Buf f2 = curve(n, {{0, (Pv->f2 + V->f2) / 2}, {0.3 * dur, V->f2}, {dur, V->f2}});
    Buf f3 = f2; for (auto &x : f3) x *= 1.45f;
    Buf a = bandpass(src, f1, 5.0), b = bandpass(src, f2, 8.0), c = bandpass(src, f3, 8.0);
    Buf s(n); for (int j = 0; j < n; j++) s[j] = a[j] + 2.5f * b[j] + 1.2f * c[j] + 0.02f * src[j];
    Buf env = bell(n, 0.012, 0.035);
    char on = syl[i].onset;
    if (in(on, "ptkbdgq")) append(out, [&] { Buf c = click(nsamp(0.012), r, nsamp(0.010)); for (auto &x : c) x *= 0.5f; return c; }());
    else if (in(on, "szcfvxjh")) {
      int nn = nsamp(0.05); Buf nz(nn); for (auto &x : nz) x = r.normal();
      Buf hiss = bandpass(nz, Buf(nn, 4500.f), 1.5); Buf e = bell(nn, 0.01, 0.02);
      for (int j = 0; j < nn; j++) hiss[j] *= 0.18f * e[j];
      append(out, hiss);
    } else if (in(on, "mn")) {
      env = bell(n, 0.04, 0.035);
      Buf hum = bandpass(src, Buf(n, 300.f), 2.0);
      for (int j = 0; j < n && tt(j) < 0.04; j++) s[j] = 0.7f * hum[j];
    } else if (in(on, "lrw")) env = bell(n, 0.03, 0.035);
    mul(s, env); append(out, s);
    if (in(syl[i].coda, "ptkbdgq")) append(out, zeros(0.02));
    append(out, zeros(r.uniform(0.01, 0.03)));
  }
  normalise(out, -3); return out;
}

static Buf cat(std::initializer_list<Buf> xs, double gap = 0.06) {
  Buf o; bool first = true;
  for (auto &x : xs) { if (!first) append(o, zeros(gap)); append(o, x); first = false; }
  return o;
}
static Buf sing(const P &p, uint32_t v) {
  Rng r = p.rng("sing", v);
  static const int a[] = {0, 2, 4, 7, 4, 2, 0}, b[] = {0, 4, 7, 12, 7, 4};
  const int *notes = v % 2 == 0 ? a : b; int nn = v % 2 == 0 ? 7 : 6;
  Buf o;
  for (int i = 0; i < nn; i++) {
    P q = p; q.pitch = p.pitch * pow(2.0, (notes[i] + r.uniform(-0.2, 0.2)) / 12) * 0.9;
    if (i) append(o, zeros(0.04));
    append(o, babble(q, "la", "neutral", r.integers(0, 1000)));
  }
  normalise(o, -3); return o;
}
static Buf snore(const P &p, uint32_t v) {
  Rng r = p.rng("snore", v);
  double dur = 1.6 / p.speed; int n = nsamp(dur); double f0 = p.pitch * 0.25;
  P q = p; q.breath = 0.6; q.quack = 0.9; q.am_rate = 28; q.am_depth = 0.8;
  Buf in1 = voice_core(q, curve(n, {{0, f0}, {dur, f0 * 1.1}}), r, 1, 1);
  Buf e = bell(n, 0.5, 0.6); for (int i = 0; i < n; i++) in1[i] *= 0.6f * e[i];
  int n2 = nsamp(0.9 / p.speed); Buf ex = pink(n2, r), e2 = bell(n2, 0.1, 0.6);
  for (int i = 0; i < n2; i++) ex[i] *= 0.35f * e2[i];
  Buf o = cat({in1, ex}, 0.15); normalise(o, -8); return o;
}

// name: a tag, a mood, or "say:<mood>:<text>" for babble. Returns false for an unknown name.
static bool render(const P &p, const char *name, uint32_t v, Buf &out) {
  std::string s(name);
  if (s.rfind("say:", 0) == 0) {
    size_t k = s.find(':', 4);
    std::string mood = k == std::string::npos ? "neutral" : s.substr(4, k - 4);
    std::string text = k == std::string::npos ? s.substr(4) : s.substr(k + 1);
    out = babble(p, text.c_str(), mood.c_str(), v); return true;
  }
  if (s == "alarm" || s == "startled") out = alarm(p, v);
  else if (s == "greet") out = greet(p, v);
  else if (s == "inquire" || s == "curious") out = inquire(p, v);
  else if (s == "peck") out = peck(p, v);
  else if (s == "chirp") out = chirp(p, v);
  else if (s == "coo") out = coo(p, v);
  else if (s == "wheee") out = wheee(p, v);
  else if (s == "sing") out = sing(p, v);
  else if (s == "snore") out = snore(p, v);
  else if (s == "happy") out = cat({greet(p, v), chirp(p, 4 * v)});
  else if (s == "sad") out = babble(p, "oh nein", "sad", v);
  else if (s == "sleepy") out = cat({coo(p, v), snore(p, v)}, 0.3);
  else if (s == "annoyed") out = cat({peck(p, v), babble(p, "hmpf", "angry", v), peck(p, v + 7)});
  else if (s == "proud") out = cat({greet(p, v), babble(p, "ta da", "excited", v)});
  else if (s == "ouch") out = cat({alarm(p, v), babble(p, "aua", "sad", v)}, 0.12);
  else if (s == "play") out = cat({chirp(p, v), chirp(p, v + 1), wheee(p, v)}, 0.04);
  else return false;
  return true;
}

}  // namespace voice
