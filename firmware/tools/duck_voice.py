"""Ducky's voice, computed instead of recorded (19.11.). A port of MicroDuck's sound synth (microduck/sounds, Apache-2.0,
itself a port of apirrone/microduck_sounds): one seed gives a personality (pitch register, harmonic tilt, nasality,
vibrato, quackiness, tempo), every tag has variants so he never sounds like a stuck recording.

MicroDuck tags: alarm, greet, inquire, peck, chirp, coo, wheee.
Ducky's own on top:
  - babble(text): duck gibberish that follows the vowels and consonants of a real phrase ("phonetic"): each syllable
    is a buzz through two vowel formants (a e i o u ...), plosives click, m/n hum, s/sch hiss; the phrase melody
    comes from the mood (question rises, happy bounces, sad falls).
  - moods: happy, curious, sad, sleepy (snore), annoyed (grumble), startled, proud, ouch (after a fall), la (sing).
The head firmware has the same code in C++ (cam/voice.h), so this file is the reference and the preview:

  python duck_voice.py preview OUT_DIR [--seed N]     WAVs of every tag and a few phrases
  python duck_voice.py seeds OUT_DIR                  the same greet for 8 seeds, to pick Ducky's voice
"""
import argparse
import math
import wave
from pathlib import Path

import numpy as np

SR = 22050
TAU = 2 * math.pi
M64 = (1 << 64) - 1


# ── RNG: splitmix64 seeding + xoshiro256++ (the same stream in C++) ──
class Rng:
    def __init__(self, seed):
        x = seed & M64
        s = []
        for _ in range(4):
            x = (x + 0x9E3779B97F4A7C15) & M64
            z = x
            z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & M64
            z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & M64
            s.append(z ^ (z >> 31))
        self.s = s
        self.spare = None

    def u64(self):
        s = self.s
        rot = lambda v, k: ((v << k) | (v >> (64 - k))) & M64  # noqa: E731
        r = (rot((s[0] + s[3]) & M64, 23) + s[0]) & M64
        t = (s[1] << 17) & M64
        s[2] ^= s[0]; s[3] ^= s[1]; s[1] ^= s[2]; s[0] ^= s[3]; s[2] ^= t
        s[3] = rot(s[3], 45)
        return r

    def random(self):
        return (self.u64() >> 11) * (1.0 / (1 << 53))

    def uniform(self, lo, hi):
        return lo + (hi - lo) * self.random()

    def integers(self, lo, hi):
        return lo + int(math.floor(self.random() * (hi - lo)))

    def choice(self, xs):
        return xs[self.integers(0, len(xs))]

    def normal(self):
        if self.spare is not None:
            z, self.spare = self.spare, None
            return z
        r = 1.0 - self.random()
        th = TAU * self.random()
        mag = math.sqrt(-2.0 * math.log(r))
        self.spare = mag * math.sin(th)
        return mag * math.cos(th)

    def normals(self, n):
        return np.array([self.normal() for _ in range(n)], np.float32)


def crc32(b: bytes):
    crc = 0xFFFFFFFF
    for byte in b:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xEDB88320 & (-(crc & 1) & 0xFFFFFFFF))
    return crc ^ 0xFFFFFFFF


# ── personality ──
class Personality:
    def __init__(self, seed):
        r = Rng(seed)
        self.seed = seed
        self.register = r.choice([-1.0, 0.0, 0.0, 1.0]) + r.uniform(-0.4, 0.4)
        base = r.uniform(160.0, 380.0)
        self.pitch = min(max(base * 2 ** (self.register * 0.45), 110.0), 620.0)
        self.spread = r.uniform(0.4, 1.2)
        self.glide = r.uniform(-1.0, 1.0)
        self.brightness = r.uniform(0.05, 0.55)
        self.tilt = r.uniform(1.4, 2.8)
        self.nasal = r.uniform(0.1, 1.0)
        self.skew = r.uniform(-1.0, 1.0)
        self.formant_n = r.integers(1, 6)
        self.formant_gain = r.uniform(0.0, 1.4)
        self.vib_rate = r.uniform(3.5, 9.5)
        self.vib_depth = r.uniform(0.0, 0.7)
        self.jitter = r.uniform(0.03, 0.35)
        self.breath = r.uniform(0.0, 0.30)
        self.quack = r.uniform(0.2, 1.0)
        self.am_rate = r.uniform(18.0, 55.0)
        self.am_depth = r.uniform(0.15, 0.70)
        self.warble_hz = r.uniform(7.0, 18.0)
        self.warble_depth = r.uniform(0.0, 1.4)
        self.sharp = r.uniform(0.0, 1.0)
        self.speed = r.uniform(0.82, 1.22)

    def copy(self, **kw):
        p = Personality.__new__(Personality)
        p.__dict__.update(self.__dict__)
        p.__dict__.update(kw)
        return p

    def rng(self, tag, variant):
        h = ((self.seed * 1000003) ^ crc32(tag.encode()) ^ (variant * 2654435761)) & M64
        return Rng(h & 0xFFFFFFFF)

    def harmonics(self, n_harm=7):
        w = []
        for n in range(1, n_harm + 1):
            base = 1.0 / n ** self.tilt
            lift = self.brightness * (n / n_harm) ** 1.5
            nasal = self.nasal * (0.6 if n in (2, 3) else 0.0)
            if self.skew >= 0:
                skew = self.skew * (0.4 if n % 2 == 0 else -0.2)
            else:
                skew = -self.skew * (-0.3 if n % 2 == 0 else 0.4)
            formant = self.formant_gain if n == self.formant_n else 0.0
            w.append(max(base + lift + nasal + skew + formant * base * 1.5, 0.0))
        w[0] = max(w[0], 0.7)
        return w


# ── synth building blocks ──
def t_axis(d):
    return np.arange(max(int(round(d * SR)), 1), dtype=np.float32) / SR


def lerp(t, pts):
    xs, ys = zip(*pts)
    return np.interp(t, xs, ys).astype(np.float32)


def expdecay(t, a, d):
    a, d = max(a, 1e-4), max(d, 1e-4)
    return np.clip(t / a, 0, 1) * np.exp(-np.maximum(t - a, 0) / d)


def bell(t, a, rel):
    total = float(t[-1]) if len(t) else 0.0
    v = np.ones_like(t)
    v = np.where(t < a, t / max(a, 1e-4), v)
    v = np.where(t > total - rel, np.maximum(1 - (t - (total - rel)) / max(rel, 1e-4), 0), v)
    return np.clip(v, 0, 1)


def phase(freq):
    return (TAU * np.cumsum(freq.astype(np.float64)) / SR).astype(np.float32)


def osc(ph, w):
    out = np.zeros_like(ph)
    for n, a in enumerate(w, 1):
        if a:
            out += a * np.sin(n * ph)
    return out


def vibrato(t, rate, depth, ph0):
    if rate <= 0 or depth <= 0:
        return np.ones_like(t)
    return 2 ** (depth * np.sin(TAU * rate * t + ph0) / 12)


def jitter(t, depth, rng):
    if depth <= 0:
        return np.ones_like(t)
    raw = rng.normals(len(t))
    k = 64
    sm = np.convolve(raw, np.ones(k) / k, mode="same")
    return 2 ** (depth * sm / 12)


def pink(n, rng):
    a, leak, out = 0.985, 0.0, np.empty(n, np.float32)
    for i in range(n):
        leak = a * leak + rng.normal()
        out[i] = leak
    return out / (np.abs(out).max() + 1e-9)


def click(n, rng, length):
    out = np.zeros(n, np.float32)
    for i in range(min(length, n)):
        f = 1 - i / length
        out[i] = rng.uniform(-1, 1) * f * f
    return out


def normalise(x, db):
    return x * (10 ** (db / 20) / (np.abs(x).max() + 1e-9))


def attack(p, dur, snappy):
    soft, sharp = 0.04 * dur, 0.003 * dur
    return max(soft + (sharp - soft) * p.sharp * snappy, 0.001)


def voice(p, t, freq, rng, am_scale, breath_scale, n_harm=7):
    f = freq * vibrato(t, p.vib_rate, p.vib_depth, rng.uniform(0, TAU)) * jitter(t, p.jitter, rng)
    body = osc(phase(f), p.harmonics(n_harm))
    am_d = p.am_depth * am_scale * p.quack
    if am_d > 0.01:
        body *= 1 - am_d * (0.5 + 0.5 * np.sin(TAU * p.am_rate * t))
    b = p.breath * breath_scale
    if b > 0:
        body += b * pink(len(t), rng)
    return body


# ── MicroDuck recipes ──
def alarm(p, v):
    r = p.rng("alarm", v)
    dur = (0.20 + 0.12 * r.random()) / p.speed
    t = t_axis(dur)
    f0 = p.pitch * (1.25 + 0.35 * p.spread) * (0.94 + 0.12 * r.random())
    peak = 1.15 + 0.25 * p.spread + 0.10 * r.random()
    fall = 0.75 + 0.20 * (1 - p.spread)
    freq = lerp(t, [(0, f0), (0.05 * dur, f0 * peak), (dur, f0 * fall)])
    env = expdecay(t, attack(p, dur, 1.0), dur * (0.40 + 0.20 * r.random()))
    sig = voice(p, t, freq, r, 0.5, 1.0) * env
    sig += (0.04 + 0.10 * p.brightness) * r.normals(len(t)) * env
    return normalise(sig, -3)


def _greet_syl(p, r, dscale, fscale):
    dur = (0.32 + 0.25 * r.random()) * dscale / p.speed
    t = t_axis(dur)
    f0 = p.pitch * (0.9 + 0.15 * r.random()) * fscale
    bend = 0.10 + 0.15 * p.spread
    start, mid = f0 * (1 - p.glide * bend * 0.5), f0 * (1 + p.glide * bend)
    end = f0 * (1 - p.glide * bend * 0.3) * (0.92 + 0.08 * r.random())
    freq = lerp(t, [(0, start), (0.18 * dur, mid), (dur, end)])
    return voice(p, t, freq, r, 1.0, 1.0) * expdecay(t, attack(p, dur, 0.5), dur * 0.7)


def greet(p, v):
    r = p.rng("greet", v)
    sig = _greet_syl(p, r, 1.0, 1.0)
    if r.random() < 0.4:
        gap = np.zeros(int((0.05 + 0.06 * r.random()) / p.speed * SR), np.float32)
        sig = np.concatenate([sig, gap, _greet_syl(p, r, 0.8, 0.95 + 0.06 * r.random())])
    return normalise(sig, -3)


def inquire(p, v):
    r = p.rng("inquire", v)
    dur = (0.42 + 0.25 * r.random()) / p.speed
    t = t_axis(dur)
    f0 = p.pitch * (0.88 + 0.10 * r.random())
    rise = 1.15 + 0.50 * p.spread + 0.20 * max(p.glide, 0) + 0.10 * r.random()
    freq = lerp(t, [(0, f0 * 0.92), (0.30 * dur, f0 * 0.95), (dur, f0 * rise)])
    env = bell(t, dur * (0.06 + 0.10 * (1 - p.sharp)), dur * 0.32)
    return normalise(voice(p, t, freq, r, 0.6, 1.0) * env, -3)


def peck(p, v):
    r = p.rng("peck", v)
    dur = (0.16 + 0.12 * r.random()) / p.speed
    t = t_axis(dur)
    f0 = p.pitch * (0.45 + 0.20 * r.random())
    freq = lerp(t, [(0, f0 * 1.5), (0.04 * dur, f0), (dur, f0 * 0.80)])
    body = voice(p, t, freq, r, 0.3, 0.5) * expdecay(t, attack(p, dur, 1.0), dur * 0.35)
    body += (0.4 + 0.4 * p.sharp) * click(len(t), r, int((0.003 + 0.006 * p.sharp) * SR))
    return normalise(body, -3)


def _chirp_syl(p, r, f0, dur, contour):
    t = t_axis(dur)
    warble = vibrato(t, p.warble_hz, p.warble_depth, r.uniform(0, TAU))
    freq = f0 * lerp(t, contour) * warble
    env = expdecay(t, attack(p, dur, 0.7), dur * 0.55)
    soft = p.copy(quack=p.quack * 0.2, brightness=p.brightness * 0.5, formant_gain=p.formant_gain * 0.5)
    return voice(soft, t, freq, r, 1.0, 0.4) * env


def chirp(p, v):
    r = p.rng("chirp", v)
    shape = v % 4
    f0 = p.pitch * (0.95 + 0.75 * r.random())
    if shape == 0:
        dur = (0.10 + 0.10 * r.random()) / p.speed
        pk = 1.12 + 0.10 * r.random()
        sig = _chirp_syl(p, r, f0, dur, [(0, 0.88), (0.5 * dur, pk), (dur, 1.05)])
    elif shape == 1:
        dur = (0.10 + 0.10 * r.random()) / p.speed
        st = 1.12 + 0.10 * r.random()
        sig = _chirp_syl(p, r, f0, dur, [(0, st), (0.3 * dur, 1.0), (dur, 0.78)])
    elif shape == 2:
        dur = (0.22 + 0.14 * r.random()) / p.speed
        sig = _chirp_syl(p.copy(warble_depth=max(p.warble_depth, 0.7) * 1.6), r, f0, dur,
                         [(0, 1.0), (0.5 * dur, 1.06), (dur, 0.94)])
    else:
        dur = (0.08 + 0.05 * r.random()) / p.speed
        a = _chirp_syl(p, r, f0, dur, [(0, 0.95), (0.4 * dur, 1.10), (dur, 0.88)])
        gap = np.zeros(int((0.03 + 0.03 * r.random()) / p.speed * SR), np.float32)
        db, fb = dur * 0.9, f0 * (0.92 + 0.10 * r.random())
        sig = np.concatenate([a, gap, _chirp_syl(p, r, fb, db, [(0, 0.95), (0.4 * db, 1.10), (db, 0.88)])])
    return normalise(sig, -6)


def coo(p, v):
    r = p.rng("coo", v)
    dur = (0.85 + 0.55 * r.random()) / p.speed
    t = t_axis(dur)
    f0 = p.pitch * (0.42 + 0.15 * (1 - p.sharp)) * (0.94 + 0.12 * r.random())
    drift = 1.0 + 0.05 * r.random() + 0.04 * p.glide
    freq = lerp(t, [(0, f0 * 0.94), (dur * 0.5, f0 * drift), (dur, f0 * 0.90)])
    env = bell(t, dur * (0.18 + 0.10 * (1 - p.sharp)), dur * 0.30)
    soft = p.copy(breath=max(p.breath, 0.12) + 0.10, quack=p.quack * 0.25, am_rate=p.am_rate * 0.30,
                  vib_rate=p.vib_rate * 0.45, vib_depth=p.vib_depth * 0.7)
    return normalise(voice(soft, t, freq, r, 1.0, 1.0) * env, -5)


def wheee(p, v):
    r = p.rng("wheee", v)
    d1, d2, d3 = (0.80 + 0.30 * r.random()) / p.speed, (1.0 + 0.4 * r.random()) / p.speed, (0.55 + 0.25 * r.random()) / p.speed
    total = d1 + d2 + d3
    t = t_axis(total)
    t1, t2 = d1, d1 + d2
    f0 = p.pitch * (0.95 + 0.10 * r.random())
    top = 1.6 + 0.5 * p.spread + 0.25 * r.random()
    base = lerp(t, [(0, f0 * 0.85), (0.15 * d1, f0), (t1, f0 * top), (t2, f0 * top), (t2 + 0.25 * d3, f0 * top * 1.04),
                    (total, f0 * 0.60)])
    wob = 4.5 + 3.0 * r.random()
    swell = lerp(t, [(0, 0.15), (t1, 1.0), (total, 1.0)])
    freq = base * 2 ** (0.5 * swell * np.sin(TAU * wob * t) / 12)
    env = lerp(t, [(0, 0), (min(0.06, 0.5 * d1), 1), (t2 + 0.40 * d3, 1), (total, 0)])
    joy = p.copy(vib_depth=p.vib_depth * 0.5, quack=p.quack * 0.5)
    return normalise(voice(joy, t, freq, r, 0.5, 0.5) * env, -4)


# ── Ducky's babble: formant gibberish that follows a phrase ──
VOWELS = {  # F1, F2 (Hz), roughly a child's / small creature's formants
    "a": (850, 1350), "e": (560, 2100), "i": (350, 2500), "o": (560, 950), "u": (380, 850),
    "ä": (700, 1800), "ö": (500, 1550), "ü": (380, 1900), "y": (380, 1900),
}
PLOSIVE, NASAL, HISS, LIQUID = set("ptkbdgq"), set("mn"), set("szcfvxjh"), set("lrw")


def syllables(text):
    """German-ish text -> [(onset, vowel, coda)]: onset/coda are consonant classes, vowel a key of VOWELS."""
    text = text.lower().replace("sch", "s").replace("ch", "h").replace("ie", "i").replace("ei", "a").replace("au", "a")
    out, onset = [], ""
    i = 0
    while i < len(text):
        c = text[i]
        if c in VOWELS:
            j = i + 1
            coda = ""
            while j < len(text) and text[j].isalpha() and text[j] not in VOWELS:
                coda += text[j]
                j += 1
            # one consonant goes to the next syllable's onset, the rest stays as coda
            nxt = coda[-1:] if (j < len(text) and text[j] in VOWELS) else ""
            out.append((onset, c, coda[:-1] if nxt else coda))
            onset = nxt
            i = j
        else:
            if c.isalpha():
                onset += c
            elif c in " ,.!?" and onset:
                onset = ""
            i += 1
    return out or [("", "a", "")]


def biquad_bp(x, f, q):
    """Band-pass with a centre frequency per sample (resonator for the formants)."""
    y = np.zeros_like(x)
    x1 = x2 = y1 = y2 = 0.0
    for n in range(len(x)):
        w = TAU * float(f[n]) / SR
        al = math.sin(w) / (2 * q)
        a0 = 1 + al
        b0, b2 = al / a0, -al / a0
        a1, a2 = -2 * math.cos(w) / a0, (1 - al) / a0
        yn = b0 * x[n] + b2 * x2 - a1 * y1 - a2 * y2
        x2, x1, y2, y1 = x1, x[n], y1, yn
        y[n] = yn
    return y


MOODS = {  # pitch factor, melody (start, end) in semitones, syllable speed, bounce
    "neutral": (1.0, (0, -2), 1.0, 0.0), "question": (1.0, (-1, 5), 1.0, 0.0), "happy": (1.15, (2, 0), 1.2, 2.5),
    "sad": (0.85, (0, -5), 0.75, 0.0), "angry": (0.9, (1, -3), 1.3, 0.0), "excited": (1.25, (3, 2), 1.4, 3.0),
}


def babble(p, text, mood="neutral", v=0):
    r = p.rng("babble:" + text + mood, v)
    pf, (m0, m1), spd, bounce = MOODS.get(mood, MOODS["neutral"])
    syl = syllables(text)
    n_h = 24  # rich source for the formants
    parts, k = [], len(syl)
    for i, (on, vow, coda) in enumerate(syl):
        frac = i / max(k - 1, 1)
        semi = m0 + (m1 - m0) * frac ** 1.5 + (bounce * (1 if i % 2 else -1) * 0.5) + r.uniform(-0.6, 0.6)
        f0 = p.pitch * pf * 2 ** (semi / 12)
        dur = (0.11 + 0.07 * r.random()) / (p.speed * spd) + (0.05 if i == k - 1 else 0.0)
        t = t_axis(dur)
        last = i == k - 1
        contour = [(0, f0 * 1.03), (dur, f0 * (1.08 if (last and mood == "question") else 0.97))]
        # glottal-like source: smooth -8 dB/octave rolloff, the formants shape it (the personality's harmonic
        # weights lift the top and would hide them)
        glottal = p.copy(am_depth=p.am_depth * 0.5, tilt=1.3, brightness=0.0, nasal=0.0, skew=0.0, formant_gain=0.0)
        src = voice(glottal, t, lerp(t, contour), r, 0.6, 0.3, n_harm=n_h)
        F1, F2 = VOWELS[vow]
        prev = VOWELS[syl[i - 1][1]] if i else (F1, F2)
        f1 = lerp(t, [(0, (prev[0] + F1) / 2), (0.3 * dur, F1), (dur, F1)]) * (1 + 0.1 * (p.register > 0.5))
        f2 = lerp(t, [(0, (prev[1] + F2) / 2), (0.3 * dur, F2), (dur, F2)])
        s = biquad_bp(src, f1, 5.0) + 2.5 * biquad_bp(src, f2, 8.0) + 1.2 * biquad_bp(src, f2 * 1.45, 8.0) + 0.02 * src
        env = bell(t, 0.012, 0.035)
        cons = np.zeros(0, np.float32)
        if on and on[-1] in PLOSIVE:
            cons = 0.5 * click(int(0.012 * SR), r, int(0.010 * SR))
        elif on and on[-1] in HISS:
            n = int(0.05 * SR)
            cons = 0.18 * biquad_bp(r.normals(n), np.full(n, 4500.0), 1.5) * bell(t_axis(0.05), 0.01, 0.02)[:n]
        elif on and on[-1] in NASAL:
            env = bell(t, 0.04, 0.035)
            s = 0.7 * biquad_bp(src, np.full(len(t), 300.0), 2.0) * (t < 0.04) + s * (t >= 0.04)
        elif on and on[-1] in LIQUID:
            env = bell(t, 0.03, 0.035)
        seg = s * env
        if coda and coda[-1] in PLOSIVE:
            seg = np.concatenate([seg, np.zeros(int(0.02 * SR), np.float32)])
        parts += [cons, seg, np.zeros(int(r.uniform(0.01, 0.03) * SR), np.float32)]
    return normalise(np.concatenate(parts), -3)


# ── moods built from the pieces ──
def cat(*xs, gap=0.06):
    out = []
    for x in xs:
        out += [x, np.zeros(int(gap * SR), np.float32)]
    return np.concatenate(out[:-1])


def sing(p, v):
    """la la la: a little rising/falling tune on 'la'."""
    r = p.rng("sing", v)
    notes = [0, 2, 4, 7, 4, 2, 0] if v % 2 == 0 else [0, 4, 7, 12, 7, 4]
    parts = []
    for n in notes:
        q = p.copy(pitch=p.pitch * 2 ** ((n + r.uniform(-0.2, 0.2)) / 12) * 0.9)
        parts.append(babble(q, "la", "neutral", r.integers(0, 1000)))
    return normalise(cat(*parts, gap=0.04), -3)


def snore(p, v):
    r = p.rng("snore", v)
    dur = 1.6 / p.speed
    t = t_axis(dur)
    f0 = p.pitch * 0.25
    q = p.copy(breath=0.6, quack=0.9, am_rate=28.0, am_depth=0.8)
    inhale = voice(q, t, lerp(t, [(0, f0), (dur, f0 * 1.1)]), r, 1.0, 1.0) * bell(t, 0.5, 0.6) * 0.6
    t2 = t_axis(0.9 / p.speed)
    exhale = pink(len(t2), r) * bell(t2, 0.1, 0.6) * 0.35
    return normalise(cat(inhale, exhale, gap=0.15), -8)


RECIPES = {"alarm": alarm, "greet": greet, "inquire": inquire, "peck": peck, "chirp": chirp, "coo": coo, "wheee": wheee,
           "sing": sing, "snore": snore}
MOOD_SOUNDS = {  # situation -> builder(p, v)
    "happy": lambda p, v: cat(greet(p, v), chirp(p, 4 * v)),
    "curious": lambda p, v: inquire(p, v),
    "sad": lambda p, v: babble(p, "oh nein", "sad", v),
    "sleepy": lambda p, v: cat(coo(p, v), snore(p, v), gap=0.3),
    "annoyed": lambda p, v: cat(peck(p, v), babble(p, "hmpf", "angry", v), peck(p, v + 7)),
    "startled": lambda p, v: alarm(p, v),
    "proud": lambda p, v: cat(greet(p, v), babble(p, "ta da", "excited", v)),
    "ouch": lambda p, v: cat(alarm(p, v), babble(p, "aua", "sad", v), gap=0.12),
    "play": lambda p, v: cat(chirp(p, v), chirp(p, v + 1), wheee(p, v), gap=0.04),
}


def write_wav(path, x):
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(SR)
        w.writeframes((np.clip(x, -1, 1) * 32767).astype("<i2").tobytes())


DUCKY_SEED = 1911  # default until one is picked from `seeds`


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["preview", "seeds"])
    ap.add_argument("out")
    ap.add_argument("--seed", type=int, default=DUCKY_SEED)
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    if a.cmd == "seeds":
        for s in (1911, 7, 42, 100, 2024, 31337, 555, 8080):
            p = Personality(s)
            write_wav(out / f"seed_{s}_greet_happy.wav", cat(greet(p, 0), babble(p, "hallo ducky", "happy"), gap=0.25))
        return
    p = Personality(a.seed)
    for tag, f in RECIPES.items():
        write_wav(out / f"{tag}.wav", cat(*[f(p, v) for v in range(3)], gap=0.35))
    for mood, f in MOOD_SOUNDS.items():
        write_wav(out / f"mood_{mood}.wav", f(p, 0))
    for text, mood in (("hallo ducky", "happy"), ("was ist das", "question"), ("ich hab hunger", "sad"),
                       ("spielen wir was", "excited"), ("lass mich in ruhe", "angry")):
        write_wav(out / f"babble_{text.replace(' ', '_')}_{mood}.wav", babble(p, text, mood))


if __name__ == "__main__":
    main()
