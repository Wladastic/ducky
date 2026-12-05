// Host check of cam/voice.h: renders every name to WAV (same names as the firmware).  g++ -O2 -o voice_host.bin voice_host.cpp
#include <cstdio>
#include "../../cam/voice.h"
static void wav(const char *path, const voice::Buf &x) {
  FILE *f = fopen(path, "wb"); uint32_t n = x.size(), b = n * 2, sr = voice::SR, br = sr * 2, sz = 36 + b; uint16_t one = 1, two = 2, bits = 16;
  fwrite("RIFF", 1, 4, f); fwrite(&sz, 4, 1, f); fwrite("WAVEfmt ", 1, 8, f); uint32_t fl = 16; fwrite(&fl, 4, 1, f);
  fwrite(&one, 2, 1, f); fwrite(&one, 2, 1, f); fwrite(&sr, 4, 1, f); fwrite(&br, 4, 1, f); fwrite(&two, 2, 1, f); fwrite(&bits, 2, 1, f);
  fwrite("data", 1, 4, f); fwrite(&b, 4, 1, f);
  for (float v : x) { int16_t s = (int16_t)fmaxf(-32768, fminf(32767, v * 32767)); fwrite(&s, 2, 1, f); }
  fclose(f);
}
int main(int argc, char **argv) {
  voice::P p(argc > 2 ? atoi(argv[2]) : 1911);
  const char *names[] = {"greet", "happy", "curious", "sad", "sleepy", "annoyed", "startled", "proud", "ouch", "play", "chirp", "coo",
                         "peck", "alarm", "wheee", "sing", "snore", "say:happy:hallo ducky", "say:question:was ist das"};
  printf("seed %u pitch %.0f Hz\n", p.seed, p.pitch);
  for (auto n : names) {
    voice::Buf b; voice::render(p, n, 0, b);
    char path[256]; snprintf(path, sizeof path, "%s/%s.wav", argc > 1 ? argv[1] : ".", n);
    for (char *c = path + strlen(argc > 1 ? argv[1] : "."); *c; c++) if (*c == ':' || *c == ' ') *c = '_';
    wav(path, b);
    double pk = 0; bool fin = true; for (float v : b) { pk = fmax(pk, fabs(v)); fin &= std::isfinite(v); }
    printf("%-28s %5.2f s peak %.2f %s\n", n, b.size() / (double)voice::SR, pk, fin ? "" : "NOT FINITE");
  }
}
