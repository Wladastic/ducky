"""Sound files -> the head board's flash over Wi-Fi (speaker in the head since 25.11.): mono 22.05 kHz 16-bit raw, silence
trimmed, peak -1 dBFS, posted raw to http://HOST/api/upload?name=NAME (name = file name without extension, lower case).
Needs ffmpeg and numpy (e.g. claude-lab/xgoduck-esp32/.venv).

  python upload_sounds.py DIR_OR_FILES... [--host ducky-cam.local]"""
import argparse
import json
import subprocess
import urllib.request
from pathlib import Path

import numpy as np

RATE = 22050


def to_raw(f: Path) -> bytes:
    pcm = subprocess.run(
        ["ffmpeg", "-v", "error", "-i", str(f), "-ac", "1", "-ar", str(RATE),
         "-af", "silenceremove=start_periods=1:start_threshold=-45dB,areverse,"
                "silenceremove=start_periods=1:start_threshold=-45dB,areverse",
         "-f", "s16le", "-"], capture_output=True, check=True).stdout
    x = np.frombuffer(pcm, np.int16).astype(np.float32)
    return np.clip(x / max(np.abs(x).max(), 1) * 32767 * 0.89, -32768, 32767).astype("<i2").tobytes()


def upload(host: str, name: str, data: bytes) -> None:
    req = urllib.request.Request(f"http://{host}/api/upload?name={name}", data=data, method="POST",
                                 headers={"Content-Type": "application/octet-stream"})
    with urllib.request.urlopen(req, timeout=60) as r:
        r.read()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("paths", nargs="+")
    ap.add_argument("--host", default="ducky-cam.local")
    a = ap.parse_args()
    files = []
    for p in map(Path, a.paths):
        files += sorted(q for q in p.iterdir() if q.suffix.lower() in (".mp3", ".wav", ".ogg", ".m4a", ".flac")) if p.is_dir() else [p]
    for f in files:
        name = "".join(c if c.isalnum() else "_" for c in f.stem.lower())
        data = to_raw(f)
        upload(a.host, name, data)
        print(f"{f.name:40s} -> {name}.raw  {len(data) / 2 / RATE:5.2f} s", flush=True)
    st = json.load(urllib.request.urlopen(f"http://{a.host}/status", timeout=10))
    print(f"on the head: {len(st['sounds'].split(',')) if st['sounds'] else 0} sounds, {st['fs_free_kb']} KB free")
