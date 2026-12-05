"""Ducky's own print folders (19.11.: "nicht alles in den V5-Ordner von dem anderen Ersteller"):
~/local_ai/ducky/hardware/Ducky_V2.<n>/ is the whole duck at version n; alt_cable_far_end/ and electronics/ beside it.
Each version is complete (print from one folder). CHANGES.md lists what is new against the version before, and every
STL's file date is the date its content last changed, so new parts stand out by date too.

  python ducky_versions.py backfill      once: versions 2.0-2.6 from the xgoduck_hardware mf90 branch history
  (make_print_sets.py adds the next version itself when parts change)"""
import hashlib
import io
import os
import subprocess
import sys
import tarfile
from datetime import datetime
from pathlib import Path

ROOT = Path.home() / "local_ai/ducky/hardware"
HW = Path.home() / "local_ai/xgoduck_hardware"
SUB = {"V5_AUDIO_VIDEO_MF90": ".", "V5_AUDIO_VIDEO_MF90_ALT_CABLE_FAR_END": "alt_cable_far_end",
       "V5_AUDIO_VIDEO_MF90_ELECTRONICS": "electronics"}
HISTORY = [  # (commit on the mf90 branch, what changed)
    ("147d2ce", "First MF90 set: frames, output discs, MF90 versions of shells, thighs, feet, hips and head parts"),
    ("1d1b4ce", "Ankle and neck frames with a slot through the shaft-end wall for the stiff MF90 lead"),
    ("0ad934c", "Output discs 2 mm higher with a longer hub (they rubbed on the frames); originals for ankles and neck"),
    ("8b0440e", "Discs: wider shaft bore (4.95 mm) and a recess for the servo screw head"),
    ("672b234", "IMU tray and lid for the GY-521"),
    ("c41d3bd", "Ankle B: ANKLE_SHANK (shank + frame in one), ANKLE_DISC from outside, 5 mm narrower feet"),
    ("7b07dc7", "Ankle disc with a recess for the servo screw head"),
]


def digest(p):
    return hashlib.sha1(p.read_bytes()).hexdigest()


def versions():
    return sorted((p for p in ROOT.glob("Ducky_V2.*") if p.is_dir()), key=lambda p: int(p.name.split(".")[-1]))


def stls(folder):
    return {p.relative_to(folder).as_posix(): p for p in folder.rglob("*.stl")} if folder else {}


def changes(old, new):
    o, n = stls(old), stls(new)
    added = sorted(k for k in n if k not in o)
    changed = sorted(k for k in n if k in o and digest(n[k]) != digest(o[k]))
    removed = sorted(k for k in o if k not in n)
    return added, changed, removed


def write_changes(folder, prev, title, when):
    added, changed, removed = changes(prev, folder)
    lines = [f"# {folder.name} ({when:%d.%m.%Y %H:%M})", "", title, ""]
    if prev is None:
        lines.append("First version: everything is new.")
    else:
        lines.append(f"Against {prev.name}. Print only these; everything else is the same as before.")
        for kind, fs in (("New", added), ("Changed", changed), ("Removed (no longer needed)", removed)):
            if fs:
                lines += ["", f"**{kind}:**"] + [f"- `{f}`" for f in fs]
    (folder / "CHANGES.md").write_text("\n".join(lines) + "\n")
    # file dates: unchanged parts keep the date of the version that last changed them
    old = stls(prev)
    for k, p in stls(folder).items():
        t = when.timestamp()
        if k in old and digest(old[k]) == digest(p):
            t = old[k].stat().st_mtime
        os.utime(p, (t, t))
    return added, changed, removed


def write_index():
    rows = []
    for v in versions():
        first = (v / "CHANGES.md").read_text().splitlines()
        rows.append(f"| [{v.name}]({v.name}/) | {first[0].split('(')[-1].rstrip(')')} | {first[2]} |")
    (ROOT / "README.md").write_text(f"""# Ducky – print files

Ducky is an XgoDuck build (based on Luwu Dynamics' XgoDuck V5 audio/video) with 15 Miuzei MF90 PWM servos,
an ESP32-S3 DevKit in the trunk and an ESP32-S3-CAM in the head. The original V5 files stay in
`xgoduck_hardware`; everything here is Ducky's own.

**Print from the newest folder.** Each `Ducky_V2.<n>/` is the whole duck. `CHANGES.md` inside says which files are
new against the version before, and the file dates show it too (unchanged parts keep their old date).
Sub-folders: `alt_cable_far_end/` (only for an MF90 whose lead leaves at the far end), `electronics/` (cases and
holders for the electronics), `optional/` (roller skates, backpack).

| version | date | what changed |
|---|---|---|
{chr(10).join(reversed(rows))}

Built by `hardware/generators/make_print_sets.py` (dimensions and checks are documented there).
""")


def backfill():
    if versions():
        sys.exit("hardware already has versions")
    prev = None
    for n, (commit, title) in enumerate(HISTORY):
        folder = ROOT / f"Ducky_V2.{n}"
        when = datetime.fromisoformat(subprocess.run(["git", "-C", HW, "show", "-s", "--format=%aI", commit],
                                                     capture_output=True, text=True, check=True).stdout.strip())
        for src, dst in SUB.items():
            tar = subprocess.run(["git", "-C", HW, "archive", commit, f"structure/{src}"], capture_output=True)
            if tar.returncode:
                continue  # folder not there yet in this commit
            with tarfile.open(fileobj=io.BytesIO(tar.stdout)) as t:
                for m in t.getmembers():
                    if m.isfile():
                        rel = Path(m.name).relative_to(f"structure/{src}")
                        out = folder / dst / rel
                        out.parent.mkdir(parents=True, exist_ok=True)
                        out.write_bytes(t.extractfile(m).read())
        a, c, r = write_changes(folder, prev, title, when)
        print(f"{folder.name}: {len(stls(folder))} STLs, new {len(a)}, changed {len(c)}, removed {len(r)}")
        prev = folder
    write_index()


def publish(files, title, readmes):
    """files: {relative path in the version folder: source path}; readmes: {relative path: text}.
    Writes a new Ducky_V2.<n+1> when any STL differs from the newest version, else nothing. Returns the change lines."""
    vs = versions()
    prev = vs[-1] if vs else None
    old = stls(prev)
    new_digest = {k: hashlib.sha1(Path(src).read_bytes()).hexdigest() for k, src in files.items()}
    if prev is not None and set(old) == set(files) and all(digest(old[k]) == new_digest[k] for k in files):
        return []
    folder = ROOT / f"Ducky_V2.{int(prev.name.split('.')[-1]) + 1 if prev else 0}"
    for k, src in files.items():
        out = folder / k
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_bytes(Path(src).read_bytes())
    for k, text in readmes.items():
        (folder / k).parent.mkdir(parents=True, exist_ok=True)
        (folder / k).write_text(text)
    added, changed, removed = write_changes(folder, prev, title, datetime.now())
    write_index()
    lines = [f"- {folder.name}: {title}"]
    for kind, fs in (("new", added), ("changed", changed), ("removed", removed)):
        if fs:
            lines.append(f"  - {kind}: " + ", ".join(f"`{f}`" for f in fs))
    return lines


if __name__ == "__main__":
    if sys.argv[1:] == ["backfill"]:
        backfill()
    else:
        print(__doc__)
