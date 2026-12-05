"""Ducky's print set: the whole duck (XgoDuck V5 audio/video base, MF90 servos, Ducky's own parts), published as a
new version folder ~/local_ai/ducky/hardware/Ducky_V2.<n>/ whenever an STL changed (ducky_versions.py):
  python make_print_sets.py "what changed"
Main folder: MF90 cable at the shaft end (build files in stl/kabel_wellenseite/, the rest from stl/);
alt_cable_far_end/: the files that differ for an MF90 whose cable leaves at the far end (build files in stl/);
electronics/: battery holder, electronics case, IMU tray; optional/: roller skates, backpack.
The unchanged V5 parts are read from xgoduck_hardware/structure/V5_AUDIO_VIDEO_ (Luwu's originals)."""
from pathlib import Path

HERE = Path(__file__).parent
STL = HERE / "stl"
VARIANT = STL / "kabel_wellenseite"
DEST = Path.home() / "local_ai/xgoduck_hardware/structure"
# build file -> (count, name in the print set)
PARTS = {
    "mf90_frame.stl": (10, "FRAME"),
    "mf90_frame_head_roll.stl": (2, "FRAME_HEAD_ROLL"),  # head roll and beak: both pockets have no play
    "mf90_ankle_shank.stl": (2, "ANKLE_SHANK"),  # 19.11.: shank plate + ankle frame in one (ankle_b.py)
    "mf90_ankle_disc.stl": (2, "ANKLE_DISC"),  # goes on from outside through the foot cheek
    "mf90_frame_pivot.stl": (1, "FRAME_NECK"),
    "mf90_output_disc.stl": (11, "OUTPUT_DISC"),  # 2 mm higher on the shaft (18.11., open frames)
    "mf90_output_disc_floor.stl": (1, "OUTPUT_DISC_NECK"),  # servo stands on the frame floor: original height
    "mf90_mouth_disc.stl": (1, "MOUTH_DISC"),
    **{f"V5_AUDIO_VIDEO_{n}_mf90.stl": (1, n) for n in (
        "THIGH_LEFT_SHELL", "THIGH_RIGHT_SHELL", "LEFT_FOOT", "RIGHT_FOOT", "HIP_YAW_01", "HIP_YAW_02",
        "BODY_SHELL_LEFT", "BODY_SHELL_RIGHT", "HEAD_PIT_", "HEAD_YAW_", "HEAD_SERVO_SUPPORT", "HEAD_BOTTOM", "JAW",
        "FACE_CAMERA")},  # 22.11., face_camera.py: a real camera pupil instead of Luwu's dummy
    # 30.11., hip_roll_output.py: centre hole through the plate, so the disc's centre screw goes in after the part
    **{f"V5_AUDIO_VIDEO_HIP_ROL_OUTPUT_0{k}_mf90.stl": (1, f"HIP_ROL_OUTPUT_0{k}") for k in (1, 2)},
}
# electronics/: build file -> (count, name)
ELECTRONICS = {
    # 25.11. (V2.13), npf_holder_v213.py: contacts at the top; the V2.9 bottom contact plate + cover (npf_holder_v28.py) are gone
    "ducky_npf_holder_v213.stl": (1, "NPF_HOLDER"),  # replaces BATTERY, loads from below; screw blocks for the top plate
    "ducky_npf_top_plate.stl": (1, "NPF_TOP_PLATE"),  # contact pins over the terminals (battery terminals up)
    "ducky_npf_top_cover.stl": (1, "NPF_TOP_COVER"),  # closes the solder pockets and lead grooves on top
    "ducky_npf_bottom_lid.stl": (1, "NPF_BOTTOM_LID"),  # closes the bottom, 2 PLA springs press the battery up
    # ELECTRONICS_CASE (back_v2.py, V2.7) left out since V2.8: it does not fit the new holder; a new open case follows
    "ducky_electronics_case_v210.stl": (1, "ELECTRONICS_CASE"),  # 21.11., electronics_case_v210.py: open tray
    "ducky_electronics_lid_v210.stl": (1, "ELECTRONICS_LID"),  # its lid, UBEC stuck on the inside
    "imu_tray.stl": (1, "IMU_TRAY"),
    "imu_lid.stl": (1, "IMU_LID"),
    "speaker_box_40mm.stl": (1, "SPEAKER_BOX_40MM"),  # 16.11., outside box; not needed with ELECTRONICS_CASE
    "speaker_box_40mm_grille.stl": (1, "SPEAKER_BOX_40MM_GRILLE"),
}
ORIGINAL = "V5_AUDIO_VIDEO_"
CHANGED = {k.removeprefix(ORIGINAL).removesuffix("_mf90.stl") for k in PARTS if k.startswith(ORIGINAL)}
REPLACED = {"SHANK_01", "SHANK_02",  # inside ANKLE_SHANK since 19.11.
            "BATTERY", "ENCLOSURE_FOR_V1"}  # NPF_HOLDER and ELECTRONICS_CASE since 19.11. (V2.7)
LOG = HERE / "print_set_changes.md"  # which files a run wrote, so old prints can be told from new ones
README = """# Ducky – the whole duck

Ducky is the XgoDuck V5 audio/video with 15 Miuzei MF90 servos and Ducky's own parts. This folder is everything you print. It is for an MF90 whose cable leaves at the **shaft end** (as on the MF90 product video); for a cable at the far end take the files of the same name from `alt_cable_far_end/`.

- **What is new in this version:** `CHANGES.md`. Unchanged parts keep the file date of the version that last changed them.
- **Count:** the number at the front of a file name is how often you print the part.
- **Changed for the MF90:** {changed}. Changed against Luwu's V5 parts of the same name.
- **New parts:** `FRAME*` (servo frames), `ANKLE_SHANK`, `OUTPUT_DISC`, `ANKLE_DISC` and `MOUTH_DISC`.
- **Output discs (18.11.):** `OUTPUT_DISC` (11x) sits 2 mm higher on the shaft with a 2 mm longer hub: in the open frames the servo sits deeper and the flush disc rubbed on the frame. `OUTPUT_DISC_NECK` keeps the original height for the neck pitch, where the servo stands on the frame floor. Since 18.11. evening: shaft bore 4.95 mm (the 4.7 bore printed too tight; a 105 % print fits) and, on `OUTPUT_DISC`, a 4.4 x 1.6 mm recess for the servo screw head. `OUTPUT_DISC_NECK` and `MOUTH_DISC` have only 1 mm above the shaft, so no recess there; `ANKLE_DISC` (19.11.) has a recess down to 1 mm above the shaft.
- **Neck frame (18.11.):** 5 mm slot through the shaft-end wall, open at the top, for the stiff lead of the newer MF90s; one tab screw at the far end.
- **Ankle (19.11., new design):** `ANKLE_SHANK` is shank plate and ankle frame in one part (replaces `SHANK_01`, `SHANK_02` and `FRAME_ANKLE`); the lead slot at the shaft end turns sideways at the bottom both ways. The foot's servo cheek sits right above the servo and has a slot open to the top. Assembly: servo into `ANKLE_SHANK` (lead down the slot and out sideways), put the block into the foot from above (the spline slides down the cheek slot), `ANKLE_AXIS` and its screw from outside into the bearing as before, then `ANKLE_DISC` from outside onto the spline (neutral position), centre screw, and 4 M2x6 countersunk screws through the disc into the cheek. The foot is 5 mm narrower.
- **Beak (15th MF90):** the servo sits in a `FRAME_HEAD_ROLL` in the beak pocket of `HEAD_SERVO_SUPPORT`, sticking out towards the jaw; its spline goes through the jaw's centre hole. `MOUTH_DISC` goes on from outside into the jaw's round recess, with 4 M2 countersunk screws into the jaw. `JAW` here has its centre hole opened to 8.5 mm for the disc hub; on an already printed jaw, drill the hole to 8.5 mm. Check after assembly: roll the head to both sides by hand; the model says the beak servo may touch the head yaw servo beyond about +15° roll.
- **Camera (V2.11, `FACE_CAMERA`):** Luwu's part is a dummy (solid pupil). Here the pupil is a tube that holds the OV3660 of the ESP32-S3-CAM inside the eye ring: the lens is the pupil (about 48° view; V2.12: seat 7 mm further back, the flex only reaches ~5 mm out of the connector). Lift the camera off the SD slot, push it on its flex **from behind** through the plate and the tube into the square seat, lens forward, until it sits on the front lip; a drop of glue. The flex goes straight back into the board's connector. The board lies across behind the plate, parts side to the front, SD card / USB-C end to the duck's right.
- **Head pitch bracket (`HEAD_PIT_`):** the full arm with the 4 holes goes on the output disc, the arm with the large cut-out on the other side, where the MF90's end reaches through.
- **Head roll and beak:** both servos sit in `HEAD_SERVO_SUPPORT` in pockets without play, so they get `FRAME_HEAD_ROLL`, 0.4 mm narrower on each side; the other 10 servos get `FRAME`.
- **Back (V2.13/2.14, `electronics/`):** `NPF_HOLDER` replaces `BATTERY` (same 4 screws into `BODY`). It is a sleeve open at the bottom for the ENEGON NP-F550 (21 x 38 x 70 mm; V2.14: a front wall takes up the room the old 24 mm pack needed, so the label side lies on the back wall and the pins meet the sockets): the body shells hang over the front of the battery, so the NP-F550 slides in **from below**, **terminals up**, **label side to the back**. The contacts sit on top since V2.13: `NPF_TOP_PLATE` lies on the back strip of the sleeve (behind the shells) and has a 1.6 mm hole over each battery terminal for the contact pin (solid copper wire ~1.5 mm, e.g. a 1.5 mm² mains core, sticking out 2-3 mm underneath: try with the battery); solder joint in the round pocket on top, the lead runs in the groove straight back (two 22 AWG cores side by side fit). `NPF_TOP_COVER` goes over it; plate and cover are held by the same 2 **M2x10** countersunk screws into the two blocks on top of the holder. `NPF_BOTTOM_LID` closes the bottom (2 **M2x10** countersunk, as before), no contacts: its two springy tongues press the battery up against the pins (they bend 0.5-1.5 mm when the lid is screwed on, for a 70-71 mm long pack). **Polarity (marked on the plate, top and underneath): + on the duck's LEFT, − on its right** (the other way round than V2.9: the battery is turned over); the info contact next to − stays free. The leads leave the plate at the back straight into the electronics case: **two 4 mm holes in the case front plate**, 16.7 mm left and right of the middle, centre 3.9 mm under the top outer edge (drill them into a printed case); inside they run down between the front plate and the perfboard. - **Electronics case (V2.10, `electronics/`):** `ELECTRONICS_CASE` is an open tray on the back of `NPF_HOLDER` (4 M3 through its front plate into the holder, heads inside), `ELECTRONICS_LID` closes it from behind (4 M2x8 countersunk). It reaches 32 mm behind the holder (the V2.7 case 42). Inside, front to back: the perfboard (wiring plan v3) lying across on 4 M2 standoffs, component side to the back, the DevKit's USB-C end to the duck's **right** (slot in the right wall), the DevKit at the top; the PCA9685 lies flat under the perfboard, chip side down, servo plugs pointing down (servo leads out through the two floor windows), held by 4 M2.5 screws from above: **put the PCA in before the perfboard**. The UBEC sticks with its pad on the inside of the lid; the two TSR 1-2450 stand on the perfboard (wiring plan v5). Both switches go in the right wall under the USB slot (6.2 mm holes: drill or file to your switches). The two floor windows at the front were for the battery leads up to V2.12 (contacts at the bottom). Print the tray front plate down and the lid flat, no supports.
- **IMU:** in the case the GY-521 sits on the perfboard under the DevKit (wiring plan v3). `IMU_TRAY`/`IMU_LID` (in `electronics/`) are only for the test setup without the perfboard.
- **`electronics/SPEAKER_BOX_40MM*`:** optional plug-on speaker box; Ducky's voice comes from the head.
- **Unchanged:** every other part is Luwu's V5 part, only renamed (`V5_AUDIO_VIDEO_EYE.stl` is `1x_EYE.stl` here). TPU parts have `TPU` in their name.
- **`optional/`:** roller skates (tires, axles, holders) and the backpack for board V1.1. The normal build does not need them.

Written by `hardware/generators/make_print_sets.py`, where the dimensions are documented too.
"""

ALT_README = """# Ducky – alternative for an MF90 cable at the far end

Only for an MF90 whose cable leaves at the **far end** of the case (opposite the shaft). Print everything from the folder above, but take these files from here instead of the ones of the same name there:

{files}

The frames route the cable to the far end; the shells and brackets have their cable notches there. Everything else is the same.
"""

if __name__ == "__main__":
    import datetime
    import sys

    import ducky_versions as dv
    title = " ".join(sys.argv[1:]) or "update"
    files = {}
    alt_names = []
    for f, (n, label) in PARTS.items():
        target = f"{n}x_{label}.stl"
        shaft_end = VARIANT / f
        files[target] = shaft_end if shaft_end.exists() else STL / f
        if shaft_end.exists():  # differs with the cable at the far end
            files[f"alt_cable_far_end/{target}"] = STL / f
            alt_names.append(target)
    for f, (n, label) in ELECTRONICS.items():
        files[f"electronics/{n}x_{label}.stl"] = STL / f
    # every part the build leaves alone, so the folder is the whole duck
    for f in sorted((DEST / ORIGINAL).glob(f"{ORIGINAL}*.stl")):
        name = f.stem.removeprefix(ORIGINAL)
        if name in CHANGED or name in REPLACED:
            continue
        optional = any(k in name for k in ("tire", "TIRE", "ENCLOSURE_FOR_V1P1"))
        files[("optional/" if optional else "") + f"1x_{name.removeprefix('2x_').removeprefix('4x_')}.stl"] = f
    changed_names = ", ".join(f"`{n}`" for n in sorted(CHANGED))
    readmes = {"README.md": README.format(changed=changed_names),
               "alt_cable_far_end/README.md": ALT_README.format(files="\n".join(f"- `{n}`" for n in sorted(alt_names)))}
    lines = dv.publish(files, title, readmes)
    if lines:
        stamp = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
        LOG.write_text(f"### {stamp}\n" + "\n".join(lines) + "\n\n" + (LOG.read_text() if LOG.exists() else ""))
    print("\n".join(lines) or "no STL changed")
