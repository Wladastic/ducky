# Print list: XgoDuck V5 with MF90

**To print:** `xgoduck_hardware/structure/V5_AUDIO_VIDEO_MF90/` (the whole duck, MF90 cable at the shaft end as on the product video; the count is at the front of each file name; roller skates and the backpack for board V1.1 in `optional/`).
- `V5_AUDIO_VIDEO_MF90_ALT_CABLE_FAR_END/`: only the 10 files that differ, for an MF90 whose cable leaves at the far end.
- Written by `make_print_sets.py`.

## Instead of the original (from `stl/`)
| File | replaces |
|---|---|
| `V5_AUDIO_VIDEO_THIGH_LEFT_SHELL_mf90.stl`, `…RIGHT…` | thigh shells |
| `V5_AUDIO_VIDEO_LEFT_FOOT_mf90.stl`, `…RIGHT…` | feet (support under the heel) |
| `V5_AUDIO_VIDEO_HIP_YAW_01_mf90.stl`, `…02…` | hip yaw brackets |
| `V5_AUDIO_VIDEO_BODY_SHELL_LEFT_mf90.stl`, `…RIGHT…` | body shells |
| `V5_AUDIO_VIDEO_HEAD_PIT__mf90.stl` | head pitch bracket |
| `V5_AUDIO_VIDEO_HEAD_YAW__mf90.stl` | head yaw bracket |
| `V5_AUDIO_VIDEO_HEAD_SERVO_SUPPORT_mf90.stl` | head servo support |
| `V5_AUDIO_VIDEO_HEAD_BOTTOM_mf90.stl` | head bottom (if already printed: shorten two wall pieces by 2.3 mm, `stl/head_cuts_topview.png`) |
| `V5_AUDIO_VIDEO_NONE_28.stl` original | head top shell; the `_mf90` version only saves 0.5 mm |

## New (from `stl/`)
| File | Count |
|---|---|
| `mf90_frame.stl` | 10 (test 1 with a real MF90 first: which side does the cable leave?) |
| `mf90_frame_head_roll.stl` | 1 (head roll) |
| `mf90_frame_ankle.stl` | 2 |
| `mf90_frame_pivot.stl` | 1 |
| `mf90_output_disc.stl` | 14 (test 1–2 on a real MF90 first) |
| `mouth_dummy_1910.stl` | 1 |

## Unchanged from V5
`ANKLE_AXIS_01/02`, `BATTERY`, `BODY`, `EYE`, `FACE`, `FACE_CAMERA`, `FACE_LIGHT`, `FACE_TOF`, `HIP_ROL_OUTPUT_01/02`, `HIP_ROL_SHELL_01/02`, `HIP_YAW_SUPPORT`, `JAW`, `NECK_01/02`, `SHANK_01/02`, `THIGT_SUPPORT_01/02`, one of `ENCLOSURE_FOR_V1` / `ENCLOSURE_FOR_V1P1`.
TPU: `FOOT_BOTTOM_TPU_01/02`, `MOUTH_BOTTOM_TPU`, `MOUTH_UP_TPU`.
Roller skates only: `2x_tire_support_01/02`, `4x_tire_axis_01–04`, `TIRE_01–04`.

## To buy
- 14 × MF90 (16 ordered)
- Bearings: 11 × 16×22×4, 2 × 10×15×3 (+8 for roller skates)
- Screws: M2×6 countersunk self-tapping (almost all), M2.3×8 pan self-tapping (ankle axle), 1 × M3×10 (neck pin); horn screws come with the MF90

## State 14.11. evening
**Ankle (a foot broke):**
- The foot's bearing cheek held the 10×15×3 bearing outwards only by a lip 0.5 mm wide and 0.8 mm thick.
- Between shank plate and bearing cheek there was only 0.2 mm of air. With three printed parts in the stack, the bearing was pressed against the lip.
- New: the back of `mf90_frame_ankle` is 0.6 mm thinner, the air is now 0.8 mm. A 1.5 mm ring sits behind the lip on the outside of the bearing cheek.
- **Reprint:** `mf90_frame_ankle` ×2 and both feet. Everything else in `stl/` is unchanged.

**Cable, second version** in `stl/kabel_wellenseite/`:
- On the SG90 the cable leaves at the shaft end. On the MF90 this is not known yet.
- `stl/` still assumes the far end, as before.
- If the real MF90's cable leaves at the shaft end, take these files from `kabel_wellenseite/` instead:
  - the three frames
  - thigh shells
  - hip yaw brackets
  - body shells
- Picture: `kabel_wellenseite/cable_route_sections.png`.

## State 15.11.
- Head roll: the servo sits in `HEAD_SERVO_SUPPORT` between two walls exactly 34.0 mm apart, as long as the 1910. On the other two sides the support and the head bottom touch it without play too, so a printed 1910-sized frame does not go in.
- New: `mf90_frame_head_roll.stl` is 0.4 mm narrower on each side (33.2 × 19.2 mm). The model leaves 0.25 to 0.44 mm of air per side. `mouth_dummy_1910.stl` is 0.4 mm narrower for the same reason.
- **Reprint:** `1x_FRAME_HEAD_ROLL` and `1x_MOUTH_DUMMY`. Everything else is unchanged; 10 of the frames already printed are needed.
- Check: `head_support_check.py`, picture `png/head_roll_frame_fit.png`.

## State 16.11.
- Head pitch bracket (`HEAD_PIT_`): the file is right; only the 3D view showed it turned. The bracket is symmetric, so the automatic alignment placed it either way round. `head_check.py` now fixes the pose.
- Assembly: the full arm with the 4 holes is screwed to the output disc. The arm with the large cut-out goes on the other side; the MF90's end reaches through it. Head pitch is held on one side only.
- The print folders now hold every part, so `V5_AUDIO_VIDEO_/` is not needed for printing.
- Beak (the test fit): as in the original, the servo sits inside the jaw wall with its spline through the centre hole, and the disc bolts on from outside into the jaw's Ø16.5 × 1 mm recess. New: `mf90_mouth_disc.stl` (hub into the centre hole, 4 M2 countersunk screws into the jaw), `V5_AUDIO_VIDEO_JAW_mf90.stl` (centre hole 5.5 → 8.5 mm; or drill the printed jaw). The beak servo uses a second `FRAME_HEAD_ROLL`. 15 MF90 in total. The model says the beak servo may touch the head yaw servo beyond about +15° head roll: check by hand.
- Print folders renamed (16.11.): `V5_AUDIO_VIDEO_MF90/` is the normal set (cable at the shaft end, like the MF90 product video), `V5_AUDIO_VIDEO_MF90_ALT_CABLE_FAR_END/` holds only the 10 files for a cable at the far end. The old `…KABEL_FERN/WELLE` folders are gone.
