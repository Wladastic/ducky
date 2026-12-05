# XgoDuck: MF90 instead of HD-1910 – fit analysis (2026-11-13)

Source: sim model `xgoduck_rl/.../xgoduck` (URDF + link meshes, CAD export), split into single parts (`assembly.py`).
Scripts: `axis_stack.py` (everything along each joint axis), `mf90_fit.py [shaft offset]` (puts the MF90 envelope in coaxially and finds what blocks it).
Drawings: `daily/2026-11-13/xgoduck-servo-adapter/`.

## How the joints are built
- Every HD-1910 sits in a pocket of its link; the outer face of the Ø16 output disc lies exactly at the joint origin (t = 0).
- The disc runs in a 16×22×4 bearing (t = −2..2) in the part that carries the servo, with a 1 mm cover plate in front (t = 2..3). The driven part screws onto the disc (4× Ø1.6 on Ø12).
- No rear bracket, except at the ankle: the foot also grips at the back, through a 10×15×3 bearing in the shank.

## MF90 put in coaxially (shaft to case end 4.9 mm per datasheet; shaft flush in a printed Ø16 disc)
- Across: fits the 1910 footprint (u −4.9..17.7 and ±6.1 instead of −9.5..24.5 and ±10), so an insert or sleeve is needed.
- Along: the MF90 case ends at t = 32.7, the 1910 at 26 (rear disc up to 29.5).

| Joint | Blocked by | Overhang |
|---|---|---|
| Hip yaw (both) | nothing | fits |
| Hip pitch + knee (both) | thigh shell, wall t 29.5–31.5 | 3.2 mm |
| Neck pitch | body part | 3.2 mm |
| Head pitch | HEAD_PITCH | 3.7 mm |
| Hip roll (both) | yaw connector, wall from t 26 | 6.7 mm |
| Head yaw | head_yaw | 6.7 mm |
| Head roll | HEAD_PLATFORM / HEAD_COVER | 6.5 / 2.5 mm |
| Ankle (both) | shank from 26, 10×15×3 bearing, foot | 6.7 / 3.5 / 3.3 mm |

Assumption: the shaft ends flush with the disc's outer face; ±1 mm depending on the horn solution. Mapping sim part → print file partly uncertain (left/right mirroring, V5 parts).

## Built (V5 only): `build_mf90.py` (legs), `head_build.py` (head yaw/roll), `head_pivot.py` (neck, head pitch, body shells); files in `stl/`
MF90 dimensions from the datasheet; measured from the sketches (scaled by the dimensioned 32.2 and 32.7 mm): shaft 5.8 mm from the case end (the "4.9 mm" there is the tab overhang), tab top 3.8 below the case top, tab 2.2, free shaft 4.5. Hip, neck and head checked in the sim assembly with the V5 parts fitted in (median deviation ≤ 0.16 mm), moving parts turned over their travel. All 17 STLs watertight.

| File | Count | Note |
|---|---|---|
| `mf90_output_disc.stl` | 14 | outer face down |
| `mf90_frame.stl` | 10 | hip yaw/roll/pitch, knee, head pitch/yaw; back down |
| `mf90_frame_head_roll.stl` | 1 | head roll: 0.4 mm narrower per side (`HEAD_FIT`) because its pocket in HEAD_SERVO_SUPPORT has no play; back down |
| `mf90_frame_ankle.stl` | 2 | ankle; front down |
| `mf90_frame_pivot.stl` | 1 | neck pitch: closed floor with a Ø5.8 pin into the Ø6 hole of the right shell (drill the hole to 6 mm), M3×10 through the pin; front down |
| `mouth_dummy_1910.stl` | 1 | printed block instead of the beak servo, holds the lower beak; 0.4 mm narrower per side (pocket without play); back down |
| `V5_AUDIO_VIDEO_THIGH_{LEFT,RIGHT}_SHELL_mf90.stl` | 1 each | window, MF90 2.6 mm further out |
| `V5_AUDIO_VIDEO_{LEFT,RIGHT}_FOOT_mf90.stl` | 1 each | driven cheek 10.7 mm further out on a shelf; support underneath |
| `V5_AUDIO_VIDEO_HIP_YAW_0{1,2}_mf90.stl` | 1 each | window in the base plate, relief in the wall |
| `V5_AUDIO_VIDEO_BODY_SHELL_LEFT_mf90.stl` | 1 | neck disc bearing moved 10.7 mm out; relief behind the hip yaw MF90 |
| `V5_AUDIO_VIDEO_BODY_SHELL_RIGHT_mf90.stl` | 1 | only the relief behind the hip yaw MF90 (4 mm³) |
| `V5_AUDIO_VIDEO_HEAD_PIT__mf90.stl` | 1 | window in the rear arm. The bracket is symmetric: the full arm with the 4 holes goes on the output disc, the arm with the cut-out on the side where the MF90's end sticks out |
| `V5_AUDIO_VIDEO_HEAD_YAW__mf90.stl` | 1 | window in the wall behind the yaw servo |
| `V5_AUDIO_VIDEO_HEAD_BOTTOM_mf90.stl` | 1 | two wall pieces 2.3 mm shorter (`stl/head_cuts_topview.png`; on a printed part: cut them off) |
| `V5_AUDIO_VIDEO_HEAD_SERVO_SUPPORT_mf90.stl` | 1 | small relief |
| `V5_AUDIO_VIDEO_NONE_28_mf90.stl` | 1 | 0.5 mm pocket, can be left out |

- Neck pitch: like the ankle, supported on both sides (disc 10.7 mm further out, bearing in the left shell moved with it, pin at the back in the right shell).
- Head pitch: one-sided; the ankle solution (bracket 10.7 mm wider) hit the head at −25° head roll, the original did not.
- Beak without a servo (its MF90 end would hit the yaw servo when the head rolls); `mouth_dummy_1910.stl` sits in its place. 14 MF90 needed.
- Frame: a screw under each tab (pilot Ø1.8 × 4.5); the cable slot at the far end ends below it.
- Cable at the shaft end: the SG90 has its cable there; on the MF90 it is still open.
  - Second version with `MF90_KABEL=welle python build_mf90.py` and `head_pivot.py`, output in `stl/kabel_wellenseite/`.
  - Pocket at the shaft end.
  - Closed floors: a 3.1 × 1.3 channel under the servo to the far end. The large old slot stays there, so the servo can be tilted in. These frames fit both cable sides.
  - Notches in the windows of the shells and brackets.
- Ankle after the first print (bearing lip broke):
  - frame back 0.6 mm towards the servo, floor 2.4. That leaves 0.8 mm of air between shank plate and bearing cheek, 0.2 before.
  - 1.5 mm ring behind the 0.5 × 0.8 mm bearing lip of the foot.
- To measure on a real MF90: shaft to case end, tab top below case top, tab thickness, free shaft length, where the cable leaves; weight of a printed frame.
- Printable now: thigh shells, feet, hip yaw brackets (`grid_check.py`: clear for shaft offset 5.3–6.3, tab position 2–6, tab 1.5–2.5, free shaft 3–4.5). Everything else only after measuring a real MF90.
- Extreme pose neck +60° with head pitch +90° touches the body shells (17 mm³), the same as the original.
- `stl/mf90_servo.stl`: MF90 model from the datasheet. `sim_servos.py` puts it with frame and disc in place of the 1910s into the sim link meshes (`assets/*_mf90.stl`, 14 servos; the beak keeps its dummy).
- Sim (`xgoduck_rl`, tasks `…MiuzeiMF90-M6…`, `_mf90_build`): mass per joint MF90 + frame (estimated 5 g, closed 6.6 g) + disc, beak dummy 7 g, 756 g in total; ankle ±75°; foot collision mesh with the moved cheek (`sim_feet.py`).
- Sections: `stl/*_sections.png`, `stl/head_cuts_topview.png`.

## 3D view (Duck Menu)
- `assembly_glb.py mf90 v5 v2` and `sim_glb.py` (MicroDuck) write `assembly/<model>.glb` + `.json`.
- `v5_3mf.py` reads the assembly view of `xgoduck_hardware/3DManufacturingFormat/xgoduckV5.3mf`. It places 28 parts as in the simulation at q = 0 (0.3° / 0.4 mm), among them face, light, ToF, eye, backpack, soles and the upper beak.
- The feet are set onto those soles: ankle axis exact, flat foot bottom on the sole. The sim foot has the sole fused to it and fits the printed foot only to about 1 mm.
- The camera holder is not mounted in the 3MF. Its pose is estimated: the tube goes through the camera hole into the eye, the plate lies on the screw bosses. The lower TPU beak is still missing. The V2 3MF has no assembly view.
