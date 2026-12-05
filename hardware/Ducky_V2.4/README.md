# XgoDuck V5 with MF90 servos

This folder holds the whole duck: you no longer need `V5_AUDIO_VIDEO_`. It is for an MF90 whose cable leaves at the **shaft end** (as on the MF90 product video). If yours leaves at the far end, take the files of the same name from `V5_AUDIO_VIDEO_MF90_ALT_CABLE_FAR_END` instead.

- **Count:** the number at the front of a file name is how often you print the part.
- **Changed for the MF90:** `BODY_SHELL_LEFT`, `BODY_SHELL_RIGHT`, `HEAD_BOTTOM`, `HEAD_PIT_`, `HEAD_SERVO_SUPPORT`, `HEAD_YAW_`, `HIP_YAW_01`, `HIP_YAW_02`, `JAW`, `LEFT_FOOT`, `RIGHT_FOOT`, `THIGH_LEFT_SHELL`, `THIGH_RIGHT_SHELL`. They replace the parts of the same name in `V5_AUDIO_VIDEO_`.
- **New parts:** `FRAME*` (servo frames), `OUTPUT_DISC` (output disc) and `MOUTH_DISC`.
- **Output discs (18.11.):** `OUTPUT_DISC` (11x) sits 2 mm higher on the shaft with a 2 mm longer hub: in the open frames the servo sits deeper and the flush disc rubbed on the frame. `OUTPUT_DISC_ANKLE_NECK` (3x) keeps the original height for the two ankles and the neck pitch, where the servo stands on the frame floor. Since 18.11. evening: shaft bore 4.95 mm (the 4.7 bore printed too tight; a 105 % print fits) and, on `OUTPUT_DISC`, a 4.4 x 1.6 mm recess for the servo screw head. `OUTPUT_DISC_ANKLE_NECK` has only 1 mm above the shaft, so no recess there.
- **Ankle and neck frames (18.11.):** 5 mm slot through the shaft-end wall, open at the top, for the stiff lead of the newer MF90s; one tab screw at the far end.
- **Beak (15th MF90):** the servo sits in a `FRAME_HEAD_ROLL` in the beak pocket of `HEAD_SERVO_SUPPORT`, sticking out towards the jaw; its spline goes through the jaw's centre hole. `MOUTH_DISC` goes on from outside into the jaw's round recess, with 4 M2 countersunk screws into the jaw. `JAW` here has its centre hole opened to 8.5 mm for the disc hub; on an already printed jaw, drill the hole to 8.5 mm. Check after assembly: roll the head to both sides by hand; the model says the beak servo may touch the head yaw servo beyond about +15° roll.
- **Head pitch bracket (`HEAD_PIT_`):** the full arm with the 4 holes goes on the output disc, the arm with the large cut-out on the other side, where the MF90's end reaches through.
- **Head roll and beak:** both servos sit in `HEAD_SERVO_SUPPORT` in pockets without play, so they get `FRAME_HEAD_ROLL`, 0.4 mm narrower on each side; the other 10 servos get `FRAME`.
- **IMU (19.11.):** `IMU_TRAY` holds the GY-521 flat against the back behind the battery case, pins side open; `IMU_LID` (optional) covers the chip half with the same two M2.5/M3 screws. 6.1 mm high, 7.1 with the lid (`imu_shell.py`).
- **Unchanged:** every other part, copied from `V5_AUDIO_VIDEO_` and only renamed (`V5_AUDIO_VIDEO_EYE.stl` is `1x_EYE.stl` here). TPU parts have `TPU` in their name.
- **`optional/`:** roller skates (tires, axles, holders) and the backpack for board V1.1. The normal build does not need them.

Written by `claude-lab/xgoduck-mf90-adapter/make_print_sets.py`, where the dimensions are documented too.
