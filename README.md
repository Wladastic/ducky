# Ducky

> [!WARNING]
> **Work in progress, experimental.** Ducky does not walk yet; problems turned up in the first real tests.
> The electronics are still being improved: the trunk perfboard works, but whether the chosen PWM board (PCA9685)
> and power setup are good enough for 15 servos is not confirmed yet. Some printed neck and hip parts break and are
> being redesigned.
> **[Click here for the current status →](STATUS.md)**

An XGO-Duck build with cheaper Miuzei MF90 servos and a ESP32-S3 board (or two with camera) instead of the Arduino UNO Q and Feetech servos.
Based on Luwu Dynamics' [xgoduck_hardware](https://github.com/LuwuDynamics/xgoduck_hardware) and
[xgoduck_rl](https://github.com/LuwuDynamics/xgoduck_rl), which build on Pollen Robotics' Microduck.

| Folder | What |
|---|---|
| `hardware/` | print sets `Ducky_V2.<n>/` (newest = the one to print, each with `CHANGES.md`), `wiring/` (trunk wiring plan, perfboard routing), `OPEN_POINTS.md` (build log and to-do) |
| `hardware/generators/` | Python scripts that build the changed STLs from Luwu's originals (`make_print_sets.py`, `assembly_glb.py`, …); they read a clone of `xgoduck_hardware` and `xgoduck_rl` next to this repo |
| `firmware/` | trunk (DevKit: walk policy, servos, IMU, Wi-Fi API) and head (camera, voice, sounds) firmware, with `flash-*.sh` scripts |
| `app/` | Duck Menu: desktop app to train, watch and play policies, calibrate, and drive the real duck |
| `training/` | the Ducky changes to `xgoduck_rl` as one patch (`apply.sh` clones upstream at `BASE` and applies it) |
| `BOM.md` | bill of materials with prices |

## Licence

- `training/`: changes to `xgoduck_rl`, Apache-2.0 like upstream (`training/LICENSE`).
- `hardware/`: adapted from Luwu Dynamics' XGO-Duck hardware designs, licensed
  [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) (their `LICENSING.md`, since 26.11.2026).
  This adaptation is shared under the same licence: noncommercial use, credit Luwu Dynamics (and Pollen Robotics'
  Microduck), share changes alike. The parts are modified for MF90 servos (see the `CHANGES.md` in each print set).
