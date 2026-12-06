# Ducky

> [!WARNING]
> **Work in progress, experimental.** Ducky does not walk yet; problems turned up in the first real tests.
> The electronics are still being improved: the trunk perfboard works, but whether the chosen PWM board (PCA9685)
> and power setup are good enough for 15 servos is not confirmed yet. Some printed neck and hip parts break and are
> being redesigned.
> **[Click here for the current status →](STATUS.md)**

An XGO-Duck build with cheaper Miuzei MF90 servos and an ESP32-S3 board (or two with camera) instead of the Arduino UNO Q and Feetech servos.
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

Copyright © 2026 Wladastic ([github.com/Wladastic](https://github.com/Wladastic)).

Do not remove the copyright notice or present this project, or parts of it, as your own work. Forks and remixes
must credit this repository and state what was changed.

- Everything in this repository except `training/` (hardware, generators, firmware, app, docs) is licensed under
  [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) (full text in [`LICENSE`](LICENSE)):
  - **Attribution:** credit this project (link to this repository) and Luwu Dynamics, and indicate your changes.
  - **NonCommercial:** no commercial use, no selling of parts, kits or code.
  - **ShareAlike:** adaptations must be shared under the same licence.
- `hardware/` is adapted from Luwu Dynamics' XGO-Duck hardware designs
  ([xgoduck_hardware](https://github.com/LuwuDynamics/xgoduck_hardware), CC BY-NC-SA 4.0 since 26.11.2026, see their
  `LICENSING.md`), which build on Pollen Robotics' Microduck. The parts are modified for MF90 servos (see the
  `CHANGES.md` in each print set). For commercial use of the original designs contact Luwu Dynamics.
- `training/`: changes to [xgoduck_rl](https://github.com/LuwuDynamics/xgoduck_rl), Apache-2.0 like upstream
  (`training/LICENSE`).
