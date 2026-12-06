# Ducky

<p align="center">
  <img src="docs/images/ducky_front.jpg" alt="Ducky, front view" width="380">
  <img src="docs/images/ducky_back.jpg" alt="Ducky, back view with the electronics backpack" width="380">
</p>
<p align="center"><sub>🚧 <b>Under construction:</b> the cables are not routed and tucked away yet, the head leads and
the power switch still hang loose.</sub></p>

> [!WARNING]
> **Work in progress, experimental.** Ducky does not walk yet; problems turned up in the first real tests.
> The electronics are still being improved: the trunk perfboard works, but whether the chosen PWM board (PCA9685)
> and power setup are good enough for 15 servos is not confirmed yet. Neck and hip parts that broke in the first tests
> are repaired; the neck parts are being reinforced.
> **[Click here for the current status →](STATUS.md)**

An XGO-Duck build with cheaper Miuzei MF90 servos and an ESP32-S3 board (or two with camera) instead of the Arduino UNO Q and Feetech servos.
Based on Luwu Dynamics' [xgoduck_hardware](https://github.com/LuwuDynamics/xgoduck_hardware) and
[xgoduck_rl](https://github.com/LuwuDynamics/xgoduck_rl), which build on Pollen Robotics' Microduck.

## Highlights

- **Cheap servos:** 15 Miuzei MF90 PWM servos instead of Feetech bus servos, with reshaped servo frames and
  output discs for the MF90.
- **Walking without position feedback:** the MF90 has no position readout, so the walk policy was first trained
  with feedback as a teacher, then distilled into a policy that only uses the IMU, the walk command and its own previous actions.
- **Duck Menu:** a desktop app to train and play policies in simulation, explore the 3D assembly part by part,
  calibrate the servos and drive the real duck over Wi-Fi.
- **More than walking (in simulation):** navigation trained with the distance sensor, a pet mode, voice and music.

<table>
  <tr>
    <td><img src="docs/images/duck_menu_parts.jpg" alt="Duck Menu: 3D assembly of the MF90 build"></td>
    <td><img src="docs/images/duck_menu_exploded.jpg" alt="Duck Menu: exploded view"></td>
  </tr>
  <tr>
    <td align="center">Duck Menu: 3D assembly, colour-coded by part source</td>
    <td align="center">Pulled apart to see where each part goes</td>
  </tr>
  <tr>
    <td><img src="docs/images/duck_menu_simulation.jpg" alt="Duck Menu: simulation of an apartment"></td>
    <td><img src="docs/images/simulation_map.jpg" alt="Simulation: the map the duck builds"></td>
  </tr>
  <tr>
    <td align="center">Simulation: walking and exploring an apartment</td>
    <td align="center">The map the duck builds from its distance sensor</td>
  </tr>
  <tr>
    <td><img src="docs/images/ducky_electronics.jpg" alt="Electronics backpack with ESP32-S3 DevKit and perfboard"></td>
    <td><img src="docs/images/perfboard.png" alt="Perfboard layout"></td>
  </tr>
  <tr>
    <td align="center">Backpack: ESP32-S3 DevKit on the trunk perfboard (cables not tidied yet)</td>
    <td align="center">Perfboard layout (<code>hardware/wiring/</code>)</td>
  </tr>
</table>

## Repository

| Folder | What |
|---|---|
| `hardware/` | print sets `Ducky_V2.<n>/` (newest = the one to print, each with `CHANGES.md`), `wiring/` (trunk wiring plan, perfboard routing), `OPEN_POINTS.md` (build log and to-do) |
| `hardware/generators/` | Python scripts that build the changed STLs from Luwu's originals (`make_print_sets.py`, `assembly_glb.py`, …); they read a clone of `xgoduck_hardware` and `xgoduck_rl` next to this repo |
| `firmware/` | trunk (DevKit: walk policy, servos, IMU, Wi-Fi API) and head (camera, voice, sounds) firmware, with `flash-*.sh` scripts |
| `app/` | Duck Menu: desktop app to train, watch and play policies, calibrate, and drive the real duck |
| `training/` | the Ducky changes to `xgoduck_rl` as one patch (`apply.sh` clones upstream at `BASE` and applies it) |
| `BOM.md` | bill of materials with prices |
| `docs/images/` | photos and screenshots for this README |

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
