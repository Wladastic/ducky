# Ducky – bill of materials

One Ducky (XGO-Duck with MF90 servos, ESP32-S3 brains). Prices are Amazon prices (2026), in euros; **?** = still to fill in.
Mechanics follow Luwu's [XGO-Duck BOM](https://github.com/LuwuDynamics/xgoduck_hardware/blob/main/BOM.md) without the roller skates; the parts that differ are listed here.

## Electronics

| Qty | Part | Used for | Price |
|---:|---|---|---:|
| 15 | Miuzei MF90 servo (metal gears, 9 g class) | 14 joints + beak | 20 for < 60 |
| 1 | ESP32-S3-DevKitC-1 N16R8 (2x USB-C) | trunk: walk policy, servos, IMU, Wi-Fi API | ? |
| 1 | ESP32-S3-CAM (OV3660, 16 MB flash, board ESP32CAM_V1.1) | head: camera, voice, sounds, beat tracker | ? |
| 1 | PCA9685 16-channel servo driver | all 15 servos (ch 0-14) | ? |
| 1 | GY-521 (MPU-6050) | IMU, on the perfboard | ? |
| 1 | VL53L0X ToF sensor | distance, in `FACE_TOF` | ? |
| 1 | MAX98357A I2S amp | head speaker | ? |
| 1 | INMP441 I2S microphone | head: beat tracker | ? |
| 1 | Speaker 4 Ω 3 W, size ? | head | ? |
| 1 | UBEC 8 A (set to 5.2 V) | servo power into PCA V+ | ? |
| 2 | Traco TSR 1-2450 (5 V 1 A) | logic power, one per ESP32 | ? |
| 1 | Blade fuse 5 A + inline holder | battery + | ? |
| 2 | Mini toggle switch SPST, 6 mm hole | main power, UBEC | ? |
| 1 | NP-F550 battery (ENEGON 2-pack 2900 mAh + dual USB charger) | 7.4 V | ? |
| 1 | Perfboard 5 x 7 cm | trunk board (wiring plan) | ? |
| 2 | Female socket strip, 22 pins used | DevKit on the perfboard | ? |
| 1 + 1 | Resistors 94 kΩ (2 x 47 kΩ), 20 kΩ (2 x 10 kΩ) | battery voltage divider | ? |
| – | Tinned, insulated 22 AWG wire | all leads (battery: 2 cores in parallel) | ? |
| – | Servo extension leads | head servos through the body | ? |
| – | Copper pin ~1.5 mm (e.g. 1.5 mm² mains core) | battery contacts in `NPF_TOP_PLATE` | – |

## Mechanics on top of Luwu's BOM

| Qty | Part | Where |
|---:|---|---|
| 8 | M2 x 6 countersunk | `ANKLE_DISC` (2 x 4) |
| 4 | M2 countersunk, length ? | `MOUTH_DISC` |
| 4 | M2 x 10 countersunk | `NPF_TOP_PLATE`/`NPF_TOP_COVER` (2), `NPF_BOTTOM_LID` (2) |
| 4 | M2 x 8 countersunk | `ELECTRONICS_LID` |
| 4 | M3 screw, length ?, head inside | `ELECTRONICS_CASE` into `NPF_HOLDER` |
| 4 | M2.5 screw, length ? | PCA9685 in the case |
| 4 | M2 standoff, height ? | perfboard in the case |

Not needed from Luwu's BOM: Arduino UNO Q, robot expansion board, Feetech 1910 servos and their cables, 18650 pack and charger.

## Printing

PLA for everything except the parts with `TPU` in the name (feet soles, beak). Print set: `hardware/Ducky_V2.<newest>/`.
