# Test wiring (no perfboard)

Quick stand test: DevKit, PCA9685 and MPU-6050 joined with short soldered wires (10-15 cm) on the header pins.
Pins as in `firmware/trunk/config.h`; numbers are printed on the DevKit.

## Parts
| Name here | What it is |
|---|---|
| **DevKit** | ESP32-S3 DevKitC-1 N16R8: the microcontroller board (MCU) in the trunk, runs the firmware |
| **PCA** | PCA9685 board: 16-channel servo driver, makes the PWM signals for the 15 servos; blue board with the screw terminal |
| **MPU** | MPU-6050 on the small GY-521 board: IMU (gyroscope + accelerometer), tells the policy how the trunk is tilted and turning |
| **ToF** | VL53L0X laser distance sensor (face, `FACE_TOF`): measures how far the next obstacle is in front |
| **UBEC** | step-down for the servo power (battery 8.4 V -> 5.2 V / 6 V) |
| **I2C** | the 2-wire bus (SDA data, SCL clock) the DevKit uses to talk to PCA and MPU |

## Wires
| From | To |
|---|---|
| DevKit `3V3` | PCA `VCC` (left header) |
| DevKit `G` | PCA `GND` (left header) |
| DevKit `5` | PCA `SDA` (left header) |
| DevKit `6` | PCA `SCL` (left header) |
| PCA `VCC` / `GND` / `SDA` / `SCL` (right header) | MPU-6050 `VCC` / `GND` / `SDA` / `SCL` |
| PCA `VCC` / `GND` / `SDA` / `SCL` (right header, second wire on the same pins) | ToF `VIN` / `GND` / `SDA` / `SCL` |
| DevKit `8` | DevKit `G` (bridge: battery input at 0 V, battery guard off) |
| UBEC out + / - | PCA screw terminal `V+` / `GND` |
| battery + / - (over the switch) | UBEC in (solder pads) |

- PCA, MPU and ToF share SDA/SCL: I2C is a bus, they have their own addresses (0x40, 0x68, 0x29).
- ToF `XSHUT` and `GPIO1` stay open (one sensor, no re-addressing). `VIN` takes 3.3 V. Cable through the neck to the face.
- MPU `AD0` open. PCA `V+` on the header stays free; servo power only over the screw terminal.
- UBEC jumper on 5.2 V. DevKit powered over USB-C from the PC. Never feed servos from the DevKit's 5V pin.
- Battery roughly where the holder will sit (back, terminals down): it is the heaviest part.

## Servo channels (PCA)
| Ch | Joint | Ch | Joint | Ch | Joint |
|---|---|---|---|---|---|
| 0 | neck_pitch | 5 | left_hip_yaw | 10 | right_hip_yaw |
| 1 | head_pitch | 6 | left_hip_roll | 11 | right_hip_roll |
| 2 | head_yaw | 7 | left_hip_pitch | 12 | right_hip_pitch |
| 3 | head_roll | 8 | left_knee | 13 | right_knee |
| 4 | beak | 9 | left_ankle | 14 | right_ankle |

## Flash and test
```bash
cd ~/local_ai/ducky/firmware
FQBN="esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,CDCOnBoot=default"
arduino-cli compile --fqbn "$FQBN" --build-path build_trunk trunk
arduino-cli upload  --fqbn "$FQBN" -p /dev/ttyACM0 --input-dir build_trunk trunk
arduino-cli monitor -p /dev/ttyACM0 -c baudrate=115200
```
1. Monitor should say `PCA9685 ok, IMU ok, ToF ok`; `/api/status` shows `"tof":{"face":<mm>}`.
2. Then switch the battery on.
3. `http://ducky.local/api/home` (or `http://192.168.4.1/api/home` in the access point `Ducky-Setup`, password `quackquack`): ramps slowly into the stand pose. `/api/off`: all servos limp.
