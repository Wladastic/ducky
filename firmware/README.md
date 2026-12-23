# Ducky firmware (ESP32-S3 boards)

| Board | Sketch | Does |
|---|---|---|
| Trunk: ESP32-S3 DevKit N16R8 | `trunk/` | 15 MF90 over the PCA9685 (ramped, limp until commanded, per-joint trim in flash), MPU-6050, battery voltage, Wi-Fi API, UART link to the head (asks it for voice and sounds, gets the beat) |
| Head: ESP32-S3-CAM (OV3660) | `cam/` | camera stream (MJPEG, VGA), colour detector, speaker + microphone (`audio.h`: computed voice, sound files in its flash, beat tracker), takes the Wi-Fi network from the trunk over UART |

The trunk runs Duck Menu's default walk at 50 Hz in its own task: observation exactly as in the sim
(`tools/export_walk.py` writes `trunk/policy_walk.h` with an int8 network and two test vectors; the board checks them at boot).


## Before the first walk (on the stand, feet free)
1. Calibration tab in Duck Menu with "Real duck" on, or the page on http://ducky.local: every joint to 0, put the discs on
   so the joint is at the CAD zero; fine-tune with `/api/trim?name=..&deg=..`, then `/api/save`.
2. Direction: move a joint by +20 in the sim calibration view and on the duck. If the duck's joint turns the other way:
   `/api/dir?name=JOINT&sign=-1`, then `/api/save`.
3. IMU mounting: duck level -> `/api/status` "gravity_trunk" about (0, 0, -1); nose down -> x positive... wrong axes or
   signs: `/api/imu_map?x=1&y=2&z=3` (chip axis per trunk axis, minus = flipped), then `/api/save`.
   Then, trunk level: `/api/imu_level` (Duck Menu Calibrate tab: "Set level") takes the chip's mounting tilt out, then `/api/save`.
4. `/api/walk?on=1` (ramps to HOME, then the policy), steer with `/api/cmd?vx=0.2&vy=0&wz=0` at least once a second
   (no command for 1 s = stand), stop with `/api/walk?on=0` or `/api/off`. Tilted over ~50 deg for 0.5 s: he stops and goes limp.

## Wiring
Trunk (every pin is on the DevKit's 3V3/5V header row, as on the perfboard plan
`hardware/wiring/ducky_wiring.html`): I2C SDA 5, SCL 6 (PCA9685 VCC 3V3, OE GND, V+ from the UBEC; MPU-6050;
VL53L0X in the face through the neck); battery over 94k/20k to GPIO8; head link: trunk 17 -> head 42, trunk 18 <- head 41,
common GND.

Head (speaker and mic sit in the head): the board's headers only bring out IO46, IO45, IO42, IO41, IO21, IO14
(left row, under 5V and GND) and IO2, IO0, U0R, U0T (right row, under 3V3). One I2S port for both, clock shared:
IO14 = BCLK (amp BCLK + mic SCK), IO21 = WS (amp LRC + mic WS), IO46 = amp DIN, IO2 = mic SD.
MAX98357A VIN 5V, GND, SD open; INMP441 VDD 3V3, GND, L/R GND. IO0 and IO45 stay free (boot straps: IO45 high at reset
switches the flash to 1.8 V), U0R/U0T for flashing. The amp shares the head's 1 A TSR, so the firmware plays at half amplitude.
Trunk GPIO 7, 9, 10, 11, 15, 16 (the old audio pins) are free.

## Build and flash
Run these scripts from `firmware/`. With one board on USB they take it; with several they ask.
| Script | Does |
|---|---|
| `./flash-trunk.sh` | build + flash the trunk (DevKit) over USB |
| `./flash-head.sh` | build + flash the head (ESP32-S3-CAM) over USB |
| `./flash-trunk-wifi.sh` | build the trunk and send it over Wi-Fi (`/api/ota`, after one USB flash) |
| `./monitor.sh` | serial console of a board (Ctrl+C ends it) |
| `./upload-sounds.sh FOLDER` | send sounds to the head (ducky-cam.local); close the camera view first |

Board settings live in `tools/common.sh`: trunk 16 MB flash, 3 MB app (its 9.9 MB FAT partition is unused since the sounds
moved to the head); head 16 MB flash, `cam/partitions.csv` gives 9.9 MB LittleFS for the sounds.

## Wi-Fi
In the serial monitor of the trunk: `wifi SSID PASSWORD`, or `wifi "SSID WITH SPACES" PASSWORD` (it restarts). Without a stored network it opens the access point
`Ducky-Setup` (password `quackquack`, http://192.168.4.1). The head gets the network from the trunk; otherwise
`Ducky-Cam-Setup`. In the home network: http://ducky.local and http://ducky-cam.local.

## Trunk API (http://ducky.local)
| Call | Does |
|---|---|
| `GET /` | page with status and a slider per joint |
| `GET /api/status` | battery, IMU (gyro rad/s, gravity direction), ToF distances (mm, null = no sensor, -1 = nothing in range), joints, sounds, head link |
| `/api/joint?name=left_knee&deg=12.5` | move a joint (clamped to its travel, ramped) |
| `/api/home`, `/api/off` | stand pose (HOME) / all servos limp |
| `/api/trim?name=left_knee&deg=-3`, `/api/save` | servo centre offset; save keeps the trims in flash |
| `/api/sound?name=quack_1` | play a sound (file in the head's flash; the head plays it) |
| `/api/voice?name=happy` | computed voice (cam/voice.h, rendered in the head): happy curious sad sleepy annoyed startled proud ouch play greet chirp coo peck inquire alarm wheee sing snore |
| `/api/voice?say=hallo%20ducky&mood=happy` | duck babble following the phrase; moods neutral question happy sad angry excited; `?seed=N` picks another voice (stored) |
| `/api/groove?on=1` | bob to music while walking (the head's INMP441 beat tracker, cam/beat.h; moves in groove.h); shows bpm and confidence |
| `/api/walk?on=1` / `?on=0` | walk policy on (ramps to HOME first) / off (holds HOME) |
| `/api/cmd?vx=0.2&vy=0&wz=0` | walking command (m/s, rad/s), resend at least every second |
| `/api/dir?name=..&sign=-1`, `/api/imu_map?x=1&y=2&z=3` | servo direction, IMU mounting (kept with `/api/save`) |
| `/api/wifi?ssid=..&pass=..` | store a network and restart |
| `/api/log?since=N`, `/api/console?line=status` | serial monitor over Wi-Fi: printed text since byte N (header `X-Log-Next`), run a console command (Duck Menu: Real duck → Monitor) |
| `POST /api/ota` (multipart `file`) | new firmware over Wi-Fi: servos limp, flash, restart |

Serial console (115200): `status | j NAME DEG | home | off | trim NAME DEG | save | wifi SSID PASS | osc HZ | walk on|off | cmd VX VY WZ | l (list sounds) | p SOUND | v NAME | say MOOD TEXT | vseed N`

Sound files go to the head: `python tools/upload_sounds.py DIR` (default host ducky-cam.local, `POST /api/upload?name=NAME`
with the raw 16-bit mono 22050 Hz body; `/api/delete?name=NAME`; LittleFS on the 16 MB board's 9.9 MB "spiffs" partition from
`cam/partitions.csv`, about 220 s of sound). The trunk lists them in its `/api/status` "sounds". The head's web server runs one request at a time: close any
open `/stream` (camera view) before uploading.


UART link, head -> trunk: `cam ok IP RSSI` (2 s), `det CLASS BEARING SIZE CONF` / `det end MS` (10 Hz),
`music M BEAT BPM CONF LEVEL` (10 Hz), `beak DEG` (while speaking), `sounds a,b,c` (10 s and after a change).
Trunk -> head: `trunk S VOLT` (2 s), `wifi SSID<TAB>PASS`, `voice SEED NAME`, `play NAME`.

Head camera: `/det` on http://ducky-cam.local (JSON), and over the UART to the trunk (`status` shows `camera`): a colour detector on an 80 x 60 frame at 10 Hz, toy (vivid colours) and person (skin tones). Serial on the head: `status`, `det`, `swap` (if colours come out wrong), `v NAME`, `p SOUND`, `l`, `music`.

Voice preview on the PC: `python tools/duck_voice.py preview OUT_DIR` (Python twin of cam/voice.h), `tools/voice_host/` builds host checks of cam/voice.h and cam/beat.h (`g++ -O2 -o X.bin X.cpp`).
(`osc`: PCA9685 oscillator correction, clones often run at 26-27 MHz).

Joint names, channels, travel and HOME angles: `trunk/config.h`, the same as Duck Menu's calibration tab.
