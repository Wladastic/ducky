# Ducky – where we are

Updated 19.11. (night). Claude keeps this file current; the Status tab in Duck Menu shows it live.

## Night of 19.11.
- **Print folders:** own `~/local_ai/ducky/hardware/Ducky_V2.<n>/` (V2.0–2.6 from the history). **V2.7 new:** `electronics/NPF_HOLDER` (NP-F550 in front instead of BATTERY) and `electronics/ELECTRONICS_CASE` (rounded case on the back instead of ENCLOSURE_FOR_V1: perfboard cut to 50 x 64 + DevKit, PCA9685, UBEC, IMU, 40 mm speaker behind a grille, "DUCKY" on it). Every version has `CHANGES.md`; the V2.7 README says how to cut the perfboard. The holder's contact window is a draft (depends on the contacts he uses).
- **Back V2.7 in the sim:** the old StandUp got up only 65 % with the deeper case → retrained (1500 it): **97.5 % with the new back, 97.6 % with the old one**; walking unchanged (0–3 % falls). It is the StandUp default now (Duck Menu + firmware).
- **Groove walk (trained, 1500 it):** the head follows Dance moves to a beat (4–5° error) while walking/turning/standing; the body bob was not learned. Falls 0–2 % vs 0–8 % for the old walk, same speeds → **default walk now** (`WALK=turn3` brings the old one back).
- **Voice:** computed on the duck (port of MicroDuck's synth): tags + moods + babble that follows a phrase, beak moves with it. Preview WAVs: `daily/2026-11-19/voice_preview/`, pick a voice in `voice_seeds/` (`vseed N`).
- **Pet mode:** sim (Full simulation → "Pet mode") and firmware brain (`/api/brain?on=1`, Real duck tab "Live on his own"): idle tricks, explore (pet policy), go to a toy/person it sees (camera bearing), play, greet, dance to music, sleep when tired; found toys go onto his map. 120 s in the flat: plays 3x, no falls. The learned pet policy explores like stage 1 but did not learn to approach toys (two runs, one with a camera bug) – the approach is a simple steering rule.
- **Head camera:** colour detector (toy = vivid colours, person = skin) on 80 x 60 at 10 Hz → trunk. Raw pixels into a policy: not on the ESP (rendering cameras in training is too slow, and sim pixels do not look like his flat); detections are what transfers.
- **Trunk firmware:** StandUp on board (gets up after a fall and walks on), INMP441 beat tracker (`groove.h`, ~100 lines: low-band onsets, autocorrelation 70–170 BPM, phase lock; synthetic tests ±0.2 BPM), all compiled, nothing flashed yet.

## In the simulator (Duck Menu → Full simulation)
- **Walk:** groove walk model_10246 since 19.11. (turn3 8747 fine-tuned). Walks 0.15–0.35 m/s, sideways, turns while walking; on the spot only from about 0.8 rad/s (right weaker than left); below 0.12 m/s he does not start, backwards stalls in 31 %.
- **Other skills:** stand up, sit/stand, sneak, dance, roll, ball kick – each its own trained policy.
- **Servo voltage (only simulated, 17.11.):** 6.0 V best; 5.0–5.5 V only slower, not more falls → UBEC jumper 6.0 V.
- **Flat world:** 70 m² apartment, ToF in the face, his map next to the 3D view, click on the floor = he goes there, map remembered across restarts.

## Navigation – NOT trained
- Going somewhere in the flat is a programmed planner (map + shortest path + following), not a learned policy. It only uses the trained walk.
- 18.11.: he stopped at corners and walked along the walls. Cause found: he plans through walls his map does not know yet, walks into them, the sensor sees only a small patch and the next plan goes right next to it again.
  Fixes (18.11.): looks around first in unknown places and after three close stops; keeps away from walls (up to 35 cm), through the middle of doors; turns while walking; sweeps the head while going (maps the walls beside him); a bump detector for low things the face sensor misses (shoes); planning in 30 ms; entrance door closed.
  Test (fresh map, 5 rooms, 120 s each): living room arrived in 54 s; on the way to the study he fell and did not get up next to a wall, so the other rooms failed. Next: the get-up at walls.
- 17.11.: living room door moved away from the TV board (it always blocked the door). Press "Clear map" once, the remembered map still has the old layout.
- No RL training has run in the flat yet.

## Explorer brain (learned, stage 1)
- Small policy above the walk: decides walk/turn/head from the ToF readings. Trains in random rooms (not the flat), on the GPU only.
- Room model now follows the measured walk (dead zones, left/right, lag).
- 18.11. fixed run (noise capped): at the end 1.05 crashes / 48 cells per minute vs the rule's 1.01 / 37 – as many bumps, 30 % more area explored (claude-lab/xgoduck-explorer/runs/2026-11-18_01-55-32/explorer_1500.pt). Next: try it in the flat in Duck Menu.

## Hardware
- Here: ESP32-S3 DevKit, MAX98357A ×3, 40 mm speaker, MPU-6050, 16 MF90 (10 blue + 6 new smoky ones, servo 5 turned several times → check at 5–6 V), 2× PCA9685, 3× INMP441, VL53L0X ×3, perfboards 5×7 (fits the back), headers, screw terminals.
- MF90 cable leaves at the shaft end. The printed frames (18 h) are the far-end variant: keep them, notch the 12 open frames at the shaft-end wall. 18.11.: new FRAME_ANKLE (2x) and FRAME_NECK (1x) with a 5 mm slot through the shaft-end wall, open at the top (one tab screw at the far end); room outside checked (>= 4 mm over the joint travel). Picture: daily/2026-11-18/frames/new_closed_frames.png
- Arriving 20.11.: NP-F550, MP1584EN ×5, UBEC 8A (jumper 6.0 V), ESP32-S3-CAM, VL53L0X, 20 mm speakers.
- Battery place (sim, trained walk, sim/battery_check.py, logs daily/2026-11-19): the trunk's 250 g most likely already hold the original 18650 pack (~95 g, in the case). NP-F (110 g) swapped in, in the case or one case further back: both like the trained duck (falls 0–5 %, tracking within noise). Free choice; weigh battery and duck to confirm.
- StandUp beside walls (19.11., trained on request, 1500 it, 47 min): 99.1 % up after 8 s in walls/corners/furniture (flat one 96.2 %, sim/standup_walls_check.py) -> Duck Menu's default StandUp now. nav_test: 4 of 5 rooms, no falls; study failed on 'wall ahead, looking around' (navigation, open).
- NP-F holder: next (battery case is ~4 mm too short; MicroDuck's power_support as a template).
- Print sets are in git: xgoduck_hardware, local branch `mf90` (never pushed).

## Firmware (18.11. night, ~/local_ai/ducky/firmware, compiled, not flashed yet)
- Trunk DevKit: 15 servos over the PCA9685 (limp until moved, ramped, trims saved), MPU-6050, battery voltage, sounds from the 9.9 MB flash partition (upload over Wi-Fi: tools/upload_sounds.py), Wi-Fi with http://ducky.local (page with sliders + JSON API), access point "Ducky-Setup" / quackquack without a network.
- Head S3-CAM: camera stream http://ducky-cam.local (VGA MJPEG), gets the Wi-Fi from the trunk over UART (trunk 41/42 crossed).
- Walk policy runs on the trunk at 50 Hz (int8, self-test at boot): /api/walk?on=1, steer with /api/cmd. Before the first walk: trims, servo directions, IMU mounting (firmware/README.md).
- Duck Menu: calibration tab "Real duck (Wi-Fi)" (sliders move the real servos); tab "Real duck": status, Walk / Stand / Limp, W A S D Q E, sounds, head camera.
- Next: stand-up and the other skills on the trunk, VL53L0X, microphone.

## Open – waiting for a decision
- Measurements for the electronics case: perfboard (size, holes), how it sits in the back, PCA9685 (size, holes, height with headers, V+ side), MAX98357A.
- Mic test (`mic_test`): flash and try when the mics have pins.

## Next on Claude's side
- Electronics case as soon as the measurements are in.
- Slot for the new MF90 cable in the frame STLs (only for reprints, current prints stay).

## Real plans (not on hold)
- Lively motion while singing/talking, his own mind on the map (curious, re-checks old spots), scooting into the dock, boombox, zoomies with hardbass after charging.
