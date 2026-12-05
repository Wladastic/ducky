# Ducky – open points (as of 25.11.2026)

## To measure
- [x] Servo plug height on the PCA: 17 mm as assumed (22.11.).
- [ ] OV3660 camera block: side length (FACE_CAMERA assumes 8.5 mm; the tube behind is 12.3 inside).
- [ ] Toggle switches (arrived 24.11.: SPST prewired mini, 6A/125VAC, 6 mm mounting hole, 13 x 7 x 32 mm overall; fit the 6.2 mm holes in the right wall): lower hole main switch, upper hole UBEC (its slide switch is not used). Measure the body depth below the thread (clearance to perfboard/PCA) and the lead gauge: main switch needs >= 20 AWG (~0.5 mm²), otherwise solder thicker wire on.
- [x] ENEGON NP-F550 pair (24.11.): 7.38 and 7.36 V, 21 x 38 x 70 mm, sockets where the old pack had them (25.11.). Still open: contact socket depth (pin length: try with the pack) and both TSR 1-2450 (pin 1 +Vin, 2 GND, 3 +5V; 5.0 V without load from the pack, mind polarity; which wide face the pins sit closer to).

## Build steps (order matters)
- [ ] 22.11.: NP-F damaged with the MP1584 on it; the + terminal got hot where the wire lay on it, so a high current flowed through the load: the MP1584 is the likely cause (no short on the ohmmeter, but a broken chip can conduct only under voltage). The pack had also cut out before. The MP1584 is dropped (Amazon reviews: several went up in smoke); replacement: 2x Traco TSR 1-2450 (5 V 1 A, input 6.5-36 V, short-circuit proof, SIP-3 Vin/GND/Vout, 11.5 x 10 x 7.5 mm), one per ESP, standing on the perfboard left of the DevKit (wiring plan v4: DevKit's R3-R5, head's K2-I2, pin 1 = +Vin at the "1"), behind a 5 A blade fuse at battery + (inline holder). Check 5.0 V without load and which wide face the pins sit closer to when they arrive. Contact pins: thicker than that inner hole (e.g. 1.5 mm copper core) and ending ~1 mm above its step -> measure the socket depth; maybe a pin stop in the contact plate. Replacement ordered 22.11.: ENEGON NP-F550 2-pack (2900 mAh, 7.4 V, 21.5 Wh) + dual USB charger; measure its voltage (7-8.4 V) and thickness (<= 24 mm) before it goes in.
- [ ] Perfboard: cut through the holes of row X (W stays), mark the 2 standoffs at that end in the case, drill 2 mm.
- [ ] Socket strips: 22 contacts per side, pull the 23rd and cut through the empty slot.
- [ ] On the perfboard **before** the socket strips: GY-521 (row C, columns 9–16) and the two TSR 1-2450 (R3-R5 and K2-I2, separate 5 V: DevKit / head lead at G2 (5V) / G1 (GND), which in the head also feeds the amp) with their traces.
- 28.11. soldered: GY-521, both TSR 1-2450, the three I2C sockets (C2-F4: PCA, ToF, spare), GND rail along column 1 (bare wire). TSR pins sit closer to the label face (29.11.). 29.11.: the label dot (pin 1, +Vin) sits left seen from the label, so both TSR were in the wrong way round; both turned (traces stay): dot leg in R3 / K2, DevKit's label towards row V, head's label towards the DevKit. Check the battery plug at O2/O3 clears the DevKit TSR body (~2 mm). 29.11. evening: all traces, head leads (4) and battery leads soldered, both TSR tested without load (5 V, stay cold). Still open: switch in BAT+, 100k/33k (wire bridge at L6-M6 until then). Still open: the other traces (bare wire along the holes), battery plug O3 (+) / O2 (GND).
- [x] Resistors (29.11.): 2 x 47k in series at L5–M5 (94k), 2 x 10k in series at L6–M6 (20k); firmware BATTERY_DIVIDER 5.7.
- [ ] Case: screw it to the holder first (M3 heads inside), then the PCA (M2.5, from above), then the perfboard.
- [ ] UBEC on the inside of the lid (pad); its switch: the toggle in the upper hole.
- [ ] Battery holder V2.13/2.14 (25.11.: pins on top, not in the lid; V2.14: front wall for the 21 mm ENEGON pack, its sockets sit where the old pack's did): print NPF_HOLDER, NPF_TOP_PLATE, NPF_TOP_COVER, NPF_BOTTOM_LID; battery in from below, terminals up; **+ on the duck's LEFT now**. Pins: copper (pin header pins or a mains core), not the garden wire, through the top plate. Drill 2 x 4 mm into the case front plate for the leads (16.7 mm left/right of the middle, 3.9 mm under the top edge) – or reprint the case with the holes if it is not printed yet (ask). Check the springs' push with the battery in.
- [ ] 5 A fuse: optional (28.11.: the old pack was faulty itself; the ENEGON packs have their own protection). If added: inline blade fuse holder at battery +, before the switch. Without it: check BAT+ to GND for continuity before every first power-up.
- [ ] Wire: tinned, insulated 22 AWG (~0.33 mm²) arrived 25.11. Signals and 5 V leads single; battery -> fuse -> main switch -> UBEC/TSR feed with two cores in parallel (~0.65 mm²).
- [x] Head board schematic (ESP32CAM_V1.1, 303ESPCAM01; 25.11.): IO2/14/21/46 go only to the headers; white LED on IO1 (SS8550), TF slot on IO38-40, flash W25Q128 = 16 MB (cam/partitions.csv: 9.9 MB for sounds). No pin check needed.
- [ ] Head audio (wiring plan v5, section "Head board"): amp + mic on the ESP32-S3-CAM, shared clock: IO14 BCLK/SCK, IO21 LRC/WS, IO46 amp DIN, IO2 mic SD; amp VIN/GND branch off at the head's 5V/GND pins, mic on 3V3/GND, L/R to GND. IO0/IO45 stay free. Then flash both boards (trunk + cam firmware of 25.11.) and upload the sounds to the head (`tools/upload_sounds.py`, host ducky-cam.local).
- [ ] Servo leads out through the floor windows; head leads with extension cables through the body to the neck.
- [ ] Head: camera into the new FACE_CAMERA from behind, board across behind the plate on thin double-sided tape (SD slot cover) + a dot of hot glue at the LED end.
- [ ] Thigh shells: double-sided tape for now (no fastening in the part).
- [ ] After mounting: IMU axes via `/api/imu_map`.

- [ ] FACE_CAMERA V2.12: print after the screw clamp, check the camera reaches the square seat; the tube may get shorter.

## Next design version (V2.12, when needed)
- Clip hooks on the back of FACE_CAMERA for the head board (instead of tape).
- Cable channel at the top of the case, if the head leads do not fit through the body.
- Thigh shells: screw holes, if the tape does not hold.
- Neck disc: waiting for where it breaks.

## Later / waiting for a yes
- First real walk, then calibration from logged IMU + actions (firmware logger offered, not built).
- Robust retraining on the weighed model: after the first real walk.
- ToF edge/obstacle layer in the sim (phase 2).
- State net beside the walk (one small supervised net, IMU history + actions + command -> ok / blocked / stuck leaning / about to fall): replaces the fixed 50 deg fall rule in the firmware, and stops or turns when blocked. Labels from the sim (walk policy against props + shoves). After the objects StandUp; needs his go. In the sim he walks into a wall and keeps pushing (props_sim_check.py, 22.11.); leaning at 30-40 deg never starts the StandUp (sim 40, firmware 50 deg).
- StandUp with objects (props.py): built 22.11., not trained; continue from the _init checkpoint later.
- Workshop inventory system; LLM Menu icon (Ombro silhouette).
