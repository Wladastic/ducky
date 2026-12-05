# Electronics for the new case (measured)

| part | size | mounting | notes |
|---|---|---|---|
| GY-521 MPU-6050 | 21 x 16 mm board | 2 x Ø3 holes on the edge opposite the pins, hole edge 1 mm from the board edges (centres 2.5 mm in) | angled pins, cables 2 cm to the side; pin ends stick out 1 mm on the back (standoffs >= 2 mm); 19.11.: flat in the gap between battery case and the duck's back, in `IMU_TRAY` (+ `IMU_LID`), screwed hard (no foam), edges square to the trunk |
| speaker 40 mm (4 ohm 3 W) | Ø40 flange 3 mm, basket 37 -> 33 over 9 mm, magnet Ø18 x 5, 19 mm deep | own box `speaker_box.py`, 2 x M3 at 49.7 mm into the case back | music, 2nd MAX98357A (right channel, SD via 220k to 3V3) |
| MAX98357A (x3) | to measure | | 1 = head voice (SD to 3V3, left), 2 = back music (right), 3 spare |
| ESP32-S3 DevKit (GERUI, 2x USB-C) | 64 x 28 mm in total (19.11.); pins 6 mm out the back | on a 5 x 7 cm perfboard (confirmed 19.11.) | holes and USB-C edge still to measure |
| PCA9685 (one board, ch 0-14) | 62 x 25 mm, 4 holes 56 x 20 apart (centres 3 mm in from the short edges), header pins 6 mm (19.11.); servo plug height assumed ~14 mm, not measured | | the second board stays spare |
| UBEC 8A (Nuofany) | box 44 x 34 x 5 mm (measured 19.11.), 51 mm long with the voltage-select jumper pins on one end (the listing's 51 x 36 x 8 counts them), adhesive pad on the back, no holes | stuck flat (shelf in the case, or behind the servos) | jumper 6.0 V; switch on a lead (hole in the case), LED visible; both output leads into the PCA V+ terminal |
| 2x Traco TSR 1-2450 | 11.7 x 7.5 x 10.1 mm (SIP-3, standing) | on the perfboard, left of the DevKit | 5.0 V, 1 A each, one for the DevKit (+ amp), one for the head; replaced the MP1584 on 22.11. (it shorted the battery) |
| NP-F550 (measured 19.11.) | 38.6 x 71 x 23.5-24 mm (thicker than the 20.6 datasheet value); terminals on the top end: brass holes 2.5-3 mm right at the two corners (33.4 mm centre to centre, 2.6 mm from the side edges, 2.0 mm from the label side; gauge fitted 20.11.), + at the corner away from the rectangular info contact, - at the corner next to it; 7.35 V as delivered | holder V2.8 (npf_holder_v28.py): sleeve 24.4 deep, loaded from below (body shells hang over the top), label side back; NPF_CONTACT_PLATE with 1.6 mm pin holes at the gauge-confirmed terminals (gauge fitted 20.11.), + on the duck's right | |
| battery divider | 100k / 33k | on the perfboard | to GPIO1 (ADC1) |

Case: replaces ENCLOSURE_FOR_V1 on the back of the BATTERY case, same 3 M3 screws (`electronics_space.py`).

## Plan since 17.11.
One UBEC for all 15 servos on one PCA9685 (like the original board: one 6 A buck for all servos), two TSR 1-2450 for the logic (one per ESP), a 5 A fuse at battery +.

Stack-up against the old envelope (x -59.9..-34.4, i.e. about 23.5 mm inside depth, 56 x 71 mm inside):
- DevKit on headers on the perfboard: ~18-20 mm deep -> fits.
- UBEC 8 mm, TSR 10.1 mm standing, amps, MPU: fit beside or behind it.
- PCA9685 with 15 servo plugs: lying flat ~37 mm deep (pins 11.5 + plug 14 + cable bend) -> does NOT fit;
  on edge it needs its board width (25.4 mm if it is a standard clone) -> about 2-4 mm deeper than the old lid.
Open before drawing: PCA measurements, MAX98357A size and holes, cable openings (servo bundle, battery, neck I2C/UART, speaker, USB-C).
The case back is what he lies on when getting up: a deeper box changes the standup and sit shape (check in the sim before printing).

## Inner space, measured in the model (19.11., rays at several heights; the 16.11. numbers were outer sizes)
- BATTERY case: 39 (y, 37 at the bottom ribs) x 67 (z, -64.2..2.9) x 20 (x, back wall -29.1 to BODY -9.3).
  NP-F 38.6 x 70.8 x 20.6 is 4 mm too tall and 0.6 too deep for it.
- ENCLOSURE_FOR_V1: 55.4 (y) x ~73 (z) x 20 (x, back wall -51.5 to the battery case back -31.1; bosses leave ~16).
- So: the perfboard (50 wide) does not fit the battery case uncut; the PCA with plugs (~22 deep) fits neither box as is.
