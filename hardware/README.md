# Ducky – print files

Ducky is an XgoDuck build (based on Luwu Dynamics' XgoDuck V5 audio/video) with 15 Miuzei MF90 PWM servos,
an ESP32-S3 DevKit in the trunk and an ESP32-S3-CAM in the head. The original V5 files stay in
`xgoduck_hardware`; everything here is Ducky's own.

**Print from the newest folder.** Each `Ducky_V2.<n>/` is the whole duck. `CHANGES.md` inside says which files are
new against the version before, and the file dates show it too (unchanged parts keep their old date).
Sub-folders: `alt_cable_far_end/` (only for an MF90 whose lead leaves at the far end), `electronics/` (cases and
holders for the electronics), `optional/` (roller skates, backpack).

| version | date | what changed |
|---|---|---|
| [Ducky_V2.19](Ducky_V2.19/) | 22.12.2026 00:45 | Sliding battery lid: NPF_LID_RAIL screws onto the two old lid holes (M2x8 countersunk, from below through the bores in the rails), NPF_LID_SLIDE slides in from the front on 45 deg dovetail rails and clicks in; both print without supports; replaces NPF_BOTTOM_LID |
| [Ducky_V2.18](Ducky_V2.18/) | 21.12.2026 21:17 | Output discs for hard TPU: shaft bore 4.50 mm (4.55 fit best in tests); print these or the PLA ones |
| [Ducky_V2.17](Ducky_V2.17/) | 12.12.2026 15:29 | Output discs: thicker hub (Ø10 instead of Ø8) with a 1.5 mm fillet into the disc |
| [Ducky_V2.16](Ducky_V2.16/) | 30.11.2026 10:51 | Hip roll outputs: centre hole for the second disc too |
| [Ducky_V2.15](Ducky_V2.15/) | 30.11.2026 10:15 | Hip roll outputs with a centre hole for the servo screw |
| [Ducky_V2.14](Ducky_V2.14/) | 25.11.2026 21:24 | Battery holder for the 21 mm ENEGON pack: front wall keeps the label side on the back wall; springs reach 70-71 mm long packs |
| [Ducky_V2.13](Ducky_V2.13/) | 25.11.2026 21:12 | Battery contacts at the top: NP-F goes in terminals up, pins in a top plate behind the shells, plain bottom lid with springs; + now on the duck's left |
| [Ducky_V2.12](Ducky_V2.12/) | 22.11.2026 13:53 | Camera seat 7 mm further back: the OV3660 flex only reaches ~5 mm out of the connector |
| [Ducky_V2.11](Ducky_V2.11/) | 22.11.2026 02:18 | Camera: FACE_CAMERA with a real pupil for the OV3660 (Luwu's was a dummy) |
| [Ducky_V2.10](Ducky_V2.10/) | 21.11.2026 23:38 | Electronics case V2.10: open tray + lid on the NP-F holder; perfboard v3 across, PCA flat under it, UBEC on the lid |
| [Ducky_V2.9](Ducky_V2.9/) | 21.11.2026 01:08 | NP-F contact plate gets a cover underneath (solder joints and leads were bare); both with 2 M2x10 |
| [Ducky_V2.8](Ducky_V2.8/) | 20.11.2026 09:40 | NP-F holder loads from below; contact plate with the terminal positions from the gauge; electronics case left out (does not fit, new one follows) |
| [Ducky_V2.7](Ducky_V2.7/) | 19.11.2026 02:02 | Battery to the front: NPF_HOLDER for the NP-F550; ELECTRONICS_CASE on the back for all boards, speaker and UBEC |
| [Ducky_V2.6](Ducky_V2.6/) | 18.11.2026 23:04 | Ankle disc with a recess for the servo screw head |
| [Ducky_V2.5](Ducky_V2.5/) | 18.11.2026 20:01 | Ankle B: ANKLE_SHANK (shank + frame in one), ANKLE_DISC from outside, 5 mm narrower feet |
| [Ducky_V2.4](Ducky_V2.4/) | 18.11.2026 15:33 | IMU tray and lid for the GY-521 |
| [Ducky_V2.3](Ducky_V2.3/) | 18.11.2026 10:45 | Discs: wider shaft bore (4.95 mm) and a recess for the servo screw head |
| [Ducky_V2.2](Ducky_V2.2/) | 18.11.2026 01:20 | Output discs 2 mm higher with a longer hub (they rubbed on the frames); originals for ankles and neck |
| [Ducky_V2.1](Ducky_V2.1/) | 18.11.2026 01:08 | Ankle and neck frames with a slot through the shaft-end wall for the stiff MF90 lead |
| [Ducky_V2.0](Ducky_V2.0/) | 17.11.2026 21:54 | First MF90 set: frames, output discs, MF90 versions of shells, thighs, feet, hips and head parts |
