# Ducky – status

**Last update: 2026-12-01 · Experimental, does not walk yet.**

## Works
- All parts printed and assembled (print set `hardware/Ducky_V2.<n>/`, newest = current).
- Trunk perfboard soldered and working (wiring plan in `hardware/wiring/`), both boards flashed.
- Duck Menu talks to the real duck: status, battery, servo calibration.
- Walk policy for the MF90 servos trained and walking in simulation.

## Open problems
- **Power:** the 2S pack sags under the load of 15 servos and the battery guard puts the duck to sleep. Being measured.
- **Servos / PWM board:** two MF90 started spinning like motors (neck, left leg) after the battery ran low. Cause not
  found yet: undervoltage, a damaged servo, or the PWM board (PCA9685). Whether that board is good enough is not
  confirmed yet; the electronics may still change.
- **Neck:** the head pitch part (`HEAD_PIT`) and the neck output disc break under the head's weight. Redesign pending.
- **Left hip:** hip roll output broke; reworked in V2.16, reprint pending.
- **Head:** distance sensor (ToF) not connected yet; the head leads through the neck need softer wire.

Details and build log: [`hardware/OPEN_POINTS.md`](hardware/OPEN_POINTS.md).
