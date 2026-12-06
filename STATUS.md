# Ducky – status

**Last update: 2026-12-06 · Experimental, does not walk yet.**

## Works
- All parts printed and assembled (print set `hardware/Ducky_V2.<n>/`, newest = current).
- Broken neck and left hip parts repaired.
- Trunk perfboard soldered and working (wiring plan in `hardware/wiring/`), both boards flashed.
- Duck Menu talks to the real duck: status, battery, servo calibration.
- Walk policy for the MF90 servos trained and walking in simulation.

## Open problems
- **Power:** the 2S pack sags under the load of 15 servos and the battery guard puts the duck to sleep. Being measured.
- **Servos / PWM board:** two MF90 started spinning like motors (neck, left leg). Cause: the battery was empty
  and loose plug connections dropped the supply voltage; the connections are soldered now. Whether the PWM board (PCA9685) is good enough for 15 servos is not
  confirmed yet; the electronics may still change.
- **Neck:** the head pitch part (`HEAD_PIT`) and the neck output disc broke and are repaired. A stronger version of
  both is being designed, because they carry the whole weight of the head.
- **STL files:** not final yet. Some parts are still too weak or need fitting; each new print set
  (`Ducky_V2.<n>/CHANGES.md`) lists what changed.
- **Head:** distance sensor (ToF) not connected yet; the head leads through the neck need softer wire.

Details and build log: [`hardware/OPEN_POINTS.md`](hardware/OPEN_POINTS.md).
