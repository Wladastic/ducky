# Ducky_V2.13 (25.11.2026 21:12)

Battery contacts at the top: NP-F goes in terminals up, pins in a top plate behind the shells, plain bottom lid with springs; + now on the duck's left

Against Ducky_V2.12. Print only these; everything else is the same as before.

**New:**
- `electronics/1x_NPF_BOTTOM_LID.stl`
- `electronics/1x_NPF_TOP_COVER.stl`
- `electronics/1x_NPF_TOP_PLATE.stl`

**Changed:**
- `electronics/1x_NPF_HOLDER.stl`

**Removed (no longer needed):**
- `electronics/1x_NPF_CONTACT_COVER.stl`
- `electronics/1x_NPF_CONTACT_PLATE.stl`

**Polarity is the other way round now: + on the duck's LEFT, − on its right** (the battery goes in turned over, terminals up). Marked on the top plate, on top and underneath. Check with the multimeter before the first power-up.

- Battery: slides in from below, **terminals up**, label side to the back, then screw on `NPF_BOTTOM_LID` (its two tongues press the battery up against the pins).
- Pins: solid copper ~1.5 mm through the 2 holes of `NPF_TOP_PLATE`, 2-3 mm out underneath (try with the battery), soldered in the pockets on top; leads in the grooves straight back, `NPF_TOP_COVER` over it, 2 M2x10 countersunk through cover and plate into the holder.
- Electronics case (unchanged, V2.10): drill **two 4 mm holes in its front plate**, 16.7 mm left and right of the middle, centre 3.9 mm under the top outer edge. The leads go from the plate straight through them and run down between front plate and perfboard.
- Print: holder upright (open bottom on the bed, the new top blocks have 45° underneath), plate, cover and lid flat.
