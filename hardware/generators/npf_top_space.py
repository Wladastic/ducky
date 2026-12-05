"""25.11.: room above the NP-F550 for contacts at the top (pins on top, not in the bottom plate).
Prints, per 2 mm x strip over the battery (|y| <= 21), the lowest point of any other part above the battery top."""
import numpy as np
import build_mf90 as b
from build_mf90 import box
from electronics_space_part import part
from electronics_space import scene
import npf_holder_v28 as h

top = h.BAT_Z0 + h.NPF[2]
names = [n for n in scene.graph.nodes_geometry if n not in ("BATTERY", "ENCLOSURE_FOR_V1") and not n.startswith("sim_")]
mans = []
for n in names:
    try: mans.append((n, b.to_manifold(part(n))))
    except Exception: pass
print(f"battery top z {top:.1f}, x {h.BACK_IN + 0.2:.1f}..{h.BACK_IN + 0.2 + h.NPF[0]:.1f}, terminals x {h.TERM_X:.1f}")
for x0 in np.arange(h.BACK_OUT - 2, h.BODY_FACE + 0.1, 2.0):
    lows = []
    for n, m in mans:
        for zs in np.arange(top, top + 20, 0.25):
            if (m ^ box((x0, x0 + 2), (-21, 21), (zs, zs + 0.25))).volume() > 1e-3:
                lows.append((zs, n)); break
    lows.sort()
    print(f"x {x0:6.1f}..{x0 + 2:6.1f}: " + (", ".join(f"{n} at +{z - top:.2f}" for z, n in lows[:3]) or "free 20 mm"))
