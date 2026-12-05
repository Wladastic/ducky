"""Everything near each joint axis (r < 11 mm), ordered along the axis; t=0 is the joint origin, +t into the servo."""
import numpy as np
from assembly import link_transforms, shells, servo_frame, obstacles_along_axis

T, joints = link_transforms()
S = shells(T)
for name in joints:
    parent, child, _ = joints[name]
    origin, axis, servo = servo_frame(T, S, joints, name)
    hits = obstacles_along_axis(S, origin, axis, servo, radius=11.0, t_lo=-20.0, t_hi=45.0)
    side = lambda s: "P" if s["link"] == parent else ("C" if s["link"] == child else "-")
    print(f"{name}  servo in {'parent' if servo['link']==parent else 'child'} ({servo['link']})")
    for lo, hi, s in hits:
        print(f"   {side(s)} {s['link']:15s}#{s['idx']:<2d} {s['kind']:7s} t {lo:6.1f}..{hi:6.1f}  ext {np.round(np.sort(s['mesh'].extents)[::-1],1)}")
