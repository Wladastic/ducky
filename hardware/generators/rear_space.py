"""What sits behind each HD-1910 along its axis, and how far the MF90 stack would reach."""
import numpy as np
from assembly import link_transforms, shells, servo_frame, obstacles_along_axis

T, joints = link_transforms()
S = shells(T)
for name in joints:
    origin, axis, servo = servo_frame(T, S, joints, name)
    hits = obstacles_along_axis(S, origin, axis, servo, radius=11.0, t_lo=20.0, t_hi=50.0)
    desc = "; ".join(f"{h[2]['link']}#{h[2]['idx']} {h[2]['kind']} t={h[0]:.1f}..{h[1]:.1f} ext={np.round(np.sort(h[2]['mesh'].extents)[::-1],1)}"
                     for h in hits[:3])
    print(f"{name:21s} {desc}")
