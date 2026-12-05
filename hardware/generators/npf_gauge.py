"""NPF_GAUGE: flat test plate for the NP-F550 terminal holes, before the V2.8 holder gets its plug-in pins.
Plate = the battery's end face (38.6 x 24.0), 1.6 mm thick. Hold it on the terminal end, edges flush, label side
(CAUTION sticker, rails) against the plate's notched edge. Both brass holes should show through the 3.0 mm holes.
Hole positions are measured on a straight-on photo of the end face (20.11., scale: the 38.6 mm width): centres EDGE_X from the side edges, EDGE_Y from the label side.
  .venv/bin/python npf_gauge.py   (writes stl/ducky_npf_gauge.stl)"""
import trimesh
from manifold3d import Manifold

W, D, T = 38.6, 24.0, 1.6     # width (x), thickness (y, label side at y=0), plate
EDGE_X, EDGE_Y, HOLE = 2.6, 2.0, 3.0  # from the straight-on photo of the end face (20.11.): 33.4 mm centre to centre


def cyl(d, x, y, h):
    return Manifold.cylinder(h, d / 2, d / 2, 48).translate((x, y, -0.5))


plate = Manifold.cube((W, D, T))
for x in (EDGE_X, W - EDGE_X):
    plate -= cyl(HOLE, x, EDGE_Y, T + 1)
plate -= Manifold.cube((6, 1.2, T + 1)).translate((W / 2 - 3, -0.6, -0.5))   # notch: label side
# "+" at the plus hole (left when the label side faces you and the holes are up), engraved 0.6 deep
for sx, sy in ((4.0, 0.8), (0.8, 4.0)):
    plate -= Manifold.cube((sx, sy, 1.0)).translate((EDGE_X + 5.5 - sx / 2, EDGE_Y + 4.5 - sy / 2, T - 0.6))
m = plate.to_mesh()
trimesh.Trimesh(m.vert_properties[:, :3], m.tri_verts).export("stl/ducky_npf_gauge.stl")
print("stl/ducky_npf_gauge.stl", plate.volume(), "mm3")
