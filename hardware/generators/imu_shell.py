"""Shell for the GY-521 (MPU-6050), screwed flat against the duck's back behind the battery case (19.11.).
Board 21 x 16 mm, two Ø3 holes on the edge opposite the angled pins, centres 2.5 mm in (the measurements,
ELECTRONICS_PARTS.md); pin ends stick out 1 mm on the back.

Tray: floor under the board (covers the solder joints), board on 2 mm pads/rails, walls on three sides, the pin side
open for the angled header and the cables. Lid (optional): covers the chip half, held by the same two screws
(lid -> boss -> board -> pad -> floor -> duck's back). Board coordinates: x along the 21 mm edge, y = 0 at the
hole edge, z = 0 floor bottom."""
from build_mf90 import HERE, box, cyl, to_trimesh, check

BOARD = (21.0, 16.0)
HOLES = ((2.5, 2.5), (18.5, 2.5))
FIT = 0.3            # per side around the board
WALL, FLOOR = 1.2, 1.0
STANDOFF = 2.0       # pins stick out 1 mm on the back
BOARD_T = 1.6
OVER = 1.5           # wall above the board top (parts on the front are about 1.1 mm high)
SCREW = 3.2          # M2.5 or M3 through
PAD_D = 5.5
PIN_FREE_Y = 12.0    # no support under the pin row (y 13-16)
LID_T, LID_Y = 1.0, 11.5  # the lid ends before the header body (2.5 mm high at the pin edge)

z_board = FLOOR + STANDOFF
z_top = z_board + BOARD_T + OVER
x0, x1 = -FIT - WALL, BOARD[0] + FIT + WALL
y0, y1 = -FIT - WALL, BOARD[1] + FIT


def tray():
    t = box((x0, x1), (y0, y1), (0, z_top))
    t -= box((-FIT, BOARD[0] + FIT), (-FIT, y1 + 1), (FLOOR, z_top + 1))
    for x, y in HOLES:
        t += cyl(PAD_D, FLOOR - 0.01, z_board, x, y, 48)
    for xa, xb in ((-FIT, 1.5), (BOARD[0] - 1.5, BOARD[0] + FIT)):
        t += box((xa, xb), (-FIT, PIN_FREE_Y), (FLOOR - 0.01, z_board))
    for x, y in HOLES:
        t -= cyl(SCREW, -1, z_top + 1, x, y, 32)
    return t


def lid():
    l = box((x0, x1), (y0, LID_Y), (z_top, z_top + LID_T))
    for x, y in HOLES:
        l += cyl(PAD_D, z_board + BOARD_T, z_top + 0.01, x, y, 48)
        l -= cyl(SCREW, z_board, z_top + LID_T + 1, x, y, 32)
    return l.translate([0, 0, -(z_top + LID_T)]).mirror([0, 0, 1])  # plate down for printing


if __name__ == "__main__":
    for name, man in (("imu_tray", tray()), ("imu_lid", lid())):
        m = to_trimesh(man)
        m.export(HERE / "stl" / f"{name}.stl")
        print(check(name, m))
    print(f"tray {z_top:.1f} mm high, with lid {z_top + LID_T:.1f} mm; screw = that + back wall (+ nut)")
