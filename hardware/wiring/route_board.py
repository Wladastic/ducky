"""Perfboard plan for the trunk (5x7 cm cut to 18 x 22 holes): DevKit on the right (left header column H, right header
column R), parts on the left. Every connection is a solder trace hole to hole (4-neighbour), no two nets share a hole;
what cannot be routed that way becomes an insulated jumper wire. Writes route.json for ducky_wiring.html.
  python route_board.py            # build the plan with the chosen converter places (TSR below)
  python route_board.py --search   # try every place for the two converters left of the DevKit, print the best
Hole names here are column letter + row number (I21); ducky_wiring.html shows them the other way round, row letter + column number
(I21 -> U9)."""
import heapq
import itertools
import json
import sys

from pathlib import Path

COLS = "ABCDEFGHIJKLMNOPQR"
NC, NR = 18, 22
LEFT = ["3V3", "3V3", "RST", "IO4", "IO5", "IO6", "IO7", "IO15", "IO16", "IO17", "IO18", "IO8", "IO3", "IO46", "IO9",
        "IO10", "IO11", "IO12", "IO13", "IO14", "5V", "GND"]
RIGHT = ["GND", "TX", "RX", "IO1", "IO2", "IO42", "IO41", "IO40", "IO39", "IO38", "IO37", "IO36", "IO35", "IO0", "IO45",
         "IO48", "IO47", "IO21", "IO20", "IO19", "GND", "GND"]
# v5 (25.11.): mic (INMP441) and amp (MAX98357A) sit in the head and hang on the head board (firmware/cam/audio.h),
# so their plugs and the DevKit's GPIO 7, 9, 10, 11, 15, 16 are off this board.
GPIO_NET = {"IO5": "SDA", "IO6": "SCL", "IO17": "TX", "IO18": "RX", "IO8": "BAT_TAP", "3V3": "3V3", "5V": "5V", "GND": "GND"}
ORDER = ["SDA", "SCL", "TX", "RX", "BAT_TAP", "BAT_P", "5V_HEAD", "5V", "3V3", "GND"]

# v4 (22.11.): the MP1584 is gone. Two Traco TSR 1-2450 (5 V, 1 A, SIP-3, pin 1 +Vin, 2 GND, 3 +Vout; datasheet in
# daily/2026-11-22/tsr/) stand upright left of the DevKit: one for the DevKit, one for the head board (and, since v5, the amp in the head).
# Body 11.7 along the pins, 7.5 across, 10.1 high; the pin row sits 2.0 mm from one wide face and 5.5 mm from the other.
# Both are fed from the battery lead after the switch (BAT+ / GND plug), which also feeds the sense divider.
TSR_ALONG, TSR_NEAR, TSR_FAR = 11.7 / 2 / 2.54, 2.0 / 2.54, 5.5 / 2.54  # in hole pitches
# (pin-1 hole, direction of pins 1->3 as (dc, dr), direction of the far face as (dc, dr))
# the best place from --search (no jumpers, fewest trace holes under a converter): the DevKit's in row 18 (C-E), far face
# towards row 22; the head's in column B (rows 11 up to 9), far face towards the board edge (its body ends ~0.4 mm inside)
# 29.11. (parts in hand): the pins sit 2.0 mm from the LABEL face, and with pin 1 in the gold hole the head's body
# leans towards the DevKit, not the board edge (it covered the old head plug at C9/D9). Both converters are soldered
# as below: the DevKit's label faces row 1 (board row A), the head's label faces column A (board column 1).
TSR = {"tsr_dev": ("C18", (1, 0), (0, 1)), "tsr_head": ("B11", (0, -1), (1, 0))}
# 29.11.: the dot (pin 1) sits left seen from the label, so to keep the soldered traces both converters are turned
# round: pin 1 stays in C18 / B11, the bodies now lean the other way (DevKit's towards row 1, head's over the board
# edge). Routing above is unchanged (traces on the back may run under a body); only the drawn bodies move.
BODY_FAR = {"tsr_dev": (0, -1), "tsr_head": (-1, 0)}
# the head's power lead (5V, GND), clear of the head converter's body; the GND rail in column A (board column 1) stays whole
HEAD_PLUG = {"B7": "5V_HEAD", "A7": "GND"}


def hole(c, r):
    return f"{COLS[c]}{r}"


def cr(h):
    return COLS.index(h[0]), int(h[1:])


def tsr_geometry(pin1, d, far):
    c, r = cr(pin1)
    holes = [hole(c + d[0] * k, r + d[1] * k) for k in range(3)]
    cc, rc = c + d[0], r + d[1]  # middle pin
    along = (cc - TSR_ALONG, cc + TSR_ALONG) if d[0] else (rc - TSR_ALONG, rc + TSR_ALONG)
    lo, hi = (-TSR_NEAR, TSR_FAR) if (far[0] + far[1]) > 0 else (-TSR_FAR, TSR_NEAR)
    if d[0]:  # pins along a row: the body spans columns along, rows across
        box = (along[0], along[1], rc + lo, rc + hi)
    else:
        box = (cc + lo, cc + hi, along[0], along[1])
    return holes, box  # box: column from-to, row from-to (hole indices, A = 0, row 1 = 1)


def base_pins():
    pins = {}  # hole -> (net or None, label, part)
    for r, n in enumerate(LEFT, 1):
        pins[f"H{r}"] = (GPIO_NET.get(n), n, "devkit")
    for r, n in enumerate(RIGHT, 1):
        pins[f"R{r}"] = (GPIO_NET.get(n), n, "devkit")

    def part(name, spec):
        for h, net, label in spec:
            pins[h] = (net, label, name)

    for c, dev in zip("BCD", ("PCA", "ToF", "spare")):  # side by side (27.11.: the old IMU plug gap in C is closed)
        part(f"i2c_{dev}", [(f"{c}3", "3V3", "3V3"), (f"{c}4", "GND", "GND"), (f"{c}5", "SDA", "SDA"), (f"{c}6", "SCL", "SCL")])
    part("head", [("F10", "TX", "TX"), ("F11", "RX", "RX")])
    part("r100k", [("E12", "BAT_TAP", "100k"), ("E13", "BAT_P", "100k")])  # D12 is under the head converter since 29.11.
    part("r33k", [("F12", "BAT_TAP", "33k"), ("F13", "GND", "33k")])
    part("bat", [("C15", "BAT_P", "BAT+"), ("B15", "GND", "GND")])  # board O3 (+), O2 (GND), 28.11.
    # GY-521 under the DevKit (v3, 21.11.): pin row along row 3, columns I-P. AD0 open = 0x68.
    part("imu", [("I3", None, "INT"), ("J3", None, "AD0"), ("K3", None, "XCL"), ("L3", None, "XDA"),
                 ("M3", "SDA", "SDA"), ("N3", "SCL", "SCL"), ("O3", "GND", "GND"), ("P3", "3V3", "VCC")])
    return pins


def run(*corners):
    """Straight runs between the given corner holes, as one trace."""
    path = [corners[0]]
    for a, b in zip(corners, corners[1:]):
        ca, ra, cb, rb = COLS.index(a[0]), int(a[1:]), COLS.index(b[0]), int(b[1:])
        while (ca, ra) != (cb, rb):
            ca += (cb > ca) - (cb < ca) if ca != cb else 0
            ra += (rb > ra) - (rb < ra) if ca == cb else 0
            path.append(f"{COLS[ca]}{ra}")
    return path


# the IMU under the DevKit, laid by hand: SDA along row 5 and up column M, SCL along row 6 and up column N, VCC along
# row 1 and down column P (row 2 stays empty above the pins), GND down column O to the DevKit's GND at R22
FIXED = {"BAT_P": run("B11", "C11", "C13", "E13"),  # under the head converter, so GND keeps column A
         "SDA": run("H5", "M5", "M3"), "SCL": run("H6", "N6", "N3"),
         "GND": run("R22", "O22", "O3"), "3V3": run("H1", "P1", "P3")}


def inside(h, box, m=0.0):
    c, r = cr(h)
    return box[0] - m < c < box[1] + m and box[2] - m < r < box[3] + m


def nb(h):
    c, r = cr(h)
    for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        if 0 <= c + dc < NC and 1 <= r + dr <= NR:
            yield hole(c + dc, r + dr)


def route(tsr):
    """Place the converters, route every net. Returns (pins, traces, jumpers, bodies) or None if a body sits on a
    pin, on the socket strip, off the board or on the other body."""
    pins = base_pins()
    bodies = {}
    for name, (pin1, d, far) in tsr.items():
        holes, box = tsr_geometry(pin1, d, far)
        if any(not (0 <= cr(h)[0] < NC and 1 <= cr(h)[1] <= NR) for h in holes):
            return None
        # board edge; H's socket strip from 6.5; past row 20.4 the body meets the two toggle switches in the right wall
        if box[0] < -1.2 or box[1] > 6.45 or box[2] < 0.2 or box[3] > 20.4:
            return None
        for h, net, label in zip(holes, ("BAT_P", "GND", "5V_HEAD" if name == "tsr_head" else "5V"), ("+Vin", "GND", "+Vout")):
            if h in pins:
                return None
            pins[h] = (net, label, name)
        bodies[name] = box
        if name == "tsr_head" and tsr == TSR:
            for h, net in HEAD_PLUG.items():
                if h in pins or inside(h, box):
                    return None
                pins[h] = (net, "5V" if net == "5V_HEAD" else "GND", "head")
        elif name == "tsr_head":  # --search: 5V into a hole beside +Vout, GND into the hole beside that
            free = lambda x: x not in pins and not inside(x, box) and x not in {h for p in FIXED.values() for h in p}
            pair = next(((a, g) for a in nb(holes[2]) if free(a) for g in nb(a) if free(g) and g not in holes), None)
            if pair is None:
                return None
            pins[pair[0]], pins[pair[1]] = ("5V_HEAD", "5V", "head"), ("GND", "GND", "head")
    for name, box in bodies.items():
        if any(inside(h, box) and v[2] != name for h, v in pins.items()):
            return None
    b = list(bodies.values())
    if len(b) == 2 and not (b[0][1] + 0.3 < b[1][0] or b[1][1] + 0.3 < b[0][0] or b[0][3] + 0.3 < b[1][2] or b[1][3] + 0.3 < b[0][2]):
        return None
    under_body = {h for c in range(NC) for r in range(1, NR + 1) if any(inside(h := hole(c, r), box) for box in bodies.values())}

    used = {h: v[0] if v[0] else f"x:{h}" for h, v in pins.items()}  # hole -> net that owns it
    traces, jumpers = {}, []
    for net, path in FIXED.items():
        if any(used.get(h, net) != net for h in path):
            return None
        traces.setdefault(net, []).append(path)
        for h in path:
            used[h] = net

    def bfs(tree, goal, net):
        prev = {h: None for h in tree}
        dist = {h: 0 for h in tree}
        q = [(0, h) for h in tree]
        while q:
            d0, h = heapq.heappop(q)
            if d0 > dist[h]:
                continue
            if h == goal:
                path = [h]
                while prev[path[-1]] is not None:
                    path.append(prev[path[-1]])
                return path[::-1]
            for n in nb(h):
                under = COLS.index(n[0]) > COLS.index("H") and n[0] != "R"
                nd = d0 + (5 if under else 1) + (3 if n in under_body else 0)  # under a converter only if needed
                if used.get(n, net) == net and nd < dist.get(n, 1e9):
                    dist[n], prev[n] = nd, h
                    heapq.heappush(q, (nd, n))
        return None

    for net in ORDER:
        terms = [h for h, v in pins.items() if v[0] == net and v[2] != "devkit"]
        dk = [h for h, v in pins.items() if v[0] == net and v[2] == "devkit" and h[0] == "H"]
        terms = dk[-1:] + terms  # the lowest left-header pin of the net (3V3: H2, GND: H22)
        if not terms:
            continue
        on = {h for s in traces.get(net, []) for h in s}
        tree = [terms[0]] + [h for h, o in used.items() if o == net and h != terms[0] and h in on]
        segs = traces.setdefault(net, [])
        for t in terms[1:]:
            if t in tree and any(t in s for s in segs):
                continue
            path = bfs(tree, t, net)
            if path is None:  # insulated wire from the terminal to the nearest hole already on the net
                dst = min((h for h in tree if h != t), key=lambda h: abs(cr(h)[0] - cr(t)[0]) + abs(cr(h)[1] - cr(t)[1]))
                jumpers.append((net, t, dst))
                tree.append(t)
                continue
            segs.append(path)
            for h in path:
                used[h] = net
                if h not in tree:
                    tree.append(h)
    for net, path in FIXED.items():  # the plug runs first in the table, the IMU runs after them
        traces[net].remove(path)
        traces[net].append(path)
    traces = {k: v for k, v in traces.items() if v}
    return pins, traces, jumpers, bodies, used, under_body


def score(res):
    pins, traces, jumpers, bodies, used, under_body = res
    n_under = sum(1 for segs in traces.values() for s in segs for h in s if h in under_body and h not in pins)
    length = sum(len(s) for segs in traces.values() for s in segs)
    return len(jumpers) * 1000 + n_under * 10 + length


def search():
    dirs = [(1, 0), (-1, 0), (0, 1), (0, -1)]
    cands = []
    for c, r in itertools.product(range(0, 7), range(1, NR + 1)):
        for d in dirs:
            for far in [(-d[1], d[0]), (d[1], -d[0])]:
                h, box = tsr_geometry(hole(c, r), d, far)
                if all(0 <= cr(x)[0] < 7 and 1 <= cr(x)[1] <= NR for x in h):
                    cands.append((hole(c, r), d, far))
    singles = [p for p in cands if route({"tsr_dev": p}) is not None]
    best = []
    for a, b in itertools.product(singles, singles):
        res = route({"tsr_dev": a, "tsr_head": b})
        if res is not None:
            best.append((score(res), a, b, len(res[2])))
    best.sort()
    for s, a, b, nj in best[:15]:
        print(s, "jumpers", nj, "dev", a, "head", b)


def grid(res):
    pins, traces, jumpers, bodies, used, under_body = res
    out = ["   " + "  ".join(COLS)]
    for r in range(1, NR + 1):
        row = ""
        for c in COLS:
            h = f"{c}{r}"
            o = used.get(h)
            ch = " ." if o is None else (" x" if o.startswith("x:") else f" {o[:2] if h not in pins else o[:1].lower()}")
            if o is None and h in under_body:
                ch = " #"
            row += ch
        out.append(f"{r:2d}{row}")
    return "\n".join(out)


if __name__ == "__main__":
    if "--search" in sys.argv:
        search()
        sys.exit()
    res = route(TSR)
    assert res is not None, "a converter sits on a pin, the socket strip or the other converter"
    pins, traces, jumpers, bodies, used, under_body = res
    print(grid(res))
    print("jumpers:", jumpers, " score", score(res))
    shadows = {"devkit": ("H", "R", 0.4, 22.6), "imu": (7.5, 15.5, 2.5, 9.0)}  # column index from-to, row from-to
    shadows.update({k: tsr_geometry(TSR[k][0], TSR[k][1], BODY_FAR[k])[1] for k in bodies})
    Path(__file__).with_name("route.json").write_text(json.dumps({
        "pins": {h: list(v) for h, v in pins.items()}, "traces": traces, "jumpers": jumpers,
        "shadows": shadows}, indent=1))
