"""Place the v3 resistors / capacitor on free 2.54 mm lattice spots near where they're wanted -> design.json.

    python design_v3.py && python place_v3.py
"""
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
D = json.load(open(os.path.join(HERE, "design_v3_raw.json")))
P = 2.54
X0, Y0 = 16.97, 26.67
bx0, bx1, by0, by1 = D["board"]
BLOCK = [(-8.8, 10.6, -11.9, 28.4),          # PCF8574 module lying flat (under the ESP32)
         (-12.4, 8.4, -31.9, -11.3)]         # TB6612 module
pads = [(x, y, n) for c in D["components"] for (x, y), n in zip(c["pins"], c["nets"])]
pins_of = {}
for x, y, n in pads:
    pins_of.setdefault(n, []).append((x, y))


def ok_pad(x, y, r=0.8):
    if not (bx0 + 1.8 <= x <= bx1 - 1.8 and by0 + 1.8 <= y <= by1 - 1.8):
        return False
    for hx, hy in D["holes"]:
        if math.hypot(x - hx, y - hy) < 1.6 + r + 0.6:
            return False
    for px, py, _ in pads:
        if math.hypot(x - px, y - py) < 2.5:
            return False
    return True


def free_body(xa, ya, xb, yb):
    for x0, x1, y0, y1 in BLOCK:
        if x0 - 1.3 <= max(xa, xb) and min(xa, xb) <= x1 + 1.3 and y0 - 1.3 <= max(ya, yb) and min(ya, yb) <= y1 + 1.3:
            return False
    # body + pads must not sit on other pads (resistor body 2.5 wide between the pads)
    for px, py, _ in pads:
        if abs(xa - xb) < 0.1:      # along y
            if abs(px - xa) < 1.9 and min(ya, yb) - 1.9 < py < max(ya, yb) + 1.9 and (px, py) not in ((xa, ya), (xb, yb)):
                return False
        else:
            if abs(py - ya) < 1.9 and min(xa, xb) - 1.9 < px < max(xa, xb) + 1.9 and (px, py) not in ((xa, ya), (xb, yb)):
                return False
    return True


extra = []
for ref, val, na, nb, (cx, cy) in D["extra_res"]:
    span = 2.54
    best = None
    for i in range(-20, 10):
        for j in range(-4, 26):
            x, y = X0 + P * i, Y0 - P * j
            for dx, dy in ((0, -span), (span, 0)):
                for flip in (False, True):
                    a, b = (x, y), (x + dx, y + dy)
                    if flip:
                        a, b = b, a
                    if not (ok_pad(*a) and ok_pad(*b) and free_body(a[0], a[1], b[0], b[1])):
                        continue
                    da = min((math.hypot(a[0] - p[0], a[1] - p[1]) for p in pins_of.get(na, [(cx, cy)])), default=0)
                    db = min((math.hypot(b[0] - p[0], b[1] - p[1]) for p in pins_of.get(nb, [(cx, cy)])), default=0)
                    d = math.hypot((a[0] + b[0]) / 2 - cx, (a[1] + b[1]) / 2 - cy) + 0.5 * (da + db)
                    if best is None or d < best[0]:
                        best = (d, a, b)
    assert best, ref
    _, a, b = best
    # standing resistor: pad 1 carries the body -> put it on the hole farther from any connector pin (room for plugs)
    hdr = [(x, y) for c in D["components"] if c["lib"].startswith("Connector_Pin") for (x, y) in c["pins"]]
    near = lambda q: min(math.hypot(q[0] - h[0], q[1] - h[1]) for h in hdr)
    if near(a) < near(b):
        a, b = b, a
        na, nb = nb, na
    kind = ("Capacitor_THT", "CP_Radial_D8.0mm_P2.50mm") if ref.startswith("C") else \
        ("Resistor_THT", "R_Axial_DIN0207_L6.3mm_D2.5mm_P2.54mm_Vertical")
    c = {"ref": ref, "value": val, "lib": kind[0], "fp": kind[1], "pins": [a, b], "nets": [na, nb], "show_ref": True}
    D["components"].append(c)
    pads += [(a[0], a[1], na), (b[0], b[1], nb)]
    pins_of.setdefault(na, []).append(a)
    pins_of.setdefault(nb, []).append(b)
    print(f"{ref:5s} {val:6s} {na:12s} at ({a[0]:6.2f},{a[1]:6.2f})  {nb:12s} at ({b[0]:6.2f},{b[1]:6.2f})")
D.pop("extra_res")
json.dump(D, open(os.path.join(HERE, "design.json"), "w"), indent=1)
print(len(D["components"]), "components ->", "design.json")
