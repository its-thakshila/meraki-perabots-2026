"""Readable silkscreen for the routed v3 board: every label is placed where it overlaps no pad, hole, part body
or other label (it tries a list of spots, then a smaller size). Copper is not touched.

    KP silk.py      (KP = KiCad's python)   reads/writes out/perabot_main.kicad_pcb
"""
import json
import math
import os

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
PCB = os.path.join(HERE, "out", "perabot_main.kicad_pcb")
D = json.load(open(os.path.join(HERE, "design.json"), encoding="utf-8"))
C = {c["ref"]: c for c in D["components"]}
OX, OY = 100.0, 100.0
bx0, bx1, by0, by1 = D["board"]


def kxy(x, y):
    return OX + (35.0 - y), OY + (28.0 - x)


# ---------------------------------------------------------------- obstacles (robot frame): circles + boxes
circles = []                                       # (x, y, r)
for c in D["components"]:
    for (x, y) in c["pins"]:
        circles.append((x, y, (1.05 if c["fp"].startswith("SolderWire") else 0.85) + 0.22))
    if c["fp"].startswith("R_"):
        x, y = c["pins"][0]
        circles.append((x, y, 1.45))               # standing resistor body outline
    if c["fp"].startswith("CP_"):
        (x, y), (x2, y2) = c["pins"]
        circles.append(((x + x2) / 2, (y + y2) / 2, 4.2))
for (x, y) in D["holes"]:
    circles.append((x, y, 1.6 + 0.8))
boxes = []                                         # placed labels: (x0, x1, y0, y1)
outl = []                                          # printed connector outlines: (x0, x1, y0, y1)
for c in D["components"]:
    if c["fp"].startswith(("PinHeader", "PinSocket")) and c["ref"] not in ("J_PCFI2C", "U2"):
        xs = [p[0] for p in c["pins"]]; ys = [p[1] for p in c["pins"]]
        y0 = min(ys) - 1.3
        if c["ref"] == "U3B":                      # its outer outline line is removed below: motor-pad labels go there
            y0 = min(ys) - 1.0
        outl.append((min(xs) - 1.3, max(xs) + 1.3, y0, max(ys) + 1.3))


def tbox(x, y, text, h, rot):
    w = 0.88 * h * len(text) + 0.15 * h
    ht = 1.05 * h
    if rot in (90, 270):                           # reads along robot x
        return (x - w / 2, x + w / 2, y - ht / 2, y + ht / 2)
    return (x - ht / 2, x + ht / 2, y - w / 2, y + w / 2)


GAP = 0.3                                          # min space between two labels / a label and an outline


def free(b):
    x0, x1, y0, y1 = b
    if x0 < bx0 + 0.4 or x1 > bx1 - 0.4 or y0 < by0 + 0.4 or y1 > by1 - 0.4:
        return False
    for (cx, cy, r) in circles:
        dx = max(x0 - cx, 0, cx - x1)
        dy = max(y0 - cy, 0, cy - y1)
        if dx * dx + dy * dy < r * r:
            return False
    for (a0, a1, b0, b1) in outl:
        if x0 < a1 + 0.12 and a0 < x1 + 0.12 and y0 < b1 + 0.12 and b0 < y1 + 0.12:
            return False
    for (a0, a1, b0, b1) in boxes:
        if x0 < a1 + GAP and a0 < x1 + GAP and y0 < b1 + GAP and b0 < y1 + GAP:
            return False
    return True


out, failed = [], []


def label(text, spots, h=0.9, rot=0, min_h=0.6):
    """spots: list of (x, y) or (x, y, rot) in robot mm. First that fits wins; then shrink and retry."""
    hh = h
    while hh >= min_h - 1e-6:
        for s in spots:
            x, y = s[0], s[1]
            r = s[2] if len(s) > 2 else rot
            b = tbox(x, y, text, hh, r)
            if free(b):
                boxes.append(b)
                out.append((text, x, y, hh, r))
                return True
        hh = round(hh - 0.1, 2)
    failed.append(text)
    return False


def around(x, y, d=(1.9, 2.3, 2.8)):
    s = []
    for k in d:
        s += [(x, y - k), (x, y + k), (x + k, y), (x - k, y), (x, y - k, 90), (x, y + k, 90)]
    return s


P = 2.54
# ---------------------------------------------------------------- connector names
i2c = ["J_IMU", "J_ToFL", "J_COLOUR", "J_ToFR", "J_PCFI2C", "J_ENCL", "J_ENCR"]
for ref in i2c:                                  # vertical, under each column (between the group and the ESP32)
    c = C[ref]
    y = c["pins"][0][1]
    xs = [p[0] for p in c["pins"]]
    label(c["label"], [(20.9, y, 90), (21.3, y, 90), (min(xs) - 4.3, y, 90), (min(xs) - 5.0, y, 90)], h=0.9)
for ref, t in (("J_SONARF", "SF"), ("J_SONARR", "SR"), ("J_SONARL", "SL"), ("J_SONARRt", "SRt")):
    x, y = C[ref]["pins"][0]
    label(t, [(x + 2.0, y), (x + 2.2, y)], h=0.8)
# row names of the two groups (left of the first column)
for k, t in enumerate(("GND", "3V3", "SDA", "SCL")):
    x, y = C["J_IMU"]["pins"][k]
    label(t, [(x, y + 2.6), (x, y + 2.9), (x, y + 3.3), (x, y + 3.7), (x - 0.4, y + 3.3), (x + 0.32, y + 2.95), (x + 0.32, y + 3.3)], h=0.75, min_h=0.55)
xx, yy = C["J_ToFR"]["pins"][4]
label("XSHUT", [(xx, yy - 3.0), (xx, yy - 3.1), (xx, yy + 2.3), (xx, yy + 2.6), (xx, yy - 2.6), (xx - 1.9, yy, 90)], h=0.6, min_h=0.45)
xx, yy = C["J_ENCR"]["pins"][2]
label("OUT", [(xx, yy - 2.6), (xx - 1.9, yy, 90)], h=0.7)
for k, t in ((1, "5V"), (2, "TRIG"), (3, "ECHO")):
    x, y = C["J_SONARRt"]["pins"][k]
    label(t, [(x, -11.8), (x, -12.0)], h=0.7, min_h=0.6)
label("front row = GND", [(25.0, -20.0), (25.0, -21.0), (24.8, -20.0)], h=0.6, min_h=0.55)
# LINE
c = C["J_LINE"]
for k, t in enumerate(c["pinnames"]):
    x, y = c["pins"][k]
    label(t, [(x + 1.9, y), (x + 2.1, y)], h=0.7)
xl = c["pins"][0][0]
label("LINE", [(27.2, -18.0), (26.6, -20.3), (27.4, -22.86), (25.9, -18.0)], h=1.0)
# BUTTONS / SERVO / BACK
for ref, title in (("J_BTN", "BUTTONS"), ("J_SERVO", "SERVO")):
    c = C[ref]
    for (x, y), t in zip(c["pins"], c["pinnames"]):
        if t == "GREEN":
            sp = [(x - 2.9, y + 0.45, 90), (x - 2.9, y + 0.6, 90)]
        elif t == "RED-K":
            sp = [(x + 2.0, y), (x + 1.95, y)]
            label(t, sp, h=0.6, min_h=0.55)
            continue
        else:
            sp = [(x - 2.9, y, 90), (x - 3.2, y, 90)]
        label(t, sp, h=0.65, min_h=0.55)
    ys = [p[1] for p in c["pins"]]
    x0 = c["pins"][0][0]
    if ref == "J_BTN":
        label(title, [(x0 - 6.4, sum(ys) / len(ys)), (x0 - 6.9, sum(ys) / len(ys))], h=1.0, min_h=0.8)
    else:
        label(title, [(x0, ys[-1] - 4.2), (x0, ys[-1] - 4.5)], h=1.0, min_h=0.8)
c = C["J_BACK"]
(xa, ya), (xb, yb) = c["pins"]
label("SIG", [(xa, ya + 1.8, 90), (xa, ya + 1.9, 90)], h=0.6, min_h=0.55)
label("GND", [(xb, yb + 1.8, 90), (xb, yb + 1.9, 90)], h=0.6, min_h=0.55)
label("BACK", [(xa - 2.2, ya), (xa - 2.3, ya)], h=0.85)
# power pads
for ref in [r for r in C if r.startswith("W_")]:
    c = C[ref]
    x, y = c["pins"][0]
    # power pads print the source their wire comes from, so no two pads read the same
    PWR = {"W_5VA": "MP1584 +", "W_GND1": "MP1584 -", "W_5V5": "+", "W_GNDS": "-",
           "W_VBAT": "SWITCH", "W_GNDP": "BAT -", "W_5VB": "SPARE"}
    t = PWR.get(ref) or c["value"].replace("MOTOR L ", "").replace("MOTOR R ", "").replace("MOTOR ", "")
    spots = around(x, y, (2.0, 2.4, 3.0))
    if ref in ("W_A01", "W_A02", "W_B02", "W_B01", "W_VBAT", "W_GNDP"):
        spots = [(x, -30.85, 90), (x, -30.9, 90)] + spots
    if ref == "W_5V5":
        spots = [(x, y + 1.9), (x, y + 2.1)]
    if ref == "W_GNDS":
        spots = [(x, y - 1.9), (x, y - 2.1)]
    if ref == "W_5VB":                             # left of the pad, one row only (not across MP1584 -)
        spots = [(x, y + 3.0), (x, y + 3.1)]
    if ref == "W_GND1":                            # top edge, left of the pad (right of it is the SF label)
        spots = [(x + 2.15, y + 4.4), (x + 2.15, y + 4.8)] + spots
    label(t, spots, h=1.0 if ref in ("W_5V5", "W_GNDS") else 0.75, min_h=0.45)
_x5, _y5 = C["W_5V5"]["pins"][0]
label("LM2596", [(_x5 - 1.8, (_y5 + C["W_GNDS"]["pins"][0][1]) / 2), (_x5 - 1.9, (_y5 + C["W_GNDS"]["pins"][0][1]) / 2)], h=0.75, min_h=0.6)
# resistor / capacitor values
VAL = {"2.2k": "2k2", "3.3k": "3k3", "470uF": "470u", "wire link": "LINK"}
for c in D["components"]:
    if c["fp"].startswith(("R_", "CP_")):
        (x, y), (x2, y2) = c["pins"]
        mx, my = (x + x2) / 2, (y + y2) / 2
        t = VAL.get(c["value"], c["value"])
        spots = around(x, y, (1.75, 2.1, 2.6, 3.2)) + around(x2, y2, (1.75, 2.1, 2.6, 3.2)) + around(mx, my, (2.3, 2.8, 3.4))
        if c["fp"].startswith("CP_"):
            spots = [(mx + 5.2, my), (mx - 5.2, my), (mx, my + 5.4, 90), (mx, my - 5.4, 90)]
        label(t, spots, h=0.75, min_h=0.5)
# the echo divider block is too dense for a value on every resistor: one note says which is which
ex = [c for c in D["components"] if c["ref"].startswith("RE")]
label("1k = ECHO row", [(20.6, -18.6), (20.0, -18.6), (21.4, -18.6)], h=0.6, min_h=0.5)
label("rest = 2k2", [(19.5, -18.6), (18.9, -17.8), (19.2, -18.6)], h=0.6, min_h=0.5)

# which way round the modules go
x, y = C["U3A"]["pins"][0]
label("PWMA", [(x + 2.3, y), (x, y + 2.6), (x, y - 2.6)], h=0.75, min_h=0.55)

# modules + board name
label("ESP32 (USB to the left)", [(3.0, 15.0), (1.5, 9.0), (4.5, 5.0), (-2.0, 15.0)], h=1.0)
label("PCF8574  P0 >", [(11.6, 26.0), (7.4, 25.5), (11.4, 23.2)], h=0.8)
label("TB6612", [(-2.1, -21.6, 90), (-2.1, -18.0, 90), (-6.0, -21.6, 90)], h=1.0)
label("PeraBot main v3", [(-20.3, -6.0), (-20.3, -8.5), (-20.6, -5.0), (-19.6, -12.0)], h=0.95, min_h=0.7)
label("FRONT ^", [(37.0, 13.9), (37.0, 12.2), (36.9, 4.6), (-19.6, -12.0), (-20.5, 8.0)], h=0.8, min_h=0.6)

# ---------------------------------------------------------------- write
board = pcbnew.LoadBoard(PCB)
fps = list(board.GetFootprints())
for fp in fps:
    fp.Reference().SetVisible(False)
    fp.Value().SetVisible(False)
olds = [d for d in board.GetDrawings() if d.GetClass() == "PCB_TEXT" and d.GetLayer() == pcbnew.F_SilkS]
for d in olds:
    board.Remove(d)
for text, x, y, h, rot in out:
    t = pcbnew.PCB_TEXT(board)
    t.SetText(text)
    X, Y = kxy(x, y)
    t.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(X), pcbnew.FromMM(Y)))
    t.SetLayer(pcbnew.F_SilkS)
    t.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(h), pcbnew.FromMM(h)))
    t.SetTextThickness(pcbnew.FromMM(max(0.12, 0.15 * h)))
    t.SetTextAngleDegrees(rot)
    board.Add(t)
# PCF I2C: wires are soldered straight into these 4 holes (no header): no 3-D pins, no printed header outline
for fp in fps:
    if fp.GetReference() == "J_PCFI2C":
        fp.Models().clear()
        silk = [g for g in fp.GraphicalItems() if g.GetLayer() == pcbnew.F_SilkS and g.GetClass() != "PCB_FIELD"]
        for g in silk:
            fp.Remove(g)
        break
for fp in fps:
    if fp.GetReference() == "U3B":
        xo = pcbnew.FromMM(kxy(0, min(p[1] for p in C["U3B"]["pins"]))[0] - 0.1)
        silk = [g for g in fp.GraphicalItems() if g.GetLayer() == pcbnew.F_SilkS and g.GetClass() != "PCB_FIELD"
                and min(g.GetStart().x, g.GetEnd().x) > xo]
        for g in silk:
            fp.Remove(g)
        break
pcbnew.SaveBoard(PCB, board)
print(f"{len(out)} labels placed; could not place: {failed}")
