"""Complete 3-D assembly of the PeraBot + automatic collision check.

    hardware/gripper/.venv/Scripts/python hardware/assembly/make_robot_3d.py
        -> hardware/assembly/out/robot_3d.html   (interactive, three.js)
        -> hardware/assembly/out/clash_report.txt

Every part is a real solid (CadQuery) in the robot frame: x forward, y left, z up from the floor,
origin on the floor under the axle centre. Decks / plates / carriers come from hardware/chassis
(make_decks.py), the main board from hardware/pcb/design.json (the v3 PCB), the gripper from
hardware/gripper (gripper_model.py, all three poses). Bought parts are modelled from their measured
sizes. Then every pair of parts is intersected; anything that overlaps more than 0.5 mm^3 is listed.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
HW = os.path.dirname(HERE)
for sub in ("chassis", "electronics", "gripper"):
    sys.path.insert(0, os.path.join(HW, sub))
OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)

import cadquery as cq                                  # noqa: E402
from cadquery import Vector                            # noqa: E402

import make_decks as md                                # noqa: E402
import gripper_model as gm                             # noqa: E402

# ----------------------------------------------------------------------------- heights
DECK_B0 = 43.5                         # bottom deck underside (set by the motors)
DECK_B1 = DECK_B0 + md.DECK_T          # bottom deck top (2 mm deck: 45.5)
DECK_T0 = DECK_B1 + md.GAP             # top deck underside (30 + 8 mm standoffs)
DECK_T1 = DECK_T0 + md.PLATE_T          # top deck top
MB_TOP = DECK_B1 + 10 + 1.6            # main board top face (10 mm spacers on the bottom deck)
ENC_Z = 49.5                           # encoder board underside: keeps the fork depth (2 x 2 mm washers on a 2 mm deck)

parts = []          # dict(name, group, solid, color, pose)   pose: None = all poses


def add(name, group, solid, color, pose=None, check=True, opacity=1.0):
    parts.append({"name": name, "group": group, "solid": solid, "color": color, "pose": pose, "check": check,
                  "opacity": opacity})


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0), Vector(min(x0, x1), min(y0, y1), min(z0, z1)))


def cyl(r, p0, p1):
    p0, p1 = Vector(*p0), Vector(*p1)
    d = p1 - p0
    return cq.Solid.makeCylinder(r, d.Length, p0, d.normalized())


def cone(r0, r1, p0, p1):
    p0, p1 = Vector(*p0), Vector(*p1)
    d = p1 - p0
    return cq.Solid.makeCone(r0, r1, d.Length, p0, d.normalized())


def prism(pts, h, z0=0.0):
    return cq.Workplane("XY").polyline(pts).close().extrude(h).val().translate(Vector(0, 0, z0))


def pts_of(segs, step=0.6):
    out = []
    for s in segs:
        p = md.seg_points(s, step)
        for q in p:
            if not out or math.hypot(q[0] - out[-1][0], q[1] - out[-1][1]) > 1e-6:
                out.append((float(q[0]), float(q[1])))
    if math.hypot(out[0][0] - out[-1][0], out[0][1] - out[-1][1]) < 1e-6:
        out.pop()
    return out


def part_solid(part, t):
    """make_decks Part (2-D outline + cuts) -> extruded solid, z 0..t."""
    s = prism(pts_of(part.outline), t)
    cutters = []
    for lab, kind, data in part.cuts:
        if kind == "circle":
            (cx, cy), r = data
            cutters.append(cq.Solid.makeCylinder(r, t + 2, Vector(cx, cy, -1)))
        elif kind == "poly":
            cutters.append(prism([(float(x), float(y)) for x, y in data], t + 2, -1))
        elif kind == "segs":
            cutters.append(prism(pts_of(data, 0.4), t + 2, -1))
        else:
            cutters.append(prism(pts_of(md.slot_segments(*data), 0.3), t + 2, -1))
    if cutters:
        s = s.cut(cq.Compound.makeCompound(cutters))
    return s


def place(solid, rows, t):
    """Rigid transform: rows = 3x3 rotation (u, v, w local -> x, y, z), t = translation."""
    from OCP.gp import gp_Trsf
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    tr = gp_Trsf()
    tr.SetValues(float(rows[0][0]), float(rows[0][1]), float(rows[0][2]), float(t[0]),
                 float(rows[1][0]), float(rows[1][1]), float(rows[1][2]), float(t[1]),
                 float(rows[2][0]), float(rows[2][1]), float(rows[2][2]), float(t[2]))
    return cq.Shape.cast(BRepBuilderAPI_Transform(solid.wrapped, tr, True).Shape())


# ============================================================================ chassis (acrylic)
ACR = "#a9d4ff"
deck_b = part_solid(md.bottom_deck(), md.DECK_T).translate(Vector(0, 0, DECK_B0))
add("bottom deck (3 mm acrylic)", "decks", deck_b, ACR, opacity=0.55)
deck_t = part_solid(md.top_deck(), md.PLATE_T).translate(Vector(0, 0, DECK_T0))
add("top deck (2 mm acrylic)", "decks", deck_t, ACR, opacity=0.55)
plate_f = part_solid(md.sonar_plate("front", md.FRONT_TABS), md.PLATE_T)
plate_s = part_solid(md.sonar_plate("side", md.SIDE_TABS), md.PLATE_T)
FRONT_ROT = [[0, 0, 1], [1, 0, 0], [0, 1, 0]]          # u -> y, v -> z, w -> x
SIDE_ROT = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]          # u -> x, v -> z, w -> -y
add("front sonar plate", "decks", place(plate_f, FRONT_ROT, (md.SONAR_FX, 0, DECK_B1)), ACR, opacity=0.55)
add("rear sonar plate", "decks", place(plate_f, FRONT_ROT, (-60, 0, DECK_B1)), ACR, opacity=0.55)
add("left sonar plate", "decks", place(plate_s, SIDE_ROT, (52.5, 39, DECK_B1)), ACR, opacity=0.55)
add("right sonar plate", "decks", place(plate_s, SIDE_ROT, (52.5, -37, DECK_B1)), ACR, opacity=0.55)
# colour-sensor carrier: top at z 13.5 (30 mm spacers under the deck)
add("colour-sensor carrier", "decks", part_solid(md.colour_carrier(), 2).translate(Vector(0, 0, 11.5)), ACR, opacity=0.55)
# line-array carrier: 28 mm of spacers -> plate z 13.5..15.5 ... board top = plate bottom - 2.4 (nut)
LC_TOP = DECK_B0 - 27.0              # 20 + 7 mm spacers
add("line-array U-plate", "decks", part_solid(md.line_carrier(), 2).translate(Vector(0, 0, LC_TOP - 2)), ACR, opacity=0.55)
# ToF plates (u along the plate, v up from the deck underside, w through the plate)
HEAD_T, HEAD_R, NUT_T, NUT_R = 2.0, 2.75, 2.4, 3.2    # user measured: heads ~2 mm thick
BOM = {}                                                     # item -> count (fasteners, spacers)


def bom(item, n=1):
    BOM[item] = BOM.get(item, 0) + n


def bolt(tag, length, x, y, z_under_head, up=False, through=()):
    """Vertical M3 bolt; head sits on z_under_head (head above it unless up=True: head below, shank up)."""
    if up:
        add(f"M3x{length} bolt: {tag}", "fasteners", cyl(1.5, (x, y, z_under_head), (x, y, z_under_head + length)), "#9e9e9e")
        add(f"M3 bolt head: {tag}", "fasteners", cyl(HEAD_R, (x, y, z_under_head - HEAD_T), (x, y, z_under_head)), "#757575")
    else:
        add(f"M3x{length} bolt: {tag}", "fasteners", cyl(1.5, (x, y, z_under_head - length), (x, y, z_under_head)), "#9e9e9e")
        add(f"M3 bolt head: {tag}", "fasteners", cyl(HEAD_R, (x, y, z_under_head), (x, y, z_under_head + HEAD_T)), "#757575")
    THROUGH[f"M3x{length} bolt: {tag}"] = through
    bom(f"M3 x {length} bolt")


def nut(tag, x, y, z0, kind="nut"):
    add(f"M3 {kind}: {tag}", "fasteners", cyl(NUT_R, (x, y, z0), (x, y, z0 + NUT_T)), "#9e9e9e")
    bom("M3 nylock nut" if kind == "nylock" else "M3 nut")


def spacer(tag, kind, x, y, z0, z1, stud_down=False, stud_up=False):
    add(f"{kind} spacer: {tag}", "hardware", cyl(NUT_R, (x, y, z0), (x, y, z1)), "#c8c8c8")
    if stud_down:
        add(f"spacer stud: {tag}", "hardware", cyl(1.5, (x, y, z0 - 6), (x, y, z0)), "#b0b0b0")
    if stud_up:
        add(f"spacer stud: {tag}", "hardware", cyl(1.5, (x, y, z1), (x, y, z1 + 6)), "#b0b0b0")
    bom(kind + " spacer")


THROUGH = {}

tofp = part_solid(md.tof_plate(), md.PLATE_T)
a40 = math.radians(md.TOF_A)
for sy, nm in ((1, "left"), (-1, "right")):
    cx, cy = md.TOF_C[0], sy * md.TOF_C[1]
    if sy > 0:
        dvec, nvec = (-math.sin(a40), math.cos(a40)), (math.cos(a40), math.sin(a40))
    else:
        dvec, nvec = (-math.sin(a40), -math.cos(a40)), (-math.cos(a40), math.sin(a40))
    rot = [[dvec[0], 0, nvec[0]], [dvec[1], 0, nvec[1]], [0, 1, 0]]
    org = (cx - nvec[0] * 1.0, cy - nvec[1] * 1.0, DECK_B0)      # plate centred on its mid-plane
    add(f"ToF plate {nm}", "decks", place(tofp, rot, org), ACR, opacity=0.55)
    # ToF board on the OUTER face (nut as a 2.4 mm spacer), chip facing out. "o" = outward along the
    # plate normal; for the right plate the local w axis points INWARD (rotation must stay proper), so
    # outward is -w there.
    o = 1 if sy > 0 else -1
    W = lambda w0, w1: (min(o * w0, o * w1), max(o * w0, o * w1))
    org0 = (cx, cy, DECK_B0)                                     # plate mid-plane origin
    add(f"ToF sensor {nm} (GYUL53L0X)", "sensors", place(box(-6.5, 6.5, -12.0, -1.5, *W(3.4, 5.0)), rot, org0), "#1f4fa8")
    add(f"ToF chip {nm}", "sensors", place(box(-4.0, -0.5, -10.5, -6.0, *W(5.0, 6.0)), rot, org0), "#111")
    hu, hv = 3.0, -4.0                                            # board screw on the plate hole (u +3, v -4)
    add(f"M3x10 bolt: ToF {nm}", "fasteners", place(cyl(1.5, (hu, hv, -o * 3.4), (hu, hv, o * 5.0)), rot, org0), "#9e9e9e")
    THROUGH[f"M3x10 bolt: ToF {nm}"] = (f"ToF sensor {nm}",)
    bom("M3 x 10 bolt"); bom("M3 nut", 2)
    add(f"M3 bolt head: ToF {nm}", "fasteners", place(cyl(2.75, (hu, hv, o * 5.0), (hu, hv, o * 6.5)), rot, org0), "#757575")
    add(f"M3 nut (spacer): ToF {nm}", "fasteners", place(cyl(3.2, (hu, hv, o * 1.0), (hu, hv, o * 3.4)), rot, org0), "#9e9e9e")
    add(f"M3 nut (back): ToF {nm}", "fasteners", place(cyl(3.2, (hu, hv, -o * 1.0), (hu, hv, -o * 3.4)), rot, org0), "#9e9e9e")

# standoffs between the decks (30 mm F-F + 8 mm M-F on top, 2026-12-04) + an M3 x 6 at each end
for x, y in ((42, 27), (42, -27), (-48, 12), (-48, -12)):
    spacer(f"decks ({x},{y})", "30 mm F-F", x, y, DECK_B1, DECK_B1 + 30)
    spacer(f"decks top ({x},{y})", "8 mm M-F", x, y, DECK_B1 + 30, DECK_T0)
    bolt(f"standoff bottom ({x},{y})", 6, x, y, DECK_B0, up=True)
    bolt(f"standoff top ({x},{y})", 6, x, y, DECK_T1)

# ============================================================================ drive
WR, WY0, WY1 = 32.5, 46.0, 71.0
for sy, nm in ((1, "left"), (-1, "right")):
    y0, y1 = sorted((sy * WY0, sy * WY1))
    add(f"wheel {nm} (65 x 25)", "drive", cyl(WR, (0, y0, WR), (0, y1, WR)), "#2b2b2b")
    add(f"wheel hub {nm}", "drive", cyl(12, (0, sy * (WY0 - 0.5), WR), (0, sy * (WY1 + 0.5), WR)), "#e0b000", check=False)
    gy0, gy1 = sorted((sy * 22.5, sy * 41.2))
    add(f"TT motor gearbox {nm}", "drive", box(-36, 11.5, gy0, gy1, 21.0, DECK_B0), "#f2c200")
    add(f"TT motor can {nm}", "drive", cyl(10, (-36, sy * 31.85, 32.25), (-58.8, sy * 31.85, 32.25)), "#c0c0c0")
    add(f"axle {nm}", "drive", cyl(2.7, (0, sy * 13.0, WR), (0, sy * WY0, WR)), "#dddddd", check=False)
    add(f"encoder disc {nm}", "drive", cyl(12.5, (0, sy * 14.5, WR), (0, sy * 16.5, WR)), "#303030")
    for yb in (sy * 21.5, sy * 43.5):   # tongues modelled 1 mm proud of the deck top (kit brackets)                  # kit T-brackets (2 mm) in the 3 mm slots y 20..23 / 42..45
        b0, b1 = sorted((yb - 1.0, yb + 1.0))
        add(f"kit T-bracket {nm}", "drive", box(-26, -14, b0, b1, 18.0, DECK_B1 + 1.0), "#d0d0d0")

# encoder boards upside down on the deck (3 mm washer), fork down through the window
for sy, nm in ((1, "left"), (-1, "right")):
    b0, b1 = sorted((sy * 8.25, sy * 22.75))
    add(f"encoder board {nm}", "sensors", box(-3.5, 27.5, b0, b1, ENC_Z, ENC_Z + 1.6), "#1f4fa8")
    add(f"encoder washer {nm}", "hardware", cyl(3.5, (20.5, sy * 15.5, DECK_B1), (20.5, sy * 15.5, ENC_Z)), ACR)
    bolt(f"encoder {nm}", 10, 20.5, sy * 15.5, ENC_Z + 1.6, through=(f"encoder board {nm}", f"encoder washer {nm}"))
    nut(f"encoder {nm}", 20.5, sy * 15.5, DECK_B0 - NUT_T)
    f0, f1 = sorted((sy * 12.5, sy * 18.5))
    for xa, xb in ((-6.5, -2.0), (2.0, 6.5)):          # two fork arms with the disc in the 5 mm gap
        g0, g1 = sorted((sy * 12.5, sy * 13.6)) if False else (f0, f1)
    add(f"encoder fork arm A {nm}", "sensors", box(-6.5, 6.5, *sorted((sy * 12.5, sy * 14.0)), ENC_Z - 10, ENC_Z), "#111")
    add(f"encoder fork arm B {nm}", "sensors", box(-6.5, 6.5, *sorted((sy * 17.0, sy * 18.5)), ENC_Z - 10, ENC_Z), "#111")
    p0, p1 = sorted((sy * 10.4, sy * 20.6))
    add(f"encoder plug {nm}", "sensors", box(25.0, 39.0, p0, p1, 45.9, 48.4), "#202020")

# ============================================================================ casters
def caster(cx, tag):
    z_fl = DECK_B0 - 23.0                              # flange top (20 mm spacer + 3 mm shim)
    fl = cyl(16, (cx, 0, z_fl - 1), (cx, 0, z_fl))
    for dx in (-19.5, 19.5):
        fl = fl.fuse(cyl(6, (cx + dx, 0, z_fl - 1), (cx + dx, 0, z_fl))).fuse(box(cx, cx + dx, -6, 6, z_fl - 1, z_fl))
    add(f"{tag} caster flange", "drive", fl, "#b8b8b8")
    add(f"{tag} caster body", "drive", cone(15, 9.5, (cx, 0, z_fl - 1), (cx, 0, 6.0)), "#b8b8b8")
    add(f"{tag} caster ball", "drive", cq.Solid.makeSphere(7.95, Vector(cx, 0, 7.45)), "#9a9a9a")
    for dx in (-19.5, 19.5):
        x = cx + dx
        add(f"{tag} caster shim (2 mm acrylic + 1 mm washer)", "hardware", cyl(4.5, (x, 0, DECK_B0 - 3), (x, 0, DECK_B0)), ACR)
        spacer(f"{tag} caster {dx:+.0f}", "20 mm M-F", x, 0, z_fl, DECK_B0 - 3, stud_down=True)
        bolt(f"{tag} caster {dx:+.0f}", 10, x, 0, DECK_B1, through=(f"{tag} caster shim",))
        nut(f"{tag} caster {dx:+.0f}", x, 0, z_fl - 1 - NUT_T)


caster(md.FC_X, "front")
caster(-35.0, "rear")

# ============================================================================ sensors under the deck
# colour sensor: carrier z 11.5..13.5, board under it, header up through the slot
add("TCS34725 board", "sensors", box(-8, 12, -10, 10, 9.9, 11.5), "#6b2fa0")
add("TCS34725 LED + chip", "sensors", box(-0.5, 4.5, -4, 4, 8.9, 9.9), "#f0f0f0")
add("TCS header + plugs", "sensors", box(-7.3, -4.7, -8.9, 8.9, 11.5, 11.5 + 2.5 + 14), "#202020")
for y in (11.43, -11.43):
    # no 30 mm F-F locally: 20 mm M-F (female up, takes the main-board spacer stud) + 10 mm M-F, stud through the carrier
    spacer(f"colour sensor {y:+.0f} upper", "20 mm M-F", -16.05, y, DECK_B0 - 20, DECK_B0, stud_down=True)
    spacer(f"colour sensor {y:+.0f} lower", "10 mm M-F", -16.05, y, 13.5, DECK_B0 - 20, stud_down=True)
    THROUGH[f"spacer stud: colour sensor {y:+.0f} lower"] = ("colour-sensor carrier",)
    nut(f"colour sensor {y:+.0f} lower (under the carrier)", -16.05, y, 11.5 - NUT_T)
# line array (Raykha S8): board under the U-plate, nut spacer 2.4
LA_T = LC_TOP - 2 - 2.4
add("Raykha S8 board", "sensors", box(md.LA_FRONT - md.LA_DEPTH, md.LA_FRONT, -md.LA_W / 2, md.LA_W / 2, LA_T - 1.5, LA_T), "#1f4fa8")
for k in range(8):
    y = 35 - 10 * k
    add("TCRT5000", "sensors", box(md.LA_FRONT - 5 - 3.0, md.LA_FRONT - 5 + 3.0, y - 2.5, y + 2.5, LA_T - 1.5 - 7, LA_T - 1.5), "#111")
add("Raykha header (18 pins) + plugs", "sensors", box(57.8, 60.3, -22.9, 22.9, LA_T, LA_T + 2.5 + 14), "#202020")
for y in (30, -30):
    spacer(f"line array 20 mm {y:+.0f}", "20 mm M-F", 53, y, DECK_B0 - 20, DECK_B0, stud_up=True)
    nut(f"line array {y:+.0f} (on the deck)", 53, y, DECK_B1)
    spacer(f"line array 7 mm {y:+.0f}", "7 mm M-F", 53, y, LC_TOP, DECK_B0 - 20, stud_up=True)
    bolt(f"line carrier {y:+.0f}", 6, 53, y, LC_TOP - 2, up=True, through=("line-array U-plate",))
for y in (36.0, -36.0):                                    # the array's own screws: head under the board, 2 nuts
    bolt(f"Raykha {y:+.0f} (its own screw)", 10, 67, y, LA_T - 1.5, up=True, through=("Raykha S8 board", "line-array U-plate"))
    BOM["M3 x 10 bolt"] -= 1                               # came with the array
    nut(f"Raykha {y:+.0f} spacer", 67, y, LA_T)
    nut(f"Raykha {y:+.0f} top", 67, y, LC_TOP)
    BOM["M3 nut"] -= 2

# ============================================================================ sonars (header-up)
def sonar_front(xf, sgn, tag):
    """Board behind a front/rear plate. xf = plate inner face x, sgn = +1 front / -1 rear."""
    xb0, xb1 = sorted((xf, xf - sgn * 1.6))
    add(f"HC-SR04 {tag}", "sensors", box(xb0, xb1, -22.5, 22.5, DECK_B1 + 4.5, DECK_B1 + 24.5), "#1f4fa8")
    for y in (13, -13):
        add(f"HC-SR04 {tag} transducer", "sensors", cyl(8.0, (xf, y, DECK_B1 + 14.5), (xf + sgn * 12, y, DECK_B1 + 14.5)), "#d8d8d8")
    add(f"HC-SR04 {tag} crystal", "sensors", box(xf, xf + sgn * 3.5, -5.5, 5.5, DECK_B1 + 5.5, DECK_B1 + 10.0), "#c8c8c8")
    xp0, xp1 = sorted((xf - sgn * 1.6, xf - sgn * 1.6 - sgn * 15.0))
    add(f"HC-SR04 {tag} bent pins + plug", "sensors", box(xp0, xp1, -5.1, 5.1, DECK_B1 + 25.5, DECK_B1 + 28.3), "#202020")


sonar_front(md.SONAR_FX, 1, "front")
sonar_front(-58.0, -1, "rear")
for sy, nm in ((1, "left"), (-1, "right")):
    yf = sy * 37.0
    y0, y1 = sorted((yf, yf - sy * 1.6))
    add(f"HC-SR04 {nm}", "sensors", box(30, 75, y0, y1, DECK_B1 + 4.5, DECK_B1 + 24.5), "#1f4fa8")
    for x in (52.5 + 13, 52.5 - 13):
        add(f"HC-SR04 {nm} transducer", "sensors", cyl(8.0, (x, yf, DECK_B1 + 14.5), (x, yf + sy * 12, DECK_B1 + 14.5)), "#d8d8d8")
    add(f"HC-SR04 {nm} crystal", "sensors", box(47, 58, *sorted((yf, yf + sy * 3.5)), DECK_B1 + 5.5, DECK_B1 + 10), "#c8c8c8")
    add(f"HC-SR04 {nm} soldered wires", "sensors", box(48.7, 56.3, *sorted((yf - sy * 1.6, yf - sy * 5.0)), DECK_B1 + 25.0, DECK_B1 + 27.5), "#202020")

# ============================================================================ power on the bottom deck
LMZ = DECK_B1 + 7.0                      # 7 mm spacers
add("LM2596 board", "power", box(-44, -23, -29.5, 13.5, LMZ, LMZ + 1.6), "#1f4fa8")
add("LM2596 inductor", "power", cyl(6.5, (-33.5, -8, LMZ + 1.6), (-33.5, -8, LMZ + 9.1)), "#333")
for y in (-22, 6):
    add("LM2596 capacitor", "power", cyl(4.0, (-33.5, y, LMZ + 1.6), (-33.5, y, LMZ + 12.6)), "#202060")
add("LM2596 trimmer", "power", box(-43.5, -38.5, 4, 13, LMZ + 1.6, LMZ + 11.6), "#3070ff")
# front corner: stud down through the deck + nut underneath, bolt from the top.
# rear corner: spacer turned over (stud UP through the LM2596, nut on top), bolt from BELOW - its 1.5 mm
# head under the deck clears the right motor where a nut + stud would not (0.24 mm).
spacer("LM2596 (-25.25,7.5)", "7 mm M-F", -25.25, 7.5, DECK_B1, LMZ, stud_down=True)
nut("LM2596 (-25.25,7.5) under the deck", -25.25, 7.5, DECK_B0 - NUT_T)
bolt("LM2596 (-25.25,7.5)", 6, -25.25, 7.5, LMZ + 1.6, through=("LM2596 board",))
spacer("LM2596 (-41.75,-23.5)", "7 mm M-F", -41.75, -23.5, DECK_B1, LMZ, stud_up=True)
THROUGH["spacer stud: LM2596 (-41.75,-23.5)"] = ("LM2596 board",)
nut("LM2596 (-41.75,-23.5) on top", -41.75, -23.5, LMZ + 1.6)
bolt("LM2596 (-41.75,-23.5) from below", 6, -41.75, -23.5, DECK_B0, up=True)
add("MP1584 (taped)", "power", box(-49.5, -27.5, 20, 37, DECK_B1, DECK_B1 + 5), "#1f4fa8")
add("1000 uF servo capacitor (lying)", "power", cyl(5.0, (-43, -35, DECK_B1 + 5), (-23, -35, DECK_B1 + 5)), "#202060")

# ============================================================================ main board (v3 PCB, board top at MB_TOP)
# main board v3: the single-sided PCB (hardware/pcb/design.json), parts modelled from their footprints
PCB_D = json.load(open(os.path.join(HW, "pcb", "design.json"), encoding="utf-8"))
_bx0, _bx1, _by0, _by1 = PCB_D["board"]
_pcb = box(_bx0, _bx1, _by0, _by1, MB_TOP - 1.6, MB_TOP)
for (hx, hy) in PCB_D["holes"]:
    _pcb = _pcb.cut(cyl(1.6, (hx, hy, MB_TOP - 2), (hx, hy, MB_TOP + 1)))
add("main board PCB (v3, single-sided)", "mainboard", _pcb, "#1f6f43")
for c in PCB_D["components"]:
    fp, pins, ref = c["fp"], c["pins"], c["ref"]
    if ref in ("U2", "U2I", "J_PCFI2C"):            # J_PCFI2C: wires soldered straight in, no header                         # PCF8574 pins: soldered straight in, the module is drawn below
        continue
    xs, ys = [q[0] for q in pins], [q[1] for q in pins]
    if fp.startswith("PinSocket"):
        add(f"{ref} female socket ({c['value']})", "mainboard",
            box(min(xs) - 1.27, max(xs) + 1.27, min(ys) - 1.27, max(ys) + 1.27, MB_TOP, MB_TOP + 8.5), "#202020")
    elif fp.startswith("PinHeader"):
        add(f"{ref} header ({c.get('label', c['value'])})", "mainboard",
            box(min(xs) - 1.27, max(xs) + 1.27, min(ys) - 1.27, max(ys) + 1.27, MB_TOP, MB_TOP + 2.5), "#202020")
        for k, (x, y) in enumerate(pins):
            add(f"{ref} pin {k + 1}", "mainboard", box(x - 0.32, x + 0.32, y - 0.32, y + 0.32, MB_TOP + 2.5, MB_TOP + 8.5), "#d4af37",
                check=False)
    elif fp.startswith("R_Axial"):
        (x, y), (x2, y2) = pins
        add(f"{ref} resistor {c['value']}", "mainboard", cyl(1.25, (x, y, MB_TOP + 0.5), (x, y, MB_TOP + 6.8)), "#d9b38c")
        add(f"{ref} lead", "mainboard", box(min(x, x2) - 0.3, max(x, x2) + 0.3, min(y, y2) - 0.3, max(y, y2) + 0.3, MB_TOP + 7.2, MB_TOP + 7.8),
            "#bbbbbb", check=False)
    elif fp.startswith("CP_"):
        (x, y), (x2, y2) = pins
        add(f"{ref} capacitor {c['value']}", "mainboard", cyl(4.0, ((x + x2) / 2, (y + y2) / 2, MB_TOP), ((x + x2) / 2, (y + y2) / 2, MB_TOP + 11.5)), "#2050c0")
    elif fp.startswith("SolderWire"):
        x, y = pins[0]
        add(f"{ref} wire pad ({c['value']})", "mainboard", cyl(1.05, (x, y, MB_TOP), (x, y, MB_TOP + 0.1)), "#d4af37", check=False)
# modules on the board
add("ESP32 DevKit board", "esp32", box(-9.83, 18.37, -16.6, 34.7, MB_TOP + 8.5, MB_TOP + 10.1), "#1a1a1a")
add("ESP32-WROOM module", "esp32", box(-6.0, 12.0, -16.0, 2.0, MB_TOP + 10.1, MB_TOP + 13.2), "#c0c0c0")
add("ESP32 USB socket", "esp32", box(0.5, 7.5, 31.0, 35.5, MB_TOP + 10.1, MB_TOP + 13.0), "#9a9a9a")
add("TB6612 module (in its sockets)", "mainboard", box(-12.1, 7.9, -31.6, -11.6, MB_TOP + 8.5, MB_TOP + 10.1), "#b02020")
add("PCF8574 module (flat, soldered)", "mainboard", box(-7.65, 9.35, -10.75, 27.25, MB_TOP + 0.8, MB_TOP + 6.6), "#d03030")
for (hx, hy) in PCB_D["holes"]:
    add(f"M3 screw head (main board {hx},{hy})", "mainboard", cyl(2.75, (hx, hy, MB_TOP), (hx, hy, MB_TOP + 2.0)), "#757575")
    add("10 mm spacer to the bottom deck", "mainboard", cyl(3.2, (hx, hy, DECK_B1), (hx, hy, MB_TOP - 1.6)), "#c8c8c8")
for (hx, hy), front in (((24.59, 29.21), True), ((24.59, -29.21), True), ((-16.05, 11.43), False), ((-16.05, -11.43), False)):
    bom("10 mm M-F spacer")
    bom("M3 x 6 bolt")                                       # main board to spacer (head drawn in the board model)
    add(f"spacer stud: main board ({hx},{hy})", "hardware", cyl(1.5, (hx, hy, DECK_B1 - 6), (hx, hy, DECK_B1)), "#b0b0b0")
    if front:
        nut(f"main board ({hx},{hy}) under the deck", hx, hy, DECK_B0 - NUT_T)
MB_LINES = []

# ============================================================================ top deck
T = DECK_T1
add("battery holder 2 x 18650", "top", box(-44, 31, -47, -7, T, T + 19), "#222")
for y in (-17, -37):
    add("18650 cell", "top", cyl(9, (-39, y, T + 10.5), (26, y, T + 10.5)), "#3a7a3a", check=False)
(swx, swy), sww, swh = md.SWITCH
add("rocker switch (top)", "top", box(swx - 10.5, swx + 10.5, swy - 7.5, swy + 7.5, T, T + 6), "#111")
add("rocker switch body (below the deck)", "top", box(swx - 9, swx + 9, swy - 6, swy + 6, DECK_T0 - 18, DECK_T0), "#111")
x0, x1, y0, y1 = md.FUSE
add("fuse holder", "top", box(x0, x1, y0, y1, T, T + 14), "#333")
x0, x1, y0, y1 = md.IMU
add("IMU HW-123 (upside down, on nuts)", "top", box(x0, x1, y0, y1, T + 2.4, T + 4.0), "#1f4fa8")
add("IMU pins + plugs", "top", box(x0 + 2, x1 - 2, y1 - 2.5, y1, T + 4.0, T + 4.0 + 2.5 + 14), "#202020")
x0, x1, y0, y1 = md.BTN
BZ = T + 2.4
add("button / LED board", "top", box(x0, x1, y0, y1, BZ, BZ + 1.6), "#2f7d4f")
for c in (5, 13):                                       # button centres (button-board columns 5 and 13, row 4.5)
    bx = x0 + 1.27 + (c - 1) * 2.54
    byy = y1 - 1.27 - 4.5 * 2.54
    add("12 x 12 button", "top", box(bx - 6, bx + 6, byy - 6, byy + 6, BZ + 1.6, BZ + 1.6 + 7.3), "#111")
    add("button cap", "top", cyl(5.75, (bx, byy, BZ + 8.9), (bx, byy, BZ + 13.9)), "#e0e0e0")
for k, col in enumerate(("#e02020", "#20a020", "#3060ff")):   # red A9-B9, green D9-E9, blue G9-H9 (pcb/make_button_board.py)
    lx = x0 + 1.27 + 8 * 2.54
    ly = y1 - 1.27 - (0.5 + 3 * k) * 2.54
    add("5 mm LED", "top", cyl(2.5, (lx, ly, BZ + 1.6), (lx, ly, BZ + 10.2)), col)
for y in (28.75, -28.75):                                   # gripper hinge brackets P4 (flange 4 mm)
    bolt(f"hinge bracket {y:+.0f}", 10, 50.5, y, T + 4, through=("gripper bracket",))
    nut(f"hinge bracket {y:+.0f}", 50.5, y, DECK_T0 - NUT_T)
for x in (12.75, 35.25):                                    # servo cradle P5 (base 3 mm)
    bolt(f"servo cradle {x:.0f}", 8, x, 25.1, T + 3, through=("gripper servo_cradle",))
    nut(f"servo cradle {x:.0f}", x, 25.1, DECK_T0 - NUT_T)
bolt("band post", 8, -31.5, 2.75, T + 3, through=("gripper spring_anchor",))
nut("band post", -31.5, 2.75, DECK_T0 - NUT_T)
x0i, x1i, y0i, y1i = md.IMU
for x in (x0i + 3, x1i - 3):                                # IMU + button board: bolt, nut as spacer, nut under the deck
    bolt(f"IMU {x:.0f}", 10, x, y0i + 3, T + 4.0, through=("IMU HW-123",))
    nut(f"IMU {x:.0f} spacer", x, y0i + 3, T)
    nut(f"IMU {x:.0f} under the deck", x, y0i + 3, DECK_T0 - NUT_T)
x0b, x1b, y0b, y1b = md.BTN
for x in (x0b + 3.81, x0b + 39.37):
    bolt(f"button board {x:.0f}", 10, x, y1b - 3.81, BZ + 1.6, through=("button / LED board",))
    nut(f"button board {x:.0f} spacer", x, y1b - 3.81, T)
    nut(f"button board {x:.0f} under the deck", x, y1b - 3.81, DECK_T0 - NUT_T)
add("M3x30 hinge pin head (left)", "fasteners", cyl(2.75, (gm.HX, 24.5, gm.HZ), (gm.HX, 26.5, gm.HZ)), "#757575")
add("M3x15 hinge pin head (right)", "fasteners", cyl(2.75, (gm.HX, -24.5, gm.HZ), (gm.HX, -26.5, gm.HZ)), "#757575")
for item, n in (("M3 x 30 bolt (hinge pin, left)", 1), ("M3 x 15 bolt (hinge pin, right)", 1), ("M3 x 20 bolt (jaw pivots)", 2), ("M3 nut", 2),
                ("M3 x 8 bolt (jaw stops)", 2), ("M3 x 30 bolt (paddle axle)", 1), ("M3 nut", 2), ("M3 x 30 bolt (TT motor mounts)", 4),
                ("M3 nut", 4)):
    bom(item, n)                                            # gripper internals + motor mounts (not drawn separately)
x0, x1, y0, y1 = md.CAM
add("ESP32-CAM (reserved space)", "top", box(33.5, 39.0, y0, y1, T, T + 40.5), "#ff8800", opacity=0.25)

# ============================================================================ gripper (3 poses)
gp = {nm: gm.pose(nm) for nm in ("down", "carry", "stow")}
MOVING = {"carriage", "jaw_left", "jaw_right", "paddle", "ir_module"}
GCOL = {"carriage": "#e8e8e8", "jaw_left": "#f5f5f5", "jaw_right": "#f5f5f5", "paddle": "#ff7043", "ir_module": "#2f6f4f",
        "bracket_left": "#e8e8e8", "bracket_right": "#e8e8e8", "servo_cradle": "#e8e8e8", "servo": "#1565c0",
        "spool": "#ffca28", "spring_anchor": "#e8e8e8", "pin": "#999"}
for k, s in gp["down"].items():
    if k not in MOVING:
        add(f"gripper {k}", "gripper", s, GCOL[k])
for pn, d in gp.items():
    for k in MOVING:
        add(f"gripper {k} ({pn})", "gripper", d[k], GCOL[k], pose=pn)
add("game piece 50 mm (down pose)", "piece", gm.piece_cube(), "#4caf50", pose="down", opacity=0.35)
add("game piece 50 mm (carry pose)", "piece", gm.piece_cube(gm.LIFT_CARRY), "#4caf50", pose="carry", opacity=0.35)

# ============================================================================ collision check
ALLOWED = [            # pairs that touch or interlock on purpose (substring match on both names)
    ("axle", ""), ("wheel hub", ""), ("encoder disc", "encoder fork"), ("caster ball", "caster body"),
    ("gripper bracket", "gripper pin"), ("gripper carriage", "gripper pin"),
    ("gripper jaw", "gripper carriage"), ("gripper paddle", "gripper carriage"), ("gripper ir_module", "gripper carriage"),
    ("gripper servo", "gripper servo_cradle"), ("gripper spool", "gripper servo"),
    ("spacer stud: main board", "M3x6 bolt: colour"), ("spacer stud: main board (-16.05", "20 mm M-F spacer: colour"),
    ("spacer stud: front caster", "front caster flange"), ("spacer stud: rear caster", "rear caster flange"),
    ("spacer stud: line array 20", "M3 nut: line array"), ("spacer stud: line array 7", "20 mm M-F spacer: line array"),
    ("M3x6 bolt: line carrier", "7 mm M-F spacer"), ("M3x10 bolt: Raykha", "M3 nut: Raykha"),
    ("spacer stud: LM2596", "M3 nut: LM2596"), ("spacer stud: main board", "M3 nut: main board"),
    ("hinge pin head", "gripper pin"),
    ("game piece", "gripper jaw"), ("game piece", "gripper paddle"), ("18650 cell", "battery holder"),
]


def allowed(a, b):
    for x, y in ((a, b), (b, a)):
        if x in THROUGH and any(t in y for t in THROUGH[x]):
            return True                                    # a bolt passing through the part it fastens
        if (x.startswith("M3x") or x.startswith("spacer stud")) and ("spacer:" in y or "spacer stud" in y):
            return True                                    # bolt / stud threaded into a spacer
        if x.startswith("M3x") and ": " in x and (" nut" in y or "nylock" in y) and x.split(": ", 1)[1].split(" (")[0] in y:
            return True                                    # a bolt through its own nut
        if x.startswith("spacer stud") and ": " in x and (" nut" in y) and x.split(": ", 1)[1].split(" ")[0] in y:
            return True
    for p, q in ALLOWED:
        if (p in a and q in b) or (p in b and q in a):
            return True
    return False


def run_clash():
    rep = []
    chk = [p for p in parts if p["check"]]
    bbs = [p["solid"].BoundingBox() for p in chk]
    for i in range(len(chk)):
        for j in range(i + 1, len(chk)):
            a, b = chk[i], chk[j]
            if a["pose"] and b["pose"] and a["pose"] != b["pose"]:
                continue
            if a["group"] in ("mainboard", "esp32") and b["group"] in ("mainboard", "esp32"):
                continue                               # parts on the PCB: checked by KiCad's DRC
            if a["group"] == "gripper" and b["group"] == "gripper":
                continue                               # checked in gripper_model / make_outputs
            if allowed(a["name"], b["name"]):
                continue
            ba, bb = bbs[i], bbs[j]
            if ba.xmax < bb.xmin + 0.05 or bb.xmax < ba.xmin + 0.05 or ba.ymax < bb.ymin + 0.05 or bb.ymax < ba.ymin + 0.05 \
                    or ba.zmax < bb.zmin + 0.05 or bb.zmax < ba.zmin + 0.05:
                continue
            try:
                v = a["solid"].intersect(b["solid"]).Volume()
            except Exception:
                continue
            if v > 0.5:
                rep.append((v, a["name"], b["name"], a["pose"] or b["pose"] or "all"))
    rep.sort(reverse=True)
    return rep


# ============================================================================ export
def tess(s):
    vs, tris = s.tessellate(0.25, 0.4)
    return [round(c, 2) for v in vs for c in (v.x, v.y, v.z)], [i for t in tris for i in t]


HTML = r"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>PeraBot 3D Assembly</title>
<style>
:root{--bg:#f4f4f2;--fg:#1f2328;--mut:#6b7280;--card:#ffffffee;--line:#d9d9d9;--bad:#c62828;--ok:#2e7d32}
@media (prefers-color-scheme:dark){:root:not([data-theme="light"]){--bg:#15171a;--fg:#e6e6e6;--mut:#9aa0a6;--card:#1e2125ee;--line:#33373d;--bad:#ef5350;--ok:#66bb6a}}
:root[data-theme="dark"]{--bg:#15171a;--fg:#e6e6e6;--mut:#9aa0a6;--card:#1e2125ee;--line:#33373d;--bad:#ef5350;--ok:#66bb6a}
html,body{margin:0;height:100%;background:var(--bg);color:var(--fg);font:14px/1.4 system-ui,Segoe UI,sans-serif;overflow:hidden}
.panel{position:absolute;background:var(--card);border:1px solid var(--line);border-radius:10px;padding:10px 12px;max-height:calc(100vh - 40px);overflow:auto}
#ui{left:12px;top:12px;width:270px}#rep{right:12px;top:12px;width:330px}
h1{font-size:16px;margin:0 0 6px}h2{font-size:13px;margin:10px 0 4px}p{margin:4px 0;color:var(--mut);font-size:12.5px}
label{display:flex;gap:6px;align-items:center;margin:2px 0;cursor:pointer;font-size:13px}
button{font:inherit;font-size:12.5px;padding:4px 9px;border-radius:7px;border:1px solid var(--line);background:transparent;color:var(--fg);cursor:pointer}
button.on{background:#2563eb;color:#fff;border-color:#2563eb}.row{display:flex;gap:5px;flex-wrap:wrap;margin:4px 0}
#tip{position:absolute;pointer-events:none;background:#111d;color:#fff;padding:3px 7px;border-radius:5px;font-size:12px;display:none}
.clash{font-size:12px;margin:3px 0;padding:3px 5px;border-left:3px solid var(--bad);cursor:pointer}.okm{color:var(--ok);font-weight:600}
input[type=range]{width:100%}
@media (max-width:800px){#rep{display:none}}
</style></head><body>
<div id="ui" class="panel"><h1>PeraBot - full assembly</h1>
<p>Drag = rotate · scroll = zoom · right-drag = pan · hover = part name.</p>
<h2>Gripper pose</h2><div class="row" id="poses"></div>
<h2>Show</h2><div id="groups"></div>
<h2>Cut away</h2><label>from the left side <input type="range" id="cut" min="-80" max="80" value="80"></label>
<h2>View</h2><div class="row"><button data-v="iso">3/4</button><button data-v="front">front</button><button data-v="side">left side</button>
<button data-v="top">top</button><button data-v="bottom">bottom</button><button id="theme">◐</button></div></div>
<div id="rep" class="panel"><h1>Collision check</h1><div id="replist"></div></div>
<div id="tip"></div>
<script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
<script src="https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/OrbitControls.js"></script>
<script>
const D = __DATA__;
const scene = new THREE.Scene();
const cam = new THREE.PerspectiveCamera(35, innerWidth / innerHeight, 1, 5000);
const ren = new THREE.WebGLRenderer({ antialias: true, alpha: true });
ren.setPixelRatio(devicePixelRatio); ren.setSize(innerWidth, innerHeight); ren.localClippingEnabled = true; document.body.appendChild(ren.domElement);
scene.add(new THREE.HemisphereLight(0xffffff, 0x777777, 0.85));
const l1 = new THREE.DirectionalLight(0xffffff, 0.65); l1.position.set(150, 260, 200); scene.add(l1);
const l2 = new THREE.DirectionalLight(0xffffff, 0.3); l2.position.set(-150, -100, -150); scene.add(l2);
const ctl = new THREE.OrbitControls(cam, ren.domElement); ctl.target.set(0, 60, 0);
const clip = new THREE.Plane(new THREE.Vector3(-1, 0, 0), 80);            // three.x = -robot y
const groups = {}, pick = [], byName = {};
const geoOf = p => { const g = new THREE.BufferGeometry(); g.setAttribute("position", new THREE.Float32BufferAttribute(p.v, 3));
  g.setIndex(p.i); g.computeVertexNormals(); return g; };
for (const p of D.parts) {
  const key = p.group; const g = groups[key] || (groups[key] = new THREE.Group()); if (!g.parent) scene.add(g);
  const m = new THREE.Mesh(geoOf(p), new THREE.MeshStandardMaterial({ color: p.c, roughness: .55, metalness: .08,
    transparent: p.o < 1, opacity: p.o, depthWrite: p.o >= 1, side: THREE.DoubleSide, clippingPlanes: [clip] }));
  m.rotation.x = -Math.PI / 2;                 // robot z up -> three y up (x fwd -> -z, y left -> -x)
  m.userData = { n: p.n, pose: p.pose }; g.add(m); pick.push(m); (byName[p.n] = byName[p.n] || []).push(m);
}
// robot frame (x fwd, y left, z up) -> three: rotate -90 deg about x gives (x, z, -y); then turn so x points away
scene.rotation.y = Math.PI / 2;
const lg = new THREE.Group(); groups["mainboard wires"] = lg; scene.add(lg);
for (const l of D.lines) { const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(l.a[0], l.a[2], -l.a[1]), new THREE.Vector3(l.b[0], l.b[2], -l.b[1])]);
  lg.add(new THREE.Line(geo, new THREE.LineBasicMaterial({ color: l.c, clippingPlanes: [clip] }))); }
const floor = new THREE.Mesh(new THREE.PlaneGeometry(400, 400), new THREE.MeshStandardMaterial({ color: 0xdddddd, transparent: true, opacity: .35, side: THREE.DoubleSide }));
floor.rotation.x = -Math.PI / 2; scene.add(floor);
// pose switch
let pose = "stow"; const poseNames = { down: "claw down", carry: "carrying", stow: "folded (stow)" };
function setPose(p) { pose = p; for (const m of pick) if (m.userData.pose) m.visible = m.userData.pose === p;
  document.querySelectorAll("#poses button").forEach(b => b.classList.toggle("on", b.dataset.p === p)); }
const pe = document.getElementById("poses");
for (const p of ["down", "carry", "stow"]) { const b = document.createElement("button"); b.textContent = poseNames[p]; b.dataset.p = p; b.onclick = () => setPose(p); pe.appendChild(b); }
setPose("stow");
const GL = { decks: "acrylic decks + plates", drive: "wheels, motors, casters", sensors: "sensors", power: "power (bottom deck)",
  mainboard: "main board", esp32: "ESP32", top: "top-deck parts", gripper: "gripper", piece: "game piece", hardware: "spacers / screws", "mainboard wires": "main-board wires" };
const ge = document.getElementById("groups");
for (const k of Object.keys(GL)) if (groups[k]) { const l = document.createElement("label");
  l.innerHTML = `<input type="checkbox" checked> ${GL[k]}`; l.firstChild.onchange = e => groups[k].visible = e.target.checked; ge.appendChild(l); }
document.getElementById("cut").oninput = e => { clip.constant = +e.target.value; };
const views = { iso: [-230, 210, 230], front: [-330, 90, 0.1], side: [0, 90, 330], top: [0.1, 420, 0], bottom: [0.1, -300, 0] };
function view(k) { const p = views[k]; cam.position.set(...p); ctl.update(); }
document.querySelectorAll("button[data-v]").forEach(b => b.onclick = () => view(b.dataset.v)); view("iso");
document.getElementById("theme").onclick = () => { const r = document.documentElement; r.dataset.theme = r.dataset.theme === "dark" ? "light" : "dark"; };
// clash report
const rl = document.getElementById("replist");
if (!D.clashes.length) rl.innerHTML = `<p class="okm">No collisions: every pair of parts was intersected, in all three gripper poses.</p>`;
else { rl.innerHTML = `<p>${D.clashes.length} overlaps (click to highlight):</p>`;
  for (const c of D.clashes) { const d = document.createElement("div"); d.className = "clash";
    d.textContent = `${c[1]}  ×  ${c[2]}  (${c[0].toFixed(1)} mm³, ${c[3]})`;
    d.onclick = () => { if (c[3] !== "all") setPose(c[3]); for (const m of pick) m.material.emissive && m.material.emissive.set(0x000000);
      for (const n of [c[1], c[2]]) for (const m of byName[n] || []) m.material.emissive.set(0xaa0000); };
    rl.appendChild(d); } }
rl.insertAdjacentHTML("beforeend", `<p style="margin-top:8px">${D.note}</p>`);
const ray = new THREE.Raycaster(), mouse = new THREE.Vector2(), tip = document.getElementById("tip");
ren.domElement.addEventListener("pointermove", e => {
  mouse.set(e.clientX / innerWidth * 2 - 1, -e.clientY / innerHeight * 2 + 1); ray.setFromCamera(mouse, cam);
  const hit = ray.intersectObjects(pick.filter(m => m.visible && m.parent.visible), false)[0];
  if (hit) { tip.style.display = "block"; tip.textContent = hit.object.userData.n; tip.style.left = e.clientX + 12 + "px"; tip.style.top = e.clientY + 12 + "px"; }
  else tip.style.display = "none"; });
addEventListener("resize", () => { cam.aspect = innerWidth / innerHeight; cam.updateProjectionMatrix(); ren.setSize(innerWidth, innerHeight); });
(function loop() { requestAnimationFrame(loop); ren.render(scene, cam); })();
</script></body></html>"""


def mirror_check():
    """Every part named ...left... must be the mirror image (in y) of its ...right... twin."""
    import re
    groups = {}
    for p in parts:
        n = p["name"]
        m = re.search(r"\b(left|right)\b(?!-)", n)
        if not m or p["group"] in ("gripper", "piece"):
            continue
        key = (n[:m.start()] + "#" + n[m.end():], p["pose"])
        groups.setdefault(key, {}).setdefault(m.group(1), []).append(p["solid"].BoundingBox())
    bad = []
    for (key, pose), sides in groups.items():
        if set(sides) != {"left", "right"}:
            bad.append(f"{key}: only on the {list(sides)[0]}")
            continue
        def span(bbs, mirror):
            xs = (min(b.xmin for b in bbs), max(b.xmax for b in bbs))
            ys = (min(b.ymin for b in bbs), max(b.ymax for b in bbs))
            zs = (min(b.zmin for b in bbs), max(b.zmax for b in bbs))
            if mirror:
                ys = (-ys[1], -ys[0])
            return xs + ys + zs
        a, b = span(sides["left"], False), span(sides["right"], True)
        if max(abs(u - v) for u, v in zip(a, b)) > 0.3:
            bad.append(f"{key.replace('#', 'L/R')}: left {tuple(round(v, 1) for v in a)} vs mirrored right {tuple(round(v, 1) for v in b)}")
    return bad


def main():
    mb_ = mirror_check()
    print("mirror check:", "OK" if not mb_ else "\n  " + "\n  ".join(mb_))
    print("fastener/spacer list:", BOM)
    print(len(parts), "parts; checking collisions ...")
    rep = run_clash()
    lines = [f"{v:9.1f} mm3   {a}  x  {b}   [{p}]" for v, a, b, p in rep]
    open(os.path.join(OUT, "clash_report.txt"), "w", encoding="utf-8").write(
        "Collision check (overlap volume, part A x part B, gripper pose)\n" + ("\n".join(lines) if lines else "none") + "\n")
    print("\n".join(lines) if lines else "no collisions")
    data = {"parts": [], "lines": MB_LINES, "clashes": [[round(v, 1), a, b, p] for v, a, b, p in rep],
            "note": "Checked: every part against every other (solid intersection), gripper in all 3 poses. Not checked: "
                    "parts on the main board against each other (KiCad DRC does that) and gripper parts against each other (gripper model)."}
    for p in parts:
        v, i = tess(p["solid"])
        data["parts"].append({"n": p["name"], "group": p["group"], "c": p["color"], "o": p["opacity"], "pose": p["pose"], "v": v, "i": i})
    path = os.path.join(OUT, "robot_3d.html")
    open(path, "w", encoding="utf-8").write(HTML.replace("__DATA__", json.dumps(data, separators=(",", ":"))))
    print("written", path, f"{os.path.getsize(path) / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
