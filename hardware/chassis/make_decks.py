"""Laser-cut acrylic chassis parts for the PeraBot (replaces the kit decks).

    python make_decks.py              (needs matplotlib + numpy)

Writes into out/view/ (checking only - the laser files come from make_sheet_12x12.py -> out/cut/):
  parts_1to1_print_check.pdf   every part at 1:1 on A4 (print at 100 %, check the 100 mm bar) + the deck layouts
  layout_bottom_deck.png       where each part sits on the bottom deck
  layout_top_deck.png          the same for the top deck

Robot frame (same as protos/PeraBotPhysical.proto): x forward, y left, mm, origin under the axle
centre. Deck heights: bottom deck underside 43.5 mm above the floor, top surface 46.5; the
38 mm standoffs (30 mm F-F + 8 mm M-F, 2026-12-04) put the top deck underside at 83.5.

After the coupons are cut, set the four FIT values below to the sizes that fitted best and
run this script again before cutting the decks.
"""

import math
import os

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.path import Path

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)

# ----------------------------------------------------------------------------- FIT (coupon results 2026-11-24, sheet 2.0 mm: all fitted at the smallest size; motor 3.0 rattled -> 2.9)
SLOT_TAB = 2.0      # slot width for a 2 mm plate tab   (coupon: 2.0 / 2.1 / 2.2)
SLOT_MOTOR = 2.9    # kit T-bracket slot width          (coupon: 3.0 / 3.1 / 3.2)
HOLE_M3 = 3.2       # M3 clearance hole                 (coupon: 3.2 / 3.4 / 3.6)
HOLE_SONAR = 16.0   # HC-SR04 transducer hole           (coupon: 16.0 / 16.2 / 16.4)

# ----------------------------------------------------------------------------- geometry
R_DECK = 65.0
NOTCH_Y, NOTCH_X = 45.0, 39.0       # wheel notches: |y| >= 45, |x| <= 39
DECK_T, PLATE_T = 2.0, 2.0          # only 2 mm acrylic available (2026-11-23): bottom deck is 2 mm too
GAP = 38.0                          # bottom deck top -> top deck underside (30 mm F-F + 8 mm M-F spacer: room for the jumper plugs)
FC_X = 30.5                         # front caster centre (30.5: 1.8 mm from the line-array header), flange LENGTHWISE (holes at FC_X +- 19.5, y 0)
# main board = 70 x 50 perfboard (24 x 18 holes A..X x 1..18, 2.54 pitch), x -22..28, y +-35. Its own
# corner holes are only 2 mm (M2, unobtainable), so four GRID holes are drilled out to 3.2 mm and it
# sits on the four 10 mm M-F M3 spacers already owned (M3 x 6 from the top):
#   front: columns A and X, row nearest the front edge -> (24.59, +-29.21), nut under the deck
#   rear:  columns H and Q, 2nd row from the rear edge -> (-16.05, +-11.43); inboard because the
#          motors sit under |y| > 22.5. The spacer's stud screws into the colour-sensor 20+10 mm M-F stack.
MB_FRONT, MB_REAR = (24.59, 29.21), (-16.05, 11.43)
# ToF (GYUL53L0X, 13 x 10.5, one M3 hole 2.5 mm from two edges): one 2 mm plate per side under the deck,
# facing 40 deg outward. Plate mid-plane through TOF_C, plate u axis along (-sin40, cos40).
TOF_C, TOF_A = (34.0, 35.0), 40.0
TOF_TABS = [(-6.5, -1.0)]                 # u range of the tab (kept clear of the side-sonar slot)
LA_FRONT, LA_DEPTH, LA_W = 81.0, 25.0, 78.5     # Raykha S8 board: x 56..81 (gripper paddle at 82), y +-39.25


# ============================================================================ primitives
class Part:
    """Closed outline (list of segments) + internal cuts + optional engrave lines."""

    def __init__(self, name):
        self.name = name
        self.outline = []       # ('L', p0, p1) | ('A', c, r, a0_deg, a1_deg) counter-clockwise
        self.cuts = []          # (label, kind, data): kind 'circle' (c, r) | 'poly' [pts] | 'slot' (p0, p1, w)
        self.engrave = []       # list of polylines


def rect_pts(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def add_rect(part, label, x0, y0, x1, y1):
    part.cuts.append((label, "poly", rect_pts(min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))))


def add_hole(part, label, x, y, d=None):
    part.cuts.append((label, "circle", ((x, y), (d or HOLE_M3) / 2)))


def add_segs(part, label, segs):
    part.cuts.append((label, "segs", segs))


def add_slot(part, label, p0, p1, w):
    part.cuts.append((label, "slot", (p0, p1, w)))


# ----------------------------------------------------------------------------- engraved text
# single-stroke font (one laser line per stroke, legible at 2.5 mm): glyph box 1 wide x 2 tall
GLYPHS = {
    "0": [[(0, 0), (1, 0), (1, 2), (0, 2), (0, 0)]],
    "1": [[(0.5, 0), (0.5, 2), (0.2, 1.7)]],
    "2": [[(0, 2), (1, 2), (1, 1), (0, 1), (0, 0), (1, 0)]],
    "3": [[(0, 2), (1, 2), (1, 0), (0, 0)], [(0, 1), (1, 1)]],
    "4": [[(0, 2), (0, 1), (1, 1)], [(1, 2), (1, 0)]],
    "5": [[(1, 2), (0, 2), (0, 1), (1, 1), (1, 0), (0, 0)]],
    "6": [[(1, 2), (0, 2), (0, 0), (1, 0), (1, 1), (0, 1)]],
    "7": [[(0, 2), (1, 2), (1, 0)]],
    "8": [[(0, 0), (1, 0), (1, 2), (0, 2), (0, 0)], [(0, 1), (1, 1)]],
    "9": [[(1, 1), (0, 1), (0, 2), (1, 2), (1, 0), (0, 0)]],
    ".": [[(0.1, 0), (0.4, 0), (0.4, 0.3), (0.1, 0.3), (0.1, 0)]],
    "x": [[(0, 0), (1, 1.2)], [(0, 1.2), (1, 0)]],
    "A": [[(0, 0), (0, 1.5), (0.5, 2), (1, 1.5), (1, 0)], [(0, 1), (1, 1)]],
    "B": [[(0, 1), (0.75, 1), (1, 1.25), (1, 1.75), (0.75, 2), (0, 2), (0, 0), (0.75, 0), (1, 0.25), (1, 0.75), (0.75, 1)]],
}
ADVANCE = {".": 0.5}


def text_width(t, h):
    k = h / 2
    return sum(ADVANCE.get(c, 1.0) * k for c in t) + 0.45 * k * (len(t) - 1)


def engrave_text(part, t, xc, y0, h=2.5):
    """Engrave t centred on x = xc with its baseline at y0 (h = capital height in mm)."""
    k = h / 2
    x = xc - text_width(t, h) / 2
    for c in t:
        for stroke in GLYPHS[c]:
            part.engrave.append([(x + u * k, y0 + v * k) for u, v in stroke])
        x += ADVANCE.get(c, 1.0) * k + 0.45 * k


def poly_outline(pts):
    return [("L", pts[i], pts[(i + 1) % len(pts)]) for i in range(len(pts))]


def seg_points(seg, step=0.5):
    if seg[0] == "L":
        (x0, y0), (x1, y1) = seg[1], seg[2]
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step) + 1)
        return [(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t) for t in np.linspace(0, 1, n)]
    _, (cx, cy), r, a0, a1 = seg
    if a1 < a0:
        a1 += 360
    n = max(4, int(math.radians(a1 - a0) * r / step) + 1)
    return [(cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a))) for a in np.linspace(a0, a1, n)]


def cut_points(kind, data, step=0.4):
    if kind == "circle":
        (cx, cy), r = data
        n = max(24, int(2 * math.pi * r / step))
        return [(cx + r * math.cos(t), cy + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, n, endpoint=False)]
    if kind == "poly":
        pts = []
        for s in poly_outline(data):
            pts += seg_points(s, step)
        return pts
    if kind == "segs":
        return [p for s in data for p in seg_points(s, step)]
    return [p for s in slot_segments(*data) for p in seg_points(s, step)]


def slot_segments(p0, p1, w):
    (x0, y0), (x1, y1) = p0, p1
    a = math.degrees(math.atan2(y1 - y0, x1 - x0))
    nx, ny = -math.sin(math.radians(a)) * w / 2, math.cos(math.radians(a)) * w / 2
    return [("L", (x0 - nx, y0 - ny), (x1 - nx, y1 - ny)),
            ("A", (x1, y1), w / 2, a - 90, a + 90),
            ("L", (x1 + nx, y1 + ny), (x0 + nx, y0 + ny)),
            ("A", (x0, y0), w / 2, a + 90, a + 270)]


def all_segments(part):
    """Every cut as a segment list (circles stay circles)."""
    segs = list(part.outline)
    circles = []
    for _, kind, data in part.cuts:
        if kind == "circle":
            circles.append(data)
        elif kind == "poly":
            segs += poly_outline(data)
        elif kind == "segs":
            segs += data
        else:
            segs += slot_segments(*data)
    return segs, circles


# ============================================================================ parts
def bottom_deck():
    d = Part("bottom deck (2 mm)")
    ax = math.degrees(math.atan2(math.sqrt(R_DECK ** 2 - NOTCH_X ** 2), NOTCH_X))   # 53.13
    yc = math.sqrt(R_DECK ** 2 - NOTCH_X ** 2)
    s = SLOT_MOTOR
    o = [("A", (0, 0), R_DECK, -ax, ax)]
    # left notch (y > 0) with the open outer motor slot, running from +x to -x
    o += poly_chain([(NOTCH_X, yc), (NOTCH_X, NOTCH_Y), (-14, NOTCH_Y), (-14, NOTCH_Y - s), (-26, NOTCH_Y - s),
                     (-26, NOTCH_Y), (-NOTCH_X, NOTCH_Y), (-NOTCH_X, yc)])
    o += [("A", (0, 0), R_DECK, 180 - ax, 180 + ax)]
    o += poly_chain([(-NOTCH_X, -yc), (-NOTCH_X, -NOTCH_Y), (-26, -NOTCH_Y), (-26, -NOTCH_Y + s), (-14, -NOTCH_Y + s),
                     (-14, -NOTCH_Y), (NOTCH_X, -NOTCH_Y), (NOTCH_X, -yc)])
    d.outline = o

    for sy in (1, -1):
        side = "L" if sy > 0 else "R"
        add_rect(d, f"motor inner slot {side}", -26, sy * 20, -14, sy * (20 + s))
        add_rect(d, f"encoder window {side}", -7.5, sy * 8, 7.5, sy * 23)
        add_slot(d, f"encoder screw {side}", (20.5, sy * 14.5), (20.5, sy * 16.5), HOLE_M3)   # +-1 mm to centre the fork on the disc
        # 4-pin plug 10.2 wide; starts ~3 mm inside the board end (the pins bend over the header
        # plastic, not at the edge), so the relief reaches back to x 24.5 (2.3 mm web to the screw slot); 23.5 long for a 12-14 mm plug + the wire bend, 14 wide for the 10.2 mm plug +-1 mm screw-slot shift + margin
        add_rect(d, f"encoder plug relief {side}", 24.5, sy * 8.5, 48, sy * 22.5)
        add_hole(d, f"standoff front {side}", 42, sy * 27)
        add_hole(d, f"standoff rear {side}", -48, sy * 12)
        add_hole(d, f"perfboard front {side}", MB_FRONT[0], sy * MB_FRONT[1])
        add_hole(d, f"perfboard rear + colour sensor {side}", MB_REAR[0], sy * MB_REAR[1])
        add_hole(d, f"line-array hanger {side}", 53, sy * 30)
        for k, (u0, u1) in enumerate(TOF_TABS):
            d.cuts.append((f"ToF tab {k} {side}", "poly", tof_slot(sy, u0 - 0.1, u1 + 0.1)))
        wx, wy = tof_pt(sy, -3.0, -6.0)
        add_hole(d, f"ToF wire hole {side}", wx, wy, 5.0)
        # 2 mm sonar plate tab slots (tabs 10 / 7 mm long, slot 0.2 longer)
        add_rect(d, f"front sonar tab {side}", SONAR_FX, sy * 5.9, SONAR_FX + SLOT_TAB, sy * 16.1)
        add_rect(d, f"rear sonar tab {side}", -58 - SLOT_TAB, sy * 5.9, -58, sy * 16.1)
        add_rect(d, f"side sonar tab A {side}", 29.4, sy * 37, 36.6, sy * (37 + SLOT_TAB))
        add_rect(d, f"side sonar tab B {side}", 40.9, sy * 37, 48.1, sy * (37 + SLOT_TAB))
    add_hole(d, "front caster rear", FC_X - 19.5, 0)            # front caster turned lengthwise
    add_hole(d, "front caster front", FC_X + 19.5, 0)
    add_rect(d, "colour-sensor wire hole", -11, -3, -4, 3)       # TCS header plugs come straight up here
    add_hole(d, "rear caster front", -15.5, 0)
    add_hole(d, "rear caster rear", -54.5, 0)
    add_hole(d, "LM2596 front", -25.25, 7.5, 3.6)
    add_hole(d, "LM2596 rear", -41.75, -23.5, 3.6)
    add_rect(d, "wire pass-through", 30, -4, 42, 4)
    # engrave: arrow pointing forward + "T" (top face) mark
    d.engrave = [[(22, -3), (28, 0), (22, 3)], [(28, 0), (19, 0)],
                 [(17, -3), (17, 3)], [(17, 0), (15, 0)]]
    return d


def tof_pt(sy, u, p):
    """Robot-frame point on the ToF plate line: u along the plate, p out of it (+ = outward)."""
    a = math.radians(TOF_A)
    cx, cy = TOF_C
    return (cx - u * math.sin(a) + p * math.cos(a), sy * (cy + u * math.cos(a) + p * math.sin(a)))


def tof_slot(sy, u0, u1):
    h = SLOT_TAB / 2
    return [tof_pt(sy, u0, -h), tof_pt(sy, u1, -h), tof_pt(sy, u1, h), tof_pt(sy, u0, h)]


def tof_plate():
    """2 mm plate a VL53L0X board hangs on (left and right identical). Local frame: u along the plate,
    v up, v = 0 at the deck underside; tabs go 2 mm up into the deck (glue them). Board 13 x 10.5
    sits on the OUTER face (about 1 mm off centre), top edge at v -1.5, held by one M3 x 10 through its hole with a
    nut between board and plate as a spacer (room for the soldered wires). Both holes are cut so the
    same plate works on either side; chip ends up ~8 mm below the deck (z ~35)."""
    p = Part("ToF plate (2 mm)")
    pts = [(-7, 0)]
    for u0, u1 in TOF_TABS:
        pts += [(u0, 0), (u0, DECK_T), (u1, DECK_T), (u1, 0)]
    pts += [(7, 0), (7, -13.5), (-7, -13.5)]
    p.outline = poly_outline(pts)
    for su in (1, -1):
        add_hole(p, f"ToF screw {su:+d}", su * 3.0, -4.0)
    return p


def poly_chain(pts):
    return [("L", pts[i], pts[i + 1]) for i in range(len(pts) - 1)]


def ring(name, od, idia):
    p = Part(name)
    p.outline = [("A", (0, 0), od / 2, 0, 360)]
    add_hole(p, "bore", 0, 0, idia)
    return p


def sonar_plate(name, tabs):
    """2 mm plate the HC-SR04 sits behind. Local frame: u along the plate (0 = sonar centre),
    v up, v = 0 on the bottom deck's top surface. Bottom tabs go DECK_T (2 mm) into the bottom deck,
    top tabs 2 mm into the top deck."""
    p = Part(name)
    u0, u1 = -24.0, 24.0
    pts = [(u0, 0)]
    for a, b in sorted(tabs):
        pts += [(a, 0), (a, -DECK_T), (b, -DECK_T), (b, 0)]
    pts += [(u1, 0), (u1, GAP)]
    for a, b in sorted(tabs, reverse=True):
        pts += [(b, GAP), (b, GAP + PLATE_T), (a, GAP + PLATE_T), (a, GAP)]
    pts += [(u0, GAP)]
    p.outline = poly_outline(pts)
    add_segs(p, "transducers + crystal", transducer_cutout())
    for su in (1, -1):
        add_hole(p, f"tie low {su:+d}", su * 20.75, 6.25, 2.2)
        add_hole(p, f"tie high {su:+d}", su * 20.75, 22.75, 2.2)
    return p


SONAR_FX = 55.0     # front sonar plate x 55..57 (was 58..60: the gripper carriage clipped the transducers, claw down)
XTAL_W, XTAL_V0, XTAL_V1 = 13.0, 4.0, 12.0    # crystal window; sonars mount header-UP, so the crystal is low


def transducer_cutout(c=13.0, vc=14.5):
    """One cut: both transducer holes joined by a window for the crystal oscillator, which sits on
    the FRONT of the HC-SR04 between the transducers, near the edge opposite the header. The sonars
    mount header-UP (pins bent inward, plug under the top deck), so the crystal is near the bottom
    (board v 4.5..24.5). Built for the window above the holes, then mirrored about v = vc."""
    r, h = HOLE_SONAR / 2, XTAL_W / 2
    a, b = 2 * vc - XTAL_V1, 2 * vc - XTAL_V0
    v1 = vc + math.sqrt(r * r - (c - h) ** 2)          # rect side meets circle
    u0 = c - math.sqrt(r * r - (a - vc) ** 2)          # rect bottom meets circle (inner side)
    tL1 = math.degrees(math.atan2(v1 - vc, -h + c))
    tL0 = math.degrees(math.atan2(a - vc, -u0 + c))
    tR0 = math.degrees(math.atan2(a - vc, u0 - c))
    tR1 = math.degrees(math.atan2(v1 - vc, h - c))
    up = [("L", (h, b), (-h, b)), ("L", (-h, b), (-h, v1)),
          ("A", (-c, vc), r, tL1, tL0 + 360),
          ("L", (-u0, a), (u0, a)),
          ("A", (c, vc), r, tR0, tR1 + 360),
          ("L", (h, v1), (h, b))]
    # mirror about v = vc so the window ends up BELOW the holes, at v XTAL_V0..XTAL_V1 (found by the
    # 3-D collision check: before this fix the window was cut at the top, away from the crystal)
    m = lambda p: (p[0], 2 * vc - p[1])
    return [("L", m(s[1]), m(s[2])) if s[0] == "L" else ("A", m(s[1]), s[2], -s[4], -s[3]) for s in up]


def colour_carrier():
    """2 mm plate the TCS34725 hangs under, robot frame (top view). Hangs from the main-board rear holes
    MB_REAR: the main board's 10 mm M-F spacer stud goes down through the deck into a 20 mm M-F + 10 mm M-F stack below. Sensor 20 x 20 at x -10..10 (chip under the axle), screwed under the plate
    with 2 x M2.5 at its front holes (8, +-8); its header (rear edge, x ~-8) pokes up through the
    slot and straight on through the deck's colour-sensor wire hole."""
    p = Part("colour-sensor carrier (2 mm)")
    # notch at the rear centre keeps clear of the rear caster dome
    p.outline = poly_outline([(-20, -15.5), (14, -15.5), (14, 15.5), (-20, 15.5), (-20, 7), (-17, 7),
                              (-17, -7), (-20, -7)])
    for sy in (1, -1):
        add_hole(p, f"hanger {sy:+d}", MB_REAR[0], sy * MB_REAR[1])
        add_hole(p, f"TCS screw {sy:+d}", 10, sy * 8, 2.7)   # sensor x -8..12 (2 mm forward: plugs clear the rear caster)
    add_rect(p, "header slot", -7.5, -10, -4.5, 10)
    p.engrave = [[(3, -3), (3, 3)], [(3, 0), (-1, 0)]]          # "T" = top face, bar towards the front
    return p


def line_carrier():
    """2 mm U-plate the Raykha S8 hangs under, robot frame (top view). Hangs from deck holes (53, +-30)
    on 28 mm of spacers (20 + 8 mm M-F). The array's own M3 screws (holes ~3 mm from the ends,
    ~14 mm behind the sensor edge) come up through 4 mm wide slots (x 65.5..68.5, so the hole
    position need not be exact), with the nut already on them acting as a 2.4 mm spacer. Open behind
    x 61.5 so the 18-pin header (pin row 3 mm from the rear edge -> x 59) stays free. One trimpot,
    10 mm from the short edge and 5 mm from the rear edge -> (61, -29.25); both sides get a hole."""
    p = Part("line-array carrier (2 mm)")
    p.outline = poly_outline([(49, -34), (61.5, -34), (61.5, -41), (73, -41), (73, 41), (61.5, 41), (61.5, 34),
                              (49, 34), (49, 24.5), (61.5, 24.5), (61.5, -24.5), (49, -24.5)])
    for sy in (1, -1):
        add_hole(p, f"hanger {sy:+d}", 53, sy * 30)
        add_slot(p, f"array screw {sy:+d}", (65.5, sy * 36), (68.5, sy * 36), 4.0)
        add_hole(p, f"trimpot access {sy:+d}", 61, sy * 29.25, 5.0)
    p.engrave = [[(70, -3), (70, 3)], [(70, 0), (66, 0)]]
    return p


FRONT_TABS = [(-16, -6), (6, 16)]          # plate u = robot y (front/rear plates)
SIDE_TABS = [(-23, -16), (-11.5, -4.5)]      # plate u = robot x - 52.5: tabs at x 29.5..36.5, 41..48


def coupon():
    """The one fit-test coupon (everything is 2 mm now), 124 x 50. Each size is engraved next to its cut.
    Bottom row: rocker cut-outs, kit motor-bracket slots, plate-tab slots. Top row: sonar holes, M3 holes."""
    p = Part("coupon")
    p.outline = poly_outline([(0, 0), (124, 0), (124, 50), (4, 50), (0, 46)])   # cut corner = small end
    for i, (w, h) in enumerate(((18.6, 12.6), (19.0, 13.0), (19.4, 13.4))):   # KCD1 rocker cut-out
        x0 = 4 + i * 23
        add_rect(p, f"rocker {w}x{h}", x0, 4, x0 + w, 4 + h)
        engrave_text(p, f"{w:.1f}x{h:.1f}", x0 + w / 2, 19.2, h=2.2)
    for i, w in enumerate((3.0, 3.1, 3.2)):                     # kit T-bracket tongue
        x0 = 76 + i * 8
        add_rect(p, f"motor slot {w}", x0, 4, x0 + w, 16)
        engrave_text(p, f"{w:.1f}", x0 + w / 2, 18.0)
    for i, w in enumerate((2.0, 2.1, 2.2)):                     # 2 mm plate tab (try with the tab key)
        x0 = 101 + i * 8
        add_rect(p, f"tab slot {w}", x0, 4, x0 + w, 14.2)
        engrave_text(p, f"{w:.1f}", x0 + w / 2, 18.0)
    for i, dd in enumerate((16.0, 16.2, 16.4)):
        add_hole(p, f"sonar hole {dd}", 12 + i * 26, 34, dd)   # 26 mm pitch = transducer spacing
        engrave_text(p, f"{dd:.1f}", 12 + i * 26, 44.2)
    for i, dd in enumerate((3.2, 3.4, 3.6)):
        add_hole(p, f"M3 hole {dd}", 84 + i * 13, 30, dd)
        engrave_text(p, f"{dd:.1f}", 84 + i * 13, 34.0)
    return p


def tab_key():
    p = Part("tab key 2 mm")                                   # push into the coupon tab slots
    p.outline = poly_outline([(0, 0), (10, 0), (10, 22), (0, 22)])
    return p


# ============================================================================ checks
def check(part, min_web=2.0):
    """Smallest web between any two cuts and between each cut and the outline."""
    outline_pts = np.array([p for s in part.outline for p in seg_points(s, 0.3)])
    path = Path(outline_pts)
    items = [(lab, np.array(cut_points(k, d))) for lab, k, d in part.cuts]
    bad = []
    for lab, pts in items:
        if not path.contains_points(pts).all():
            bad.append(f"  OUTSIDE OUTLINE: {lab}")
        dmin = np.min(np.linalg.norm(pts[:, None, :] - outline_pts[None, :, :], axis=2))
        if dmin < min_web:
            bad.append(f"  web {dmin:4.1f} mm  {lab} <-> outline")
    for i in range(len(items)):
        for j in range(i + 1, len(items)):
            a, b = items[i][1], items[j][1]
            dmin = np.min(np.linalg.norm(a[:, None, :] - b[None, :, :], axis=2))
            if dmin < min_web:
                bad.append(f"  web {dmin:4.1f} mm  {items[i][0]} <-> {items[j][0]}")
    print(f"{part.name}: {len(items)} cuts, " + ("all webs >= %.1f mm" % min_web if not bad else "CHECK:"))
    for b in bad:
        print(b)
    return not bad


# ============================================================================ sheet placement + export
def transform(part, rot_deg, dx, dy):
    c, s = math.cos(math.radians(rot_deg)), math.sin(math.radians(rot_deg))
    T = lambda p: (c * p[0] - s * p[1] + dx, s * p[0] + c * p[1] + dy)
    q = Part(part.name)
    for seg in part.outline:
        q.outline.append(("L", T(seg[1]), T(seg[2])) if seg[0] == "L"
                         else ("A", T(seg[1]), seg[2], seg[3] + rot_deg, seg[4] + rot_deg))
    for lab, kind, data in part.cuts:
        if kind == "circle":
            q.cuts.append((lab, kind, (T(data[0]), data[1])))
        elif kind == "poly":
            q.cuts.append((lab, kind, [T(p) for p in data]))
        elif kind == "segs":
            q.cuts.append((lab, kind, [("L", T(g[1]), T(g[2])) if g[0] == "L"
                                       else ("A", T(g[1]), g[2], g[3] + rot_deg, g[4] + rot_deg) for g in data]))
        else:
            q.cuts.append((lab, kind, (T(data[0]), T(data[1]), data[2])))
    q.engrave = [[T(p) for p in pl] for pl in part.engrave]
    return q


def write_dxf(fname, parts):
    L = ["0", "SECTION", "2", "HEADER", "9", "$INSUNITS", "70", "4", "0", "ENDSEC",
         "0", "SECTION", "2", "ENTITIES"]
    for part in parts:
        segs, circles = all_segments(part)
        for seg in segs:
            if seg[0] == "L":
                (x0, y0), (x1, y1) = seg[1], seg[2]
                L += ["0", "LINE", "8", "CUT", "10", f"{x0:.4f}", "20", f"{y0:.4f}", "11", f"{x1:.4f}", "21", f"{y1:.4f}"]
            elif (seg[4] - seg[3]) % 360 == 0:
                L += ["0", "CIRCLE", "8", "CUT", "10", f"{seg[1][0]:.4f}", "20", f"{seg[1][1]:.4f}", "40", f"{seg[2]:.4f}"]
            else:
                L += ["0", "ARC", "8", "CUT", "10", f"{seg[1][0]:.4f}", "20", f"{seg[1][1]:.4f}", "40", f"{seg[2]:.4f}",
                      "50", f"{seg[3] % 360:.4f}", "51", f"{seg[4] % 360:.4f}"]
        for (cx, cy), r in circles:
            L += ["0", "CIRCLE", "8", "CUT", "10", f"{cx:.4f}", "20", f"{cy:.4f}", "40", f"{r:.4f}"]
        for pl in part.engrave:
            for (x0, y0), (x1, y1) in zip(pl, pl[1:]):
                L += ["0", "LINE", "8", "ENGRAVE", "62", "1", "10", f"{x0:.4f}", "20", f"{y0:.4f}", "11", f"{x1:.4f}", "21", f"{y1:.4f}"]
    L += ["0", "ENDSEC", "0", "EOF"]
    open(os.path.join(OUT, fname), "w").write("\n".join(L) + "\n")


def write_svg(fname, parts, W, H):
    f = lambda x, y: f"{x:.3f},{H - y:.3f}"
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}mm" height="{H}mm" viewBox="0 0 {W} {H}">',
           '<g fill="none" stroke="#0000ff" stroke-width="0.1">']
    for part in parts:
        segs, circles = all_segments(part)
        for seg in segs:
            if seg[0] == "L":
                out.append(f'<path d="M{f(*seg[1])} L{f(*seg[2])}"/>')
            else:
                _, (cx, cy), r, a0, a1 = seg
                span = (a1 - a0) % 360 or 360
                if span == 360:
                    out.append(f'<circle cx="{cx:.3f}" cy="{H - cy:.3f}" r="{r:.3f}"/>')
                    continue
                p0 = (cx + r * math.cos(math.radians(a0)), cy + r * math.sin(math.radians(a0)))
                p1 = (cx + r * math.cos(math.radians(a1)), cy + r * math.sin(math.radians(a1)))
                out.append(f'<path d="M{f(*p0)} A{r:.3f},{r:.3f} 0 {1 if span > 180 else 0} 0 {f(*p1)}"/>')
        for (cx, cy), r in circles:
            out.append(f'<circle cx="{cx:.3f}" cy="{H - cy:.3f}" r="{r:.3f}"/>')
    out.append('</g><g fill="none" stroke="#ff0000" stroke-width="0.1">')
    for part in parts:
        for pl in part.engrave:
            out.append('<polyline points="' + " ".join(f(*p) for p in pl) + '"/>')
    out.append("</g></svg>")
    open(os.path.join(OUT, fname), "w").write("\n".join(out) + "\n")


def draw_parts(ax, parts, lw=0.25):
    for part in parts:
        segs, circles = all_segments(part)
        for seg in segs:
            pts = np.array(seg_points(seg, 0.2))
            ax.plot(pts[:, 0], pts[:, 1], color="#1040c0", lw=lw, solid_capstyle="butt")
        for (cx, cy), r in circles:
            t = np.linspace(0, 2 * math.pi, 200)
            ax.plot(cx + r * np.cos(t), cy + r * np.sin(t), color="#1040c0", lw=lw)
        for pl in part.engrave:
            pts = np.array(pl)
            ax.plot(pts[:, 0], pts[:, 1], color="#d02020", lw=lw)


def a4_page(pdf, title, parts, notes):
    fig = plt.figure(figsize=(210 / 25.4, 297 / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, 210)
    ax.set_ylim(0, 297)
    ax.set_aspect("equal")
    ax.axis("off")
    draw_parts(ax, parts)
    ax.text(10, 287, title, fontsize=11, weight="bold", va="top")
    ax.text(10, 281, "Print at 100 % (\"actual size\"). The bar below must measure exactly 100 mm.",
            fontsize=7, va="top")
    ax.plot([10, 110], [276, 276], color="k", lw=0.8)
    for x in (10, 60, 110):
        ax.plot([x, x], [274.5, 277.5], color="k", lw=0.8)
    ax.text(112, 276, "100 mm", fontsize=7, va="center")
    for i, n in enumerate(notes):
        ax.text(10, 22 - i * 4, n, fontsize=6.5, va="top")
    pdf.savefig(fig)
    plt.close(fig)


# ============================================================================ layout drawing
def layout_page(pdf, deck):
    """Top view of the bottom deck with what sits on it (solid), under it (dashed) and the wheels."""
    fig = plt.figure(figsize=(210 / 25.4, 297 / 25.4))
    # exactly 1:1 on A4: data x -80..80 (160 mm), y -80..90 (170 mm), 25 mm from the left, 62 mm up
    ax = fig.add_axes([25 / 210, 62 / 297, 160 / 210, 170 / 297])
    ax.set_aspect("equal")
    # draw with robot x pointing up the page: page (X, Y) = (-y, x)
    P = lambda x, y: (-y, x)
    rot = transform(deck, 90, 0, 0)
    draw_parts(ax, [rot], lw=0.6)

    def box(x0, x1, y0, y1, col, label, dashed=False, fs=5.5, lab_at=None):
        xs = [x0, x1, x1, x0, x0]
        ys = [y0, y0, y1, y1, y0]
        pts = np.array([P(x, y) for x, y in zip(xs, ys)])
        ax.fill(pts[:, 0], pts[:, 1], color=col, alpha=0.18 if not dashed else 0.08)
        ax.plot(pts[:, 0], pts[:, 1], color=col, lw=0.8, ls="--" if dashed else "-")
        if label:
            cx, cy = lab_at or ((x0 + x1) / 2, (y0 + y1) / 2)
            ax.text(*P(cx, cy), label, fontsize=fs, ha="center", va="center", color=col)

    for sy in (1, -1):
        box(-32.5, 32.5, sy * 46, sy * 71, "#555555", "wheel", dashed=True)
        box(-58.8, 11.5, sy * 22.5, sy * 41.2, "#c08000", "motor\n(under)", dashed=True)
        box(-3.5, 27.5, sy * 8.25, sy * 22.75, "#1060d0", "encoder\nboard", fs=4.5)
        box(-12.5, 12.5, sy * 14.5, sy * 16.5, "#000000", None, dashed=True)
        box(30, 75, sy * 35.4, sy * 37, "#008060", None)
        box(28.5, 76.5, sy * 37, sy * 39, "#00a080", None)
    box(SONAR_FX - 1.6, SONAR_FX, -22.5, 22.5, "#008060", None)
    box(-58, -56.4, -22.5, 22.5, "#008060", None)
    box(SONAR_FX, SONAR_FX + 2, -24, 24, "#00a080", None)
    box(-60, -58, -24, 24, "#00a080", None)
    ax.text(*P(66, 0), "front sonar", fontsize=5.5, ha="center", va="center", color="#008060")
    ax.text(*P(-66, 0), "rear sonar", fontsize=5.5, ha="center", va="center", color="#008060")
    for sy in (1, -1):
        ax.text(*P(62, sy * 44), "side sonar", fontsize=5.5, ha="center", va="center", color="#008060", rotation=0)
    box(FC_X - 24, FC_X + 24, -16, 16, "#806000", None, dashed=True)
    ax.text(*P(FC_X + 8, 0), "front caster\n(under)", fontsize=5, ha="center", va="center", color="#806000")
    box(-59, -11, -16, 16, "#806000", None, dashed=True)
    ax.text(*P(-35, 0), "rear caster\n(under)", fontsize=5, ha="center", va="center", color="#806000")
    box(-22, 28, -35, 35, "#c02060", "", fs=6)
    ax.text(*P(13, 27), "main board 5x7 cm\n(10 mm spacers)", fontsize=5.5, ha="center", va="center", color="#c02060")
    box(-23, -44, -29.5, 13.5, "#6040c0", "LM2596\n(8 mm spacers)", fs=5)
    box(-27.5, -49.5, 20, 37, "#6040c0", "MP1584\n(tape)", fs=4.5)
    box(-19, 12, -14, 14, "#a06000", None, dashed=True)
    box(-10, 10, -10, 10, "#a06000", "colour\nsensor", dashed=True, fs=4.5)
    box(LA_FRONT - LA_DEPTH, LA_FRONT, -LA_W / 2, LA_W / 2, "#a06000", None, dashed=True)
    box(57.75, 60.25, -22.9, 22.9, "#a06000", None)
    ax.text(*P(76.5, 20), "line array (under), sensor row x 76", fontsize=4.5, ha="center", va="center", color="#a06000")
    for sy in (1, -1):                                        # ToF plate + board (under)
        q = np.array([P(*tof_pt(sy, u, pp)) for u, pp in ((-7, -1), (7, -1), (7, 1), (-7, 1), (-7, -1))])
        ax.plot(q[:, 0], q[:, 1], color="#7030a0", lw=0.6)
        q = np.array([P(*tof_pt(sy, u, pp)) for u, pp in ((-6.5, 3.4), (6.5, 3.4), (6.5, 5.9), (-6.5, 5.9), (-6.5, 3.4))])
        ax.fill(q[:, 0], q[:, 1], color="#7030a0", alpha=0.3)
        tx, ty = tof_pt(sy, 0, 14)
        ax.text(*P(tx, ty), "ToF\n(under)", fontsize=4.5, ha="center", va="center", color="#7030a0")
    lc = line_carrier()
    pts = np.array([P(*q[1]) for q in lc.outline] + [P(*lc.outline[0][1])])
    ax.plot(pts[:, 0], pts[:, 1], color="#a06000", lw=0.6, ls=":")
    for x, y in ((42, 27), (42, -27), (-48, 12), (-48, -12)):
        c = plt.Circle(P(x, y), 3.2, color="#b08000", fill=False, lw=1.0)
        ax.add_patch(c)
    ax.text(*P(-48, 0), "standoffs\nto top deck", fontsize=4.5, ha="center", va="center", color="#b08000")
    for x, y in ((FC_X - 19.5, 0), (FC_X + 19.5, 0), (-15.5, 0), (-54.5, 0)):
        ax.add_patch(plt.Circle(P(x, y), 4.5, color="#806000", fill=False, lw=0.6, ls="--"))
    for x in (FC_X, -35):                                       # caster body, ~30 mm across
        ax.add_patch(plt.Circle(P(x, 0), 15, color="#806000", fill=False, lw=0.8, ls=":"))
    ax.annotate("", xy=P(80, -55), xytext=P(60, -55), arrowprops=dict(arrowstyle="->", lw=1))
    ax.text(*P(70, -60), "FRONT", fontsize=7, ha="center", va="center", rotation=90)
    ax.set_xlim(-80, 80)
    ax.set_ylim(-80, 90)
    ax.axis("off")
    fig.text(0.05, 0.96, "Bottom deck - what goes where (top view, front up; dashed = under the deck)",
             fontsize=10, weight="bold")
    fig.text(0.05, 0.94, "FULL SIZE (1:1): print at 100 % / \"actual size\" - the bar below must measure exactly 100 mm. "
             "Lay the real parts on their boxes.", fontsize=7)
    sb = fig.add_axes([0, 0, 1, 1], facecolor="none")        # page-mm overlay for the scale bar
    sb.set_xlim(0, 210)
    sb.set_ylim(0, 297)
    sb.axis("off")
    sb.plot([10, 110], [272, 272], color="k", lw=0.8)
    for x in range(10, 111, 10):
        sb.plot([x, x], [272, 273.5 if x % 50 else 275], color="k", lw=0.6)
    sb.text(112, 272, "100 mm", fontsize=7, va="center")
    notes = [
        "Under the deck: motors + kit T-brackets, encoder discs, both casters LENGTHWISE (20 mm spacer + 2 mm shim + 1 mm washer),",
        "  colour sensor under the axle (2 mm carrier on 20+10 mm M-F stacks under the main-board rear spacers),",
        "  line array (2 mm U-carrier on 20 + 8 mm spacers at the holes behind the front sonar), 2 ToF plates (40 deg out, glued tabs).",
        "On the deck: encoder boards upside down (fork through the window, TWO 2 mm washers, M3 x 10), main board on",
        "  four 10 mm M-F spacers (4 grid holes drilled to 3.2: A + X front row, H + Q 2nd rear row), LM2596 on two 8 mm spacers, MP1584 on tape, 4 sonar plates in slots.",
        "Sonars mount header-UP: bend the 4 pins 90 deg inward; the plugs lie flat just under the top deck.",
        "Battery, switch and fuse go on the TOP deck (rear). Motor wires go up round the rear deck edge.",
    ]
    for i, n in enumerate(notes):
        fig.text(0.05, 0.095 - i * 0.014, n, fontsize=6.5)
    pdf.savefig(fig)
    fig.savefig(os.path.join(OUT, "view", "layout_bottom_deck.png"), dpi=200)
    plt.close(fig)


# ============================================================================ top deck (2 mm)
# Everything below is robot frame, top view. Top deck: underside z 76.5, top z 78.5 (gripper model
# gets DECK_TOP = 78.5; hinge axis stays at (65, 90)).
BATTERY = (-44.0, 31.0, -47.0, -7.0)          # 2 x 18650 holder 75 x 40 x 19, velcro, wires out at the rear end
SWITCH = ((-42.0, 28.0), 18.6, 12.6)          # KCD1 rocker cut-out (centre, along x, along y) - coupon 2026-11-24
FUSE = (-34.0, -7.0, 40.0, 50.0)              # BLX-A fuse holder 27 x 10, two cable ties
IMU = (-26.0, -5.0, 9.0, 25.0)                # HW-123 / MPU6050 21 x 16, FLIPPED (pins up), on 2 nuts
BTN = (-6.0, 37.18, 32.0, 52.32)              # perfboard 17 x 8 holes (43.2 x 20.3, cut between holes): 2 buttons + 3 LEDs
CAM = (34.0, 40.0, -50.5, -23.5)              # ESP32-CAM reserve (vertical board, faces forward)


def top_deck():
    d = Part("top deck (2 mm)")
    d.outline = [("A", (0, 0), R_DECK, 0, 360)]
    for sy in (1, -1):
        side = "L" if sy > 0 else "R"
        add_hole(d, f"standoff front {side}", 42, sy * 27)
        add_hole(d, f"standoff rear {side}", -48, sy * 12)
        # 2 mm sonar plate top tabs (2 mm long into this 2 mm deck)
        add_rect(d, f"front sonar tab {side}", SONAR_FX, sy * 5.9, SONAR_FX + SLOT_TAB, sy * 16.1)
        add_rect(d, f"rear sonar tab {side}", -58 - SLOT_TAB, sy * 5.9, -58, sy * 16.1)
        add_rect(d, f"side sonar tab A {side}", 29.4, sy * 37, 36.6, sy * (37 + SLOT_TAB))
        add_rect(d, f"side sonar tab B {side}", 40.9, sy * 37, 48.1, sy * (37 + SLOT_TAB))
        add_hole(d, f"gripper hinge bracket P4 {side}", 50.5, sy * 28.75)
    # gripper (from hardware/gripper/gripper_model.py)
    add_hole(d, "servo cradle P5 rear", 12.75, 25.1)
    add_hole(d, "servo cradle P5 front", 35.25, 25.1)
    add_hole(d, "band post P8", -31.5, 2.75)
    add_hole(d, "servo cable", 2.0, 10.0, 6.0)
    # power: rocker switch, power wire hole (battery -> fuse -> down to the switch terminals)
    (sx, sy_), sw, sh = SWITCH
    add_rect(d, "rocker switch", sx - sw / 2, sy_ - sh / 2, sx + sw / 2, sy_ + sh / 2)
    add_hole(d, "power wires", -50.0, 0.0, 7.0)
    x0, x1, y0, y1 = FUSE
    for x in (x0 + 4, x1 - 4):
        add_rect(d, f"fuse tie {x:.0f} a", x - 1.5, y0 - 3.0, x + 1.5, y0 - 1.5)
        add_rect(d, f"fuse tie {x:.0f} b", x - 1.5, y1 + 1.5, x + 1.5, y1 + 3.0)
    # IMU (flipped: chip down, pins up on the outer edge; holes on the inner edge)
    x0, x1, y0, y1 = IMU
    add_hole(d, "IMU screw rear", x0 + 3, y0 + 3)
    add_hole(d, "IMU screw front", x1 - 3, y0 + 3)
    add_hole(d, "IMU wires", (x0 + x1) / 2, y1 + 4.5, 6.0)
    # buttons + LEDs board
    x0, x1, y0, y1 = BTN
    # its grid holes in column 2 and column 16, 2nd row from the outer edge, drilled to 3.2
    add_hole(d, "button board rear", x0 + 3.81, y1 - 3.81)
    add_hole(d, "button board front", x0 + 39.37, y1 - 3.81)
    add_hole(d, "button board wires", 17.0, 35.0, 6.0)
    # ESP32-CAM reserve: two M3 holes for a small 2 mm bracket later
    add_hole(d, "camera reserve a", 36.0, -31.0)
    add_hole(d, "camera reserve b", 36.0, -45.0)
    # engraved placement guides
    def eng_rect(x0, x1, y0, y1):
        d.engrave.append([(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)])
    eng_rect(*BATTERY)
    eng_rect(*FUSE)
    eng_rect(*IMU)
    eng_rect(*BTN)
    d.engrave += [[(52, -3), (58, 0), (52, 3)], [(58, 0), (46, 0)]]     # front arrow
    return d


def top_layout_page(pdf, top):
    """Top view of the top deck with the gripper parts and everything that sits on it."""
    fig = plt.figure(figsize=(210 / 25.4, 297 / 25.4))
    ax = fig.add_axes([25 / 210, 62 / 297, 160 / 210, 170 / 297])
    ax.set_aspect("equal")
    P = lambda x, y: (-y, x)
    draw_parts(ax, [transform(top, 90, 0, 0)], lw=0.6)

    def box(x0, x1, y0, y1, col, label, dashed=False, fs=5.5):
        xs, ys = [x0, x1, x1, x0, x0], [y0, y0, y1, y1, y0]
        pts = np.array([P(x, y) for x, y in zip(xs, ys)])
        ax.fill(pts[:, 0], pts[:, 1], color=col, alpha=0.08 if dashed else 0.18)
        ax.plot(pts[:, 0], pts[:, 1], color=col, lw=0.8, ls="--" if dashed else "-")
        if label:
            ax.text(*P((x0 + x1) / 2, (y0 + y1) / 2), label, fontsize=fs, ha="center", va="center", color=col)

    g = "#c05000"
    for sy in (1, -1):                                    # P4 hinge brackets
        box(46, 62.8, sy * 20.5, sy * 24.5, g, None)
        box(46, 55, sy * 24.5, sy * 33, g, None)
        box(62.8, 69.5, sy * 20.5, sy * 24.5, g, None)
    ax.text(*P(52, 0), "gripper\n(stowed claw\nstands here)", fontsize=5, ha="center", va="center", color=g)
    box(5.75, 43.25, 14.1, 30.1, g, "servo cradle P5", fs=5)
    box(13.1, 35.9, 6.0, 28.7, g, None, dashed=True)       # MG90S body above
    box(17.5, 42.5, -5.25, 1.75, g, "spool", dashed=True, fs=4.5)
    box(-41, -28, -2.25, 7.75, g, "band\npost", fs=4.5)
    xs = [P(65, 2.75), P(-30, 2.75)]
    ax.plot([xs[0][0], xs[1][0]], [xs[0][1], xs[1][1]], color=g, lw=0.6, ls=":")
    box(*BATTERY, "#2060c0", "BATTERY 2 x 18650\n(velcro, 19 mm tall)\nwires out this end <-", fs=5.5)
    (sx, sy_), sw, sh = SWITCH
    box(sx - sw / 2, sx + sw / 2, sy_ - sh / 2, sy_ + sh / 2, "#c02020", "switch", fs=4.5)
    box(*FUSE, "#c02020", "fuse", fs=5)
    box(*IMU, "#7030a0", "IMU\n(flipped)", fs=5)
    box(*BTN, "#108040", "buttons + LEDs board", fs=5)
    box(*CAM, "#606060", "ESP32-CAM\n(reserve)", dashed=True, fs=4.5)
    for sy in (1, -1):
        box(28.5, 76.5, sy * 37, sy * 39, "#00a080", None, dashed=True)
    box(SONAR_FX, SONAR_FX + 2, -24, 24, "#00a080", None, dashed=True)
    box(-60, -58, -24, 24, "#00a080", None, dashed=True)
    ax.annotate("", xy=P(80, -55), xytext=P(60, -55), arrowprops=dict(arrowstyle="->", lw=1))
    ax.text(*P(70, -60), "FRONT", fontsize=7, ha="center", va="center", rotation=90)
    ax.set_xlim(-80, 80)
    ax.set_ylim(-80, 90)
    ax.axis("off")
    fig.text(0.05, 0.96, "Top deck - what goes where (top view, front up)", fontsize=10, weight="bold")
    fig.text(0.05, 0.94, "FULL SIZE (1:1): print at 100 % - the bar below must measure exactly 100 mm.", fontsize=7)
    sb = fig.add_axes([0, 0, 1, 1], facecolor="none")
    sb.set_xlim(0, 210)
    sb.set_ylim(0, 297)
    sb.axis("off")
    sb.plot([10, 110], [272, 272], color="k", lw=0.8)
    for x in range(10, 111, 10):
        sb.plot([x, x], [272, 273.5 if x % 50 else 275], color="k", lw=0.6)
    sb.text(112, 272, "100 mm", fontsize=7, va="center")
    notes = [
        "Gripper (orange): P4 hinge brackets bolt at the front, P5 servo cradle on the left, P8 band post on the centre line;",
        "  the return band runs along the dotted centre line 6 mm above the deck - keep it clear.",
        "Battery on the RIGHT (the band post sits where the rear-centre spot was), velcro, wires out at the rear end.",
        "Power: battery -> fuse -> through the 7 mm hole -> rocker switch (its body hangs 18 mm below this deck, clear of the parts below).",
        "IMU mounted upside down (chip towards the deck) on two nuts, pins up; plugs on top, wires down the 6 mm hole.",
        "Buttons/LEDs on a perfboard piece 17 x 8 holes (43 x 20 mm), 2 corner-ish holes drilled to 3.2; ESP32-CAM: two reserve holes only, bracket designed later.",
        "Side sonars: solder their wires to the bent pins (no plug) - a plug would hit the hinge-bracket nut under this deck.",
    ]
    for i, n in enumerate(notes):
        fig.text(0.05, 0.095 - i * 0.014, n, fontsize=6.3)
    pdf.savefig(fig)
    fig.savefig(os.path.join(OUT, "view", "layout_top_deck.png"), dpi=200)
    plt.close(fig)


# ============================================================================ main
def main():
    deck = bottom_deck()
    plates = [sonar_plate("front plate", FRONT_TABS), sonar_plate("rear plate", FRONT_TABS),
              sonar_plate("left plate", SIDE_TABS), sonar_plate("right plate", SIDE_TABS)]
    cp, key = coupon(), tab_key()
    carrier, lcar, tof = colour_carrier(), line_carrier(), tof_plate()
    top = top_deck()
    ok = all(check(p) for p in [deck] + plates[::2] + [cp, carrier, lcar, tof, top])

    # ---- 3 mm sheet: deck (front up) + 8 caster shims + 4 encoder washers
    sheet3 = [transform(deck, 90, 80, 180)]
    for i in range(8):
        sheet3.append(transform(ring("caster shim", 9, HOLE_M3), 0, 165 + (i % 2) * 14, 230 - (i // 2) * 14))
    for i in range(4):
        sheet3.append(transform(ring("encoder washer", 7, HOLE_M3), 0, 165 + (i % 2) * 14, 170 - (i // 2) * 12))
    # ---- 2 mm sheet: four sonar plates
    sheet2 = [transform(p, 0, 40 + (i % 2) * 70, 230 - (i // 2) * 50) for i, p in enumerate(plates)]
    sheet2.append(transform(carrier, 0, 175, 205))
    sheet2.append(transform(lcar, 90, 75, 60))
    sheet2 += [transform(tof, 0, 150 + 20 * i, 150) for i in range(2)]

    sheet_top = [transform(top, 90, 105, 160)]
    os.makedirs(os.path.join(OUT, "view"), exist_ok=True)
    # cut files come from make_sheet_12x12.py (everything on the one 12 x 12 sheet); this script
    # only writes the checking views: the 1:1 PDF (print at 100 %) and the two deck layout pictures

    fit = f"Fit used: tab slots {SLOT_TAB}, motor slots {SLOT_MOTOR}, M3 holes {HOLE_M3}, sonar holes {HOLE_SONAR} mm."
    with PdfPages(os.path.join(OUT, "view", "parts_1to1_print_check.pdf")) as pdf:
        layout_page(pdf, deck)
        top_layout_page(pdf, top)
        a4_page(pdf, "Sheet 1 - fit-test coupon + tab key (cut these FIRST)",
                [transform(cp, 0, 20, 180), transform(key, 0, 160, 180)],
                ["One coupon for everything (all parts are 2 mm). Sizes are engraved next to each cut.",
                 "Bottom row: rocker cut-outs 18.6x12.6 / 19.0x13.0 / 19.4x13.4, motor slots 3.0 / 3.1 / 3.2 (kit T-bracket), tab slots 2.0 / 2.1 / 2.2 (tab key).",
                 "Top row: sonar holes 16.0 / 16.2 / 16.4 at 26 mm pitch (= transducer spacing: also try the sensor in holes 1+2 and 2+3), M3 holes 3.2 / 3.4 / 3.6.",
                 "Pick the tightest that still goes in by hand; tell me the numbers and I regenerate the parts."])
        a4_page(pdf, "Sheet 2 - bottom deck, 2 mm (front = up)", sheet3,
                ["Blue = cut, red = engrave (optional: front arrow + a T on the top face).",
                 "Right: 8 caster shims (4 used + a 1 mm steel washer each), encoder washers (2 per encoder).", fit])
        a4_page(pdf, "Sheet 3 - sonar plates + sensor carriers, 2 mm", sheet2,
                ["Top left front, top right rear, bottom left + right: side plates (same shape). Right: colour-sensor carrier. Bottom: line-array carrier. Middle right: 2 ToF plates.",
                 "Tabs (2 mm) go DOWN into the bottom deck and UP into the top deck.", fit])
        a4_page(pdf, "Sheet 4 - top deck, 2 mm (front = up)", sheet_top,
                ["Blue = cut, red = engrave (placement outlines for battery, fuse, IMU, button board + front arrow).",
                 "Rocker cut-out set from the 2 mm coupon. Gripper holes from gripper_model.py.", fit])
    print("written to", OUT, "" if ok else "(fix the CHECK lines above)")


if __name__ == "__main__":
    main()
