"""PeraBot gripper - parametric CAD model (CadQuery).

All dimensions in mm. Robot frame: x forward, y left, z up, origin on the floor under
the axle centre (same as the Webots twin, protos/PeraBotPhysical.proto).

Carriage frame (a, y, c): origin on the hinge axis, a along the arm towards the jaws,
c perpendicular to the arm. In the DOWN pose the arm points TH_DOWN below horizontal:
    x = HX + a cos(th) + c sin(th),   z = HZ - a sin(th) + c cos(th)
Lifting the carriage DEcreases th. STOW = TH_DOWN - LIFT_STOW.

Run make_outputs.py to regenerate STEP / STL / drawings after changing a parameter.
"""

import math

import cadquery as cq
from cadquery import Vector

# ----------------------------------------------------------------------------- parameters
DECK_RAISE = 8.0           # 2026-12-04: 8 mm spacers added on the 30 mm deck standoffs (room for the jumper plugs)
DECK_TOP = 77.5 + DECK_RAISE   # top surface of the top deck: bottom deck top 45.5 + 38 mm standoffs + 2 mm top deck
DECK_R = 65.0
HINGE_H = 9.0              # hinge axis above the top deck (was 12.5 with the 30 mm deck). 9 keeps the folded claw at
                           # z 193.8 (rule: 200 mm cube, target <= 195) and the drum tube 1.5 mm above the deck
HX, HZ = 65.0, DECK_TOP + HINGE_H   # hinge axis: on the deck front edge
TH_DOWN = 55.0             # deg, arm below horizontal with the claw on the floor
# The hinge rose with the deck, so everything past the web (jaw plate, jaws, paddle) moves out along the arm and
# down by this offset: in the DOWN pose the claw, paddle and switch are exactly where they were with the 30 mm deck.
HINGE_RISE = HZ - 90.0     # hinge height above the original design's z 90
CLAW_DA = HINGE_RISE * math.sin(math.radians(TH_DOWN))    # along the arm
CLAW_DC = -HINGE_RISE * math.cos(math.radians(TH_DOWN))   # across it
LIFT_STOW = 146.7          # deg, carriage rotation from DOWN to STOW (same as the twin)
LIFT_CARRY = 10.0          # deg, carriage rotation at SERVO_CARRY (piece rises ~9 mm)

PIN_D = 3.0                # hinge pins: no M3 x 55 locally -> two stub screws threaded into the brackets:
PIN_L = (-5.5, 24.5)       #   left  M3 x 30 (no M3 x 35, 2026-12-09), head on the left bracket's outer face (y 24.5), tip at y -5.5
PIN_R = (-24.5, -9.5)      #   right M3 x 15, head on the right bracket's outer face, tip at y -9.5
HOLE_PIN = 3.3             # clearance hole for the pin in printed parts
TAP_M3 = 2.5               # hole to self-tap / thread M3 into PETG
TAP_M2 = 1.7
CLR_M2 = 2.3
CLR_M3 = 3.4

# drum (part of the carriage, on the hinge axis)
DRUM_PITCH_R = 6.0         # tendon centre radius  -> LIFT_RADIUS in the HAL
DRUM_ROOT_R = 5.6
TUBE_R = 7.5               # tube / flange radius
TUBE_HALF = 16.5           # tube spans y = -16.5 .. +16.5
GROOVE_T = (-5.0, -0.5)    # servo tendon groove, y range (centre -2.75)
GROOVE_S = (0.5, 5.0)      # return-spring cord groove, y range (centre +2.75)
CORD_TIE_PHI = 20.0        # deg, chord-hole centre direction in the carriage frame
CORD_TIE_D = 4.0           # mm, chord distance from the axis (pin hole r 1.65, groove root r 5.6)

# carriage side arms
ARM_Y = (16.5, 19.5)       # 3 mm arms, mirrored in y
ARM_LEN = 24.0
ARM_HALF_C = 7.0
BOSS_R = 7.0
WEB_A = (12.5, 16.5)       # cross web (starts at a=12.5 to clear the deck edge)
TENDON_HOLE = (-2.75, -5.5, 1.25)   # (y, c, r) of the tendon hole through the web
PLATE_A = (18.0 + CLAW_DA, 43.0 + CLAW_DA)     # jaw base plate (front edge kept behind the seated piece)
PLATE_C = (-9.0 + CLAW_DC, -6.0 + CLAW_DC)
PLATE_HALF_Y = 19.5

# jaws (left jaw drawn; right jaw = mirror in y)
JAW_PIVOT = (34.0 + CLAW_DA, 14.0)   # (a, y) on the carriage
JAW_C = CLAW_DC            # c of the jaws' mid-plane (0 before the deck raise)
JAW_H = 12.0               # jaw height (c = -6 .. +6)
JAW_OPEN = 11.0            # deg, opening from parallel (spring-held on its stop)
JAW_CLOSED = -8.0          # deg, fully closed on its stop (no piece)
FINGER = (6.0, 59.6, 13.0, 17.0)    # x0, x1, y0, y1 in jaw frame (pivot at origin)
PAD = (18.6, 58.6, 1.5)    # x0, x1, thickness: silicone pad on the finger's inner face
TIE_Y = -11.2              # jaw tie holes: 2 x Ø1.2 along x at y = TIE_Y, z = +-3 (loop through, knot behind)
R_JAW = 11.0               # effective tendon lever: strand from the tie holes to the equalising ring
SPRING_POST = (-4.0, -3.5)          # jaw-opener post: Ø2 x 3 mm with a Ø3.4 cap so an O-ring can't slip off
STOP_R = 8.0               # stop pin (M2) radius from the jaw pivot

# back-stop: pendulum paddle hanging against a fixed stop block; IR module senses the piece
PADDLE_FRONT_X = 85.0      # paddle face in the DOWN pose -> seated piece centre x = 110
PADDLE_W, PADDLE_T = 30.0, 3.0
PADDLE_Z = (12.0, 42.0)
PADDLE_PIVOT_AC = (45.0 + CLAW_DA, -12.0 + CLAW_DC)     # paddle pivot (a, c) on the carriage
SWITCH_BRACKET = (72.6, 75.6, -7.0, 7.0, 22.5, 62.5)  # world (down pose), part of the carriage
# Rev D 2026-12-09: the KW12-3 switch is gone (pieces <= 100 g could not press it). The bracket now
# carries a solid stop the paddle hangs against, so the paddle is a fixed back-stop at x = 85.
STOP_BLOCK = (SWITCH_BRACKET[1], PADDLE_FRONT_X - PADDLE_T - 0.2, -7.0, 7.0, 22.5, 41.0)   # below the paddle ears

# HW-201 IR module (TCRT5000-style, measured 2026-12-09): PCB 31 x 14 x 1, the two LEDs stand up
# from the component face (tips 12 mm from the PCB's back face) and overhang one end by 1 mm,
# the 3-pin header sticks out 7 mm at the other end, M3 hole on the centre line 7 mm from that end.
# It only senses targets >= 20 mm away, so it looks straight DOWN at the piece's top:
# piece top 25 mm away (seen), floor 75 mm away (not seen). Board flat under a shelf on the carriage.
IR_PCB_L, IR_PCB_W, IR_PCB_T = 31.0, 14.0, 1.0
IR_LED_H, IR_LED_D, IR_LED_OVER, IR_LED_PITCH = 12.0, 5.0, 1.0, 6.0
IR_HDR_L, IR_HOLE_END = 7.0, 7.0
IR_X = 105.0               # beam centre, world x (down pose). The jaw tabs fill x < 94 at the centre line, so the
                           # beam (+-12 deg with a black sleeve on each LED) must start ahead of them: the piece is
                           # seen ~20 mm before it seats -> the firmware drives on IR_X - 85 + 10 mm after the trigger.
IR_GAP = 25.0              # LED tips above the piece top (z 50)
IR_BOSS = 2.5              # standoff under the shelf: clears the solder joints
IR_SHELF_T = 3.0
IR_LED_Z = 50.0 + IR_GAP                       # 75
IR_PCB_Z = IR_LED_Z + IR_LED_H - IR_PCB_T      # 86: component face (faces down)
IR_SHELF_Z = IR_PCB_Z + IR_PCB_T + IR_BOSS     # 89.5: shelf underside
IR_END_Y = IR_LED_D / 2 - IR_LED_OVER          # LED end of the board (LEDs on the centre line y = 0)
IR_HOLE_Y = IR_END_Y - IR_PCB_L + IR_HOLE_END  # board runs to -y (the servo and cradle are on +y)
IR_SHELF_Y = (IR_END_Y - IR_PCB_L - 1.5, -7.5) # stops at y -7.5: the spool flange (y -5.3..1.8) passes it in STOW
IR_POST = (80.0, 86.0, -20.0, -14.0)           # x0, x1, y0, y1: post from the -y arm up to the shelf

# servo + spool
SERVO_SHAFT = (30.0, DECK_TOP + 23.5)   # (x, z), output shaft along -y (cradle ends 2.75 mm before the brackets)
SERVO_TOP_Y = 6.0                   # servo top face (shaft side) at y = +6
SPOOL_PITCH_R = 7.0                 # -> HORN_RADIUS in the HAL
SPOOL_ROOT_R = 6.8
SPOOL_FLANGE_R = 9.0
SPOOL_DISC_R = 12.5                 # disc with a recess for the MG90S round horn
SPOOL_GROOVE_Y = -2.75              # same groove plane as the drum

# MG90S reference geometry (check against your servo)
MG90S_L, MG90S_W, MG90S_H = 22.8, 12.2, 22.7
MG90S_SHAFT_FROM_END = 5.9
MG90S_TAB_L, MG90S_TAB_T, MG90S_TAB_FROM_TOP = 32.5, 2.5, 5.6
MG90S_HOLE_PITCH = 27.8

# return spring (extension) along the deck centre line
SPRING_ANCHOR_X = -35.0


# ----------------------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, Vector(x0, y0, z0))


def cyl(r, p0, p1):
    p0, p1 = Vector(*p0), Vector(*p1)
    d = p1 - p0
    return cq.Solid.makeCylinder(r, d.Length, p0, d.normalized())


def cylY(r, x, z, y0, y1):
    return cyl(r, (x, y0, z), (x, y1, z))


def cylZ(r, x, y, z0, z1):
    return cyl(r, (x, y, z0), (x, y, z1))


def cylX(r, y, z, x0, x1):
    return cyl(r, (x0, y, z), (x1, y, z))


def union(*shapes):
    s = shapes[0]
    for o in shapes[1:]:
        s = s.fuse(o)
    return s.clean()


def poly_y(points, y0, y1):
    """Prism from an x-z polygon, extruded over y0..y1."""
    wp = cq.Workplane("XZ").polyline(points).close().extrude(-(y1 - y0))
    return wp.val().translate(Vector(0, y0, 0))


def mirror_y(shape):
    return shape.mirror("XZ")


def to_world(a, c, th_deg):
    th = math.radians(th_deg)
    return (HX + a * math.cos(th) + c * math.sin(th), HZ - a * math.sin(th) + c * math.cos(th))


def down_to_carriage(shape):
    """Robot-frame shape defined for the DOWN pose -> carriage frame."""
    return shape.translate(Vector(-HX, 0, -HZ)).rotate(Vector(0, 0, 0), Vector(0, 1, 0), -TH_DOWN)


def place_carriage(shape, th_deg):
    """Carriage-frame shape -> robot frame at arm angle th_deg (deg below horizontal)."""
    return shape.rotate(Vector(0, 0, 0), Vector(0, 1, 0), th_deg).translate(Vector(HX, 0, HZ))


# ----------------------------------------------------------------------------- parts
def carriage():
    """P1: carriage, one print (PETG). Carriage frame."""
    tube = cylY(TUBE_R, 0, 0, -ARM_Y[1], ARM_Y[1])          # runs through both arms
    for y0, y1 in (GROOVE_T, GROOVE_S):
        ring = cylY(TUBE_R + 0.5, 0, 0, y0, y1).cut(cylY(DRUM_ROOT_R, 0, 0, y0, y1))
        tube = tube.cut(ring)
    arms = []
    for s in (1, -1):
        y0, y1 = sorted((s * ARM_Y[0], s * ARM_Y[1]))
        arm = union(box(0, ARM_LEN, y0, y1, -ARM_HALF_C, ARM_HALF_C), cylY(BOSS_R, 0, 0, y0, y1),
                    box(17.5, ARM_LEN + CLAW_DA, y0, y1, -ARM_HALF_C + CLAW_DC, ARM_HALF_C + CLAW_DC))   # extension to the plate (starts past the bracket down-stop ledge, a 10..16)
        # relief under the rear of the arm: clears the deck edge by > 2 mm in the DOWN pose
        arm = arm.cut(box(0, 9.5, y0 - 1, y1 + 1, -8, -5).cut(cylY(BOSS_R, 0, 0, y0 - 1, y1 + 1)))
        arms.append(arm)
    web = box(WEB_A[0], WEB_A[1], -17.0, 17.0, -ARM_HALF_C, ARM_HALF_C)
    ty, tc, tr = TENDON_HOLE
    web = web.cut(cylX(tr, ty, tc, WEB_A[0] - 1, WEB_A[1] + 1))
    plate = box(PLATE_A[0], PLATE_A[1], -PLATE_HALF_Y, PLATE_HALF_Y, PLATE_C[0], PLATE_C[1])
    # paddle ears + switch bracket under the front of the plate
    pa, pc = PADDLE_PIVOT_AC
    ears = []
    for s in (1, -1):
        y0, y1 = sorted((s * 8.0, s * 11.0))
        ears.append(union(box(pa - 4, pa, y0, y1, pc, PLATE_C[0] + 0.5), cylY(3.5, pa, pc, y0, y1)))
    bracket = down_to_carriage(box(*SWITCH_BRACKET).fuse(box(*STOP_BLOCK)))
    body = union(tube, *arms, web, plate, *ears, bracket, ir_shelf())
    # holes: hinge pin, jaw pivots (tap M3), stop pins (tap M2), paddle pivot, IR module screw
    body = body.cut(cylY(HOLE_PIN / 2, 0, 0, -30, 30))
    for s in (1, -1):
        ja, jy = JAW_PIVOT[0], s * JAW_PIVOT[1]
        body = body.cut(cylZ(TAP_M3 / 2, ja, jy, -25, 5))
        sx, sy = stop_pin_xy()
        body = body.cut(cylZ(TAP_M3 / 2, ja + sx, jy + s * sy, -25, 5))   # stop: M3 x 10 from below, tip in the jaw slot
    body = body.cut(cylY(CLR_M3 / 2, pa, pc, -15, 15))                # paddle axle: M3 x 30 + 2 plain nuts locked together
    body = body.cut(down_to_carriage(cylZ(TAP_M3 / 2, IR_X, IR_HOLE_Y, IR_PCB_Z, IR_SHELF_Z + IR_SHELF_T + 1)))  # M3 x 12 self-taps
    # return-cord tie: a chord hole through the +y groove floor (two outlets 7.8 mm apart).
    # Thread the cord in at the +64 deg outlet, out at -24 deg, knot it; it then wraps from
    # -24 deg round the groove and leaves the drum at -35 deg (DOWN) to -182 deg (STOW).
    gy = sum(GROOVE_S) / 2
    pc, pd = math.radians(CORD_TIE_PHI), math.radians(CORD_TIE_PHI + 90)
    cx, cz = CORD_TIE_D * math.cos(pc), CORD_TIE_D * math.sin(pc)
    body = body.cut(cyl(0.65, (cx - 8 * math.cos(pd), gy, cz - 8 * math.sin(pd)), (cx + 8 * math.cos(pd), gy, cz + 8 * math.sin(pd))))
    return body


def stop_pin_xy():
    """Stop pin (left jaw, jaw-frame at angle 0 -> carriage offset from the pivot)."""
    mid = math.radians((JAW_OPEN + JAW_CLOSED) / 2)
    ang = math.radians(-90) + mid
    return STOP_R * math.cos(ang), STOP_R * math.sin(ang)


def jaw_left():
    """P2: left jaw (P3 = mirror). Jaw frame: pivot at origin, x along the carriage a,
    y outwards, z = carriage c. Height 12 mm (z -6..+6)."""
    h0, h1 = -JAW_H / 2, JAW_H / 2
    boss = cylZ(4.5, 0, 0, h0, h1)
    arm = box(-3.0, 6.0, 0, FINGER[3], h0, h1)
    fx0, fx1, fy0, fy1 = FINGER
    finger = box(fx0, fx1, fy0, fy1, h0, h1)
    tab = box(-6.5, 6.5, -12.8, 0, h0, h1)          # stays 0.4 mm off the centre line at both stops; 2.3 mm wall round the M3 slot
    post = cylZ(1.0, SPRING_POST[0], SPRING_POST[1], h1, h1 + 3.0)
    cap = cylZ(1.7, SPRING_POST[0], SPRING_POST[1], h1 + 2.2, h1 + 3.0)
    j = union(boss, arm, finger, tab, post, cap)
    j = j.cut(cylZ(HOLE_PIN / 2, 0, 0, h0 - 1, h1 + 1))
    for zz in (-3.0, 3.0):                                            # tendon tie: two through holes
        j = j.cut(cylX(0.6, TIE_Y, zz, -6, 8))
    j = j.cut(box(6.0, 7.0, TIE_Y - 0.6, TIE_Y + 0.6, -3.0, 3.0))       # front groove: the loop sits flush
    # pad recess 0.5 mm deep for the 1.5 mm silicone pad
    j = j.cut(box(PAD[0], PAD[1], fy0 - 0.1, fy0 + 0.5, h0 + 1, h1 - 1))
    # stop slot: arc at r = 8 about the pivot, spans the jaw's travel
    slot = None
    a_mid = math.radians(-90)
    half = math.radians((JAW_OPEN - JAW_CLOSED) / 2) + 1.2 / STOP_R
    n = 9
    for i in range(n):
        ang = a_mid - half + 2 * half * i / (n - 1)
        c = cylZ(1.7, STOP_R * math.cos(ang), STOP_R * math.sin(ang), h0 - 1, h1 + 1)   # M3 stop screw
        slot = c if slot is None else slot.fuse(c)
    j = j.cut(slot)
    return j.clean()


def jaw_right():
    return mirror_y(jaw_left())


def pad_left():
    fx0, fx1, fy0, _ = FINGER
    return box(PAD[0], PAD[1], fy0 + 0.5 - PAD[2], fy0 + 0.5, -JAW_H / 2 + 1, JAW_H / 2 - 1)


def paddle():
    """P6: back-stop paddle, hangs on an M3 x 30 screw (free fit); world-vertical in the DOWN pose.
    Paddle frame: pivot at origin, x = world forward, z = world up (down pose)."""
    pivot_x, pivot_z = to_world(*PADDLE_PIVOT_AC, TH_DOWN)
    fx = PADDLE_FRONT_X - pivot_x                        # front face, relative to the pivot
    z0, z1 = PADDLE_Z[0] - pivot_z, PADDLE_Z[1] - pivot_z
    plate = box(fx - PADDLE_T, fx, -PADDLE_W / 2, PADDLE_W / 2, z0, z1)
    neck = box(fx - PADDLE_T, fx, -6.0, 6.0, z1, 2.5)
    ear = box(-2.5, fx, -7.5, 7.5, -2.5, 2.5)
    p = union(plate, neck, ear, cylY(2.9, 0, 0, -7.5, 7.5))       # r 2.9: just clears the carriage plate
    p = p.cut(cylY(CLR_M3 / 2, 0, 0, -10, 10))
    return p


def paddle_placed(th_deg):
    """Paddle in the carriage frame (fixed relative to the carriage, it swings < 6 deg)."""
    pa, pc = PADDLE_PIVOT_AC
    # paddle frame is world-aligned in the DOWN pose: rotate by -TH_DOWN into the carriage frame
    p = paddle().rotate(Vector(0, 0, 0), Vector(0, 1, 0), -TH_DOWN).translate(Vector(pa, 0, pc))
    return place_carriage(p, th_deg)


def ir_shelf():
    """IR module holder, part of P1 (carriage frame): a post on the -y arm, a shelf above the module,
    a standoff boss at its hole and two side rails that stop it turning on its one screw."""
    x0, x1 = IR_X - IR_PCB_W / 2 - 2.0, IR_X + IR_PCB_W / 2 + 2.0
    top = IR_SHELF_Z + IR_SHELF_T
    shelf = box(IR_POST[0], x1, *IR_SHELF_Y, IR_SHELF_Z, top)
    post = box(*IR_POST, 76.0, top)
    boss = cylZ(3.0, IR_X, IR_HOLE_Y, IR_PCB_Z + IR_PCB_T, IR_SHELF_Z + 0.1)
    rails = [box(*sorted((IR_X + s * (IR_PCB_W / 2 + 0.3), IR_X + s * (IR_PCB_W / 2 + 2.0))), *IR_SHELF_Y, IR_PCB_Z, IR_SHELF_Z + 0.1)
             for s in (1, -1)]
    return down_to_carriage(union(shelf, post, boss, *rails))


def ir_module():
    """Purchased: HW-201 IR module, LEDs down (envelope). Carriage frame."""
    w = IR_PCB_W / 2
    y0 = IR_END_Y - IR_PCB_L
    pcb = box(IR_X - w, IR_X + w, y0, IR_END_Y, IR_PCB_Z, IR_PCB_Z + IR_PCB_T)
    leds = [cylZ(IR_LED_D / 2, IR_X + s * IR_LED_PITCH / 2, 0, IR_LED_Z, IR_PCB_Z) for s in (1, -1)]
    parts = box(IR_X - 6, IR_X + 6, y0 + 10.5, IR_END_Y - 5.5, IR_PCB_Z - 7.0, IR_PCB_Z)    # trimmer, IC, resistors
    header = box(IR_X - 4, IR_X + 4, y0 - IR_HDR_L, y0 + 2.5, IR_PCB_Z - 2.5, IR_PCB_Z)
    screw = cylZ(2.75, IR_X, IR_HOLE_Y, IR_PCB_Z - 2.0, IR_PCB_Z)
    return down_to_carriage(union(pcb, *leds, parts, header, screw))


def hinge_bracket_left():
    """P4: hinge bracket (left; right = mirror). Robot frame, bolts to the top deck."""
    y0, y1 = 20.5, 24.5
    D = DECK_TOP
    prof = [(46, D), (62.8, D), (62.8, D - 6.0), (69.5, D - 6.0), (69.5, HZ - 2.0),
            (65, HZ + 5.5), (56, HZ + 5.5), (46, HZ - 4.0)]
    up = poly_y(prof, y0, y1)
    up = up.fuse(cylY(5.0, HX, HZ, y0, y1))
    flange = box(46, 55, y1, 33.0, DECK_TOP, DECK_TOP + 4)
    # down-stop ledge: its upper face is the arm's lower edge at TH_DOWN
    pts = [to_world(a, c, TH_DOWN) for a, c in ((10, -7), (16, -7), (16, -11), (10, -11))]
    ledge = poly_y(pts, 16.5, y0 + 0.5)
    b = union(up, flange, ledge)
    # keep 0.5 mm off the top deck's round edge (2 mm deck, top at DECK_TOP): the ledge reaches back under it
    b = b.cut(cylZ(DECK_R + 0.5, 0, 0, DECK_TOP - 2.0 - 0.5, DECK_TOP))
    b = b.cut(cylY(TAP_M3 / 2, HX, HZ, 10, 40))     # pin screw threads into the bracket (holds it); carriage turns on it
    for x in (50.5,):
        for y in (28.75,):
            b = b.cut(cylZ(CLR_M3 / 2, x, y, DECK_TOP - 7.5, DECK_TOP + 12.5))
    b = b.cut(cylZ(CLR_M3 / 2, 50.5, 28.75, DECK_TOP + 4, DECK_TOP + 22.5).fuse(cylZ(3.0, 50.5, 28.75, DECK_TOP + 4, DECK_TOP + 22.5)))
    return b


def hinge_bracket_right():
    return mirror_y(hinge_bracket_left())


def servo_cradle():
    """P5: servo cradle. Robot frame. MG90S lies on its side, shaft along -y."""
    sx, sz = SERVO_SHAFT
    front = sx + MG90S_SHAFT_FROM_END
    rear = front - MG90S_L
    wall_y = (SERVO_TOP_Y + MG90S_TAB_FROM_TOP + MG90S_TAB_T, SERVO_TOP_Y + MG90S_TAB_FROM_TOP + MG90S_TAB_T + 4.0)
    tab_c = (front + rear) / 2
    x0, x1 = tab_c - MG90S_TAB_L / 2 - 2.5, tab_c + MG90S_TAB_L / 2 + 2.5
    wall = box(x0, x1, wall_y[0], wall_y[1], DECK_TOP, sz + MG90S_W / 2 + 3.0)
    window = box(rear - 0.3, front + 0.3, wall_y[0] - 1, wall_y[1] + 1, sz - MG90S_W / 2 - 0.3, sz + MG90S_W / 2 + 0.3)
    base = box(x0, x1, wall_y[0], wall_y[1] + 12.0, DECK_TOP, DECK_TOP + 3.0)
    gusset = box(x0, x0 + 3, wall_y[1], wall_y[1] + 12.0, DECK_TOP, DECK_TOP + 14.0).fuse(
        box(x1 - 3, x1, wall_y[1], wall_y[1] + 12.0, DECK_TOP, DECK_TOP + 14.0))
    c = union(wall, base, gusset).cut(window)
    for dx in (-MG90S_HOLE_PITCH / 2, MG90S_HOLE_PITCH / 2):
        c = c.cut(cylY(TAP_M2 / 2, tab_c + dx, sz, wall_y[0] - 1, wall_y[1] + 1))
    for x in (x0 + 7, x1 - 8):          # front hole 8 mm in: its nut clears the top-deck standoff at (42, 27)
        c = c.cut(cylZ(CLR_M3 / 2, x, wall_y[1] + 7.0, DECK_TOP - 7.5, DECK_TOP + 12.5))
    # notch for the head of the top-deck standoff screw at (42, 27) (found by the full-robot collision check)
    c = c.cut(cylZ(3.5, 42.0, 27.0, DECK_TOP - 1, DECK_TOP + 20))
    return c


def servo_mg90s():
    """Purchased: MG90S reference body (robot frame)."""
    sx, sz = SERVO_SHAFT
    front = sx + MG90S_SHAFT_FROM_END
    rear = front - MG90S_L
    body = box(rear, front, SERVO_TOP_Y, SERVO_TOP_Y + MG90S_H, sz - MG90S_W / 2, sz + MG90S_W / 2)
    tab_c = (front + rear) / 2
    ty = SERVO_TOP_Y + MG90S_TAB_FROM_TOP
    tabs = box(tab_c - MG90S_TAB_L / 2, tab_c + MG90S_TAB_L / 2, ty, ty + MG90S_TAB_T, sz - MG90S_W / 2, sz + MG90S_W / 2)
    dome = cylY(5.9, sx, sz, SERVO_TOP_Y - 4.0, SERVO_TOP_Y)
    spline = cylY(2.4, sx, sz, SERVO_TOP_Y - 7.2, SERVO_TOP_Y - 4.0)
    return union(body, tabs, dome, spline)


def spool():
    """P7: tendon spool. Spool frame: axis = y, origin on the shaft axis at the groove
    centre; the horn side (+y) has a 2.2 mm recess for the MG90S round horn (Ø20)."""
    disc = cylY(SPOOL_DISC_R, 0, 0, 1.5, 4.5)
    groove = cylY(SPOOL_ROOT_R, 0, 0, -1.5, 1.5)
    flange = cylY(SPOOL_FLANGE_R, 0, 0, -2.5, -1.5)
    s = union(disc, groove, flange)
    s = s.cut(cylY(10.25, 0, 0, 2.3, 5.0))                           # horn recess
    s = s.cut(cylY(2.6, 0, 0, -5, 6))                                # horn screw access
    for ang in (0, 180):                                             # pilot holes, horn screws
        x = 8.0 * math.cos(math.radians(ang))
        s = s.cut(cylY(TAP_M2 / 2 - 0.1, x, 0, 0.3, 5.0))
    s = s.cut(cyl(0.6, (-8.0, 0, 4.7), (8.0, 0, 4.7)))               # tendon tie: chord hole, two outlets in the groove
    return s


def spool_placed():
    sx, sz = SERVO_SHAFT
    return spool().translate(Vector(sx, SPOOL_GROOVE_Y, sz))


def spring_anchor():
    """P8: return-band hook post, robot frame. The rubber band loops over the Ø4.4 post
    under the Ø7.2 cap (a steel spring's hook does the same). Band line at DECK_TOP + 7."""
    x, y = SPRING_ANCHOR_X, sum(GROOVE_S) / 2
    base = box(x - 6, x + 7, y - 5, y + 5, DECK_TOP, DECK_TOP + 3)
    post = cylZ(2.2, x - 2.5, y, DECK_TOP, DECK_TOP + 10)
    cap = cylZ(3.6, x - 2.5, y, DECK_TOP + 8.5, DECK_TOP + 10)
    a = union(base, post, cap)
    a = a.cut(cylZ(CLR_M3 / 2, x + 3.5, y, DECK_TOP - 7.5, DECK_TOP + 12.5))
    return a


# ----------------------------------------------------------------------------- assembly
GRIP_CLOSURE = 0.9         # deg: pads touch a 50 mm piece

def jaw_angle_closure(state):
    return {"open": -JAW_OPEN, "grip": GRIP_CLOSURE, "closed": -JAW_CLOSED}[state]


def jaws_placed(th_deg, closure_deg):
    """Both jaws in the robot frame. closure_deg > 0 closes (fingers move inwards)."""
    out = []
    for s, jaw, pad in ((1, jaw_left(), pad_left()), (-1, jaw_right(), mirror_y(pad_left()))):
        rot = -s * closure_deg
        j = jaw.fuse(pad).rotate(Vector(0, 0, 0), Vector(0, 0, 1), rot)
        j = j.translate(Vector(JAW_PIVOT[0], s * JAW_PIVOT[1], JAW_C))
        out.append(place_carriage(j, th_deg))
    return out


def pose(name):
    """Return dict part-name -> robot-frame shape for a pose."""
    th = {"down": TH_DOWN, "carry": TH_DOWN - LIFT_CARRY, "stow": TH_DOWN - LIFT_STOW}[name]
    closure = {"down": jaw_angle_closure("open"), "carry": GRIP_CLOSURE, "stow": jaw_angle_closure("closed")}[name]
    jl, jr = jaws_placed(th, closure)
    return {
        "carriage": place_carriage(carriage(), th),
        "jaw_left": jl,
        "jaw_right": jr,
        "paddle": paddle_placed(th),
        "ir_module": place_carriage(ir_module(), th),
        "bracket_left": hinge_bracket_left(),
        "bracket_right": hinge_bracket_right(),
        "servo_cradle": servo_cradle(),
        "servo": servo_mg90s(),
        "spool": spool_placed(),
        "spring_anchor": spring_anchor(),
        "pin": cylY(PIN_D / 2, HX, HZ, *PIN_L).fuse(cylY(PIN_D / 2, HX, HZ, *PIN_R)),
    }


def piece_cube(th_lift=0.0):
    """50 mm game piece seated against the paddle, robot frame (lifted with the carriage)."""
    p = box(PADDLE_FRONT_X, PADDLE_FRONT_X + 50, -25, 25, 0, 50)
    if th_lift:
        p = p.translate(Vector(-HX, 0, -HZ)).rotate(Vector(0, 0, 0), Vector(0, 1, 0), -th_lift).translate(Vector(HX, 0, HZ))
    return p


def tendon_tangent(th_deg):
    """Servo-side tendon: internal tangent between the spool (bottom-front) and the drum
    (top). Returns the two tangent points in (x, z)."""
    c1, r1 = (HX, HZ), DRUM_PITCH_R
    c2, r2 = SERVO_SHAFT, SPOOL_PITCH_R
    dx, dz = c2[0] - c1[0], c2[1] - c1[1]
    d = math.hypot(dx, dz)
    base = math.atan2(dz, dx)
    off = math.acos((r1 + r2) / d)
    # tangent point on the drum on the upper side (lift torque), on the spool lower side
    a1 = base - off
    p1 = (c1[0] + r1 * math.cos(a1), c1[1] + r1 * math.sin(a1))
    p2 = (c2[0] - r2 * math.cos(a1), c2[1] - r2 * math.sin(a1))
    return p1, p2
