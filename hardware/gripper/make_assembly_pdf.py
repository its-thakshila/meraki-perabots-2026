"""Gripper Rev D assembly guide (printable) -> drawings/Gripper_RevD_assembly_guide.pdf

    python make_assembly_pdf.py          (any Python with matplotlib; run make_outputs.py first for the drawings)

Screws are the ones the team has (2026-12-09): M3 x 30 x3, M3 x 20 x3, M3 x 15 x4, M3 x 12 x1, M3 x 10 x6, M3 x 8 x2, 11 nuts.
"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.image as mpimg
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

HERE = os.path.dirname(os.path.abspath(__file__))
DRW = os.path.join(HERE, "drawings")
PDF = os.path.join(DRW, "Gripper_RevD_assembly_guide.pdf")
A4P, A4L = (8.27, 11.69), (11.69, 8.27)

SCREWS = [  # where, screw, qty, how
    ("Hinge, LEFT bracket", "M3 x 30", 1, "in from the left bracket's outer face, threads into the bracket"),
    ("Hinge, RIGHT bracket", "M3 x 15", 1, "in from the right bracket's outer face, threads into the bracket"),
    ("Jaw pivots", "M3 x 20 + nut", 2, "from below into the plate, up through the jaw, nut on top"),
    ("Jaw stops", "M3 x 8", 2, "up through the stop holes in the plate (self-tap), tip in the jaw's arc slot"),
    ("Back-stop paddle axle", "M3 x 30 + 2 nuts", 1, "through both carriage ears and the paddle, 2 nuts locked"),
    ("IR sensor (HW-201)", "M3 x 12", 1, "up through the module's hole into the shelf boss (self-tap)"),
    ("Hinge brackets to deck", "M3 x 10 + nut", 2, "one per bracket, deck holes (50.5, +-28.75)"),
    ("Servo cradle to deck", "M3 x 10 + nut", 2, "the two holes in the cradle base"),
    ("Band hook post to deck", "M3 x 10 + nut", 1, "the hole in the hook base"),
    ("Servo into cradle", "servo's own screws", 2, "the 2 self-tapping screws in the MG90S bag"),
    ("Horn to spool", "horn's small screws", 2, "the 2 smallest screws in the servo bag (or CA glue + wire)"),
    ("Horn to servo", "servo horn screw", 1, "the centre screw in the servo bag, through the spool access hole"),
]
TOTALS = [("M3 x 30", 2, 3), ("M3 x 20", 2, 3), ("M3 x 15", 1, 4), ("M3 x 12", 1, 1), ("M3 x 10", 5, 6), ("M3 x 8", 2, 2),
          ("M3 nuts", 9, 11)]


def page(size, title):
    fig = plt.figure(figsize=size)
    fig.text(0.05, 0.955, title, fontsize=15, weight="bold")
    fig.text(0.05, 0.932, "PeraBot gripper Rev D (2026-12-09) - tendon, IR back-stop - assembly", fontsize=8.5, color="0.35")
    return fig


def text(fig, x, y, lines, size=9.2, dy=0.021):
    for ln in lines:
        fig.text(x, y, ln.strip("*"), fontsize=size, weight="bold" if ln.startswith("**") else "normal")
        y -= dy
    return y


def image_page(pdf, title, fn, note):
    path = os.path.join(DRW, fn)
    if not os.path.exists(path):
        return
    fig = page(A4L, title)
    ax = fig.add_axes([0.03, 0.08, 0.94, 0.83])
    ax.imshow(mpimg.imread(path)); ax.axis("off")
    fig.text(0.05, 0.04, note, fontsize=8.5)
    pdf.savefig(fig); plt.close(fig)


def p_screws(pdf):
    fig = page(A4P, "1. Screws - which one goes where")
    y = 0.89
    for i, row in enumerate([("Where", "Screw", "Qty", "How")] + SCREWS):
        for x, cell in zip((0.05, 0.31, 0.47, 0.52), (row[0], row[1], str(row[2]), row[3])):
            fig.text(x, y, cell, fontsize=7.8 if i else 8.5, weight="bold" if i == 0 else "normal")
        y -= 0.028
    y -= 0.015
    fig.text(0.05, y, "Totals against your stock", fontsize=10, weight="bold"); y -= 0.028
    for name, need, have in TOTALS:
        fig.text(0.07, y, f"{name:10s}  need {need}   have {have}   spare {have - need}", fontsize=9, family="monospace")
        y -= 0.022
    y -= 0.015
    text(fig, 0.05, y, [
        "**Rules for screws in printed parts",
        "  - 2.5 mm holes are for M3 screws to CUT THEIR OWN THREAD. Never drill them bigger.",
        "    Turn slowly, back out once to clear, then drive in. Stop as soon as it is snug (PETG strips easily).",
        "  - 3.3-3.4 mm holes are clearance holes: the screw must turn freely in them.",
        "  - Moving joints (jaw pivots, paddle, hinge): snug, then back off 1/8 turn. Lock nuts with a second nut",
        "    or a drop of nail varnish on the thread - never glue a moving joint.",
        "",
        "**Other parts",
        "  MG90S servo (with its screw bag and round horn) - HW-201 IR module - 0.3 mm braided fishing line (0.5 m)",
        "  4 mm split ring (equalising ring) - jaw opener spring / O-ring - #16 rubber band - 2 silicone pads",
        "  40 x 10 x 1.5 mm - CA glue - 3-5 mm black heat-shrink (LED sleeves) - washers (2, optional, hinge)",
        "",
        "**Printed parts (from the print shop)",
        "  P1 carriage, P2 / P3 jaws, P4 hinge brackets x2, P5 servo cradle, P6 paddle, P7 spool, P8 band hook",
    ], size=8.8, dy=0.021)
    pdf.savefig(fig); plt.close(fig)


def p_steps1(pdf):
    fig = page(A4P, "2. Assembly - on the bench")
    text(fig, 0.05, 0.89, [
        "**Step 1 - Clean the prints",
        "  Remove supports and strings. Run a 3.3 mm drill by hand through the two HINGE holes (P1 tube, both P4",
        "  brackets) so the screws turn freely. Do NOT drill any 2.5 mm hole. Sand the two drum grooves and the",
        "  tendon hole in the cross-web smooth with fine paper - the line slides there.",
        "",
        "**Step 2 - Jaw stops   [2 x M3 x 8]",
        "  Screw an M3 x 8 up from below through each stop hole in the carriage plate (self-tap). Its tip must",
        "  stand up into where the jaw's curved slot will be.",
        "",
        "**Step 3 - Jaws   [2 x M3 x 20 + 2 nuts]",
        "  Glue a silicone pad into each jaw's 0.5 mm recess (CA, press flat). Put each jaw on the plate with the",
        "  stop screw's tip in its curved slot. M3 x 20 from BELOW: it threads into the plate, passes up through",
        "  the jaw, nut on top. Snug, back off 1/8 turn, a drop of nail varnish on the nut.",
        "  CHECK: each jaw swings freely between its stops and falls open under its own weight.",
        "",
        "**Step 4 - Jaw tendons and ring",
        "  Each jaw tab has two 1.2 mm holes. Thread an 80 mm piece of line in through the upper hole from behind,",
        "  out of the front, back through the lower hole, and knot the tail to the standing part behind the tab",
        "  (clinch knot + a drop of CA). Pass both strands through the 4 mm ring and knot them together so the",
        "  ring can slide: it shares the pull equally between the jaws.",
        "",
        "**Step 5 - Jaw opener",
        "  Hook the small spring / O-ring between the two posts on the jaws (under their caps).",
        "  CHECK: the jaws snap open to their stop (about 74 mm between the pad tips).",
        "",
        "**Step 6 - Back-stop paddle   [M3 x 30 + 2 nuts]",
        "  Hang P6 between the two ears under the carriage plate on the M3 x 30. First nut snug, back off 1/8 turn,",
        "  hold it with pliers and tighten the second nut against it.",
        "  CHECK: the paddle hangs against the stop block behind it (gap 0.2 mm or less) and can't swing back.",
        "",
        "**Step 7 - IR sensor   [M3 x 12]",
        "  Plug 3 female jumpers onto its pins (or solder wires): VCC orange, GND black, OUT brown.",
        "  Slide a 3-5 mm black heat-shrink sleeve over each LED (narrows the beam).",
        "  Hold it under the shelf on the carriage's right arm: LEDs pointing DOWN, pins towards the robot's right,",
        "  between the two rails. Self-tap the M3 x 12 up through its hole into the shelf.",
    ], size=8.9, dy=0.0205)
    pdf.savefig(fig); plt.close(fig)


def p_steps2(pdf):
    fig = page(A4P, "3. Assembly - on the robot")
    text(fig, 0.05, 0.89, [
        "**Step 8 - Servo into the cradle   [servo's 2 screws]",
        "  Push the MG90S through the P5 window, shaft side out, tabs against the wall; fix with its own 2 screws.",
        "",
        "**Step 9 - Deck parts   [5 x M3 x 10 + 5 nuts]",
        "  Push the servo plug down through the servo-cable hole first. Then bolt to the top deck, nuts underneath:",
        "  servo cradle P5 (2 screws), hinge brackets P4 left and right (1 screw each, deck holes x 50.5, y +-28.75),",
        "  band hook P8 (1 screw, behind the cradle on the centre line).",
        "",
        "**Step 10 - Hinge   [M3 x 30 left, M3 x 15 right]",
        "  Hold the carriage between the brackets (a washer each side if you have them). Screw the M3 x 30 in from",
        "  the LEFT bracket's outer face, the M3 x 15 from the RIGHT. Both thread into the brackets; the carriage",
        "  turns on their smooth shanks. Snug the heads only.",
        "  CHECK: the carriage swings freely and rests on the bracket ledges in the DOWN pose (arm 55 deg down).",
        "",
        "**Step 11 - Servo to 0 deg, then the spool",
        "  Connect the servo, battery on, and put it at 0 deg (ask Claude: 'servo to 0'). Screw the round horn into",
        "  the spool's recess with the horn's small screws, press the spool onto the spline at 0 deg, fit the centre",
        "  screw through the access hole.",
        "",
        "**Step 12 - Main tendon (0.3 mm braided line)",
        "  Pre-stretch the line: pull it hard between your hands 3-4 times. Tie it to the ring, lead it back through",
        "  the cross-web hole, over the FRONT of the drum in the right-hand groove, to the spool. Thread it through the",
        "  spool's tie hole (in at one outlet in the groove, out at the other) and knot it with the servo at 0 deg.",
        "  Wind on the slack until the jaws just start to move, then a drop of CA on the knot.",
        "",
        "**Step 13 - Return band",
        "  40 mm cord through the drum's left-groove tie hole (in at the upper outlet, out at the lower), knot it,",
        "  wrap it about 15 deg under the drum towards the rear. Lark's head it to one end of the rubber band; loop the",
        "  band's other end over the P8 post under its cap. In the DOWN pose it should pull about 1.7 N (move P8 or",
        "  shorten the cord). Replace the band every practice day - rubber creeps.",
        "",
        "**Step 14 - Wiring",
        "  Servo plug on the SERVO connector: orange on SIG, red on 5V5, brown on GND.",
        "  IR sensor: OUT onto the BUTTONS START pin; VCC and GND to the second branches of the IMU's 3V3 / GND",
        "  Y-leads. Tie the wires to the carriage arm with enough slack to swing from STOW to DOWN.",
        "  Swing the claw by hand from folded to down: nothing may pull tight or catch.",
    ], size=8.9, dy=0.0205)
    pdf.savefig(fig); plt.close(fig)


def p_cal(pdf):
    fig = page(A4P, "4. Set-up and checks (with Claude on USB, battery for the servo)")
    rows = [("Check", "Pass", "If not"),
            ("IR knob", "piece top 25 mm under the LEDs -> OUT light ON;", "turn the knob, retest"),
            ("", "floor only (75 mm) -> OFF. Blue and green piece.", ""),
            ("OPEN 0 deg", "jaws on the open stop, carriage on the ledges,", "re-tie the tendon at the spool"),
            ("", "tendon just slack", ""),
            ("Sweep 0 -> 35 deg, no piece", "jaws close fully (~31 deg) BEFORE the", "weaker jaw spring or"),
            ("", "carriage starts to lift", "stiffer return band"),
            ("GRIP 21 deg, piece in", "pads touch both sides, carriage lifts <= 3 deg", "GRIP +-2 deg"),
            ("CARRY 33 deg", "piece 4-6 mm off the floor, no slip when shaken", "CARRY +-2 deg"),
            ("STOW 156 deg", "claw upright, nothing in front of the front sonar,", "STOW down 2 deg at a time"),
            ("", "servo not buzzing", ""),
            ("OPEN from CARRY", "piece set down level, jaws open only after it lands", "stiffer return band"),
            ("Back-stop", "piece pushed onto the paddle -> sensor ON", "re-seat the sensor / knob")]
    y = 0.88
    for i, r in enumerate(rows):
        for x, cell in zip((0.05, 0.3, 0.72), r):
            fig.text(x, y, cell, fontsize=8.6, weight="bold" if i == 0 else "normal")
        y -= 0.026
    text(fig, 0.05, y - 0.02, [
        "**Firmware angles (hw.h)",
        "  OPEN 0, GRIP 21, CARRY 33, STOW 156 deg. Claude changes them after these checks and re-uploads.",
        "  Grab-and-slide: board.cpp SLIDE = true keeps the jaws at GRIP and slides the piece (try it on the real",
        "  gripper; lifting is the default).",
        "",
        "**Before every run",
        "  - Tendon knots tight, line not frayed at the drum or the web hole.",
        "  - Rubber band in good condition.",
        "  - Jaws swing freely; paddle hangs on its stop; IR sensor light OFF with no piece.",
    ], size=8.9, dy=0.022)
    pdf.savefig(fig); plt.close(fig)


with PdfPages(PDF) as pdf:
    p_screws(pdf)
    p_steps1(pdf)
    p_steps2(pdf)
    p_cal(pdf)
    image_page(pdf, "5. General arrangement (D01)", "D01_general_arrangement_side.png",
               "Black = claw down, grey dashed = folded (STOW). The tendon runs from the spool over the drum to the jaws.")
    image_page(pdf, "6. Carriage P1 (D03)", "D03_P1_carriage.png", "Jaw pivot holes 2.5 (self-tap), stop holes 2.5, "
               "hinge 3.3, paddle axle 3.4, IR shelf on the right arm.")
    image_page(pdf, "7. IR sensor shelf", "IR_shelf_sketch.png", "Module LEDs down, pins to the robot's right, one M3 x 12 "
               "up through its hole into the boss.")
    image_page(pdf, "8. Tendon routing and servo sequence (D07)", "D07_tendon_routing_and_sequence.png",
               "Jaws close first (weak jaw spring), then the carriage lifts (return band).")
print(PDF)
