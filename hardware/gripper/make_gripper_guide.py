"""Interactive 3-D gripper assembly guide (same viewer as the robot assembly guide).

    .venv/Scripts/python make_gripper_guide.py
        -> out_guide/gripper_assembly_guide.html            (one file, opens offline except three.js)
        -> out_guide/pub/index.html + guide_data.json         (for publishing)

Parts come from gripper_model.py (Rev D) in the DOWN pose on the robot; screws, ring and tendon are drawn simply.
Screws are the ones the team has: hinge M3x30 + M3x15, jaw pivots M3x20 + nut, jaw stops M3x8, paddle M3x30 + 2 nuts,
IR sensor M3x12, deck M3x10 + nut (2 brackets, 2 cradle, 1 band hook).
"""
import json
import math
import os
import shutil

import cadquery as cq
from cadquery import Vector

import gripper_model as g

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out_guide")
PUB = os.path.join(OUT, "pub")
TEMPLATE = os.path.join(HERE, "..", "assembly", "assembly_guide_template.html")
SHIFT = Vector(-70, 0, 0)                     # centre the gripper on the viewer's origin
TH = g.TH_DOWN

P = g.pose("down")


def cyl(r, a, b):
    a, b = Vector(*a), Vector(*b)
    return cq.Solid.makeCylinder(r, (b - a).Length, a, (b - a).normalized())


def carr(shape):
    return g.place_carriage(shape, TH)


def screw_c(a, y, c0, c1, r=1.5):          # screw along the carriage c axis
    return carr(cyl(r, (a, y, c0), (a, y, c1)))


# ------------------------------------------------------------------ simple purchased parts
sx, sy = g.stop_pin_xy()
ja, jy = g.JAW_PIVOT
c_low = g.PLATE_C[0]
stops = [screw_c(ja + sx, s * (jy + sy), c_low - 2.0, c_low + 8.0) for s in (1, -1)]
stop_heads = [screw_c(ja + sx, s * (jy + sy), c_low - 4.0, c_low - 2.0, 2.75) for s in (1, -1)]
pivots = [screw_c(ja, s * jy, c_low - 2.0, c_low + 18.0) for s in (1, -1)]
pivot_heads = [screw_c(ja, s * jy, c_low - 4.0, c_low - 2.0, 2.75) for s in (1, -1)]
pivot_nuts = [screw_c(ja, s * jy, g.JAW_C + g.JAW_H / 2, g.JAW_C + g.JAW_H / 2 + 2.4, 3.2) for s in (1, -1)]
ring = carr(cq.Solid.makeTorus(2.0, 0.4, Vector(25, 0, -3.7), Vector(0, 0, 1)))
pa, pc = g.PADDLE_PIVOT_AC
paddle_axle = carr(cyl(1.5, (pa, -15, pc), (pa, 15, pc)))
paddle_nuts = carr(cyl(3.2, (pa, 15, pc), (pa, 19.8, pc)))
ir_screw = cq.Solid.makeCylinder(1.5, 12, Vector(g.IR_X, g.IR_HOLE_Y, g.IR_PCB_Z - 2), Vector(0, 0, 1))
ir_screw = g.place_carriage(g.down_to_carriage(ir_screw), TH)
hinge_l = cyl(1.5, (g.HX, 24.5 + 2, g.HZ), (g.HX, -5.5, g.HZ))
hinge_r = cyl(1.5, (g.HX, -24.5 - 2, g.HZ), (g.HX, -9.5, g.HZ))
hinge_heads = [cyl(2.75, (g.HX, 24.5, g.HZ), (g.HX, 27.5, g.HZ)), cyl(2.75, (g.HX, -24.5, g.HZ), (g.HX, -27.5, g.HZ))]
D = g.DECK_TOP
deck_bolts = []
for x, y in ((50.5, 28.75), (50.5, -28.75)):
    deck_bolts.append(cq.Solid.makeCylinder(1.5, 12, Vector(x, y, D - 6), Vector(0, 0, 1)))
deck_ref = cq.Solid.makeCylinder(g.DECK_R, 2, Vector(0, 0, D - 2))

# ------------------------------------------------------------------ steps
STEPS = []


def step(id_, title, phase, html, need, parts, view="iso", target=100):
    STEPS.append(dict(id=id_, title=title, phase=phase, view=view, target=target, html=html, need=need, parts=parts))


C_PLA, C_JAW, C_MET, C_DARK = "#f2f2ee", "#d9d2f5", "#9aa3ab", "#2a2f33"
step("clean", "Clean the prints", "now",
     "<p>Remove supports and strings. Run a <b>3.3 mm drill by hand</b> through the hinge holes (the carriage tube and both "
     "brackets) so the hinge screws turn freely. <b>Never drill a 2.5 mm hole</b>: those are for screws that cut their own "
     "thread. Sand the two drum grooves and the tendon hole in the cross-web smooth: the line slides there.</p>",
     [], [("P1 carriage", P["carriage"], C_PLA, 1)])
step("stops", "Jaw stops", "now",
     "<p>Screw an <b>M3&times;8</b> up from below through each stop hole in the carriage plate. It cuts its own thread: turn "
     "slowly, stop when snug. Its tip must stand up where the jaw's curved slot will be.</p>",
     ["2 &times; M3&times;8"], [("jaw stop M3x8", s, C_MET, 1) for s in stops] + [("jaw stop head", h, C_MET, 1) for h in stop_heads])
step("jaws", "Jaws", "now",
     "<p>Glue a silicone pad into each jaw's 0.5 mm recess (CA, press flat). Put each jaw on the plate with the stop screw's "
     "tip in its curved slot. <b>M3&times;20 from below</b>: it threads into the plate, passes up through the jaw, nut on top. "
     "Snug, back off 1/8 turn, a drop of nail varnish on the nut.</p><p class='tip'>Check: each jaw swings freely between "
     "its stops and falls open under its own weight.</p>",
     ["2 &times; M3&times;20", "2 &times; M3 nut", "2 silicone pads 40&times;10&times;1.5", "CA glue"],
     [("jaw left (P2)", P["jaw_left"], C_JAW, 1), ("jaw right (P3)", P["jaw_right"], C_JAW, 1)]
     + [("jaw pivot M3x20", s, C_MET, 1) for s in pivots] + [("pivot head", h, C_MET, 1) for h in pivot_heads]
     + [("pivot nut", n, C_MET, 1) for n in pivot_nuts])
step("jawtendon", "Jaw tendons and ring", "now",
     "<p>Each jaw tab has two 1.2 mm holes. Thread an 80 mm piece of 0.3 mm braided line in through the upper hole from "
     "behind, out of the front, back through the lower hole, and knot the tail to the standing part behind the tab (clinch "
     "knot + a drop of CA). Pass both strands through the <b>4 mm ring</b> and knot them together so the ring slides: it "
     "shares the pull equally.</p><p class='tip'>Next step: hook the small spring / O-ring between the two posts on the jaws "
     "(under their caps). The jaws must snap open to their stop, about 74 mm between the pad tips.</p>",
     ["0.3 mm braided line, 2 &times; 80 mm", "4 mm split ring", "jaw spring / O-ring"], [("equalising ring", ring, C_MET, 1)])
step("paddle", "Back-stop paddle", "now",
     "<p>Hang the paddle (P6) between the two ears under the carriage plate on the <b>M3&times;30</b>. First nut snug, back "
     "off 1/8 turn, hold it with pliers and tighten the second nut against it.</p><p class='tip'>Check: the paddle hangs "
     "against the stop block behind it (gap 0.2 mm or less) and can't swing back.</p>",
     ["1 &times; M3&times;30", "2 &times; M3 nut"],
     [("back-stop paddle (P6)", P["paddle"], "#ffd36b", 1), ("paddle axle M3x30", paddle_axle, C_MET, 1),
      ("paddle nuts", paddle_nuts, C_MET, 1)])
step("ir", "IR sensor", "now",
     "<p>Plug 3 female jumpers onto the HW-201's pins (VCC orange, GND black, OUT brown). Slide a 3-5 mm black heat-shrink "
     "sleeve over each LED. Hold it under the shelf on the carriage's <b>right</b> arm: LEDs pointing <b>down</b>, pins towards "
     "the robot's right, between the two rails. Self-tap the <b>M3&times;12</b> up through its hole into the shelf.</p>",
     ["1 &times; M3&times;12", "HW-201 IR module", "black heat-shrink"],
     [("HW-201 IR module", P["ir_module"], "#2f6f4f", 1), ("IR screw M3x12", ir_screw, C_MET, 1)])
step("servo", "Servo into the cradle", "later",
     "<p>Push the MG90S through the cradle (P5) window, shaft side out, tabs against the wall. Fix it with the <b>2 screws "
     "from the servo's own bag</b>.</p>",
     ["MG90S servo", "2 servo screws (servo bag)"],
     [("top deck (reference)", deck_ref, "#a9d2f3", 0.35), ("servo cradle (P5)", P["servo_cradle"], C_PLA, 1),
      ("MG90S servo", P["servo"], "#1565c0", 1)], target=95)
step("deck", "Brackets, cradle and band hook on the deck", "later",
     "<p>Push the servo plug down through the servo-cable hole first. Then bolt to the top deck with <b>M3&times;10 + nut</b>, "
     "nuts underneath: the servo cradle (2), each hinge bracket (1 each, deck holes x 50.5, y &plusmn;28.75) and the band hook "
     "post P8 (1, behind the cradle on the centre line).</p>",
     ["5 &times; M3&times;10", "5 &times; M3 nut"],
     [("hinge bracket left (P4)", P["bracket_left"], C_PLA, 1), ("hinge bracket right (P4)", P["bracket_right"], C_PLA, 1),
      ("band hook post (P8)", P["spring_anchor"], C_PLA, 1)] + [("bracket bolt M3x10", b, C_MET, 1) for b in deck_bolts],
     target=95)
step("hinge", "Hinge", "later",
     "<p>Hold the carriage between the brackets (a washer each side if you have them). Screw the <b>M3&times;30</b> in from the "
     "<b>left</b> bracket's outer face and the <b>M3&times;15</b> from the <b>right</b>. Both thread into the brackets; the "
     "carriage turns on their smooth shanks. Snug the heads only.</p><p class='tip'>Check: the carriage swings freely and "
     "rests on the bracket ledges with the arm 55&deg; down.</p>",
     ["1 &times; M3&times;30 (left)", "1 &times; M3&times;15 (right)", "2 washers (optional)"],
     [("hinge M3x30 (left)", hinge_l, C_MET, 1), ("hinge M3x15 (right)", hinge_r, C_MET, 1)]
     + [("hinge screw head", h, C_MET, 1) for h in hinge_heads], target=95)
step("spool", "Servo to 0&deg;, then the spool", "later",
     "<p>Connect the servo, battery on, and put it at <b>0&deg;</b> (ask Claude). Screw the round horn into the spool's recess "
     "with the horn's small screws, press the spool onto the spline at 0&deg;, fit the centre screw through the access hole.</p>",
     ["round horn + 3 screws (servo bag)"], [("spool (P7)", P["spool"], "#ffca28", 1)], target=105)
step("tendon", "Main tendon", "later",
     "<p>Pre-stretch the line: pull it hard 3-4 times. Tie it to the ring, lead it back through the cross-web hole, over the "
     "<b>front</b> of the drum in the right-hand groove, to the spool. Thread it through the spool's tie hole (in at one "
     "outlet, out at the other) and knot it with the servo at 0&deg;. Wind on the slack until the jaws just start to move, "
     "then a drop of CA on the knot.</p>", ["0.3 mm braided line, ~0.4 m"], [], target=100)
step("band", "Return band", "later",
     "<p>A 40 mm cord through the drum's left-groove tie hole (in at the upper outlet, out at the lower), knotted, wrapped "
     "about 15&deg; under the drum towards the rear. Lark's head it to a #16 rubber band; loop the band over the P8 post under "
     "its cap. In the DOWN pose it should pull about 1.7 N. Replace the band every practice day.</p>",
     ["#16 rubber band", "40 mm cord"], [], target=95)
step("wiring", "Wiring", "later",
     "<p>Servo plug on the <b>SERVO</b> connector: orange SIG, red 5V5, brown GND. IR sensor: <b>OUT</b> onto the BUTTONS START "
     "pin; VCC and GND to the second branches of the IMU's 3V3 / GND Y-leads. Tie the wires to the carriage arm with slack "
     "for the swing.</p><p class='tip'>Swing the claw by hand from folded to down: nothing may pull tight or catch.</p>",
     [], [], target=95)
step("close", "Set-up checks", "later",
     "<p>With Claude on USB and the battery for the servo:</p><ul>"
     "<li><b>IR knob</b>: a piece's top 25 mm under the LEDs turns the OUT light on; the floor alone leaves it off.</li>"
     "<li><b>OPEN 0&deg;</b>: jaws on the open stop, carriage on the ledges, tendon just slack.</li>"
     "<li><b>Sweep 0&rarr;35&deg;</b> with no piece: the jaws close fully (~31&deg;) before the carriage lifts.</li>"
     "<li><b>GRIP 21&deg;</b>: pads touch the piece, carriage lifts 3&deg; or less.</li>"
     "<li><b>CARRY 33&deg;</b>: piece 4-6 mm off the floor, no slip when shaken.</li>"
     "<li><b>STOW 156&deg;</b>: claw upright, clear of the front sonar, servo not buzzing.</li>"
     "<li><b>OPEN from CARRY</b>: the piece is set down level before the jaws open.</li></ul>",
     [], [], target=100)

# tendon and band as 'wires' (robot mm)
p1, p2 = g.tendon_tangent(TH)
path = [(p2[0], -2.75, p2[1]), (p1[0], -2.75, p1[1])]
a1 = math.degrees(math.atan2(p1[1] - g.HZ, p1[0] - g.HX))
for ang in range(int(a1), -40, -8):
    path.append((g.HX + 6 * math.cos(math.radians(ang)), -2.75, g.HZ + 6 * math.sin(math.radians(ang))))
for a, c in ((11, -5.5), (25, -3.7)):
    x, z = g.to_world(a, c, TH)
    path.append((x, -2.75 if a < 20 else 0, z))
band = [(g.HX - 2, 2.75, g.HZ - 6), (g.SPRING_ANCHOR_X - 2.5, 2.75, D + 7)]
k_tendon = [s["id"] for s in STEPS].index("tendon")
k_band = [s["id"] for s in STEPS].index("band")


def shifted(pts):
    return [round(v, 1) for p in pts for v in (p[0] + SHIFT.x, p[1], p[2])]


WIRES = [{"s": k_tendon, "c": "#1f6fd1", "n": "main tendon (spool -> drum -> web hole -> ring)", "p": shifted(path)},
         {"s": k_band, "c": "#d24b4b", "n": "return band (drum -> P8 post)", "p": shifted(band)}]


def tess(s):
    s = s.translate(SHIFT)
    vs, tris = s.tessellate(0.2, 0.4)
    return [round(c, 1) for v in vs for c in (v.x, v.y, v.z)], [i for t in tris for i in t]


def build():
    steps_out, parts, total = [], [], {}
    for k, s in enumerate(STEPS):
        steps_out.append({"id": s["id"], "title": s["title"], "phase": s["phase"], "view": s["view"], "target": s["target"],
                          "html": s["html"], "need": s["need"], "wires": ""})
        for name, solid, col, op in s["parts"]:
            v, i = tess(solid)
            parts.append({"n": name, "s": k, "c": col, "o": op, "v": v, "i": i})
    tot = [("M3&times;30 (hinge left, paddle axle)", 2), ("M3&times;20 (jaw pivots)", 2), ("M3&times;15 (hinge right)", 1),
           ("M3&times;12 (IR sensor)", 1), ("M3&times;10 (deck: 2 brackets, 2 cradle, 1 band hook)", 5),
           ("M3&times;8 (jaw stops)", 2), ("M3 nuts", 9), ("servo screw bag (2 tab, 2 horn, 1 centre)", 1),
           ("0.3 mm braided line", "0.6 m"), ("4 mm split ring", 1), ("jaw spring / O-ring", 1), ("#16 rubber band", 1),
           ("silicone pads 40&times;10&times;1.5", 2), ("HW-201 IR module", 1), ("MG90S servo", 1)]
    return {"steps": steps_out, "parts": parts, "total": tot, "wires": WIRES}


def main():
    data = build()
    tpl = open(TEMPLATE, encoding="utf-8").read()
    reps = [
        ("<title>PeraBot Assembly Guide</title>", "<title>PeraBot Gripper Assembly Guide</title>"),
        ("<h1>PeraBot Assembly Guide</h1>", "<h1>PeraBot Gripper Assembly Guide (Rev D)</h1>"),
        ("Mechanical build of the robot, in order. Steps marked <span class=\"chip now\">now</span> can be done while the main board is\n"
         "    still being soldered. Steps marked <span class=\"chip later\">later</span> wait for the finished board. Every screw stack is drawn to scale.",
         "Build of the tendon gripper, in order. Steps marked <span class=\"chip now\">now</span> are done on the bench; steps marked "
         "<span class=\"chip later\">later</span> are done on the robot. Screws are the ones you have: nothing extra to buy."),
        ("<span>M-F spacer = male thread (stud) on one end, female on the other.</span>",
         "<span>2.5 mm holes: the M3 screw cuts its own thread - never drill them bigger, stop when snug.</span>"),
        ("<span>Acrylic parts are 2 mm.</span>", "<span>Moving joints: snug, then back off 1/8 turn.</span>"),
        ("Everything you need, whole robot", "Everything you need for the gripper"),
        ("Counted from the 3-D model, plus the parts it doesn't draw (motor bolts, M2 screws, gripper internals).",
         "Screws from your stock (2026-12-09) and the other parts of the gripper."),
        ('"Now, while the board is being soldered" : "Later, once the main board is finished"',
         '"On the bench" : "On the robot"'),
        ('"can be done now" : "after the main board is soldered"', '"on the bench" : "on the robot"'),
        ('const KEY = "perabot-assembly-v1";', 'const KEY = "perabot-gripper-v1";'),
        ('<figure id="fig-bottom"><img src="__IMG__layout_bottom_deck.png" alt="Bottom deck layout, top view, front up"><figcaption>Bottom deck from above, front up. Dashed parts are under the deck.</figcaption></figure>',
         '<figure id="fig-bottom"><img src="__IMG__D01_general_arrangement_side.png" alt="Gripper side view"><figcaption>Side view: claw down (black) and folded (grey dashed).</figcaption></figure>'),
        ('<figure id="fig-top"><img src="__IMG__layout_top_deck.png" alt="Top deck layout, top view, front up"><figcaption>Top deck from above, front up.</figcaption></figure>',
         '<figure id="fig-top"><img src="__IMG__IR_shelf_sketch.png" alt="IR sensor shelf"><figcaption>IR sensor under its shelf: LEDs down, pins to the right.</figcaption></figure>'),
    ]
    for a, b in reps:
        if a not in tpl:
            print("WARNING template text not found:", a[:60])
        tpl = tpl.replace(a, b)
    js = json.dumps(data, separators=(",", ":"))
    os.makedirs(PUB, exist_ok=True)
    for f in ("D01_general_arrangement_side.png", "IR_shelf_sketch.png"):
        shutil.copy(os.path.join(HERE, "drawings", f), os.path.join(PUB, f))
        shutil.copy(os.path.join(HERE, "drawings", f), os.path.join(OUT, f))
    open(os.path.join(OUT, "gripper_assembly_guide.html"), "w", encoding="utf-8").write(
        tpl.replace("/*__DATA__*/null", js).replace("__IMG__", ""))
    open(os.path.join(PUB, "index.html"), "w", encoding="utf-8").write(tpl.replace("__IMG__", ""))
    open(os.path.join(PUB, "guide_data.json"), "w", encoding="utf-8").write(js)
    print("written", OUT, f"{len(js) / 1e6:.1f} MB data,", len(data["parts"]), "parts,", len(data["steps"]), "steps")


if __name__ == "__main__":
    main()
