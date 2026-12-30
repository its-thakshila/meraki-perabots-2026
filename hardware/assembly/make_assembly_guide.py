"""Step-by-step mechanical assembly guide, built from the same 3-D model as the collision check.

    hardware/gripper/.venv/Scripts/python hardware/assembly/make_assembly_guide.py
        -> hardware/assembly/out/assembly_guide.html        (one file, opens offline)
        -> hardware/assembly/out/guide_pub/index.html + guide_data.json   (the same page, data beside it, for publishing)

Every part in the 3-D viewer belongs to the first step whose matcher picks it up, so the guide can't drift
from the model: the per-step screw / spacer / nut counts below are counted from the model's own parts.
Stack drawings are to scale (5 px per mm).
"""
import json
import os
import re
import sys
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import make_robot_3d as r                     # noqa: E402  (builds every solid on import)
import wire_lengths as wl                     # noqa: E402

md = r.md
OUT = os.path.join(HERE, "out")
PUB = os.path.join(OUT, "guide_pub")


# ============================================================================ steps
def has(*subs):
    return lambda n, g, c: any(s in n for s in subs)


def mb_front(n, g, c):
    return ("main board (24.59" in n) or (n == "10 mm spacer to the bottom deck" and c[0] > 0)


STEPS = []          # dict(id, title, phase, view, target, match, html, extra)


WIRES = {}          # step id -> html of the "wires first" box


def step(id_, title, phase, view, match, html, extra=(), target=45):
    STEPS.append(dict(id=id_, title=title, phase=phase, view=view, target=target, match=match, html=html,
                      extra=list(extra)))


# ---------------------------------------------------------------- stack drawings (to scale)
PX = 5.0            # px per mm
STYLE = {           # kind -> (width mm, css class)
    "head": (5.5, "metal2"), "nut": (6.4, "metal"), "washer": (7.0, "metal"), "acrylic": (22.0, "acr"),
    "deck": (26.0, "acr"), "pcb": (18.0, "pcb"), "spacer": (5.5, "brass"), "flange": (16.0, "metal3"),
    "board": (18.0, "pcb"), "plastic": (16.0, "plast"),
}


def stack_svg(title, layers, bolts=(), note=None):
    """layers: top to bottom, (kind, label, thickness_mm[, opts]). opts: stud='down'|'up' (6 mm M-F stud).
    bolts: (label, length_mm, start_layer_index, direction 'down'|'up'): shank starts at the bottom (down)
    or top (up) of that layer, which is the head."""
    y = 0.0
    pos = []
    for L in layers:
        pos.append((y, y + L[2]))
        y += L[2]
    H = y
    cx, top = 70.0, 14.0
    W = 330
    hpx = top + H * PX + 16
    out = [f'<svg viewBox="0 0 {W} {hpx:.0f}" width="{W}" height="{hpx:.0f}" role="img" aria-label="{title}">']
    Y = lambda mm: top + mm * PX
    # layers
    for (L, (y0, y1)) in zip(layers, pos):
        kind, label, t = L[0], L[1], L[2]
        opts = L[3] if len(L) > 3 else {}
        w, cls = STYLE[kind]
        wp = w * PX
        if kind in ("deck", "acrylic", "pcb", "board", "flange", "plastic"):
            # pierced plate: two pieces with a 3.2 mm hole
            hole = 3.2 * PX / 2
            out.append(f'<rect class="{cls}" x="{cx - wp / 2:.1f}" y="{Y(y0):.1f}" width="{wp / 2 - hole:.1f}" height="{t * PX:.1f}"/>')
            out.append(f'<rect class="{cls}" x="{cx + hole:.1f}" y="{Y(y0):.1f}" width="{wp / 2 - hole:.1f}" height="{t * PX:.1f}"/>')
        else:
            out.append(f'<rect class="{cls}" x="{cx - wp / 2:.1f}" y="{Y(y0):.1f}" width="{wp:.1f}" height="{t * PX:.1f}" rx="1"/>')
        if kind == "spacer":
            st = opts.get("stud")
            if st == "down":
                out.append(f'<rect class="brass" x="{cx - 1.5 * PX:.1f}" y="{Y(y1):.1f}" width="{3 * PX:.1f}" height="{6 * PX:.1f}"/>')
            if st == "up":
                out.append(f'<rect class="brass" x="{cx - 1.5 * PX:.1f}" y="{Y(y0 - 6):.1f}" width="{3 * PX:.1f}" height="{6 * PX:.1f}"/>')
            for f in opts.get("female", ()):          # 'top' / 'bottom': a threaded bore drawn as a dark slot
                yy = y0 if f == "top" else y1 - 6
                out.append(f'<rect class="bore" x="{cx - 1.5 * PX:.1f}" y="{Y(yy):.1f}" width="{3 * PX:.1f}" height="{6 * PX:.1f}"/>')
        # label
        ly = Y((y0 + y1) / 2)
        out.append(f'<line class="lead" x1="{cx + wp / 2 + 3:.1f}" y1="{ly:.1f}" x2="{150:.1f}" y2="{ly:.1f}"/>')
        out.append(f'<text x="154" y="{ly + 4:.1f}">{label}</text>')
    # bolts (drawn over everything)
    for blabel, length, li, d in bolts:
        y0, y1 = pos[li]
        if d == "down":
            a, b = y1, y1 + length
        else:
            a, b = y0 - length, y0
        out.append(f'<rect class="shank" x="{cx - 1.5 * PX:.1f}" y="{Y(a):.1f}" width="{3 * PX:.1f}" height="{(b - a) * PX:.1f}"/>')
        bx = 14
        out.append(f'<path class="dim" d="M{bx + 6} {Y(a):.1f} H{bx} V{Y(b):.1f} H{bx + 6}"/>')
        out.append(f'<text class="dimt" x="{bx - 4}" y="{Y((a + b) / 2) + 4:.1f}" transform="rotate(-90 {bx - 4} {Y((a + b) / 2) + 4:.1f})" text-anchor="middle">{blabel}</text>')
    out.append("</svg>")
    cap = f'<figcaption><b>{title}</b>{(" · " + note) if note else ""}</figcaption>'
    return f'<figure class="stack">{"".join(out)}{cap}</figure>'


def pv(*figs):
    return f'<div class="stacks">{"".join(figs)}</div>'


# ---------------------------------------------------------------- the steps (friend: now)
step("prep", "Lay out the parts", "now", "top", has("bottom deck"), f"""
<p>Peel the protective film off <b>both sides</b> of every acrylic part. Sort the bags: one tray for M3 bolts by length,
one for nuts, one for spacers. Lengths in this guide are the <b>thread length</b> (an M3&times;10 has 10 mm under the head).</p>
<p>Find the <b>front</b> of the bottom deck: the two pairs of motor slots sit <b>behind</b> the centre, so the end farther from
them is the front. Lay it so it matches <a href="#fig-bottom">the bottom-deck layout</a> seen from above, with the
<b>wheel notches left and right</b>. Several holes are not symmetric, so if the deck is upside down the LM2596 and ToF holes end up on the wrong side.</p>
<p><b>Wires go on before the part is mounted.</b> Many connections end up under a deck, behind a plate or under the main board,
where you can't reach them later. Steps with a <b>Wires first</b> box say exactly which wires to fit before you screw that part down. For all of them:</p>
<ul>
<li><b>Cut each wire to the length in its step's table.</b> Each length was measured along the wire's real route in the 3-D model,
from the part to its main-board pin, plus 2 cm for bends and 0.5 cm for each soldered end. Altogether the leads you solder use about
4 m of wire in total. For plug-on leads you can use ready-made female-female jumpers instead: take the shortest that is at least the listed length.</li>
<li>The end that goes to the main board gets a <b>female Dupont socket</b> (or use ready-made female-female jumper wires).</li>
<li><b>Label both ends</b> with a bit of tape: what it is and which main-board pin, e.g. "L enc VCC &rarr; A19". Pin names are the ones
printed on the perfboard (as in the soldering guide).</li>
<li>Colours (as in the soldering guide): <b>black</b> = GND, <b>orange</b> = power (VCC / VIN / 5 V), <b>green</b> = SCL / SDA, <b>brown</b> = signals.</li>
</ul>
<p class="tip">The 3-D view on the right shows each step. New parts are orange; drag to turn it, scroll to zoom,
hover a part to see its name.</p>
""")

step("motors", "Motors, encoder discs, motor brackets", "now", "under", has("TT motor", "kit T-bracket", "axle", "encoder disc"), """
<ol>
<li>Press an <b>encoder disc</b> onto each motor's <b>inner shaft</b> (the end that will face the middle of the robot), about
1.5 mm from the shaft tip. You centre it in the encoder fork in step 5, so don't glue it.</li>
<li>Push the two kit <b>T-brackets</b> up through the deck from underneath: one in the closed slot near the centre, one in the
open slot at the wheel notch. The gearbox goes between them with the <b>motor can pointing to the rear</b>.</li>
<li>Bolt bracket + gearbox + bracket together with <b>2 &times; M3&times;30</b> per motor, <b>heads on the wheel side, nuts on
the inside</b>. Snug, not tight: the gearbox case is plastic.</li>
</ol>
<p class="tip"><b>Which way the tabs face:</b> it doesn't matter for strength, spin direction or the wheel; the tab end is behind the wheel either way.
It only changes the wire run. The left motor's leads cross the whole robot to the main board's right side, so with its tabs facing the
<b>middle</b> its 15 cm leads reach with room to spare. The right motor can go either way. If a motor later spins backwards, swap its two wires
(or we flip it in the firmware).</p>
<p class="tip">A motor slot is 2.9 mm wide and was not on the coupon. If a bracket won't go in, open the slot with a small flat
file. Never force acrylic: it cracks.</p>
""", extra=["4 &times; M3&times;30 bolt + 4 &times; M3 nut (motor mounts, not drawn in 3-D)"], target=35)

step("wheels", "Wheels", "now", "iso", has("wheel"), """
<p>Push a 65&nbsp;mm wheel onto each <b>outer</b> shaft. Leave about 1&nbsp;mm between the wheel and the bolt heads, then spin each
wheel by hand: it must not rub anything.</p>
""", target=35)

caster_fig = stack_svg("Caster, one of 4 stacks", [
    ("head", "M3&times;10 head", 2.0),
    ("deck", "bottom deck, 2 mm", 2.0),
    ("acrylic", "caster shim (acrylic ring), 2 mm", 2.0),
    ("washer", "M3 steel flat washer, ~1 mm", 1.0),
    ("spacer", "20 mm M-F spacer, female end up", 20.0, {"stud": "down", "female": ("top",)}),
    ("flange", "caster flange, ~1 mm", 1.0),
    ("nut", "M3 nut", 2.4),
], bolts=[("M3&times;10", 10, 0, "down")])
step("casters", "Front and rear ball casters", "now", "under", has("caster"), f"""
<p>Both casters mount <b>lengthwise</b>: their two flange holes lie on the robot's centre line, one in front of the other.
Front caster at the holes in front of the axle, rear caster at the holes behind the motors. Each of the 4 holes gets the same stack:</p>
{pv(caster_fig)}
<p>Put the <b>bolt in from the top</b> of the deck, slide the acrylic shim and the steel washer onto it under the deck, screw it
into the spacer's female end, then put the spacer's stud through the caster flange and nut it.</p>
<p><b>Check:</b> stand the robot on a flat table. Both wheels and both caster balls should touch, and the robot should not rock.</p>
""", extra=["4 &times; M3 steel flat washer (not drawn separately: part of the shim)"], target=25)

enc_fig = stack_svg("Encoder board, one per side", [
    ("head", "M3&times;10 head", 2.0),
    ("pcb", "encoder board, upside down, 1.6 mm", 1.6),
    ("acrylic", "acrylic washer, 2 mm", 2.0),
    ("acrylic", "acrylic washer, 2 mm", 2.0),
    ("deck", "bottom deck, 2 mm", 2.0),
    ("nut", "M3 nut, under the deck", 2.4),
], bolts=[("M3&times;10", 10, 0, "down")])
step("encoders", "Wheel encoders", "now", "iso", has("encoder"), f"""
<p>The encoder boards sit on <b>top</b> of the bottom deck, <b>upside down</b> (components facing the deck), with the slotted
fork pointing down through the rectangular window so the disc runs in its gap. The plug end points to the front.</p>
{pv(enc_fig)}
<p>Use the small 7 mm acrylic rings from the sheet as the washers (two under each board). Before tightening, turn the wheel
slowly and slide the board until the disc runs in the <b>middle</b> of the fork without touching either side. If the disc is
off-centre, slide it along the shaft instead.</p>
""", target=45)

line_fig = stack_svg("Line-array hanger, 2 stacks", [
    ("nut", "M3 nut, on the deck", 2.4),
    ("deck", "bottom deck, 2 mm", 2.0),
    ("spacer", "20 mm M-F spacer, stud UP", 20.0, {"stud": "up", "female": ("bottom",)}),
    ("spacer", "7 mm M-F spacer, stud UP", 7.0, {"stud": "up", "female": ("bottom",)}),
    ("acrylic", "line-array U-plate, 2 mm", 2.0),
    ("head", "M3&times;6 head", 2.0),
], bolts=[("M3&times;6", 6, 5, "up")])
ray_fig = stack_svg("Array to U-plate, 2 places", [
    ("nut", "M3 nut", 2.4),
    ("acrylic", "U-plate (slot), 2 mm", 2.0),
    ("nut", "M3 nut, as a spacer", 2.4),
    ("pcb", "Raykha S8 board, 1.5 mm", 1.5),
    ("head", "M3&times;10 head (array's own screw)", 2.0),
], bolts=[("M3&times;10", 10, 4, "up")])
step("line", "Line-sensor array", "now", "under", has("line array", "line-array", "line carrier", "Raykha", "TCRT5000"), f"""
<p>The array hangs under the front of the deck on a 2 mm U-plate. Its holes are the pair just behind the front sonar slot.</p>
{pv(line_fig, ray_fig)}
<ol>
<li>Push a 20 mm M-F spacer's stud <b>up</b> through each deck hole and nut it on top of the deck.</li>
<li>Screw a 7 mm M-F spacer's stud into the bottom of each 20 mm spacer.</li>
<li>Hold the U-plate under them and fix it with an M3&times;6 from below into each 7 mm spacer.</li>
<li>Hang the Raykha S8 under the plate: sensors facing <b>down</b>, sensor row at the <b>front</b>, 18-pin header at the rear.
Each of its screws goes up through the board, a nut (used as a 2.4 mm spacer), the plate slot, then a nut on top.</li>
</ol>
<p><b>Check:</b> the sensor tips should be about <b>2&ndash;3 mm above the table</b>.</p>
""", target=25)

col_fig = stack_svg("Colour-sensor hanger, 2 stacks (now)", [
    ("head", "M3&times;6 head, temporary", 2.0),
    ("deck", "bottom deck, 2 mm", 2.0),
    ("spacer", "20 mm M-F spacer, female end up", 20.0, {"stud": "down", "female": ("top",)}),
    ("spacer", "10 mm M-F spacer", 10.0, {"stud": "down", "female": ("top",)}),
    ("acrylic", "colour-sensor carrier, 2 mm", 2.0),
    ("nut", "M3 nut, under the carrier", 2.4),
], bolts=[("M3&times;6", 6, 0, "down")], note="later the main board's rear spacer replaces the temporary bolt")
step("colour", "Colour sensor", "now", "under", has("colour", "TCS"), f"""
<p>The TCS34725 hangs under the axle on its own 2 mm carrier, at the two main-board <b>rear</b> holes.</p>
{pv(col_fig)}
<ol>
<li>Screw a 10 mm M-F spacer onto the stud of each 20 mm M-F spacer.</li>
<li>Put the 10 mm studs down through the carrier's two hanger holes and nut them underneath.</li>
<li>Fix the sensor <b>under</b> the carrier (no M2 screws needed): chip and LED face <b>down</b>, header up through the carrier slot.
Take a ~10 cm piece of <b>insulated</b> 26 AWG wire. Push it down through one front carrier hole and the sensor hole under it, run it
across the sensor's underside along its <b>front edge</b> (well clear of the LED and chip in the middle), up through the other sensor hole
and carrier hole, then pull it snug and twist the two ends together on top of the carrier. Tuck the twist flat.
A small square of double-sided tape between the sensor's back and the carrier stops it shifting. Don't drill the sensor's holes bigger.</li>
<li>Hold the whole hanger under the deck and screw a <b>temporary M3&times;6</b> from the top of the deck into each 20 mm spacer.
When the main board goes in, its rear spacers screw in here instead.</li>
</ol>
""", extra=["2 &times; M3&times;6 temporary bolt (top of the deck)", "~10 cm insulated 26 AWG wire + a small piece of double-sided tape (sensor)"], target=25)

tof_fig = stack_svg("ToF board on its plate, one per side", [
    ("head", "M3&times;10 head", 2.0),
    ("pcb", "ToF board, chip facing OUT", 1.6),
    ("nut", "M3 nut, as a spacer", 2.4),
    ("acrylic", "ToF plate, 2 mm", 2.0),
    ("nut", "M3 nut", 2.4),
], bolts=[("M3&times;10", 10, 0, "down")])
step("tof", "ToF distance sensors", "now", "under", has("ToF"), f"""
<p>Each ToF sensor sits on a small 2 mm plate that hangs under the deck near the front corners, turned <b>40&deg; outward</b>.</p>
{pv(tof_fig)}
<ol>
<li>Screw the sensor to the <b>outer</b> face of its plate (chip facing away from the robot).</li>
<li>Solder its wires (see <b>Wires first</b> above) and push them up through the wire hole.</li>
<li>Dry-fit the plate's tab into its slot under the deck, check against the 3-D view that it faces 40&deg; out, then glue the tab
(super glue or epoxy). Hold it until it sets.</li>
</ol>
""", target=30)

lm_fig1 = stack_svg("LM2596, front corner", [
    ("head", "M3&times;6 head", 2.0),
    ("pcb", "LM2596 board", 1.6),
    ("spacer", "7 mm M-F spacer, stud DOWN", 7.0, {"stud": "down", "female": ("top",)}),
    ("deck", "bottom deck, 2 mm", 2.0),
    ("nut", "M3 nut, under the deck", 2.4),
], bolts=[("M3&times;6", 6, 0, "down")])
lm_fig2 = stack_svg("LM2596, rear corner (spacer flipped)", [
    ("nut", "M3 nut, on top", 2.4),
    ("pcb", "LM2596 board", 1.6),
    ("spacer", "7 mm M-F spacer, stud UP", 7.0, {"stud": "up", "female": ("bottom",)}),
    ("deck", "bottom deck, 2 mm", 2.0),
    ("head", "M3&times;6 head, from below", 2.0),
], bolts=[("M3&times;6", 6, 4, "up")], note="a nut under the deck here would hit the right motor")
mbf_fig = stack_svg("Main-board front spacers, 2", [
    ("spacer", "10 mm M-F spacer, stud DOWN", 10.0, {"stud": "down", "female": ("top",)}),
    ("deck", "bottom deck, 2 mm", 2.0),
    ("nut", "M3 nut, under the deck", 2.4),
], note="the board goes on later with M3&times;6")
step("power", "Buck converter and main-board front spacers", "now", "iso", lambda n, g, c: has("LM2596")(n, g, c) or mb_front(n, g, c), f"""
<p>The LM2596 sits on two 7 mm spacers, but its two corners are fixed differently:</p>
{pv(lm_fig1, lm_fig2)}
<p>Then fit the <b>two front</b> main-board spacers (the holes ahead of the encoder boards). The two rear ones come later,
with the main board.</p>
{pv(mbf_fig)}
<p class="tip">Leave the MP1584 and the 1000&nbsp;&micro;F capacitor loose. They are taped down during wiring, once the wire lengths are known.</p>
""", target=50)


step("sonars", "Ultrasonic sensors on their plates", "now", "iso", has("sonar plate", "HC-SR04"), f"""
<ol>
<li>Lay each HC-SR04 face-down on the <b>back</b> of a plate: transducers through the two big holes, the crystal in the window
between them. The window is near the plate's <b>bottom</b> edge (the edge with the longer tabs), so the header ends up at the top.</li>
<li>Tie it on with <b>2 loops of insulated 26 AWG wire</b> (~8 cm each), one down each side: in through a top corner hole of the plate
and the board, down the back of the board along its side edge, out through the bottom corner hole of the board and the plate, then twist
the ends together on the <b>front</b> of the plate and press the twist flat. The transducers sitting in their holes keep the board in place;
the wire only holds it against the plate. Snug, not tight: the board must stay flat.</li>
<li>Bend the 4 header pins <b>90&deg; toward the inside</b> of the robot.</li>
<li>Push the plates' bottom tabs into the bottom-deck slots. Front and rear plates are the same; left and right are the same.
<b>Don't glue them</b>: the top deck locks them in.</li>
</ol>
<p class="tip">The side sonars have soldered wires and no plug, because a plug there would hit the gripper bracket nut under the top deck.</p>
""", extra=["8 pieces of insulated 26 AWG wire, ~8 cm each (2 per sonar)"], target=55)

step("top", "Top deck: switch, fuse holder, battery holder", "now", "top",
     has("top deck (2 mm", "rocker switch", "fuse holder", "battery holder", "18650"), """
<p>Build the top deck as a separate unit on the table. Match it to <a href="#fig-top">the top-deck layout</a> seen from above.</p>
<ol>
<li><b>Rocker switch:</b> push it in from the top until both side clips snap.</li>
<li><b>Fuse holder:</b> two cable ties through the small slot pairs. <b>No fuse in it yet.</b></li>
<li><b>Battery holder:</b> velcro, on the <b>right</b> half of the deck, wires leaving at the rear end. <b>No cells in it yet.</b></li>
</ol>
""", extra=["2 cable ties (fuse holder)", "velcro strip (battery holder)"], target=85)

hinge_fig = stack_svg("Hinge bracket P4, 2 places", [
    ("head", "M3&times;10 head", 2.0),
    ("plastic", "bracket flange, 4 mm", 4.0),
    ("deck", "top deck, 2 mm", 2.0),
    ("nut", "M3 nut, under the deck", 2.4),
], bolts=[("M3&times;10", 10, 0, "down")])
cradle_fig = stack_svg("Servo cradle P5 (2) and band post P8 (1)", [
    ("head", "M3&times;8 head", 2.0),
    ("plastic", "printed base, 3 mm", 3.0),
    ("deck", "top deck, 2 mm", 2.0),
    ("nut", "M3 nut, under the deck", 2.4),
], bolts=[("M3&times;8", 8, 0, "down")])
step("gripper", "Gripper", "now", "iso", has("gripper", "hinge", "servo cradle", "band post"), f"""
<p>Assemble the printed gripper parts on the bench first, using drawings D01&ndash;D07 in <code>hardware/gripper/drawings</code>:</p>
<ul>
<li>Hinge pin: <b>M3&times;30</b> from the left bracket, <b>M3&times;15</b> from the right; both thread into the brackets' 2.5 mm holes.</li>
<li>Jaw pivots: <b>2 &times; M3&times;20 + nuts</b>. Jaw stops: <b>2 &times; M3&times;8</b> from below into the carriage's 2.5 mm holes.</li>
<li>Paddle axle: <b>M3&times;30 + 2 nuts</b>: first nut snug then 1/8 turn back, lock the second against it. The paddle hangs against the stop block behind it.</li>
<li>IR sensor (HW-201): under the shelf on the carriage's right arm, <b>LEDs pointing down</b>, pins to the robot's right, between the two rails; <b>1 &times; M3&times;12</b> screwed up through its hole into the shelf. Slide a short black sleeve over each LED first.</li>
</ul>
<p>Then bolt it to the top deck in the <b>folded</b> position:</p>
{pv(hinge_fig, cradle_fig)}
<p class="tip">Don't fit the servo horn and spool yet. They go on once the servo has been powered and driven to its start angle,
otherwise the tendon length is wrong.</p>
""", extra=["gripper internals: 2 &times; M3&times;30, 1 &times; M3&times;15, 2 &times; M3&times;8, 2 &times; M3&times;20, 1 &times; M3&times;12, 4 &times; M3 nut (not drawn in 3-D)"], target=90)

so_fig = stack_svg("Deck standoff, 4 places", [
    ("head", "M3&times;6 head", 2.0),
    ("deck", "top deck, 2 mm", 2.0),
    ("spacer", "8 mm M-F spacer", 8.0, {"stud": "down", "female": ("top",)}),
    ("spacer", "30 mm F-F spacer", 30.0, {"female": ("top", "bottom")}),
    ("deck", "bottom deck, 2 mm", 2.0),
    ("head", "M3&times;6 head, from below", 2.0),
], bolts=[("M3&times;6", 6, 0, "down"), ("M3&times;6", 6, 4, "up")])
step("dryfit", "Dry-fit the top deck, then take it off", "now", "iso", has("30 mm F-F", "standoff", "decks top"), f"""
{pv(so_fig)}
<ol>
<li>Screw the four 30 mm F-F standoffs onto the bottom deck with M3&times;6 from below, and an 8 mm M-F spacer onto the top of each (38 mm in all: the extra 8 mm leaves room for the jumper plugs on the main board). They can stay there from now on.</li>
<li>Lower the top deck onto them. Every sonar plate's top tabs must drop into their slots, and nothing may stop the deck lying flat.</li>
<li>Put the four top M3&times;6 in loosely, look round the robot against the 3-D view, then <b>take the top deck off again</b>.
The main board has to go in first.</li>
</ol>
""", target=60)

# ---------------------------------------------------------------- later (after soldering)
mbr_fig = stack_svg("Main-board rear spacer, 2 (replaces the temporary bolt)", [
    ("head", "M3&times;6 head", 2.0),
    ("pcb", "main board, 1.6 mm", 1.6),
    ("spacer", "10 mm M-F spacer", 10.0, {"stud": "down", "female": ("top",)}),
    ("deck", "bottom deck, 2 mm", 2.0),
    ("spacer", "20 mm M-F spacer (colour hanger)", 20.0, {"female": ("top",)}),
], bolts=[("M3&times;6", 6, 0, "down")])
step("pcbsolder", "Solder the main-board PCB", "later", "top", lambda n, g, c: False, f"""
<p>The PCB is single-sided: parts go on the side with the white printing, and you solder on the copper side. Fit the parts
<b>lowest first</b>, so each one stays put while you turn the board over. The PCB soldering guide
(<code>hardware/pcb/out/soldering_guide.html</code>) shows every part's place on the board, one step at a time; this is the short version.</p>
<ol>
<li><b>Resistors (16)</b>, all standing up. The body goes over the hole with the small printed circle; bend the other lead over
the top and down into the second hole. Values: <b>RE1&ndash;RE4 1&nbsp;k</b>, <b>RG1&ndash;RG4 and RL1&ndash;RL6 2.2&nbsp;k</b>,
<b>RV1 10&nbsp;k</b>, <b>RV2 3.3&nbsp;k</b>. The value is printed beside each one.</li>
<li><b>PCF8574 module</b>: solder its P0&ndash;P7 / INT pins straight into its 9 holes with the module lying flat, as on the perfboard
(a socket would make it too tall to fit under the ESP32). Set its 3 address switches to 0 (address 0x20) first, and put
insulating tape under it. P0 goes in the hole nearest the board's left edge, /INT (the square pad on the module) at the right end.</li>
<li><b>PCF8574 I&sup2;C pins</b>: 4 wires, each about <b>7&nbsp;cm</b> (check with the module in place before cutting): keep a <b>female Dupont end</b> on one side and plug it onto the module's bent pin; strip 3&nbsp;mm of the other end, push it into its hole of the <b>PCF I2C</b> column from the printed side and solder it on the copper side (no header pins in those 4 holes). Match the <b>names</b>, not the order: module SCL &rarr; SCL, SDA &rarr; SDA, GND &rarr; GND, VCC (square pad) &rarr; 3V3. The PCB column reads GND, 3V3, SDA, SCL from the front edge.</li>
<li><b>Female sockets</b>: two 1&times;15 for the ESP32, two 1&times;8 for the TB6612. Solder one end pin of each, check it stands
straight, then the rest.</li>
<li><b>Male headers</b> for every connector, short pins into the board. Each connector's name is printed next to it.</li>
<li><b>470&nbsp;&micro;F capacitor C1</b>: the stripe (&minus;) goes away from the printed +.</li>
<li>Run the multimeter check from <code>hardware/pcb</code>: no beep between GND, 3V3, 5V, 5V5 and VBAT.</li>
</ol>
<p class="tip">The wire pads (SWITCH, BAT &minus;, A01&hellip;B01, MP1584 &plusmn;, LM2596 &plusmn;) take their wires later, in the connection steps.</p>
""", target=55)

step("mainboard", "Main board", "later", "iso", lambda n, g, c: g in ("mainboard", "esp32") or "main board" in n, f"""
<ol>
<li>The PCB's 4 mounting holes are already 3.2&nbsp;mm and sit where the perfboard's were.</li>
<li>Take out the two temporary M3&times;6 from the colour hanger. Screw a 10 mm M-F spacer's stud down through each of those
deck holes into the hanger.</li>
<li>Set the board on all four spacers (printed side up, ESP32 USB socket towards the robot's left) and fix it with <b>4 &times; M3&times;6</b>.
Plug the TB6612 into its sockets now; the ESP32 goes in last, in step "Close up".</li>
</ol>
{pv(mbr_fig)}
""", target=55)

step("topparts", "IMU and button board", "later", "top", has("IMU", "button", "5 mm LED"), f"""
{pv(stack_svg("IMU and button board, 2 bolts each", [
    ("head", "M3&times;10 head", 2.0),
    ("pcb", "board (IMU upside down)", 1.6),
    ("nut", "M3 nut, as a spacer", 2.4),
    ("deck", "top deck, 2 mm", 2.0),
    ("nut", "M3 nut, under the deck", 2.4),
], bolts=[("M3&times;10", 10, 0, "down")]))}
<p>The IMU goes on <b>upside down</b>: chip towards the deck, pins up, with its wires going down through the 6 mm hole.</p>
""", target=85)


# ---------------------------------------------------------------- connect, part by part (html is built in build(), once
# every lead and its main-board pin is known)
CONNECT = [
    ("c_power", "Connect: power (bucks, battery, switch)", ["power", "buckin", "top"], "iso", 60, """
<p class="warn"><b>Set the two buck converters first.</b> They often come set to their maximum output, which would destroy the ESP32 and the sensors.
Before any buck output touches the main board: feed its input from the battery through the fuse, turn its trimmer until a multimeter reads
<b>5.0 V on the MP1584</b> and <b>5.5 V on the LM2596</b>, then lock each trimmer with a drop of glue. ESP32 not plugged in.</p>
<ol>
<li><b>Outputs:</b> 22&nbsp;AWG wires from the buck output pads to the PCB's wire pads, cut as in the table:
LM2596 OUT+ &rarr; the <b>+</b> pad, OUT&minus; &rarr; the <b>&minus;</b> pad of the pair printed <b>LM2596</b> (rear edge, under SERVO); MP1584 OUT+ &rarr; <b>MP1584 +</b> (left edge, next to the ESP32),
OUT&minus; &rarr; <b>MP1584 &minus;</b> (front edge, beside the sonar group). The pad printed <b>SPARE</b> (a spare 5&nbsp;V pad) is joined to the 5 V supply on the board:
leave it empty. Solder the <b>1000&nbsp;&micro;F</b> across the LM2596 output pads and the <b>100&nbsp;&micro;F</b> across the MP1584 output pads:
stripe (&minus;) to OUT&minus;.</li>
<li><b>Battery side:</b> switch output terminal &rarr; <b>SWITCH</b> pad, battery holder &minus; &rarr; <b>BAT &minus;</b> pad just below it
(both beside the TB6612).</li>
<li><b>Buck inputs:</b> they join the power wiring directly. The blue <b>IN+</b> wires of both bucks go to the switch's
<b>output</b> terminal, together with the VBAT wire (3 wires on one terminal). The green <b>IN&minus;</b> wires go into one
<b>star joint</b> just under the 7&nbsp;mm power hole, together with the battery holder's &minus; lead and the GND wire.
Twist, solder, heat-shrink.</li>
<li>Leave the fuse out until the bench test.</li>
</ol>"""),
    ("c_motors", "Connect: motors", ["motors"], "under", 35, """
<p>Cut the motor wires as in the table (26&nbsp;AWG orange and brown), solder them to the motor tabs (reach in from behind the robot) and to the
<b>A01 / A02</b> (left motor) and <b>B02 / B01</b> (right motor) pads beside the TB6612. Orange to the same tab on both motors.
If a motor spins the wrong way on the first test, swap its two wires.</p>"""),
    ("c_enc", "Connect: wheel encoders", ["encoders"], "iso", 55, """<p>The encoder wires come out from under the front of the PCB. Plug each one onto its <b>ENC L</b> / <b>ENC R</b> connector (GND, 3V3, OUT).</p>"""),
    ("c_line", "Connect: line array", ["line"], "iso", 50, """<p>Plug the 8 line-array sockets onto the <b>LINE</b> connector at the front right: G, 5V, then 1 to 6 for D1 to D6.</p>"""),
    ("c_colour", "Connect: colour sensor", ["colour"], "iso", 50, """<p>The four wires come out from under the PCB at its front edge. Plug them onto the <b>COLOUR</b> column of the I&sup2;C group (GND, 3V3, SDA, SCL).</p>"""),
    ("c_tof", "Connect: ToF sensors", ["tof"], "iso", 50, """<p>Plug the ToF wires onto the <b>ToF L</b> and <b>ToF R</b> columns of the I&sup2;C group. Only ToF R has the fifth pin, XSHUT.</p>"""),
    ("c_sonar", "Connect: ultrasonic sensors", ["sonars"], "iso", 60, """<p>Each sonar has its own 4-pin column in the sonar group, printed <b>SF</b> (front), <b>SR</b> (rear), <b>SL</b> (left), <b>SRt</b> (right):
GND at the front edge, then 5V, TRIG, ECHO.</p>"""),
    ("c_imu", "Connect: IMU", ["topparts"], "iso", 70, """<p>The IMU wires come down through the 6&nbsp;mm hole and go to the <b>IMU</b> column of the I&sup2;C group (GND, 3V3, SDA, SCL).
Make the <b>3V3</b> and <b>GND</b> wires <b>Y-leads</b>: one socket on the board pin, splitting into two wires, one to the IMU and one to the
gripper's IR sensor (its VCC and GND). Solder the split and cover it with heat-shrink. The IR sensor draws about 20&nbsp;mA.</p>"""),
    ("c_btn", "Connect: buttons and LEDs", ["buttons"], "iso", 70, """<p>Build the button board first with its own step-by-step guide (button_board.html, next to the soldering guide). Its 7 wires go over the left edge of the top deck and down to the <b>BUTTONS</b> connector at the rear left
(3V3, GND, CAL, BLUE, GREEN, RED-K), <b>except START</b>: the START wire goes to <b>BACK SIG</b> (rear edge, under SERVO). The BUTTONS START
pin takes the gripper IR sensor's OUT instead (START is on GPIO12 and the sensor on GPIO15, so the ESP32 always boots). Trim them as in the table, then fit Dupont sockets if they don't have them yet.</p>"""),
    ("c_grip", "Connect: servo and gripper IR sensor", ["servo", "gripper"], "iso", 70, """<p>Servo plug onto the <b>SERVO</b> connector: orange (signal) on SIG, red on 5V5, brown on GND.
Gripper IR sensor (HW-201 module): <b>OUT</b> onto the <b>BUTTONS START</b> pin, <b>VCC</b> and <b>GND</b> soldered to the second branches of the
IMU's 3V3 and GND Y-leads. Coil any spare servo cable and tie it down, leaving enough slack for the gripper to swing from folded to down.
The sensor wires need the same slack. Turn the module's knob so its LED lights when a piece sits against the jaws, and not before.</p>"""),
]
for cid, title, keys, view, tgt, html in CONNECT:
    STEPS.append(dict(id=cid, title=title, phase="later", view=view, target=tgt, match=lambda n, g, c: False, html=html,
                      extra=[], conn=keys))

step("close", "Close up", "later", "iso", lambda n, g, c: True, """
<ol>
<li>Tape the MP1584 and the 1000&nbsp;&micro;F capacitor down beside the LM2596. Tie loose wire bundles to the spacers with thread or small ties.</li>
<li>Run the soldering guide's multimeter checks again (no shorts between GND, 3V3, 5V and VBAT), then plug the ESP32 into its headers.</li>
<li>Put the top deck on the standoffs and fix it with 4 &times; M3&times;6.</li>
<li>Bench test before fitting cells: we reflash the normal firmware first (the board still has the HIL build).</li>
</ol>
""", target=60)

WIRES.update({'motors': "Solder the leads to the motor tabs <b>before</b> mounting the motor (26&nbsp;AWG, cut as in the table): <b>orange</b> on one tab,\n<b>brown</b> on the other, the same way round on both motors. Their other ends go to the PCB's motor pads later. If you have 100&nbsp;nF ceramic\ncapacitors, solder one across the two tabs of each motor too (it cuts electrical noise). Turn the <b>left</b> motor so its tabs face the\n<b>middle</b> of the robot: its wires cross to the right side of the board.", 'encoders': "Plug 3 female jumpers onto each encoder's header <b>before</b> screwing the board down: <b>VCC</b> (orange), <b>GND</b> (black),\n<b>D0</b> (brown). Leave A0 empty. The plug sits in the cut-out in front of the board, under the front edge of the main board, so it is\nhard to reach later.", 'line': '<b>Before</b> hanging the array on the U-plate, plug 8 female jumpers onto its 18-pin header: <b>+5V</b> (orange), <b>GND</b> (black),\n<b>D1 to D6</b> (brown, label each number). Leave D0, D7 and all the A pins empty. Feed the wires up through the <b>rectangular hole on the\ncentre line</b> between the front caster bolts.', 'colour': 'Plug 4 female jumpers onto the sensor header <b>before</b> hanging the carrier: <b>VIN</b> (orange), <b>GND</b> (black), <b>SCL</b>\nand <b>SDA</b> (green, label them). They go up through the carrier slot and straight on through the small rectangular hole in the deck above it.\nLeave the LED and INT pins empty.', 'tof': "This one is a must. Solder the wires <b>before</b> gluing the plate: <b>VIN</b> (orange), <b>GND</b> (black), <b>SCL</b> and <b>SDA</b> (green),\nplus <b>XSHUT</b> (brown) on the <b>right</b> sensor only. Push them up through the 5 mm wire hole beside the plate's slot. Once the plate is\nglued, the pads face outward under the deck and can't be soldered.", 'power': '<b>No wires to fit now.</b> The LM2596\'s output wires go to the PCB\'s <b>LM2596 +</b> and <b>LM2596 &minus;</b> pads once the board is in\n(connection step "power"). Its pads sit beside the main board, not under it, so they stay reachable.', 'sonars': '<b>Side sonars (left and right):</b> solder 4 wires straight onto the bent pins <b>now</b>, before the plate goes into its slot:\n<b>VCC</b> (orange), <b>GND</b> (black), <b>TRIG</b> and <b>ECHO</b> (brown, label them). There is no room for a plug there.\n<b>Front and rear sonars:</b> plug 4 female jumpers onto the bent pins, same colours. They can still be reached until the top deck goes on,\nbut it is easier now.', 'top': 'Wire the part of the power path that stays on the top deck <b>before</b> snapping the switch in (its terminals hang under the deck), 22 AWG blue:\nbattery holder <b>+</b> &rarr; fuse holder &rarr; down through the 7 mm hole &rarr; one switch terminal. Heat-shrink every joint.\nThe wires from the switch\'s <b>other</b> terminal (to the PCB\'s SWITCH pad) and from the battery holder\'s <b>&minus;</b> (to the BAT &minus; pad)\nare fitted in connection step "power".', 'gripper': "Before bolting the servo cradle down, push the <b>servo plug</b> down through the 6 mm servo-cable hole. If the plug won't fit,\nlift the little tabs and slide the 3 pins out of the plastic housing with a needle, push them through one at a time, then click them back in\nthe same order. Plug 3 female jumpers onto the gripper's <b>IR sensor</b> (HW-201) pins, or solder wires to them: <b>VCC</b> (orange), <b>GND</b> (black), <b>OUT</b> (brown), and route them down the same hole. Tie them to the carriage arm with slack for the swing from folded to down.", 'topparts': 'Plug 4 female jumpers onto the IMU pins <b>before</b> bolting it down: <b>VCC</b> (orange), <b>GND</b> (black), <b>SCL</b> and <b>SDA</b>\n(green). They go down through the 6 mm hole next to it.'})



# ---------------------------------------------------------------- gripper back-stop IR sensor (TCRT5000 module, 2026-12-07;
# Rev D 2026-12-09: the module hangs under the shelf on the carriage): it swings with the carriage, so take
# the farthest pose, then down the servo-cable hole; OUT to BUTTONS START (GPIO15), VCC / GND to the IMU's Y-leads
_sw = [p for p in r.parts if p["name"].startswith("gripper ir_module (")]
_far = None
for p in _sw:
    b = p["solid"].BoundingBox()
    c = ((b.xmin + b.xmax) / 2, (b.ymin + b.ymax) / 2, (b.zmin + b.zmax) / 2)
    if _far is None or wl.path_len([c, (2.0, 10.0, wl.DECK_T1)]) > wl.path_len([_far, (2.0, 10.0, wl.DECK_T1)]):
        _far = c
_rt = [_far, (2.0, 10.0, _far[2]), (2.0, 10.0, wl.Z_SOCK)]
wl.lead("gripper", "Gripper IR sensor", "OUT (D0)", "brown", _rt, ("J_BTN", "START"), ends=("solder", "socket"), extra=40)
wl.lead("gripper", "Gripper IR sensor", "VCC -> IMU 3V3 Y-lead", "orange", _rt, ("J_IMU", "3V3"), ends=("solder", "splice"), extra=40)
wl.lead("gripper", "Gripper IR sensor", "GND -> IMU GND Y-lead", "black", _rt, ("J_IMU", "GND"), ends=("solder", "splice"), extra=40)

_srv = [p for p in r.parts if p["name"] == "gripper servo"][0]["solid"].BoundingBox()
_sc = ((_srv.xmin + _srv.xmax) / 2, (_srv.ymin + _srv.ymax) / 2, _srv.zmin + 3)
for _w, _col, _h in (("GND", "brown", "GND"), ("+5.5 V", "red", "5V5"), ("signal", "orange", "SIG")):
    wl.lead("servo", "Servo", _w, _col, [_sc, (2.0, 10.0, _sc[2]), (2.0, 10.0, wl.Z_SOCK)], ("J_SERVO", _h))
    wl.LEADS[-1]["fixed"] = True

COLHEX = {"orange": "#e8820c", "brown": "#7b4a1e", "black": "#222", "green": "#2e9e44", "blue": "#2a62d6", "red": "#d32f2f"}


def expand(pts):
    """Axis-aligned route for drawing: each leg goes along x, then y, then z (same length as path_len)."""
    out = [pts[0]]
    for b in pts[1:]:
        a = out[-1]
        for q in ((b[0], a[1], a[2]), (b[0], b[1], a[2]), (b[0], b[1], b[2])):
            if q != out[-1]:
                out.append(q)
    return out


def how(L):
    if L.get("fixed"):
        return "servo's own plug"
    if L["xy"] is None:
        return "solder / join"
    if L["ends"][1] == "splice":
        return "solder to the Y-lead's second branch"
    return "plug the socket on" if L["ends"][1] == "socket" else "solder into the pad"


PCBC = wl.COMP


def board_svg(rows):
    """Top view of the v3 PCB, front up: connectors with their printed names, this step's pins numbered 1..n."""
    S, M = 7.0, 30.0
    bx0, bx1, by0, by1 = wl.PCBD["board"]
    X = lambda y: M + (by1 - y) * S
    Y = lambda x: M + (bx1 - x) * S
    W, H = M * 2 + (by1 - by0) * S, M * 2 + (bx1 - bx0) * S
    o = [f'<svg class="bmap" viewBox="0 0 {W:.0f} {H + 16:.0f}" width="{W:.0f}" height="{H + 16:.0f}" role="img" aria-label="Main board pin map">']
    o.append(f'<rect class="bd" x="{M:.1f}" y="{M:.1f}" width="{W - 2 * M:.1f}" height="{H - 2 * M:.1f}" rx="4"/>')
    for (hx, hy) in wl.PCBD["holes"]:
        o.append(f'<circle class="hole" cx="{X(hy):.1f}" cy="{Y(hx):.1f}" r="{1.6 * S:.1f}"/>')
    for nm, (x0, x1, y0, y1) in (("ESP32", (-9.8, 18.4, -16.6, 34.7)), ("TB6612", (-12.1, 7.9, -31.6, -11.6))):
        o.append(f'<rect class="mod" x="{X(y1):.1f}" y="{Y(x1):.1f}" width="{(y1 - y0) * S:.1f}" height="{(x1 - x0) * S:.1f}" rx="3"/>')
        o.append(f'<text class="modt" x="{X((y0 + y1) / 2):.1f}" y="{Y((x0 + x1) / 2) + 4:.1f}" text-anchor="middle">{nm}</text>')
    for c in PCBC.values():
        if c["fp"].startswith(("Pin", "SolderWire")):
            for (x, y) in c["pins"]:
                cls = "pad" if c["fp"].startswith("SolderWire") else "pn"
                o.append(f'<rect class="{cls}" x="{X(y) - 2.6:.1f}" y="{Y(x) - 2.6:.1f}" width="5.2" height="5.2" rx="{2.6 if cls == "pad" else 0.6}"/>')
        if c["fp"].startswith("PinHeader") and c.get("label"):
            x, y = c["pins"][0]
            lab = c["label"]
            tx, ty = X(y) + 1.5, Y(x) - 5.5
            o.append(f'<text class="cl" x="{tx:.1f}" y="{ty:.1f}" transform="rotate(-55 {tx:.1f} {ty:.1f})">{lab}</text>')
    for k, L in enumerate(rows, 1):
        if not L["xy"]:
            continue
        x, y = L["xy"]
        col = COLHEX[L["colour"]]
        o.append(f'<circle cx="{X(y):.1f}" cy="{Y(x):.1f}" r="6.4" fill="{col}" stroke="var(--ink)" stroke-width=".6"/>')
        o.append(f'<text class="nm" x="{X(y):.1f}" y="{Y(x) + 3.2:.1f}" text-anchor="middle">{k}</text>')
    o.append(f'<text class="ax" x="{W / 2:.1f}" y="{H + 10:.1f}" text-anchor="middle">&uarr; FRONT of the robot is up, printed side of the PCB. Round grey = wire pad.</text>')
    o.append("</svg>")
    return "".join(o)


def conn_html(keys):
    rows = [L for L in wl.LEADS if L["step"] in keys]
    tr = []
    for k, L in enumerate(rows, 1):
        sw = f'<span class="wdot" style="background:{COLHEX[L["colour"]]}"></span>{L["colour"]}'
        num = k if L["xy"] else ""
        tr.append(f'<tr><td class="cm">{num}</td><td>{L["device"]}</td><td>{L["wire"]}</td><td>{sw}</td><td class="pin">{L["hole"]}</td><td>{how(L)}</td></tr>')
    tbl = ('<div class="cuts"><table><thead><tr><th>#</th><th>Part</th><th>Wire</th><th>Colour</th><th>To</th><th>How</th></tr></thead><tbody>'
           + "".join(tr) + "</tbody></table></div>")
    return rows, f'<div class="conn">{board_svg(rows)}{tbl}</div>'



def cut_table(step_id):
    rows = [L for L in wl.LEADS if L["step"] == step_id]
    if not rows:
        return ""
    tr = []
    for L in rows:
        sw = f'<span class="wdot" style="background:{COLHEX[L["colour"]]}"></span>{L["colour"]}'
        ends = {("solder", "solder"): "solder both ends", ("solder", "splice"): "solder &rarr; Y-lead splice", ("solder", "socket"): "solder &rarr; socket",
                ("socket", "socket"): "socket both ends"}[tuple(L["ends"])]
        to = L["hole"] if len(L["hole"]) <= 4 else L["hole"]
        cut = f'{L["cm"]} cm'
        tr.append(f'<tr><td>{L["device"]}</td><td>{L["wire"]}</td><td>{sw}</td><td class="pin">{to}</td><td>{ends}</td>'
                  f'<td class="cm">{cut}</td></tr>')
    return ('<div class="cuts"><table><thead><tr><th>Part</th><th>Wire</th><th>Colour</th><th>To pin</th><th>Ends</th>'
            '<th>Cut</th></tr></thead><tbody>' + "".join(tr) + '</tbody></table></div>')


for _k in list(WIRES):
    WIRES[_k] += cut_table(_k)


# ============================================================================ assign parts to steps
def centre(s):
    b = s.BoundingBox()
    return ((b.xmin + b.xmax) / 2, (b.ymin + b.ymax) / 2, (b.zmin + b.zmax) / 2)


SKIP = ("ESP32-CAM",)
items, unmatched = [], []
for p in r.parts:
    if p["pose"] not in (None, "stow") or p["group"] == "piece" or any(s in p["name"] for s in SKIP):
        continue
    c = centre(p["solid"])
    for k, s in enumerate(STEPS):
        if s["match"](p["name"], p["group"], c):
            items.append((k, p))
            break

for k, p in items:
    if STEPS[k]["id"] == "close":
        unmatched.append(p["name"])
if unmatched:
    print("parts that only appear in the final step:", sorted(set(unmatched)))


def hw_count(names):
    """Count bolts / nuts / spacers / washers in a step from the model's part names."""
    c = Counter()
    for n in names:
        m = re.match(r"M3x(\d+) bolt:", n)
        if m and "Raykha" in n:
            c["M3&times;10 bolt (comes with the array)"] += 1
        elif m:
            c[f"M3&times;{m.group(1)} bolt"] += 1
        elif n.startswith("M3 nut"):
            c["M3 nut"] += 1
        elif re.match(r"(\d+ mm [MF]-F) spacer:", n):
            c[re.match(r"(\d+ mm [MF]-F) spacer:", n).group(1) + " spacer"] += 1
        elif n == "10 mm spacer to the bottom deck":
            c["10 mm M-F spacer"] += 1
        elif n.startswith("encoder washer"):
            c["acrylic washer (7 mm ring)"] += 2
        elif "caster shim" in n:
            c["acrylic caster shim (9 mm ring)"] += 1
    return c


ORDER = ["M3&times;6 bolt", "M3&times;8 bolt", "M3&times;10 bolt", "M3&times;10 bolt (comes with the array)", "M3 nut", "7 mm M-F spacer", "10 mm M-F spacer",
         "20 mm M-F spacer", "30 mm F-F spacer", "8 mm M-F spacer", "acrylic washer (7 mm ring)", "acrylic caster shim (9 mm ring)"]


# ============================================================================ export
def tess(s):
    vs, tris = s.tessellate(0.3, 0.5)
    return [round(c, 1) for v in vs for c in (v.x, v.y, v.z)], [i for t in tris for i in t]


def build():
    total = Counter()
    steps_out = []
    wires3d = []
    for k, s in enumerate(STEPS):
        names = [p["name"] for kk, p in items if kk == k]
        c = hw_count(names) if s["id"] != "close" else Counter()
        if s["id"] == "mainboard":
            c["M3&times;6 bolt"] += 4                    # board to spacers (heads are inside the board model)
        total.update(c)
        need = [f"{c[x]} &times; {x}" for x in ORDER if c.get(x)] + s["extra"]
        html = s["html"]
        if s.get("conn"):
            rows, extra_html = conn_html(s["conn"])
            html = html + extra_html
            for L in rows:
                pts = expand(L["pts"])
                wires3d.append({"s": k, "c": COLHEX[L["colour"]], "n": f'{L["device"]} {L["wire"]} -> {L["hole"]}',
                                "p": [round(c, 1) for q in pts for c in q]})
        steps_out.append({"id": s["id"], "title": s["title"], "phase": s["phase"], "view": s["view"],
                          "target": s["target"], "html": html, "need": need, "wires": WIRES.get(s["id"], "")})
    parts = []
    for k, p in items:
        v, i = tess(p["solid"])
        parts.append({"n": p["name"], "s": k, "c": p["color"], "o": p["opacity"], "v": v, "i": i})
    # parts the model doesn't draw
    total["M3 nut"] += 4 + 4                           # motor mounts + gripper internals (2 jaw, 2 paddle)
    lst = [(x, total[x]) for x in ORDER if total.get(x)] + [
        ("M3&times;30 bolt (4 motor, 1 paddle axle, 1 hinge left)", 6), ("M3&times;20 bolt (jaw pivots)", 2), ("M3&times;15 bolt (hinge right)", 1), ("M3&times;8 bolt (jaw stops)", 2), ("M3&times;12 bolt (gripper IR sensor)", 1),
        ("M3&times;6 temporary (colour hanger, reused)", 2), ("M3 steel flat washer (casters)", 4),
        ("insulated 26 AWG offcuts for tying (8 &times; 8 cm sonar + 10 cm colour)", 1), ("cable tie (fuse holder)", 2)]
    return {"steps": steps_out, "parts": parts, "total": lst, "wires": wires3d}, total


TEMPLATE = os.path.join(HERE, "assembly_guide_template.html")


def main():
    data, total = build()
    print("whole-robot count from the model:", dict(total))
    tpl = open(TEMPLATE, encoding="utf-8").read()
    js = json.dumps(data, separators=(",", ":"))
    os.makedirs(PUB, exist_ok=True)
    one = tpl.replace("/*__DATA__*/null", js).replace("__IMG__", "../../chassis/out/view/")
    open(os.path.join(OUT, "assembly_guide.html"), "w", encoding="utf-8").write(one)
    open(os.path.join(PUB, "index.html"), "w", encoding="utf-8").write(tpl.replace("__IMG__", ""))
    open(os.path.join(PUB, "guide_data.json"), "w", encoding="utf-8").write(js)
    import shutil
    for f in ("layout_bottom_deck.png", "layout_top_deck.png"):
        shutil.copy(os.path.join(md.OUT, "view", f), os.path.join(PUB, f))
    print("written", os.path.join(OUT, "assembly_guide.html"), f"{len(one) / 1e6:.1f} MB;", len(data["parts"]), "parts,",
          len(data["steps"]), "steps")


if __name__ == "__main__":
    main()
