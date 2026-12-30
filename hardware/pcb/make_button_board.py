"""Button / LED board: a 17 x 8-hole dot board (single-sided, round pads), paths made of solder between neighbouring pads.

    python make_button_board.py -> out/button_board.html   (one file, works offline; ticks are remembered)

Holes are named row letter + column number: rows A..H (A = the long edge that faces OUT, the robot's left side; the
wires leave over it), columns 1..17 (1 = the REAR end). Fixed by the decks (chassis/make_decks.py BTN): the two 3.2 mm
holes B2 and B16, buttons centred on column 5 and 13 between rows E and F, LEDs in column 9 (as in the 3-D model).
Buttons use two DIAGONALLY opposite legs: that pair always switches, however the legs are paired inside.
Circuit (firmware hw.cpp): START = button to GND (internal pull-up); CAL = button to 3V3 (2026-12-07: the DevKit's
GPIO2 LED transistor clamps the pin at 0.67 V, so CAL to GND always read pressed; internal pull-down, pressed = HIGH);
BLUE/GREEN = GPIO - 100R - LED - GND;
red = 3V3 - 220R - LED - RED-K (PCF8574 P1 sinks it).
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
COLS, ROWS = 17, 8
RL = "ABCDEFGH"


def rc(h):                       # "C10" -> (col 10, row 3)
    return int(h[1:]), RL.index(h[0]) + 1


NET = {  # net: (colour, holes joined by solder on the copper side, in path order)
    "START": ("#8e44ad", [["B4", "C4"]]),
    "3V3": ("#e07b00", [["A5", "A6"]]),
    "red LED +": ("#c0392b", [["A7", "A8", "A9"]]),
    "RED-K": ("#7b241c", [["B9", "B8", "B7"]]),
    "GREEN": ("#1e8449", [["B11", "C11", "C10"]]),
    "green LED +": ("#58d68d", [["C9", "D9"]]),
    "GND": ("#222222", [["E9", "E10", "F10", "G10", "H10"], ["H6", "H7", "H8", "H9", "H10", "H11"]]),
    "blue LED +": ("#5dade2", [["F9", "G9"]]),
    "BLUE": ("#1f4fd6", [["F8", "F7", "F6", "F5", "F4", "F3", "F2"]]),
    "CAL": ("#148f77", [["B14", "C14"]]),
}
WIRES = [  # name, hole, wire colour (as in the assembly guide), main-board pin
    ("START", "B4", "brown"), ("3V3", "A5", "orange"), ("RED-K", "B7", "brown"), ("GREEN", "B11", "brown"),
    ("CAL", "B14", "brown"), ("GND", "F10", "black"), ("BLUE", "F2", "brown")]
RES = [  # id, value, bands, body hole, bent-lead hole
    ("RR", "220 Ω", "red red brown", "A7", "A6"), ("RG", "100 Ω", "brown black brown", "C10", "C9"),
    ("RB", "100 Ω", "brown black brown", "F8", "F9")]
LEDS = [("LR", "red", "#e02020", "A9", "B9"), ("LG", "green", "#20a020", "D9", "E9"), ("LB", "blue", "#3060ff", "G9", "H9")]
BTNS = [("S1", "START", 5, ["C4", "H6"], ["C6", "H4"]), ("S2", "CAL", 13, ["C14", "H12"], ["C12", "H14"])]
DRILL = ["B2", "B16"]
# insulated wires on the COPPER side, soldered onto pads that already carry a leg (not counted as extra holes):
# the CAL button's other leg (H12) goes to 3V3 (A6, which carries the 220R's bent lead; A5 is the same net)
JUMPERS = [("CAL to 3V3", "H12", "A6", "#e07b00")]

# ---------------------------------------------------------------- consistency: every component leg / wire hole is used once
used = {}
for _, _, _, b, l in RES:
    used[b] = used.get(b, 0) + 1; used[l] = used.get(l, 0) + 1
for _, _, _, a, k in LEDS:
    used[a] = used.get(a, 0) + 1; used[k] = used.get(k, 0) + 1
for *_, legs, spare in BTNS:
    for h in legs + spare:
        used[h] = used.get(h, 0) + 1
for _, h, _ in WIRES:
    used[h] = used.get(h, 0) + 1
assert all(v == 1 for v in used.values()), [k for k, v in used.items() if v > 1]
owner = {}
for n, (_, paths) in NET.items():
    for p in paths:
        for a, b in zip(p, p[1:]):
            (c1, r1), (c2, r2) = rc(a), rc(b)
            assert abs(c1 - c2) + abs(r1 - r2) == 1, (n, a, b)          # neighbours only
        for h in p:
            assert owner.get(h, n) == n, (h, owner[h], n)                 # no hole in two nets
            owner[h] = n
for h in DRILL:
    c, r = rc(h)
    for hh in owner:                                                      # the spacer nut covers ~3.2 mm round the hole
        cc, rr = rc(hh)
        assert ((cc - c) ** 2 + (rr - r) ** 2) ** 0.5 * 2.54 > 4.1, (hh, h)

# ---------------------------------------------------------------- pictures
P, M = 26.0, 44.0
W, H = M * 2 + COLS * P, M * 2 + ROWS * P + 14


def xy(h, mirror):
    c, r = rc(h)
    return M + ((COLS - c) if mirror else (c - 1)) * P + P / 2, M + (r - 1) * P + P / 2


def frame(mirror, title):
    o = [f'<svg viewBox="0 0 {W:.0f} {H:.0f}" role="img" aria-label="{title}">',
         f'<rect class="bd" x="{M}" y="{M}" width="{COLS * P}" height="{ROWS * P}" rx="3"/>']
    for c in range(1, COLS + 1):
        x, _ = xy(f"A{c}", mirror)
        o.append(f'<text class="ax" x="{x:.1f}" y="{M - 18}" text-anchor="middle">{c}</text>')
    for r in range(ROWS):
        _, y = xy(f"{RL[r]}1", False)
        o.append(f'<text class="ax" x="{M - 8}" y="{y + 4:.1f}" text-anchor="end">{RL[r]}</text>')
        o.append(f'<text class="ax" x="{M + COLS * P + 8}" y="{y + 4:.1f}">{RL[r]}</text>')
    ends = ("FRONT end &rarr;", "&larr; REAR end") if not mirror else ("REAR end &rarr;", "&larr; FRONT end")
    o.append(f'<text class="edge" x="{M + COLS * P}" y="{H - 8}" text-anchor="end">{ends[0]}</text>')
    o.append(f'<text class="edge" x="{M}" y="{H - 8}">{ends[1]}</text>')
    o.append(f'<text class="edge" x="{M + COLS * P / 2}" y="{H - 8}" text-anchor="middle">row A edge (top) faces OUT, wires leave there</text>')
    for r in range(ROWS):
        for c in range(1, COLS + 1):
            h = f"{RL[r]}{c}"
            x, y = xy(h, mirror)
            o.append(f'<circle class="{"pad" if mirror else "hole"}" cx="{x:.1f}" cy="{y:.1f}" r="{P * 0.3:.1f}"/>')
    for h in DRILL:
        x, y = xy(h, mirror)
        o.append(f'<g class="it" data-id="drill"><circle class="drill" cx="{x:.1f}" cy="{y:.1f}" r="{1.6 / 2.54 * P:.1f}"/>'
                 f'<text class="dl" x="{x:.1f}" y="{y + 4:.1f}" text-anchor="middle">3.2</text></g>')
    return o


def top_svg():
    o = frame(False, "Component side")
    for sid, name, col, legs, spare in BTNS:
        cx, _ = xy(f"A{col}", False)
        cy = M + 5.0 * P
        s = 12 / 2.54 * P
        o.append(f'<g class="it" data-id="{sid}"><rect class="btn" x="{cx - s / 2:.1f}" y="{cy - s / 2:.1f}" width="{s:.1f}" height="{s:.1f}" rx="3"/>'
                 f'<circle class="cap" cx="{cx:.1f}" cy="{cy:.1f}" r="{s * 0.36:.1f}"/>'
                 f'<text class="bt" x="{cx:.1f}" y="{cy + 5:.1f}" text-anchor="middle">{name}</text>')
        for h in legs + spare:
            x, y = xy(h, False)
            o.append(f'<rect class="leg" x="{x - 5:.1f}" y="{y - 3:.1f}" width="10" height="6"/>')
        o.append("</g>")
    for lid, name, colr, a, k in LEDS:
        (xa, ya), (xk, yk) = xy(a, False), xy(k, False)
        cy = (ya + yk) / 2
        r = 2.9 / 2.54 * P
        o.append(f'<g class="it" data-id="{lid}"><circle class="led" cx="{xa:.1f}" cy="{cy:.1f}" r="{r:.1f}" style="fill:{colr}"/>'
                 f'<line class="flat" x1="{xa - r * 0.75:.1f}" y1="{cy + r * 0.66:.1f}" x2="{xa + r * 0.75:.1f}" y2="{cy + r * 0.66:.1f}"/>'
                 f'<text class="lt" x="{xa:.1f}" y="{ya + 4:.1f}" text-anchor="middle">+</text>'
                 f'<text class="lt" x="{xa:.1f}" y="{yk + 2:.1f}" text-anchor="middle">&minus;</text></g>')
    for rid, val, _, body, bent in RES:
        (xb, yb), (xl, yl) = xy(body, False), xy(bent, False)
        o.append(f'<g class="it" data-id="{rid}"><path class="lead" d="M{xb:.1f} {yb:.1f} Q{(xb + xl) / 2:.1f} {min(yb, yl) - P * 0.9:.1f} {xl:.1f} {yl:.1f}"/>'
                 f'<circle class="res" cx="{xb:.1f}" cy="{yb:.1f}" r="{1.15 / 2.54 * P:.1f}"/>'
                 f'<text class="rv" x="{xb:.1f}" y="{yb + 4:.1f}" text-anchor="middle">{val.split()[0]}</text></g>')
    for name, h, colr in WIRES:
        x, y = xy(h, False)
        fill = {"brown": "#8b5a2b", "orange": "#f08a00", "black": "#111"}[colr]
        o.append(f'<g class="it" data-id="w_{name}"><circle class="wire" cx="{x:.1f}" cy="{y:.1f}" r="{P * 0.32:.1f}" style="fill:{fill}"/>'
                 f'<text class="wt" x="{x:.1f}" y="{y - P * 0.45:.1f}" text-anchor="middle">{name}</text></g>')
    o.append("</svg>")
    return "".join(o)


def bottom_svg():
    o = frame(True, "Copper side, board turned over")
    for n, (colr, paths) in NET.items():
        g = [f'<g class="it" data-id="n_{n}">']
        for p in paths:
            pts = " ".join(f"{x:.1f},{y:.1f}" for x, y in (xy(h, True) for h in p))
            g.append(f'<polyline class="trail" points="{pts}" style="stroke:{colr}"/>')
        g.append("</g>")
        o += g
    for h in used:                                         # every leg / wire gets its own joint
        x, y = xy(h, True)
        spare = any(h in s for *_, s in BTNS)
        o.append(f'<circle class="{"spare" if spare else "joint"}" cx="{x:.1f}" cy="{y:.1f}" r="{P * 0.26:.1f}"/>')
    for name, h, _ in WIRES:
        x, y = xy(h, True)
        o.append(f'<text class="nt" x="{x:.1f}" y="{y - P * 0.42:.1f}" text-anchor="middle">{name}</text>')
    for name, a, b, colr in JUMPERS:                       # insulated wire, drawn as a dashed arc
        (xa, ya), (xb, yb) = xy(a, True), xy(b, True)
        mx, my = (xa + xb) / 2 + P * 1.2, (ya + yb) / 2
        o.append(f'<g class="it" data-id="j_cal"><path d="M{xa:.1f} {ya:.1f} Q{mx:.1f} {my:.1f} {xb:.1f} {yb:.1f}" '
                 f'style="fill:none;stroke:{colr};stroke-width:4;stroke-dasharray:7 4;stroke-linecap:round"/>'
                 f'<text class="nt" x="{mx - P * 0.4:.1f}" y="{my:.1f}">wire</text></g>')
    o.append("</svg>")
    return "".join(o)


# ---------------------------------------------------------------- steps
steps = []


def step(title, text, ids=()):
    steps.append({"title": title, "text": text, "ids": list(ids)})


step("What this board is", "<p>A small piece of <b>dot board</b> (round copper pads on one side) with the <b>START</b> and <b>CAL</b> buttons, "
     "the <b>red, green and blue</b> LEDs and their 3 resistors. It sits on the top deck and 7 wires go to the main board: 6 to the <b>BUTTONS</b> connector and the <b>START</b> wire to <b>BACK SIG</b>. "
     "There is no PCB for it: the paths are <b>made of solder</b>, by joining neighbouring pads on the copper side.</p>"
     "<p><b>Parts:</b> dot board piece 17 &times; 8 holes &middot; 2 &times; 12&nbsp;mm tactile button + cap &middot; 5&nbsp;mm LED red, green, blue &middot; "
     "<b>100&nbsp;&Omega;</b> &times; 2 &middot; <b>220&nbsp;&Omega;</b> &times; 1 &middot; 7 wires (22&ndash;26&nbsp;AWG, lengths from the assembly guide's table).</p>"
     "<p><b>Hole names:</b> rows <b>A&ndash;H</b> and columns <b>1&ndash;17</b>, e.g. <b>C10</b> = row C, column 10. Row <b>A</b> is the long edge that faces "
     "<b>out</b> (the robot's left side); column <b>1</b> is the <b>rear</b> end. The top picture is the parts side; the bottom picture is the copper side "
     "<b>after turning the board over sideways</b> (like turning a page): row A stays at the top, but the columns run <b>17 &rarr; 1</b>. "
     "Always find a hole by its name, never by &ldquo;the 3rd from the left&rdquo;.</p>")
step("Cut, mark and drill", "<p>Cut a piece with <b>17 &times; 8 holes</b> (43 &times; 20&nbsp;mm): score through the next row of holes on both sides with a knife "
     "and snap it, then sand the edges. With a marker, write <b>A</b> on the parts side at one long edge and <b>1</b> at one short end.</p>"
     "<p>Drill <b>B2</b> and <b>B16</b> out to <b>3.2&nbsp;mm</b> (they are 14 holes apart, 35.6&nbsp;mm). Lay the board on the top deck: both holes must "
     "line up with the deck's two button-board holes, with row A towards the deck's edge. Fix it if not, <b>before</b> soldering anything.</p>"
     "<p class='warn'>The holes around B2 and B16 (A1&ndash;C3 and A15&ndash;C17) stay <b>empty and without solder</b>: the spacer nut under the board sits on them.</p>",
     ["drill"])
for rid, val, bands, body, bent in RES:
    what = {"RR": "red LED (from 3V3)", "RG": "green LED", "RB": "blue LED"}[rid]
    step(f"{val} resistor for the {what.split(' (')[0]}", f"<p><b>{val}</b> (bands <b>{bands}</b>, gold), for the {what}. It <b>stands up</b>: body in "
         f"<b>{body}</b>, the other lead bent over the top and down into <b>{bent}</b>. Push it down, bend both leads outward on the copper side "
         "so it can't fall out, solder its 2 joints and trim the leads. "
         f"<b>{body}</b> and <b>{bent}</b> must never touch each other's solder: that would short the resistor.</p>", [rid])
for lid, name, _, a, k in LEDS:
    step(f"{name.capitalize()} LED", f"<p>The <b>long leg (+)</b> goes in <b>{a}</b>, the short leg (&minus;, the flat side of the rim) in <b>{k}</b>. "
         "Every LED has its long leg towards row A. Push it down until the rim sits on the board, solder, trim.</p>", [lid])
for sid, name, col, legs, spare in BTNS:
    step(f"{name} button", f"<p>12&nbsp;mm button, its 4 legs in <b>{', '.join(sorted(legs + spare))}</b>. Press it flat against the board and solder all 4 legs "
         f"(4 joints hold it when it is pressed). Only the two <b>diagonal</b> legs <b>{legs[0]}</b> and <b>{legs[1]}</b> get a path; "
         f"<b>{spare[0]}</b> and <b>{spare[1]}</b> get their joint only (grey in the copper picture) and must not touch any path.</p>"
         "<p>Diagonal legs always open and close with the button, whichever way the legs are paired inside it, so no testing is needed.</p>", [sid])

# solder paths
step("Solder paths: how", "<p>Copper side up (bottom picture). A path is a line of solder joining <b>neighbouring</b> pads. Do one gap at a time: "
     "put the iron tip across both pads, feed solder until it flows over the gap, take the iron away. On long paths, first put a small blob on "
     "every pad of the path, then join them gap by gap.</p>"
     "<p class='warn'>Only the gaps drawn in the picture get solder. Before each joint, find both holes by their names. After each path, look at "
     "it from the side with a phone zoomed in: the solder must not reach any pad next to the path.</p>")
GROUPS = [
    ("Paths: START and CAL", ["START", "CAL"], "Short ones first: <b>B4&ndash;C4</b> (START wire to its button leg) and <b>B14&ndash;C14</b> (CAL)."),
    ("Paths: red LED", ["3V3", "red LED +", "RED-K"], "<b>A5&ndash;A6</b> (3V3 wire to the 220&nbsp;&Omega;), <b>A7&ndash;A8&ndash;A9</b> (220&nbsp;&Omega; to the red +), "
     "<b>B9&ndash;B8&ndash;B7</b> (red &minus; to the RED-K wire). Rows A and B run side by side here: keep a clear gap between them."),
    ("Paths: green LED", ["GREEN", "green LED +"], "<b>B11&ndash;C11&ndash;C10</b> (GREEN wire to the 100&nbsp;&Omega;) and <b>C9&ndash;D9</b> (100&nbsp;&Omega; to the green +). "
     "C11 is next to the button leg C12: no solder on that gap."),
    ("Paths: blue LED", ["BLUE", "blue LED +"], "<b>F2&ndash;F3&ndash;&hellip;&ndash;F8</b> (BLUE wire along row F to the 100&nbsp;&Omega;) and <b>F9&ndash;G9</b> "
     "(100&nbsp;&Omega; to the blue +)."),
    ("Paths: GND", ["GND"], "<b>E9&ndash;E10&ndash;F10&ndash;G10&ndash;H10</b> (green &minus; and the GND wire) and row H from <b>H6 to H11</b> "
     "(START button, blue &minus;). <b>Not on to H12</b>: the CAL button's leg there goes to 3V3 (next step), so the H11&ndash;H12 gap stays clean. "
     "F10 and G10 sit next to F9 and G9 (blue +): keep those gaps clean."),
]
for title, nets, txt in GROUPS:
    step(title, f"<p>{txt}</p>", [f"n_{n}" for n in nets])
step("CAL button to 3V3 (wire)", "<p>A short <b>insulated</b> wire on the copper side from <b>H12</b> (the CAL button's leg) to <b>A6</b> "
     "(3V3; A5 is the same net). Solder each end onto the pad that already holds the leg. So CAL connects to 3V3 when pressed: "
     "the ESP32 board's own LED circuit on GPIO2 would hold a button-to-GND input low all the time.</p>", ["j_cal", "n_3V3"])
step("The 7 wires", "<p>Strip 3&nbsp;mm, tin, push in from the <b>parts side</b>, solder on the copper side. They all leave over the <b>row A</b> edge. "
     "Cut them as in the assembly guide's wire table; the other end gets a female Dupont socket for the main board's <b>BUTTONS</b> connector.</p><ul>"
     + "".join(f"<li><b>{h}</b>: {n} ({c})</li>" for n, h, c in WIRES) +
     "</ul><p>Label each wire near its socket with tape (START, CAL, BLUE, GREEN, RED-K). The BUTTONS connector reads "
     "3V3, GND, START, CAL, BLUE, GREEN, RED-K, but the START pin there now belongs to the gripper's IR sensor: the <b>START</b> wire plugs onto <b>BACK SIG</b> (rear edge, under SERVO) instead (firmware: START on GPIO12, 2026-12-07).</p>", [f"w_{n}" for n, _, _ in WIRES])
step("Check with the multimeter", "<p>Before plugging it in. Beep mode, on the wires' socket ends:</p><ul>"
     "<li>Every pair of the 7 wires: <b>no beep</b> (21 pairs; tick them off). Then hold <b>START</b> down: START&ndash;GND beeps. Hold <b>CAL</b>: CAL&ndash;<b>3V3</b> beeps (not GND).</li>"
     "<li>Ohms, on the copper side: A6&ndash;A7 about <b>220&nbsp;&Omega;</b>, C9&ndash;C10 and F8&ndash;F9 about <b>100&nbsp;&Omega;</b>. A reading near 0 means "
     "solder joins the resistor's two holes.</li>"
     "<li>Diode mode (red probe first): 3V3&nbsp;&rarr; RED-K, GREEN&nbsp;&rarr; GND, BLUE&nbsp;&rarr; GND each read a voltage (the LED may glow faintly); "
     "the other way round reads nothing (OL). Blue may read OL both ways on cheap meters: then check it on the robot.</li></ul>"
     "<p>Any wrong beep: find the bridge with a zoomed phone photo and remove it with solder wick or a clean iron tip.</p>")
step("Mount it", "<p>Like the IMU: an <b>M3&times;10</b> down through B2 and through B16, an <b>M3 nut</b> under the board as a spacer, through the deck, "
     "a nut under the deck. Row A towards the deck's edge. Then plug 6 sockets onto <b>BUTTONS</b> and START onto <b>BACK SIG</b> (assembly guide, &ldquo;Connect: buttons and LEDs&rdquo;).</p>"
     "<p>On the robot, the system test (env systest) prints each button press; keys k, o, a light the LEDs.</p>", ["drill"])

legend = "".join(f'<span class="lg"><i style="background:{c}"></i>{n}</span>' for n, (c, _) in NET.items())
page = """<title>PeraBot Button Board</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
/* Layout: the two pictures stay in view; the step list scrolls beside them (stacked on phones). */
:root { --bg:#f1f4f2; --panel:#fff; --ink:#18221d; --mut:#5c6b63; --line:#d3ddd6; --acc:#e8650f; --f:"Segoe UI",system-ui,sans-serif; --mono:Consolas,ui-monospace,monospace }
@media (prefers-color-scheme:dark){ :root:not([data-theme="light"]){ --bg:#121815; --panel:#1a221e; --ink:#e3ebe6; --mut:#93a39a; --line:#2b3731; color-scheme:dark } }
:root[data-theme="dark"]{ --bg:#121815; --panel:#1a221e; --ink:#e3ebe6; --mut:#93a39a; --line:#2b3731; color-scheme:dark }
* { box-sizing:border-box } body { margin:0; background:var(--bg); color:var(--ink); font:15px/1.55 var(--f);
  padding-left:max(16px, env(safe-area-inset-left, 0px)); padding-right:max(16px, env(safe-area-inset-right, 0px)); padding-block:18px 60px }
h1 { font-size:24px; margin:0 0 4px } .sub { color:var(--mut); margin:0 0 14px; max-width:80ch }
.main { display:grid; grid-template-columns:minmax(0,1.1fr) minmax(0,1fr); gap:18px; align-items:start; max-width:1300px; margin:0 auto }
.pic { position:sticky; top:12px; background:var(--panel); border:1px solid var(--line); border-radius:10px; padding:10px }
.pic h3 { font-size:13px; margin:4px 0 2px; color:var(--mut); font-weight:600 }
.pic svg { width:100%; height:auto; display:block; background:#f4ead2; border-radius:6px }
.legend { display:flex; flex-wrap:wrap; gap:4px 12px; font-size:12px; color:var(--mut); margin-top:6px }
.lg i { display:inline-block; width:14px; height:5px; border-radius:2px; margin-right:4px; vertical-align:middle }
.bar { display:flex; gap:8px; align-items:center; margin-top:8px; flex-wrap:wrap }
.bar button { font:inherit; padding:6px 12px; border-radius:6px; border:1px solid var(--line); background:var(--bg); color:var(--ink); cursor:pointer }
.bar span { flex:1; color:var(--mut); font-size:13px; min-width:120px }
.steps { display:grid; gap:10px; min-width:0 }
.st { background:var(--panel); border:1px solid var(--line); border-radius:10px; padding:12px 14px; cursor:pointer }
.st.active { border-color:var(--acc); box-shadow:0 0 0 1px var(--acc) } .st.done { opacity:.6 }
.st h2 { font-size:16px; margin:0; display:flex; gap:10px; align-items:center } .st h2 .n { font:600 13px var(--mono); color:var(--acc); min-width:2em }
.st h2 label { margin-left:auto; font:400 13px var(--f); color:var(--mut); display:flex; gap:6px; align-items:center }
.st p { margin:8px 0 0; max-width:72ch } .st ul { margin:6px 0 0; padding-left:20px }
.st p.warn { background:#fde8d8; color:#5a2a08; border-left:4px solid var(--acc); border-radius:6px; padding:8px 12px }
svg .bd { fill:#e9d9b0; stroke:#9c8550 } svg .hole { fill:#fff; stroke:#b09a66 } svg .pad { fill:#d9a441; stroke:#8a6420; stroke-width:.8 }
svg .ax { font:600 10px var(--f); fill:#6d5a30 } svg .edge { font:600 11px var(--f); fill:#6d5a30 }
svg .drill { fill:#fff; stroke:#333; stroke-width:1.5 } svg .dl { font:600 8px var(--f); fill:#333 }
svg .btn { fill:#2b2b2b; opacity:.85 } svg .cap { fill:#ddd } svg .bt { font:700 10px var(--f); fill:#222 }
svg .leg { fill:#999 } svg .led { stroke:#222; stroke-width:1; opacity:.9 } svg .flat { stroke:#222; stroke-width:2 }
svg .lt { font:700 11px var(--f); fill:#fff } svg .lead { fill:none; stroke:#777; stroke-width:2 }
svg .res { fill:#c8b28a; stroke:#5a4a2a } svg .rv { font:700 8px var(--f); fill:#222 }
svg .wire { stroke:#fff; stroke-width:1.5 } svg .wt { font:700 9px var(--f); fill:#222; paint-order:stroke; stroke:#f4ead2; stroke-width:3 }
svg .trail { fill:none; stroke-width:9; stroke-linecap:round; stroke-linejoin:round; opacity:.9 }
svg .joint { fill:#c0c0c0; stroke:#555; stroke-width:1 } svg .spare { fill:#c0c0c0; stroke:#555; stroke-dasharray:2 2; opacity:.6 }
svg .nt { font:700 9px var(--f); fill:#222; paint-order:stroke; stroke:#f4ead2; stroke-width:3 }
svg .it { transition:opacity .2s } svg.focus .it { opacity:.25 } svg.focus .it.cur { opacity:1 }
svg .it.cur .trail { stroke-width:12 } svg .it.cur .btn, svg .it.cur .res, svg .it.cur .led, svg .it.cur .wire, svg .it.cur .drill { stroke:var(--acc); stroke-width:3 }
@media (max-width:860px){ .main { grid-template-columns:minmax(0,1fr) } .pic { position:static } }
</style>
<h1>PeraBot button board (dot board)</h1>
<p class="sub">Two buttons, three LEDs, three resistors on a 17 &times; 8-hole dot board, paths made of solder. Work down the list; the current step is highlighted
in the pictures. Ticks are remembered in this browser.</p>
<div class="main">
  <div class="pic">
    <h3>Parts side (top), as it sits on the robot</h3>__TOP__
    <h3>Copper side, board turned over sideways: solder paths (columns now run 17 &rarr; 1)</h3>__BOT__
    <div class="legend">__LEG__<span class="lg"><i style="background:#c0c0c0"></i>joint only (grey dashed = spare button leg, no path)</span></div>
    <div class="bar"><button id="prev">&larr; Prev</button><button id="next">Next &rarr;</button><span id="cnt"></span></div>
  </div>
  <div class="steps" id="steps"></div>
</div>
<script>
const S = __STEPS__;
const K = "perabot-button-board-v1"; let done = {}; try { done = JSON.parse(localStorage.getItem(K) || "{}"); } catch (e) {}
const save = () => { try { localStorage.setItem(K, JSON.stringify(done)); } catch (e) {} };
const host = document.getElementById("steps"); let cur = 0;
S.forEach((s, i) => host.insertAdjacentHTML("beforeend", `<section class="st" data-i="${i}"><h2><span class="n">${i + 1}</span>${s.title}
  <label><input type="checkbox" data-i="${i}"> done</label></h2>${s.text}</section>`));
function paint() {
  const ids = S[cur].ids;
  document.querySelectorAll(".pic svg").forEach(sv => sv.classList.toggle("focus", ids.length > 0));
  document.querySelectorAll(".it").forEach(g => g.classList.toggle("cur", ids.includes(g.dataset.id)));
  document.querySelectorAll(".st").forEach(el => { const i = +el.dataset.i; el.classList.toggle("active", i === cur); el.classList.toggle("done", !!done[i]); });
  document.getElementById("cnt").textContent = `Step ${cur + 1} of ${S.length} · ${Object.values(done).filter(Boolean).length} done`;
}
function go(i, scroll) { cur = Math.max(0, Math.min(S.length - 1, i)); paint();
  if (scroll) document.querySelector(`.st[data-i="${cur}"]`).scrollIntoView({ behavior: "smooth", block: "center" }); }
document.querySelectorAll(".st").forEach(el => el.addEventListener("click", e => { if (e.target.tagName !== "INPUT") go(+el.dataset.i); }));
document.querySelectorAll(".st input").forEach(cb => { cb.checked = !!done[cb.dataset.i];
  cb.addEventListener("change", () => { done[cb.dataset.i] = cb.checked; save(); if (cb.checked && +cb.dataset.i === cur) go(cur + 1, true); else paint(); }); });
document.getElementById("prev").onclick = () => go(cur - 1, true);
document.getElementById("next").onclick = () => go(cur + 1, true);
go(Math.max(0, S.findIndex((s, i) => !done[i])), false);
</script>
"""
page = (page.replace("__TOP__", top_svg()).replace("__BOT__", bottom_svg()).replace("__LEG__", legend)
        .replace("__STEPS__", json.dumps(steps)))
os.makedirs(os.path.join(HERE, "out"), exist_ok=True)
open(os.path.join(HERE, "out", "button_board.html"), "w", encoding="utf-8").write(page)
print(len(steps), "steps -> out/button_board.html")
