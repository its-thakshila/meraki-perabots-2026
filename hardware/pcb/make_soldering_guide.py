"""Step-by-step soldering guide for the v3 main-board PCB, generated from design.json.

    python make_soldering_guide.py -> out/soldering_guide.html  (one file, works offline; ticks are remembered)
"""
import html
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
D = json.load(open(os.path.join(HERE, "design.json"), encoding="utf-8"))
C = {c["ref"]: c for c in D["components"]}
bx0, bx1, by0, by1 = D["board"]
S, M = 9.0, 40.0
X = lambda y: M + (by1 - y) * S
Y = lambda x: M + (bx1 - x) * S
W, H = M * 2 + (by1 - by0) * S, M * 2 + (bx1 - bx0) * S
VAL = {"2.2k": "2.2 kΩ", "1k": "1 kΩ", "10k": "10 kΩ", "3.3k": "3.3 kΩ"}
BANDS = {"1k": "brown black red", "2.2k": "red red red", "10k": "brown black orange", "3.3k": "orange orange red"}

steps = []        # dict(title, text, refs (highlight), body (pad index of the body for resistors) )


def step(title, text, refs=(), note=None):
    steps.append({"title": title, "text": text, "refs": list(refs), "note": note})


step("Before you start",
     "<p>The board is <b>single-sided</b>. Parts go on the side with the white printing (the <b>component side</b>); every joint is made on the "
     "copper side. Fit parts <b>lowest first</b>: resistors, then the PCF8574, sockets and headers, the capacitor last. "
     "After each part: turn the board over, solder one pin, check the part sits flat and straight, then solder the rest and trim long leads.</p>"
     "<p>The picture shows the component side with the front of the robot at the top. The part of each step is highlighted in orange; "
     "parts already done turn green.</p>")

# ---------------------------------------------------------------- resistors
order = ["RE1", "RE2", "RE3", "RE4", "RG1", "RG2", "RG3", "RG4", "RL1", "RL2", "RL3", "RL4", "RL5", "RL6", "RV1", "RV2"]
WHAT = {"RE": "echo divider, sonar side", "RG": "echo divider to GND", "RL": "line sensor link", "RV": "battery sense"}
for ref in order:
    c = C[ref]
    v = c["value"]
    step(f"{ref}: {VAL[v]} resistor", f"<p><b>{VAL[v]}</b> (colour bands <b>{BANDS[v]}</b>, then gold), {WHAT[ref[:2]]}. "
         "It stands up: the body sits over the hole marked <b>body</b> in the picture (the printed circle), its other lead bends over the top "
         "and down into the second hole. Keep the bent lead from touching anything next to it.</p>", [ref])

step("PCF8574 module", "<p>First set its <b>3 address switches to 0</b> (address 0x20): they end up under the ESP32. Put a piece of insulating tape "
     "on the board where the module lies. Push its 9 pins (P0&ndash;P7, /INT) into the highlighted row with the module <b>lying flat</b>, "
     "<b>P0 at the left end</b> (the printing says &ldquo;PCF8574 P0 &gt;&rdquo;) and /INT, its square pad, at the right end. Solder.</p>"
     "<p>Don't use a socket here: it would make the module too tall to fit under the ESP32. Its 4 bent I&sup2;C pins stay as they are: "
     "they get plug-on jumpers later.</p>", ["U2"])
step("ESP32 sockets (2 &times; 1&times;15 female)", "<p>Two 15-pin female strips in the two long highlighted rows. Solder the two end pins of each first, "
     "check they stand straight and parallel (plug the ESP32 in for a moment to line them up), then the rest. The ESP32 itself goes in at the very end.</p>",
     ["U1A", "U1B"])
step("TB6612 sockets (2 &times; 1&times;8 female)", "<p>Two 8-pin female strips. Same as the ESP32 sockets: end pins first, check, then the rest. "
     "The module plugs in later with its <b>VM</b> and <b>PWMA</b> pins at the end printed VM / PWMA.</p>", ["U3A", "U3B"])

# ---------------------------------------------------------------- headers
groups = [("I&sup2;C group: IMU, ToF L, COLOUR, ToF R", ["J_IMU", "J_ToFL", "J_COLOUR", "J_ToFR"],
           "Four columns of male pins (ToF R has a fifth pin, XSHUT). Rows from the front edge: GND, 3V3, SDA, SCL. "
           "Leave the fifth column, <b>PCF I2C</b>, empty: the PCF8574's wires are soldered straight into it later."),
          ("Encoders: ENC L, ENC R", ["J_ENCL", "J_ENCR"], "Two 3-pin columns: GND, 3V3, OUT."),
          ("Sonars: SF, SR, SL, SRt", ["J_SONARF", "J_SONARR", "J_SONARL", "J_SONARRt"], "Four 4-pin columns: GND, 5V, TRIG, ECHO from the front edge."),
          ("LINE", ["J_LINE"], "One 8-pin row: GND, 5V, then 1&ndash;6 for the sensors D1&ndash;D6."),
          ("BUTTONS", ["J_BTN"], "One 7-pin row: 3V3, GND, START, CAL, BLUE, GREEN, RED-K."),
          ("SERVO and BACK", ["J_SERVO", "J_BACK"], "SERVO 3 pins (SIG, 5V5, GND), BACK 2 pins (SIG, GND) for the gripper switch.")]
for title, refs, txt in groups:
    step(f"Male headers: {title}", f"<p>{txt} Short side of the pins into the board, plastic flat on the component side. "
         "Cut strips to length with a knife or side cutters. Solder one pin, check the strip is straight, then the rest.</p>", refs)

step("C1: 470 µF capacitor", "<p>The stripe on the can marks <b>&minus;</b>. The <b>+</b> leg goes into the hole printed +. "
     "Wrong way round, it can burst when the battery is connected.</p>", ["C1"])
step("Check with the multimeter", "<p>Nothing plugged in. Open <code>hardware/pcb/out/board_test.html</code> and do part A: "
     "no beep between GND, 3V3, 5V, 5V5 and VBAT. Then part B if you want to check every connection.</p>"
     "<p>Look over the copper side with a phone camera zoomed in: no solder bridges between neighbouring pads, every joint shiny and "
     "cone-shaped.</p>")
step("PCF8574 I&sup2;C wires", "<p>4 wires, each about <b>7&nbsp;cm</b> (check with the module in place before cutting): keep a <b>female Dupont end</b> on one side and plug it onto the module's bent pin; strip 3&nbsp;mm of the other end, push it into its hole of the <b>PCF I2C</b> column from the printed side and solder it on the copper side (no header pins in those 4 holes). Match the <b>names</b>, not the order: module SCL &rarr; SCL, SDA &rarr; SDA, GND &rarr; GND, VCC (square pad) &rarr; 3V3. The PCB column reads GND, 3V3, SDA, SCL from the front edge.</p>", ["J_PCFI2C"])
step("Wire pads: what goes where (one stays EMPTY)", "<p>The 13 big square pads take power and motor wires later, in the assembly guide's connection steps. "
     "Nothing is soldered to them now. Each one is printed with the wire it gets:</p><ul>"
     "<li><b>MP1584 +</b> / <b>MP1584 &minus;</b>: the 5&nbsp;V buck's output (+ on the left edge next to the ESP32, &minus; on the front edge)</li>"
     "<li><b>+</b> / <b>&minus;</b> under the word <b>LM2596</b>: the servo buck's output (rear edge, under SERVO)</li>"
     "<li><b>SWITCH</b>: the rocker switch's output terminal; <b>BAT &minus;</b>: the battery holder's minus</li>"
     "<li><b>A01, A02, B02, B01</b>: the motor wires</li></ul>"
     "<p class='warn'><b>The pad printed SPARE (a spare 5&nbsp;V pad): leave it EMPTY.</b> It is the highlighted pad at the front, beside MP1584 &minus;. It is already "
     "joined to the 5&nbsp;V supply by a track, so it needs no wire. Never connect a buck, the battery or the switch to it.</p>",
     ["W_5VB"])
step("Plug in the modules", "<p><b>TB6612</b>: into its sockets with VM and PWMA at the printed VM / PWMA end. <b>ESP32</b>: only at the end of "
     "the robot build (assembly guide, &ldquo;Close up&rdquo;), USB socket towards the left edge, VIN at the printed VIN.</p>"
     "<p>The wire pads get their wires in the assembly guide's connection steps (the SPARE pad stays empty).</p>"
     "<p>The <b>button / LED board</b> is a separate piece of dot board with no PCB: it has its own guide, <code>out/button_board.html</code>.</p>",
     ["U3A", "U3B"])


# ---------------------------------------------------------------- board picture
def board_svg():
    o = [f'<svg viewBox="0 0 {W:.0f} {H:.0f}" role="img" aria-label="PCB, component side">',
         f'<rect class="bd" x="{M}" y="{M}" width="{W - 2 * M:.0f}" height="{H - 2 * M:.0f}" rx="5"/>']
    for (hx, hy) in D["holes"]:
        o.append(f'<circle class="hole" cx="{X(hy):.1f}" cy="{Y(hx):.1f}" r="{1.6 * S:.1f}"/>')
    for c in D["components"]:
        ref, fp, pins = c["ref"], c["fp"], c["pins"]
        g = [f'<g class="part" data-ref="{ref}">']
        xs, ys = [p[0] for p in pins], [p[1] for p in pins]
        if fp.startswith(("Pin", "R_", "CP_")):
            pad = 1.27 if not fp.startswith("CP_") else 4.2
            if fp.startswith("CP_"):
                cx_, cy_ = sum(xs) / 2, sum(ys) / 2
                g.append(f'<circle class="outl" cx="{X(cy_):.1f}" cy="{Y(cx_):.1f}" r="{4.0 * S:.1f}"/>')
            elif fp.startswith("R_"):
                g.append(f'<circle class="outl" cx="{X(ys[0]):.1f}" cy="{Y(xs[0]):.1f}" r="{1.3 * S:.1f}"/>')
            elif ref != "J_PCFI2C":                    # PCF I2C: bare holes for soldered wires
                g.append(f'<rect class="outl" x="{X(max(ys)) - 1.27 * S:.1f}" y="{Y(max(xs)) - 1.27 * S:.1f}" '
                         f'width="{(max(ys) - min(ys) + 2.54) * S:.1f}" height="{(max(xs) - min(xs) + 2.54) * S:.1f}" rx="2"/>')
        for k, (x, y) in enumerate(pins):
            r = 1.05 if fp.startswith("SolderWire") else 0.85
            g.append(f'<circle class="pad" cx="{X(y):.1f}" cy="{Y(x):.1f}" r="{r * S:.1f}"/>')
        if fp.startswith("R_"):
            g.append(f'<text class="bodyt" x="{X(ys[0]):.1f}" y="{Y(xs[0]) - 1.6 * S:.1f}" text-anchor="middle">body</text>')
        if fp.startswith("CP_"):
            (x, y) = pins[0]
            g.append(f'<text class="bodyt" x="{X(y) - 1.6 * S:.1f}" y="{Y(x) + 4:.1f}" text-anchor="middle">+</text>')
        lab = c.get("label") if fp.startswith("PinHeader") else None
        if lab:
            x, y = pins[0]
            tx, ty = X(y) + 2, Y(x) - 1.4 * S
            g.append(f'<text class="cl" x="{tx:.1f}" y="{ty:.1f}" transform="rotate(-50 {tx:.1f} {ty:.1f})">{html.escape(lab)}</text>')
        if fp.startswith(("R_", "CP_")):
            x, y = (sum(xs) / 2, sum(ys) / 2)
            g.append(f'<text class="rl" x="{X(y) + 1.9 * S:.1f}" y="{Y(x) + 4:.1f}">{ref}</text>')
        g.append("</g>")
        o += g
    for nm, (x0, x1, y0, y1) in (("ESP32", (-9.8, 18.4, -16.6, 34.7)), ("TB6612", (-12.1, 7.9, -31.6, -11.6)), ("PCF8574 (flat)", (-7.65, 9.35, -10.75, 27.25))):
        o.append(f'<rect class="mod" x="{X(y1):.1f}" y="{Y(x1):.1f}" width="{(y1 - y0) * S:.1f}" height="{(x1 - x0) * S:.1f}" rx="4"/>')
        o.append(f'<text class="modt" x="{X(y1) + 6:.1f}" y="{Y(x0) - 6:.1f}">{nm}</text>')
    o.append(f'<text class="front" x="{W / 2:.0f}" y="16" text-anchor="middle">&uarr; FRONT of the robot</text>')
    o.append("</svg>")
    return "".join(o)


page = """<title>PeraBot PCB Soldering</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
/* Layout: the board picture stays in view; the step list scrolls beside it (stacked on phones). */
:root { --bg:#f1f4f2; --panel:#fff; --ink:#18221d; --mut:#5c6b63; --line:#d3ddd6; --acc:#e8650f; --done:#2e9e5b;
  --pcb:#1f6f43; --pad:#c9a24a; --silk:#ffffff; --f:"Segoe UI",system-ui,sans-serif; --mono:Consolas,ui-monospace,monospace }
@media (prefers-color-scheme:dark){ :root:not([data-theme="light"]){ --bg:#121815; --panel:#1a221e; --ink:#e3ebe6; --mut:#93a39a; --line:#2b3731; color-scheme:dark } }
:root[data-theme="dark"]{ --bg:#121815; --panel:#1a221e; --ink:#e3ebe6; --mut:#93a39a; --line:#2b3731; color-scheme:dark }
* { box-sizing:border-box } body { margin:0; background:var(--bg); color:var(--ink); font:15px/1.55 var(--f);
  padding-left:max(16px, env(safe-area-inset-left, 0px)); padding-right:max(16px, env(safe-area-inset-right, 0px)); padding-block:18px 60px }
h1 { font-size:24px; margin:0 0 4px } .sub { color:var(--mut); margin:0 0 14px; max-width:75ch }
.main { display:grid; grid-template-columns:minmax(0,1.05fr) minmax(0,1fr); gap:18px; align-items:start; max-width:1300px; margin:0 auto }
.pic { position:sticky; top:12px; background:var(--panel); border:1px solid var(--line); border-radius:10px; padding:10px }
.pic svg { width:100%; height:auto; display:block }
.bar { display:flex; gap:8px; align-items:center; margin-top:8px; flex-wrap:wrap }
.bar button { font:inherit; padding:6px 12px; border-radius:6px; border:1px solid var(--line); background:var(--bg); color:var(--ink); cursor:pointer }
.bar span { flex:1; color:var(--mut); font-size:13px; min-width:120px }
.steps { display:grid; gap:10px; min-width:0 }
.st { background:var(--panel); border:1px solid var(--line); border-radius:10px; padding:12px 14px; cursor:pointer }
.st.active { border-color:var(--acc); box-shadow:0 0 0 1px var(--acc) } .st.done { opacity:.6 }
.st h2 { font-size:16px; margin:0; display:flex; gap:10px; align-items:center } .st h2 .n { font:600 13px var(--mono); color:var(--acc); min-width:2em }
.st h2 label { margin-left:auto; font:400 13px var(--f); color:var(--mut); display:flex; gap:6px; align-items:center }
.st p { margin:8px 0 0; max-width:70ch } code { font:13px var(--mono) }
.st p.warn { background:#fde8d8; color:#5a2a08; border-left:4px solid var(--acc); border-radius:6px; padding:8px 12px }
.st ul { margin:6px 0 0; padding-left:20px }
svg .bd { fill:var(--pcb) } svg .hole { fill:var(--bg); stroke:#888 } svg .pad { fill:var(--pad); stroke:#6b5420; stroke-width:.6 }
svg .outl { fill:none; stroke:var(--silk); stroke-width:1.1; opacity:.55 } svg .cl, svg .rl { font:600 9px var(--f); fill:var(--silk); opacity:.8 }
svg .bodyt { font:600 8px var(--f); fill:var(--silk); display:none } svg .mod { fill:none; stroke:#ddd; stroke-dasharray:5 4; opacity:.5 }
svg .modt { font:600 11px var(--f); fill:#ddd; opacity:.6 } svg .front { font:600 12px var(--f); fill:var(--mut) }
svg .part.cur .pad { fill:var(--acc); stroke:#fff; stroke-width:1.2 } svg .part.cur .outl { stroke:var(--acc); opacity:1; stroke-width:2 }
svg .part.cur .bodyt { display:block; fill:#fff } svg .part.cur .cl, svg .part.cur .rl { fill:var(--acc); opacity:1 }
svg .part.ok .pad { fill:var(--done) }
@media (max-width:860px){ .main { grid-template-columns:minmax(0,1fr) } .pic { position:sticky; top:0; z-index:2 } }
</style>
<h1>PeraBot main board v3: soldering</h1>
<p class="sub">Single-sided PCB. Work down the list; click a step to show its part on the board. Ticks are remembered in this browser.</p>
<div class="main">
  <div class="pic">__SVG__
    <div class="bar"><button id="prev">&larr; Prev</button><button id="next">Next &rarr;</button><span id="cnt"></span></div>
  </div>
  <div class="steps" id="steps"></div>
</div>
<script>
const S = __STEPS__;
const K = "perabot-pcb-solder-v3"; let done = {}; try { done = JSON.parse(localStorage.getItem(K) || "{}"); } catch (e) {}
const save = () => { try { localStorage.setItem(K, JSON.stringify(done)); } catch (e) {} };
const host = document.getElementById("steps"); let cur = 0;
S.forEach((s, i) => host.insertAdjacentHTML("beforeend", `<section class="st" data-i="${i}"><h2><span class="n">${i + 1}</span>${s.title}
  <label><input type="checkbox" data-i="${i}"> done</label></h2>${s.text}</section>`));
function paint() {
  const doneRefs = new Set(); S.forEach((s, i) => { if (done[i]) s.refs.forEach(r => doneRefs.add(r)); });
  document.querySelectorAll(".part").forEach(g => { const r = g.dataset.ref;
    g.classList.toggle("cur", S[cur].refs.includes(r)); g.classList.toggle("ok", doneRefs.has(r) && !S[cur].refs.includes(r)); });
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
go(Math.max(0, S.findIndex((s, i) => !done[i])), true);
</script>
"""
page = page.replace("__SVG__", board_svg()).replace("__STEPS__", json.dumps([{"title": s["title"], "text": s["text"], "refs": s["refs"]} for s in steps]))
os.makedirs(os.path.join(HERE, "out"), exist_ok=True)
open(os.path.join(HERE, "out", "soldering_guide.html"), "w", encoding="utf-8").write(page)
print(len(steps), "steps -> out/soldering_guide.html")
