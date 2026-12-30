"""Draw the website's diagrams as clean, theme-aware SVGs (docs/images/*.svg).

    python tools/make_site_figures.py

Data figures come from the repo itself:
  sim-mission.svg  FinalArena.proto + Obstacles.proto + the robot's TRUE path from a full
                   software-in-the-loop mission (controllers/arena_judge/judge.log, TRACE line)
  sim-s1-map.svg   the occupancy map the firmware built in Section 1 of that run
                   (controllers/perabot_main/s1_map.json) over the real obstacles
  sim-arenas.svg   six randomly generated obstacle fields (protos/ObstaclesR1..R6.proto)
Engineering drawings (gripper GA, chassis decks) are cropped from hardware/ and written as
light and dark PNGs (*-light.png / *-dark.png).

Each SVG is written as -light.svg and -dark.svg (iPhone Safari ignores dark mode inside SVG
images); the page picks one with <picture>."""
import json
import os
import re

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "docs", "images")

STYLE = """<style>
svg{--ink:INK;--gold:GOLD}
text{font-family:Inter,system-ui,Segoe UI,sans-serif;fill:var(--ink)}
.lbl{font-size:13px} .h{font-size:14px;font-weight:600}
.ln{fill:none;stroke:var(--ink);stroke-width:1.3;stroke-opacity:.95}
.fn{fill:none;stroke:var(--ink);stroke-width:1;stroke-opacity:.4}
.dash{fill:none;stroke:var(--ink);stroke-width:1.2;stroke-opacity:.8;stroke-dasharray:4 3}
.wall{fill:var(--ink);fill-opacity:.95} .tape{fill:var(--ink);fill-opacity:.45}
.path{fill:none;stroke:var(--gold);stroke-width:2.2;stroke-linejoin:round;stroke-linecap:round}
.dot{fill:var(--gold)}
.hatch line{stroke:var(--ink);stroke-width:1;stroke-opacity:.7}
</style>
<defs>
<pattern id="hb" width="7" height="7" patternUnits="userSpaceOnUse" class="hatch"><line x1="0" y1="7" x2="7" y2="0"/></pattern>
<pattern id="hg" width="7" height="7" patternUnits="userSpaceOnUse" class="hatch"><line x1="0" y1="7" x2="7" y2="0"/><line x1="0" y1="0" x2="7" y2="7"/></pattern>
</defs>"""
# Line-sketch style shared with the 3D sketches: outlines in ink, the robot's path in gold.
# Clue tiles: blue = single hatch, green = cross hatch. Red strips / START / END: dashed outline.


THEMES = {"light": ("#14172b", "#b07d1e"), "dark": ("#eef0fa", "#e3b55a")}


def svg(w, h, body, title):
    # written once with placeholders; main() makes a -light and a -dark file from it
    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" role="img">'
            f'<title>{title}</title>{STYLE}{body}</svg>\n')


def boxes(proto):
    src = open(os.path.join(ROOT, "protos", proto), encoding="utf-8").read()
    out = []
    for b in src.split("Solid {")[1:]:
        t = re.search(r"translation ([\d.\-]+) ([\d.\-]+) ([\d.\-]+)", b)
        sz = re.search(r"size ([\d.]+) ([\d.]+) ([\d.]+)", b)
        if t and sz and float(sz.group(3)) >= 0.05 and "boundingObject" in b:
            out.append((float(t.group(1)), float(t.group(2)), float(sz.group(1)), float(sz.group(2))))
    return out


def flats(proto):
    src = open(os.path.join(ROOT, "protos", proto), encoding="utf-8").read()
    out = {}
    for b in src.split("Solid {")[1:]:
        n = re.search(r'name "([^"]+)"', b)
        t = re.search(r"translation ([\d.\-]+) ([\d.\-]+)", b)
        sz = re.search(r"size ([\d.]+) ([\d.]+) ([\d.]+)", b)
        if n and t and sz and float(sz.group(3)) < 0.005:
            out[n.group(1)] = (float(t.group(1)), float(t.group(2)), float(sz.group(1)), float(sz.group(2)))
    return out


def trace():
    log = open(os.path.join(ROOT, "controllers", "arena_judge", "judge.log"), encoding="utf-8").read()
    m = re.search(r"^TRACE (.*)$", log, re.M)
    return [tuple(map(float, p.split(","))) for p in m.group(1).split()]


def poly(pts):
    return " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)


# ------------------------------------------------------------------ full mission (landscape)
def mission():
    S, M = 200, 30                                   # px per metre, margin
    W, H = 3.66 * S + 2 * M, 2.44 * S + 2 * M + 40
    tx = lambda x, y: (M + y * S, M + x * S)  # arena (x,y) -> svg: START bottom-left, END top-right
    body = []
    for n, (x, y, sx, sy) in flats("FinalArena.proto").items():
        if "floor" in n:
            continue
        x0, y0 = tx(x - sx / 2, y - sy / 2)
        r = f'x="{x0:.1f}" y="{y0:.1f}" width="{sy * S:.1f}" height="{sx * S:.1f}"'
        if n.startswith(("line", "board_line")):
            body.append(f'<rect class="tape" {r}/>')
        elif "blue" in n:
            body.append(f'<rect {r} fill="url(#hb)"/><rect class="ln" {r}/>')
        elif "green" in n:
            body.append(f'<rect {r} fill="url(#hg)"/><rect class="ln" {r}/>')
        else:
            body.append(f'<rect class="dash" {r}/>')
    for x, y, sx, sy in boxes("Obstacles.proto"):
        x0, y0 = tx(x - sx / 2, y - sy / 2)
        body.append(f'<rect class="ln" x="{x0:.1f}" y="{y0:.1f}" width="{sy * S:.1f}" height="{sx * S:.1f}"/>')
    for x, y, sx, sy in boxes("FinalArena.proto"):
        x0, y0 = tx(x - sx / 2, y - sy / 2)
        body.append(f'<rect class="wall" x="{x0:.1f}" y="{y0:.1f}" width="{max(sy * S, 2.2):.1f}" height="{max(sx * S, 2.2):.1f}"/>')
    pts = trace()
    body.append(f'<polyline class="path" points="{poly(tx(x, y) for _, x, y in pts)}"/>')
    sx_, sy_ = tx(pts[0][1], pts[0][2])
    ex, ey = tx(pts[-1][1], pts[-1][2])
    body.append(f'<circle cx="{sx_:.1f}" cy="{sy_:.1f}" r="6" class="dot"/>')
    body.append(f'<circle cx="{ex:.1f}" cy="{ey:.1f}" r="6" class="dot"/>')
    body.append(f'<text x="{sx_ + 12:.1f}" y="{sy_ + 4:.1f}" class="lbl" font-weight="600">START</text>')
    body.append(f'<text x="{ex + 2:.1f}" y="{ey + 26:.1f}" class="lbl" font-weight="600" text-anchor="middle">END</text>')
    for i, (lab, y) in enumerate((("1  Obstacle field", 0.61), ("2  Maze", 1.83), ("3  Game board", 3.05))):
        x0, _ = tx(0, y)
        body.append(f'<text x="{x0:.1f}" y="{H - 14}" class="h" text-anchor="middle">{lab}</text>')
    return svg(int(W), int(H), "".join(body), "The robot's full mission in the simulator")


# ------------------------------------------------------------------ Section 1: what the robot mapped
def s1_map():
    S, M = 260, 24
    W, H = 2.44 * S + 2 * M, 1.22 * S + 2 * M + 34
    tx = lambda x, y: (M + (2.44 - x) * S, M + y * S)   # START top-left, exit bottom-right (as in sim-mission)
    m = json.load(open(os.path.join(ROOT, "controllers", "perabot_main", "s1_map.json"), encoding="utf-8"))
    body = ['<rect class="ln" x="%d" y="%d" width="%.1f" height="%.1f"/>' % (M, M, 2.44 * S, 1.22 * S)]
    for x, y, sx, sy in boxes("Obstacles.proto"):
        x0, y0 = tx(x + sx / 2, y - sy / 2)
        body.append(f'<rect x="{x0:.1f}" y="{y0:.1f}" width="{sx * S:.1f}" height="{sy * S:.1f}" class="dash"/>')
    r = m["res"] * S
    for x, y in m["occupied"]:
        if not (0 <= x <= 2.44 and 0 <= y <= 1.22):              # hits on the far side of the arena walls
            continue
        x0, y0 = tx(x + m["res"] / 2, y - m["res"] / 2)
        body.append(f'<rect x="{x0:.1f}" y="{y0:.1f}" width="{r:.1f}" height="{r:.1f}" class="wall" fill-opacity=".85"/>')
    pts = [p for p in trace() if p[0] <= 33.0]
    body.append(f'<polyline class="path" points="{poly(tx(x, y) for _, x, y in pts)}"/>')
    a, b = tx(pts[0][1], pts[0][2]), tx(pts[-1][1], pts[-1][2])
    body.append(f'<circle cx="{a[0]:.1f}" cy="{a[1]:.1f}" r="6" class="dot"/><circle cx="{b[0]:.1f}" cy="{b[1]:.1f}" r="6" class="dot"/>')
    body.append(f'<text x="{a[0] + 12:.1f}" y="{a[1] + 4:.1f}" class="lbl" font-weight="600">START</text>')
    body.append(f'<text x="{b[0] - 12:.1f}" y="{b[1] + 4:.1f}" class="lbl" font-weight="600" text-anchor="end">EXIT</text>')
    ly = H - 12
    body.append(f'<rect x="{M}" y="{ly - 10}" width="11" height="11" class="wall"/><text x="{M + 17}" y="{ly}" class="lbl">what the robot mapped</text>')
    body.append(f'<rect x="{M + 200}" y="{ly - 10}" width="11" height="11" class="dash"/><text x="{M + 217}" y="{ly}" class="lbl">real obstacles</text>')
    body.append(f'<line x1="{M + 350}" y1="{ly - 4}" x2="{M + 372}" y2="{ly - 4}" class="path"/><text x="{M + 378}" y="{ly}" class="lbl">route driven</text>')
    return svg(int(W), int(H), "".join(body), "The obstacle map the robot built while driving")


# ------------------------------------------------------------------ six random arenas
def arenas():
    S, cw, ch, g = 95, 2.44 * 95, 1.22 * 95, 18
    W, H = 2 * cw + g + 4, 3 * ch + 2 * g + 4                 # 2 x 3, so it stands as tall as the map beside it
    body = []
    for k in range(6):
        ox, oy = 2 + (k % 2) * (cw + g), 2 + (k // 2) * (ch + g)
        tx = lambda x, y: (ox + (2.44 - x) * S, oy + y * S)
        body.append(f'<rect class="fn" x="{ox}" y="{oy}" width="{cw:.1f}" height="{ch:.1f}"/>')
        for x, y, sx, sy in boxes(f"ObstaclesR{k + 1}.proto"):
            x0, y0 = tx(x + sx / 2, y - sy / 2)
            body.append(f'<rect class="ln" x="{x0:.1f}" y="{y0:.1f}" width="{sx * S:.1f}" height="{sy * S:.1f}"/>')
        a, b = tx(2.315, 0.125), tx(0.22, 1.10)
        body.append(f'<circle cx="{a[0]:.1f}" cy="{a[1]:.1f}" r="4" class="dot"/><circle cx="{b[0]:.1f}" cy="{b[1]:.1f}" r="4" class="dot"/>')
    return svg(int(W), int(H), "".join(body), "Six randomly generated obstacle fields")


# ------------------------------------------------------------------ engineering drawings -> web
INK_DARK = (238, 240, 250)
GOLD_LIGHT, GOLD_DARK = (176, 125, 30), (227, 181, 90)
FILLS = ((216, 240, 216), (255, 224, 138))   # flat area fills on the cutting sheet, not lines


def drawing(src, box, name, scale=1.0):
    """Crop a white-paper drawing and write it as a light and a dark line sketch (PNG).

    All ink becomes one line colour (dark on light pages, light on dark pages); the red
    component outlines become the gold accent used across the site."""
    from PIL import Image, ImageFilter
    im = Image.open(os.path.join(ROOT, src)).convert("RGB").crop(box)
    if scale != 1.0:
        im = im.resize((round(im.width * scale), round(im.height * scale)), Image.LANCZOS)
    w, h = im.size
    px = im.load()
    light = Image.new("RGBA", (w, h))
    dark = Image.new("RGBA", (w, h))
    lp, dp = light.load(), dark.load()
    for y in range(h):
        for x in range(w):
            r, g, b = px[x, y]
            if any(abs(r - fr) + abs(g - fg) + abs(b - fb) < 30 for fr, fg, fb in FILLS):
                r = g = b = 255
            a = 255 - min(r, g, b)
            if a < 12:
                lp[x, y] = dp[x, y] = (0, 0, 0, 0)
                continue
            k = 255 - a                                           # un-blend from white paper
            c = tuple(max(0, min(255, round((v - k) * 255 / a))) for v in (r, g, b))
            sat = max(c) - min(c)
            if sat > 90 and c[0] > c[2] + 60:                      # red outlines -> gold accent
                lp[x, y] = GOLD_LIGHT + (a,)
                dp[x, y] = GOLD_DARK + (a,)
            else:
                lp[x, y] = (20, 23, 43, a)
                dp[x, y] = INK_DARK + (a,)
    paper = Image.new("RGBA", (w, h), (255, 255, 255, 255))      # light version on white, so "enlarge" reads anywhere
    Image.alpha_composite(paper, light).convert("RGB").save(os.path.join(OUT, name + "-light.png"), optimize=True)
    dark.save(os.path.join(OUT, name + "-dark.png"), optimize=True)
    print("wrote docs/images/%s-light.png / -dark.png  %dx%d" % (name, w, h))


def drawings():
    # chassis: the two laser-cut decks from the cutting sheet
    drawing("hardware/chassis/out/view/sheet_12x12.png", (62, 676, 1252, 1339), "chassis-decks")


def main():
    os.makedirs(OUT, exist_ok=True)
    for name, fn in (("sim-mission", mission), ("sim-s1-map", s1_map), ("sim-arenas", arenas)):
        doc = fn()
        for theme, (ink, gold) in THEMES.items():
            out = f"{name}-{theme}.svg"
            doc_t = doc.replace("var(--ink)", ink).replace("var(--gold)", gold)   # plain colours, no CSS variables
            doc_t = doc_t.replace("svg{--ink:INK;--gold:GOLD}", "")
            open(os.path.join(OUT, out), "w", encoding="utf-8").write(doc_t)
            print("wrote docs/images/" + out)
    drawings()


if __name__ == "__main__":
    main()
