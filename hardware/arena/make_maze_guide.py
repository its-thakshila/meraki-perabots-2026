"""Build guide for the reusable 4x4 practice maze (Section 2) -> out/maze_4x4_build_guide.pdf

    python hardware/arena/make_maze_guide.py            # regiform 12 mm thick (competition wall thickness)
    python hardware/arena/make_maze_guide.py 25         # other sheet thickness in mm

Competition sizes: 250 mm cell pitch (wall centre to wall centre), 100 mm high walls.
Materials: one 1000 x 1000 mm regiform sheet, black drawing paper 2 x 1.5 ft (609.6 x 457.2 mm), A4 colour sheets.
No posts: frame 2 x 1000 + 2 x 750, inside panels (250 - t); joints pinned (end against side), walls on
double-sided tape over masking tape, so inside walls can be moved for any layout.
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Polygon, Rectangle

T = float(sys.argv[1]) if len(sys.argv) > 1 else 12.0      # regiform thickness, mm
PITCH, H, N = 250.0, 100.0, 4
L = PITCH - T                                                # panel length
SHEET = 1000.0
BLK_W, BLK_H = 609.6, 457.2                                  # black drawing paper
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
os.makedirs(OUT, exist_ok=True)
PDF = os.path.join(OUT, "maze_4x4_build_guide.pdf")
A4P, A4L = (8.27, 11.69), (11.69, 8.27)


def page(fig_size, title):
    fig = plt.figure(figsize=fig_size)
    fig.text(0.06, 0.955, title, fontsize=15, weight="bold")
    fig.text(0.06, 0.93, f"PeraBots practice maze 4x4  |  cell 250 mm  |  walls 100 mm high  |  regiform t = {T:.0f} mm",
             fontsize=8.5, color="0.35")
    return fig


def text(fig, x, y, lines, size=9.5, dy=0.022):
    for ln in lines:
        bold = ln.startswith("**")
        fig.text(x, y, ln.strip("*"), fontsize=size, weight="bold" if bold else "normal")
        y -= dy
    return y


# ------------------------------------------------------------------ page 1: overview
def p_overview(pdf):
    fig = page(A4P, "1. Overview and parts")
    y = text(fig, 0.06, 0.89, [
        "**How it works (no posts)",
        "The OUTER FRAME is 4 long pieces: left and right walls 1000 mm (one full strip each), bottom and top",
        "750 mm (they leave the entry and the exit door open). INSIDE WALLS are panels one cell long. Where two",
        "walls meet, the END of one presses against the SIDE of the other and 2 pins go through the side into the",
        "end. Everything stands on DOUBLE-SIDED TAPE laid on MASKING TAPE, so inside walls can be peeled off and",
        "moved for a new layout without tearing the floor.",
        f"Without posts the walls sit up to {T / 2:.0f} mm off the exact grid at some joints - fine for practice.",
        "",
        "**Parts (all from ONE 1 x 1 m regiform sheet, 10 strips 100 mm high)",
        "  2 side walls     1000 x 100 mm  (left, right)",
        "  2 end walls       750 x 100 mm  (bottom with the entry gap, top with the exit-door gap)",
        f"  14 inside panels  {L:.0f} x 100 mm  (a 4x4 maze uses about 9; the rest give layout options)",
        "",
        "**Other materials",
        "  Black drawing paper 2 x 1.5 ft: 5 sheets (floor 1 x 1 m) + 1 spare",
        "  Red A4: 4 (two 250 x 250 red tiles: in front of the entry and past the exit door)",
        "  Blue A4: 4, green A4: 4 (two tiles each, 250 x 250, on dead-end cells)",
        "  Pins: ball-head sewing pins or map pins, 30-40 mm long (~80)",
        "  Double-sided tape 12-18 mm (~10 m; foam tape is best for the outer frame)",
        "  Masking (paper) tape 18-24 mm (~10 m), clear tape, white chalk",
        "  Sharp snap-off cutter (new blade), 1 m metal ruler, set square, cutting mat or board",
        "",
        "**Pages",
        "  2  Cutting plan for the regiform sheet (to scale)",
        "  3  Pinned corner joints and the tape",
        "  4  Floor: paper layout, grid corners, entry/exit and red tiles",
        "  5  Assembly steps",
        "  6  Colour tiles from A4",
        "  7  Layout cards: draw a layout, send it to Claude for a check and the expected robot answer",
        "",
        "**Rules for a layout (same as the competition)",
        "  - Entry: bottom-left cell, from below.  Exit door: top wall of the top-right cell.",
        "  - The exit must be reachable from the entry. Blue / green tiles only on DEAD-END cells.",
        "",
        "**Cutting regiform cleanly",
        "  New blade, extended long, held low. 3-4 light passes along the metal ruler, not one hard cut.",
    ], dy=0.0225)
    pdf.savefig(fig); plt.close(fig)


# ------------------------------------------------------------------ page 2: cutting plan
def p_cutting(pdf):
    fig = page(A4P, "2. Cutting plan - 1000 x 1000 mm regiform sheet (to scale)")
    ax = fig.add_axes([0.08, 0.17, 0.84, 0.72])
    ax.add_patch(Rectangle((0, 0), SHEET, SHEET, fill=False, lw=1.5))
    plan = {0: [("LEFT wall", 1000, "#9fc5ff")], 1: [("RIGHT wall", 1000, "#9fc5ff")],
            2: [("BOTTOM wall (entry gap)", 750, "#9fc5ff"), ("I1", L, "#d8f2d8")],
            3: [("TOP wall (exit gap)", 750, "#9fc5ff"), ("I2", L, "#d8f2d8")]}
    n = 3
    for s_ in (4, 5, 6):
        plan[s_] = [(f"I{n + k}", L, "#d8f2d8") for k in range(4)]
        n += 4
    for s_ in range(10):
        y0 = SHEET - (s_ + 1) * H
        ax.plot([0, SHEET], [y0, y0], "k", lw=0.8)
        ax.text(-12, y0 + H / 2, f"S{s_ + 1}", ha="right", va="center", fontsize=8, weight="bold")
        x = 0
        for name, ln, col in plan.get(s_, []):
            ax.add_patch(Rectangle((x, y0), ln, H, fc=col, ec="k", lw=0.6))
            ax.text(x + ln / 2, y0 + H / 2, f"{name}\n{ln:.0f} x 100", ha="center", va="center", fontsize=6.5)
            x += ln
        if s_ in plan and x < SHEET - 1:
            ax.add_patch(Rectangle((x, y0), SHEET - x, H, fc="0.85", ec="k", lw=0.4, hatch="///"))
        if s_ not in plan:
            ax.text(SHEET / 2, y0 + H / 2, "SPARE strip (re-cut anything that breaks, or longer inside walls)",
                    ha="center", va="center", fontsize=7.5, color="0.4")
    ax.set_xlim(-60, SHEET + 20); ax.set_ylim(-20, SHEET + 20); ax.set_aspect("equal"); ax.axis("off")
    text(fig, 0.08, 0.14, [
        "1. Mark ten 100 mm strips across the sheet (S1-S10) and cut them first.",
        "2. S1, S2: keep whole = LEFT and RIGHT walls (1000). S3, S4: cut 750 = BOTTOM and TOP walls; the offcut gives",
        f"   one inside panel each. S5-S7: 4 inside panels each, {L:.0f} mm long. Grey = waste. S8-S10 = spare.",
        "3. Label each piece lightly in pencil. Check every inside panel against the first one.",
    ], size=8.5, dy=0.02)
    pdf.savefig(fig); plt.close(fig)


# ------------------------------------------------------------------ page 3: joints and tape
def p_details(pdf):
    fig = page(A4L, "3. Pinned joints and tape (top views x2, end view 1:2)")
    ax = fig.add_axes([0.04, 0.08, 0.92, 0.8])

    def wall(x0, y0, w, h, col="#cfe3ff"):
        ax.add_patch(Rectangle((x0, y0), w, h, fc=col, ec="k", lw=0.8))

    def pin(x0, y0, x1, y1):
        ax.plot([x0, x1], [y0, y1], color="crimson", lw=1.6)
        ax.plot([x0], [y0], "o", color="crimson", ms=4)

    t2 = T * 2
    # L corner
    wall(0, 0, 160, t2); wall(0, t2, t2, 140)
    pin(6, -22, 6, t2 + 14); pin(18, -22, 18, t2 + 14)          # up through the bottom wall's side into the upright's end
    ax.text(0, -32, "L-CORNER (top view, x2)\nthe end of one wall presses\nagainst the SIDE of the other;\n"
            "2 pins through the side\ninto the end", fontsize=8, va="top")
    # T junction
    ox = 260
    wall(ox, 0, 240, t2); wall(ox + 120 - t2 / 2, t2, t2, 140)
    pin(ox + 120 - 6, -22, ox + 120 - 6, t2 + 14); pin(ox + 120 + 6, -22, ox + 120 + 6, t2 + 14)
    ax.text(ox, -32, "T-JUNCTION: the through-wall keeps\ngoing, the branch ends against its\nside: 2 pins from "
            "the other side", fontsize=8, va="top")
    # straight join
    ox = 580
    wall(ox, 60, 120, t2); wall(ox + 120, 60, 120, t2)
    pin(ox + 105, 60 + t2 + 18, ox + 135, 60 - 6)
    pin(ox + 135, 60 + t2 + 18, ox + 105, 60 - 6)
    ax.text(ox, 40, "STRAIGHT JOIN: ends pushed\ntogether, 2 pins crossed\nthrough the joint at an angle", fontsize=8,
            va="top")
    # tape, end view 1:2
    bx, by = 600, 150
    ax.add_patch(Rectangle((bx - 25, by - 3), 50 + T * 0.5 * 2, 2, fc="#e8d8a0", ec="k", lw=0.5))
    ax.add_patch(Rectangle((bx, by - 1), T, 1.5, fc="0.3", ec="k", lw=0.5))
    ax.add_patch(Rectangle((bx, by), T, 100, fc="#cfe3ff", ec="k"))
    ax.text(bx + 30, by + 60, "TAPE (end view of a wall, 1:1)\n1. masking tape on the floor (yellow)\n"
            "2. double-sided tape under the wall (dark)\nframe: full length; inside walls: 3 short pieces",
            fontsize=8, va="center")
    ax.text(bx - 25, by - 8, "floor (black paper)", fontsize=7.5, va="top")
    ax.text(0, 300, f"Wall thickness drawn {T:.0f} mm. Pins: 30-40 mm, pushed straight and level, about 30 mm and 70 mm up "
            "from the floor.", fontsize=9)
    ax.set_xlim(-40, 900); ax.set_ylim(-100, 320); ax.set_aspect("equal"); ax.axis("off")
    pdf.savefig(fig); plt.close(fig)


# ------------------------------------------------------------------ page 4: floor
def p_floor(pdf):
    fig = page(A4P, "4. Floor: black paper, grid corners, entry/exit, red tiles (1:10)")
    ax = fig.add_axes([0.1, 0.22, 0.8, 0.66])
    # paper: 2 columns x 2 rows of full sheets (long side along x), third row = strips from a 5th sheet
    m = 20                                   # paper starts 20 mm outside the outer wall centre lines
    x0, y0 = -m, -m
    for r in range(2):
        for c in range(2):
            ax.add_patch(Rectangle((x0 + c * BLK_W, y0 + r * BLK_H), BLK_W, BLK_H, fc="0.15", ec="w", lw=1.2))
            ax.text(x0 + c * BLK_W + 40, y0 + r * BLK_H + 40, f"sheet {r * 2 + c + 1}", color="w", fontsize=7)
    top = 1000 + 2 * m - 2 * BLK_H
    for c in range(2):
        ax.add_patch(Rectangle((x0 + c * BLK_W, y0 + 2 * BLK_H), BLK_W, top, fc="0.3", ec="w", lw=1.2))
    ax.text(x0 + 40, y0 + 2 * BLK_H + top / 2, f"strips from sheet 5, {top:.0f} mm wide", color="w", fontsize=7, va="center")
    # grid corners
    for i in range(N + 1):
        for j in range(N + 1):
            ax.plot(i * PITCH, j * PITCH, "o", color="w", ms=4)
    for i in range(N + 1):
        ax.text(i * PITCH, -55, f"{i * PITCH:.0f}", ha="center", fontsize=7)
        ax.text(-70, i * PITCH, f"{i * PITCH:.0f}", va="center", ha="right", fontsize=7)
    # outer frame with doors
    ax.plot([0, 0, 1000, 1000], [0, 1000, 1000, 0], color="#9fc5ff", lw=3)
    ax.plot([PITCH, 1000], [0, 0], color="#9fc5ff", lw=3)
    ax.plot([0, 750], [1000, 1000], color="#9fc5ff", lw=3)
    # red tiles
    ax.add_patch(Rectangle((T / 2, -PITCH - 10), PITCH - T, PITCH, fc="red", alpha=0.8))
    ax.text(PITCH / 2, -PITCH / 2 - 10, "RED tile\n(entry)", ha="center", va="center", color="w", fontsize=7, weight="bold")
    ax.add_patch(Rectangle((750 + T / 2, 1000 + 10), PITCH - T, PITCH, fc="red", alpha=0.8))
    ax.text(875, 1000 + PITCH / 2 + 10, "RED tile\n(past exit door)", ha="center", va="center", color="w", fontsize=7,
            weight="bold")
    ax.annotate("ENTRY\n(robot comes in going up)", (PITCH / 2, 0), (PITCH / 2 + 300, -170), fontsize=8,
                arrowprops=dict(arrowstyle="->"))
    ax.annotate("EXIT DOOR", (875, 1000), (500, 1150), fontsize=8, arrowprops=dict(arrowstyle="->"))
    ax.set_xlim(-200, 1250); ax.set_ylim(-320, 1320); ax.set_aspect("equal"); ax.axis("off")
    text(fig, 0.08, 0.19, [
        "1. Lay sheets 1-4 long side left-right, edge to edge (no gaps, no overlaps). Tape the joints UNDERNEATH.",
        f"2. Cut sheet 5 into 2 strips {top:.0f} mm wide for the top row. Trim the right-hand sheets so the floor is 1040 x 1040 mm.",
        "3. Mark the 25 grid corners: 250 mm apart, starting 20 mm in from the bottom-left paper corner.",
        "   Use tiny WHITE CHALK DOTS only - no lines (the robot could read lines). The walls will cover the dots.",
        "4. Red tiles (2 A4 each, see page 6): one below the entry cell, one above the top-right cell (outside the exit door).",
        "   They lie outside the black floor: put them on a flat surface level with the paper.",
    ], size=8.5, dy=0.02)
    pdf.savefig(fig); plt.close(fig)


# ------------------------------------------------------------------ page 5: assembly
def p_assembly(pdf):
    fig = page(A4P, "5. Assembly")
    text(fig, 0.06, 0.89, [
        "**A. Outer frame (once)",
        "1. Stick MASKING TAPE on the floor along the 4 outer wall lines (centred on the chalk dots). Rub it flat.",
        "2. Double-sided tape (foam is best) along the full bottom edge of the 4 frame pieces.",
        "3. LEFT and RIGHT walls (1000 mm): centred on the left and right dot columns, from the bottom dot to the top.",
        "4. BOTTOM wall (750 mm): from the 2nd bottom dot (x 250) to the RIGHT wall - its end presses against the",
        "   right wall's side; 2 pins through the right wall into its end. The gap on the left is the ENTRY.",
        "5. TOP wall (750 mm): from the LEFT wall's side to the 4th top dot (x 750); 2 pins through the left wall",
        "   into its end. The gap on the right is the EXIT DOOR.",
        "6. Check: walls upright, the frame square (diagonals equal), entry and exit gaps each one cell wide.",
        "",
        "**B. Inside walls (per layout)",
        "1. Draw the layout on a card (page 7) and send it to Claude for a check first.",
        "2. Masking tape on the floor where each inside wall goes; 3 short pieces of double-sided tape under each",
        "   panel (short pieces peel off easily for the next layout).",
        "3. Stand each panel on its grid line. Where its end meets another wall's SIDE: press it tight and push",
        "   2 pins through that side into its end (page 3). Two panels in a straight line: push the ends together,",
        "   2 crossed pins through the joint.",
        "4. Every opening must be a full cell wide (about 238 mm clear). Walls straight and upright.",
        "",
        "**C. Tiles",
        "1. Blue / green tiles only in dead-end cells. Tiny bits of double-sided tape UNDER the corners.",
        "2. Tiles and floor must lie flat: no curled corners, no bubbles (the line and colour sensors read them).",
        "",
        "**D. Changing the layout",
        "Pull the pins, peel the inside panels off SLOWLY (the masking tape protects the paper). New masking tape",
        "and fresh double-sided pieces for the new walls. Leave the outer frame in place.",
        "",
        "**E. Before a robot run",
        "- Robot in front of the entry, on the red tile, facing into the maze.",
        "- The firmware needs the 4x4 practice-maze setting (Claude adds it).",
        "- After the run, plug in USB: compare the robot's blue/green counts and left/right turns",
        "  with the answer Claude worked out for the layout.",
    ], size=9.3, dy=0.0235)
    pdf.savefig(fig); plt.close(fig)


# ------------------------------------------------------------------ page 6: tiles
def p_tiles(pdf):
    fig = page(A4P, "6. 250 x 250 mm colour tiles from A4 (1:3)")
    ax = fig.add_axes([0.12, 0.3, 0.76, 0.58])
    ax.add_patch(Rectangle((0, 0), 210, 297, fc="#ff9999", ec="k"))
    ax.add_patch(Rectangle((210, 0), 210, 297, fc="#ff9999", ec="k", alpha=0.6))
    ax.add_patch(Rectangle((0, 0), 250, 250, fill=False, ec="k", lw=2, ls="--"))
    ax.text(105, 280, "A4 #1", ha="center", fontsize=9)
    ax.text(315, 280, "A4 #2", ha="center", fontsize=9)
    ax.text(125, 125, "250 x 250 tile\n(cut along the dashed line)", ha="center", va="center", fontsize=9, weight="bold")
    ax.annotate("", (0, -12), (250, -12), arrowprops=dict(arrowstyle="<->")); ax.text(125, -16, "250", ha="center", va="top")
    ax.annotate("", (-12, 0), (-12, 250), arrowprops=dict(arrowstyle="<->")); ax.text(-16, 125, "250", ha="right", va="center")
    ax.set_xlim(-40, 440); ax.set_ylim(-40, 310); ax.set_aspect("equal"); ax.axis("off")
    text(fig, 0.08, 0.26, [
        "1. Lay two A4 sheets side by side, long sides up, edges touching exactly (no gap, no overlap).",
        "2. Join them with clear tape on the BACK.",
        "3. Mark and cut a 250 x 250 mm square from the bottom-left corner (dashed line).",
        "4. Make: 2 red (entry, exit), 2 blue, 2 green. The seam lies across the tile - keep it flat.",
        "Section 3 collection squares are only 100 x 100 mm: one A4 makes several.",
    ], size=9, dy=0.022)
    pdf.savefig(fig); plt.close(fig)


# ------------------------------------------------------------------ page 7: layout cards
def p_cards(pdf):
    fig = page(A4P, "7. Layout cards - draw the walls, mark B / G tiles, send to Claude")
    for k in range(4):
        ax = fig.add_axes([0.08 + (k % 2) * 0.46, 0.5 - (k // 2) * 0.44, 0.38, 0.38])
        for i in range(N + 1):
            for j in range(N + 1):
                ax.plot(i, j, "ko", ms=3)
        ax.plot([0, 0, 4, 4], [0, 4, 4, 0], "k", lw=2.5)
        ax.plot([1, 4], [0, 0], "k", lw=2.5)
        ax.plot([0, 3], [4, 4], "k", lw=2.5)
        ax.text(0.5, -0.35, "entry", ha="center", fontsize=7)
        ax.text(3.5, 4.2, "exit", ha="center", fontsize=7)
        if k == 0:                                   # worked example
            for (a, b) in EXAMPLE_WALLS:
                ax.plot([a[0], b[0]], [a[1], b[1]], "k", lw=2.5)
            ax.text(1.5, 1.5, "B", ha="center", va="center", fontsize=11, color="blue", weight="bold")
            ax.text(2.5, 3.5, "G", ha="center", va="center", fontsize=11, color="green", weight="bold")
            ax.set_title("EXAMPLE (check it with Claude)", fontsize=9)
        else:
            ax.set_title(f"Layout {k}: ____________", fontsize=9)
        ax.set_xlim(-0.4, 4.4); ax.set_ylim(-0.6, 4.5); ax.set_aspect("equal"); ax.axis("off")
    fig.text(0.08, 0.05, "Draw each wall as a line between two dots. A wall must not leave the exit unreachable. "
             "Tiles only in dead ends.", fontsize=8.5)
    pdf.savefig(fig); plt.close(fig)



# worked example on the layout card; checked below: exit reachable, B and G on dead ends
EXAMPLE_WALLS = [((1, 0), (1, 1)), ((1, 1), (2, 1)), ((2, 1), (2, 2)), ((3, 1), (3, 2)), ((1, 2), (2, 2)), ((1, 2), (1, 3)),
                 ((2, 3), (3, 3)), ((2, 3), (2, 4)), ((3, 3), (3, 2))]
EXAMPLE_TILES = {(1, 1): "B", (2, 3): "G"}


def _open(c, r, dc, dr, walls):
    """True if you can move from cell (c, r) to (c+dc, r+dr) (cells 0..3, grid points 0..4)."""
    if not (0 <= c + dc < N and 0 <= r + dr < N):
        return False
    if dc == 1: seg = ((c + 1, r), (c + 1, r + 1))
    elif dc == -1: seg = ((c, r), (c, r + 1))
    elif dr == 1: seg = ((c, r + 1), (c + 1, r + 1))
    else: seg = ((c, r), (c + 1, r))
    return seg not in walls and (seg[1], seg[0]) not in walls


def check_layout(walls, tiles):
    from collections import deque
    seen, q = {(0, 0)}, deque([(0, 0)])
    while q:
        c, r = q.popleft()
        for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            if _open(c, r, dc, dr, walls) and (c + dc, r + dr) not in seen:
                seen.add((c + dc, r + dr)); q.append((c + dc, r + dr))
    assert (N - 1, N - 1) in seen, "exit not reachable"
    for (c, r), t in tiles.items():
        n = sum(_open(c, r, dc, dr, walls) for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1)))
        assert n == 1, f"tile {t} at {(c, r)} is not a dead end ({n} openings)"


check_layout(EXAMPLE_WALLS, EXAMPLE_TILES)


with PdfPages(PDF) as pdf:
    p_overview(pdf); p_cutting(pdf); p_details(pdf); p_floor(pdf); p_assembly(pdf); p_tiles(pdf); p_cards(pdf)
print(PDF)
