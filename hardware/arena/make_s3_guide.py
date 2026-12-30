"""Build guide for the full-size Section 3 (Nine-Point Board) -> out/section3_build_guide.pdf

    python hardware/arena/make_s3_guide.py

Geometry = tools/build_final_arena.py (the simulator arena, from the final-round rulebook):
floor 2440 x 1220 mm, lines 20 mm, board pitch 400 (along) x 300 (across), END 250 x 250, collection squares 100 x 100.
Local frame used here: x from the END-side wall (0) to the maze side (2440); y from the edge where the robot comes out
of the maze (0) to the far side (1220). Arena frame: x same, y_arena = 2.44 m + y.
Materials: white demy 1000 x 500 mm, black drawing paper 2 x 1.5 ft (609.6 x 457.2 mm), A4 colour sheets.
"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, Rectangle

W, D = 2440.0, 1220.0
LW = 20.0
BCX, BCY = 1030.0, 610.0                 # middle cell centre (arena 1.03, 3.05)
DX, DY = 400.0, 300.0
ENTRY_X, JUNC_X, COLL_OFF = 2210.0, 1970.0, 300.0
END0, END = 6.0, 250.0
XL = [BCX + (1.5 - i) * DX for i in range(4)]            # board lines across (x = const): 1630 1230 830 430
YL = [BCY + (i - 1.5) * DY for i in range(4)]            # board lines along (y = const): 160 460 760 1060
BX0, BX1 = BCX - 1.5 * DX - LW / 2, BCX + 1.5 * DX + LW / 2   # 420 .. 1640
BY0, BY1 = BCY - 1.5 * DY - LW / 2, BCY + 1.5 * DY + LW / 2   # 150 .. 1070
CELL_X = [1430.0, 1030.0, 630.0]                          # near, middle, far row (firmware board.cpp)
CELL_Y = [310.0, 610.0, 910.0]                            # robot's left .. right when it enters
MAGIC = [[6, 1, 8], [7, 5, 3], [2, 9, 4]]
DEMY_W, DEMY_H = 1000.0, 500.0
BLK_L, BLK_W = 609.6, 457.2
BAND_Y0 = BCY - DEMY_W / 2                                # 110: 1 m band centred on the board

LINES = [  # name, x0, x1, y0, y1 (centre-line ends), cut note
    ("E  entry line", ENTRY_X, ENTRY_X, 0.0, BCY + LW / 2, "1 strip + 20 mm piece"),
    ("T  to the board", BX1, ENTRY_X + LW / 2, BCY, BCY, "1 strip cut to 580"),
    ("C  collection line", JUNC_X, JUNC_X, BCY - COLL_OFF - LW / 2, BCY + COLL_OFF + LW / 2, "1 strip + 20 mm piece"),
    ("N  to END", END0 + END, BX0, BCY, BCY, "170 mm piece"),
] + [(f"A{i + 1} board, across", x, x, BY0, BY1, "1 strip + 320 mm piece") for i, x in enumerate(XL)] + \
    [(f"L{i + 1} board, along", BX0, BX1, y, y, "2 strips + 30 mm piece") for i, y in enumerate(YL)]

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)
PDF = os.path.join(OUT, "section3_build_guide.pdf")
A4P, A4L = (8.27, 11.69), (11.69, 8.27)


def page(size, title):
    fig = plt.figure(figsize=size)
    fig.text(0.05, 0.955, title, fontsize=15, weight="bold")
    fig.text(0.05, 0.93, "PeraBots practice arena - Section 3 Nine-Point Board, full size 2440 x 1220 mm, lines 20 mm",
             fontsize=8.5, color="0.35")
    return fig


def text(fig, x, y, lines, size=9.5, dy=0.022):
    for ln in lines:
        fig.text(x, y, ln.strip("*"), fontsize=size, weight="bold" if ln.startswith("**") else "normal")
        y -= dy
    return y


def draw_arena(ax, numbers=True, demy=False):
    ax.add_patch(Rectangle((0, 0), W, D, fc="#f2efe6", ec="k", lw=1.2))
    if demy:
        for k in range(5):
            ax.add_patch(Rectangle((k * DEMY_H, BAND_Y0), DEMY_H, DEMY_W, fc="white", ec="0.5", lw=0.8))
            ax.text(k * DEMY_H + DEMY_H / 2, BAND_Y0 + DEMY_W - 40, f"demy {k + 1}", ha="center", fontsize=7, color="0.4")
        ax.add_patch(Rectangle((ENTRY_X - 250, 0), 500, BAND_Y0, fc="white", ec="0.5", lw=0.8))
        ax.text(ENTRY_X, BAND_Y0 / 2, "demy 6 strip", ha="center", va="center", fontsize=6.5, color="0.4")
    else:
        ax.add_patch(Rectangle((0, BAND_Y0), W, DEMY_W, fc="white", ec="none"))
    for name, x0, x1, y0, y1, _ in LINES:
        if x0 == x1:
            ax.add_patch(Rectangle((x0 - LW / 2, y0), LW, y1 - y0, fc="k"))
        else:
            ax.add_patch(Rectangle((x0, y0 - LW / 2), x1 - x0, LW, fc="k"))
    ax.add_patch(Rectangle((END0, BCY - END / 2), END, END, fc="red"))
    ax.text(END0 + END / 2, BCY, "END", ha="center", va="center", color="w", fontsize=8, weight="bold")
    ax.add_patch(Rectangle((JUNC_X - 50, BCY - COLL_OFF - 50), 100, 100, fc="#1aa64a"))
    ax.add_patch(Rectangle((JUNC_X - 50, BCY + COLL_OFF - 50), 100, 100, fc="#2b50d9"))
    if numbers:
        for r in range(3):
            for c in range(3):
                ax.text(CELL_X[r], CELL_Y[c], str(MAGIC[r][c]), ha="center", va="center", fontsize=11, color="0.55",
                        weight="bold")
    ax.annotate("robot comes out of\nthe maze here", (ENTRY_X, 0), (ENTRY_X - 520, -230), fontsize=7.5,
                arrowprops=dict(arrowstyle="->"))
    ax.set_xlim(-120, W + 120); ax.set_ylim(-320, D + 80); ax.set_aspect("equal"); ax.axis("off")


# ---------------------------------------------------------------- 1 overview
def p1(pdf):
    fig = page(A4P, "1. Overview and materials")
    text(fig, 0.06, 0.89, [
        "**What you build",
        "A white floor band with the black line network: the 3 x 3 board (4 lines across, 4 along), the entry line",
        "from the maze exit, the line to the board, the collection line with a green and a blue 100 mm square,",
        "the short line to the red 250 mm END zone. Same sizes as the competition and the robot's firmware.",
        "",
        "**Materials",
        "  White demy 1000 x 500 mm ............ 6 (+1 spare)   floor band 2.5 x 1 m + a strip under the entry line",
        "  Black drawing paper 2 x 1.5 ft ...... 1 (+1 spare)   lines: 20 mm strips, ~10.5 m in total",
        "  Red A4 ............................... 2 (+2)         END zone 250 x 250 (+ a red start tile, page 6)",
        "  Green A4 / blue A4 ................... 1 / 1          collection squares 100 x 100",
        "  Game pieces: 3 green cubes 50 mm, 3 blue cylinders 50 x 50 mm, 100 g or less each (3D print / wood)",
        "  Glue stick or spray glue, clear tape, double-sided tape, pencil, 3 m tape measure,",
        "  1 m metal ruler, set square, sharp cutter, cutting mat",
        "",
        "**Measuring (used on every page)",
        "  x = along the board, from the END-side edge (0) to the maze side (2440 mm).",
        "  y = across, from the edge where the robot comes out of the maze (0) to the far side (1220 mm).",
        "  All line positions are CENTRE LINES: a 20 mm line runs 10 mm either side of the number.",
        "",
        "**Pages",
        "  2  Full layout, scale 1:12, with every measurement",
        "  3  Floor: where the 6 demy sheets go",
        "  4  Marking list (tick off each mark)",
        "  5  Cutting the 20 mm lines from black paper, and joining them",
        "  6  Gluing order, colour squares, END zone, start tile",
        "  7  Cell numbers and game pieces",
        "",
        "**Most important",
        "  - Lines straight, exactly 20 mm wide, glued completely FLAT (no lifted edges or bubbles).",
        "  - Where two strips meet, OVERLAP 10 mm (black on black) - a hairline gap can look like the line ends.",
        "  - No paper edge, crease or pencil line close beside a black line (the line sensors may read it).",
        "  - Matte paper only: shiny black tape read as WHITE in our line-sensor test.",
    ], size=9.3, dy=0.0235)
    pdf.savefig(fig); plt.close(fig)


# ---------------------------------------------------------------- 2 layout
def p2(pdf):
    fig = page(A4L, "2. Full layout (scale 1:12 on A4 landscape) - centre-line positions in mm")
    ax = fig.add_axes([0.04, 0.06, 0.92, 0.84])
    draw_arena(ax)
    for x in XL:
        ax.text(x, BY1 + 25, f"{x:.0f}", ha="center", fontsize=7, color="tab:blue")
    for y in YL:
        ax.text(BX0 - 20, y, f"{y:.0f}", ha="right", va="center", fontsize=7, color="tab:blue")
    ax.text(ENTRY_X + 25, 60, f"x {ENTRY_X:.0f}", fontsize=7, color="tab:blue")
    ax.text(JUNC_X + 60, BCY - COLL_OFF, f"x {JUNC_X:.0f}\ngreen ({JUNC_X:.0f}, {BCY - COLL_OFF:.0f})", fontsize=6.5,
            va="center", color="tab:blue")
    ax.text(JUNC_X + 60, BCY + COLL_OFF, f"blue ({JUNC_X:.0f}, {BCY + COLL_OFF:.0f})", fontsize=6.5, va="center",
            color="tab:blue")
    ax.text((BX1 + ENTRY_X) / 2, BCY + 30, f"y {BCY:.0f}", ha="center", fontsize=7, color="tab:blue")
    ax.text(END0 + END / 2, BCY - END / 2 - 30, f"END x 6..256\ny {BCY - END / 2:.0f}..{BCY + END / 2:.0f}", ha="center",
            va="top", fontsize=6.5, color="tab:blue")
    for xx, lab in ((0, "0"), (W, "2440")):
        ax.text(xx, -60, lab, ha="center", fontsize=7)
    ax.text(-40, D, "1220", ha="right", va="center", fontsize=7)
    ax.text(-40, 0, "0", ha="right", va="center", fontsize=7)
    ax.text(W / 2, -60, "x (mm) ->", ha="center", fontsize=7)
    ax.text(BX0, BY1 + 70, f"board lines: across at x = {', '.join(f'{x:.0f}' for x in XL)} (from y {BY0:.0f} to {BY1:.0f}); "
            f"along at y = {', '.join(f'{y:.0f}' for y in YL)} (from x {BX0:.0f} to {BX1:.0f}). Grey numbers = cell numbers.",
            fontsize=7)
    pdf.savefig(fig); plt.close(fig)


# ---------------------------------------------------------------- 3 floor
def p3(pdf):
    fig = page(A4L, "3. Floor: 6 white demy sheets")
    ax = fig.add_axes([0.04, 0.27, 0.92, 0.62])
    draw_arena(ax, numbers=False, demy=True)
    ax.annotate("", (0, BAND_Y0), (0, BAND_Y0 + DEMY_W), arrowprops=dict(arrowstyle="<->"))
    ax.text(-30, BCY, f"1000\n(y {BAND_Y0:.0f}..{BAND_Y0 + DEMY_W:.0f})", ha="right", va="center", fontsize=7)
    text(fig, 0.06, 0.24, [
        f"1. Clean the floor. Mark a straight base line at y = {BAND_Y0:.0f} mm along the whole 2.5 m (pencil, on the FLOOR).",
        "2. Lay demy 1-5 side by side, the 1000 mm side ACROSS (y), the 500 mm side along x, edges touching exactly.",
        f"   Demy 1 starts at x = 0 (END side). The band covers y {BAND_Y0:.0f} to {BAND_Y0 + DEMY_W:.0f}: every line with 40 mm spare.",
        "3. Tape the joins on the BACK (flip each pair, tape, flip back) - nothing sticky on top. Tape the band to the floor",
        "   only along its outer long edges.",
        f"4. Demy 6: cut a strip 500 x {BAND_Y0:.0f} mm and lay it under the entry line: x {ENTRY_X - 250:.0f}..{ENTRY_X + 250:.0f}, "
        f"y 0..{BAND_Y0:.0f}.",
        "5. Demy 5 ends at x 2500: trim the last 60 mm (or let it overhang past the edge).",
        "6. Keep every paper edge away from the lines. No sheet joint may run along a line (here they all cross lines).",
    ], size=9, dy=0.028)
    pdf.savefig(fig); plt.close(fig)


# ---------------------------------------------------------------- 4 marking list
def p4(pdf):
    fig = page(A4P, "4. Marking list - pencil dots on the paper, then join with the ruler")
    y = text(fig, 0.06, 0.89, [
        "Mark the two ENDS of each line's centre line, check the length, then rule a faint pencil centre line.",
        "The black strip covers it. Use a set square for every right angle (the board must be square).",
        "",
    ], size=9)
    rows = [("Line", "start (x, y)", "end (x, y)", "length", "")]
    for name, x0, x1, y0, y1, _ in LINES:
        rows.append((name, f"({x0:.0f}, {y0:.0f})", f"({x1:.0f}, {y1:.0f})", f"{max(x1 - x0, y1 - y0):.0f}", "[ ]"))
    rows += [("Green square 100x100", f"centre ({JUNC_X:.0f}, {BCY - COLL_OFF:.0f})", "", "", "[ ]"),
             ("Blue square 100x100", f"centre ({JUNC_X:.0f}, {BCY + COLL_OFF:.0f})", "", "", "[ ]"),
             ("Red END 250x250", f"x {END0:.0f}..{END0 + END:.0f}", f"y {BCY - END / 2:.0f}..{BCY + END / 2:.0f}", "", "[ ]")]
    for i, r in enumerate(rows):
        yy = y - i * 0.027
        for xx, cell in zip((0.06, 0.32, 0.53, 0.74, 0.86), r):
            fig.text(xx, yy, cell, fontsize=9, weight="bold" if i == 0 else "normal", family="monospace" if i else None)
    y = y - len(rows) * 0.027 - 0.02
    text(fig, 0.06, y, [
        "**Checks before gluing",
        "  - Board diagonals: corner (420,150) to (1640,1070) and (420,1070) to (1640,150) must be equal (1528 mm).",
        "  - Across-lines 400 mm apart, along-lines 300 mm apart, all parallel.",
        f"  - Entry line exactly at x {ENTRY_X:.0f}, collection line at x {JUNC_X:.0f}, both square to the y edge.",
    ], size=9)
    pdf.savefig(fig); plt.close(fig)


# ---------------------------------------------------------------- 5 cutting the lines
def p5(pdf):
    fig = page(A4P, "5. Cutting the 20 mm lines (1 black sheet, 22 strips)")
    ax = fig.add_axes([0.1, 0.5, 0.8, 0.38])
    ax.add_patch(Rectangle((0, 0), BLK_L, BLK_W, fill=False, ec="k", lw=1.2))
    use = ["L1", "L1", "L2", "L2", "L3", "L3", "L4", "L4", "A1", "A2", "A3", "A4", "A1+", "A2+", "A3+", "A4+", "E", "T",
           "C", "pieces", "spare", "spare"]
    for k in range(22):
        y0 = BLK_W - (k + 1) * LW
        ax.add_patch(Rectangle((0, y0), BLK_L, LW, fc="0.15" if use[k] != "spare" else "0.6", ec="w", lw=0.6))
        ax.text(BLK_L + 10, y0 + LW / 2, use[k], va="center", fontsize=6.5)
    ax.add_patch(Rectangle((0, 0), BLK_L, BLK_W - 22 * LW, fc="0.85", ec="k", lw=0.4, hatch="//"))
    ax.set_xlim(-10, BLK_L + 80); ax.set_ylim(-10, BLK_W + 10); ax.set_aspect("equal"); ax.axis("off")
    text(fig, 0.06, 0.47, [
        "1. Rule 22 strips 20.0 mm wide along the 609.6 mm side. Cut with the metal ruler ON the strip (keeps it straight).",
        "2. Uses (labels on the right):",
        "   L1-L4 (along, 1220): 2 full strips + a 30 mm piece each      A1-A4 (across, 920): 1 full strip + a 320 mm piece",
        "   A1+..A4+: the strips the 320 pieces come from (their 290 mm leftovers give all the small pieces)",
        "   E (entry, 620) and C (collection, 620): 1 strip + a 20 mm piece      T (to the board, 580): 1 strip cut to 580",
        "   pieces: N (to END, 170) and spares.",
        "",
        "**Joining strips",
        "  OVERLAP 10 mm, black on black, glue the overlap well. Never butt-joint (a hairline gap breaks the line).",
        "  Put joins away from crossings: at least 50 mm from any other line.",
        "  So a 1220 line = 610 + 610 + 30 with two 10 mm overlaps = 1230 -> trim the end to 1220.",
        "",
        "**Gluing a line",
        "  Glue the BACK of the strip completely (glue stick to the edges), lay it on the pencil centre line, press flat",
        "  from the middle outwards with a cloth. Wipe off glue squeezed onto the white paper.",
    ], size=9, dy=0.024)
    pdf.savefig(fig); plt.close(fig)


# ---------------------------------------------------------------- 6 gluing order + squares
def p6(pdf):
    fig = page(A4P, "6. Gluing order, squares, END zone, start tile")
    text(fig, 0.06, 0.89, [
        "**Order",
        "1. Floor band (page 3), taped underneath.",
        "2. Pencil centre lines (page 4). Check the diagonals.",
        "3. The 4 ALONG lines L1-L4 first (long, the board's backbone).",
        "4. The 4 ACROSS lines A1-A4 on top of them (they cross L1-L4: the crossings are black on black).",
        "5. T (to the board), E (entry), C (collection), N (to END). E must meet T, C must cross T, N must meet A4/the board.",
        "6. Green square at the LOWER end of C (y 310), blue square at the UPPER end (y 910), centred on the line end.",
        "7. Red END zone 250 x 250 at the END-side edge, centred on y 610; N runs from its edge to the board.",
        "8. Let everything dry flat (books on top) for an hour before the robot drives on it.",
        "",
        "**Making the squares",
        "  END zone: 2 red A4 side by side, taped on the back, cut 250 x 250 (as in the maze guide, page 6).",
        "  Collection squares: cut 100 x 100 from one green and one blue A4 (one sheet gives several).",
        "  Glue them flat; their edges must be straight - the robot's colour sensor reads them.",
        "",
        "**Start tile (to test Section 3 on its own)",
        "  The robot starts in the 'maze exit cell' just before the entry line: a 250 x 250 red tile with its",
        f"  centre at x {ENTRY_X:.0f}, y -125 (just outside the y = 0 edge), robot on it facing the entry line.",
        "  In the start menu choose start point 3 (blue + green LEDs). It needs maze clues in flash - Claude can",
        "  store test clues for a chosen piece arrangement.",
        "",
        "**After building",
        "  Run the line-sensor check (Claude, with USB): white demy must read light, the black lines dark,",
        "  and the colour calibration (hold CAL 1.5 s): red, white, black, blue, green on THESE papers.",
    ], size=9.3, dy=0.025)
    pdf.savefig(fig); plt.close(fig)


# ---------------------------------------------------------------- 7 cells and pieces
def p7(pdf):
    fig = page(A4L, "7. Cell numbers and game pieces")
    ax = fig.add_axes([0.04, 0.3, 0.6, 0.6])
    draw_arena(ax)
    ax.add_patch(Rectangle((JUNC_X - 25, BCY - COLL_OFF - 25), 50, 50, fc="#7be08a", ec="k"))
    ax.add_patch(Circle((JUNC_X, BCY + COLL_OFF), 25, fc="#7fa0ff", ec="k"))
    ax.set_xlim(300, W + 80)
    text(fig, 0.66, 0.86, [
        "**Cells (centres, mm)",
        "  row near the entry  x 1430:  6 1 8",
        "  middle row          x 1030:  7 5 3",
        "  far row (END side)  x  630:  2 9 4",
        "  columns at y 310 / 610 / 910",
        "",
        "**Pieces (6)",
        "  3 green cubes 50 mm",
        "  3 blue cylinders 50 x 50 mm",
        "  100 g or less each",
        "",
        "  2 at the collection squares:",
        "   green cube on the green square,",
        "   blue cylinder on the blue square.",
        "  4 on the board at the cells the",
        "  maze clues give (Claude can work",
        "  out the cells for a test).",
        "",
        "  Place each piece centred on its",
        "  cell / square, sides square to",
        "  the lines.",
    ], size=9, dy=0.03)
    pdf.savefig(fig); plt.close(fig)


with PdfPages(PDF) as pdf:
    for p in (p1, p2, p3, p4, p5, p6, p7):
        p(pdf)
print(PDF)
