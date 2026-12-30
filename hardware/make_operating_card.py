"""One-page operating card for the PeraBots robot (buttons, LEDs, calibration, start points).

    python hardware/make_operating_card.py   ->  hardware/out/robot_operating_card.pdf
"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, FancyBboxPatch

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)
PDF = os.path.join(OUT, "robot_operating_card.pdf")

INK, MUTE, ACC = "#151515", "#555555", "#c0392b"
LED = {"b": "#2f6fe4", "g": "#1b9a4c", "r": "#d3352b", "w": "#ffffff", "k": "#dddddd"}

fig = plt.figure(figsize=(8.27, 11.69))
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, 210)
ax.set_ylim(297, 0)
ax.axis("off")

y = 12


def title(t, sub=None):
    global y
    ax.text(12, y, t, fontsize=19, weight="bold", color=INK, va="top")
    y += 9
    if sub:
        ax.text(12, y, sub, fontsize=9, color=MUTE, va="top")
        y += 7


def head(t):
    global y
    y += 2.5
    ax.add_patch(FancyBboxPatch((10, y - 1), 190, 6.5, boxstyle="round,pad=0,rounding_size=1.2", fc="#eeeeea", ec="none"))
    ax.text(12, y + 2.3, t, fontsize=10.5, weight="bold", color=INK, va="center")
    y += 8.5


def line(t, indent=0, size=8.6, color=INK, bold=False, gap=4.6):
    global y
    ax.text(14 + indent, y, t, fontsize=size, color=color, va="top", weight="bold" if bold else "normal")
    y += gap


def leds(x, yy, which):
    for i, k in enumerate("bgr"):
        on = k in which
        ax.add_patch(Circle((x + i * 4.2, yy), 1.6, fc=LED[k] if on else "#f4f4f4", ec="#888888", lw=0.5))


def table(rows, cols, widths, led_col=None, size=8.0, rowh=6.0):
    global y
    x0 = 12
    for i, h in enumerate(cols):
        ax.text(x0 + sum(widths[:i]) + 1, y, h, fontsize=size, weight="bold", color=MUTE, va="top")
    y += 4.8
    ax.plot([x0, x0 + sum(widths)], [y - 0.8, y - 0.8], color="#bbbbbb", lw=0.6)
    for r in rows:
        nl = max(str(c).count("\n") + 1 for c in r)
        h = rowh + (nl - 1) * 3.6
        for i, c in enumerate(r):
            xx = x0 + sum(widths[:i]) + 1
            if led_col is not None and i == led_col:
                leds(xx + 2, y + 2.0, c)
            else:
                ax.text(xx, y, c, fontsize=size, color=INK, va="top", weight="bold" if i == 0 else "normal")
        y += h
        ax.plot([x0, x0 + sum(widths)], [y - 1.2, y - 1.2], color="#e2e2e2", lw=0.5)


title("PeraBots robot - operating card", "Buttons: CAL and START.   'arena' build = one section per start.   'esp32dev' = competition.")

head("1  Before every session")
line("Battery charged (8 V or more). Red LED blinking twice a second in the menu = low battery: swap it.")
line("NEVER USB and battery together.  Upload / read log: switch OFF, then USB in.  Run: USB OUT, then switch ON.", color=ACC, bold=True)
line("Gripper: robot off, arm down, jaws open - the tendon must be just taut, not slack.")

head("2  Switch on")
line("Wait about 2 s for the start-up check. You are then in the menu (LEDs = start point, table 4).")
line("Red LED 3 quick blinks every 2 s = sensor / wire fault: do not run - switch off, USB in, read the log.")

head("3  Colour calibration  (once per venue / lighting, about 1 minute)")
line("Hold CAL 1.5 s and release. LEDs show the colour wanted; put the colour sensor (under the robot's middle)")
line("flat on that paper and press CAL once. START skips a colour. 3 quick red blinks = rejected: hold flatter, press CAL again.")
table([("1", "r", "RED strip / END square"), ("2", "bgr", "WHITE paper"), ("3", "r", "BLACK floor  (red LED blinking)"),
       ("4", "b", "BLUE tile"), ("5", "g", "GREEN tile  -> saved, back to the menu")],
      ["Step", "LEDs", "Put the sensor on"], [14, 22, 150], led_col=1)

head("4  Choose the start point  -  short-press CAL:  1 > 2 > 3 > 4 > 5 > 6 > 1")
table([("1", "b", "Section 1 / full run", "On START, square in the corner: back to the SHORT end wall (fastest)\nor back to the long side wall - both work"),
       ("2", "g", "Maze (fresh)", "On the red strip, centred, facing into the maze"),
       ("3", "bg", "Section 3", "On the red strip between maze and Section 3, centred,\nfacing Section 3, arm DOWN"),
       ("4", "gr", "Maze 2nd attempt", "On the red strip like 2 - uses the 1st attempt's walls,\nvisits every cell again in the best order"),
       ("5", "bgr", "MEMORY run", "On START like 1 - starts with the saved Section 1 map and maze\nwalls (same unchanged arena only; competition fw: full run)"),
       ("6", "r", "Bench self-test", "40 cm clear: drives 30 cm, turns left, cycles the gripper\n(not for the competition)")],
      ["#", "LEDs", "Runs", "Robot placement"], [8, 20, 34, 124], led_col=1)

head("5  Run")
line("1. Place the robot.     2. Press START.")
line("3. BLUE LED on = hands off robot and table (gyro re-zero, about 2.5 s).", bold=True)
line("4. Arena build: the section runs, then GREEN LED steady = finished.  Competition: runs on to the END.")
line("5. Switch OFF, USB in, read the log.")

head("6  Section 3 setup")
line("Full run (1, 2, 4, 5): uses the answer the maze just found. Option 3 alone: the last finished maze's answer.")
line("Blue cylinder on the blue square, green cube on the green square, 4 board pieces in their cells, TARGET CELL EMPTY.")
line("Board cells (red END at the top):   2  9  4   (END side)   /   7  5  3   /   6  1  8   (board entry side)", bold=True)

head("7  Competition firmware (esp32dev)")
line("Same buttons, calibration and LEDs.  Start point 1 = Section 1 > maze > Section 3 in one go, no stops.")
line("Restarts (judges say where): 2 or 4 = from the maze strip,  3 = from the maze-to-Section-3 strip (continue to END).")
line("On the robot since 12 Dec morning. Over USB the start-up shows NO 'ARENA BUILD' line = competition firmware.", color=ACC, bold=True)
line("No uploads at the official arena: only battery swap and the CAL colour calibration in the 2 minutes.")

ax.text(105, 290, "PeraBots 2026  -  operating card  -  2026-12-11", fontsize=7, color=MUTE, ha="center")

with PdfPages(PDF) as pdf:
    pdf.savefig(fig)
fig.savefig(os.path.join(OUT, "robot_operating_card.png"), dpi=60)
print(PDF)
