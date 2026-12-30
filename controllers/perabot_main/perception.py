"""Turning raw sensor values into facts: floor colour, line position, wall checks."""

from motion import LINE_POS

# Colour thresholds on TCS34725 raw counts. The calibrate button would re-measure
# white and black on the competition floor; ratios are lighting-independent.
DARK_CLEAR = 4000        # clear channel below this (and no dominant colour) = black floor (black ~1400, white ~8800)
RATIO_DOMINANT = 0.55    # one channel above this share of clear = that colour


def classify_color(raw):
    r, g, b, c = raw
    if c <= 0:
        return "BLACK"
    rr, gg, bb = r / c, g / c, b / c
    top = max(rr, gg, bb)
    if c > 600 and top > RATIO_DOMINANT:
        return "RED" if top == rr else "GREEN" if top == gg else "BLUE"
    if c < DARK_CLEAR:
        return "BLACK"
    return "WHITE"


def line_offset(bits):
    """Lateral offset of the line under the array (m, + = line to the robot's left)."""
    on = [p for p, b in zip(LINE_POS, bits) if b]
    if not on:
        return None
    return sum(on) / len(on)


def is_crossing(bits):
    return sum(bits) >= 4
