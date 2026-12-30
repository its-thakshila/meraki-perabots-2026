"""Cut length of every lead that leaves the main board (v3 PCB), measured along its real route in the 3-D model.

Route = a list of waypoints (robot frame, mm); each leg is counted as |dx| + |dy| + |dz| (wires run along
edges and round parts, not diagonally). Then: + SLACK for bends and a little give, + END per soldered end
(stripped and tinned). Rounded UP to the next whole cm. Targets are the PCB connectors / wire pads, read from
hardware/pcb/design.json, named as printed on the board ("SONAR F" connector, pin "ECHO").
(The perfboard version is wire_lengths_v2_perfboard.py.)

    python wire_lengths.py        (prints the table; make_assembly_guide.py imports it)
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "chassis"))
import make_decks as md            # noqa: E402

PCBD = json.load(open(os.path.join(os.path.dirname(HERE), "pcb", "design.json"), encoding="utf-8"))
COMP = {c["ref"]: c for c in PCBD["components"]}

SLACK = 20.0            # mm: bends + give, every lead
END = 5.0               # mm per soldered end (strip + tin)
DECK_B0 = 43.5
DECK_B1 = DECK_B0 + md.DECK_T
DECK_T0 = DECK_B1 + md.GAP
DECK_T1 = DECK_T0 + md.PLATE_T
MB_TOP = DECK_B1 + 10 + 1.6
Z_SOCK = MB_TOP + 8.5 + 6        # top of a Dupont socket on a header pin (wire leaves here)
Z_PAD = MB_TOP + 1.0             # a wire soldered into a PCB wire pad (enters from the top)
Z_GAP = DECK_B1 + 4              # running across the bottom deck, under the main board
BOARD_FRONT = 38.0               # PCB x -22..38, y -35..35


def where(target):
    """(connector ref, pin name) -> (x, y, printed label)."""
    ref, name = target
    c = COMP[ref]
    k = 0 if name is None else c["pinnames"].index(name)
    x, y = c["pins"][k]
    lab = c.get("label") or c["value"]
    return x, y, (f"{lab} · {name}" if name and len(c["pins"]) > 1 else lab)


def path_len(pts):
    return sum(abs(b[0] - a[0]) + abs(b[1] - a[1]) + abs(b[2] - a[2]) for a, b in zip(pts, pts[1:]))


LEADS = []      # dict(step, device, wire, colour, ends, hole (label), mm, cm, pts, xy, conn)


def lead(step, device, wire, colour, route, target, z_end=None, ends=("socket", "socket"), extra=0.0):
    x, y, lab = where(target)
    pad = COMP[target[0]]["fp"].startswith("SolderWire")
    if z_end is None:
        z_end = Z_PAD if pad else Z_SOCK
    if pad:
        ends = (ends[0], "solder")
    pts = list(route) + [(x, y, route[-1][2]), (x, y, z_end)]
    L = path_len(pts) + SLACK + END * sum(e in ("solder", "splice") for e in ends) + extra
    LEADS.append(dict(step=step, device=device, wire=wire, colour=colour, ends=ends, hole=lab,
                      mm=L, cm=math.ceil(L / 10.0), pts=pts, xy=(x, y), conn=target[0]))


def lead_route(step, device, wire, colour, pts, to_label, ends=("solder", "solder"), extra=0.0):
    """A lead that doesn't end on the main board."""
    L = path_len(pts) + SLACK + END * sum(e in ("solder", "splice") for e in ends) + extra
    LEADS.append(dict(step=step, device=device, wire=wire, colour=colour, ends=ends, hole=to_label, mm=L,
                      cm=math.ceil(L / 10.0), pts=list(pts), xy=None, conn=None))


def out_front(p, y=None):
    """From a point under the board, out past its front edge, then up to socket height."""
    y = p[1] if y is None else y
    return [p, (BOARD_FRONT + 1.5, y, p[2]), (BOARD_FRONT + 1.5, y, Z_SOCK)]


# ---------------------------------------------------------------- motors: tabs -> wire pads beside the TB6612
for sy, side, pads in ((1, "left", (("A01", "orange", "W_A01"), ("A02", "brown", "W_A02"))),
                       (-1, "right", (("B02", "brown", "W_B02"), ("B01", "orange", "W_B01")))):
    for lab, col, ref in pads:
        lead("motors", f"Motor {side}", f"{lab} tab", col,
             [(-59, sy * 31.85, 32.25), (-60, sy * 31.85, Z_GAP)], (ref, None), ends=("solder", "solder"))

# ---------------------------------------------------------------- encoders: plugs under the board's front part
for sy, side in ((1, "L"), (-1, "R")):
    rt = out_front((32.0, sy * 15.5, 47.0))
    for w, col, pn in (("VCC", "orange", "3V3"), ("GND", "black", "GND"), ("D0", "brown", "OUT")):
        lead("encoders", f"Encoder {side}", w, col, rt, (f"J_ENC{side}", pn))

# ---------------------------------------------------------------- line array: up the centre pass-through, in front of the board
LA_PLUG = (59.0, 0.0, 12.1 + 2.5 + 14)
rt = [LA_PLUG, (BOARD_FRONT + 2.0, 0.0, LA_PLUG[2]), (BOARD_FRONT + 2.0, 0.0, Z_SOCK)]
for w, col, pn in [("+5V", "orange", "5V"), ("GND", "black", "GND")] + [(f"D{k}", "brown", str(k)) for k in range(1, 7)]:
    lead("line", "Line array", w, col, rt, ("J_LINE", pn), extra=20)

# ---------------------------------------------------------------- colour sensor: straight up, under the board, out at its front edge
TCS = (-6.0, 0.0, 28.0)
rt = [TCS, (-7.5, 0.0, Z_GAP)] + out_front((-7.5, 0.0, Z_GAP))[1:]
for w, col, pn in (("VIN", "orange", "3V3"), ("GND", "black", "GND"), ("SCL", "green", "SCL"), ("SDA", "green", "SDA")):
    lead("colour", "Colour sensor", w, col, rt, ("J_COLOUR", pn))

# ---------------------------------------------------------------- ToF: soldered at the sensor, up the 5 mm hole beside the board
for sy, side in ((1, "L"), (-1, "R")):
    pad = md.tof_pt(sy, 0.0, 2.0) + (33.0,)
    wh = md.tof_pt(sy, -3.0, -6.0)
    rt = [pad, (wh[0], wh[1], 33.0), (wh[0], wh[1], Z_SOCK)]
    ws = [("VIN", "orange", "3V3"), ("GND", "black", "GND"), ("SCL", "green", "SCL"), ("SDA", "green", "SDA")]
    if sy < 0:
        ws.append(("XSHUT", "brown", "XSHUT"))
    for w, col, pn in ws:
        lead("tof", f"ToF {side}", w, col, rt, (f"J_ToF{side}", pn), ends=("solder", "socket"))

# ---------------------------------------------------------------- sonars
SON = {"front": (md.SONAR_FX - 1.6 - 8, 0.0, DECK_B1 + 27), "rear": (-58 + 1.6 + 8, 0.0, DECK_B1 + 27),
       "left": (52.5, 37 - 1.6 - 3.5, DECK_B1 + 26), "right": (52.5, -(37 - 1.6 - 3.5), DECK_B1 + 26)}
REF = {"front": "J_SONARF", "rear": "J_SONARR", "left": "J_SONARL", "right": "J_SONARRt"}
for nm, p0 in SON.items():
    side = nm in ("left", "right")
    for w, col, pn in (("VCC", "orange", "5V"), ("GND", "black", "GND"), ("TRIG", "brown", "TRIG"), ("ECHO", "brown", "ECHO")):
        lead("sonars", f"Sonar {nm}", w, col, [p0], (REF[nm], pn), ends=("solder", "socket") if side else ("socket", "socket"))

# ---------------------------------------------------------------- bucks: outputs to their PCB pads
LM_OUT = (-33.0, -27.5, DECK_B1 + 7 + 1.6)
lead("power", "LM2596", "OUT+", "blue", [LM_OUT, (LM_OUT[0], LM_OUT[1], Z_GAP)], ("W_5V5", None), ends=("solder", "solder"))
lead("power", "LM2596", "OUT-", "green", [LM_OUT, (LM_OUT[0], LM_OUT[1], Z_GAP)], ("W_GNDS", None), ends=("solder", "solder"))
MP_OUT = (-30.0, 28.5, DECK_B1 + 3)
lead("power", "MP1584", "OUT+", "blue", [MP_OUT, (MP_OUT[0], MP_OUT[1], Z_GAP)], ("W_5VA", None), ends=("solder", "solder"))
lead("power", "MP1584", "OUT-", "green", [MP_OUT, (MP_OUT[0], MP_OUT[1], Z_GAP)], ("W_GND1", None), ends=("solder", "solder"))

# ---------------------------------------------------------------- switch -> VBAT pad, battery - -> GND pad (both beside the TB6612)
(swx, swy), _, _ = md.SWITCH
SW = (swx, swy, DECK_T0 - 18)
lead("top", "Rocker switch", "out terminal -> SWITCH pad", "blue", [SW, (swx, swy, Z_GAP)], ("W_VBAT", None), ends=("solder", "solder"))
BAT_NEG = (md.BATTERY[0], (md.BATTERY[2] + md.BATTERY[3]) / 2, DECK_T1 + 2)
lead("top", "Battery holder", "minus -> BAT - pad", "green",
     [BAT_NEG, (-50.0, 0.0, BAT_NEG[2]), (-50.0, 0.0, Z_GAP)], ("W_GNDP", None), ends=("solder", "solder"))

# ---------------------------------------------------------------- IMU: down its 6 mm hole onto the board
x0, x1, y0, y1 = md.IMU
IMU_P = ((x0 + x1) / 2, y1 - 1.3, DECK_T1 + 4 + 2.5 + 14)
IH = ((x0 + x1) / 2, y1 + 4.5)
rt = [IMU_P, (IH[0], IH[1], IMU_P[2]), (IH[0], IH[1], Z_SOCK)]
for w, col, pn in (("VCC", "orange", "3V3"), ("GND", "black", "GND"), ("SCL", "green", "SCL"), ("SDA", "green", "SDA")):
    lead("topparts", "IMU", w + (" (Y-lead: 2nd branch to the gripper IR sensor)" if pn in ("3V3", "GND") else ""), col, rt,
         ("J_IMU", pn))

# battery + -> fuse holder -> down the 7 mm power hole -> switch (all on / under the top deck)
fx0, fx1, fy0, fy1 = md.FUSE
BAT_POS = (md.BATTERY[0], (md.BATTERY[2] + md.BATTERY[3]) / 2, DECK_T1 + 2)
lead_route("top", "Battery holder", "plus -> fuse holder (rear end)", "blue",
           [BAT_POS, (fx0, (fy0 + fy1) / 2, DECK_T1 + 2)], "fuse holder")
lead_route("top", "Fuse holder", "front end -> switch (down the 7 mm hole)", "blue",
           [(fx1, (fy0 + fy1) / 2, DECK_T1 + 2), (-50.0, 0.0, DECK_T1 + 2), (-50.0, 0.0, SW[2]), (swx, swy, SW[2])], "switch")

# buck INPUTS: IN+ on the switch's output terminal, IN- in the battery-minus star joint under the 7 mm hole
STAR = (-50.0, 0.0, DECK_T0 - 14)
LM_IN = (-33.0, 12.0, DECK_B1 + 7 + 1.6)
MP_IN = (-47.0, 28.5, DECK_B1 + 3)
lead_route("buckin", "LM2596", "IN+ -> switch output terminal", "blue", [LM_IN, (LM_IN[0], LM_IN[1], SW[2]), SW], "switch out")
lead_route("buckin", "LM2596", "IN- -> battery-minus star joint", "green", [LM_IN, (LM_IN[0], LM_IN[1], STAR[2]), STAR], "star joint")
lead_route("buckin", "MP1584", "IN+ -> switch output terminal", "blue", [MP_IN, (MP_IN[0], MP_IN[1], SW[2]), SW], "switch out")
lead_route("buckin", "MP1584", "IN- -> battery-minus star joint", "green", [MP_IN, (MP_IN[0], MP_IN[1], STAR[2]), STAR], "star joint")

# button / LED board: its 7 wires (soldered to it), over the top deck's left edge, down onto the BUTTONS connector
bx0, bx1, by0, by1 = md.BTN
BTN_P = ((bx0 + bx1) / 2, (by0 + by1) / 2, DECK_T1 + 1.5)
for lab, col in (("3V3", "orange"), ("GND", "black"), ("START", "brown"), ("CAL", "brown"), ("BLUE", "brown"),
                 ("GREEN", "brown"), ("RED-K", "brown")):
    # START goes to BACK SIG (GPIO12) since 2026-12-07: the BUTTONS START pin (GPIO15) takes the gripper IR sensor
    lead("buttons", "Button board", lab, col, [BTN_P, (BTN_P[0], 60.0, BTN_P[2]), (BTN_P[0], 60.0, Z_SOCK)],
         ("J_BACK", "SIG") if lab == "START" else ("J_BTN", lab), ends=("solder", "socket"))


def table():
    return LEADS


if __name__ == "__main__":
    tot = {}
    for L in LEADS:
        print(f"{L['step']:9s} {L['device']:15s} {L['wire']:24s} {L['colour']:7s} -> {L['hole']:22s} {L['cm']:3d} cm ({'+'.join(L['ends'])})")
        if "solder" in L["ends"]:
            tot[L["colour"]] = tot.get(L["colour"], 0) + L["cm"]
    print("wire for the soldered leads, by colour (cm):", tot)
