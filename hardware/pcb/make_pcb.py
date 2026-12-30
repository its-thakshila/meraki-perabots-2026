"""Single-sided PCB of the PeraBot main board (v3), placed from design.json.

Pipeline (run in this folder; KP = "%LOCALAPPDATA%/Programs/KiCad/10.0/bin/python.exe"):
    python design_v3.py && python place_v3.py      -> design.json   (layout, nets, connector pin names)
    KP make_pcb.py place                           -> out/perabot_main.kicad_pcb (parts placed, no tracks)
    BR_AFTER=99999 ROUNDS=150 KP router.py         -> tracks on B.Cu + GND fill (keeps the best round)
    KP silk.py                                     -> readable silkscreen labels
    KP export.py                                   -> Gerbers / drill / PDFs / pictures (out/fab, out/view)
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
import pcbnew                                  # noqa: E402

OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)
PCB = os.path.join(OUT, "perabot_main.kicad_pcb")
LIB = None
for v in ("10.0", "9.0"):
    p = os.path.join(os.environ.get("LOCALAPPDATA", ""), f"Programs/KiCad/{v}/share/kicad/footprints")
    if os.path.isdir(p):
        LIB = p
        break

D = json.load(open(os.path.join(HERE, "design.json")))
OX, OY = 100.0, 100.0                          # KiCad sheet offset


def kxy(x, y):
    """Robot frame (x forward, y left; board top view) -> KiCad mm (X right, Y down), front of the robot = top."""
    return OX + (35.0 - y), OY + (28.0 - x)


def V(x, y):
    X, Y = kxy(x, y)
    return pcbnew.VECTOR2I(pcbnew.FromMM(X), pcbnew.FromMM(Y))


def load(lib, name):
    fp = pcbnew.FootprintLoad(os.path.join(LIB, lib + ".pretty"), name)
    assert fp is not None, (lib, name)
    return fp


def place_fit(board, fp, ref, value, pin_xy):
    """Place footprint so that pad '1'..'n' land on pin_xy[0..n-1] (robot mm): try the 4 rotations, and mirrored X."""
    fp.SetReference(ref)
    fp.SetValue(value)
    board.Add(fp)
    target = [kxy(*p) for p in pin_xy]
    best = None
    for rot in (0, 90, 180, 270):
        fp.SetOrientationDegrees(rot)
        fp.SetPosition(pcbnew.VECTOR2I(0, 0))
        pads = {p.GetNumber(): p for p in fp.Pads()}
        p1 = pads["1"].GetPosition()
        # move pad 1 onto target 1
        fp.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(target[0][0]) - p1.x, pcbnew.FromMM(target[0][1]) - p1.y))
        err = 0.0
        for k, t in enumerate(target):
            q = pads[str(k + 1)].GetPosition()
            err += abs(pcbnew.ToMM(q.x) - t[0]) + abs(pcbnew.ToMM(q.y) - t[1])
        if best is None or err < best[0]:
            best = (err, rot, fp.GetPosition())
    fp.SetOrientationDegrees(best[1])
    fp.SetPosition(best[2])
    assert best[0] < 0.05, (ref, best[0])
    return fp


def netcode(board, name, cache={}):
    if name not in cache:
        ni = pcbnew.NETINFO_ITEM(board, name)
        board.Add(ni)
        cache[name] = ni
    return cache[name]


def place():
    board = pcbnew.BOARD()
    ds = board.GetDesignSettings()
    ds.SetCopperLayerCount(2)
    # outline 70 x 50 (robot x -22..28, y -35..35)
    bx0, bx1, by0, by1 = D.get("board", (-22, 28, -35, 35))
    pts = [(bx1, by1), (bx1, by0), (bx0, by0), (bx0, by1)]
    for a, b in zip(pts, pts[1:] + pts[:1]):
        seg = pcbnew.PCB_SHAPE(board)
        seg.SetShape(pcbnew.SHAPE_T_SEGMENT)
        seg.SetStart(V(*a))
        seg.SetEnd(V(*b))
        seg.SetLayer(pcbnew.Edge_Cuts)
        seg.SetWidth(pcbnew.FromMM(0.1))
        board.Add(seg)
    for k, (x, y) in enumerate(D["holes"]):
        fp = load("MountingHole", "MountingHole_3.2mm_M3")
        fp.SetReference(f"H{k + 1}")
        board.Add(fp)
        fp.SetPosition(V(x, y))
    for comp in D["components"]:
        fp = load(comp["lib"], comp["fp"])
        place_fit(board, fp, comp["ref"], comp["value"], comp["pins"])
        pads = {p.GetNumber(): p for p in fp.Pads()}
        if comp["fp"].startswith("SolderWire") and os.environ.get("WIRE_PAD"):   # e.g. WIRE_PAD=2.0 (2.54 pitch pads 0.54 apart)
            for p in pads.values():
                p.SetSize(pcbnew.VECTOR2I(pcbnew.FromMM(float(os.environ["WIRE_PAD"])), pcbnew.FromMM(float(os.environ["WIRE_PAD"]))))
                p.SetDrillSize(pcbnew.VECTOR2I(pcbnew.FromMM(1.0), pcbnew.FromMM(1.0)))
        if comp["fp"].startswith(("PinHeader", "PinSocket")):   # 1.6 mm pads: 0.94 mm between pins = 0.3 track + 2 x 0.32 gap
            hp = float(os.environ.get("HDR_PAD", "1.6"))
            for p in pads.values():
                p.SetSize(pcbnew.VECTOR2I(pcbnew.FromMM(hp), pcbnew.FromMM(hp)))
        if os.environ.get("RES_PAD") and comp["fp"].startswith("R_Axial"):   # small round pads: tracks pass both ways
            for p in pads.values():
                p.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
                p.SetSize(pcbnew.VECTOR2I(pcbnew.FromMM(float(os.environ["RES_PAD"])), pcbnew.FromMM(float(os.environ["RES_PAD"]))))
        elif os.environ.get("OVAL") and comp["fp"].startswith(("PinHeader", "PinSocket", "R_Axial")):
            # oval pads, narrow (1.3 mm) along the pin row so a 0.4 mm track passes between two pins with 0.42 mm gaps
            for p in pads.values():
                p.SetShape(pcbnew.PAD_SHAPE_OVAL)
                p.SetSize(pcbnew.VECTOR2I(pcbnew.FromMM(2.0), pcbnew.FromMM(1.3)))
        for k, n in enumerate(comp["nets"]):
            if n:
                pads[str(k + 1)].SetNet(netcode(board, n))
        # silkscreen: the printed pin names next to the pads
        fp.Reference().SetVisible(comp.get("show_ref", True))
        fp.Value().SetVisible(False)
    for t in D["labels"]:
        tx = pcbnew.PCB_TEXT(board)
        tx.SetText(t["text"])
        tx.SetPosition(V(t["x"], t["y"]))
        tx.SetLayer(pcbnew.F_SilkS)
        tx.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(t.get("h", 0.9)), pcbnew.FromMM(t.get("h", 0.9))))
        tx.SetTextThickness(pcbnew.FromMM(0.15))
        tx.SetTextAngleDegrees(t.get("rot", 0))
        board.Add(tx)
    # net classes: power nets wide
    ds.m_NetSettings  # noqa (exists)
    pcbnew.SaveBoard(PCB, board)
    print("placed", len(D["components"]), "components")


if __name__ == "__main__":
    place()
