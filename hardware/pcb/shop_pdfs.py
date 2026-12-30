"""The two print files the local PCB shop asked for (black on white, 1:1, A4):

    out/shop/1_copper_paths.pdf        bottom copper (tracks + solid pads with a small drill dot) + board outline, NOT mirrored
    out/shop/2_silk_mirrored.pdf       top printing (labels) + every pad with its hole + the 4 screw holes (outline
                                       only) + board outline, MIRRORED

    KP shop_pdfs.py      (KP = KiCad's python)   reads out/perabot_main.kicad_pcb, does not change it
"""
import os
import shutil
import subprocess
import tempfile

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
PCB = os.path.join(HERE, "out", "perabot_main.kicad_pcb")
OUT = os.path.join(HERE, "out", "shop")
CLI = os.path.join(os.path.dirname(pcbnew.__file__), "..", "..", "bin", "kicad-cli.exe")
if not os.path.exists(CLI):
    CLI = shutil.which("kicad-cli") or os.path.join(os.environ["LOCALAPPDATA"], "Programs", "KiCad", "10.0", "bin", "kicad-cli.exe")

os.makedirs(OUT, exist_ok=True)
for f in os.listdir(OUT):
    os.remove(os.path.join(OUT, f))
tmp = tempfile.mkdtemp()
tpcb = os.path.join(tmp, "shop.kicad_pcb")

# a copy of the board for printing (the real board file is not changed)
b = pcbnew.LoadBoard(PCB)
fps = list(b.GetFootprints())
holes, hfps = [], []
for fp in fps:
    if fp.GetReference().startswith("H"):
        hfps.append(fp)
        for p in fp.Pads():
            holes.append((p.GetPosition(), pcbnew.ToMM(p.GetDrillSize().x) / 2))


def circle(pos, r_mm, width_mm, layer):
    c = pcbnew.PCB_SHAPE(b)
    c.SetShape(pcbnew.SHAPE_T_CIRCLE)
    c.SetLayer(layer)
    c.SetCenter(pos)
    c.SetEnd(pcbnew.VECTOR2I(pos.x + pcbnew.FromMM(r_mm), pos.y))
    c.SetWidth(pcbnew.FromMM(width_mm))
    c.SetFilled(False)
    b.Add(c)


# screw holes: the footprint would print as a solid black disc (= copper on a toner print), so it is replaced by
# its cutting circle only (Edge.Cuts, thin line, on both prints): no pad, no ring
for pos, r in holes:
    circle(pos, r, 0.1, pcbnew.Edge_Cuts)
for fp in hfps:
    b.Remove(fp)
pcbnew.SaveBoard(tpcb, b)


def pdf(layers, name, mirror, drill, board):
    # drill 1 = solid pads with a small centre dot (the shop drills through solid copper: the ring survives);
    # drill 2 = the real hole size shown white
    a = [CLI, "pcb", "export", "pdf", "--mode-single", "--layers", layers, "--black-and-white",
         "--drill-shape-opt", str(drill), "--exclude-value", "-o", os.path.join(OUT, name)]
    if mirror:
        a.append("--mirror")
    r = subprocess.run(a + [board], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


pdf("B.Cu,Edge.Cuts", "1_copper_paths.pdf", mirror=False, drill=1, board=tpcb)
pdf("F.SilkS,F.Cu,Edge.Cuts", "2_silk_mirrored.pdf", mirror=True, drill=2, board=tpcb)
shutil.rmtree(tmp, ignore_errors=True)
print("written:", sorted(os.listdir(OUT)))
