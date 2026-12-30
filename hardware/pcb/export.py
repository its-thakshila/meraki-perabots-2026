"""Shop files, checks and pictures for the v3 board (after router.py and silk.py). Normal python (calls kicad-cli):
    python export.py -> out/shop/ (the 2 PDFs the local shop prints from), out/perabot_main_gerbers.zip, out/fab/*,
                        out/drc.rpt, out/view/pcb_*.jpg
"""
import glob
import os
import shutil
import subprocess
import zipfile

from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
PCB = os.path.join(OUT, "perabot_main.kicad_pcb")
BIN = os.path.join(os.environ["LOCALAPPDATA"], "Programs/KiCad/10.0/bin")
CLI, KP = os.path.join(BIN, "kicad-cli.exe"), os.path.join(BIN, "python.exe")
run = lambda *a: subprocess.run([CLI, *a], capture_output=True, text=True)

# ---- shop files
fab = os.path.join(OUT, "fab")
shutil.rmtree(fab, ignore_errors=True)
os.makedirs(fab)
run("pcb", "export", "gerbers", "--layers", "B.Cu,B.Mask,F.SilkS,Edge.Cuts", "--subtract-soldermask", "--no-x2", "-o", fab + os.sep, PCB)
run("pcb", "export", "drill", "--format", "excellon", "--excellon-separate-th", "--generate-map", "--map-format", "pdf", "-o", fab + os.sep, PCB)
run("pcb", "export", "pdf", "--layers", "F.SilkS,Edge.Cuts", "--black-and-white", "-o", os.path.join(fab, "component_side_1to1.pdf"), PCB)
subprocess.run([KP, os.path.join(HERE, "shop_pdfs.py")], check=True, capture_output=True)   # out/shop/*.pdf


def crop_to_board(path, margin_mm=3.0):
    """Shrink the A4 page to the board outline + a small white margin (no scaling: the print stays 1:1)."""
    import fitz
    import numpy as np
    d = fitz.open(path)
    pg = d[0]
    pix = pg.get_pixmap(dpi=600, colorspace=fitz.csGRAY)
    a = np.frombuffer(pix.samples, dtype=np.uint8).reshape(pix.h, pix.w)
    ys, xs = np.where(a < 128)                       # the board outline is the outermost black
    k, m = 72.0 / 600, margin_mm / 25.4 * 72
    x0, x1, y0, y1 = xs.min() * k - m, (xs.max() + 1) * k + m, ys.min() * k - m, (ys.max() + 1) * k + m
    H = pg.mediabox.height                           # page coords (y down) -> PDF coords (y up)
    pg.set_mediabox(fitz.Rect(x0, H - y1, x1, H - y0))
    d.save(path + ".tmp", garbage=3, deflate=True)
    d.close()
    os.replace(path + ".tmp", path)


for _f in glob.glob(os.path.join(OUT, "shop", "*.pdf")):
    crop_to_board(_f)
with zipfile.ZipFile(os.path.join(OUT, "perabot_main_gerbers.zip"), "w", zipfile.ZIP_DEFLATED) as z:
    for f in glob.glob(os.path.join(fab, "*")):
        if not f.endswith("_1to1.pdf"):
            z.write(f, os.path.basename(f))
r = run("pcb", "drc", "--severity-error", "--format", "report", "-o", os.path.join(OUT, "drc.rpt"), PCB)
print([l for l in r.stdout.splitlines() if "Found" in l])

# ---- pictures: single-sided copies (pads on the bottom copper only), bare and with parts
code = r"""
import pcbnew, sys
b = pcbnew.LoadBoard(sys.argv[1])
ls = pcbnew.LSET(); ls.AddLayer(pcbnew.B_Cu); ls.AddLayer(pcbnew.B_Mask)
fps = list(b.GetFootprints())
for fp in fps:
    for p in fp.Pads():
        if p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH:
            p.SetLayerSet(ls)
    if sys.argv[3] == "bare":
        fp.Models().clear()
pcbnew.SaveBoard(sys.argv[2], b)
"""
view = os.path.join(OUT, "view")
os.makedirs(view, exist_ok=True)
for f in glob.glob(os.path.join(view, "pcb_*")):
    os.remove(f)
tmp = {}
for kind in ("bare", "full"):
    tmp[kind] = os.path.join(OUT, f"_render_{kind}.kicad_pcb")
    subprocess.run([KP, "-c", code, PCB, tmp[kind], kind], capture_output=True)
shots = [("pcb_bare_top", "bare", "top", None), ("pcb_bare_bottom", "bare", "bottom", None),
         ("pcb_parts_top", "full", "top", None), ("pcb_parts_iso", "full", "top", "-40,0,-30"), ("pcb_parts_bottom", "full", "bottom", None)]
for name, kind, side, rot in shots:
    png = os.path.join(OUT, f"_{name}.png")
    a = ["pcb", "render", "-o", png, "--side", side, "--quality", "high", "--background", "opaque", "-w", "1800", "-h", "1500"]
    if rot:
        a += ["--rotate", rot, "--perspective", "--zoom", "0.9"]
    run(*a, tmp[kind])
    im = Image.open(png).convert("RGB")
    im.thumbnail((1400, 1400))
    im.save(os.path.join(view, name + ".jpg"), quality=86)
    os.remove(png)
for f in tmp.values():
    for ext in ("", ".kicad_pro", ".kicad_prl"):
        g = f if not ext else f[:-len(".kicad_pcb")] + ext
        if os.path.exists(g):
            os.remove(g)
print("pictures:", sorted(os.path.basename(f) for f in glob.glob(os.path.join(view, "*.jpg"))))
