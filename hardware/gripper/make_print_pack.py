"""Build the print-shop package for the gripper: print_pack/ + PeraBot_gripper_RevD_print.zip.

Run after make_outputs.py:   .venv/Scripts/python make_print_pack.py
"""
import os
import shutil
import textwrap
import zipfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

import gripper_model as g

HERE = os.path.dirname(os.path.abspath(__file__))
PACK = os.path.join(HERE, "print_pack")
REV = "Rev D 2026-12-09"

PARTS = [  # file, part, qty, orientation, notes
    ("P1_carriage", "Carriage (with IR sensor shelf and paddle stop)", 1,
     "On its side: the LEFT arm's flat outer face (+y) on the bed. The sensor shelf then grows upward like a wall.",
     "Supports only under the round hinge tube. Most important part: 5 walls if possible."),
    ("P2_jaw_left", "Jaw, left", 1, "Flat, the side WITHOUT the small post on the bed.", "No supports."),
    ("P3_jaw_right", "Jaw, right (mirror of P2)", 1, "Flat, the side WITHOUT the small post on the bed.", "No supports."),
    ("P4_hinge_bracket_left", "Hinge bracket, left", 1,
     "Lying on its flat 4 mm upright plate, so the hinge hole is vertical (stays round).", "Supports under the flange and ledge."),
    ("P4_hinge_bracket_right", "Hinge bracket, right (mirror)", 1,
     "Lying on its flat 4 mm upright plate, so the hinge hole is vertical (stays round).", "Supports under the flange and ledge."),
    ("P5_servo_cradle", "Servo cradle", 1, "On its base plate.", "No supports."),
    ("P6_backstop_paddle", "Back-stop paddle", 1, "Face down (the large flat face on the bed).", "Supports under the axle boss."),
    ("P7_spool", "Spool (fits the MG90S round horn)", 1, "Disc down.", "No supports."),
    ("P8_band_hook", "Band hook post", 1, "On its base.", "No supports."),
]
SETTINGS = [
    ("Material", "PETG (any colour). Not PLA: the jaws and hinge take a steady load."),
    ("Layer height", "0.2 mm"),
    ("Walls / perimeters", "4 (5 for P1 if possible)"),
    ("Top / bottom layers", "5 / 5"),
    ("Infill", "40 % gyroid"),
    ("Holes", "Print holes as modelled: 2.5 mm holes are for M3 screws to cut their own thread, 3.3-3.4 mm holes are clearance. Do not drill out."),
    ("Scale / units", "100 %, files are in millimetres"),
    ("Brim", "Recommended for P1 and the two P4 brackets (tall, narrow on the bed)"),
]


def sheet(pdf_path):
    with PdfPages(pdf_path) as pdf:
        fig = plt.figure(figsize=(8.27, 11.69))
        fig.text(0.07, 0.95, "PeraBot gripper - 3D print order", fontsize=17, weight="bold")
        fig.text(0.07, 0.925, f"{REV}.  9 parts, about 45 g of PETG in total.  Files: STL (print) and STEP (CAD).", fontsize=10)
        y = 0.89
        fig.text(0.07, y, "Print settings", fontsize=12.5, weight="bold"); y -= 0.025
        for k, v in SETTINGS:
            lines = textwrap.wrap(v, 80)
            fig.text(0.07, y, k, fontsize=9.5, weight="bold")
            for ln in lines:
                fig.text(0.30, y, ln, fontsize=9.5)
                y -= 0.017
            y -= 0.004
        y -= 0.01
        fig.text(0.07, y, "Parts", fontsize=12.5, weight="bold"); y -= 0.025
        for f, name, q, orient, note in PARTS:
            fig.text(0.07, y, f"{f}.stl", fontsize=9.5, weight="bold", family="monospace")
            fig.text(0.62, y, f"qty {q}", fontsize=9.5, weight="bold")
            y -= 0.018
            fig.text(0.09, y, name, fontsize=9.5); y -= 0.016
            for ln in textwrap.wrap("Orientation: " + orient, 105):
                fig.text(0.09, y, ln, fontsize=8.8); y -= 0.0145
            fig.text(0.09, y, note, fontsize=8.8, color="0.3"); y -= 0.019
        fig.text(0.07, y - 0.01, "P2 / P3 and the two P4 brackets are mirror pairs: print each file once (do not mirror in the slicer).\n"
                 "Please keep the parts' sizes exact; the screw holes and the 50 mm jaw opening depend on it.", fontsize=9)
        pdf.savefig(fig); plt.close(fig)


def main():
    if os.path.isdir(PACK):
        shutil.rmtree(PACK)
    for d in ("stl", "step", "drawings"):
        os.makedirs(os.path.join(PACK, d))
    for f, *_ in PARTS:
        shutil.copy(os.path.join(HERE, "stl", f + ".stl"), os.path.join(PACK, "stl", f + ".stl"))
        shutil.copy(os.path.join(HERE, "step", f + ".step"), os.path.join(PACK, "step", f + ".step"))
    for dname in sorted(os.listdir(os.path.join(HERE, "drawings"))):
        if dname.endswith(".pdf") and dname[:3] in ("D03", "D04", "D05", "D06"):
            shutil.copy(os.path.join(HERE, "drawings", dname), os.path.join(PACK, "drawings", dname))
    sheet(os.path.join(PACK, "PRINT_ORDER.pdf"))
    with open(os.path.join(PACK, "README.txt"), "w", encoding="utf-8") as fh:
        fh.write(f"PeraBot gripper, {REV}\n\nPrint the 9 STL files in stl/ once each (PETG, 0.2 mm, 4 walls, 40 % gyroid).\n"
                 "Orientation and notes for every part: PRINT_ORDER.pdf.\nstep/ = the same parts for CAD; drawings/ = dimensioned part drawings.\n")
    zp = os.path.join(HERE, "PeraBot_gripper_RevD_print.zip")
    with zipfile.ZipFile(zp, "w", zipfile.ZIP_DEFLATED) as z:
        for root, _, files in os.walk(PACK):
            for fn in files:
                full = os.path.join(root, fn)
                z.write(full, os.path.join("PeraBot_gripper_RevD", os.path.relpath(full, PACK)))
    print(zp, os.path.getsize(zp) // 1024, "kB")


if __name__ == "__main__":
    main()
