"""All acrylic parts on ONE 2 mm sheet, 12 x 12 inch (304.8 x 304.8 mm), packed into the bottom of the
sheet so the top stays one big offcut for later work.

    python make_sheet_12x12.py  ->  out/cut/1_coupon_2mm.dxf/.svg    cut FIRST (the fit-test coupon + tab key)
                                    out/cut/2_parts_2mm.dxf/.svg     cut AFTER the FIT values in make_decks.py are set
                                    out/view/sheet_12x12.png         where everything sits on the sheet

Both cut files use the same origin (the sheet's bottom-left corner): the coupon sits in that corner, and
after it is cut the same sheet goes back on the laser for file 2, which fills the space next to them.
5 mm clear at the sheet edge, >= 3 mm between parts.
"""
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import make_decks as md

W = H = 304.8
EDGE, GAP = 5.0, 3.0
CUT, VIEW = os.path.join(md.OUT, "cut"), os.path.join(md.OUT, "view")


def bbox(part):
    segs, _ = md.all_segments(part)
    a = np.array([q for s in segs for q in md.seg_points(s, 0.5)])
    return a[:, 0].min(), a[:, 1].min(), a[:, 0].max(), a[:, 1].max()


def at(part, rot, x0, y0):
    """Rotate, then move so the part's bounding box starts at (x0, y0)."""
    p = md.transform(part, rot, 0, 0)
    bx0, by0, _, _ = bbox(p)
    return md.transform(p, 0, x0 - bx0, y0 - by0)


def coupons():
    # bottom-left corner: the one fit-test coupon (124 x 50, sizes engraved) + the tab key
    return [at(md.coupon(), 0, 5, 5), at(md.tab_key(), 0, 132, 5)]


def parts():
    p = []
    # rest of the bottom strip (y 5..50): line carrier lying down, ToF plates, shims, washers, colour carrier
    p.append(at(md.line_carrier(), 90, 145, 5))      # 82 x 24
    p += [at(md.tof_plate(), 0, 145, 32), at(md.tof_plate(), 0, 162, 32)]
    shim = md.ring("caster shim", 9, md.HOLE_M3)
    p += [at(shim, 0, 179 + 12 * i, 32) for i in range(7)] + [at(shim, 0, 241, 15)]
    washer = md.ring("encoder washer", 7, md.HOLE_M3)       # 2 per encoder + spares
    p += [at(washer, 0, 230 + 10 * i, 5) for i in range(7)] + [at(washer, 0, 230, 15)]
    p.append(at(md.colour_carrier(), 0, 265, 15))   # 34 x 31
    # main band (y 58..203): top deck, bottom deck (front pointing up the sheet), the 4 sonar plates stacked
    p.append(at(md.top_deck(), 0, 5, 58))            # 130 x 130
    p.append(at(md.bottom_deck(), 90, 138, 58))      # 104 x 130
    for i, (n, t) in enumerate((("front plate", md.FRONT_TABS), ("rear plate", md.FRONT_TABS),
                                ("left plate", md.SIDE_TABS), ("right plate", md.SIDE_TABS))):
        p.append(at(md.sonar_plate(n, t), 0, 245, 58 + i * (md.GAP + 2 * md.PLATE_T + 4 + GAP)))
    return p


def sonar_recut():
    """2026-12-04: the decks went from 30 to 38 mm apart, so the four sonar plates are cut again (8 mm taller),
    2 x 2 in the offcut left free above the decks on the sheet that was already cut (x 5.., y 194..)."""
    out = []
    for i, (n, t) in enumerate((("front plate", md.FRONT_TABS), ("rear plate", md.FRONT_TABS),
                                ("left plate", md.SIDE_TABS), ("right plate", md.SIDE_TABS))):
        q = md.sonar_plate(n, t)
        x0, y0, x1, y1 = bbox(q)
        out.append(at(q, 0, EDGE + (i % 2) * (x1 - x0 + GAP + 2), 194 + (i // 2) * (y1 - y0 + GAP + 2)))
    return out


def check(ps):
    boxes = [bbox(q) for q in ps]
    ok = True
    for i, (x0, y0, x1, y1) in enumerate(boxes):
        if x0 < EDGE - 0.01 or y0 < EDGE - 0.01 or x1 > W - EDGE + 0.01 or y1 > H - EDGE + 0.01:
            print(f"  {ps[i].name} outside the 5 mm edge margin"); ok = False
        for j in range(i + 1, len(boxes)):
            a, b = boxes[i], boxes[j]
            if a[0] < b[2] + GAP - 0.01 and b[0] < a[2] + GAP - 0.01 and a[1] < b[3] + GAP - 0.01 and b[1] < a[3] + GAP - 0.01:
                print(f"  {ps[i].name} too close to {ps[j].name}"); ok = False
    return ok, boxes


def main():
    os.makedirs(CUT, exist_ok=True)
    os.makedirs(VIEW, exist_ok=True)
    cps, rest = coupons(), parts()
    ok, boxes = check(cps + rest)
    top_main = max(b[3] for b in boxes if b[0] < 242)          # left part of the sheet
    top_right = max(b[3] for b in boxes)
    md.write_dxf(os.path.join("cut", "1_coupon_2mm.dxf"), cps)
    md.write_svg(os.path.join("cut", "1_coupon_2mm.svg"), cps, W, H)
    md.write_dxf(os.path.join("cut", "2_parts_2mm.dxf"), rest)
    md.write_svg(os.path.join("cut", "2_parts_2mm.svg"), rest, W, H)
    rc = sonar_recut()
    rc_ok, _ = check(rc)
    md.write_dxf(os.path.join("cut", "3_sonar_plates_38mm_2mm.dxf"), rc)
    md.write_svg(os.path.join("cut", "3_sonar_plates_38mm_2mm.svg"), rc, W, H)
    print(f"sonar re-cut (38 mm decks): 4 plates {'OK' if rc_ok else 'PROBLEM'}, inside x {min(bbox(q)[0] for q in rc):.0f}..{max(bbox(q)[2] for q in rc):.0f}, "
          f"y {min(bbox(q)[1] for q in rc):.0f}..{max(bbox(q)[3] for q in rc):.0f} mm")

    fig, ax = plt.subplots(figsize=(10, 10.6))
    ax.add_patch(plt.Rectangle((0, 0), W, H, fill=False, lw=1.2))
    ax.add_patch(plt.Rectangle((EDGE, top_main + GAP), 242 - EDGE - GAP, H - EDGE - top_main - GAP,
                               color="#d8f0d8", zorder=0))
    ax.add_patch(plt.Rectangle((242, top_right + GAP), W - EDGE - 242, H - EDGE - top_right - GAP, color="#d8f0d8", zorder=0))
    ax.text(120, (top_main + H) / 2, f"FREE for later\n{242 - EDGE - GAP:.0f} x {H - EDGE - top_main - GAP:.0f} mm",
            ha="center", va="center", fontsize=14, color="#2e7d32")
    for q in cps:
        x0, y0, x1, y1 = bbox(q)
        ax.add_patch(plt.Rectangle((x0 - 1.5, y0 - 1.5), x1 - x0 + 3, y1 - y0 + 3, color="#ffe08a", zorder=0))
    md.draw_parts(ax, cps + rest, lw=0.6)
    for q in cps + rest:
        x0, y0, x1, y1 = bbox(q)
        lab = q.name.replace(" (2 mm)", "").replace(" (3 mm)", "")
        if "shim" in lab or "washer" in lab or lab == "coupon":
            continue
        lab = "key" if lab.startswith("tab key") else lab
        ax.text((x0 + x1) / 2, (y0 + y1) / 2, lab, fontsize=6.5, ha="center", va="center", color="#a00000")
    ax.text(215, 43.5, "8 caster shims", fontsize=6.5, ha="center", color="#a00000")
    ax.text(262, 13.5, "8 encoder washers", fontsize=5.5, ha="center", color="#a00000")
    ax.set_xlim(-5, W + 5); ax.set_ylim(-5, H + 5); ax.set_aspect("equal"); ax.axis("off")
    ax.set_title("2 mm acrylic, 12 x 12 in (bottom-left = laser origin)\n"
                 "Yellow = coupon + tab key: cut/1_coupon_2mm.dxf FIRST.  Everything else: cut/2_parts_2mm.dxf after the fits are set.",
                 fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(VIEW, "sheet_12x12.png"), dpi=160)
    print(f"12 x 12 sheet: {len(cps)} coupon parts + {len(rest)} parts, {'OK' if ok else 'PROBLEM'}; "
          f"free above y {top_main + GAP:.0f} mm on the left ({242 - EDGE - GAP:.0f} x {H - EDGE - top_main - GAP:.0f} mm)")


if __name__ == "__main__":
    main()
