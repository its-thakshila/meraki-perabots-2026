"""Nest every acrylic part onto one 12 x 6 inch (304.8 x 152.4 mm) sheet per thickness.

    python make_sheets_12x6.py   ->  out/sheet_A_bottom_2mm_12x6.dxf/.svg, out/sheet_B_top_2mm_12x6.dxf/.svg, out/sheets_12x6.png
Parts come from make_decks.py (same geometry and fit values). 5 mm clear at the sheet edge, >= 3 mm between parts.
"""
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import make_decks as md

W, H, EDGE, GAP = 304.8, 152.4, 5.0, 3.0


def bbox(part):
    segs, circles = md.all_segments(part)
    pts = [q for s in segs for q in md.seg_points(s, 0.5)]
    pts += [(c[0] + c[1] * np.cos(t), c[1] + 0) for c in [] for t in ()]
    a = np.array(pts)
    return a[:, 0].min(), a[:, 1].min(), a[:, 0].max(), a[:, 1].max()


def at(part, rot, x0, y0):
    """Rotate, then move so the part's bounding box starts at (x0, y0)."""
    p = md.transform(part, rot, 0, 0)
    bx0, by0, _, _ = bbox(p)
    return md.transform(p, 0, x0 - bx0, y0 - by0)


def sheet_3mm():
    deck = md.bottom_deck()
    parts = [at(md.coupon_3mm(), 0, 8, 8)]                         # cut FIRST, test the fits
    parts.append(at(deck, 90, 100, 11))                             # deck, front pointing up the sheet
    for i in range(8):
        parts.append(at(md.ring("caster shim", 9, md.HOLE_M3), 0, 10 + (i % 4) * 14, 55 + (i // 4) * 14))
    for i in range(8):                                               # 2 per encoder (2 mm each) + spares
        parts.append(at(md.ring("encoder washer", 7, md.HOLE_M3), 0, 10 + (i % 4) * 14, 86 + (i // 4) * 12))
    return parts


def sheet_2mm():
    parts = [at(md.top_deck(), 90, 7, 11)]
    plates = [md.sonar_plate(n, t) for n, t in (("front plate", md.FRONT_TABS), ("rear plate", md.FRONT_TABS),
                                                ("left plate", md.SIDE_TABS), ("right plate", md.SIDE_TABS))]
    for p, (x, y) in zip(plates, ((141, 6), (192, 6), (243, 6), (141, 44))):
        parts.append(at(p, 0, x, y))
    parts.append(at(md.coupon_2mm(), 0, 192, 44))                   # cut FIRST, test the fits
    parts.append(at(md.line_carrier(), 90, 141, 90))
    parts.append(at(md.colour_carrier(), 0, 226, 90))
    parts += [at(md.tof_plate(), 0, 263, 90), at(md.tof_plate(), 0, 280, 90)]
    parts += [at(md.tab_key(), 0, 141 + i * 13, 122) for i in range(2)]
    return parts


def check(parts, name):
    boxes = [bbox(p) for p in parts]
    ok = True
    for i, (x0, y0, x1, y1) in enumerate(boxes):
        if x0 < EDGE - 0.01 or y0 < EDGE - 0.01 or x1 > W - EDGE + 0.01 or y1 > H - EDGE + 0.01:
            print(f"  {name}: {parts[i].name} outside the 5 mm edge margin ({x0:.1f},{y0:.1f})-({x1:.1f},{y1:.1f})"); ok = False
        for j in range(i + 1, len(boxes)):
            a, b = boxes[i], boxes[j]
            if a[0] < b[2] + GAP - 0.01 and b[0] < a[2] + GAP - 0.01 and a[1] < b[3] + GAP - 0.01 and b[1] < a[3] + GAP - 0.01:
                print(f"  {name}: {parts[i].name} too close to {parts[j].name}"); ok = False
    used_h = max(b[3] for b in boxes)
    print(f"{name}: {len(parts)} parts, {'OK' if ok else 'PROBLEM'} (top edge of the highest part at {used_h:.1f} of {H} mm)")
    return ok


def main():
    s3, s2 = sheet_3mm(), sheet_2mm()
    ok = check(s3, "sheet A (bottom deck)") & check(s2, "sheet B (top deck)")
    md.write_dxf("sheet_A_bottom_2mm_12x6.dxf", s3)
    md.write_svg("sheet_A_bottom_2mm_12x6.svg", s3, W, H)
    md.write_dxf("sheet_B_top_2mm_12x6.dxf", s2)
    md.write_svg("sheet_B_top_2mm_12x6.svg", s2, W, H)
    fig, axs = plt.subplots(2, 1, figsize=(11, 11))
    for ax, parts, t in ((axs[0], s3, "Sheet A - 2 mm, 12 x 6 in: bottom deck, coupon A, 8 shims, 8 encoder washers"), (axs[1], s2, "Sheet B - 2 mm, 12 x 6 in: top deck, plates, coupon B")):
        ax.add_patch(plt.Rectangle((0, 0), W, H, fill=False, lw=1.2))
        ax.add_patch(plt.Rectangle((EDGE, EDGE), W - 2 * EDGE, H - 2 * EDGE, fill=False, lw=0.5, ls=":"))
        md.draw_parts(ax, parts, lw=0.6)
        for p in parts:
            x0, y0, x1, y1 = bbox(p)
            ax.text((x0 + x1) / 2, (y0 + y1) / 2, p.name.replace(" (2 mm)", "").replace(" (3 mm)", ""), fontsize=6,
                    ha="center", va="center", color="#a00000")
        ax.set_xlim(-5, W + 5); ax.set_ylim(-5, H + 5); ax.set_aspect("equal"); ax.set_title(t, fontsize=10); ax.axis("off")
    fig.tight_layout()
    fig.savefig(os.path.join(md.OUT, "sheets_12x6.png"), dpi=160)
    print("written to", md.OUT, "" if ok else "(fix the problems above)")


if __name__ == "__main__":
    main()
