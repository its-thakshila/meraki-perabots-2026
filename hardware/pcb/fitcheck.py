"""Does the v3 PCB (x -22..38, y +-35) fit? Board slab + the plugged-in connectors + modules vs every other robot part."""
import json, os, sys
sys.argv = ["x"]
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "assembly"))
import make_robot_3d as r
from cadquery import Vector
D = json.load(open(os.path.join(HERE, "design.json")))
z0 = r.MB_TOP - 1.6
mine = [("PCB v3 board", r.box(-22, 38, -35, 35, z0, r.MB_TOP))]
for c in D["components"]:
    if c["fp"].startswith("PinHeader") and c["ref"] != "J_PCFI2C":   # PCF I2C: soldered wires, no plugs        # Dupont plugs on every header pin: 2.5 x 2.5, 16 mm tall incl. wire bend
        for x, y in c["pins"]:
            mine.append((f"plug {c['ref']}", r.box(x - 1.25, x + 1.25, y - 1.25, y + 1.25, r.MB_TOP, r.MB_TOP + 16)))
    if c["fp"].startswith("R_") or c["fp"].startswith("CP_"):
        x, y = c["pins"][0]
        mine.append((f"part {c['ref']}", r.box(x - 1.3, x + 1.3, y - 1.3, y + 1.3, r.MB_TOP, r.MB_TOP + 11 if c["fp"].startswith("CP") else r.MB_TOP + 8)))
for nm, b in (("ESP32 on sockets", (-9.83, 18.37, -16.6, 34.7, 0, 13)), ("TB6612", (-12.1, 7.9, -31.6, -11.6, 2.5, 6.5)),
              ("PCF8574", (-7.65, 9.35, -10.75, 27.25, 0.8, 6.6))):
    mine.append((nm, r.box(b[0], b[1], b[2], b[3], r.MB_TOP + b[4], r.MB_TOP + b[5])))
others = [p for p in r.parts if p["check"] and p["group"] not in ("mainboard", "esp32") and (p["pose"] in (None, "down", "carry", "stow"))
          and "spacer stud: main board" not in p["name"] and "main board (" not in p["name"]]
bad = []
for nm, s in mine:
    bb = s.BoundingBox()
    for p in others:
        ob = p["solid"].BoundingBox()
        if bb.xmax < ob.xmin or ob.xmax < bb.xmin or bb.ymax < ob.ymin or ob.ymax < bb.ymin or bb.zmax < ob.zmin or ob.zmax < bb.zmin:
            continue
        try:
            v = s.intersect(p["solid"]).Volume()
        except Exception:
            continue
        if v > 0.3:
            bad.append((round(v, 1), nm, p["name"], p["pose"]))
# near misses for the board slab
for p in others:
    ob = p["solid"].BoundingBox()
    if ob.zmax > z0 - 1 and ob.zmin < r.MB_TOP + 1:
        gap = max(-22 - ob.xmax, ob.xmin - 38, -35 - ob.ymax, ob.ymin - 35)
        if 0 <= gap < 1.5:
            print(f"near the board edge ({gap:.2f} mm): {p['name']}")
print("CLASHES:" if bad else "no clashes with the v3 board")
for b in sorted(set(bad), reverse=True)[:40]:
    print(" ", b)
