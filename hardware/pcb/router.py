"""Single-layer grid router for the PeraBot main board (runs in KiCad's Python).

    "%LOCALAPPDATA%/Programs/KiCad/10.0/bin/python.exe" router.py

Grid 0.635 mm (2.54 / 4): a 0.3 mm track on a grid line keeps 0.335 mm from a track on the next line, and a track
on the line half-way between two 2.54 mm pins keeps 0.27 mm from both pads, so one track fits between pins.
Negotiated congestion (PathFinder): every round re-routes every net; cells wanted by several nets get more
expensive each round until no two nets share a cell. Then tracks are written onto B.Cu, a GND fill is added,
and the board is saved (KiCad DRC is run separately with kicad-cli).
"""
import heapq
import math
import os
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
PCB = os.environ.get("PCB") or os.path.join(HERE, "out", "perabot_main.kicad_pcb")
G = 0.635                                   # grid mm
TW = float(os.environ.get("TW", "0.30"))     # track width (env TW; a 0.4 mm-rule shop cannot route this layout)
CL = float(os.environ.get("CL", "0.30"))     # copper gap (env CL)
WIDE = {"VBAT": 0.8, "MOTOR A01": 0.8, "MOTOR A02": 0.8, "MOTOR B01": 0.8, "MOTOR B02": 0.8,
        "5V5 servo": 0.8, "5V": 0.6}
EDGE = 0.6                                  # copper to board edge

board = pcbnew.LoadBoard(PCB)
for t in list(board.GetTracks()):
    board.Remove(t)
for z in list(board.Zones()):
    board.Remove(z)
bb = board.GetBoardEdgesBoundingBox()
X0, Y0 = pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY())
bx0k, by0k = X0 + 0.05, Y0 + 0.05
bx1k, by1k = X0 + pcbnew.ToMM(bb.GetWidth()) - 0.05, Y0 + pcbnew.ToMM(bb.GetHeight()) - 0.05
W, H = pcbnew.ToMM(bb.GetWidth()), pcbnew.ToMM(bb.GetHeight())
# align the grid with the 2.54 mm pin lattice (all pads sit on it): pick the origin so a pad centre is a grid point
_ref = [p for fp in board.GetFootprints() for p in fp.Pads() if fp.GetReference() == "U1A"][0].GetPosition()
_rx, _ry = pcbnew.ToMM(_ref.x), pcbnew.ToMM(_ref.y)
X1, Y1 = X0 + W, Y0 + H
X0 = _rx - math.floor((_rx - X0) / G) * G
Y0 = _ry - math.floor((_ry - Y0) / G) * G
W, H = X1 - X0, Y1 - Y0
NX, NY = int(W / G) + 1, int(H / G) + 1
cx = lambda i: X0 + i * G
cy = lambda j: Y0 + j * G

# ---------------------------------------------------------------- pads
pads = []                                   # (x, y, hx, hy, round, net)
for fp in board.GetFootprints():
    for p in fp.Pads():
        pos = p.GetPosition()
        sz = p.GetSize()
        shape = p.GetShape()
        rnd = shape in (pcbnew.PAD_SHAPE_CIRCLE, pcbnew.PAD_SHAPE_OVAL)
        hx, hy = pcbnew.ToMM(sz.x) / 2, pcbnew.ToMM(sz.y) / 2
        rot = fp.GetOrientationDegrees() % 180
        if abs(rot - 90) < 1:
            hx, hy = hy, hx
        net = p.GetNetname() or None
        if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
            hx = hy = pcbnew.ToMM(p.GetDrillSize().x) / 2 + 0.3
            net = "#hole"
            rnd = True
        pads.append((pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y), hx, hy, rnd, net, fp.GetReference()))

pads_full = pads
pads = [p[:6] for p in pads_full]
FREE, BLOCK = 0, -1
nets = sorted({p[5] for p in pads if p[5] and p[5] != "#hole"})
nid = {n: k + 1 for k, n in enumerate(nets)}
# hard: cell -> BLOCK (no track) or net id (only that net may use it: its own pad / pad clearance zone)
hard = [[FREE] * NY for _ in range(NX)]
term = {n: [] for n in nets}                # cells inside each pad: list of sets per pad


def dist_box(px, py, x, y, hx, hy, rnd):
    if rnd and abs(hx - hy) < 0.01:
        return math.hypot(px - x, py - y) - hx
    if rnd:                                  # oval: segment of length 2*(long - short)
        r = min(hx, hy)
        dx, dy = max(0.0, abs(px - x) - (hx - r)), max(0.0, abs(py - y) - (hy - r))
        return math.hypot(dx, dy) - r
    dx, dy = max(0.0, abs(px - x) - hx), max(0.0, abs(py - y) - hy)
    return math.hypot(dx, dy)


link_term = {}                              # wire links: both pads are ONE terminal (the link joins them)
for (x, y, hx, hy, rnd, net, ref) in pads_full:
    reach = max(hx, hy) + 0.4 + 1.5
    i0, i1 = max(0, int((x - reach - X0) / G)), min(NX - 1, int((x + reach - X0) / G) + 1)
    j0, j1 = max(0, int((y - reach - Y0) / G)), min(NY - 1, int((y + reach - Y0) / G) + 1)
    cells = set()
    for i in range(i0, i1 + 1):
        for j in range(j0, j1 + 1):
            d = dist_box(cx(i), cy(j), x, y, hx, hy, rnd)
            if d <= 0.0 and net and net != "#hole":
                cells.add((i, j))
            if d < TW / 2 + CL - 1e-6:       # a thin track centred here would be too close
                if net is None or net == "#hole":
                    hard[i][j] = BLOCK
                elif hard[i][j] == FREE:
                    hard[i][j] = nid[net]
                elif hard[i][j] != nid[net]:
                    hard[i][j] = BLOCK
    if net and net != "#hole":
        if not cells:                         # tiny pad: nearest cell
            cells = {(round((x - X0) / G), round((y - Y0) / G))}
        if ref.startswith("LK"):
            if ref in link_term:
                link_term[ref] |= cells
                continue
            link_term[ref] = cells
        term[net].append(cells)
for i in range(NX):
    for j in range(NY):
        if cx(i) < X0 + EDGE or cx(i) > X0 + W - EDGE or cy(j) < Y0 + EDGE or cy(j) > Y0 + H - EDGE:
            hard[i][j] = BLOCK


# wide nets: a cell is "too close" to another net's pad if the wide track would violate clearance there
def wide_ok(net, i, j):
    w = WIDE.get(net)
    if not w:
        return True
    for (x, y, hx, hy, rnd, n2) in pads:
        if n2 == net:
            continue
        if abs(x - cx(i)) > 3 or abs(y - cy(j)) > 3:
            continue
        if dist_box(cx(i), cy(j), x, y, hx, hy, rnd) < w / 2 + CL - 1e-6:
            return False
    return True


WOK = {}
for _n in nets:
    if _n in WIDE:
        WOK[_n] = [[wide_ok(_n, i, j) for j in range(NY)] for i in range(NX)]


def halo(net):
    """Cells around a cell that a track of this net makes unusable for others (besides the cell itself)."""
    w = WIDE.get(net, TW)
    r = w / 2 + CL + TW / 2                  # centre distance needed to another thin track
    k = int(r / G - 1e-6)
    out = []
    for di in range(-k, k + 1):
        for dj in range(-k, k + 1):
            if (di or dj) and math.hypot(di, dj) * G < r - 1e-6:
                out.append((di, dj))
    return out


HALO = {n: halo(n) for n in nets}
DIRS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, 1.41), (1, -1, 1.41), (-1, 1, 1.41), (-1, -1, 1.41)]
use = {}                                    # cell -> set of net ids using it (incl. halo)
hist = [[0.0] * NY for _ in range(NX)]
routes = {}                                 # net -> list of cell paths


PADCELL = set()
for _n, _lst in term.items():
    for _c in _lst:
        PADCELL |= _c
BR = int(round(7.62 / G))                   # longest link: 7.62 mm
BR_LENS = [int(round(L / G)) for L in (2.54, 5.08, 7.62)]   # wire-link pitches (2.54 / 5.08 / 7.62 mm)
BR_COST = float(os.environ.get("BR_COST", "60"))
BR_R = [(di, dj) for di in range(-2, 3) for dj in range(-2, 3) if 0 < math.hypot(di, dj) * G < 1.15]   # link pad r 0.7 + gap


def bridge_ok(net, i, j, a, b):
    """0-ohm bridge from (i, j) to (a, b): both ends clear of other nets' pads, body not over any pad or hole."""
    for (p, q) in ((i, j), (a, b)):
        for di, dj in BR_R + [(0, 0)]:
            u, v = p + di, q + dj
            if not (0 <= u < NX and 0 <= v < NY):
                return False
            h = hard[u][v]
            if h == BLOCK or (h != FREE and h != nid[net]):
                return False
    si, sj = (a > i) - (a < i), (b > j) - (b < j)
    for k in range(1, max(abs(a - i), abs(b - j))):
        if (i + si * k, j + sj * k) in PADCELL:
            return False
    return True


def can_enter(net, i, j):
    h = hard[i][j]
    return h == FREE or h == nid[net]


SOFT_DIAG = bool(os.environ.get("SOFT_DIAG"))
BEND = float(os.environ.get("BEND", "0"))          # cost per change of direction: straighter tracks
SPREAD = float(os.environ.get("SPREAD", "0"))      # cost per neighbouring cell used by another net: tracks keep apart
RING = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]


def cell_cost(net, i, j, pf):
    me = nid[net]
    others = len(use.get((i, j), set()) - {me})
    c = (1.0 + hist[i][j]) * (1.0 + pf * others)
    if SPREAD:
        c += SPREAD * sum(1 for di, dj in RING if use.get((i + di, j + dj), set()) - {me})
    return c


def astar(net, srcs, dsts, pf):
    """Multi-source A* from the net's tree to any cell of the target pad."""
    tx = [c[0] for c in dsts]
    ty = [c[1] for c in dsts]
    dst = set(dsts)
    hmin = lambda i, j: min(max(abs(i - a), abs(j - b)) for a, b in zip(tx[:8], ty[:8]))
    g = {}
    prev = {}
    pq = []
    for s in srcs:
        g[s] = 0.0
        heapq.heappush(pq, (hmin(*s), 0.0, s))
    wide = net in WIDE
    while pq:
        f, gc, (i, j) = heapq.heappop(pq)
        if gc > g.get((i, j), 1e18):
            continue
        if (i, j) in dst:
            path = [(i, j)]
            while path[-1] in prev:
                path.append(prev[path[-1]])
            return path[::-1]
        for di, dj, dc in DIRS:
            a, b = i + di, j + dj
            if not (0 <= a < NX and 0 <= b < NY) or not can_enter(net, a, b):
                continue
            if di and dj and not (can_enter(net, i + di, j) and can_enter(net, i, j + dj)):
                continue                    # a diagonal must not cut a corner past another net's pad zone
            if wide and (a, b) not in dst and not WOK[net][a][b]:
                continue
            ng = gc + dc * cell_cost(net, a, b, pf)
            if BEND and (i, j) in prev:
                pi_, pj_ = prev[(i, j)]
                if (i - pi_, j - pj_) != (di, dj):
                    ng += BEND
            if di and dj and any(use.get(q, set()) - {nid[net]} for q in ((i + di, j), (i, j + dj))):
                if not SOFT_DIAG:
                    continue                # a diagonal beside another net's track would be too close to it
                ng += 2 * pf + 5            # SOFT_DIAG: allowed while negotiating, counted as a conflict (must end at 0)
            if ng < g.get((a, b), 1e18):
                g[(a, b)] = ng
                prev[(a, b)] = (i, j)
                heapq.heappush(pq, (ng + hmin(a, b), ng, (a, b)))
        if not wide and BR_ON and net in HOT and (not BR_NETS or net in BR_NETS):
            for di, dj in [(L * u, L * v) for L in BR_LENS for u, v in ((1, 0), (-1, 0), (0, 1), (0, -1))]:
                a, b = i + di, j + dj
                if not (0 <= a < NX and 0 <= b < NY) or not can_enter(net, a, b) or not bridge_ok(net, i, j, a, b):
                    continue
                ng = gc + BR_COST + cell_cost(net, a, b, pf) * 3
                if ng < g.get((a, b), 1e18):
                    g[(a, b)] = ng
                    prev[(a, b)] = (i, j)
                    heapq.heappush(pq, (ng + hmin(a, b), ng, (a, b)))
    return None


def mark(net, path, add=True):
    k = nid[net]
    ends = set()
    for p0, p1 in zip(path, path[1:]):
        if max(abs(p0[0] - p1[0]), abs(p0[1] - p1[1])) > 1:
            ends |= {p0, p1}
    for (i, j) in path:
        for di, dj in [(0, 0)] + (BR_R if (i, j) in ends else HALO[net]):
            c = (i + di, j + dj)
            s = use.setdefault(c, set())
            if add:
                s.add(k)
            else:
                s.discard(k)


def route_net(net, pf):
    pads_ = term[net]
    tree = set(pads_[0])
    paths = []
    left = list(range(1, len(pads_)))
    while left:
        # connect the nearest remaining pad first
        best = min(left, key=lambda k: min(max(abs(a - c), abs(b - d)) for a, b in list(tree)[:200] for c, d in list(pads_[k])[:4]))
        p = astar(net, list(tree), list(pads_[best]), pf)
        if p is None:
            return None
        paths.append(p)
        tree |= set(p) | pads_[best]
        left.remove(best)
    return paths


SKIP = set(x for x in os.environ.get("SKIP_NETS", "").split(",") if x)   # nets left to the copper fill (e.g. GND)
order = sorted([n for n in nets if n not in SKIP], key=lambda n: -max(len(term[n]), 1) * (2 if n in WIDE else 1))
fail = []
best = (10 ** 9, None)
BR_ON, HOT = False, set()
BR_AFTER = int(os.environ.get("BR_AFTER", "100"))
BR_NETS = set(x for x in os.environ.get("BR_NETS", "").split(",") if x)
for it in range(1, int(os.environ.get('ROUNDS', '79'))):
    pf = min(300.0, 0.5 * (1.6 ** (it - 1)))
    fail = []
    for net in order:
        if net in routes:
            for p in routes[net]:
                mark(net, p, False)
        r = route_net(net, pf)
        if r is None:
            fail.append(net)
            routes.pop(net, None)
            continue
        routes[net] = r
        for p in r:
            mark(net, p)
    over = [c for c, s in use.items() if len(s) > 1 and 0 <= c[0] < NX and 0 <= c[1] < NY]
    # a diagonal step whose corner cell holds another net's track is a clearance error too (0.15 mm): count it
    for n_, ps in routes.items():
        k_ = nid[n_]
        for p_ in ps:
            for (i0, j0), (i1, j1) in zip(p_, p_[1:]):
                if abs(i1 - i0) == 1 and abs(j1 - j0) == 1:
                    for q in ((i1, j0), (i0, j1)):
                        if use.get(q, set()) - {k_}:
                            over.append(q)
    for (i, j) in over:
        hist[i][j] += 0.6
    BR_ON = it >= BR_AFTER
    HOT = {nn for c in over for kk in use[c] for nn in [k_ for k_, v_ in nid.items() if v_ == kk]}
    nb = sum(1 for ps in routes.values() for p in ps for a, b in zip(p, p[1:]) if max(abs(a[0] - b[0]), abs(a[1] - b[1])) > 1)
    print(f"round {it}: {len(over)} shared cells, {nb} bridges, {len(fail)} nets with no path {fail[:6]}", flush=True)
    score = len(over) * 100 + nb
    if not fail and score < best[0]:
        best = (score, {n: [list(p) for p in ps] for n, ps in routes.items()})
    if not over and not fail and nb == 0:
        break
if best[1] is not None:
    for n, ps in routes.items():
        for p in ps:
            mark(n, p, False)
    routes = best[1]
    for n, ps in routes.items():
        for p in ps:
            mark(n, p)
    print("kept the best round: score", best[0])

import json as _json
from collections import Counter as _C
_names = {v: k for k, v in nid.items()}
_pairs = _C()
for c, st in use.items():
    if len(st) > 1:
        l = sorted(_names[k] for k in st)
        for x in range(len(l)):
            for y in range(x + 1, len(l)):
                _pairs[(l[x], l[y])] += 1
print("conflicting net pairs:", _pairs.most_common(40))
_json.dump({n: [[[cx(i), cy(j)] for i, j in p] for p in ps] for n, ps in routes.items()},
           open(os.path.join(HERE, "out", "routes.json"), "w"))

# ---------------------------------------------------------------- write tracks
nets_by_name = board.GetNetsByName()
total = 0.0
bridges = []
for net, paths in routes.items():
    w = pcbnew.FromMM(WIDE.get(net, TW))
    ni = nets_by_name[net]
    pieces = []
    for p in paths:
        cur = [p[0]]
        for q0, q1 in zip(p, p[1:]):
            if max(abs(q0[0] - q1[0]), abs(q0[1] - q1[1])) > 1:
                bridges.append((net, q0, q1))
                pieces.append(cur)
                cur = [q1]
            else:
                cur.append(q1)
        pieces.append(cur)
    for p in pieces:
        if len(p) < 2:
            continue
        # merge straight runs
        pts = [p[0]]
        for k in range(1, len(p) - 1):
            a, b, c = pts[-1], p[k], p[k + 1]
            if (b[0] - a[0]) * (c[1] - b[1]) != (b[1] - a[1]) * (c[0] - b[0]):
                pts.append(b)
        pts.append(p[-1])
        for a, b in zip(pts, pts[1:]):
            t = pcbnew.PCB_TRACK(board)
            t.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(cx(a[0])), pcbnew.FromMM(cy(a[1]))))
            t.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(cx(b[0])), pcbnew.FromMM(cy(b[1]))))
            t.SetWidth(w)
            t.SetLayer(pcbnew.B_Cu)
            t.SetNet(ni)
            board.Add(t)
            total += math.hypot(cx(a[0]) - cx(b[0]), cy(a[1]) - cy(b[1]))

_lib = os.path.join(os.environ["LOCALAPPDATA"], "Programs/KiCad/10.0/share/kicad/footprints/Resistor_THT.pretty")
for k, (net, q0, q1) in enumerate(bridges, 1):
    span = max(abs(q0[0] - q1[0]), abs(q0[1] - q1[1])) * G
    name = {2.54: "R_Axial_DIN0204_L3.6mm_D1.6mm_P2.54mm_Vertical", 5.08: "R_Axial_DIN0204_L3.6mm_D1.6mm_P5.08mm_Horizontal"}.get(
        round(span, 2), "R_Axial_DIN0207_L6.3mm_D2.5mm_P7.62mm_Horizontal")
    fp = pcbnew.FootprintLoad(_lib, name)
    fp.SetReference(f"LINK{k}")
    fp.SetValue("wire link")
    board.Add(fp)
    x0m, y0m, x1m, y1m = cx(q0[0]), cy(q0[1]), cx(q1[0]), cy(q1[1])
    fp.SetOrientationDegrees(0 if abs(y0m - y1m) < 0.01 else 90)
    pads = {p.GetNumber(): p for p in fp.Pads()}
    d = pads["1"].GetPosition()
    fp.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x0m) - d.x + fp.GetPosition().x, pcbnew.FromMM(y0m) - d.y + fp.GetPosition().y))
    p2 = pads["2"].GetPosition()
    if abs(pcbnew.ToMM(p2.x) - x1m) > 0.05 or abs(pcbnew.ToMM(p2.y) - y1m) > 0.05:
        fp.SetOrientationDegrees(fp.GetOrientationDegrees() + 180)
        d = pads["1"].GetPosition()
        fp.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x0m) - d.x + fp.GetPosition().x, pcbnew.FromMM(y0m) - d.y + fp.GetPosition().y))
    for pd in fp.Pads():
        pd.SetNet(nets_by_name[net])
    print(f"wire link {fp.GetReference()} ({span:.2f} mm) on {net}: ({x0m:.2f},{y0m:.2f}) -> ({x1m:.2f},{y1m:.2f})")

# no GND copper fill (the board may be made without solder mask): GND is routed as tracks like every other net
if os.environ.get("GND_FILL") == "1":
    # GND fill on the bottom copper (thickens every GND run and the motor return)
    z = pcbnew.ZONE(board)
    z.SetLayer(pcbnew.B_Cu)
    z.SetNet(nets_by_name["GND"])
    ol = z.Outline()
    ol.NewOutline()
    for (x, y) in ((bx0k + 0.6, by0k + 0.6), (bx1k - 0.6, by0k + 0.6), (bx1k - 0.6, by1k - 0.6), (bx0k + 0.6, by1k - 0.6)):
        ol.Append(pcbnew.FromMM(x), pcbnew.FromMM(y))
    z.SetLocalClearance(pcbnew.FromMM(0.6))   # wide gap: hand soldering next to the fill
    z.SetMinThickness(pcbnew.FromMM(0.5))
    z.SetThermalReliefGap(pcbnew.FromMM(0.6))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    board.Add(z)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
pcbnew.SaveBoard(PCB, board)
print(f"written: {len(routes)}/{len(nets)} nets routed, {total:.0f} mm of track; failed: {fail}")
