"""Random Section 1 obstacle layouts for generalisation tests.

Rulebook-style fields: fixed 10 cm cubes, grouped into chains / clusters like the official
figures, START square and the Section 1 -> 2 exit kept clear, and at least one route from
START to the exit with >= 25 cm clear passage (checked on a 1 cm grid). The straight line
START -> exit must be blocked, so the robot really has to navigate.

For each seed it writes protos/ObstaclesR<seed>.proto and worlds/_t_s1_r<seed>.wbt
(a copy of worlds/_t_s1.wbt using that layout).

    python tools/gen_s1_layouts.py 1 2 3 4 5
"""

import math
import os
import random
import sys
from collections import deque

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
W, H = 2.44, 1.22
CUBE = 0.10
START = (2.315, 0.125)
EXIT = (0.22, 1.12)
PASSAGE = 0.25


def free_route(cubes, clearance=PASSAGE / 2):
    """BFS over 1 cm cells for a disc of radius `clearance`."""
    res = 0.01
    nx, ny = int(W / res), int(H / res)
    occ = np.zeros((nx, ny), bool)
    xs = (np.arange(nx) + 0.5) * res
    ys = (np.arange(ny) + 0.5) * res
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    occ |= (X < clearance) | (X > W - clearance) | (Y < clearance)
    top = (Y > H - clearance) & ~((X > 0.101 + clearance - 0.12) & (X < 0.339 - clearance + 0.12))
    occ |= top
    for cx, cy in cubes:
        dx = np.maximum(np.abs(X - cx) - CUBE / 2, 0)
        dy = np.maximum(np.abs(Y - cy) - CUBE / 2, 0)
        occ |= np.hypot(dx, dy) < clearance
    s = (int(START[0] / res), int(START[1] / res))
    g = (int(EXIT[0] / res), int((H - clearance - 0.005) / res))
    if occ[s] or occ[g]:
        return False
    seen = np.zeros_like(occ)
    q = deque([s])
    seen[s] = True
    while q:
        i, j = q.popleft()
        if (i, j) == g:
            return True
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            a, b = i + di, j + dj
            if 0 <= a < nx and 0 <= b < ny and not occ[a, b] and not seen[a, b]:
                seen[a, b] = True
                q.append((a, b))
    return False


def line_blocked(cubes):
    for k in range(101):
        x = START[0] + (EXIT[0] - START[0]) * k / 100
        y = START[1] + (EXIT[1] - START[1]) * k / 100
        if any(abs(x - cx) < 0.15 and abs(y - cy) < 0.15 for cx, cy in cubes):
            return True
    return False


def layout(seed):
    rng = random.Random(seed)
    for _ in range(20000):
        cubes = []
        for _ in range(rng.randint(13, 17)):                         # clusters / chains
            x = rng.uniform(0.1, W - 0.1)
            y = rng.uniform(0.1, H - 0.1)
            heading = rng.choice((0, 1, 2, 3))
            for _ in range(rng.randint(2, 6)):
                cubes.append((round(x, 3), round(y, 3)))
                if rng.random() < 0.35:
                    heading = (heading + rng.choice((-1, 1))) % 4
                step = CUBE * rng.choice((1.0, 1.0, 1.0, 0.7))
                x += step * (1, 0, -1, 0)[heading] + rng.uniform(-0.03, 0.03)
                y += step * (0, 1, 0, -1)[heading] + rng.uniform(-0.03, 0.03)
        cubes = [(x, y) for x, y in cubes
                 if 0.05 < x < W - 0.05 and 0.05 < y < H - 0.05
                 and math.hypot(x - START[0], y - START[1]) > 0.30
                 and math.hypot(x - EXIT[0], y - EXIT[1]) > 0.28]
        if not (40 <= len(cubes) <= 55):
            continue
        if line_blocked(cubes) and free_route(cubes):
            return cubes
    raise SystemExit(f"seed {seed}: no valid layout found")


def write(seed, cubes):
    name = f"ObstaclesR{seed}"
    body = []
    for i, (x, y) in enumerate(cubes):
        body.append(f"""    Solid {{
      translation {x:.3f} {y:.3f} 0.05
      children [ Shape {{ appearance PBRAppearance {{ baseColor 0.02 0.02 0.02 roughness 1 metalness 0 }} geometry Box {{ size 0.1 0.1 0.1 }} }} ]
      name "obstacle_{i + 1}"
      boundingObject Box {{ size 0.1 0.1 0.1 }}
    }}
""")
    with open(os.path.join(ROOT, "protos", name + ".proto"), "w", newline="\n") as f:
        f.write(f"#VRML_SIM R2025a utf8\n# Random Section 1 layout, seed {seed} (tools/gen_s1_layouts.py)\n"
                f"PROTO {name} [\n] {{\n  Group {{\n    children [\n" + "".join(body) + "    ]\n  }\n}\n")
    world = open(os.path.join(ROOT, "worlds", "_t_s1.wbt")).read()
    world = world.replace('EXTERNPROTO "../protos/Obstacles.proto"', f'EXTERNPROTO "../protos/{name}.proto"')
    world = world.replace("\nObstacles {", f"\n{name} {{")
    with open(os.path.join(ROOT, "worlds", f"_t_s1_r{seed}.wbt"), "w", newline="\n") as f:
        f.write(world)
    print(f"seed {seed}: {len(cubes)} cubes -> worlds/_t_s1_r{seed}.wbt")


if __name__ == "__main__":
    for s in (sys.argv[1:] or ["1"]):
        write(int(s), layout(int(s)))
