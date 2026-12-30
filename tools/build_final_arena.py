"""Generate the final-round arena PROTOs for Webots.

Reads the simulation-round protos/Arena.proto (sections 1 and 2, left untouched),
applies the maze edits below, adds the maze exit door and the new Section 3
(Nine-Point Board), then writes:

    protos/FinalArena.proto   static arena: floors, walls, tiles, lines, markers
    worlds/FinalArena.wbt     movable pieces (4 on the board + 2 at the collection
                              points) are rewritten between the marker comments

It also solves the maze (shortest path, left/right turns, tile counts) and places
the board pieces from those clues exactly as the final-round rulebook describes,
so the world is always self-consistent. Edit the CONFIG section and re-run:

    python tools/build_final_arena.py
"""

import os
import re
from collections import deque

HERE = os.path.dirname(os.path.abspath(__file__))
PROTO_DIR = os.path.join(HERE, "..", "protos")

# --------------------------------------------------------------------------- CONFIG
# Maze geometry (same as the simulation arena)
MAZE_X0, MAZE_Y0, PITCH = 0.095, 1.33, 0.25
COLS, ROWS = 9, 4
ENTRY_CELL, EXIT_CELL = (0, 0), (8, 3)       # (col, row), 0-based; col along +x, row along +y

# Blocks removed from Arena.proto by name
REMOVE = {"s2_wall_top", "end_marker", "maze_tile_green_r4c8", "maze_wall_v_c8c9_r4"}

# Extra interior maze walls: ("v", col_left, row) wall between col_left and col_left+1
#                            ("h", col, row_below) wall between row_below and row_below+1
EXTRA_WALLS = [("v", 3, 1)]

# Extra coloured tiles (must be dead ends): (colour, col, row)
EXTRA_TILES = [("blue", 1, 1), ("blue", 5, 3), ("blue", 8, 0)]

# Section 3 layout (metres, arena frame: S3 spans y 2.44..3.66)
BOARD_CX, BOARD_CY = 1.03, 3.05     # centre of the middle cell
CELL_DX, CELL_DY = 0.40, 0.30       # cell pitch along x (towards END) and y (lateral)
LINE_W = 0.020
ENTRY_LINE_X = 2.21                 # line from the maze exit runs along +y at this x
JUNCTION_X = 1.97                   # T-junction with the two collection points
COLLECT_OFFSET = 0.30               # collection squares are this far either side of the junction
END_X0, END_SIZE = 0.006, 0.25      # END square at the far wall
PIECE_SIZE = 0.05
PIECE_MASS = 0.04                   # kg (light wood / 3D print)
# ------------------------------------------------------------------------------------

BLACK = "0.02 0.02 0.02"
WHITE = "1 1 1"
BLUE = "0 0 0.5"
GREEN = "0 0.6 0"
RED = "1 0 0"
PIECE_BLUE = "0.1 0.25 0.85"
PIECE_GREEN = "0.1 0.7 0.15"


def box_solid(name, x, y, z, sx, sy, sz, color, bounding=True, indent=6):
    pad = " " * indent
    bo = (f"\n{pad}  boundingObject Box {{\n{pad}    size {sx:.4f} {sy:.4f} {sz:.4f}\n{pad}  }}"
          if bounding else "")
    return (f"{pad}Solid {{\n"
            f"{pad}  translation {x:.4f} {y:.4f} {z:.4f}\n"
            f"{pad}  children [\n"
            f"{pad}    Shape {{\n"
            f"{pad}      appearance PBRAppearance {{\n"
            f"{pad}        baseColor {color}\n"
            f"{pad}        roughness 1\n"
            f"{pad}        metalness 0\n"
            f"{pad}      }}\n"
            f"{pad}      geometry Box {{\n"
            f"{pad}        size {sx:.4f} {sy:.4f} {sz:.4f}\n"
            f"{pad}      }}\n"
            f"{pad}    }}\n"
            f"{pad}  ]\n"
            f"{pad}  name \"{name}\"{bo}\n"
            f"{pad}}}\n")


def wall(name, x0, x1, y0, y1, color=BLACK):
    return box_solid(name, (x0 + x1) / 2, (y0 + y1) / 2, 0.05, x1 - x0, y1 - y0, 0.1, color)


def floor_line(name, x0, x1, y0, y1):
    # Thin solid so downward IR line sensors (which ray-cast bounding objects) can see it.
    return box_solid(name, (x0 + x1) / 2, (y0 + y1) / 2, 0.0001, x1 - x0, y1 - y0, 0.0006, BLACK)


def tile(name, x, y, sx, sy, color):
    return box_solid(name, x, y, 0.001, sx, sy, 0.001, color, bounding=False)


def cell_center(c, r):
    return MAZE_X0 + PITCH * (c + 0.5), MAZE_Y0 + PITCH * (r + 0.5)


# --------------------------------------------------------------------------- maze solve
def parse_blocks(text):
    return re.findall(r"\n      Solid \{.*?\n      \}", text, re.S)


def block_name(block):
    return re.search(r'name "([^"]+)"', block).group(1)


def block_box(block):
    t = list(map(float, re.search(r"translation ([\d.\-]+) ([\d.\-]+) ([\d.\-]+)", block).groups()))
    s = list(map(float, re.search(r"size ([\d.]+) ([\d.]+) ([\d.]+)", block).groups()))
    return t, s


DIRS = {"E": (1, 0), "N": (0, 1), "W": (-1, 0), "S": (0, -1)}
ORDER = "ENWS"


def solve_maze(wall_boxes):
    def blocked(c, r, d):
        cx, cy = cell_center(c, r)
        mx, my = cx + DIRS[d][0] * PITCH / 2, cy + DIRS[d][1] * PITCH / 2
        for (tx, ty, tz), (sx, sy, sz) in wall_boxes:
            if sz < 0.05:
                continue
            if (abs(mx - tx) <= sx / 2 + 0.003) and (abs(my - ty) <= sy / 2 + 0.003):
                return True
        return False

    def nbrs(cell):
        for d, (dx, dy) in DIRS.items():
            n = (cell[0] + dx, cell[1] + dy)
            if 0 <= n[0] < COLS and 0 <= n[1] < ROWS and not blocked(*cell, d):
                yield d, n

    dist = {ENTRY_CELL: 0}
    q = deque([ENTRY_CELL])
    while q:
        c = q.popleft()
        for _, n in nbrs(c):
            if n not in dist:
                dist[n] = dist[c] + 1
                q.append(n)
    if len(dist) != COLS * ROWS:
        raise SystemExit(f"maze has unreachable cells: {COLS * ROWS - len(dist)}")

    results = set()

    def turns(path):
        ds = ["N"] + [d for a, b in zip(path, path[1:])
                      for d, v in DIRS.items() if v == (b[0] - a[0], b[1] - a[1])]
        left = right = 0
        for a, b in zip(ds, ds[1:]):
            t = (ORDER.index(b) - ORDER.index(a)) % 4
            left += t == 1
            right += t == 3
        return left, right

    def walk(path):
        if path[-1] == EXIT_CELL:
            results.add(turns(path))
            return
        for _, n in nbrs(path[-1]):
            if dist.get(n) == dist[path[-1]] + 1:
                walk(path + [n])

    walk([ENTRY_CELL])
    if len(results) != 1:
        raise SystemExit(f"shortest paths disagree on turn counts: {results}")
    dead = [(c, r) for c in range(COLS) for r in range(ROWS)
            if (c, r) not in (ENTRY_CELL, EXIT_CELL) and len(list(nbrs((c, r)))) == 1]
    return results.pop(), dist[EXIT_CELL] + 1, dead


# Board position -> (row index away from entrance, lateral index from robot's left).
# Robot enters the board heading -x, so its left is -y.
MAGIC = [[6, 1, 8],
         [7, 5, 3],
         [2, 9, 4]]


def position_xy(pos):
    for row, values in enumerate(MAGIC):
        if pos in values:
            lat = values.index(pos)
            x = BOARD_CX + CELL_DX - row * CELL_DX          # near row is closest to the entrance (+x)
            y = BOARD_CY - CELL_DY + lat * CELL_DY          # left (lat 0) is -y
            return x, y
    raise ValueError(pos)


# --------------------------------------------------------------------------- build
def main():
    src = open(os.path.join(PROTO_DIR, "Arena.proto")).read()
    blocks = parse_blocks(src)
    kept = [b for b in blocks if block_name(b) not in REMOVE]
    missing = REMOVE - {block_name(b) for b in blocks}
    if missing:
        raise SystemExit(f"blocks not found in Arena.proto: {missing}")

    out = [b.strip("\n") + "\n" for b in kept]
    ex_c, _ = EXIT_CELL
    door_x0 = MAZE_X0 + PITCH * ex_c
    door_x1 = door_x0 + PITCH
    top_y = MAZE_Y0 + PITCH * ROWS                  # 2.33

    # Section 2: top wall with an exit door over the exit cell, exit chamber, extra walls/tiles
    out.append(wall("s2_wall_top_left", MAZE_X0 - 0.006, door_x0 - 0.006, top_y - 0.006, top_y + 0.006, WHITE))
    out.append(wall("exit_chamber_wall_left", door_x0 - 0.006, door_x0 + 0.006, top_y, 2.44, WHITE))
    out.append(wall("exit_chamber_wall_right", door_x1 - 0.006, door_x1 + 0.006, top_y, 2.44, WHITE))
    out.append(tile("exit_transition_tile", (door_x0 + door_x1) / 2, (top_y + 2.44) / 2, PITCH, 2.44 - top_y, RED))
    for kind, c, r in EXTRA_WALLS:
        if kind == "v":
            x = MAZE_X0 + PITCH * (c + 1)
            y = MAZE_Y0 + PITCH * (r + 0.5)
            out.append(wall(f"maze_wall_v_c{c + 1}c{c + 2}_r{r + 1}", x - 0.006, x + 0.006, y - 0.131, y + 0.131, WHITE))
        else:
            x = MAZE_X0 + PITCH * (c + 0.5)
            y = MAZE_Y0 + PITCH * (r + 1)
            out.append(wall(f"maze_wall_h_r{r + 1}r{r + 2}_c{c + 1}", x - 0.131, x + 0.131, y - 0.006, y + 0.006, WHITE))
    for colour, c, r in EXTRA_TILES:
        x, y = cell_center(c, r)
        out.append(tile(f"maze_tile_{colour}_r{r + 1}c{c + 1}", x, y, PITCH, PITCH, BLUE if colour == "blue" else GREEN))

    # Section 2 / Section 3 divider and Section 3 outer walls
    out.append(wall("s2s3_divider_left", 0.0, door_x0 - 0.006, 2.434, 2.446))
    out.append(wall("s2s3_divider_right", door_x1 + 0.006, 2.446, 2.434, 2.446))
    out.append(wall("s3_wall_far", -0.006, 0.006, 2.44, 3.666))
    out.append(wall("s3_wall_near", 2.434, 2.446, 2.44, 3.666))
    out.append(wall("s3_wall_side", -0.006, 2.446, 3.654, 3.666))
    out.append(box_solid("section3_floor", 1.22, 3.05, -0.005, 2.44, 1.22, 0.01, WHITE))

    # Section 3 lines
    hw = LINE_W / 2
    board_x_near = BOARD_CX + 1.5 * CELL_DX + hw      # 1.64
    board_x_far = BOARD_CX - 1.5 * CELL_DX - hw       # 0.42
    board_y_lo = BOARD_CY - 1.5 * CELL_DY - hw        # 2.59
    board_y_hi = BOARD_CY + 1.5 * CELL_DY + hw        # 3.51
    out.append(floor_line("line_entry", ENTRY_LINE_X - hw, ENTRY_LINE_X + hw, 2.44, BOARD_CY + hw))
    out.append(floor_line("line_to_board", board_x_near, ENTRY_LINE_X + hw, BOARD_CY - hw, BOARD_CY + hw))
    out.append(floor_line("line_collection", JUNCTION_X - hw, JUNCTION_X + hw,
                          BOARD_CY - COLLECT_OFFSET - hw, BOARD_CY + COLLECT_OFFSET + hw))
    for i in range(4):
        x = BOARD_CX + (1.5 - i) * CELL_DX
        out.append(floor_line(f"board_line_x{i}", x - hw, x + hw, board_y_lo, board_y_hi))
        y = BOARD_CY + (i - 1.5) * CELL_DY
        out.append(floor_line(f"board_line_y{i}", board_x_far, board_x_near, y - hw, y + hw))
    end_x1 = END_X0 + END_SIZE
    out.append(floor_line("line_to_end", end_x1, board_x_far, BOARD_CY - hw, BOARD_CY + hw))
    out.append(tile("end_zone", END_X0 + END_SIZE / 2, BOARD_CY, END_SIZE, END_SIZE, RED))
    out.append(tile("collect_green", JUNCTION_X, BOARD_CY - COLLECT_OFFSET, 0.10, 0.10, GREEN))
    out.append(tile("collect_blue", JUNCTION_X, BOARD_CY + COLLECT_OFFSET, 0.10, 0.10, BLUE))

    # Solve the final maze from the actual wall geometry
    final_text = "\n".join(out)
    wall_boxes = [block_box(b) for b in parse_blocks("\n" + final_text)
                  if block_name(b).startswith(("maze_wall", "s2_wall", "chamber_wall", "exit_chamber"))]
    (left, right), path_len, dead = solve_maze(wall_boxes)
    tile_names = [block_name(b) for b in parse_blocks("\n" + final_text) if block_name(b).startswith("maze_tile")]
    blue = sum("blue" in n for n in tile_names)
    green = sum("green" in n for n in tile_names)

    positions = {"cylinder_1": blue, "cube_1": green, "cylinder_2": right, "cube_2": left}
    if len(set(positions.values())) != 4 or not all(1 <= v <= 9 for v in positions.values()):
        raise SystemExit(f"clues give an invalid board: {positions}")
    side = "blue" if blue > green else "green"
    a, b = (blue, right) if side == "blue" else (green, left)
    win = 15 - a - b
    win_ok = 1 <= win <= 9 and win not in positions.values()

    header = ("#VRML_SIM R2025a utf8\n"
              "# FinalArena.proto - GENERATED by tools/build_final_arena.py, do not edit by hand.\n"
              "# Final-round arena: Section 1 obstacles floor, Section 2 maze with exit door,\n"
              "# Section 3 Nine-Point Board with lines, collection points and END zone.\n"
              f"# Clues: blue={blue} green={green} right_turns={right} left_turns={left} "
              f"(shortest path {path_len} cells)\n"
              f"# Side={side}, winning position={win if win_ok else 'none'}\n"
              "PROTO FinalArena [\n] {\n  Group {\n    children [\n")
    with open(os.path.join(PROTO_DIR, "FinalArena.proto"), "w", newline="\n") as f:
        f.write(header + "\n".join(o.rstrip("\n") for o in out) + "\n    ]\n  }\n}\n")

    # Movable pieces: written straight into the world file (top-level DEF nodes so the
    # simulation judge can find them), between the two marker comments.
    def piece(name, kind, x, y):
        h = PIECE_SIZE
        geom = (f"Box {{ size {h} {h} {h} }}" if kind == "cube"
                else f"Cylinder {{ height {h} radius {h / 2} }}")
        col = PIECE_GREEN if kind == "cube" else PIECE_BLUE
        return (f"DEF {name.upper()} Solid {{\n  translation {x:.4f} {y:.4f} {h / 2 + 0.0005:.4f}\n"
                f"  children [ Shape {{ appearance PBRAppearance {{ baseColor {col} roughness 0.6 metalness 0 }}"
                f" geometry {geom} }} ]\n"
                f"  name \"{name}\"\n  contactMaterial \"piece\"\n"
                f"  boundingObject {geom}\n"
                f"  physics Physics {{ density -1 mass {PIECE_MASS} }}\n}}\n")

    pieces = [f"# Board: {positions}\n"]
    for name, pos in positions.items():
        kind = "cube" if name.startswith("cube") else "cylinder"
        pieces.append(piece(f"board_{name}_pos{pos}", kind, *position_xy(pos)))
    pieces.append(piece("collect_cube", "cube", JUNCTION_X, BOARD_CY - COLLECT_OFFSET))
    pieces.append(piece("collect_cylinder", "cylinder", JUNCTION_X, BOARD_CY + COLLECT_OFFSET))
    world = os.path.join(HERE, "..", "worlds", "FinalArena.wbt")
    text = open(world).read()
    begin, end = "# --- generated game pieces ---\n", "# --- end of generated game pieces ---\n"
    block = begin + "".join(pieces) + end
    if begin in text:
        text = text[:text.index(begin)] + block + text[text.index(end) + len(end):]
    else:
        text = text.replace("GamePieces {\n}\n", block)
        text = text.replace('EXTERNPROTO "../protos/GamePieces.proto"\n', "")
    with open(world, "w", newline="\n") as f:
        f.write(text)

    print(f"tiles: blue={blue} green={green}  turns: right={right} left={left}  path={path_len} cells")
    print(f"dead ends: {[(c + 1, r + 1) for c, r in dead]}  (col,row, 1-based)")
    print(f"board: {positions}")
    print(f"side={side}  winning position={win if win_ok else 'NONE - robot must inspect'}")


if __name__ == "__main__":
    main()
