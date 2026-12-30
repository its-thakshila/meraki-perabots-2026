"""Run Section 1 on several layouts with the judge and summarise.

    python tools/test_s1.py                  official layout + R1..R5
    python tools/test_s1.py r3 r7            chosen random layouts (generate them first)
Plots go to tools/results/<layout>.png.
"""
import os, re, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
WEBOTS = os.path.join(os.environ["LOCALAPPDATA"], "Programs", "Webots", "msys64", "mingw64", "bin", "webots.exe")
sys.path.insert(0, HERE)
import plot_run  # noqa: E402

args = sys.argv[1:]
seeds = [None]
if "--seeds" in args:
    i = args.index("--seeds")
    seeds = list(range(1, int(args[i + 1]) + 1))
    args = args[:i] + args[i + 2:]
names = args or ["official", "r1", "r2", "r3", "r4", "r5"]
os.makedirs(os.path.join(HERE, "results"), exist_ok=True)
rows = []
import statistics
per_layout = {}
for n, seed in [(n, sd) for n in names for sd in seeds]:
    world = "_t_s1.wbt" if n == "official" else f"_t_s1_{n}.wbt"
    if seed is not None:                         # same layout, different sensor noise
        src = open(os.path.join(ROOT, "worlds", world)).read()
        src = src.replace('controllerArgs [ "s1" "s1only" ]', f'controllerArgs [ "s1" "s1only" "seed={seed}" ]')
        world = "_t_seeded.wbt"
        open(os.path.join(ROOT, "worlds", world), "w", newline="\n").write(src)
    proto = "Obstacles.proto" if n == "official" else f"ObstaclesR{n[1:]}.proto"
    t0 = time.time()
    try:
        subprocess.run([WEBOTS, "--batch", "--mode=fast", "--no-rendering", "--minimize", world],
                       cwd=os.path.join(ROOT, "worlds"), timeout=900)
    except subprocess.TimeoutExpired:
        subprocess.run(["taskkill", "/IM", "webots-bin.exe", "/F"], capture_output=True)
    judge = open(os.path.join(ROOT, "controllers", "arena_judge", "judge.log")).read()
    run = open(os.path.join(ROOT, "controllers", "perabot_main", "run.log")).read()
    abort = re.search(r"ABORT: (.*)", judge)
    inc = re.findall(r"collisions so far (\d+)|FINAL: (\d+) collision|- (\d+) collisions", judge)
    col = max([int(x) for t in inc for x in t if x] or [0])
    m = re.search(r"Trial 1 (done|FAILED) in ([\d.]+)s, travelled ([\d.]+) m", run)
    result = (f"DONE {m.group(2)} s, {m.group(3)} m" if m and m.group(1) == "done"
              else ("ABORT " + abort.group(1)[:70] if abort else "FAILED"))
    tag = n if seed is None else f"{n}/s{seed}"
    plot_run.main(proto, os.path.join("results", f"{tag.replace('/', '_')}.png"))
    rows.append(f"{tag:12s} {result:85s} collisions={col}  ({time.time() - t0:.0f} s real)")
    per_layout.setdefault(n, []).append((float(m.group(2)) if m and m.group(1) == "done" else None, col))
    print(rows[-1], flush=True)
print("\n".join(["", "SUMMARY"] + rows))
if seeds != [None]:
    print("\nPER LAYOUT (time over seeds; not completed = fail)")
    for n, res in per_layout.items():
        t = sorted(x for x, _ in res if x is not None)
        nan = float("nan")
        print(f"{n:9s} done {len(t)}/{len(res)}  best {t[0] if t else nan:.1f}  "
              f"median {statistics.median(t) if t else nan:.1f}  worst {t[-1] if t else nan:.1f} s  "
              f"collisions {sum(c for _, c in res)}")
