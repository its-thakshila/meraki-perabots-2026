"""Section 1 with the FIRMWARE on the virtual electronics, on several layouts, judged.

    python tools/test_s1_vhw.py                       official + r1..r10
    python tools/test_s1_vhw.py r11 r12 --yaw 180     chosen layouts, robot put down facing -y
    python tools/test_s1_vhw.py official --yaw 0,90,180,270 --skew 7
    python tools/test_s1_vhw.py --jobs 6              6 simulations at once (default 4)
    python tools/test_s1_vhw.py --seed 3              another sensor-noise seed (default 1)

--yaw sets the placement heading in degrees (any of the four START orientations), --skew
adds that many degrees on top (the officials will not put it down perfectly square).
Each run stops when the firmware logs "Trial 1". Every run gets its own folder under
tools/results/vhw_runs/<tag>/ (firmware log, judge log, map) and its own Webots port."""
import math
import os
import re
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
RUNS = os.path.join(HERE, "results", "vhw_runs")


def opt(name, default):
    if name in sys.argv:
        i = sys.argv.index(name)
        v = sys.argv[i + 1]
        del sys.argv[i:i + 2]
        return v
    return default


def one(job):
    k, n, yaw, skew = job
    tag = f"{n}@{yaw + skew:g}"
    run_dir = os.path.join(RUNS, tag.replace("@", "_"))
    os.makedirs(run_dir, exist_ok=True)
    for f in ("judge.log", "vhw_run.log"):
        if os.path.exists(os.path.join(run_dir, f)):
            os.remove(os.path.join(run_dir, f))
    src = open(os.path.join(ROOT, "worlds", "_t_s1.wbt" if n == "official" else f"_t_s1_{n}.wbt")).read()
    src = src.replace('controller "perabot_main"', 'controller "perabot_vhw"')
    seed = os.environ.get("VHW_SEED")
    src = src.replace('controllerArgs [ "s1" "s1only" ]',
                      'controllerArgs [ "buttons=S@2"' + (f' "seed={seed}"' if seed else "") + ' ]')
    src = src.replace("rotation 0 0 1 1.5708", f"rotation 0 0 1 {math.radians(yaw + skew):.4f}", 1)
    world = f"_t_vhw_s1_job{k}.wbt"
    open(os.path.join(ROOT, "worlds", world), "w", newline="\n").write(src)
    t0 = time.time()
    subprocess.run([sys.executable, os.path.join(HERE, "run_vhw.py"), "--world", world, "--until", "Trial 1",
                    "--timeout", "420", "--run-dir", run_dir, "--port", str(10000 + 10 * k), "--quiet"],
                   capture_output=True)
    os.remove(os.path.join(ROOT, "worlds", world))
    rd = lambda f: open(os.path.join(run_dir, f), encoding="utf8").read() if os.path.exists(os.path.join(run_dir, f)) else ""
    out, judge = rd("vhw_run.log"), rd("judge.log")
    cols = [int(x) for x in re.findall(r"collisions so far (\d+)", judge)] or [0]
    abort = re.search(r"ABORT: (.*)", judge)
    m = re.search(r"Trial 1 (done|FAILED) in ([\d.]+)s, travelled ([\d.]+) m", out)
    loc = re.search(r"START: facing (-?\d+) deg \(was skewed ([-+\d.]+) deg\), position \(([\d.]+), ([\d.]+)\)", out)
    stops = re.search(r"(\d+) safety stops, (\d+) turn guards", out)
    res = (f"DONE {m.group(2):>6} s {m.group(3)} m" if m and m.group(1) == "done"
           else ("ABORT " + abort.group(1)[:50] if abort else "FAILED"))
    locs = f"loc {loc.group(1)} deg skew {loc.group(2)} ({loc.group(3)},{loc.group(4)})" if loc else "loc ?"
    row = (f"{tag:14s} {res:28s} collisions={max(cols)}  {locs}  "
           f"{'stops ' + stops.group(1) + ' guards ' + stops.group(2) if stops else ''}  ({time.time() - t0:.0f} s real)")
    try:                                   # path + the robot's own map -> <run_dir>/plot.png
        sys.path.insert(0, HERE)
        import plot_run
        plot_run.main("Obstacles.proto" if n == "official" else f"ObstaclesR{n[1:]}.proto", "plot.png", run_dir)
    except Exception as e:                 # a plot must never stop the batch
        row += f"  (no plot: {e})"
    print(row, flush=True)
    return row


def main():
    yaws = [float(v) for v in opt("--yaw", "90").split(",")]
    skew = float(opt("--skew", "0"))
    jobs = int(opt("--jobs", "4"))
    seed = opt("--seed", None)               # sensor-noise seed of the virtual electronics (default 1)
    if seed:
        os.environ["VHW_SEED"] = seed
    # judge's no-progress abort (default 30 s); a longer one shows whether long detours finish
    os.environ["JUDGE_STALL"] = opt("--stall", os.environ.get("JUDGE_STALL", "30"))
    names = sys.argv[1:] or ["official"] + [f"r{k}" for k in range(1, 11)]
    work = [(k, n, y, skew) for k, (n, y) in enumerate((n, y) for n in names for y in yaws)]
    t0 = time.time()
    with ThreadPoolExecutor(max_workers=jobs) as ex:
        rows = list(ex.map(one, work))
    done = sum("DONE" in r for r in rows)
    print("\n".join(["", "SUMMARY"] + rows))
    print(f"\n{done}/{len(rows)} done, {sum(int(re.search(r'collisions=(\d+)', r).group(1)) for r in rows)} collisions, "
          f"{time.time() - t0:.0f} s real with {jobs} jobs")


if __name__ == "__main__":
    main()
