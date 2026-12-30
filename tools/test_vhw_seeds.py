"""Run one firmware world with many sensor-noise seeds in parallel and summarise.

    python tools/test_vhw_seeds.py _t_vhw_s3.wbt --seeds 1-12 --jobs 8
    python tools/test_vhw_seeds.py _t_vhw_s1.wbt --seeds 1-6 --until MISSION --timeout 600

The seed goes to the bridge (controllerArgs "seed=N"): it drives the virtual electronics'
noise (sonar dropouts / jitter, ToF, gyro bias + walk, encoder chatter, ADC). Each run gets its
own folder tools/results/vhw_runs/<world>_s<N>/."""
import argparse
import os
import re
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")


def seeds_arg(s):
    out = []
    for part in s.split(","):
        a, _, b = part.partition("-")
        out += list(range(int(a), int(b or a) + 1))
    return out


def one(world, seed, k, until, timeout):
    base = os.path.splitext(world)[0]
    run_dir = os.path.join(HERE, "results", "vhw_runs", f"{base.lstrip('_')}_s{seed}")
    os.makedirs(run_dir, exist_ok=True)
    src = open(os.path.join(ROOT, "worlds", world)).read()
    m = re.search(r'controller "perabot_vhw"\s*\n\s*controllerArgs \[([^\]]*)\]', src) or \
        re.search(r'controllerArgs \[([^\]]*)\]\s*\n\s*controller "perabot_vhw"', src)
    args = re.sub(r'\s*"seed=\d+"', "", m.group(1)).rstrip() + f' "seed={seed}" '
    src = src[:m.start(1)] + args + src[m.end(1):]
    tmp = f"_t_seedjob{k}.wbt"
    open(os.path.join(ROOT, "worlds", tmp), "w", newline="\n").write(src)
    t0 = time.time()
    subprocess.run([sys.executable, os.path.join(HERE, "run_vhw.py"), "--world", tmp, "--until", until,
                    "--timeout", str(timeout), "--run-dir", run_dir, "--port", str(13000 + 10 * k), "--quiet"],
                   capture_output=True)
    os.remove(os.path.join(ROOT, "worlds", tmp))
    rd = lambda f: open(os.path.join(run_dir, f), encoding="utf8").read() if os.path.exists(os.path.join(run_dir, f)) else ""
    log, judge = rd("vhw_run.log"), rd("judge.log")
    trials = " ".join(f"T{a}:{'ok' if b == 'done' else 'FAIL'}" for a, b in re.findall(r"Trial (\d) (done|FAILED)", log))
    mission = re.search(r"MISSION (\w+): total ([\d.]+)s", log)
    piece = re.findall(r"cell (\d), ([\d.]+) cm from centre", judge)
    cols = [int(x) for x in re.findall(r"collisions so far (\d+)", judge)] or [0]
    warn = [w[:60] for w in re.findall(r"WARNING (.*)", log)]
    row = (f"seed {seed:3d}  {trials:22s} {('MISSION ' + mission.group(1) + ' ' + mission.group(2) + ' s') if mission else 'no mission line':32s}"
           f" piece {('cell ' + piece[-1][0] + ' ' + piece[-1][1] + ' cm') if piece else '-':16s} collisions={max(cols)}"
           f"  {'; '.join(warn[:2])}  ({time.time() - t0:.0f} s real)")
    print(row, flush=True)
    return row, bool(mission and mission.group(1) == "COMPLETE"), max(cols)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("world")
    ap.add_argument("--seeds", default="1-8")
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--until", default="MISSION")
    ap.add_argument("--timeout", type=float, default=420)
    a = ap.parse_args()
    seeds = seeds_arg(a.seeds)
    t0 = time.time()
    with ThreadPoolExecutor(max_workers=a.jobs) as ex:
        res = list(ex.map(lambda p: one(a.world, p[1], p[0], a.until, a.timeout), enumerate(seeds)))
    print("\n".join(["", "SUMMARY"] + [r[0] for r in res]))
    print(f"\n{sum(r[1] for r in res)}/{len(res)} complete, {sum(r[2] for r in res)} collisions, "
          f"{time.time() - t0:.0f} s real with {a.jobs} jobs")


if __name__ == "__main__":
    main()
