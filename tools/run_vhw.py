"""Run a world with the firmware on the virtual electronics, headless, and print the log.

    python tools/run_vhw.py                      # worlds/_t_vhw.wbt, stop at "SELFTEST DONE"
    python tools/run_vhw.py --world _t_vhw.wbt --until "SELFTEST DONE" --timeout 120

--run-dir DIR puts every file of the run (firmware log, flash, power csv, judge log, map)
into DIR, and --port gives Webots its own port, so several runs can go at once
(tools/test_s1_vhw.py --jobs N does that)."""
import argparse
import os
import re
import subprocess
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG = os.path.join(ROOT, "controllers", "perabot_vhw", "vhw_run.log")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default="_t_vhw.wbt")
    ap.add_argument("--until", default="SELFTEST DONE")
    ap.add_argument("--timeout", type=float, default=120)
    ap.add_argument("--keep-nvs", action="store_true", help="keep calibration saved by earlier runs")
    ap.add_argument("--run-dir", help="own folder for this run's files (parallel runs)")
    ap.add_argument("--port", type=int, help="Webots port (parallel runs)")
    ap.add_argument("--quiet", action="store_true", help="do not print the log")
    a = ap.parse_args()
    log = LOG
    env = dict(os.environ)
    nvs = os.path.join(ROOT, "controllers", "perabot_vhw", "nvs.txt")
    if a.run_dir:
        os.makedirs(a.run_dir, exist_ok=True)
        env["PERABOT_RUN_DIR"] = os.path.abspath(a.run_dir)
        log = os.path.join(a.run_dir, "vhw_run.log")
    judge = os.path.join(a.run_dir or os.path.join(ROOT, "controllers", "arena_judge"), "judge.log")
    if os.path.exists(judge):
        os.remove(judge)
        nvs = os.path.join(a.run_dir, "nvs.txt")
    webots = os.path.join(os.environ["LOCALAPPDATA"], "Programs", "Webots", "msys64", "mingw64", "bin", "webots.exe")
    for f in [log] + ([] if a.keep_nvs else [nvs]):
        if os.path.exists(f):
            os.remove(f)
    cmd = [webots, "--batch", "--mode=fast", "--no-rendering", "--minimize"]
    if a.port:
        cmd.append(f"--port={a.port}")
    p = subprocess.Popen(cmd + [os.path.join(ROOT, "worlds", a.world)], env=env,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    t0 = time.time()
    try:
        while time.time() - t0 < a.timeout:
            time.sleep(1)
            if p.poll() is not None:
                break
            # the judge ended the attempt (abort / final verdict): nothing more to wait for
            if os.path.exists(judge) and re.search(r"ABORT|FINAL:", open(judge, encoding="utf8").read()):
                time.sleep(1.0)
                break
            if os.path.exists(log) and a.until in open(log, encoding="utf8").read():
                time.sleep(1.5)
                break
    finally:
        if a.run_dir:        # parallel: only this run's Webots + controllers + firmware
            subprocess.run(["taskkill", "/F", "/T", "/PID", str(p.pid)], capture_output=True)
        else:
            p.kill()
            subprocess.run(["taskkill", "/F", "/IM", "webots-bin.exe"], capture_output=True)
            subprocess.run(["taskkill", "/F", "/IM", "perabot_fw.exe"], capture_output=True)
    if not a.quiet:
        print(open(log, encoding="utf8").read() if os.path.exists(log) else "no log written")


if __name__ == "__main__":
    main()
