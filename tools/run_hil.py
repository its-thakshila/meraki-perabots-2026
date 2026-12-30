"""Hardware in the loop: the real ESP32 (USB) drives the Webots robot. Simulated time is held on the wall clock.

    cd firmware && pio run -e hil -t upload          (once: the HIL firmware build)
    python tools/run_hil.py --world _t_vhw_s3.wbt     (any _t_vhw_*.wbt world; scripted buttons still work)
    python tools/run_hil.py --world _t_vhw_s1.wbt --port COM8 --show   (--show: watch the Webots window)

Same files as tools/run_vhw.py (vhw_run.log = ESP32 serial + HIL link statistics, judge.log).
The ESP32's flash is erased ("run" + "colour") at the start of each run unless --keep-nvs, like
the virtual electronics; a world with clues=... writes those clues into the real flash instead.
"""
import argparse
import os
import re
import subprocess
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default="_t_vhw_s3.wbt")
    ap.add_argument("--port", default="COM8", help="the ESP32's serial port")
    ap.add_argument("--until", default="MISSION ")
    ap.add_argument("--timeout", type=float, default=400)
    ap.add_argument("--keep-nvs", action="store_true")
    ap.add_argument("--run-dir", default=os.path.join(ROOT, "controllers", "perabot_vhw", "hil_run"))
    ap.add_argument("--show", action="store_true", help="show the Webots window (rendering costs PC time)")
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args()
    os.makedirs(a.run_dir, exist_ok=True)
    env = dict(os.environ, PERABOT_RUN_DIR=os.path.abspath(a.run_dir), PERABOT_HIL_PORT=a.port)
    if a.keep_nvs:
        env["PERABOT_HIL_KEEP_NVS"] = "1"
    log, judge = os.path.join(a.run_dir, "vhw_run.log"), os.path.join(a.run_dir, "judge.log")
    for f in (log, judge):
        if os.path.exists(f):
            os.remove(f)
    webots = os.path.join(os.environ["LOCALAPPDATA"], "Programs", "Webots", "msys64", "mingw64", "bin", "webots.exe")
    # fast mode: the bridge paces itself to the wall clock (Webots realtime mode cannot catch up after a slow step)
    cmd = [webots, "--batch", "--mode=fast"] + ([] if a.show else ["--no-rendering", "--minimize"])
    p = subprocess.Popen(cmd + [os.path.join(ROOT, "worlds", a.world)], env=env,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    t0, shown = time.time(), 0
    try:
        while time.time() - t0 < a.timeout:
            time.sleep(1)
            if os.path.exists(log) and not a.quiet:
                text = open(log, encoding="utf8").read()
                print(text[shown:], end="", flush=True)
                shown = len(text)
            if p.poll() is not None:
                break
            if os.path.exists(judge) and re.search(r"ABORT|FINAL:", open(judge, encoding="utf8").read()):
                time.sleep(1.0)
                break
            if os.path.exists(log) and a.until in open(log, encoding="utf8").read():
                time.sleep(2.0)
                break
    finally:
        subprocess.run(["taskkill", "/F", "/T", "/PID", str(p.pid)], capture_output=True)
    if os.path.exists(judge):
        fin = [ln for ln in open(judge, encoding="utf8") if "FINAL" in ln or "ABORT" in ln]
        print("".join(fin) or "judge: no verdict")


if __name__ == "__main__":
    main()
