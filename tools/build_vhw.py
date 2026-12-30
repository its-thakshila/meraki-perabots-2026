"""Build the firmware against the virtual electronics: controllers/perabot_vhw/perabot_fw.exe

    python tools/build_vhw.py

The firmware sources (firmware/src, firmware/lib) are the same files you flash to the
ESP32; sim/vhw replaces the Arduino core, Wire and Preferences with virtual parts."""
import glob
import os
import shutil
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main():
    # prefer the MinGW toolchain bundled with Webots (always present where Webots runs)
    webots_bin = os.path.join(os.environ.get("LOCALAPPDATA", ""), "Programs", "Webots", "msys64", "mingw64", "bin")
    gxx = os.path.join(webots_bin, "g++.exe")
    if os.path.exists(gxx):
        os.environ["PATH"] = webots_bin + os.pathsep + os.environ.get("PATH", "")
    else:
        gxx = shutil.which("g++")
    if not gxx:
        sys.exit("g++ not found (install Webots, or MSYS2 with g++)")
    src = (glob.glob(os.path.join(ROOT, "firmware", "src", "*.cpp")) +
           glob.glob(os.path.join(ROOT, "firmware", "lib", "*", "*.cpp")) +
           glob.glob(os.path.join(ROOT, "sim", "vhw", "*.cpp")))
    inc = [os.path.join(ROOT, "sim", "vhw"), os.path.join(ROOT, "firmware", "src")] + \
          [d for d in glob.glob(os.path.join(ROOT, "firmware", "lib", "*")) if os.path.isdir(d)]
    out = os.path.join(ROOT, "controllers", "perabot_vhw", "perabot_fw.exe")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    cmd = [gxx, "-std=c++17", "-O2", "-static", "-Wall", "-Wno-unused-function", "-DVHW_SIM=1"]
    cmd += [f"-I{d}" for d in inc] + src + ["-o", out]
    print("building", os.path.relpath(out, ROOT), "from", len(src), "files")
    r = subprocess.run(cmd)
    if r.returncode:
        sys.exit(r.returncode)
    print("ok")


if __name__ == "__main__":
    main()
