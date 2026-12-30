"""Talk to the ESP32 test firmware without resetting it.
    python tools/serial_cmd.py [--reset] [--port COM8] [--wait S] KEYS
Sends each key in KEYS (waiting S seconds after each, printing what comes back). --reset restarts the board first."""
import argparse, sys, time
import serial

ap = argparse.ArgumentParser()
ap.add_argument("keys", nargs="?", default="")
ap.add_argument("--port", default="COM8")
ap.add_argument("--wait", type=float, default=2.0)
ap.add_argument("--reset", action="store_true")
a = ap.parse_args()
s = serial.Serial(); s.port = a.port; s.baudrate = 115200; s.dtr = False; s.rts = False; s.timeout = 0.2
s.open()
if a.reset:
    s.setRTS(True); time.sleep(0.1); s.setRTS(False)


def read(sec):
    t = time.time()
    while time.time() - t < sec:
        line = s.readline()
        if line:
            sys.stdout.write(line.decode(errors="replace").rstrip() + "\n")


read(a.wait if (a.reset or not a.keys) else 0.3)
for k in a.keys:
    s.write(k.encode()); read(a.wait)
s.close()
