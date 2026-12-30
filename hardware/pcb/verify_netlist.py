"""Cross-check: does every connection on the PCB (design.json, which KiCad's DRC proves the copper follows)
match what the firmware (pins.h) and the simulator (electronics/netlist.json) expect?

For every ESP32 GPIO and every PCF8574 bit it follows the PCB nets (through resistors) to the connector pins
and compares them with the device the netlist says is on that pin. Also checks power, motors and dividers.

    python verify_netlist.py
"""
import json
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
D = json.load(open(os.path.join(HERE, "design.json"), encoding="utf-8"))
N = json.load(open(os.path.join(ROOT, "hardware", "electronics", "netlist.json"), encoding="utf-8"))
PINS_H = open(os.path.join(ROOT, "firmware", "src", "pins.h"), encoding="utf-8").read()
C = {c["ref"]: c for c in D["components"]}

ESP_F = ["VIN", "GND", "13", "12", "14", "27", "26", "25", "33", "32", "35", "34", "39", "36", "EN"]
ESP_R = ["3V3", "GND", "15", "2", "4", "16", "17", "5", "18", "19", "21", "RX0", "TX0", "22", "23"]
PCF = ["P0", "P1", "P2", "P3", "P4", "P5", "P6", "P7", "INT"]
TBL = ["PWMA", "AIN2", "AIN1", "STBY", "BIN1", "BIN2", "PWMB", "GND"]
TBP = ["VM", "VCC", "GND", "A01", "A02", "B02", "B01", "GND2"]


def pname(c, k):
    r = c["ref"]
    return {"U1A": ESP_F, "U1B": ESP_R, "U2": PCF, "U3A": TBL, "U3B": TBP}.get(r, c.get("pinnames") or [str(i + 1) for i in range(9)])[k]


net = {}                                   # net -> [(ref, pin name)]
for c in D["components"]:
    for k, n in enumerate(c["nets"]):
        if n:
            net.setdefault(n, []).append((c["ref"], pname(c, k)))
netof = {(c["ref"], pname(c, k)): n for c in D["components"] for k, n in enumerate(c["nets"]) if n}
errors, ok = [], 0


def reach(start_net, max_r=1):
    """Connector pins on start_net, plus those one resistor away: [(ref, pin, via)]"""
    out = [(r, p, "") for r, p in net[start_net] if r.startswith("J_") or r == "U2I"]
    if max_r:
        for r, p in net[start_net]:
            if r.startswith(("RE", "RG", "RL", "RV")):
                c = C[r]
                other = [n for n in c["nets"] if n != start_net]
                if other:
                    out += [(rr, pp, f"{r} {c['value']}") for rr, pp in net[other[0]] if rr.startswith("J_")]
    return out


def expect(desc, got, want):
    global ok
    if set(want) <= set(got):
        ok += 1
    else:
        errors.append(f"{desc}: expected {sorted(want)}, PCB has {sorted(got)}")


# ---------------------------------------------------------------- ESP32 GPIOs vs netlist.json
DEV = {  # netlist device.pin -> PCB connector pins it must reach
    "sonar_front.ECHO": [("J_SONARF", "ECHO")], "sonar_rear.ECHO": [("J_SONARR", "ECHO")],
    "sonar_left.ECHO": [("J_SONARL", "ECHO")], "sonar_right.ECHO": [("J_SONARRt", "ECHO")],
    "sonar_front.TRIG": [("J_SONARF", "TRIG")], "sonar_rear.TRIG": [("J_SONARR", "TRIG")],
    "sonar_left.TRIG": [("J_SONARL", "TRIG")], "sonar_right.TRIG": [("J_SONARRt", "TRIG")],
    "i2c.SDA": [(j, "SDA") for j in ("J_IMU", "J_ToFL", "J_COLOUR", "J_ToFR", "J_PCFI2C")],
    "i2c.SCL": [(j, "SCL") for j in ("J_IMU", "J_ToFL", "J_COLOUR", "J_ToFR", "J_PCFI2C")],
    "enc_left.DO": [("J_ENCL", "OUT")], "enc_right.DO": [("J_ENCR", "OUT")],
    "btn_start.1": [("J_BACK", "SIG")], "btn_cal.1": [("J_BTN", "CAL")],   # START on BACK SIG since 2026-12-07
    "led_blue.A": [("J_BTN", "BLUE")], "led_green.A": [("J_BTN", "GREEN")],
    "servo.SIG": [("J_SERVO", "SIG")], "backstop.NO": [("J_BTN", "START")],   # IR back-stop on BUTTONS START
}
TB = {"tb6612." + k: k for k in ("PWMA", "AIN1", "AIN2", "BIN1", "BIN2", "PWMB")}
for g, devs in N["gpio"].items():
    ref = "U1A" if g in ESP_F else "U1B"
    n = netof.get((ref, g))
    if not n:
        errors.append(f"GPIO{g}: no PCB net (netlist says {devs})")
        continue
    got = [(r, p) for r, p, _ in reach(n)]
    for d in devs:
        if d in DEV:
            expect(f"GPIO{g} -> {d}", got, DEV[d])
            if d.endswith(".ECHO"):          # echo must come through the 1 k, with a 2.2 k to GND on the ESP side
                vias = [v for r, p, v in reach(n) if (r, p) == DEV[d][0]]
                gnd = [r for r, _ in net[n] if r.startswith("RG") and "GND" in C[r]["nets"] and C[r]["value"] == "2.2k"]
                if not (vias and vias[0].endswith("1k") and gnd):
                    errors.append(f"GPIO{g} echo divider: via {vias}, 2.2k to GND {gnd}")
                else:
                    ok += 1
        elif d in TB:
            expect(f"GPIO{g} -> {d}", [p for r, p in net[n] if r == "U3A"], [TB[d]])
        elif d == "vbat_sense.MID":
            rs = sorted((C[r]["value"], [x for x in C[r]["nets"] if x != n][0]) for r, _ in net[n] if r.startswith("RV"))
            expect(f"GPIO{g} battery divider", rs, [("10k", "VBAT"), ("3.3k", "GND")])
        else:
            errors.append(f"GPIO{g}: netlist device {d} not checked")

# pins.h agrees with the netlist?
PH = {"BTN_CAL": "btn_cal.1", "LED_BLUE": "led_blue.A", "PWMA": "tb6612.PWMA", "SCL": "i2c.SCL", "SDA": "i2c.SDA",
      "BTN_START": "btn_start.1", "LED_GREEN": "led_green.A", "SERVO": "servo.SIG", "AIN2": "tb6612.AIN2",
      "AIN1": "tb6612.AIN1", "BIN1": "tb6612.BIN1", "BIN2": "tb6612.BIN2", "PWMB": "tb6612.PWMB", "VBAT": "vbat_sense.MID",
      "ENC_R": "enc_right.DO", "ENC_L": "enc_left.DO", "BACKSTOP": "backstop.NO", "TRIG_LR": "sonar_left.TRIG",
      "TRIG_FR": "sonar_front.TRIG", "ECHO_FRONT": "sonar_front.ECHO", "ECHO_REAR": "sonar_rear.ECHO",
      "ECHO_LEFT": "sonar_left.ECHO", "ECHO_RIGHT": "sonar_right.ECHO"}
ns = PINS_H[PINS_H.index("namespace pins"):PINS_H.index("}  // namespace pins")]
for name, g in re.findall(r"(\w+) = (\d+)", ns):
    d = PH.get(name)
    if d is None:
        continue
    if d in N["gpio"].get(g, []):
        ok += 1
    else:
        errors.append(f"pins.h {name}={g} but netlist GPIO{g} = {N['gpio'].get(g)}")

# ---------------------------------------------------------------- PCF8574 bits
PCFDEV = {"tof_right.XSHUT": [("J_ToFR", "XSHUT")], "led_red.K": [("J_BTN", "RED-K")]}
for k in range(1, 7):
    PCFDEV[f"line.OUT{k}"] = [("J_LINE", str(k))]
for p, d in N["pcf8574_pins"].items():
    n = netof.get(("U2", p))
    got = [(r, pp) for r, pp, _ in reach(n)] if n else []
    expect(f"PCF {p} -> {d}", got, PCFDEV[d])
    if d.startswith("line."):
        vias = [v for r, pp, v in reach(n) if (r, pp) == PCFDEV[d][0]]
        if vias == ["RL" + d[-1] + " 2.2k"] or (vias and vias[0].endswith("2.2k")):
            ok += 1
        else:
            errors.append(f"PCF {p}: line link {vias}")
pcf = PINS_H[PINS_H.index("namespace pcfpin"):]
xs, led, l0 = (int(re.search(rf"{k} = (\d+)", pcf).group(1)) for k in ("XSHUT_R", "LED_RED", "LINE0"))
expect("pins.h PCF bits", [N["pcf8574_pins"][f"P{xs}"], N["pcf8574_pins"][f"P{led}"], N["pcf8574_pins"][f"P{l0}"]],
       ["tof_right.XSHUT", "led_red.K", "line.OUT1"])

# ---------------------------------------------------------------- power, motors, supplies of every connector
def on(n, *pins):
    pins = [(r, n if (r.startswith("W_") and p == "1") else p) for r, p in pins]
    expect(f"net {n}", net.get(n, []), pins)


on("VBAT", ("U3B", "VM"), ("W_VBAT", "1"))
on("5V", ("U1A", "VIN"), ("U3B", "VCC"), ("U3A", "STBY"), ("J_LINE", "5V"), ("W_5VA", "1"),
   *[(j, "5V") for j in ("J_SONARF", "J_SONARR", "J_SONARL", "J_SONARRt")])
on("3V3", ("U1B", "3V3"), ("J_BTN", "3V3"), ("J_ENCL", "3V3"), ("J_ENCR", "3V3"),
   *[(j, "3V3") for j in ("J_IMU", "J_ToFL", "J_COLOUR", "J_ToFR", "J_PCFI2C")])
on("5V5", ("J_SERVO", "5V5"), ("W_5V5", "1"))
on("GND", ("U1A", "GND"), ("U1B", "GND"), ("U3A", "GND"), ("U3B", "GND"), ("W_GNDP", "1"), ("W_GNDS", "1"), ("W_GND1", "1"),
   *[(j, "GND") for j in ("J_IMU", "J_ToFL", "J_COLOUR", "J_ToFR", "J_PCFI2C", "J_ENCL", "J_ENCR", "J_SONARF", "J_SONARR",
                          "J_SONARL", "J_SONARRt", "J_LINE", "J_BTN", "J_SERVO", "J_BACK")])
for m, pad in (("A01", "W_A01"), ("A02", "W_A02"), ("B02", "W_B02"), ("B01", "W_B01")):
    on(f"MOTOR {m}", ("U3B", m), (pad, "1"))
expect("C1 across VBAT/GND", sorted(C["C1"]["nets"]), ["GND", "VBAT"])
# no supply pin of a module left floating
for ref, pins in (("U1A", ["VIN", "GND"]), ("U1B", ["3V3", "GND"]), ("U3A", ["STBY", "GND"]), ("U3B", ["VM", "VCC", "GND"])):
    for p in pins:
        if (ref, p) not in netof:
            errors.append(f"{ref} {p} not connected")

print(f"{ok} checks passed, {len(errors)} problems")
for e in errors:
    print("  PROBLEM:", e)
