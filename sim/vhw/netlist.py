"""Convert hardware/electronics/netlist.json into the flat text the virtual electronics read."""
import json


def to_flat(json_path, out_path):
    with open(json_path, encoding="utf8") as f:
        n = json.load(f)
    lines = []
    b = n["battery"]
    extra = " ".join(f"{k}={v}" for k, v in b.items() if k not in
                     ("cells", "capacity_mAh", "r_internal_ohm", "fuse_A", "start_soc") and not k.startswith("_"))
    lines.append(f"battery cells={b['cells']} mah={b['capacity_mAh']} rint={b['r_internal_ohm']} "
                 f"fuse={b['fuse_A']} soc={b['start_soc']} {extra}")
    for name, r in n["rails"].items():
        lines.append(f"rail {name} type={r['type']} vin={r['vin']} set_V={r['set_V']} dropout_V={r['dropout_V']} "
                     f"imax_A={r['imax_A']} eff={r.get('eff', 1.0)} part={r['part'].replace(' ', '_')} "
                     + " ".join(f"{k}={v}" for k, v in r.items() if k in ("cap_uF", "esr_ohm", "module_cap_uF", "response_ms")))
    for name, d in n["devices"].items():
        kv = " ".join(f"{k}={str(v).replace(' ', '_')}" for k, v in d.items())
        lines.append(f"dev {name} {kv}")
    for g, conns in n["gpio"].items():
        lines.append(f"gpio {g} " + " ".join(conns))
    for g, part in n.get("gpio_parts", {}).items():
        kv = []
        if "divider_ohm" in part:
            kv.append("divider=%d,%d" % tuple(part["divider_ohm"]))
        if "pullup_ohm" in part:
            kv.append(f"pullup={part['pullup_ohm']} pullrail={part.get('pullup_rail', '3V3')}")
        lines.append(f"gpiopart {g} " + " ".join(kv))
    for pn, conn in n.get("pcf8574_pins", {}).items():
        lines.append(f"pcf {pn} {conn}")
    with open(out_path, "w", encoding="utf8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    return out_path
