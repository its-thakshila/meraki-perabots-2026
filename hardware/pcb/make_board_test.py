"""Multimeter checklist for the v3 PCB, from its own net list (design.json): rail shorts, then every net's pins.
    python make_board_test.py -> out/board_test.html"""
import html, json, os
HERE = os.path.dirname(os.path.abspath(__file__))
D = json.load(open(os.path.join(HERE, "design.json"), encoding="utf-8"))
NAMES = {"U1A": "ESP32 socket (VIN row)", "U1B": "ESP32 socket (3V3 row)", "U2": "PCF8574", "U3A": "TB6612 logic", "U3B": "TB6612 power"}
ESP_F = ["VIN", "GND", "13", "12", "14", "27", "26", "25", "33", "32", "35", "34", "39", "36", "EN"]
ESP_R = ["3V3", "GND", "15", "2", "4", "16", "17", "5", "18", "19", "21", "RX0", "TX0", "22", "23"]
PCF = ["P0", "P1", "P2", "P3", "P4", "P5", "P6", "P7", "INT"]
TBL = ["PWMA", "AIN2", "AIN1", "STBY", "BIN1", "BIN2", "PWMB", "GND"]
TBP = ["VM", "VCC", "GND", "A01", "A02", "B02", "B01", "GND"]


def pin_name(c, k):
    r = c["ref"]
    if r == "U1A": return f"ESP32 {ESP_F[k]}"
    if r == "U1B": return f"ESP32 {ESP_R[k]}"
    if r == "U2": return f"PCF8574 {PCF[k]}"
    if r == "U3A": return f"TB6612 {TBL[k]}"
    if r == "U3B": return f"TB6612 {TBP[k]}"
    if c["fp"].startswith("PinHeader"): return f"{c.get('label', r)} {c['pinnames'][k]}"
    if c["fp"].startswith("SolderWire"): return f"pad '{c['value']}'"
    return f"{r} ({c['value']}) leg {k + 1}"


nets = {}
for c in D["components"]:
    for k, n in enumerate(c["nets"]):
        if n:
            nets.setdefault(n, []).append(pin_name(c, k))
rails = ["GND", "3V3", "5V", "5V5", "VBAT"]
rows = []
ck = lambda i, t: rows.append(f'<label class="ck"><input type="checkbox" id="{html.escape(i)}"><span>{t}</span></label>')
rows.append("<h2>A. No shorts between the power rails</h2><p>Beep mode, ESP32 and TB6612 NOT plugged in. Each pair must stay silent "
            "(a short beep that stops is fine where a big capacitor charges).</p>")
for i, a in enumerate(rails):
    for b in rails[i + 1:]:
        ck(f"s-{a}-{b}", f"<b>{a}</b> ({html.escape(nets[a][0])}) to <b>{b}</b> ({html.escape(nets[b][0])}): <b>no beep</b>")
rows.append("<h2>B. Every connection is there</h2><p>One probe on the first point, touch each of the others: <b>beep</b> on every one. "
            "Resistor legs: only the leg named.</p>")
for n in sorted(nets, key=lambda n: (n not in rails, n)):
    p = nets[n]
    if len(p) < 2:
        continue
    ck(f"n-{n}", f"<b>{html.escape(n)}</b>: from <code>{html.escape(p[0])}</code> to " + ", ".join(f"<code>{html.escape(q)}</code>" for q in p[1:]))
rows.append("<h2>C. Resistor values</h2><p>Resistance mode, in place (can read a little low).</p>")
for c in D["components"]:
    if c["fp"].startswith("R_"):
        ck(f"r-{c['ref']}", f"<b>{c['ref']}</b> {c['value']}: between {html.escape(c['nets'][0])} and {html.escape(c['nets'][1])}")
page = f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>PeraBot PCB Test</title><style>
:root{{--bg:#f5f6f4;--fg:#1d2320;--mut:#5f6a64;--card:#fff;--line:#d9dfdb;--acc:#2f7d4f}}
@media (prefers-color-scheme:dark){{:root{{--bg:#141816;--fg:#e3e8e5;--mut:#98a39d;--card:#1c211f;--line:#2e3532;--acc:#5fbf86}}}}
body{{margin:0;background:var(--bg);color:var(--fg);font:15px/1.5 system-ui,Segoe UI,sans-serif;padding:20px max(16px,4vw) 60px}}
h1{{font-size:24px;margin:0 0 6px}}h2{{font-size:18px;margin:26px 0 6px}}p{{color:var(--mut);max-width:75ch;margin:4px 0 10px}}
code{{font:13px Consolas,monospace;background:var(--card);border:1px solid var(--line);border-radius:4px;padding:0 4px}}
.ck{{display:flex;gap:10px;align-items:flex-start;background:var(--card);border:1px solid var(--line);border-radius:6px;padding:7px 10px;margin:5px 0}}
.ck input{{margin-top:4px;width:17px;height:17px;accent-color:var(--acc)}}.ck:has(input:checked){{opacity:.55}}
</style></head><body><h1>PeraBot main board v3 (PCB): multimeter test</h1>
<p>Names are the ones printed on the board next to each connector. Do part A before anything is powered.</p>
{''.join(rows)}
<script>const K="perabot-pcbtest-v3";let s={{}};try{{s=JSON.parse(localStorage.getItem(K)||"{{}}")}}catch(e){{}}
document.querySelectorAll("input").forEach(c=>{{c.checked=!!s[c.id];c.onchange=()=>{{s[c.id]=c.checked;try{{localStorage.setItem(K,JSON.stringify(s))}}catch(e){{}}}}}});</script>
</body></html>"""
open(os.path.join(HERE, "out", "board_test.html"), "w", encoding="utf-8").write(page)
print(len(nets), "nets ->", "out/board_test.html")
