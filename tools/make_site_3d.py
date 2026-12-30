"""Build the website's 3-D robot showcase (docs/robot3d.html).

    python tools/make_site_3d.py

Reads the tessellated assembly that hardware/assembly/make_robot_3d.py wrote into
hardware/assembly/out/robot_3d.html and writes a presentation-only viewer: a hidden-line
3-D sketch (light lines on the dark page) that turns slowly on its
own, with no drag or zoom. Buttons switch the three gripper poses.

Also writes docs/gripper3d.html (the gripper alone, two poses) and docs/pcb3d.html (the main
circuit board, exported with KiCad's own 3-D part models; needs KiCad 10 installed)."""
import json
import math
import os
import struct
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "hardware", "assembly", "out", "robot_3d.html")
OUT = os.path.join(ROOT, "docs", "robot3d.html")
SKIP = ("reserved space",)

HTML = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot 3D model</title>
<style>
:root{color-scheme:dark;--fg:#eceef8;--line:#2f3352;--chip:#171a2ed9;--on:#e3b55a;--onfg:#1a1405}
html,body{margin:0;height:100%;overflow:hidden;background:transparent;font:14px/1.4 Inter,system-ui,sans-serif;color:var(--fg)}
canvas{display:block;pointer-events:none}
.bar{position:absolute;left:0;right:0;bottom:0;height:var(--barh);display:flex;gap:6px;flex-wrap:wrap;align-content:center;justify-content:center;padding:0 12px;box-sizing:border-box}
:root{--barh:60px}
button{font:500 13px Inter,system-ui,sans-serif;padding:7px 13px;border-radius:999px;border:1px solid var(--line);background:var(--chip);color:var(--fg);cursor:pointer;backdrop-filter:blur(6px)}
button.on{background:var(--on);color:var(--onfg);border-color:var(--on)}
</style></head><body>
<div class="bar" id="bar"></div>
<script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
<script>
const D = __DATA__;
const ren = new THREE.WebGLRenderer({ antialias: true, alpha: true });
const BAR = () => innerWidth < 420 ? 52 : 60, H = () => Math.max(120, innerHeight - BAR());   // the pose buttons get their own strip below the model
ren.setPixelRatio(Math.min(devicePixelRatio, 2)); ren.setSize(innerWidth, H());
document.body.appendChild(ren.domElement);
const scene = new THREE.Scene();
const cam = new THREE.PerspectiveCamera(30, innerWidth / H(), 1, 5000);

// Hidden-line sketch: every part is an invisible depth "mask" (hides the lines behind it)
// plus its outline edges. Small hardware is drawn fainter so the main shapes read first.
const mask = new THREE.MeshBasicMaterial({ colorWrite: false, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1, side: THREE.DoubleSide });
const mainLine = new THREE.LineBasicMaterial({ color: 0xeef0fa, transparent: true, opacity: 0.95 });
const fineLine = new THREE.LineBasicMaterial({ color: 0xeef0fa, transparent: true, opacity: 0.35 });
const accentLine = new THREE.LineBasicMaterial({ color: 0xe3b55a, transparent: true, opacity: 1 });
const FINE = /bolt|nut|screw|spacer|stud|washer|shim|pin \d|pin head|hinge pin|lead$|wire pad|resistor|header|socket|plug|crystal/;

const root = new THREE.Group(); root.rotation.x = 0; scene.add(root);
const posed = [];
for (const p of D) {
  let idx = p.i;
  if (/^battery holder/.test(p.n)) {                             // the real holder is an open tray: drop its lid
    let zmax = -1e9; for (let k = 2; k < p.v.length; k += 3) zmax = Math.max(zmax, p.v[k]);
    const top = v => p.v[3 * v + 2] > zmax - 0.01;
    idx = []; for (let k = 0; k < p.i.length; k += 3) if (!(top(p.i[k]) && top(p.i[k + 1]) && top(p.i[k + 2]))) idx.push(p.i[k], p.i[k + 1], p.i[k + 2]);
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(p.v, 3)); g.setIndex(idx);
  const grp = new THREE.Group(); grp.rotation.x = -Math.PI / 2;  // robot z up -> three y up
  grp.add(new THREE.Mesh(g, mask));
  const mat = /game piece/.test(p.n) ? accentLine : FINE.test(p.n) ? fineLine : mainLine;
  grp.add(new THREE.LineSegments(new THREE.EdgesGeometry(g, 28), mat));
  if (p.pose) { grp.userData.pose = p.pose; posed.push(grp); }
  root.add(grp);
}
// floor line under the robot
const ring = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.CircleGeometry(118, 72)), fineLine);
ring.rotation.x = -Math.PI / 2; scene.add(ring);

const poses = [["stow", "Folded (obstacles & maze)", "Folded"], ["down", "Reaching for a piece", "Reaching"], ["carry", "Carrying a piece", "Carrying"]];
const bar = document.getElementById("bar");
function setPose(k) {
  for (const m of posed) m.visible = m.userData.pose === k;
  bar.querySelectorAll("button").forEach(b => b.classList.toggle("on", b.dataset.p === k));
}
for (const [k, t, short] of poses) { const b = document.createElement("button"); b.dataset.p = k; b.dataset.l = t; b.dataset.s = short; b.onclick = () => setPose(k); bar.appendChild(b); }
function labels() { bar.style.height = BAR() + "px"; bar.querySelectorAll("button").forEach(b => b.textContent = innerWidth < 520 ? b.dataset.s : b.dataset.l); }
labels();
setPose("stow");

const target = new THREE.Vector3(0, 95, 0);
function frame() { const k = innerWidth / H() < 1 ? 1.5 : 1; cam.position.set(0, 170 * k, 430 * k); cam.lookAt(target); }
frame();
addEventListener("resize", () => { cam.aspect = innerWidth / H(); cam.updateProjectionMatrix(); ren.setSize(innerWidth, H()); frame(); labels(); });
const reduce = matchMedia("(prefers-reduced-motion: reduce)").matches;
let last = performance.now(), angle = -0.6;
(function loop(t) {
  requestAnimationFrame(loop);
  const dt = Math.min(((t || last) - last) / 1000, 0.1); last = t || last;
  if (!reduce) angle += dt * 0.35;                               // one full turn in about 18 s
  root.rotation.y = angle;
  ren.render(scene, cam);
})();
</script></body></html>
"""


GRIP_HTML = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Gripper 3D sketch</title>
<style>
:root{color-scheme:dark;--fg:#eceef8;--mut:#a3a8c2}
html,body{margin:0;height:100%;overflow:hidden;background:transparent;font:14px/1.4 Inter,system-ui,sans-serif;color:var(--fg)}
canvas{display:block;position:absolute;inset:0;pointer-events:none}
.lab{position:absolute;text-align:center;pointer-events:none}
.lab b{display:block;font-weight:600;font-size:14px}.lab span{color:var(--mut);font-size:12.5px}
</style></head><body>
<div id="labs"></div>
<script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
<script>
const D = __DATA__;
const ren = new THREE.WebGLRenderer({ antialias: true, alpha: true });
ren.setPixelRatio(Math.min(devicePixelRatio, 2)); ren.setSize(innerWidth, innerHeight); ren.setScissorTest(true);
document.body.appendChild(ren.domElement);

const mask = new THREE.MeshBasicMaterial({ colorWrite: false, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1, side: THREE.DoubleSide });
const ink = new THREE.LineBasicMaterial({ transparent: true, opacity: 0.95 });
const faint = new THREE.LineBasicMaterial({ transparent: true, opacity: 0.35 });
const gold = new THREE.LineBasicMaterial();
ink.color.set(0xeef0fa); faint.color.set(0xeef0fa); gold.color.set(0xe3b55a);

// geometry once; each pose panel gets its own meshes that share it
const geo = D.map(p => { const g = new THREE.BufferGeometry(); g.setAttribute("position", new THREE.Float32BufferAttribute(p.v, 3)); g.setIndex(p.i);
  return { p, g, e: new THREE.EdgesGeometry(g, 28) }; });
const box = new THREE.Box3();
for (const { g } of geo) { g.computeBoundingBox(); box.union(g.boundingBox); }
const ctr = box.getCenter(new THREE.Vector3());                 // robot frame (z up)

const POSES = [["stow", "Folded", "servo wound fully: upright, out of the way"],
               ["carry", "Carrying", "tendon pulled: jaws closed, piece lifted"]];
const panels = POSES.map(([k, title, note]) => {
  const scene = new THREE.Scene(), pivot = new THREE.Group(), body = new THREE.Group();
  body.rotation.x = -Math.PI / 2;
  for (const { p, g, e } of geo) {
    if (p.pose && p.pose !== k) continue;
    body.add(new THREE.Mesh(g, mask));
    body.add(new THREE.LineSegments(e, /game piece/.test(p.n) ? gold : /pin$|spring_anchor/.test(p.n) ? faint : ink));
  }
  const bb = new THREE.Box3().setFromObject(body), c = bb.getCenter(new THREE.Vector3());
  body.position.sub(c);                                          // centre this pose on its pivot
  const radius = bb.getSize(new THREE.Vector3()).length() / 2;
  pivot.add(body); scene.add(pivot);
  const cam = new THREE.PerspectiveCamera(28, 1, 1, 3000);
  const lab = document.createElement("div"); lab.className = "lab"; lab.innerHTML = `<b>${title}</b><span>${note}</span>`;
  document.getElementById("labs").appendChild(lab);
  return { scene, pivot, cam, lab, radius };
});

function layout() {
  const W = innerWidth, Hh = innerHeight, stack = W < 560;
  const n = panels.length, LAB = 46;
  panels.forEach((P, i) => {
    const w = stack ? W : W / n, h = stack ? Hh / n : Hh;
    const x = stack ? 0 : i * w, y = stack ? i * h : 0;
    P.vp = [x, Hh - y - h + LAB, w, h - LAB];                     // viewport (GL origin bottom-left), label strip below
    P.cam.aspect = w / (h - LAB); P.cam.updateProjectionMatrix();
    const fov = THREE.MathUtils.degToRad(P.cam.fov) / 2, fit = Math.min(1, P.cam.aspect);
    const d = P.radius / Math.sin(fov) / fit * 0.8;               // the whole pose fits its panel
    P.cam.position.set(-d * 0.62, d * 0.38, d * 0.69); P.cam.lookAt(0, 0, 0);
    Object.assign(P.lab.style, { left: x + "px", width: w + "px", top: (y + h - LAB) + "px" });
  });
}
layout();
addEventListener("resize", () => { ren.setSize(innerWidth, innerHeight); layout(); });
const reduce = matchMedia("(prefers-reduced-motion: reduce)").matches;
const t0 = performance.now();
(function loop(t) {
  requestAnimationFrame(loop);
  const s = reduce ? 0 : ((t || t0) - t0) / 1000;
  ren.clear();
  for (const P of panels) {
    P.pivot.rotation.y = 0.45 * Math.sin(s * 0.5);              // gentle sway, so the 3D shape reads
    ren.setViewport(...P.vp); ren.setScissor(...P.vp); ren.render(P.scene, P.cam);
  }
})();
</script></body></html>
"""
GRIP_OUT = os.path.join(ROOT, "docs", "gripper3d.html")


PCB_HTML = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Main board 3D sketch</title>
<style>
:root{color-scheme:dark;--fg:#eceef8;--mut:#a3a8c2}
html,body{margin:0;height:100%;overflow:hidden;background:transparent;font:14px/1.4 Inter,system-ui,sans-serif;color:var(--fg)}
canvas{display:block;pointer-events:none}
.lab{position:absolute;left:0;right:0;bottom:10px;text-align:center;font-size:12.5px;color:var(--mut);pointer-events:none;transition:opacity .4s}
.lab b{color:var(--fg);font-weight:600}
</style></head><body>
<div class="lab" id="lab"></div>
<script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
<script>
const D = __DATA__;
const ren = new THREE.WebGLRenderer({ antialias: true, alpha: true });
ren.setPixelRatio(Math.min(devicePixelRatio, 2)); ren.setSize(innerWidth, innerHeight);
document.body.appendChild(ren.domElement);
const scene = new THREE.Scene();
const cam = new THREE.PerspectiveCamera(28, innerWidth / innerHeight, 1, 3000);

// Same hidden-line sketch as the robot: invisible depth masks plus outline edges.
// The parts are in ink; the copper on the underside (traces and pads) is in gold.
const mask = new THREE.MeshBasicMaterial({ colorWrite: false, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1, side: THREE.DoubleSide });
const ink = new THREE.LineBasicMaterial({ transparent: true, opacity: 0.95 });
const faint = new THREE.LineBasicMaterial({ transparent: true, opacity: 0.45 });
const gold = new THREE.LineBasicMaterial({ transparent: true, opacity: 0.95 });
ink.color.set(0xeef0fa); faint.color.set(0xeef0fa); gold.color.set(0xe3b55a);

const root = new THREE.Group(); scene.add(root);
for (const p of D.parts) {
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(p.v, 3)); g.setIndex(p.i);
  root.add(new THREE.Mesh(g, mask));
  root.add(new THREE.LineSegments(new THREE.EdgesGeometry(g, 28), p.fine ? faint : ink));
}
const cu = new THREE.BufferGeometry();
cu.setAttribute("position", new THREE.Float32BufferAttribute(D.copper, 3));
root.add(new THREE.LineSegments(cu, gold));

const R = D.radius, lab = document.getElementById("lab");
const TOP = "<b>Top</b> · sockets for the ESP32 and motor driver, a connector for every sensor";
const BOT = "<b>Underside</b> · the copper traces, all on one layer";
let side = "";
function place(yaw, pitch) {
  const fov = THREE.MathUtils.degToRad(cam.fov) / 2, fit = Math.min(1, cam.aspect);
  const d = R / Math.sin(fov) / fit * 0.9;
  cam.position.set(d * Math.cos(pitch) * Math.sin(yaw), d * Math.sin(pitch), d * Math.cos(pitch) * Math.cos(yaw));
  cam.lookAt(0, 0, 0);
  const s = pitch >= 0 ? TOP : BOT;
  if (s !== side) { side = s; lab.innerHTML = s; }
}
addEventListener("resize", () => { cam.aspect = innerWidth / innerHeight; cam.updateProjectionMatrix(); ren.setSize(innerWidth, innerHeight); });
const reduce = matchMedia("(prefers-reduced-motion: reduce)").matches;
const t0 = performance.now();
(function loop(t) {
  requestAnimationFrame(loop);
  const s = reduce ? 0 : ((t || t0) - t0) / 1000;
  // turns slowly, and every half minute tips over to show the copper underneath
  place(0.5 + s * 0.3, 0.12 + 0.72 * Math.cos(s * 2 * Math.PI / 30));
  ren.render(scene, cam);
})();
</script></body></html>
"""
PCB_OUT = os.path.join(ROOT, "docs", "pcb3d.html")
PCB_SRC = os.path.join(ROOT, "hardware", "pcb", "out", "perabot_main.kicad_pcb")
KICAD_CLI = os.path.join(os.environ.get("LOCALAPPDATA", ""), "Programs", "KiCad", "10.0", "bin", "kicad-cli.exe")
FINE_PCB = ("PinHeader", "R_Axial")          # small parts drawn fainter, so the board and sockets read first


def _glb(path):
    """Minimal GLB reader: yields (node name, mesh name, world-space vertices, triangle indices)."""
    import numpy as np
    b = open(path, "rb").read()
    n = struct.unpack("<I", b[12:16])[0]
    J, B = json.loads(b[20:20 + n]), b[20 + n + 8:]

    def acc(i):
        a = J["accessors"][i]; bv = J["bufferViews"][a["bufferView"]]
        k = {"SCALAR": 1, "VEC3": 3}[a["type"]]
        dt = {5126: np.float32, 5125: np.uint32, 5123: np.uint16}[a["componentType"]]
        arr = np.frombuffer(B, dt, a["count"] * k, bv.get("byteOffset", 0) + a.get("byteOffset", 0))
        return arr.reshape(-1, k) if k > 1 else arr

    def mat(node):
        if "matrix" in node:
            return np.array(node["matrix"], float).reshape(4, 4).T
        x, y, z, w = node.get("rotation", (0, 0, 0, 1))
        r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        m = np.eye(4); m[:3, :3] = r * np.array(node.get("scale", (1, 1, 1)))
        m[:3, 3] = node.get("translation", (0, 0, 0))
        return m

    def walk(i, parent, name):
        node = J["nodes"][i]; m = parent @ mat(node); name = node.get("name", name)
        if "mesh" in node:
            mesh = J["meshes"][node["mesh"]]; vs, ix, off = [], [], 0
            for pr in mesh["primitives"]:
                v = acc(pr["attributes"]["POSITION"]).astype(float)
                vs.append(v @ m[:3, :3].T + m[:3, 3]); ix.append(acc(pr["indices"]).astype(np.int64) + off); off += len(v)
            yield name, mesh.get("name", ""), np.vstack(vs), np.concatenate(ix)
        for c in node.get("children", []):
            yield from walk(c, m, name)

    for r in J["scenes"][J.get("scene", 0)]["nodes"]:
        yield from walk(r, np.eye(4), "")


def pcb3d():
    import numpy as np
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from make_site_figures import sexp, kids, kid
    with tempfile.TemporaryDirectory() as tmp:
        glb = os.path.join(tmp, "board.glb")
        subprocess.run([KICAD_CLI, "pcb", "export", "glb", "-f", "--subst-models", "-o", glb, PCB_SRC],
                       check=True, capture_output=True)
        meshes = list(_glb(glb))
    allv = np.vstack([v for *_, v, _ in meshes]) * 1000.0                      # metres -> mm
    board = [v for _, mn, v, _ in meshes if mn.endswith("_PCB")][0] * 1000.0
    lo, hi = board.min(0), board.max(0)
    c = np.array([(lo[0] + hi[0]) / 2, 0.0, (lo[2] + hi[2]) / 2])
    parts = []
    for node, mn, v, ix in meshes:
        q = np.round((v * 1000.0 - c) * 100).astype(np.int64)                  # 0.01 mm grid, merge duplicates
        uq, inv = np.unique(q, axis=0, return_inverse=True)
        tri = inv.reshape(-1)[ix].reshape(-1, 3)
        tri = tri[(tri[:, 0] != tri[:, 1]) & (tri[:, 1] != tri[:, 2]) & (tri[:, 0] != tri[:, 2])]
        parts.append({"n": node or mn, "fine": any(k in mn for k in FINE_PCB),
                      "v": (uq / 100.0).round(2).ravel().tolist(), "i": tri.ravel().tolist()})
    # copper on the underside, from the board file: trace centre lines and pad outlines
    pcb = sexp(open(PCB_SRC, encoding="utf-8").read())
    y = round(lo[1] - 0.04, 2)
    P = lambda x, z: [round(x - c[0], 2), y, round(z - c[2], 2)]
    cu = []
    for seg in kids(pcb, "segment"):
        cu += P(*map(float, kid(seg, "start")[1:3])) + P(*map(float, kid(seg, "end")[1:3]))
    for fp in kids(pcb, "footprint"):
        at = kid(fp, "at"); fx, fy = float(at[1]), float(at[2]); fr = float(at[3]) if len(at) > 3 else 0.0
        co, si = math.cos(math.radians(fr)), math.sin(math.radians(fr))
        for pad in kids(fp, "pad"):
            pa = kid(pad, "at"); px, py = float(pa[1]), float(pa[2])
            ax, ay = fx + px * co + py * si, fy - px * si + py * co
            r = min(float(v) for v in kid(pad, "size")[1:3]) / 2
            ring = [(ax + r * math.cos(k * math.pi / 8), ay + r * math.sin(k * math.pi / 8)) for k in range(17)]
            for (a1, b1), (a2, b2) in zip(ring, ring[1:]):
                cu += P(a1, b1) + P(a2, b2)
    radius = float(np.linalg.norm(allv.max(0) - allv.min(0)) / 2)
    data = {"parts": parts, "copper": cu, "radius": round(radius, 1)}
    open(PCB_OUT, "w", encoding="utf-8").write(PCB_HTML.replace("__DATA__", json.dumps(data, separators=(",", ":"))))
    print(f"{len(parts)} parts, {len(cu) // 6} copper lines -> {os.path.relpath(PCB_OUT, ROOT)} "
          f"({os.path.getsize(PCB_OUT) / 1e6:.2f} MB)")


def main():
    s = open(SRC, encoding="utf-8").read()
    i = s.index("const D = ") + len("const D = ")
    j = s.index(";\nconst scene", i)
    data = json.loads(s[i:j])
    parts = [{"n": p["n"], "c": p["c"], "pose": p["pose"], "v": p["v"], "i": p["i"]}
             for p in data["parts"] if not any(k in p["n"] for k in SKIP)]
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    open(OUT, "w", encoding="utf-8").write(HTML.replace("__DATA__", json.dumps(parts, separators=(",", ":"))))
    print(f"{len(parts)} parts -> {os.path.relpath(OUT, ROOT)} ({os.path.getsize(OUT) / 1e6:.1f} MB)")
    # the gripper on its own (its printed parts, servo, spool, IR module) and the game piece
    grip = [{"n": p["n"], "pose": p["pose"], "v": p["v"], "i": p["i"]}
            for p in data["parts"] if p["group"] in ("gripper", "piece")]
    open(GRIP_OUT, "w", encoding="utf-8").write(GRIP_HTML.replace("__DATA__", json.dumps(grip, separators=(",", ":"))))
    print(f"{len(grip)} parts -> {os.path.relpath(GRIP_OUT, ROOT)} ({os.path.getsize(GRIP_OUT) / 1e6:.2f} MB)")
    pcb3d()


if __name__ == "__main__":
    main()
