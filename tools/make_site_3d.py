"""Build the website's 3-D robot showcase (docs/robot3d.html).

    python tools/make_site_3d.py

Reads the tessellated assembly that hardware/assembly/make_robot_3d.py wrote into
hardware/assembly/out/robot_3d.html and writes a presentation-only viewer: a hidden-line
3-D sketch (light lines on dark pages, dark lines on light pages) that turns slowly on its
own, with no drag or zoom. Buttons switch the three gripper poses."""
import json
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "hardware", "assembly", "out", "robot_3d.html")
OUT = os.path.join(ROOT, "docs", "robot3d.html")
SKIP = ("reserved space",)

HTML = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot 3D model</title>
<style>
:root{--fg:#14172b;--line:#d9d6cc;--chip:#ffffffd9;--on:#1b2350;--onfg:#fff}
@media (prefers-color-scheme:dark){:root{--fg:#eceef8;--line:#2f3352;--chip:#171a2ed9;--on:#e3b55a;--onfg:#1a1405}}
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
const dark = matchMedia("(prefers-color-scheme: dark)");
const INK = { dark: [0xeef0fa, 0xe3b55a], light: [0x14172b, 0xb07d1e] };
const mask = new THREE.MeshBasicMaterial({ colorWrite: false, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1, side: THREE.DoubleSide });
const mainLine = new THREE.LineBasicMaterial({ transparent: true, opacity: 0.95 });
const fineLine = new THREE.LineBasicMaterial({ transparent: true, opacity: 0.35 });
const accentLine = new THREE.LineBasicMaterial({ transparent: true, opacity: 1 });
function theme() { const [ink, acc] = dark.matches ? INK.dark : INK.light;
  mainLine.color.set(ink); fineLine.color.set(ink); accentLine.color.set(acc); }
theme(); dark.addEventListener ? dark.addEventListener("change", theme) : dark.addListener(theme);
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
:root{--fg:#14172b;--mut:#5b6075}
@media (prefers-color-scheme:dark){:root{--fg:#eceef8;--mut:#a3a8c2}}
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

const dark = matchMedia("(prefers-color-scheme: dark)");
const mask = new THREE.MeshBasicMaterial({ colorWrite: false, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1, side: THREE.DoubleSide });
const ink = new THREE.LineBasicMaterial({ transparent: true, opacity: 0.95 });
const faint = new THREE.LineBasicMaterial({ transparent: true, opacity: 0.35 });
const gold = new THREE.LineBasicMaterial();
function theme() { ink.color.set(dark.matches ? 0xeef0fa : 0x14172b); faint.color.set(ink.color);
  gold.color.set(dark.matches ? 0xe3b55a : 0xb07d1e); }
theme(); dark.addEventListener ? dark.addEventListener("change", theme) : dark.addListener(theme);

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


if __name__ == "__main__":
    main()
