"""Regenerate every gripper design file from gripper_model.py.

    python make_outputs.py            (needs cadquery, matplotlib: pip install -r requirements.txt)

Writes:
  step/   one STEP per part + assembly_down.step, assembly_stow.step
  stl/    one STL per printed part (print orientation notes in the design document)
  drawings/  D01..D06 dimensioned drawings (PDF vector + PNG preview)
  calc/   calc_results.json, grip_vs_mass.csv
"""

import json
import math
import os

import cadquery as cq
from cadquery import Vector
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Arc, Circle, Rectangle, Polygon

import gripper_model as g

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = {k: os.path.join(HERE, k) for k in ("step", "stl", "drawings", "calc")}
for d in OUT.values():
    os.makedirs(d, exist_ok=True)

PETG = 1.27e-3          # g/mm3 solid; printed parts ~80 % of solid (4 walls, 40 % infill)
FILL = 0.80
G = 9.81

# ============================================================================ exports
PRINTED = {
    "P1_carriage": g.carriage,
    "P2_jaw_left": g.jaw_left,
    "P3_jaw_right": g.jaw_right,
    "P4_hinge_bracket_left": g.hinge_bracket_left,
    "P4_hinge_bracket_right": g.hinge_bracket_right,
    "P5_servo_cradle": g.servo_cradle,
    "P6_backstop_paddle": g.paddle,
    "P7_spool": g.spool,
    "P8_band_hook": g.spring_anchor,
}


def export_all():
    vols = {}
    for name, fn in PRINTED.items():
        s = fn()
        vols[name] = s.Volume()
        cq.exporters.export(cq.Workplane().add(s), os.path.join(OUT["step"], name + ".step"))
        cq.exporters.export(cq.Workplane().add(s), os.path.join(OUT["stl"], name + ".stl"),
                            tolerance=0.02, angularTolerance=0.1)
    colours = {"carriage": "orange", "jaw_left": "mediumpurple", "jaw_right": "mediumpurple",
               "paddle": "gold", "ir_module": "black", "bracket_left": "orange", "bracket_right": "orange",
               "servo_cradle": "orange", "servo": "blue", "spool": "white", "spring_anchor": "orange",
               "pin": "gray"}
    for pose in ("down", "stow"):
        asm = cq.Assembly(name=f"gripper_{pose}")
        for k, s in g.pose(pose).items():
            asm.add(s, name=k, color=cq.Color(colours[k]))
        deck = cq.Solid.makeCylinder(g.DECK_R, 3, Vector(0, 0, g.DECK_TOP - 3))
        asm.add(deck, name="top_deck_ref", color=cq.Color(0.8, 0.9, 1.0, 0.4))
        if pose == "down":
            asm.add(g.piece_cube(), name="piece_50mm_ref", color=cq.Color("green"))
        asm.save(os.path.join(OUT["step"], f"assembly_{pose}.step"))
    return vols


# ============================================================================ calculations
def mass_props():
    """Moving group (carriage frame): mass (g) and centre of mass (a, c)."""
    parts = [("carriage", g.carriage(), PETG * FILL),
             ("jaws", g.jaw_left().fuse(g.jaw_right().translate(Vector(0, -2 * g.JAW_PIVOT[1], 0)))
              .translate(Vector(g.JAW_PIVOT[0], g.JAW_PIVOT[1], g.JAW_C)), PETG * FILL),
             ("paddle", g.paddle().rotate(Vector(0, 0, 0), Vector(0, 1, 0), -g.TH_DOWN)
              .translate(Vector(*[g.PADDLE_PIVOT_AC[0], 0, g.PADDLE_PIVOT_AC[1]])), PETG * FILL)]
    m_tot, ma, mc = 0.0, 0.0, 0.0
    detail = {}
    for name, s, rho in parts:
        m = s.Volume() * rho
        c = s.Center()
        detail[name] = {"mass_g": round(m, 1), "com_a": round(c.x, 1), "com_c": round(c.z, 1)}
        m_tot += m; ma += m * c.x; mc += m * c.z
    # purchased items on the moving group
    extras = [("ir_module_HW201", 3.0, g.ir_module().Center()),
              ("screws_pads_spring", 4.0, Vector(g.JAW_PIVOT[0], 0, -2 + g.JAW_C))]
    for name, m, c in extras:
        detail[name] = {"mass_g": m, "com_a": round(c.x, 1), "com_c": round(c.z, 1)}
        m_tot += m; ma += m * c.x; mc += m * c.z
    return m_tot, ma / m_tot, mc / m_tot, detail


def calc():
    m_c, ca, cc, detail = mass_props()
    R, RS, RJ = g.DRUM_PITCH_R, g.SPOOL_PITCH_R, g.R_JAW
    # springs
    jaw_spring_tau = 1.5            # mN.m per jaw at the closed position (opening torque)
    ret_F0, ret_k = 1.0, 0.030      # extension spring: initial tension N, rate N/mm
    ret_pre = 22.3                  # mm stretch at DOWN -> 1.67 N, 10.0 mN.m
    mu = 0.6                        # silicone pad on a printed / wooden piece (conservative)
    _t = math.radians(g.TH_DOWN)      # piece centre along the arm (jaws at c = JAW_C), minus the jaw pivot
    l_pad = (g.PADDLE_FRONT_X + 25 - g.HX - g.JAW_C * math.sin(_t)) / math.cos(_t) - g.JAW_PIVOT[0]

    def ret_tau(lift_deg):
        return (ret_F0 + ret_k * (ret_pre + R * math.radians(lift_deg))) * R      # N.mm = mN.m

    def carriage_moment(lift_deg):
        th = g.TH_DOWN - lift_deg
        x, _ = g.to_world(ca, cc, th)
        return m_c / 1000 * G * (x - g.HX)                                        # N.mm

    def piece_lever(lift_deg):
        th = math.radians(lift_deg)
        dx, dz = g.PADDLE_FRONT_X + 25 - g.HX, 25 - g.HZ
        return dx * math.cos(th) - dz * math.sin(th)                               # lifting rotates the piece forward-up

    jaw_travel = RJ * math.radians(g.JAW_OPEN - g.JAW_CLOSED)
    jaw_to_contact = RJ * math.radians(g.JAW_OPEN + g.GRIP_CLOSURE)
    t_close = 2 * jaw_spring_tau / RJ                                              # N
    capstan = math.exp(0.15 * math.radians(150))
    t_lift0 = (carriage_moment(0) + ret_tau(0)) / R
    rows = []
    for m_p in (20, 40, 50, 60, 80, 100, 120, 150):
        L = piece_lever(g.LIFT_CARRY)
        M = carriage_moment(g.LIFT_CARRY) + ret_tau(g.LIFT_CARRY) + m_p / 1000 * G * L
        T = M / R
        F = (T / 2 * RJ - jaw_spring_tau) / l_pad
        sf = 2 * mu * F / (m_p / 1000 * G)
        servo = T * RS                                                             # N.mm
        rows.append({"piece_g": m_p, "tension_N": round(T, 2), "grip_N_each": round(F, 2),
                     "grip_SF": round(sf, 2), "servo_Nmm": round(servo, 1),
                     "servo_kgcm": round(servo / 98.1, 2),
                     "servo_pct_stall_4V8": round(100 * servo / 176.5),
                     "servo_pct_stall_6V": round(100 * servo / 215.8)})
    # stow
    th_stow = g.TH_DOWN - g.LIFT_STOW
    t_stow = (carriage_moment(g.LIFT_STOW) + ret_tau(g.LIFT_STOW)) / R
    pull = {"open": 0.0, "grip": jaw_to_contact + 0.25, "carry": jaw_to_contact + R * math.radians(g.LIFT_CARRY),
            "stow": jaw_travel + R * math.radians(g.LIFT_STOW)}
    angles = {k: round(math.degrees(v / RS)) for k, v in pull.items()}
    res = {
        "moving_group_mass_g": round(m_c, 1), "moving_group_com_ac": [round(ca, 1), round(cc, 1)],
        "parts": detail, "pad_lever_mm": round(l_pad, 1),
        "jaw_tendon_travel_mm": round(jaw_travel, 2), "jaw_travel_to_contact_mm": round(jaw_to_contact, 2),
        "t_close_N": round(t_close, 2), "t_close_with_capstan_N": round(t_close * capstan, 2),
        "t_lift_empty_N": round(t_lift0, 2), "sequencing_margin": round(t_lift0 / (t_close * capstan), 1),
        "return_spring_tau_down_mNm": round(ret_tau(0), 1), "return_spring_tau_stow_mNm": round(ret_tau(g.LIFT_STOW), 1),
        "carriage_moment_down_mNm": round(carriage_moment(0), 1),
        "carriage_moment_stow_mNm": round(carriage_moment(g.LIFT_STOW), 1),
        "t_stow_N": round(t_stow, 2), "servo_stow_Nmm": round(t_stow * RS, 1),
        "piece_lever_down_mm": round(piece_lever(0), 1), "piece_lever_carry_mm": round(piece_lever(g.LIFT_CARRY), 1),
        "servo_pull_mm": {k: round(v, 2) for k, v in pull.items()}, "servo_angles_deg": angles,
        "stow_arm_angle_deg": round(th_stow, 1),
        "grip_table": rows, "mu": mu,
    }
    with open(os.path.join(OUT["calc"], "calc_results.json"), "w") as f:
        json.dump(res, f, indent=2)
    with open(os.path.join(OUT["calc"], "grip_vs_mass.csv"), "w") as f:
        f.write("piece_mass_g,grip_safety_factor,servo_load_pct_stall_4V8,servo_load_pct_stall_6V\n")
        for r in rows:
            f.write(f"{r['piece_g']},{r['grip_SF']},{r['servo_pct_stall_4V8']},{r['servo_pct_stall_6V']}\n")
    return res


def envelope():
    out = {}
    deck = cq.Solid.makeCylinder(g.DECK_R, 3, Vector(0, 0, g.DECK_TOP - 3))
    for pose in ("down", "carry", "stow"):
        P = g.pose(pose)
        bb = None
        for s in P.values():
            b = s.BoundingBox()
            bb = b if bb is None else bb.add(b)
        out[pose] = {"xmax": round(bb.xmax, 1), "zmax": round(bb.zmax, 1), "ymax": round(bb.ymax, 1),
                     "zmin_moving": round(min(P[k].BoundingBox().zmin for k in ("carriage", "jaw_left", "paddle")), 1),
                     "gap_carriage_deck": round(P["carriage"].distance(deck), 2),
                     "gap_carriage_brackets": round(P["carriage"].distance(P["bracket_left"]), 2),
                     "gap_moving_servo": round(min(P[k].distance(P[f]) for k in ("carriage", "jaw_left", "jaw_right")
                                                   for f in ("servo", "spool", "servo_cradle")), 2)}
    jt = {}
    for st in ("open", "closed"):
        cl = g.jaw_angle_closure(st)
        tip = math.radians(cl)
        y = g.JAW_PIVOT[1] + (g.FINGER[2] - 1.0) * math.cos(tip) - g.PAD[1] * math.sin(tip)
        yr = g.JAW_PIVOT[1] + (g.FINGER[2] - 1.0) * math.cos(tip) - g.PAD[0] * math.sin(tip)
        jt[st] = {"pad_tip_gap": round(2 * y, 1), "pad_root_gap": round(2 * yr, 1)}
    out["jaws"] = jt
    out["robot_length_down"] = round(out["down"]["xmax"] + g.DECK_R, 1)
    return out


# ============================================================================ drawing engine
def hlr(shape, view):
    """Hidden-line projection. view: 'side' (u=x, v=z, seen from -y), 'top' (u=x, v=y),
    'front' (u=y, v=z, seen from +x). Returns (visible, hidden) lists of polylines."""
    from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
    from OCP.HLRAlgo import HLRAlgo_Projector
    from OCP.gp import gp_Ax2, gp_Pnt, gp_Dir
    n, vx = {"side": ((0, -1, 0), (1, 0, 0)), "top": ((0, 0, 1), (1, 0, 0)),
             "front": ((1, 0, 0), (0, 1, 0)), "rear": ((-1, 0, 0), (0, -1, 0)),
             "bottom": ((0, 0, -1), (1, 0, 0)), "left": ((0, 1, 0), (-1, 0, 0))}[view]
    algo = HLRBRep_Algo()
    algo.Add(shape.wrapped)
    algo.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*n), gp_Dir(*vx))))
    algo.Update()
    algo.Hide()
    h = HLRBRep_HLRToShape(algo)

    def lines(comps):
        out = []
        for comp in comps:
            if comp is None or comp.IsNull():
                continue
            for e in cq.Shape.cast(comp).Edges():
                L = e.Length()
                k = max(2, min(80, int(L / 0.6)))
                pts = e.positions([i / k for i in range(k + 1)])
                out.append([(p.x, p.y) for p in pts])
        return out

    vis = lines([h.VCompound(), h.OutLineVCompound(), h.Rg1LineVCompound()])
    hid = lines([h.HCompound(), h.OutLineHCompound()])
    return vis, hid


def compound(shapes):
    return cq.Compound.makeCompound(list(shapes))


class Sheet:
    """Drawing sheet in mm. A3 landscape by default; third-angle projection."""

    def __init__(self, title, number, scale_note, size=(420, 297), material="PETG", sheet=""):
        self.w, self.h = size
        self.fig = plt.figure(figsize=(self.w / 25.4, self.h / 25.4))
        self.ax = self.fig.add_axes([0, 0, 1, 1])
        self.ax.set_xlim(0, self.w)
        self.ax.set_ylim(0, self.h)
        self.ax.axis("off")
        self.title, self.number = title, number
        self._frame(scale_note, material, sheet)

    def _frame(self, scale_note, material, sheet):
        ax = self.ax
        ax.add_patch(Rectangle((10, 10), self.w - 20, self.h - 20, fill=False, lw=1.2))
        tb_w, tb_h = 180, 36
        x0, y0 = self.w - 10 - tb_w, 10
        ax.add_patch(Rectangle((x0, y0), tb_w, tb_h, fill=False, lw=1.0))
        for yy in (y0 + 12, y0 + 24):
            ax.plot([x0, x0 + tb_w], [yy, yy], "k", lw=0.5)
        ax.plot([x0 + 110, x0 + 110], [y0, y0 + 24], "k", lw=0.5)
        ax.plot([x0 + 145, x0 + 145], [y0, y0 + 24], "k", lw=0.5)
        ax.text(x0 + 3, y0 + 30, "PeraBots 2026 - Final Round robot - GRIPPER", fontsize=9, va="center", weight="bold")
        ax.text(x0 + 3, y0 + 18, self.title, fontsize=10, va="center", weight="bold")
        ax.text(x0 + 3, y0 + 6, f"Material: {material}    Units: mm    General tol. ±0.2 (printed)",
                fontsize=6.5, va="center")
        ax.text(x0 + 112, y0 + 18, f"Scale {scale_note}", fontsize=7.5, va="center")
        ax.text(x0 + 112, y0 + 6, "Third-angle proj.", fontsize=6.5, va="center")
        ax.text(x0 + 147, y0 + 18, self.number, fontsize=10, va="center", weight="bold")
        ax.text(x0 + 147, y0 + 6, f"Rev D  2026-12-09 {sheet}", fontsize=6, va="center")
        # third-angle symbol
        sx, sy = x0 + 135, y0 + 6
        ax.add_patch(Circle((sx + 5, sy), 2.2, fill=False, lw=0.5))
        ax.add_patch(Circle((sx + 5, sy), 1.0, fill=False, lw=0.5))
        ax.add_patch(Polygon([(sx - 4, sy - 1.2), (sx, sy - 2.2), (sx, sy + 2.2), (sx - 4, sy + 1.2)], fill=False, lw=0.5))

    def view(self, lines, origin, scale, uv0, lw=0.9, hidden=None, color="k", hlw=0.35, alpha=1.0, ls="-"):
        """Draw projected polylines. origin = sheet mm where model point uv0 lands."""
        T = lambda u, v: (origin[0] + (u - uv0[0]) * scale, origin[1] + (v - uv0[1]) * scale)
        for pl in lines:
            xs, ys = zip(*[T(u, v) for u, v in pl])
            self.ax.plot(xs, ys, color=color, lw=lw, solid_capstyle="round", alpha=alpha, ls=ls)
        if hidden:
            for pl in hidden:
                xs, ys = zip(*[T(u, v) for u, v in pl])
                self.ax.plot(xs, ys, color=color, lw=hlw, ls=(0, (3, 1.5)), alpha=alpha * 0.8)
        return T

    def label(self, xy, text, size=8, **kw):
        self.ax.text(xy[0], xy[1], text, fontsize=size, **kw)

    def note(self, x, y, lines, size=7):
        for i, t in enumerate(lines):
            self.ax.text(x, y - i * 4.2, t, fontsize=size, va="top")

    def save(self, name):
        self.fig.savefig(os.path.join(OUT["drawings"], name + ".pdf"))
        self.fig.savefig(os.path.join(OUT["drawings"], name + ".png"), dpi=150)
        plt.close(self.fig)


def dim(sheet, T, p1, p2, off, text=None, size=7, ext=1.5, gap=1.0, fmt="{:.1f}"):
    """Aligned linear dimension between model points p1, p2 (u, v), dimension line offset
    'off' sheet-mm to the left of p1->p2."""
    a, b = T(*p1), T(*p2)
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = math.hypot(dx, dy)
    if L < 1e-6:
        return
    nx, ny = -dy / L, dx / L
    a2 = (a[0] + nx * off, a[1] + ny * off)
    b2 = (b[0] + nx * off, b[1] + ny * off)
    s = math.copysign(1, off)
    ax = sheet.ax
    for p, q in ((a, a2), (b, b2)):
        ax.plot([p[0] + nx * gap * s, q[0] + nx * ext * s], [p[1] + ny * gap * s, q[1] + ny * ext * s], "k", lw=0.3)
    ax.annotate("", xy=a2, xytext=b2, arrowprops=dict(arrowstyle="<|-|>", lw=0.4, color="k",
                                                     shrinkA=0, shrinkB=0, mutation_scale=5))
    if text is None:
        mlen = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
        text = fmt.format(mlen).rstrip("0").rstrip(".") if "." in fmt.format(mlen) else fmt.format(mlen)
    ang = math.degrees(math.atan2(dy, dx))
    if ang > 90 or ang < -90:
        ang += 180
    mx, my = (a2[0] + b2[0]) / 2 + nx * 1.6 * s, (a2[1] + b2[1]) / 2 + ny * 1.6 * s
    ax.text(mx, my, text, fontsize=size, rotation=ang, ha="center", va="center",
            bbox=dict(fc="white", ec="none", pad=0.3), rotation_mode="anchor")


def hdim(sheet, T, u1, u2, v, off, text=None, **kw):
    """Horizontal dimension between u1 and u2 measured at model height v."""
    p1, p2 = (min(u1, u2), v), (max(u1, u2), v)
    dim(sheet, T, p1, p2, off, text, **kw)


def vdim(sheet, T, v1, v2, u, off, text=None, **kw):
    p1, p2 = (u, max(v1, v2)), (u, min(v1, v2))
    dim(sheet, T, p1, p2, off, text, **kw)


def leader(sheet, T, p, dxy, text, size=7):
    a = T(*p)
    b = (a[0] + dxy[0], a[1] + dxy[1])
    sheet.ax.annotate(text, xy=a, xytext=b, fontsize=size, va="center",
                      ha="left" if dxy[0] >= 0 else "right",
                      arrowprops=dict(arrowstyle="-|>", lw=0.4, color="k", mutation_scale=5, shrinkA=0, shrinkB=0))


def centre_mark(sheet, T, p, r=3.0):
    a = T(*p)
    for dx, dy in ((r, 0), (0, r)):
        sheet.ax.plot([a[0] - dx, a[0] + dx], [a[1] - dy, a[1] + dy], "k", lw=0.25, ls=(0, (6, 1.5, 1, 1.5)))


def angle_dim(sheet, T, centre, r_mm, a0, a1, text, size=7):
    c = T(*centre)
    sheet.ax.add_patch(Arc(c, 2 * r_mm, 2 * r_mm, theta1=min(a0, a1), theta2=max(a0, a1), lw=0.4))
    am = math.radians((a0 + a1) / 2)
    sheet.ax.text(c[0] + (r_mm + 3) * math.cos(am), c[1] + (r_mm + 3) * math.sin(am), text,
                  fontsize=size, ha="center", va="center", bbox=dict(fc="white", ec="none", pad=0.2))


# ============================================================================ drawings
def d01_general_side(res, env):
    S = Sheet("General arrangement - side view, three poses", "D01", "1:1")
    down, carry, stow = g.pose("down"), g.pose("carry"), g.pose("stow")
    moving = ("carriage", "jaw_left", "jaw_right", "paddle", "ir_module")
    fixed = ("bracket_left", "servo_cradle", "servo", "spool", "spring_anchor")
    sc = 1.0
    org, uv0 = (95, 80), (0, 0)
    deck = cq.Solid.makeCylinder(g.DECK_R, 3, Vector(0, 0, g.DECK_TOP - 3))
    v, h = hlr(compound([down[k] for k in fixed] + [deck]), "side")
    T = S.view(v, org, sc, uv0, lw=0.8, hidden=None)
    v, h = hlr(compound([down[k] for k in moving]), "side")
    S.view(v, org, sc, uv0, lw=1.0, hidden=h)
    v, _ = hlr(compound([stow[k] for k in moving]), "side")
    S.view(v, org, sc, uv0, lw=0.5, color="0.45", ls=(0, (5, 2)))
    v, _ = hlr(g.piece_cube(), "side")
    S.view(v, org, sc, uv0, lw=0.6, color="green")
    # floor, envelope box
    S.ax.plot([T(-70, 0)[0], T(205, 0)[0]], [T(0, 0)[1]] * 2, "k", lw=0.6)
    ex0, ex1 = -65, 135
    S.ax.add_patch(Rectangle(T(ex0, 0), 200 * sc, 200 * sc, fill=False, lw=0.4, ls=(0, (8, 3)), color="tab:red"))
    S.label((T(ex0, 200)[0] + 2, T(0, 200)[1] - 5), "200 mm rule cube (Rulebook §4.1), measured from the rear of the deck",
            size=6.5, color="tab:red", va="top")
    # tendon line
    p1, p2 = g.tendon_tangent(g.TH_DOWN)
    S.ax.plot([T(*p1)[0], T(*p2)[0]], [T(*p1)[1], T(*p2)[1]], color="tab:blue", lw=0.8)
    centre_mark(S, T, (g.HX, g.HZ))
    centre_mark(S, T, g.SERVO_SHAFT)
    # dimensions
    hdim(S, T, 0, g.HX, g.HZ, 40, "65 hinge")
    vdim(S, T, 0, g.HZ, g.HX + 8, -6, f"{g.HZ:.1f}")
    vdim(S, T, 0, g.DECK_TOP, -65, 12, f"{g.DECK_TOP:g} deck top")
    hdim(S, T, 0, g.PADDLE_FRONT_X, 0, -12, "85")
    hdim(S, T, 0, g.PADDLE_FRONT_X + 25, 0, -20, "110 piece centre")
    hdim(S, T, -65, env["down"]["xmax"], 0, -30, f"{env['robot_length_down']:.1f} overall length (claw down)")
    vdim(S, T, 0, env["stow"]["zmax"], 150, -5, f"{env['stow']['zmax']:.1f} stowed height")
    vdim(S, T, 0, env["down"]["zmin_moving"], 128, 5, f"{env['down']['zmin_moving']:.0f}")
    hdim(S, T, 0, g.SERVO_SHAFT[0], g.SERVO_SHAFT[1], 25, f"{g.SERVO_SHAFT[0]:g}")
    vdim(S, T, 0, g.SERVO_SHAFT[1], 30, 4, f"{g.SERVO_SHAFT[1]:.0f}")
    angle_dim(S, T, (g.HX, g.HZ), 30, -g.TH_DOWN, 0, f"{g.TH_DOWN:.0f}°")
    angle_dim(S, T, (g.HX, g.HZ), 45, -g.TH_DOWN, -g.TH_DOWN + g.LIFT_STOW, f"{g.LIFT_STOW}° to stow", size=6.5)
    S.ax.plot([T(g.HX, g.HZ)[0], T(g.HX + 40, g.HZ)[0]], [T(g.HX, g.HZ)[1]] * 2, "k", lw=0.25, ls=(0, (6, 1.5, 1, 1.5)))
    leader(S, T, (g.HX, g.HZ), (40, 52), "Hinge axis: M3 x 30 (left) + M3 x 15 (right)\nscrewed into the brackets; drum pitch R6")
    leader(S, T, p2, (-50, 40), "Tendon: 0.3 mm braided PE (20 lb)\nspool pitch R7 on MG90S horn")
    leader(S, T, (g.PADDLE_FRONT_X - 1, 30), (-60, -45), "Back-stop paddle P6, hangs on\na fixed stop block (no switch)")
    leader(S, T, (g.IR_X, g.IR_LED_Z + 5), (40, 25), f"HW-201 IR module, LEDs down:\npiece top {g.IR_GAP:.0f} mm away, floor {g.IR_LED_Z:.0f} mm")
    S.note(285, 180, [
        "Black: DOWN pose (claw on the floor, jaws open).",
        "Grey dashed: STOW pose (upright, Sections 1-2).",
        "Green: 50 mm game piece seated against the paddle.",
        "Blue: servo-side tendon.",
        "Robot frame: x forward, z up, origin on the floor",
        "under the axle (same as the Webots twin).",
    ])
    S.save("D01_general_arrangement_side")


def d02_general_top_front(res, env):
    S = Sheet("General arrangement - top and front views (DOWN pose)", "D02", "1:1")
    down = g.pose("down")
    deck = cq.Solid.makeCylinder(g.DECK_R, 3, Vector(0, 0, g.DECK_TOP - 3))
    allp = compound(list(down.values()) + [deck])
    v, h = hlr(allp, "top")
    T = S.view(v, (110, 175), 1.0, (0, 0), lw=0.8)
    # closed jaws ghost
    jl, jr = g.jaws_placed(g.TH_DOWN, g.jaw_angle_closure("closed"))
    v2, _ = hlr(compound([jl, jr]), "top")
    S.view(v2, (110, 175), 1.0, (0, 0), lw=0.4, color="0.5", ls=(0, (4, 2)))
    v3, _ = hlr(g.piece_cube(), "top")
    S.view(v3, (110, 175), 1.0, (0, 0), lw=0.6, color="green")
    centre_mark(S, T, (g.HX, 0))
    jt = env["jaws"]
    hdim(S, T, g.HX, g.PADDLE_FRONT_X, -40, 10, "20")
    vdim(S, T, -24.5, 24.5, 52, 30, "49 bracket span")
    S.note(20, 280, [
        f"Pad gap at the tips: {jt['open']['pad_tip_gap']} mm open (spring on stop, +{g.JAW_OPEN:.0f}°), "
        f"{jt['closed']['pad_tip_gap']} mm fully closed ({g.JAW_CLOSED:.0f}°).",
        f"Pad gap at the pad roots: {jt['open']['pad_root_gap']} mm open, {jt['closed']['pad_root_gap']} mm closed. "
        "A 50 mm piece is gripped at +0.9° (pads parallel within 1°).",
        "Grey dashed: jaws fully closed (stow).  Green: seated 50 mm piece.",
    ])
    # pivot / pad leaders in top view
    px, pz = g.to_world(g.JAW_PIVOT[0], 0, g.TH_DOWN)
    leader(S, T, (px, g.JAW_PIVOT[1]), (20, 40), f"Jaw pivot: M3 x 20 screw + nut (glued)\n(a = {g.JAW_PIVOT[0]:.1f}, y = ±14 on the carriage)")
    # front view
    v, h = hlr(allp, "front")
    T2 = S.view(v, (330, 150), 1.0, (0, 0), lw=0.8)
    S.ax.plot([T2(-75, 0)[0], T2(75, 0)[0]], [T2(0, 0)[1]] * 2, "k", lw=0.6)
    vdim(S, T2, 0, g.HZ, -60, 8, f"{g.HZ:.1f}")
    vdim(S, T2, 0, env["down"]["zmin_moving"], 40, -6)
    hdim(S, T2, -g.PADDLE_W / 2, g.PADDLE_W / 2, 12, -8, "30 paddle")
    S.label((T2(-40, 0)[0], T2(0, 0)[1] - 10), "FRONT VIEW (from +x)", size=8, weight="bold")
    S.label((T(-40, -60)[0], T(0, -60)[1] - 10), "TOP VIEW", size=8, weight="bold")
    S.save("D02_general_arrangement_top_front")


def part_sheet(number, title, shape, views, dims, notes, scale=2.0, size=(420, 297), qty="1",
               material="PETG, 0.2 mm layers, 4 walls, 40 % gyroid"):
    S = Sheet(f"{title}  (qty {qty})", number, f"{scale:g}:1", size=size, material=material)
    Ts = {}
    for name, origin in views.items():
        v, h = hlr(shape, name)
        bb = shape.BoundingBox()
        uv0 = {"side": (bb.xmin, bb.zmin), "top": (bb.xmin, bb.ymin), "front": (bb.ymin, bb.zmin),
               "left": (-bb.xmax, bb.zmin), "bottom": (bb.xmin, -bb.ymax), "rear": (-bb.ymax, bb.zmin)}[name]
        Ts[name] = S.view(v, origin, scale, uv0, lw=0.9, hidden=h)
    for d in dims:
        kind, vname = d[0], d[1]
        T = Ts[vname]
        if kind == "h":
            hdim(S, T, *d[2:])
        elif kind == "v":
            vdim(S, T, *d[2:])
        elif kind == "a":
            dim(S, T, *d[2:])
        elif kind == "l":
            leader(S, T, *d[2:])
        elif kind == "c":
            centre_mark(S, T, d[2])
        elif kind == "t":
            S.label(T(*d[2]), d[3], size=8, weight="bold")
    S.note(20, 280, notes)
    return S


def d03_carriage():
    s = g.carriage()
    pa, pc = g.PADDLE_PIVOT_AC
    ja = g.JAW_PIVOT[0]
    views = {"side": (60, 150), "top": (60, 55), "front": (290, 150)}
    dims = [
        ("t", "side", (0, 18), "SIDE (a-c plane)"), ("t", "top", (0, -22), "TOP (a-y plane)"),
        ("t", "front", (-20, 18), "FRONT (from +a)"),
        ("c", "side", (0, 0)), ("c", "side", (pa, pc)),
        ("h", "side", 0, g.PLATE_A[1], g.PLATE_C[0], -14, f"{g.PLATE_A[1]:.1f}"),
        ("h", "side", 0, g.WEB_A[0], g.ARM_HALF_C, 10, "10"),
        ("h", "side", 0, ja, g.PLATE_C[1], 22, f"{ja:.1f} jaw pivots"),
        ("h", "side", 0, pa, pc, -24, f"{pa:.1f}"),
        ("v", "side", g.ARM_HALF_C, -g.ARM_HALF_C, g.ARM_LEN, 10, "14"),
        ("v", "side", 0, pc, pa, 12, f"{-pc:.1f}"),
        ("v", "side", g.PLATE_C[0], g.PLATE_C[1], g.PLATE_A[1], 14, "3"),
        ("l", "side", (0, g.TUBE_R), (-20, 25), "Tube Ø15, grooves root Ø11.2\n(drum pitch R6), Ø3.3 pin hole"),
        ("l", "side", (pa, pc - 3), (25, -25), "Paddle axle Ø3.4 (M3 x 30 + 2 locked nuts)"),
        ("h", "top", g.PLATE_A[0], g.PLATE_A[1], -g.PLATE_HALF_Y, -10, "25"),
        ("v", "top", -g.PLATE_HALF_Y, g.PLATE_HALF_Y, g.PLATE_A[1], 12, "39"),
        ("v", "top", -g.JAW_PIVOT[1], g.JAW_PIVOT[1], ja, 30, "28 (jaw pivots, tap M3)"),
        ("v", "top", g.ARM_Y[0], g.ARM_Y[1], 0, -14, "3"),
        ("v", "top", -g.ARM_Y[0], g.ARM_Y[0], 6, -26, "33 between arms"),
        ("v", "top", g.GROOVE_T[0], g.GROOVE_T[1], -4, -38, "4.5"),
        ("v", "front", -g.ARM_HALF_C, g.ARM_HALF_C, -g.ARM_Y[1], -10, "14"),
        ("h", "front", -g.ARM_Y[1], g.ARM_Y[1], -g.ARM_HALF_C, -12, "39"),
    ]
    notes = [
        "P1 CARRIAGE - one print. Print on its side (arm face on the bed), supports only under the tube.",
        "Holes: hinge Ø3.3 through; jaw pivots Ø2.5 (self-tap M3); stops Ø2.5 (M3 x 8 from below, self-tapping; its tip runs in the jaw slot);",
        "IR shelf on the -y arm: Ø2.5 hole, an M3 x 12 self-taps up through the module's hole; two rails stop the module turning. Stop block behind the paddle (no switch). Return-cord tie: Ø1.3 chord hole through the +y groove floor (outlets at +64° and -24°).",
        "Grooves: tendon y = -5.0..-0.5, spring cord y = +0.5..+5.0, root Ø11.2. Deburr groove edges - tendon slides here.",
        "Tendon hole Ø2.5 through the web at (y = -2.75, c = -5.5). Frame: a along the arm, c perpendicular, origin on the hinge.",
    ]
    S = part_sheet("D03", "P1 Carriage", s, views, dims, notes, scale=2.0)
    S.save("D03_P1_carriage")


def d04_jaw():
    s = g.jaw_left()
    views = {"top": (80, 150), "side": (80, 60)}
    fx0, fx1, fy0, fy1 = g.FINGER
    dims = [
        ("t", "top", (-6, -24), "TOP (jaw plane)"), ("t", "side", (-6, 12), "SIDE"),
        ("c", "top", (0, 0)),
        ("h", "top", 0, fx1, fy1, 10, "59.6"),
        ("h", "top", 0, fx0, fy0, -6, "6"),
        ("h", "top", g.PAD[0], g.PAD[1], fy0, -16, "40 pad (18.6 from pivot)"),
        ("v", "top", fy0, fy1, fx1, 8, "4"),
        ("v", "top", 0, fy1, -6, 10, "17"),
        ("v", "top", 0, g.TIE_Y, 8, 14, f"{-g.TIE_Y:g} tie holes"),
        ("v", "top", 0, -12.8, -8, 22, "12.8"),
        ("l", "top", (0, -4.5), (-30, -10), "Pivot Ø3.3, boss Ø9"),
        ("l", "top", (0, -8), (-30, -24), f"Stop slot R8, width 2.4,\nspans {g.JAW_OPEN - g.JAW_CLOSED:.0f}° travel + pin"),
        ("l", "top", g.SPRING_POST, (-30, 22), "Opener post Ø2 x 3 high, Ø3.4 cap"),
        ("v", "side", -6, 6, fx1, 8, "12"),
        ("l", "side", (0, 3), (25, -18), "Tendon tie: 2 x Ø1.2 through holes along x, z ±3 (loop through, knot behind)"),
    ]
    notes = [
        "P2 JAW LEFT (P3 JAW RIGHT = mirror image). Print flat (jaw plane on the bed), no supports.",
        "Pad: 1.5 mm silicone or rubber sheet, 40 x 10 mm, glued (CA + primer) into the 0.5 mm recess on the inner face.",
        f"Travel: opens {g.JAW_OPEN:.0f}° (spring), closes to {g.JAW_CLOSED:.0f}° (stop). 50 mm piece contact at +0.9° closure.",
        "Pivot: M3 x 20 socket screw from below the carriage plate, washer, plain nut on top - snug, 1/8 turn back, then a drop of superglue or nail polish on the nut.",
    ]
    S = part_sheet("D04", "P2 / P3 Jaw (left shown)", s, views, dims, notes, scale=2.5, qty="1 L + 1 R")
    S.save("D04_P2_P3_jaw")


def d05_bracket_anchor_paddle():
    S = Sheet("P4 Hinge bracket, P6 Back-stop paddle, P8 Band hook", "D05", "2:1")
    sc = 2.0
    b = g.hinge_bracket_left()
    bb = b.BoundingBox()
    v, h = hlr(b, "side")
    T = S.view(v, (40, 160), sc, (bb.xmin, bb.zmin), hidden=h)
    centre_mark(S, T, (g.HX, g.HZ))
    hdim(S, T, 46, 69.5, g.DECK_TOP, -22, "23.5")
    hdim(S, T, 46, g.HX, g.HZ, 30, "19 (hinge 65 from axle)")
    vdim(S, T, g.DECK_TOP, g.HZ, 46, 18, f"{g.HZ - g.DECK_TOP:.1f}")
    vdim(S, T, 71.5, g.DECK_TOP, 69.5, -12, "8.5")
    leader(S, T, (66.5, 75), (30, -20), "Down-stop ledge: its top face is the\narm's lower edge at 55° (file to tune)")
    S.label(T(46, 98), "P4 SIDE", size=8, weight="bold")
    v, h = hlr(b, "top")
    T2 = S.view(v, (40, 45), sc, (bb.xmin, bb.ymin), hidden=h)
    vdim(S, T2, 20.5, 24.5, 69.5, -10, "4")
    vdim(S, T2, 16.5, 33, 46, 14, "16.5")
    S.label(T2(46, 36), "P4 TOP (left bracket; right = mirror)", size=8, weight="bold")
    p = g.paddle()
    pb = p.BoundingBox()
    v, h = hlr(p, "side")
    T3 = S.view(v, (210, 120), sc, (pb.xmin, pb.zmin), hidden=h)
    vdim(S, T3, pb.zmin, pb.zmax, pb.xmax, -10, f"{pb.zlen:.1f}")
    centre_mark(S, T3, (0, 0))
    S.label(T3(pb.xmin - 6, pb.zmax + 6), "P6 SIDE", size=8, weight="bold")
    v, h = hlr(p, "front")
    T4 = S.view(v, (270, 120), sc, (pb.ymin, pb.zmin), hidden=h)
    hdim(S, T4, -15, 15, pb.zmin, -10, "30")
    S.label(T4(-15, pb.zmax + 6), "P6 FRONT", size=8, weight="bold")
    a = g.spring_anchor()
    ab = a.BoundingBox()
    v, h = hlr(a, "side")
    T5 = S.view(v, (360, 150), sc, (ab.xmin, ab.zmin), hidden=h)
    hdim(S, T5, ab.xmin, ab.xmax, ab.zmin, -8, f"{ab.xlen:.0f}")
    vdim(S, T5, ab.zmin, ab.zmax, ab.xmax, -10, f"{ab.zlen:.0f}")
    S.label(T5(ab.xmin, ab.zmax + 5), "P8 SIDE", size=8, weight="bold")
    S.note(20, 280, [
        "P4 HINGE BRACKET x2 (mirror pair): print standing on the 4 mm upright face. Pin hole Ø2.5 at (x 65, z " + f"{g.HZ:.1f}" + "): the pin screw cuts its own thread.",
        "Fix each bracket with one M3 x 10 + nut through the top-deck hole at (x 50.5, y ±28.75) (laser-cut, no drilling).",
        "P6 PADDLE: print face-down. Hangs on an M3 x 30 screw through the carriage ears + 2 plain nuts: first nut snug then 1/8 back, hold it and lock the second against it (paddle must swing freely).",
        "HINGE PIN: line up bracket - carriage - bracket; screw an M3 x 30 in from the LEFT and an M3 x 15 from the RIGHT until the heads seat on the brackets. The carriage must swing freely.",
        "P8 BAND HOOK: one M3 screw at (x -31.5, y +2.75). The rubber band loops over the Ø4.4 post under its Ø7.2 cap.",
    ])
    S.save("D05_P4_P6_P8_bracket_paddle_anchor")


def d06_cradle_spool():
    S = Sheet("P5 Servo cradle, P7 Spool", "D06", "2:1")
    sc = 2.0
    c = g.servo_cradle()
    cb = c.BoundingBox()
    v, h = hlr(c, "side")
    T = S.view(v, (40, 160), sc, (cb.xmin, cb.zmin), hidden=h)
    centre_mark(S, T, g.SERVO_SHAFT)
    hdim(S, T, cb.xmin, cb.xmax, cb.zmin, -14, f"{cb.xlen:.1f}")
    vdim(S, T, cb.zmin, g.SERVO_SHAFT[1], cb.xmin, 16, f"{g.SERVO_SHAFT[1] - cb.zmin:.1f} (shaft z {g.SERVO_SHAFT[1]:.0f})")
    vdim(S, T, cb.zmin, cb.zmax, cb.xmax, -12, f"{cb.zlen:.1f}")
    hdim(S, T, g.SERVO_SHAFT[0] - g.MG90S_HOLE_PITCH / 2 - 5.5, g.SERVO_SHAFT[0] - 5.5 + g.MG90S_HOLE_PITCH / 2,
         g.SERVO_SHAFT[1], 34, "27.8 tab screws (tap M2)")
    leader(S, T, (g.SERVO_SHAFT[0] - 12, g.SERVO_SHAFT[1] + 3), (60, 40),
           "Window 23.4 x 12.8 for the MG90S body")
    S.label(T(cb.xmin, cb.zmax + 18), f"P5 SIDE (servo shaft at x {g.SERVO_SHAFT[0]:g})", size=8, weight="bold")
    v, h = hlr(c, "top")
    T2 = S.view(v, (40, 45), sc, (cb.xmin, cb.ymin), hidden=h)
    vdim(S, T2, cb.ymin, cb.ymax, cb.xmax, -10, f"{cb.ylen:.1f}")
    S.label(T2(cb.xmin, cb.ymax + 5), "P5 TOP", size=8, weight="bold")
    s = g.spool()
    sb = s.BoundingBox()
    v, h = hlr(s, "side")
    T3 = S.view(v, (300, 150), 2.5, (sb.xmin, sb.zmin), hidden=h)
    centre_mark(S, T3, (0, 0), r=8)
    v, h = hlr(s, "front")
    T4 = S.view(v, (300, 60), 2.5, (sb.ymin, sb.zmin), hidden=h)
    vdim(S, T4, -g.SPOOL_DISC_R, g.SPOOL_DISC_R, 4.5, -10, "Ø25 disc")
    vdim(S, T4, -g.SPOOL_FLANGE_R, g.SPOOL_FLANGE_R, -2.5, 12, "Ø18")
    vdim(S, T4, -g.SPOOL_ROOT_R, g.SPOOL_ROOT_R, 0, 24, "Ø13.6 root (pitch Ø14)")
    hdim(S, T4, -1.5, 1.5, -g.SPOOL_DISC_R, -8, "3 groove")
    S.label(T3(sb.xmin, sb.zmax + 6), "P7 FACE (from -y)", size=8, weight="bold")
    S.label(T4(sb.ymin - 8, sb.zmax + 6), "P7 SIDE", size=8, weight="bold")
    S.note(20, 280, [
        "P5 CRADLE: print standing on its base. MG90S body passes through the window, tabs screwed with the 2 long self-tapping screws that come with the servo.",
        "Fix with 2 x M3 x 8 + nuts to the top deck (holes x 12.75 and 35.25, y 25.1). The servo's shaft side faces -y (towards the robot centre line).",
        "P7 SPOOL: print disc-down. Glue the round horn into the 2.2 mm recess and tie it with thin wire through the Ø1.5",
        "pilot holes at r 8), press onto the spline, fix with the horn screw through the Ø5.2 hole. Tendon tie: Ø1.2 chord hole, two outlets in the groove.",
    ])
    S.save("D06_P5_P7_cradle_spool")


def d07_tendon_schematic(res):
    """Tendon/spring routing schematic + servo sequence plot (not to scale for the inset)."""
    S = Sheet("Tendon and spring routing, servo sequence", "D07", "1:1 / NTS", material="-")
    down = g.pose("down")
    sc = 1.3
    org, uv0 = (70, 120), (0, 40)
    moving = ("carriage", "jaw_left", "jaw_right", "paddle", "ir_module")
    v, h = hlr(compound([down[k] for k in moving] + [down["spool"], down["bracket_left"]]), "side")
    T = S.view(v, org, sc, uv0, lw=0.5, color="0.55")
    p1, p2 = g.tendon_tangent(g.TH_DOWN)
    S.ax.plot([T(*p1)[0], T(*p2)[0]], [T(*p1)[1], T(*p2)[1]], color="tab:blue", lw=1.6)
    # wrap over the drum front then down to the web hole, then along the carriage to the ring
    path = []
    for ang in range(int(math.degrees(math.atan2(p1[1] - g.HZ, p1[0] - g.HX))), -40, -5):
        path.append((g.HX + 6 * math.cos(math.radians(ang)), g.HZ + 6 * math.sin(math.radians(ang))))
    path.append(g.to_world(11, -5.5, g.TH_DOWN))
    path.append(g.to_world(25, 0, g.TH_DOWN))
    path.append(g.to_world(35, 0, g.TH_DOWN))
    xs, ys = zip(*[T(*p) for p in path])
    S.ax.plot(xs, ys, color="tab:blue", lw=1.6)
    # return spring cord + spring (drawn along the deck)
    a0 = T(g.HX, g.HZ - 6)
    a1 = T(g.SPRING_ANCHOR_X + 30, g.HZ - 6)
    S.ax.plot([a0[0], a1[0]], [a0[1], a1[1]], color="tab:red", lw=1.2)
    zz = [(a1[0] - i * 3, a1[1] + (2 if i % 2 else -2)) for i in range(0, 14)]
    S.ax.plot(*zip(*zz), color="tab:red", lw=1.0)
    leader(S, T, (g.HX - 20, g.HZ - 6), (-25, -25), "Return spring cord, wraps the +y groove (lowering torque)")
    leader(S, T, p2, (-40, 30), "Servo spool pitch R7")
    leader(S, T, (g.HX, g.HZ + 6), (25, 35), "Drum pitch R6: tendon tension x 6 mm = lift moment")
    leader(S, T, g.to_world(25, 0, g.TH_DOWN), (25, -60), "Equalising ring (Ø4 brass ring): two strands to the jaw tendon holes")
    # sequence plot
    ax2 = S.fig.add_axes([0.60, 0.40, 0.33, 0.42])
    RS = g.SPOOL_PITCH_R
    ang = [i * 0.5 for i in range(0, 361)]
    jaw, car = [], []
    jt = res["jaw_tendon_travel_mm"]
    contact = res["jaw_travel_to_contact_mm"]
    for a in ang:
        pull = RS * math.radians(a)
        used = min(pull, contact)
        jaw.append(-g.JAW_OPEN + (g.JAW_OPEN + g.GRIP_CLOSURE) * used / contact)
        car.append(min(g.LIFT_STOW, max(0.0, (pull - contact) / g.DRUM_PITCH_R) * 180 / math.pi))
    ax2.plot(ang, car, color="tab:orange", lw=1.5, label="carriage lift (deg)")
    ax2.plot(ang, [j * 5 for j in jaw], color="tab:purple", lw=1.5, label="jaw closure x5 (deg)")
    for k, v_ in res["servo_angles_deg"].items():
        ax2.axvline(v_, color="0.6", lw=0.6, ls="--")
        ax2.text(v_ + 1, 152, k.upper(), fontsize=6, rotation=90, va="top")
    ax2.set_xlabel("servo angle (deg)", fontsize=7)
    ax2.set_ylabel("deg", fontsize=7)
    ax2.set_xlim(0, 180)
    ax2.set_ylim(-60, 155)
    ax2.tick_params(labelsize=6)
    ax2.legend(fontsize=6, loc="lower right")
    ax2.set_title("Servo sequence with a 50 mm piece (no piece: jaws close fully at 31°)", fontsize=7)
    S.note(20, 280, [
        "One tendon in series: spool -> over the drum -> web hole -> equalising ring -> both jaws.",
        "The weakest spring moves first: jaws close (0.3 N tension) before the carriage lifts (needs >"
        f" {res['t_lift_empty_N']:.1f} N). Releasing reverses it: lower, land on the stop, then open.",
    ])
    S.save("D07_tendon_routing_and_sequence")


def main():
    vols = export_all()
    res = calc()
    env = envelope()
    res["envelope"] = env
    res["printed_volumes_cm3"] = {k: round(v / 1000, 2) for k, v in vols.items()}
    res["printed_mass_g"] = {k: round(v * PETG * FILL, 1) for k, v in vols.items()}
    with open(os.path.join(OUT["calc"], "calc_results.json"), "w") as f:
        json.dump(res, f, indent=2)
    d01_general_side(res, env)
    d02_general_top_front(res, env)
    d03_carriage()
    d04_jaw()
    d05_bracket_anchor_paddle()
    d06_cradle_spool()
    d07_tendon_schematic(res)
    print(json.dumps({k: res[k] for k in res if k not in ("grip_table", "parts")}, indent=1))
    for r in res["grip_table"]:
        print(r)


if __name__ == "__main__":
    main()
