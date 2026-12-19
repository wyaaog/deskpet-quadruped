﻿﻿﻿﻿﻿# -*- coding: utf-8 -*-
"""单腿机构动态演示（详细标注）+ SolidWorks 可导入的 DXF 草图
================================================================
输出：
  figures/leg_animation.gif   带坐标、杆长、角度标注的运动动画
  figures/leg_frame_*.png     关键帧静图（-30° / 0° / +30°）
  data/leg_linkage.dxf        中立位连杆几何
"""
import json
import math
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

from leg_analysis import solve_leg

BASE = Path(__file__).resolve().parent
FIG = BASE / "figures"
DATA = BASE / "data"
FIG.mkdir(exist_ok=True)
DATA.mkdir(exist_ok=True)

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
plt.rcParams["font.monospace"] = ["Consolas", "SimHei", "DejaVu Sans Mono"]


def _minor_arc(a, b):
    """返回从角 a 到角 b 的劣弧 (theta1, theta2)"""
    d = (b - a + 180.0) % 360.0 - 180.0
    return (a, a + d) if d >= 0 else (a + d, a)


def _put_link_label(txt, p, q, text, offset=4.0):
    """把标注放到杆件中点并向法向偏移，文字沿杆方向"""
    p, q = np.asarray(p, float), np.asarray(q, float)
    mid = (p + q) / 2.0
    d = q - p
    ang = math.degrees(math.atan2(d[1], d[0]))
    nrm = np.array([-d[1], d[0]]) / (np.linalg.norm(d) + 1e-9)
    pos = mid + nrm * offset
    if ang > 90:
        ang -= 180
    elif ang < -90:
        ang += 180
    txt.set_position(pos)
    txt.set_rotation(ang)
    txt.set_rotation_mode("anchor")
    txt.set_text(text)


def animate(cfg, leg, res, path):
    D = np.array([leg["Dx"], leg["Dy"]])
    n = len(res["pitch"])
    lim = cfg["joint"]

    fig = plt.figure(figsize=(12.2, 8.4))
    gs = fig.add_gridspec(1, 2, width_ratios=[1.15, 1.0], wspace=0.08)
    ax = fig.add_subplot(gs[0, 0])
    panel = fig.add_subplot(gs[0, 1])
    panel.axis("off")

    ln_thigh, = ax.plot([], [], "-", color="#1f4e79", lw=8, solid_capstyle="round", zorder=3)
    ln_shank, = ax.plot([], [], "-", color="#2e7d32", lw=8, solid_capstyle="round", zorder=3)
    ln_coup, = ax.plot([], [], "-", color="#c62828", lw=4, zorder=2)
    ln_dash, = ax.plot([], [], "--", color="#c62828", lw=1, alpha=0.45, zorder=1)
    ln_trail, = ax.plot([], [], "-", color="0.62", lw=1.6, zorder=1)
    pt_foot, = ax.plot([], [], "o", color="#000000", ms=10, zorder=6)
    pt_tail, = ax.plot([], [], "o", color="#c62828", ms=3, zorder=5)

    for pt in (np.zeros(2), D):
        ax.plot([pt[0] - 13, pt[0] + 13], [pt[1], pt[1]], "-", color="k", lw=2, zorder=2)
        for x in np.arange(pt[0] - 13, pt[0] + 14, 5):
            ax.plot([x, x - 4], [pt[1], pt[1] - 5], "-", color="k", lw=1, zorder=2)

    ln_knee_arc, = ax.plot([], [], "-", color="#2e7d32", lw=1.6, zorder=4)
    ln_mu_arc, = ax.plot([], [], "-", color="#c62828", lw=1.6, zorder=4)

    t_knee = ax.text(0, 0, "", color="#2e7d32", fontsize=9,
                     bbox=dict(fc="white", ec="none", alpha=0.8, pad=1))
    t_mu = ax.text(0, 0, "", color="#c62828", fontsize=9,
                   bbox=dict(fc="white", ec="none", alpha=0.8, pad=1))
    bb = dict(fc="white", ec="none", alpha=0.8, pad=1)
    t_l1 = ax.text(0, 0, "", color="#1f4e79", fontsize=10, fontweight="bold", bbox=bb)
    t_l2 = ax.text(0, 0, "", color="#2e7d32", fontsize=10, fontweight="bold", bbox=bb)
    t_l3 = ax.text(0, 0, "", color="#c62828", fontsize=10, fontweight="bold", bbox=bb)

    lbl = {}
    for k in ("O2", "D", "A", "C", "F"):
        lbl[k], = ax.plot([], [], "s", ms=5, color="k", zorder=7)
    t_pt = {k: ax.text(0, 0, "", fontsize=8.5, color="0.15", zorder=8,
                       bbox=dict(fc="white", ec="none", alpha=0.8, pad=0.8))
            for k in lbl}

    ax.plot(0, 0, "o", color="#000000", ms=12, zorder=9)
    ax.plot(D[0], D[1], "o", color="#000000", ms=9, zorder=9)

    allp = np.vstack([res["A"], res["C"], res["foot"]])
    ax.set_xlim(allp[:, 0].min() - 45, allp[:, 0].max() + 40)
    ax.set_ylim(allp[:, 1].min() - 42, 22)
    ax.set_aspect("equal")
    ax.grid(alpha=0.25, ls=":")
    ax.set_xlabel("x / mm（向前）")
    ax.set_ylabel("y / mm（向上）")
    ax.set_title("单腿四连杆运动学仿真    髋俯仰行程 %.0f° ~ %+.0f°"
                 % (lim["hip_pitch_min_deg"], lim["hip_pitch_max_deg"]), fontsize=12)

    def update(i):
        A, C, F = res["A"][i], res["C"][i], res["foot"][i]
        th1, th2 = res["thigh_abs"][i], res["shank_abs"][i]

        ln_thigh.set_data([0, A[0]], [0, A[1]])
        ln_shank.set_data([A[0], F[0]], [A[1], F[1]])
        ln_coup.set_data([D[0], C[0]], [D[1], C[1]])
        ln_dash.set_data([A[0], C[0]], [A[1], C[1]])
        ln_trail.set_data(res["foot"][:i + 1, 0], res["foot"][:i + 1, 1])
        pt_foot.set_data([F[0]], [F[1]])
        pt_tail.set_data([C[0]], [C[1]])

        _put_link_label(t_l1, [0, 0], A, "L1=%.0f" % leg["L1_thigh"], 7.0)
        _put_link_label(t_l2, A, F, "L2=%.0f" % leg["L2_shank"], -7.0)
        _put_link_label(t_l3, D, C, "L3=%.0f" % leg["L3_coupler"], -8.0)

        a1 = math.degrees(math.atan2(A[1], A[0]))
        a2 = math.degrees(math.atan2((F - A)[1], (F - A)[0]))
        t1, t2 = _minor_arc(a1, a2)
        th = np.radians(np.linspace(t1, t2, 24))
        ln_knee_arc.set_data(A[0] + 20 * np.cos(th), A[1] + 20 * np.sin(th))
        am = math.radians((t1 + t2) / 2.0)
        t_knee.set_position((A[0] + 27 * math.cos(am), A[1] + 27 * math.sin(am)))
        t_knee.set_text("膝 %.1f°" % abs(res["knee_rel"][i]))

        ac1 = math.degrees(math.atan2((A - C)[1], (A - C)[0]))
        ac2 = math.degrees(math.atan2((D - C)[1], (D - C)[0]))
        m1, m2 = _minor_arc(ac1, ac2)
        thm = np.radians(np.linspace(m1, m2, 24))
        ln_mu_arc.set_data(C[0] + 13 * np.cos(thm), C[1] + 13 * np.sin(thm))
        amm = math.radians((m1 + m2) / 2.0)
        t_mu.set_position((C[0] + 19 * math.cos(amm), C[1] + 19 * math.sin(amm)))
        t_mu.set_text("μ%.0f°" % res["mu"][i])

        pts = {"O2": (np.zeros(2), 8, 10), "D": (D, -74, 10),
               "A": (A, 10, 4), "C": (C, -58, -14), "F": (F, 10, -10)}
        for k, (p, dx, dy) in pts.items():
            lbl[k].set_data([p[0]], [p[1]])
            t_pt[k].set_position((p[0] + dx, p[1] + dy))
            t_pt[k].set_text("%s(%.1f, %.1f)" % (k, p[0], p[1]))

        panel.clear()
        panel.axis("off")
        rows = [
            ("关节坐标", ""),
            ("  O2 髋俯仰", "(%7.1f, %7.1f)" % (0, 0)),
            ("  D  机架", "(%7.1f, %7.1f)" % (D[0], D[1])),
            ("  A  膝", "(%7.1f, %7.1f)" % (A[0], A[1])),
            ("  C  连杆", "(%7.1f, %7.1f)" % (C[0], C[1])),
            ("  F  足端", "(%7.1f, %7.1f)" % (F[0], F[1])),
            ("", ""),
            ("杆长 / mm", ""),
            ("  L1 大腿", "%8.1f" % leg["L1_thigh"]),
            ("  L2 小腿", "%8.1f" % leg["L2_shank"]),
            ("  L3 连杆", "%8.1f" % leg["L3_coupler"]),
            ("  rC  A→C", "%8.1f" % leg["rC"]),
            ("  βC", "%8.1f°" % leg["betaC_deg"]),
            ("", ""),
            ("角度 / °", ""),
            ("  θ1 俯仰", "%9.1f" % res["pitch"][i]),
            ("  α1 大腿", "%9.1f" % th1),
            ("  α2 小腿", "%9.1f" % th2),
            ("  δ  膝角", "%9.1f" % res["knee_rel"][i]),
            ("  μ  传动角", "%9.1f" % res["mu"][i]),
        ]
        y = 0.98
        for a, b in rows:
            if a == "":
                y -= 0.022
                continue
            panel.text(0.02, y, a, fontsize=10.5, family="Microsoft YaHei", va="top",
                       fontweight="bold" if b == "" else "normal")
            panel.text(0.56, y, b, fontsize=10.5, family="Microsoft YaHei", va="top",
                       ha="left")
            y -= 0.046
        panel.text(0.02, y - 0.02,
                   "行程 %.0f°，传动角许可 ≥ %.0f°"
                   % (lim["hip_pitch_max_deg"] - lim["hip_pitch_min_deg"],
                      cfg["synthesis"]["mu_min_deg"]),
                   fontsize=9.5, color="0.3", va="top")

        return ()

    frames = list(range(n)) + list(range(n - 2, 0, -1))
    ani = FuncAnimation(fig, update, frames=frames, interval=45, blit=False)
    ani.save(path, writer=PillowWriter(fps=22), dpi=95)
    plt.close(fig)
    print("动画已保存：", path)


def export_dxf(leg, res, path):
    import ezdxf
    from ezdxf.enums import TextEntityAlignment

    i0 = int(np.argmin(np.abs(res["pitch"])))
    A, C, F = res["A"][i0], res["C"][i0], res["foot"][i0]
    D = np.array([leg["Dx"], leg["Dy"]])

    doc = ezdxf.new("R2010")
    doc.units = ezdxf.units.MM
    msp = doc.modelspace()

    def line(p, q, layer):
        msp.add_line((float(p[0]), float(p[1])), (float(q[0]), float(q[1])),
                     dxfattribs={"layer": layer})

    doc.layers.add("THIGH", color=5)
    doc.layers.add("SHANK", color=3)
    doc.layers.add("COUPLER", color=1)
    doc.layers.add("JOINT", color=7)

    line([0, 0], A, "THIGH")
    line(A, F, "SHANK")
    line(D, C, "COUPLER")
    line(A, C, "COUPLER")
    for p in ([0, 0], A, C, D, F):
        msp.add_circle((float(p[0]), float(p[1])), 1.5, dxfattribs={"layer": "JOINT"})

    for p, name in [([0, 0], "O2"), (A, "A"), (C, "C"), (D, "D"), (F, "FOOT")]:
        msp.add_text(name, height=3.0, dxfattribs={"layer": "JOINT"}).set_placement(
            (float(p[0]) + 2, float(p[1]) + 3), align=TextEntityAlignment.LEFT)

    doc.saveas(path)
    print("DXF 已保存：", path)


def main():
    cfg = json.load(open(BASE / "params.json", encoding="utf-8"))
    leg = cfg["leg"]
    pitches = np.arange(cfg["joint"]["hip_pitch_min_deg"],
                        cfg["joint"]["hip_pitch_max_deg"] + 0.01, 1.0)
    res = solve_leg(leg, pitches)
    animate(cfg, leg, res, FIG / "leg_animation.gif")
    export_dxf(leg, res, DATA / "leg_linkage.dxf")


if __name__ == "__main__":
    main()

