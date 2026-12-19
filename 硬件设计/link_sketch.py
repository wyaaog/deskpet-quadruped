# -*- coding: utf-8 -*-
"""10 号曲柄2 T 型化 + 推杆端臂缩短 —— 二维草图（腿平面：x 前 / y 上，O2 原点）"""
import math

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, FancyArrowPatch

import hip_bracket_v3 as H

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

O2 = np.array([0.0, 0.0])
A = np.array(H.A, float)
F = np.array(H.F, float)
# 改动前的旧值（固定写死，便于对照）
E0 = 16.0 * np.array([math.cos(math.radians(-30.0)), math.sin(math.radians(-30.0))])
Q0 = 30.0 * np.array([math.cos(math.radians(150.0)), math.sin(math.radians(150.0))])
K0 = A + 30.0 * np.array([math.cos(math.radians(150.0)), math.sin(math.radians(150.0))])
CS = np.array(H.CS, float)
P10 = E0 + CS

# ---- 新方案 ----
R2N = 20.0                      # 曲柄2 Q 臂 / 小腿 K 臂：30 -> 20
QANG = 150.0
E1 = np.array([math.sqrt(16.0 ** 2 - 10.0 ** 2), 10.0])   # E 臂长 16，抬到 y=+10（横杆水平）
Q1 = R2N * np.array([math.cos(math.radians(QANG)), math.sin(math.radians(QANG))])
K1 = A + R2N * np.array([math.cos(math.radians(QANG)), math.sin(math.radians(QANG))])
P11 = E1 + CS
STEM = np.array([0.0, 10.0])    # 竖杆：O2 -> 横杆中点正上方


def bar(ax, p, q, w, c, alpha=1.0, ls="-", z=2):
    ax.plot([p[0], q[0]], [p[1], q[1]], color=c, lw=w, alpha=alpha,
            linestyle=ls, solid_capstyle="round", zorder=z)


def pin(ax, p, r=1.4, c="#111"):
    ax.add_patch(Circle(p, r, fc="w", ec=c, lw=1.4, zorder=6))


def dim(ax, p, q, txt, off=(0, 4), fs=7.5, color="#555"):
    ax.annotate("", xy=p, xytext=q,
                arrowprops=dict(arrowstyle="<->", color=color, lw=0.9,
                                shrinkA=0, shrinkB=0, mutation_scale=7))
    m = (np.array(p) + np.array(q)) / 2
    ax.text(m[0] + off[0], m[1] + off[1], txt, fontsize=fs, color=color, ha="center")


def base(ax):
    """大腿 / 小腿 / 膝舵机 / 曲柄1 / 连杆 公共部分"""
    bar(ax, O2, A, 13, "#1f4e79", 0.9, z=3)              # 大腿
    bar(ax, A, F, 10, "#2e7d32", 0.9, z=3)               # 小腿
    ax.add_patch(Circle(O2, 5.5, fc="#dce6f1", ec="#1f4e79", lw=1.4, zorder=4))
    ax.add_patch(Rectangle(CS - (11.4, 6.1), 22.8, 12.2, fill=False,
                           ec="#2e7d32", lw=1.1, ls="--", zorder=5))
    ax.text(CS[0], CS[1] - 11.5, "MG90S 膝（叠层内侧）", fontsize=7,
            color="#2e7d32", ha="center")
    pin(ax, O2); pin(ax, A)
    ax.text(-3.5, 2.5, "O2（俯仰舵机轴）", fontsize=7.5, color="#1f4e79")
    ax.text(A[0] - 8, A[1] - 7, "A 膝", fontsize=7.5, color="#2e7d32")


def draw_current(ax, ghost=False):
    a = 0.35 if ghost else 1.0
    ls = (0, (4, 3)) if ghost else "-"
    c2 = "#7f8c8d" if ghost else "#c0392b"
    cr = "#7f8c8d" if ghost else "#7d3c98"
    cp = "#7f8c8d" if ghost else "#8e44ad"
    pr = "#7f8c8d" if ghost else "#e67e22"
    kw = dict(alpha=a, ls=ls)
    bar(ax, E0, Q0, 7, c2, **kw)                       # 10 曲柄2（直杆过 O2）
    bar(ax, CS, P10, 5, cr, **kw)                      # 11 曲柄1
    bar(ax, P10, E0, 4.5, cp, **kw)                    # 12 连杆
    bar(ax, Q0, K0, 4.5, pr, **kw)                     # 13 推杆
    bar(ax, A, K0, 6, "#27ae60", **kw)                 # 9 小腿的 K 摇杆臂
    if not ghost:
        for p, t, off in ((E0, "E（接连杆12）", (6, -10)),
                          (Q0, "Q（接推杆13）", (-10, 6)),
                          (K0, "K（推杆端）", (-12, -8)),
                          (P10, "P1", (5, -9)), (CS, "Cs 膝舵机轴", (4, -5))):
            pin(ax, p)
            ax.text(p[0] + off[0], p[1] + off[1], t, fontsize=7.5, color="#333")


def draw_new(ax):
    bar(ax, A, K1, 6, "#27ae60", z=4)                  # 9 缩短后的 K 臂
    bar(ax, E1, Q1, 8, "#c0392b", z=4)                 # 10 横杆
    bar(ax, O2, STEM, 8, "#c0392b", z=4)               # 10 竖杆
    bar(ax, CS, P11, 5, "#7d3c98", z=4)                # 11
    bar(ax, P11, E1, 4.5, "#8e44ad", z=4)              # 12
    bar(ax, Q1, K1, 4.5, "#e67e22", z=4)               # 13
    for p, t, off in ((E1, "E′", (7, 2)), (Q1, "Q′", (-12, 2)),
                      (K1, "K′", (-14, -8)), (P11, "P1′", (7, 2))):
        pin(ax, p)
        ax.text(p[0] + off[0], p[1] + off[1], t, fontsize=8, color="#c0392b")
    ax.text(1.5, 5.0, "竖杆\n接 O2", fontsize=7, color="#c0392b")


def main():
    fig, (a, b) = plt.subplots(1, 2, figsize=(14.4, 7.4))

    # ---------- (a) 现方案 ----------
    ax = a
    base(ax)
    draw_current(ax)
    dim(ax, E0, Q0, "直杆 E–Q 过 O2", (16, 8))
    dim(ax, CS, P10, "连杆 24.1", (14, 2))
    dim(ax, Q0, K0, "推杆 64", (-14, -2))
    ax.annotate("", xy=Q0, xytext=K0,
                arrowprops=dict(arrowstyle="<->", color="#8e44ad", lw=0.8))
    ax.text(-44, -10, "Q/K 臂 30", fontsize=8, color="#c0392b", rotation=-58)
    ax.text(-14, -36, "推杆距大腿 30", fontsize=8, color="#e67e22")
    ax.set_title("(a) 现方案：10 号直杆过 O2，Q/K 臂 30，推杆离大腿 30", fontsize=10)

    # ---------- (b) 新方案 ----------
    ax = b
    base(ax)
    draw_current(ax, ghost=True)
    draw_new(ax)
    dim(ax, E1, Q1, "横杆 29.8（y=+10）", (0, 5))
    dim(ax, O2, STEM, "竖杆 10", (3, 0))
    dim(ax, Q1, K1, "推杆 64（长度不变）", (16, 0))
    ax.text(-42, -12, "Q′/K′ 臂 20", fontsize=8, color="#c0392b", rotation=-58)
    ax.text(-12, -30, "推杆距大腿 20", fontsize=8, color="#e67e22")
    ax.annotate("上移 10 mm", xy=(0, 10), xytext=(14, 18),
                fontsize=8, color="#c0392b",
                arrowprops=dict(arrowstyle="->", color="#c0392b", lw=1.0))
    ax.annotate("大腿", xy=(-20, -32), xytext=(-52, -20), fontsize=8, color="#1f4e79",
                arrowprops=dict(arrowstyle="->", color="#1f4e79", lw=0.9))
    ax.set_title("(b) 新方案：10 号 T 型（横杆抬高 10）+ Q/K 臂 30→20", fontsize=10)

    for ax in (a, b):
        ax.set_aspect("equal")
        ax.grid(alpha=0.2, ls=":")
        ax.set_xlim(-78, 44)
        ax.set_ylim(-124, 40)
        ax.set_xlabel("x 前 / mm")
        ax.set_ylabel("y 上 / mm")

    txt = ("改动\n"
           "· 10 号曲柄2：直杆 → T 型；横杆两端 E/Q 分别接连杆(12)和推杆(13)，\n"
           "  竖杆接 O2 俯仰舵机轴；横杆整体比现在抬高 10 mm\n"
           "· 10 号 Q 臂 30 → 20；9 号 K 臂 30 → 20（推杆端缩短）\n"
           "· 13 号推杆长度仍 64（平行四边形的对边 = 大腿长），只是整体靠近大腿 10 mm\n\n"
           "影响\n"
           "· 膝传动比仍 1:1（两段平行四边形都没变），只需重装舵盘相位约 +69°\n"
           "· 推杆/销轴受力按 30/20 = 1.5 倍增加，M3 销剪切与杆件屈曲要复核\n"
           "· 12 号连杆、11 号曲柄1 长度不变（24.1 / 16），10 号与 9 号需重画")
    fig.text(0.012, 0.015, txt, fontsize=7.6, va="bottom",
             bbox=dict(boxstyle="round,pad=0.5", fc="#eef4fa", ec="#4a6d8c"))
    fig.tight_layout(rect=(0, 0.19, 1, 1))
    out = "figures/fig71_连杆改动草图.png"
    fig.savefig(out, dpi=190, facecolor="white")
    print("  图：", out)


if __name__ == "__main__":
    main()
