# -*- coding: utf-8 -*-
"""V5 整机布局校核（前后 x 轴串联腿组）
================================================================
架构（自下而上）：
  腿组（外展 MG90S 轴 x → 套筒臂 → 髋座 → 俯仰 MG996R + 膝 MG90S）
  底盘薄托板 140×130×4（四角悬舵机，上表面浅电池槽）
  电池 67×37×22 坐托板上
  上层薄壳（1.6 壁）罩住电池 + 主控/PCA/IMU + 屏/语音

输出：figures/fig69_整机布局_v5.png、data/layout_v5.json
"""
import json
import math
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

BASE = Path(__file__).resolve().parent
FIG = BASE / "figures"
DATA = BASE / "data"
for d in (FIG, DATA):
    d.mkdir(exist_ok=True)

CFG = json.load(open(BASE / "params_v4.json", encoding="utf-8"))
SERVO = CFG["servo_body"]

# ---- 关键尺寸 ----
PLATE_L, PLATE_W, T = 140.0, 130.0, 3.0
LEG_X, LEG_Y, Z_HIP = 93.0, 70.0, -11.4
AB_X, AB_Y = 42.0, 42.0
LEG_LEN = CFG["leg"]["H0"]                    # 108
Z_FOOT = Z_HIP - LEG_LEN                      # -119.4
SHELL_H = 46.0                                # 上壳高度（电池 22 + 电子 20 + 板）
Z_SHELL = T + SHELL_H

# ---- 质量表（g, 质心） ----
MASS = [
    ("底盘托板", 85.1, (0, 0, T / 2)),
    ("电池 2S", 100.0, (0, 0, T + 11)),
    ("上层壳", 79.4, (0, 0, T + SHELL_H / 2)),
    ("头部总成", 7.4, (PLATE_L / 2 + 8, 0, T + 26)),
    ("尾座", 7.2, (-84, 0, T - 10.5)),
    ("尾臂", 7.4, (-118, 0, T + 20)),
]
for fx in (1, -1):
    for sy in (1, -1):
        MASS += [
            (f"外展臂{fx}{sy}", 4.8, (fx * 64.3, sy * AB_Y, Z_HIP)),
            (f"髋座{fx}{sy}", 15.2, (fx * (LEG_X + 4), sy * 27.5, Z_HIP - 22)),
            (f"腿件{fx}{sy}", 28.0, (fx * (LEG_X - 12), sy * (LEG_Y + 12), Z_HIP - 38)),
            # 舵机
            ("MG90S 外展", SERVO["MG90S"]["mass_g"], (fx * AB_X, sy * AB_Y, Z_HIP)),
            ("MG996R 俯仰", SERVO["MG996R"]["mass_g"], (fx * LEG_X, sy * 45.4, Z_HIP)),
            ("MG90S 膝", SERVO["MG90S"]["mass_g"], (fx * 93.0 + 16.0, sy * 43.2, -29.4)),
        ]
MASS.append(("MG90S 尾", SERVO["MG90S"]["mass_g"], (-84, 0, T - 8)))
MASS.append(("紧固件/销轴", CFG["electronics"]["fastener_g"], (0, 0, T - 10)))
MASS.append(("电子模块/屏/6V降压", CFG["electronics"]["mass_g"], (-10, 0, T + 30)))
MASS.append(("背板", CFG["layout"]["backplane"]["mass_g"], (-10, 0, T + 30)))
for k, v in CFG["electronics"].get("aux_mass_g", {}).items():
    MASS.append((f"电子-{k}", v, (-10, 0, T + 30)))


def com():
    m = np.array([x[1] for x in MASS], float)
    p = np.array([x[2] for x in MASS], float)
    return float(m.sum()), (m[:, None] * p).sum(axis=0) / m.sum()


def main():
    total, c = com()
    h = c[2] - Z_FOOT
    roll = math.degrees(math.atan2(LEG_Y, h))
    pitch = math.degrees(math.atan2(LEG_X, h))

    print("=" * 72)
    print("V5 整机布局校核（前后 x 轴串联腿组）")
    print("=" * 72)
    print(f"  站距 {2*LEG_X:.0f}(x) × {2*LEG_Y:.0f}(y) mm   髋高 {abs(Z_HIP):.1f}   "
          f"足端 z={Z_FOOT:.1f}")
    print(f"  整机质量 {total:.1f} g   重心 ({c[0]:+.1f}, {c[1]:+.1f}, {c[2]:+.1f}) mm")
    print(f"  重心高度（距地） {h:.1f} mm")
    print(f"  侧翻角 {roll:.1f}°   纵翻角 {pitch:.1f}°   （≥30° 视为稳定）")
    print(f"  外形 {PLATE_L:.0f}×{PLATE_W:.0f} mm，总高 {Z_SHELL - Z_FOOT:.1f} mm")

    # 外展 ±25° 时足端横移
    sweep = LEG_LEN * math.sin(math.radians(25)) + abs(Z_HIP) * 0  # 近似
    print(f"  外展 ±25° → 足端横移 ±{sweep:.0f} mm，站距 {2*LEG_Y+2*sweep:.0f} mm")

    out = {"mass_g": round(total, 1), "com": [round(float(v), 1) for v in c],
           "support": [2 * LEG_X, 2 * LEG_Y], "z_foot": round(Z_FOOT, 1),
           "roll_deg": round(roll, 2), "pitch_deg": round(pitch, 2),
           "height_mm": round(Z_SHELL - Z_FOOT, 1)}
    (DATA / "layout_v5.json").write_text(json.dumps(out, ensure_ascii=False, indent=1),
                                         encoding="utf-8")

    # ---------------- 画图 ----------------
    fig, (a, b) = plt.subplots(1, 2, figsize=(15.6, 7.2),
                               gridspec_kw={"width_ratios": [1.15, 1]})

    # (a) 侧视
    a.add_patch(Rectangle((-PLATE_L / 2, 0), PLATE_L, T, fc="#9fb8d4", ec="#1f4e79"))
    a.add_patch(Rectangle((-PLATE_L / 2, T), PLATE_L, SHELL_H, fc="#e8d27a",
                          ec="#8a7420", alpha=0.35))
    a.add_patch(Rectangle((-33.5, T), 67, 22, fc="#2f6b2a", ec="#1f4e23", alpha=0.55))
    a.text(0, T + 11, "电池 67×37×22", fontsize=8, ha="center", va="center", color="white")
    a.add_patch(Rectangle((PLATE_L / 2, T + 14), 16, 24, fc="#c0392b", ec="#7b241c"))
    a.text(PLATE_L / 2 + 8, T + 26, "屏/语音", fontsize=7.5, ha="center", va="center",
           color="white", rotation=90)

    # 腿（中立位：竖直向下）
    for fx in (1, -1):
        hx = fx * LEG_X
        a.plot([hx - 12, hx - 12], [Z_HIP, Z_FOOT], color="#1f4e79", lw=5,
               solid_capstyle="round", alpha=0.85)
        a.add_patch(Rectangle((hx - 20, Z_HIP - 0.0), 40, 20, fill=False,
                              ec="#c0392b", lw=1.0, ls="--"))
        a.add_patch(Circle((hx, Z_HIP), 3, fc="w", ec="#1f4e79", lw=1.2, zorder=5))
        a.add_patch(Circle((hx, Z_HIP - 34), 3, fc="w", ec="#2e7d32", lw=1.2, zorder=5))
        a.plot([hx, hx], [Z_HIP, Z_FOOT], color="#2e9e57", lw=5,
               solid_capstyle="round", alpha=0.8)
        a.add_patch(Circle((hx, Z_FOOT), 5, fc="#2c3e50", ec="none", zorder=6))
    a.axhline(Z_FOOT, color="#7f8c8d", lw=1.0, ls=":")
    a.text(-PLATE_L / 2 - 12, Z_FOOT + 2, "地面", fontsize=8, color="#7f8c8d")

    # 重心
    a.plot(c[0], c[2], "*", ms=15, mfc="#e74c3c", mec="w", mew=1.2, zorder=10)
    a.annotate(f"重心 ({c[0]:+.0f}, {c[2]:+.0f})", (c[0], c[2]),
               textcoords="offset points", xytext=(12, 8), fontsize=8.5,
               color="#c0392b",
               arrowprops=dict(arrowstyle="->", lw=0.8, color="#c0392b"))
    a.plot([c[0], c[0]], [Z_FOOT, c[2]], ":", color="#c0392b", lw=0.9)
    a.annotate("", xy=(c[0], Z_FOOT), xytext=(c[0], Z_FOOT),
               arrowprops=dict(arrowstyle="<->", color="none"))
    a.text(c[0] + 3, (Z_FOOT + c[2]) / 2, f"{h:.0f}", fontsize=8, color="#c0392b")

    a.set_xlim(-PLATE_L / 2 - 45, PLATE_L / 2 + 40)
    a.set_ylim(Z_FOOT - 18, Z_SHELL + 12)
    a.set_aspect("equal"); a.grid(alpha=0.22, ls=":")
    a.set_xlabel("x 前 / mm"); a.set_ylabel("z 上 / mm")
    a.set_title("(a) 侧视：薄托板 + 悬挂腿组 + 上壳罩电池", fontsize=10)

    # (b) 支撑多边形 / 翻角
    poly = np.array([[LEG_X, LEG_Y], [LEG_X, -LEG_Y],
                     [-LEG_X, -LEG_Y], [-LEG_X, LEG_Y]])
    b.add_patch(Polygon(poly, closed=True, fc="#eaf1f8", ec="#1f4e79", lw=1.4, zorder=1))
    for px_, py_ in poly:
        b.add_patch(Circle((px_, py_), 6, fc="#2c3e50", ec="none", zorder=3))
    b.plot(c[0], c[1], "*", ms=14, mfc="#e74c3c", mec="w", mew=1.2, zorder=5)
    # 翻角示意
    b.plot([c[0], LEG_X], [c[1], c[1]], ":", color="#e74c3c", lw=0.9)
    b.plot([c[0] + 24, c[0] + 24], [c[1] - h * math.tan(math.radians(roll)), c[1]],
           ":", color="#e67e22", lw=1.0)
    b.annotate(f"侧翻 {roll:.1f}°", (0, -LEG_Y * 0.72), fontsize=9.5,
               color="#c0392b", ha="center",
               bbox=dict(boxstyle="round,pad=0.3", fc="w", ec="#c0392b", lw=0.8))
    b.annotate(f"纵翻 {pitch:.1f}°", (0, LEG_Y * 0.62), fontsize=9.5,
               color="#d35400", ha="center",
               bbox=dict(boxstyle="round,pad=0.3", fc="w", ec="#d35400", lw=0.8))
    b.annotate(f"站距 x {2*LEG_X:.0f}", (0, -LEG_Y - 16), fontsize=8.5, ha="center",
               color="#1f4e79")
    b.annotate(f"站距 y {2*LEG_Y:.0f}", (LEG_X + 36, 0), fontsize=8.5, ha="center",
               color="#1f4e79", rotation=90)
    b.set_xlim(-LEG_X - 48, LEG_X + 58)
    b.set_ylim(-LEG_Y - 40, LEG_Y + 40)
    b.set_aspect("equal"); b.grid(alpha=0.22, ls=":")
    b.set_xlabel("x 前 / mm"); b.set_ylabel("y 左 / mm")
    b.set_title(f"(b) 支撑多边形：{2*LEG_X:.0f}×{2*LEG_Y:.0f}，翻角 ≥{min(roll,pitch):.0f}°",
                fontsize=10)

    fig.tight_layout()
    fig.savefig(FIG / "fig69_整机布局_v5.png", dpi=190)
    print(f"  图：{FIG / 'fig69_整机布局_v5.png'}")


if __name__ == "__main__":
    main()
