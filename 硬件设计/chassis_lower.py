# -*- coding: utf-8 -*-
"""V5 底盘托板（前后 x 轴串联腿组方案）
================================================================
坐标：x 前、y 左、z 上；托板上表面 z=4、下表面 z=0

与 V4.2 的根本差别：
  - 底盘不再是"深槽 + 侧壁"，而是一块 140×130×4 的薄托板
  - 电池槽改为上表面浅凹（电池坐在托板上，被上层壳罩住）
  - 外展舵机不再贴侧壁，而是悬在托板下方四角，轴沿前后（x）
  - 六根 M3 安装柱对上壳

输出：chassis/chassis_v5.stl、figures/fig66_底盘v5.png
"""
import math
from pathlib import Path

import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import Rectangle

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

BASE = Path(__file__).resolve().parent
OUT = BASE / "chassis"
FIG = BASE / "figures"
for d in (OUT, FIG):
    d.mkdir(exist_ok=True)

# ---------------- 外形 ----------------
PLATE_L, PLATE_W, T = 140.0, 130.0, 4.0
CX, CY = PLATE_L / 2, PLATE_W / 2

# ---------------- 腿组 ----------------
# 外展舵机与俯仰舵机整体外移，使 MG996R（x 跨 40.7）完全落在托板投影（±70）之外。
# MG996R 中心 ±93 → 本体 72.65..113.35，外展旋转扫掠（z 最高 +9.3）不再撞托板/上壳。
AB_X = 42.0        # 外展舵机中心 x
AB_Y = 42.0        # 外展舵机中心 y = 外展轴线
Z_HIP = -11.4      # 外展/俯仰轴线高度
LEG_X = 93.0       # 俯仰舵机中心 x = 腿 O2 的 x
LEG_Y = 70.0       # 腿 O2 的 y

# MG90S 轴沿 x 时的包络 (x, y, z)
M90 = (28.5, 12.2, 22.8)

# 电池（坐托板上）
BAT = (67.0, 37.0, 22.0)
BAT_WALL = 1.5

# 上壳安装孔（从底盘下方拧 M3 进入壳体凸台；避开四角外展舵机）
MOUNT_POSTS = [(64, 59), (64, -59), (-64, 59), (-64, -59), (0, 59), (0, -59)]
POST_R, POST_H, POST_D = 3.5, 12.0, 2.6


def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = min(x0, x1), max(x0, x1)
    y0, y1 = min(y0, y1), max(y0, y1)
    z0, z1 = min(z0, z1), max(z0, z1)
    m = trimesh.creation.box(extents=(x1 - x0, y1 - y0, z1 - z0))
    m.apply_translation(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
    return m


def cyl(axis, r, a0, a1, c1, c2, n=48):
    a0, a1 = min(a0, a1), max(a0, a1)
    m = trimesh.creation.cylinder(radius=r, height=a1 - a0, sections=n)
    if axis == "z":
        m.apply_translation((c1, c2, (a0 + a1) / 2))
    elif axis == "x":
        m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0]))
        m.apply_translation(((a0 + a1) / 2, c1, c2))
    else:
        m.apply_transform(trimesh.transformations.rotation_matrix(-math.pi / 2, [1, 0, 0]))
        m.apply_translation((c1, (a0 + a1) / 2, c2))
    return m


def diff(solids, cuts):
    body = trimesh.boolean.union(solids, engine="manifold")
    if cuts:
        body = trimesh.boolean.difference([body] + cuts, engine="manifold")
    return body


def build():
    S, C = [], []

    # ---- 托板 ----
    S.append(box(-CX, CX, -CY, CY, 0, T))

    # ---- 电池槽（上表面凹 3 mm 定位） ----
    C.append(box(-BAT[0] / 2 - 1, BAT[0] / 2 + 1,
                 -BAT[1] / 2 - 1, BAT[1] / 2 + 1, T - 3.0, T + 1))

    # ---- 尾座 2×M3 自攻底孔（尾座从下方伸入底盘后缘拧入） ----
    for sy in (-1, 1):
        C.append(cyl("z", 1.25, -1.0, T + 1, -66.0, sy * 8.5))

    # ---- 四角外展舵机座（悬在托板下） ----
    for fx in (1, -1):
        for sy in (1, -1):
            cx, cy = fx * AB_X, sy * AB_Y
            w = M90[0] / 2 + 3.0      # x 半宽
            d = M90[1] / 2 + 2.5      # y 半深
            S.append(box(cx - w, cx + w, cy - d, cy + d, -26.0, 0.0))
            # 内腔（舵机从下往上塞）
            C.append(box(cx - M90[0] / 2 - 0.3, cx + M90[0] / 2 + 0.3,
                         cy - M90[1] / 2 - 0.3, cy + M90[1] / 2 + 0.3,
                         -23.4, 0.6))
            # 轴让位（朝外，供外展套筒穿过座壁）
            C.append(cyl("x", 6.6, cx + fx * w - 3, cx + fx * w + 3, cy, Z_HIP))
            # 侧向出线口
            C.append(box(cx - 6, cx + 6, cy + sy * (d - 2.5), cy + sy * (d + 1),
                         -20.0, -8.0))

    # ---- 上壳安装孔（自下而上 M3：Ø3.4 过孔 + 下方 Ø6×2.4 沉台） ----
    for px, py in MOUNT_POSTS:
        C.append(cyl("z", 1.7, -1.0, T + 1, px, py))
        C.append(cyl("z", 3.0, -0.2, T - 1.6, px, py))

    # ---- PCB 支撑柱 4 根（背板 z28，M2.5 从上往下拧） ----
    for px, py in ((-44, 34), (44, 34), (-44, -34), (44, -34)):
        S.append(cyl("z", 3.5, T, 28.0, px, py))
        C.append(cyl("z", 1.1, 21.0, 29.0, px, py))

    # ---- 舵机过线槽：每条腿 1 个（16×8）+ 尾舵机 1 个（10×8） ----
    for fx in (1, -1):
        for sy in (1, -1):
            C.append(box(fx * 34, fx * 50, sy * 52, sy * 60, -1.0, T + 1))
    C.append(box(-68.0, -58.0, 22.0, 30.0, -1.0, T + 1))

    # ---- 前后减重槽 ----
    for gx in (1, -1):
        C.append(box(gx * 42 - 22, gx * 42 + 22, -22, 22, -1.5, 1.0))

    return diff(S, C)


def draw(m):
    fig, ax = plt.subplots(1, 2, figsize=(15.0, 6.4))
    a, b = ax

    tri = m.vertices[m.faces][:, :, :2]
    a.add_collection(PolyCollection(tri, facecolors="#9fb8d4", edgecolors="none", alpha=0.92))
    a.set_xlim(-CX - 55, CX + 55)
    a.set_ylim(-CY - 30, CY + 30)
    a.set_aspect("equal"); a.grid(alpha=0.25, ls=":")
    a.set_xlabel("x 前 / mm"); a.set_ylabel("y 左 / mm")
    a.set_title("(a) 俯视：薄托板 + 四角外展舵机座（轴沿 x）", fontsize=10)

    for fx in (1, -1):
        for sy in (1, -1):
            a.add_patch(Rectangle((fx * AB_X - 17, sy * AB_Y - 9), 34, 18,
                                  fill=False, ec="#c0392b", lw=1.2, ls="--"))
            a.annotate("外展轴", (fx * AB_X, sy * AB_Y), fontsize=7,
                       color="#c0392b", ha="center", va="center")
    a.add_patch(Rectangle((-BAT[0] / 2, -BAT[1] / 2), BAT[0], BAT[1],
                          fill=False, ec="#2f6b2a", lw=1.2))
    a.annotate(f"电池 {BAT[0]:.0f}×{BAT[1]:.0f}", (0, 0), fontsize=8,
               color="#2f6b2a", ha="center", va="center")
    for px, py in MOUNT_POSTS:
        a.add_patch(plt.Circle((px, py), 3.0, fill=False, ec="#2c3e50", lw=0.8))

    tri2 = m.vertices[m.faces][:, :, [0, 2]]
    b.add_collection(PolyCollection(tri2, facecolors="#9fb8d4", edgecolors="none", alpha=0.92))
    b.set_xlim(-CX - 55, CX + 55)
    b.set_ylim(-32, 22)
    b.set_aspect("equal"); b.grid(alpha=0.25, ls=":")
    b.set_xlabel("x 前 / mm"); b.set_ylabel("z 上 / mm")
    b.set_title("(b) 侧视：舵机悬挂托板下，髋点 z = %.1f" % Z_HIP, fontsize=10)
    b.add_patch(Rectangle((-BAT[0] / 2, T - 3), BAT[0], 3, fill=False,
                          ec="#2f6b2a", lw=1.0, ls="--"))
    b.plot([0], [T], "o", ms=5, mfc="w", mec="#1f4e79", mew=1.4)

    fig.tight_layout()
    fig.savefig(FIG / "fig66_底盘v5.png", dpi=190)


def main():
    print("=" * 68)
    print(f"V5 底盘托板  {PLATE_L:.0f}×{PLATE_W:.0f}×{T:.0f}")
    print(f"  外展舵机轴心 ±{AB_X:.0f}, ±{AB_Y:.0f}, z={Z_HIP:.1f}")
    print(f"  俯仰轴 x=±{LEG_X:.0f}  y=±{LEG_Y:.0f}  → 站距 {2*LEG_X:.0f} × {2*LEG_Y:.0f}")
    print("=" * 68)

    m = build()
    vol = abs(float(m.volume)) / 1000.0
    print(f"  体积 {vol:.2f} cm³  质量 {vol*1.24:.1f} g  "
          f"水密{'是' if m.is_watertight else '否'}  包围盒 {np.round(m.extents,1)}")
    m.export(OUT / "chassis_v5.stl")
    draw(m)
    print(f"  STL：chassis/chassis_v5.stl")
    print(f"  图：figures/fig66_底盘v5.png")


if __name__ == "__main__":
    main()
