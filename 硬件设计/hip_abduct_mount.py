# -*- coding: utf-8 -*-
"""V5 外展臂（套筒 + 臂 + 法兰，轴沿前后 x）
================================================================
链条：外展 MG90S（轴 x）→ 套筒绕 x 转 → 臂沿 x → 法兰 → 髋座

与 V4.2 的差别：连接方向由"左右 y"改为"前后 x"。
套筒与舵机轴同轴，绕 x 旋转时整个下游（髋座 + 两条舵机 + 腿）绕 x 侧倾，
即外展动作；足端横移量 = 腿长 × sin(外展角)，与 V4.2 一致。

坐标：整机 x 前 / y 左 / z 上；本文件以"左前腿"为基准建模。

输出：hip_abduct/abduct_F.stl（前腿 ×2 左右镜像）
      hip_abduct/abduct_R.stl（后腿 ×2 左右镜像）
      figures/fig67_外展臂v5.png
"""
import math
from pathlib import Path

import numpy as np
import trimesh
from shapely.geometry import Polygon
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import Rectangle, Circle

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

BASE = Path(__file__).resolve().parent
OUT = BASE / "hip_abduct"
FIG = BASE / "figures"
for d in (OUT, FIG):
    d.mkdir(exist_ok=True)

# 与外展舵机 / 髋座的接口（整体外移，保证 MG996R 出托板投影）
AB_X, AB_Y, Z_HIP = 42.0, 42.0, -11.4
M90 = (28.5, 12.2, 22.8)          # 轴沿 x 时的包络
SHAFT_END = AB_X + M90[0] / 2      # 56.25 舵机轴端 x

SLEEVE_R = 6.0      # 套筒外径 Ø12（穿过舵机座壁孔）
BORE_R = 3.0        # 舵盘轴孔 Ø6
ARM_X0 = 59.5       # 矩形臂起点（舵机座外侧，避免侵入座壁）
ARM_L = 13.75       # 套筒总长（56.25 → 70.0，法兰恰好到托板边缘）
FLG_X = 2.65        # 法兰厚（70.0 → 72.65，完全在托板投影外）
FLG_HY = 19.0       # 法兰半高（y=23..61，向上延伸贴到髋座背板）
FLG_HZ = 11.0       # 法兰半宽（z，上限 -0.4，避让托板 z=0）
M2_R, M2_D = 6.0, 1.05   # 舵盘孔分布半径 / 孔半径
M3_D = 1.7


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


def corner_cut_yz(y0, z0, sy, sz, c, x0, x1):
    """在 (y0,z0) 外角切 45° 倒角（y-z 平面内三角形，沿 x 拉伸）"""
    tri = Polygon([(y0, z0), (y0 + sy * c, z0), (y0, z0 + sz * c)])
    m = trimesh.creation.extrude_polygon(tri, height=x1 - x0)
    v = np.column_stack([m.vertices[:, 2] + x0, m.vertices[:, 0], m.vertices[:, 1]])
    return trimesh.Trimesh(v, m.faces, process=False)


def build_arm():
    """左前腿基准：舵机轴沿 +x"""
    x0 = SHAFT_END                    # 40.25
    x1 = x0 + ARM_L                   # 66.25
    xf = x1 + FLG_X                   # 68.75 法兰外侧面
    S, C = [], []

    # 套筒（从舵机轴端开始，穿过座壁）
    S.append(cyl("x", SLEEVE_R, x0, x1, AB_Y, Z_HIP))
    # 矩形臂（只在座外，避免与舵机座干涉）
    S.append(box(ARM_X0, x1, AB_Y - 5.0, AB_Y + 5.0, Z_HIP - 5.0, Z_HIP + 5.0))
    # 法兰（垂直 x，装髋座）
    S.append(box(x1, xf, AB_Y - FLG_HY, AB_Y + FLG_HY, Z_HIP - FLG_HZ, Z_HIP + FLG_HZ))
    # 法兰根部三角筋
    for sz in (1, -1):
        S.append(box(x1 - 8, x1, AB_Y - 4, AB_Y + 4,
                     Z_HIP + sz * 4, Z_HIP + sz * (FLG_HZ - 1)))

    # 舵盘轴孔
    C.append(cyl("x", BORE_R, x0 - 1, x0 + 8, AB_Y, Z_HIP))
    # 舵盘 4×M2
    for k in range(4):
        a = math.radians(90 * k)
        C.append(cyl("x", M2_D, x0 - 1, x0 + 6,
                     AB_Y + M2_R * math.cos(a), Z_HIP + M2_R * math.sin(a)))
    # 法兰 2×M3（与髋座背板 y≈25 处对位）
    for dz in (-6.0, 6.0):
        C.append(cyl("x", M3_D, x1 - 2, xf + 2, 25.0, Z_HIP + dz))
    # 套筒减重
    for k in range(3):
        a = math.radians(120 * k + 30)
        C.append(cyl("x", 2.6, x0 + 10, x1 - 1,
                     AB_Y + 4.4 * math.cos(a), Z_HIP + 4.4 * math.sin(a)))
    # 法兰外形倒角（1.5 mm × 45°，纯外观）
    for y0, sy in ((AB_Y - FLG_HY, 1), (AB_Y + FLG_HY, -1)):
        for z0, sz in ((Z_HIP - FLG_HZ, 1), (Z_HIP + FLG_HZ, -1)):
            C.append(corner_cut_yz(y0, z0, sy, sz, 1.5, x1, xf))

    return diff(S, C)


def mirror_x(m):
    mm = m.copy()
    v = mm.vertices.copy()
    v[:, 0] = -v[:, 0]
    mm.vertices = v
    mm.faces = mm.faces[:, ::-1]
    return mm


def draw(m_f, m_r):
    fig = plt.figure(figsize=(14.6, 6.2))
    a = fig.add_subplot(121)
    b = fig.add_subplot(122)

    for m, c, lb in ((m_f, "#4f86a8", "前腿"), (m_r, "#2e7d5b", "后腿")):
        tri = m.vertices[m.faces][:, :, [0, 1]]
        a.add_collection(PolyCollection(tri, facecolors=c, edgecolors="none", alpha=0.92))

    a.add_patch(Rectangle((SHAFT_END - 14.3, AB_Y - 6.1), 28.5, 12.2,
                          fill=False, ec="#c0392b", lw=1.1, ls="--"))
    a.annotate("外展 MG90S", (SHAFT_END - 2, AB_Y + 9), fontsize=8, color="#c0392b",
               ha="center")
    a.plot([SHAFT_END - 4, SHAFT_END + 40], [AB_Y, AB_Y], ":", color="#7f8c8d", lw=1)
    a.annotate("x 轴（前后）", (SHAFT_END + 22, AB_Y - 9), fontsize=8, color="#7f8c8d")
    a.set_xlim(0, 90)
    a.set_ylim(10, 80)
    a.set_aspect("equal"); a.grid(alpha=0.22, ls=":")
    a.set_xlabel("x 前 / mm"); a.set_ylabel("y 左 / mm")
    a.set_title("(a) 俯视：前/后腿外展臂（套筒沿 x）", fontsize=10)

    for m, c in ((m_f, "#4f86a8"),):
        tri = m.vertices[m.faces][:, :, [0, 2]]
        b.add_collection(PolyCollection(tri, facecolors=c, edgecolors="none", alpha=0.92))
    b.add_patch(Rectangle((SHAFT_END - 14.3, Z_HIP - 11.4), 28.5, 22.8,
                          fill=False, ec="#c0392b", lw=1.1, ls="--"))
    b.plot(SHAFT_END + 18, Z_HIP, "o", ms=5, mfc="w", mec="#1f4e79", mew=1.4)
    b.annotate("法兰 → 髋座", (SHAFT_END + 26, Z_HIP + 16), fontsize=8,
               ha="center", color="#1f4e79")
    b.set_xlim(0, 90)
    b.set_ylim(-32, 24)
    b.set_aspect("equal"); b.grid(alpha=0.22, ls=":")
    b.set_xlabel("x 前 / mm"); b.set_ylabel("z 上 / mm")
    b.set_title("(b) 侧视：套筒 / 臂 / 法兰同高，法兰 4×M3", fontsize=10)

    fig.tight_layout()
    fig.savefig(FIG / "fig67_外展臂v5.png", dpi=190)


def main():
    print("=" * 68)
    print("V5 外展臂：MG90S（轴 x）→ 套筒 → 臂 → 法兰 → 髋座")
    print(f"  套筒 x {SHAFT_END:.1f}..{SHAFT_END+ARM_L:.1f}   法兰厚 {FLG_X} mm")
    print("=" * 68)

    mf = build_arm()
    mr = mirror_x(mf)
    for n, m in (("abduct_F", mf), ("abduct_R", mr)):
        vol = abs(float(m.volume)) / 1000.0
        print(f"  {n}  体积 {vol:.2f} cm³  质量 {vol*1.24:.1f} g  "
              f"水密{'是' if m.is_watertight else '否'}")
        m.export(OUT / (n + ".stl"))

    draw(mf, mr)
    print(f"  STL：{OUT}")
    print(f"  图：{FIG / 'fig67_外展臂v5.png'}")


if __name__ == "__main__":
    main()
