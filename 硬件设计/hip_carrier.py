# -*- coding: utf-8 -*-
"""V5 髋座（俯仰 MG996R + 膝 MG90S 同板固定）
================================================================
解决 V4.2 的三个问题：
  1) 膝舵机不再"悬空"：与俯仰舵机共用同一块背板，刚性连接
  2) 俯仰舵机不再穿模：两个舵机整体位于腿叠层（y 70~94）内侧，
     与大腿/小腿/四杆机构完全不重叠
  3) 膝舵机轴端正好落在 crank1 层（y=84），无需加长轴

坐标：整机 x 前 / y 左 / z 上；以"左前腿"为基准建模。
腿件仍沿用 hip_bracket_v3 的腿坐标系（O2 在原点）。

输出：hip_carrier/carrier_F.stl（前腿 ×2 左右镜像）
      hip_carrier/carrier_R.stl（后腿 ×2 左右镜像）
      figures/fig68_髋座v5.png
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
from matplotlib.patches import Rectangle

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

BASE = Path(__file__).resolve().parent
OUT = BASE / "hip_carrier"
FIG = BASE / "figures"
for d in (OUT, FIG):
    d.mkdir(exist_ok=True)

# ---------------- 整机接口 ----------------
LEG_X, LEG_Y, Z_HIP = 93.0, 70.0, -11.4
FLANGE_X1 = 72.65          # 外展臂法兰外表面（= 托板投影边界 70 + 2.65）
X_IN = FLANGE_X1           # 背板起点 x
X_OUT = LEG_X + 20.35      # 113.35 背板终点 x（覆盖 MG996R 全宽）

# 俯仰 MG996R（轴沿 y）：本体 36.5 + 轴 6.4 = 42.9，轴端必须落在 LEG_Y=70
P_Y0 = LEG_Y - 42.9        # 27.1   本体后端面
P_BACK = 23.0              # 背板外表面
P_Z = Z_HIP                # -11.4

# 膝 MG90S（轴沿 y）：本体整体落在腿叠层内侧（y < 61）。
# 膝轴 Cs 由 (0,-34) 上移到 (16,-18)：上移 16 mm、前移 16 mm，
# 大腿前摆 45° 无接触（步态只需 ±7°）；原位置前摆约 13° 就会扫到膝轴。
# 四连杆是平行四边形（Cs 平移、不转动），连杆长度自动等于 |O2Cs| = 24.1，
# 舵盘相位与 1:1 传动不变。Cs_xy 已写回 params_v4.json，曲柄1/连杆随之重建。
K_DX, K_DY = 16.0, -18.0
K_CX = LEG_X + K_DX           # 109.0 膝轴 x
K_Z = Z_HIP + K_DY            # -29.4 膝轴 z
K_Y0 = 32.0
K_PLATE = (27.5, 32.0)
K_PLATE_Z = (-44.0, -22.8)                               # 膝板 z 范围（与横梁搭接 6 mm）
K_SHAFT_Y0 = K_Y0 + 28.5      # 60.5 舵机轴端
K_CRANK_Y = 84.0              # crank1 层

T = 4.0                    # 板厚
M3 = 1.7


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


def corner_cut(x0, z0, sx, sz, c, y0, y1):
    """在 (x0,z0) 外角切 45° 倒角（x-z 平面内三角形，沿 y 拉伸）"""
    tri = Polygon([(x0, z0), (x0 + sx * c, z0), (x0, z0 + sz * c)])
    m = trimesh.creation.extrude_polygon(tri, height=y1 - y0)
    v = np.column_stack([m.vertices[:, 0], m.vertices[:, 2] + y0, m.vertices[:, 1]])
    return trimesh.Trimesh(v, m.faces[:, ::-1], process=False)


def build_carrier(fx=1):
    """髋座：fx=+1 前腿 / fx=-1 后腿
    后腿与后外展一样做 x 镜像（背板、立柱、法兰口），
    但膝舵机始终装在"腿局部前方"（+x），因为四条腿本身不镜像。
    """
    cx = LEG_X * fx
    S, C = [], []

    # ---- 俯仰舵机背板（x 覆盖 MG996R 全宽 40.7） ----
    S.append(box(fx * X_IN, fx * X_OUT, P_BACK, P_Y0, -34.0, -2.0))
    # ---- 外侧立柱（纵向刚度） ----
    S.append(box(fx * X_OUT, fx * (X_OUT + 4.0), P_BACK, K_PLATE[1], -58.0, -2.0))
    # ---- 膝舵机安装板（腿局部 x：-16.35 ~ +31） ----
    S.append(box(cx - 16.35, cx + 31.0, K_PLATE[0], K_PLATE[1],
                 K_PLATE_Z[0], K_PLATE_Z[1]))
    # ---- 底部横梁 ----
    S.append(box(fx * X_IN, fx * X_OUT, P_BACK, K_PLATE[0], -46.0, -38.0))

    # ---- 外展法兰对接 2×M3（沿 x，打在背板内侧 y≈25 处） ----
    for dz in (-6.0, 6.0):
        C.append(cyl("x", M3, fx * (X_IN - 8), fx * (X_IN + 10), 25.0, P_Z + dz))

    # ---- 俯仰舵机 4×M3（耳孔 34 × 16，沿 y 穿背板） ----
    for dx in (-17.0, 17.0):
        for dz in (-8.0, 8.0):
            C.append(cyl("y", M3, P_BACK - 1, P_Y0 + 1, cx + dx, P_Z + dz))

    # ---- 膝舵机 2×M3（跨距 27.5，沿 y 穿安装板；始终在腿局部前方） ----
    for dx in (-13.75, 13.75):
        C.append(cyl("y", M3, K_PLATE[0] - 1, K_PLATE[1] + 1, cx + K_DX + dx, K_Z))

    # ---- 膝板减重 ----
    C.append(box(cx + K_DX - 12, cx + K_DX + 12, K_PLATE[0] + 1.5, K_PLATE[1] - 1.5,
                 -38.0, -26.0))

    # ---- 外形倒角（2 mm × 45°，纯外观） ----
    xa, xb = min(fx * X_IN, fx * X_OUT), max(fx * X_IN, fx * X_OUT)
    for x0, sx in ((xa, 1), (xb, -1)):
        for z0, sz in ((-34.0, 1), (-2.0, -1)):
            C.append(corner_cut(x0, z0, sx, sz, 2.0, P_BACK, P_Y0))
    for x0, sx in ((cx - 16.35, 1), (cx + 31.0, -1)):
        for z0, sz in ((K_PLATE_Z[0], 1), (K_PLATE_Z[1], -1)):
            C.append(corner_cut(x0, z0, sx, sz, 2.0, K_PLATE[0], K_PLATE[1]))

    return diff(S, C)


def build_o2_shaft(fx=1):
    """O2 加长轴：舵盘 y=70 → 曲柄2 层 y=88（穿大腿 Ø5.2 孔，需扩至 Ø6.2）"""
    m = cyl("y", 3.0, 70.0, 90.0, LEG_X * fx, Z_HIP)
    hub = cyl("y", 5.0, 86.0, 90.0, LEG_X * fx, Z_HIP)
    return trimesh.boolean.union([m, hub], engine="manifold")


def build_knee_shaft(fx=1):
    """膝轴延长套：套住 MG90S 输出轴，跨过腿叠层把转动送到 crank1（y=84）"""
    kx = LEG_X * fx + K_DX
    a = cyl("y", 4.5, 54.0, 62.0, kx, K_Z)          # Ø9 套筒段
    b = cyl("y", 3.5, 62.0, K_CRANK_Y, kx, K_Z)     # Ø7 主体
    c = cyl("y", 1.45, K_CRANK_Y, K_CRANK_Y + 4.0, kx, K_Z)   # Ø2.9 插入 crank1
    body = trimesh.boolean.union([a, b, c], engine="manifold")
    bore = cyl("y", 3.1, 53.5, 60.8, kx, K_Z)
    return trimesh.boolean.difference([body, bore], engine="manifold")


def mirror_x(m):
    """兼容旧调用：整件 x 镜像（V5 前后髋座现已分别由 build_carrier(±1) 生成）"""
    mm = m.copy()
    v = mm.vertices.copy()
    v[:, 0] = -v[:, 0]
    mm.vertices = v
    mm.faces = mm.faces[:, ::-1]
    return mm


def draw(m_f, m_r, shaft):
    fig = plt.figure(figsize=(15.0, 6.6))
    a = fig.add_subplot(121)
    b = fig.add_subplot(122)

    for m, c in ((m_f, "#9dbfd8"),):
        tri = m.vertices[m.faces][:, :, [0, 2]]
        a.add_collection(PolyCollection(tri, facecolors=c, edgecolors="none", alpha=0.9))
    # 俯仰舵机
    a.add_patch(Rectangle((LEG_X - 20.35, P_Z - 19.7 / 2), 40.7, 19.7,
                          fill=False, ec="#c0392b", lw=1.4, ls="--"))
    a.annotate("MG996R 俯仰", (LEG_X, P_Z + 14), fontsize=8, color="#c0392b", ha="center")
    # 膝舵机
    a.add_patch(Rectangle((K_CX - 11.4, K_Z - 6.1), 22.8, 12.2,
                          fill=False, ec="#2e7d32", lw=1.4, ls="--"))
    a.annotate("MG90S 膝", (K_CX, K_Z - 12), fontsize=8, color="#2e7d32", ha="center")
    a.annotate("", xy=(K_CX, K_Z), xytext=(LEG_X, P_Z),
               arrowprops=dict(arrowstyle="<->", color="#7f8c8d", lw=0.9))
    a.text((LEG_X + K_CX) / 2 + 2, (P_Z + K_Z) / 2 + 3,
           "Cs 24.1\n上移 16", fontsize=7.5, color="#7f8c8d")
    a.set_xlim(48, 128)
    a.set_ylim(-70, 12)
    a.set_aspect("equal"); a.grid(alpha=0.22, ls=":")
    a.set_xlabel("x 前 / mm"); a.set_ylabel("z 上 / mm")
    a.set_title("(a) 侧视：两舵机同框，Cs 上移到 (16,-18)", fontsize=10)

    tri = m_f.vertices[m_f.faces][:, :, [1, 2]]
    b.add_collection(PolyCollection(tri, facecolors="#9dbfd8", edgecolors="none", alpha=0.9))
    tri2 = shaft.vertices[shaft.faces][:, :, [1, 2]]
    b.add_collection(PolyCollection(tri2, facecolors="#2c3e50", edgecolors="none", alpha=0.95))
    b.add_patch(Rectangle((P_BACK, P_Z - 19.7 / 2), P_Y0 - P_BACK, 19.7,
                          fill=False, ec="#c0392b", lw=1.2, ls="--"))
    b.add_patch(Rectangle((K_Y0, K_Z - 6.1), 28.5, 12.2,
                          fill=False, ec="#2e7d32", lw=1.2, ls="--"))
    b.annotate("膝 MG90S 本体在叠层内侧", (K_Y0 + 14, K_Z + 10), fontsize=7.5,
               color="#2e7d32", ha="center")
    for yv, lb in ((70, "舵盘面 / O2"), (84, "crank1 层")):
        b.axvline(yv, color="#8e44ad", lw=0.8, ls=":")
        b.text(yv, 8, lb, fontsize=7, color="#8e44ad", ha="center", rotation=0)
    b.set_xlim(18, 96)
    b.set_ylim(-64, 12)
    b.set_aspect("equal"); b.grid(alpha=0.22, ls=":")
    b.set_xlabel("y 左 / mm（腿叠层方向）"); b.set_ylabel("z 上 / mm")
    b.set_title("(b) 背视：舵机全部在腿叠层内侧，不侵入连杆", fontsize=10)

    fig.tight_layout()
    fig.savefig(FIG / "fig68_髋座v5.png", dpi=190)


def main():
    print("=" * 68)
    print("V5 髋座：俯仰 MG996R + 膝 MG90S 同板固定")
    print(f"  俯仰轴 (y={LEG_Y:.1f})  膝轴 Cs=({K_DX:.1f},{K_DY:.1f}) "
          f"(x={K_CX:.1f}, z={K_Z:.1f})  较原始上移 {34.0 + K_DY:.1f} mm")
    print(f"  两舵机均位于 y < {LEG_Y:.0f}（腿叠层内侧），与四杆机构无重叠")
    print("=" * 68)

    mf = build_carrier(1)
    mr = build_carrier(-1)
    shaft = build_o2_shaft(1)
    kshaft = build_knee_shaft(1)

    for n, m in (("carrier_F", mf), ("carrier_R", mr)):
        vol = abs(float(m.volume)) / 1000.0
        print(f"  {n}  体积 {vol:.2f} cm³  质量 {vol*1.24:.1f} g  "
              f"水密{'是' if m.is_watertight else '否'}  bbox {np.round(m.extents,1)}")
        m.export(OUT / (n + ".stl"))
    for n, m in (("o2_shaft", shaft), ("knee_shaft", kshaft)):
        sv = abs(float(m.volume)) / 1000.0
        print(f"  {n:11s} 体积 {sv:.2f} cm³  质量 {sv*1.24:.1f} g")
        m.export(OUT / (n + ".stl"))

    draw(mf, mr, shaft)
    print(f"  STL：{OUT}")
    print(f"  图：{FIG / 'fig68_髋座v5.png'}")


if __name__ == "__main__":
    main()
