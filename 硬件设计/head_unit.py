# -*- coding: utf-8 -*-
"""P5.4 头部组件（简化版）：OLED 屏框 + SU-03T 语音仓
整体打印件，装在上层机身前壁外部
坐标：x 前（向外），y 左，z 上；x=0 为机身前壁

输出：body/head_unit.{stl,step}，figures/fig63_头部.png
"""
import json
from pathlib import Path

import numpy as np
import cadquery as cq
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

from cadlib import Part, to_cq

BASE = Path(__file__).resolve().parent
OUT = BASE / "body"
FIG = BASE / "figures"
for d in (OUT, FIG):
    d.mkdir(exist_ok=True)

CFG = json.load(open(BASE / "params_v4.json", encoding="utf-8"))
PR = CFG["print"]
DENS = PR["density_g_cm3"] / 1000.0


def build():
    p = Part("head_unit")

    # ---- 背板（贴机身前壁，x ∈ [-2, 0]） ----
    # 背板尺寸：够大，包含 OLED + SU-03T
    BW = 36.0      # 背板宽（y）
    BH = 52.0      # 背板高（z）
    p.box(-2.0, 0.0, -BW / 2, BW / 2, -BH / 2, BH / 2)

    # ---- OLED 屏框（背板上半部分，x 向外） ----
    # OLED 中心：y=0, z=BH/2 - 27.3/2 - 2 ≈ 11.1
    OLED_CZ = BH / 2 - 15.65     # 中心 z
    OFRAME = 1.5                  # 框壁厚
    OT = 5.0 + OFRAME            # 框总厚（含止口）

    # 屏框主体（围一圈，中间空）
    ow0, ow1 = -13.65 - OFRAME, 13.65 + OFRAME  # y
    oz0 = OLED_CZ - 13.65 - OFRAME               # z 下
    oz1 = OLED_CZ + 13.65 + OFRAME               # z 上
    ox0 = 0.0                                     # 紧贴背板外表面
    ox1 = ox0 + OT                                # 向外

    # 框四壁（掏空中间的显示窗口）
    # 上壁
    p.box(ox0, ox1, ow0, ow1, oz1 - 1.5, oz1)
    # 下壁
    p.box(ox0, ox1, ow0, ow1, oz0, oz0 + 1.5)
    # 左壁
    p.box(ox0, ox1, ow0, ow0 + 1.5, oz0 + 1.5, oz1 - 1.5)
    # 右壁
    p.box(ox0, ox1, ow1 - 1.5, ow1, oz0 + 1.5, oz1 - 1.5)

    # 显示窗口前表面（保护玻璃占位 + 透光）
    # 中间的中空区域就是窗口

    # OLED 模块 4 角 M2 固定孔（前后贯通背板+框）
    for dy in (-13.65 + 2, 13.65 - 2):
        for dz in (-13.65 + 2, 13.65 - 2):
            p.hole("x", 1.1, -2.5, ox1 + 1, dy, OLED_CZ + dz)

    # ---- SU-03T 语音仓（背板下半部分右侧） ----
    SU_CY = 10.0                  # 中心 y（OLED 下方靠右）
    SU_CZ = -BH / 2 + 14.0        # 中心 z
    SW, SH, ST = 28.0, 14.0, 3.0

    # 仓壳（从背板向外伸出）
    su_x0, su_x1 = 0.0, 0.0 + ST
    su_y0, su_y1 = SU_CY - SW / 2, SU_CY + SW / 2
    su_z0, su_z1 = SU_CZ - SH / 2, SU_CZ + SH / 2
    p.box(su_x0, su_x1, su_y0, su_y1, su_z0, su_z1)

    # 麦克风孔（前壁 Ø2）
    p.hole("x", 1.0, su_x1 - 0.5, su_x1 + 1.5, SU_CY, SU_CZ + 3.0)

    # SU-03T 2×M2 固定孔
    for dy in (-SW / 2 + 3, SW / 2 - 3):
        p.hole("x", 1.1, -2.5, su_x1 + 1, SU_CY + dy, SU_CZ)

    # ---- 背板固定孔（4 角 M2） ----
    for dy in (-BW / 2 + 3, BW / 2 - 3):
        for dz in (-BH / 2 + 3, BH / 2 - 3):
            p.hole("x", 1.1, -2.5, 0.5, dy, dz)

    return p


def draw(m):
    fig, ax = plt.subplots(1, 2, figsize=(14.2, 6.4))
    cols = {"head": "#c0392b"}
    tri = m.vertices[m.faces][:, :, :2]
    ax[0].add_collection(PolyCollection(tri, facecolors=cols["head"], edgecolors="none", alpha=0.9))
    ax[0].set_xlim(-30, 30); ax[0].set_ylim(-30, 35)
    ax[0].set_aspect("equal"); ax[0].grid(alpha=0.22, ls=":")
    ax[0].set_xlabel("y 左 / mm"); ax[0].set_ylabel("z 上 / mm")
    ax[0].set_title("(a) 前面（朝向观众）", fontsize=10)

    tri2 = m.vertices[m.faces][:, :, [0, 2]]
    ax[1].add_collection(PolyCollection(tri2, facecolors=cols["head"], edgecolors="none", alpha=0.9))
    ax[1].set_xlim(-10, 15); ax[1].set_ylim(-30, 35)
    ax[1].set_aspect("equal"); ax[1].grid(alpha=0.22, ls=":")
    ax[1].set_xlabel("x 前 / mm"); ax[1].set_ylabel("z 上 / mm")
    ax[1].set_title("(b) 侧视（x 前伸）", fontsize=10)

    fig.tight_layout()
    fig.savefig(FIG / "fig63_头部.png", dpi=190)


def main():
    print("=" * 68)
    print("头部组件：OLED 屏框 + SU-03T 语音仓（简化整体打印件）")
    print("=" * 68)

    p = build()
    m = p.mesh()

    vol = float(m.volume) / 1000.0
    mass = float(m.volume) * DENS
    print(f"  体积 {vol:.2f} cm³  质量 {mass:.1f} g  "
          f"水密{'是' if m.is_watertight else '否'}  "
          f"包围盒 {np.round(m.extents, 1)}")

    m.export(OUT / "head_unit.stl")
    try:
        cq.exporters.export(to_cq(p), str(OUT / "head_unit.step"))
    except Exception as e:
        print(f"  [警告] STEP 跳过：{e}")

    draw(m)
    print(f"\n  STL/STEP：{OUT}")
    print(f"  图：{FIG / 'fig63_头部.png'}")


if __name__ == "__main__":
    main()
