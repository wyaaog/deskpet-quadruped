# -*- coding: utf-8 -*-
"""P5.3 上层机身壳（双层方案 · V4.2 外展定稿）
坐标：x 前、y 左、z 上；底部 z=0（扣在底盘 z=13 对合面上）
壳尺寸：156×128×36 mm，壁厚 1.6mm
散热：顶面六边形阵列 Ø8×Ø10（降压模块正上方）
加强：4 纵 2 横筋
前壁：头部接口（OLED 屏框 + SU-03T 麦克风）
后壁：Type-C 充电口 + TP5100 固定位
底部：与底盘 6 安装柱对接的 M3 通孔

输出：body/body_upper.{stl,step}，figures/fig62_上层机身.png
"""
import json
import math
from pathlib import Path

import numpy as np
import trimesh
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

# --- 几何参数（V5：与 140×130 底盘对合，内高 46 容纳电池 22 + 电子 20） ---
BL = 140.0           # 长（x）
BW = 130.0           # 宽（y，同底盘托板）
BH = 46.0            # 高（z，内部主控空间）
T = 1.6              # 壁厚（薄壁 + 筋）
CX, CY = BL / 2, BW / 2

# 散热阵列（顶面六边形，孔 Ø8，孔心距 10）
# 降压模块：35×6×22，贴顶面内壁
BUCK_SIZE = [35.0, 6.0, 22.0]
BUCK_POS = [0.0, 44.0]   # x, y（沿用 params）
HEX_D = 8.0              # 孔直径
HEX_PITCH = 10.0         # 孔中心距
HEX_OFFSET = BUCK_POS    # 阵列中心对准降压

# 加强筋（侧壁内表面，纵向）
RIB_T = 1.2              # 筋厚（突出内壁）
RIB_H = 10.0             # 筋高（沿 z）
# 4 根纵向筋：两侧壁各 2 根
RIB_X = [-40, 40]        # 前后位置（对称）

# 底部安装凸台位置（与底盘安装孔一致）与凸台尺寸
MOUNT_POSTS = [(64, 59), (64, -59), (-64, 59), (-64, -59), (0, 59), (0, -59)]
BOSS_HALF, BOSS_H = 5.5, 8.0

# 前壁头部接口
OLED_SIZE = [27.3, 27.3, 5.0]   # 屏幕模块
OLED_ACTIVE = [21.74, 10.86]    # 有效显示区
OLED_CY = 0.0                    # y 中心
OLED_CZ = BH - 15.0              # z 中心（靠上）
SU03T_SIZE = [28.0, 14.0, 5.0]  # SU-03T 语音模块
MIC_HOLE_D = 2.0
MIC_CY = 25.0                    # 麦克风偏右

# 后壁 Type-C 充电口
TYPE_C_W = 8.5                   # Type-C 口宽
TYPE_C_H = 4.5                   # Type-C 口高
TP5100_SIZE = [30.0, 15.0, 8.0]  # TP5100 充电板


def build():
    p = Part("body_upper")

    # ---- 外壳主体（底部敞开） ----
    p.box(CX - T, CX, -CY + T, CY - T, 0, BH)     # 前壁
    p.box(-CX, -CX + T, -CY + T, CY - T, 0, BH)   # 后壁
    p.box(-CX, CX, CY - T, CY, 0, BH)             # 左壁
    p.box(-CX, CX, -CY, -CY + T, 0, BH)           # 右壁
    p.box(-CX, CX, -CY, CY, BH - T, BH)           # 顶板

    # ---- 内部加强筋（纵向，侧壁内表面，4 根） ----
    # 左内壁：y = CY - T，筋向左（内侧）突出
    for rx in RIB_X:
        p.box(rx - RIB_T / 2, rx + RIB_T / 2,
              CY - T - RIB_T, CY - T,
              BH - RIB_H - T, BH - T)
    # 右内壁：y = -CY + T，筋向右（内侧）突出
    for rx in RIB_X:
        p.box(rx - RIB_T / 2, rx + RIB_T / 2,
              -CY + T, -CY + T + RIB_T,
              BH - RIB_H - T, BH - T)
    # 2 根横向筋（前后壁内侧，向中心突出）
    # 前壁内侧：x = CX - T，筋向后突出
    p.box(CX - T - RIB_T, CX - T,
          -CY + T + 5, CY - T - 5,
          BH - RIB_H - T, BH - T)
    # 后壁内侧：x = -CX + T，筋向前突出
    p.box(-CX + T, -CX + T + RIB_T,
          -CY + T + 5, CY - T - 5,
          BH - RIB_H - T, BH - T)

    # ---- 顶部六边形散热阵列（降压模块正上方） ----
    hex_rows = 3
    hex_cols = 5
    for row in range(hex_rows):
        for col in range(hex_cols):
            hx = HEX_OFFSET[0] - (hex_cols - 1) * HEX_PITCH / 2 + col * HEX_PITCH
            hy = HEX_OFFSET[1] - (hex_rows - 1) * HEX_PITCH / 2 + row * HEX_PITCH
            if row % 2 == 1:
                hx += HEX_PITCH / 2
            if abs(hx) < CX - T - 1 and abs(hy) < CY - T - 1:
                p.hole("z", HEX_D / 2, BH - T - 1, BH + 1, hx, hy)

    # ---- 前壁头部接口 ----
    oled_x = CX
    # OLED 屏主孔（大圆柱，从外到内）
    p.hole("x", OLED_SIZE[0] / 2 + 0.5, oled_x - T - 1, oled_x + 1,
           OLED_CY, OLED_CZ)
    # 屏 4 角 M2 孔
    for dy in (-OLED_SIZE[1] / 2 + 2, OLED_SIZE[1] / 2 - 2):
        for dz in (-OLED_SIZE[1] / 2 + 2, OLED_SIZE[1] / 2 - 2):
            p.hole("x", 1.1, oled_x - T - 2, oled_x + 1, OLED_CY + dy, OLED_CZ + dz)

    # SU-03T 麦克风孔（前壁右侧，Ø2）
    p.hole("x", MIC_HOLE_D / 2, CX - T - 1, CX + 1, MIC_CY, 4.0)

    # SU-03T 安装凸台（前壁内侧）
    p.box(CX - T - SU03T_SIZE[0], CX - T,
          MIC_CY - SU03T_SIZE[1] / 2, MIC_CY + SU03T_SIZE[1] / 2,
          OLED_CZ - SU03T_SIZE[2] / 2, OLED_CZ + SU03T_SIZE[2] / 2)
    for dy in (-SU03T_SIZE[1] / 2 + 1.5, SU03T_SIZE[1] / 2 - 1.5):
        p.hole("x", 1.1, CX - T - SU03T_SIZE[0] - 1, CX - T + 1,
               MIC_CY + dy, OLED_CZ)

    # ---- 后壁 Type-C 充电口（矩形开口，正对 TP5100 板顶部接口） ----
    tc_x = -CX
    p.holes.append(("box", (tc_x - 1, tc_x + T,
                            -TYPE_C_W / 2, TYPE_C_W / 2,
                            8.0, 8.0 + TYPE_C_H)))

    # TP5100 固定位（后壁内侧，30×15 板贴底，整体在壳内）
    p.box(tc_x + T, tc_x + T + TP5100_SIZE[0],
          -TP5100_SIZE[1] / 2, TP5100_SIZE[1] / 2,
          0.0, TP5100_SIZE[2])
    for dy in (-TP5100_SIZE[1] / 2 + 3, TP5100_SIZE[1] / 2 - 3):
        p.hole("z", 1.1, 3.0, TP5100_SIZE[2] + 1,
               tc_x + T + TP5100_SIZE[0] / 2, dy)

    # ---- 底部 6 个安装凸台：坐底盘上表面，与端壁/侧壁正面融合，自下而上 M3 拧入 ----
    for px, py in MOUNT_POSTS:
        p.box(px - BOSS_HALF, px + BOSS_HALF,
              py - BOSS_HALF, py + BOSS_HALF, 0.0, BOSS_H)
        p.hole("z", 1.25, -1.0, BOSS_H - 1.0, px, py)         # Ø2.5 自攻底孔 7 mm

    # ---- 底部加强翻边（壳内 3mm 高，不再凸出壳底，避免嵌入底盘） ----
    # 前翻边
    p.box(CX - 3, CX, -CY + 3, CY - 3, 0.0, 3.0)
    # 后翻边
    p.box(-CX, -CX + 3, -CY + 3, CY - 3, 0.0, 3.0)
    # 左翻边
    p.box(-CX + 3, CX - 3, CY - 3, CY, 0.0, 3.0)
    # 右翻边
    p.box(-CX + 3, CX - 3, -CY, -CY + 3, 0.0, 3.0)

    # ---- 侧壁走线口（底部各 1 ×Ø6，避开中间安装凸台） ----
    p.hole("y", 3.0, CY - 1, CY + 1, 40.0, T + 4.0)
    p.hole("y", 3.0, -CY - 1, -CY + 1, 40.0, T + 4.0)

    return p


def draw(m):
    cols = {"body_upper": "#d6b64a"}
    fig, ax = plt.subplots(1, 2, figsize=(15.2, 6.4))
    a, b = ax

    # 顶视
    tri = m.vertices[m.faces][:, :, :2]
    a.add_collection(PolyCollection(tri, facecolors=cols["body_upper"],
                                     edgecolors="none", alpha=0.9))
    # 散热阵列
    for row in range(3):
        for col in range(5):
            hx = HEX_OFFSET[0] - 20 + col * 10
            hy = HEX_OFFSET[1] - 10 + row * 10
            if row % 2 == 1:
                hx += 5
            if abs(hx) < CX - 2 and abs(hy) < CY - 2:
                a.add_patch(plt.Circle((hx, hy), 4, fc="#333", ec="none"))
    a.add_patch(plt.Rectangle(
        (HEX_OFFSET[0] - 17.5, HEX_OFFSET[1] - 3), 35, 6,
        fill=False, ec="#e67e22", lw=1.2, ls="--"))
    a.annotate("降压模块 35×6", HEX_OFFSET,
               xytext=(0, HEX_OFFSET[1] + 20), fontsize=8,
               arrowprops=dict(arrowstyle="->", lw=0.8), ha="center")
    # OLED
    a.add_patch(plt.Rectangle(
        (CX - 27.3, OLED_CY - 13.65), 27.3, 27.3,
        fill=False, ec="#c0392b", lw=1.2))
    a.add_patch(plt.Rectangle(
        (CX, -4.25), 8.5, 4.5,
        fill=False, ec="#2f6b2a", lw=1.2))

    a.set_xlim(-CX - 10, CX + 10); a.set_ylim(-CY - 10, CY + 10)
    a.set_aspect("equal"); a.grid(alpha=0.22, ls=":")
    a.set_xlabel("x 前 / mm"); a.set_ylabel("y 左 / mm")
    a.set_title(f"(a) 顶视 上层机身 {BL:.0f}×{BW:.0f}×{BH:.0f}：六边形散热 + OLED + Type-C", fontsize=10)

    # 侧视
    tri2 = m.vertices[m.faces][:, :, [0, 2]]
    b.add_collection(PolyCollection(tri2, facecolors=cols["body_upper"],
                                     edgecolors="none", alpha=0.9))
    b.set_xlim(-CX - 10, CX + 10); b.set_ylim(-5, BH + 5)
    b.set_aspect("equal"); b.grid(alpha=0.22, ls=":")
    b.set_xlabel("x 前 / mm"); b.set_ylabel("z 上 / mm")
    b.set_title(f"(b) 侧视：1.6mm 薄壁 + 4 纵 2 横筋 + 壳内翻边 + 6 安装角撑", fontsize=10)

    # 侧视标注
    b.add_patch(plt.Rectangle(
        (CX, OLED_CZ - 13.65), 5, 27.3,
        fill=False, ec="#c0392b", lw=1.2))
    b.add_patch(plt.Rectangle(
        (-CX - 1, -2.25), 3, 4.5,
        fill=False, ec="#2f6b2a", lw=1.2))

    fig.tight_layout()
    fig.savefig(FIG / "fig62_上层机身.png", dpi=190)


def main():
    print("=" * 68)
    print(f"上层机身壳 {BL:.0f}×{BW:.0f}×{BH:.0f} mm  壁厚 {T} mm  散热孔 Ø{HEX_D}×Ø{HEX_PITCH}")
    print(f"  加强筋：4 纵 + 2 横   底部 6 安装凸台（自下而上 M3）")
    print(f"  前壁：OLED 屏口 + SU-03T 麦克风")
    print(f"  后壁：Type-C Ø{TYPE_C_W}×{TYPE_C_H} + TP5100 固定")
    print("=" * 68)

    p = build()
    m = p.mesh()

    vol_cm3 = float(m.volume) / 1000.0
    mass_g = float(m.volume) * DENS
    print(f"  体积 {vol_cm3:.2f} cm³  质量 {mass_g:.1f} g  "
          f"水密{'是' if m.is_watertight else '否'}  "
          f"包围盒 {np.round(m.extents, 1)}")

    m.export(OUT / "body_upper.stl")
    try:
        cq.exporters.export(to_cq(p), str(OUT / "body_upper.step"))
    except Exception as e:
        print(f"  [警告] STEP 导出跳过：{e}")

    draw(m)
    print(f"\n  STL/STEP：{OUT}")
    print(f"  图：{FIG / 'fig62_上层机身.png'}")


if __name__ == "__main__":
    main()
