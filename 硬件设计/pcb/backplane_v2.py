# -*- coding: utf-8 -*-
"""背板 v2：100×80 水平板（z=28），板框 / 定位孔 / 连接器位置
输出：pcb/backplane_v2_outline.dxf、pcb/backplane_v2.png、pcb/backplane_v2_placement.csv
坐标：板中心为原点，x 前、y 左（与机架一致），元件全部在板背面（朝下）
"""
import csv
from pathlib import Path

import ezdxf
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, FancyBboxPatch

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

BASE = Path(__file__).resolve().parent
BW, BH, R = 100.0, 80.0, 3.0
HOLES = [(-44, 34), (44, 34), (-44, -34), (44, -34)]
HOLE_D = 2.5

# 背面模块（电气本体，插件焊/排母）
MODULES = [
    ("Black Pill 53×21", -20, 33, 19, 40),
    ("PCA9685 42×20", -42, 0, -39, -19),
    ("HC-05 27×13", -47, -20, 19, 32),
    ("MPU6050 15×20", 18, 33, -38, -18),
]
# 对外连接器（板边，2.54 排针/排母）
CONNECTORS = [
    ("J1 OLED 1×4", 44.5, -4.0, 1, 4, 90),
    ("J2 SU-03T 1×4", 44.5, 8.0, 1, 4, 90),
    ("J3 DFPlayer 1×5", 44.5, -22.0, 1, 5, 90),
    ("J4 SWD 1×4", -44.5, 10.0, 1, 4, 90),
    ("J5 电池 1×2", -44.5, -6.0, 1, 2, 90),
    ("J6 6V 降压入 1×2", -44.5, -13.0, 1, 2, 90),
    ("J7 PCA 1×6", -30.0, -21.0, 6, 1, 0),
    ("J8 6V 伺服出 1×2", -6.0, -21.0, 2, 1, 0),
]
KEEP = (-34.0, 34.0, -19.0, 19.0)     # 电池本体投影（模块底边须 ≥19）


def main():
    fig, ax = plt.subplots(figsize=(9.6, 8.0))
    ax.add_patch(FancyBboxPatch((-BW / 2 + R, -BH / 2 + R), BW - 2 * R, BH - 2 * R,
                                boxstyle=f"round,pad={R}", fc="#eaf2fb", ec="#1f4e79", lw=1.6))
    # 电池禁布区
    ax.add_patch(Rectangle((KEEP[0], KEEP[2]), KEEP[1] - KEEP[0], KEEP[3] - KEEP[2],
                           fc="#e74c3c", alpha=0.12, ec="#c0392b", ls="--", lw=1.0))
    ax.text(0, 0, "电池本体 67×37\n（背面元件底边 ≥19）", fontsize=8, color="#c0392b",
            ha="center", va="center")
    # 定位孔
    for hx, hy in HOLES:
        ax.add_patch(Circle((hx, hy), HOLE_D / 2, fc="w", ec="#111", lw=1.2))
        ax.add_patch(Circle((hx, hy), 3.0, fc="none", ec="#111", ls=":", lw=0.6))
        ax.text(hx, hy - 5.5, f"({hx:.0f},{hy:.0f})", fontsize=6, ha="center", color="#555")
    # 模块（背面）
    for name, x0, x1, y0, y1 in MODULES:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="#4f86a8", alpha=0.22,
                               ec="#1f4e79", lw=1.0, ls="--"))
        ax.text((x0 + x1) / 2, (y0 + y1) / 2, name, fontsize=7.2, ha="center", va="center")
    # 连接器
    for name, x, y, nx, ny, rot in CONNECTORS:
        w = (nx * 2.54) if rot == 0 else 2.54
        h = 2.54 if rot == 0 else (ny * 2.54)
        ax.add_patch(Rectangle((x, y), w, h, fc="#e67e22", alpha=0.55, ec="#a04000", lw=1.0))
        lx = x + (w / 2 if rot == 0 else -1.5)
        ax.text(lx, y + h / 2, name, fontsize=6.4, rotation=rot,
                ha="center", va="center", color="#4a2400")
    ax.set_aspect("equal")
    ax.set_xlim(-58, 58); ax.set_ylim(-48, 48)
    ax.grid(alpha=0.2, ls=":")
    ax.set_xlabel("x 前 / mm"); ax.set_ylabel("y 左 / mm")
    ax.set_title("背板 v2 · 100×80 · 1.6 mm · 4×M2.5 @ (±44,±34) · 元件在背面（z=28）", fontsize=10)
    fig.tight_layout()
    fig.savefig(BASE / "backplane_v2.png", dpi=190, facecolor="white")

    # ---------- DXF ----------
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()
    b = 0.4142
    pts = [(-47, -40, 0, 0, 0), (47, -40, 0, 0, b), (50, -37, 0, 0, 0),
           (50, 37, 0, 0, b), (47, 40, 0, 0, 0), (-47, 40, 0, 0, b),
           (-50, 37, 0, 0, 0), (-50, -37, 0, 0, b)]
    msp.add_lwpolyline(pts, close=True, dxfattribs={"layer": "OUTLINE"})
    for hx, hy in HOLES:
        msp.add_circle((hx, hy), HOLE_D / 2, dxfattribs={"layer": "HOLES"})
    for name, x0, x1, y0, y1 in MODULES:
        msp.add_lwpolyline([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], close=True,
                           dxfattribs={"layer": "COURTYARD"})
        msp.add_text(name, height=1.6, dxfattribs={"layer": "COURTYARD"}).set_placement(
            ((x0 + x1) / 2, (y0 + y1) / 2))
    for name, x, y, nx, ny, rot in CONNECTORS:
        w = (nx * 2.54) if rot == 0 else 2.54
        h = 2.54 if rot == 0 else (ny * 2.54)
        msp.add_lwpolyline([(x, y), (x + w, y), (x + w, y + h), (x, y + h)], close=True,
                           dxfattribs={"layer": "CONNECTORS"})
        msp.add_text(name, height=1.5, dxfattribs={"layer": "CONNECTORS"}).set_placement(
            (x, y - 2.2))
    msp.add_lwpolyline([(KEEP[0], KEEP[2]), (KEEP[1], KEEP[2]), (KEEP[1], KEEP[3]),
                        (KEEP[0], KEEP[3])], close=True,
                       dxfattribs={"layer": "KEEPOUT", "linetype": "DASHED"})
    doc.saveas(BASE / "backplane_v2_outline.dxf")

    # ---------- CSV ----------
    rows = []
    for name, x0, x1, y0, y1 in MODULES:
        rows.append([name, "module", (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, "bottom"])
    for name, x, y, nx, ny, rot in CONNECTORS:
        rows.append([name, "connector", x, y, nx, ny, "edge"])
    with open(BASE / "backplane_v2_placement.csv", "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["ref", "type", "x_mm", "y_mm", "size_x", "size_y", "side"])
        w.writerows(rows)

    print("  输出：backplane_v2.png / backplane_v2_outline.dxf / backplane_v2_placement.csv")


if __name__ == "__main__":
    main()
