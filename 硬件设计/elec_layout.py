# -*- coding: utf-8 -*-
"""电池 / 背板安装方案对比示意（机架坐标 x 前 / y 左 / z 上）"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

IX0, IX1, IY0, IY1 = -68.4, 68.4, -63.4, 63.4      # 内腔
IZ0, IZ1 = 4.0, 46.0
BAT = (-33.5, 33.5, -18.5, 18.5, 4.0, 26.0)
TP = (-68.4, -38.4, -7.5, 7.5)
BOSS = [(64, 59), (64, -59), (-64, 59), (-64, -59), (0, 59), (0, -59)]

C_BAT, C_BRD, C_MOD, C_TP, C_FIX = "#7fc97f", "#4f86a8", "#b8cbe0", "#c0392b", "#888"


def rect(ax, x0, x1, y0, y1, c, label="", fs=6.6, ls="-", a=0.9, tc="#111"):
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=c, ec="#333", lw=0.8,
                           ls=ls, alpha=a, zorder=2))
    if label:
        ax.text((x0 + x1) / 2, (y0 + y1) / 2, label, fontsize=fs, ha="center",
                va="center", color=tc, zorder=3)


def frame_top(ax, title):
    ax.add_patch(Rectangle((IX0, IY0), IX1 - IX0, IY1 - IY0, fill=False,
                           ec="#1f4e79", lw=1.4, zorder=4))
    for bx, by in BOSS:
        rect(ax, bx - 5.5, bx + 5.5, by - 5.5, by + 5.5, C_FIX, a=0.5)
    ax.set_aspect("equal")
    ax.set_xlim(-80, 80); ax.set_ylim(-75, 75)
    ax.grid(alpha=0.18, ls=":")
    ax.set_title(title, fontsize=8.6)
    ax.tick_params(labelsize=6)


def frame_side(ax, title):
    ax.add_patch(Rectangle((-70, 0), 140, 4, fc="#d0d5dc", ec="#333", lw=0.8))   # 底盘
    ax.add_patch(Rectangle((IX0, IZ0), IX1 - IX0, IZ1 - IZ0, fill=False,
                           ec="#1f4e79", lw=1.2, ls="--"))
    ax.add_patch(Rectangle((63.4, 28.5), 5, 5, fc="#8e44ad", ec="none"))        # OLED/语音
    ax.set_xlim(-80, 80); ax.set_ylim(-4, 54)
    ax.grid(alpha=0.18, ls=":")
    ax.set_title(title, fontsize=8.2)
    ax.tick_params(labelsize=6)


def common_top(ax):
    rect(ax, *BAT[:4], C_BAT, "电池 67×37", 7)
    rect(ax, *TP, C_TP, "TP5100", 6)
    rect(ax, 60.0, 68.4, -14.0, 14.0, "#8e44ad", "OLED", 6)
    rect(ax, 39.4, 68.4, 18.0, 32.0, "#a569bd", "SU-03T", 5.6)


def common_side(ax):
    rect(ax, BAT[0], BAT[1], BAT[4], BAT[5], C_BAT, "电池 22", 7)
    rect(ax, TP[0], TP[1], 4.0, 12.0, C_TP, "TP5100", 5.6)


def case_A(top, side):
    frame_top(top, "A 电池上方水平板（100×80，模块朝下）")
    frame_side(side, "A 侧视：板上模块向下，悬在电池两侧")
    common_top(top)
    # 背板 100×80 @ z28，模块朝下
    rect(top, -50, 50, -40, 40, C_BRD, "背板 100×80", 8, a=0.35)
    rect(top, -20, 33, 18.5, 39.5, C_MOD, "Black Pill 53×21", 6)
    rect(top, -45, -3, -39.5, -19.5, C_MOD, "PCA9685 42×20", 6)
    rect(top, -47, -20, 20, 33, C_MOD, "HC-05", 5.6)
    rect(top, 35, 50, -38, -18, C_MOD, "MPU", 5.6)
    for sx in (-45, 45):
        for sy in (-36, 36):
            top.add_patch(Circle((sx, sy), 3.2, fc="none", ec="#c0392b", lw=1.0, zorder=5))
    # 侧视
    common_side(side)
    rect(side, -50, 50, 28, 29.6, C_BRD, "背板 z28", 6, a=0.5)
    rect(side, -20, 33, 10, 28, C_MOD, "模块 18", 6, a=0.55)
    rect(side, -62, -27, 40, 46, "#e67e22", "6V 降压", 5.6)
    for sx in (-45, 45):
        rect(side, sx - 3, sx + 3, 4, 28, C_FIX, a=0.6)


def case_B(top, side):
    frame_top(top, "B 电池居中 + 左侧平放板（100×34，模块朝上）")
    frame_side(side, "B 侧视：板贴底盘，模块朝上，电池可从右侧取")
    common_top(top)
    rect(top, -50, 50, 19, 53, C_BRD, "背板 100×34", 8, a=0.35)
    rect(top, -50, 3, 20, 40, C_MOD, "Black Pill", 5.8)
    rect(top, 6, 48, 20, 39, C_MOD, "PCA9685", 5.8)
    top.text(-20, 46.5, "HC-05 / MPU 需背面或立装", fontsize=6, color="#a04000")
    for sx in (-45, 45):
        for sy in (23, 49):
            top.add_patch(Circle((sx, sy), 3.2, fc="none", ec="#c0392b", lw=1.0, zorder=5))
    common_side(side)
    rect(side, -50, 50, 6, 7.6, C_BRD, "背板 z6", 6, a=0.5)
    rect(side, -50, 48, 7.6, 25.6, C_MOD, "模块 18", 6, a=0.55)
    rect(side, -62, -27, 40, 46, "#e67e22", "6V 降压", 5.6)


def case_C(top, side):
    frame_top(top, "C 后壁竖直板（100×36，模块朝前）")
    frame_side(side, "C 侧视：板占后壁，电池上方全空")
    common_top(top)
    rect(top, -63.4, -58.0, -50, 50, C_BRD, "竖板 100×36", 7, a=0.45)
    rect(top, -58.0, -40.0, -48, 5, C_MOD, "MCU/PCA", 5.8, a=0.6)
    for sy in (-45, 45):
        top.add_patch(Circle((-60.7, sy), 3.2, fc="none", ec="#c0392b", lw=1.0, zorder=5))
    common_side(side)
    rect(side, -63.4, -61.8, 9, 45, C_BRD, "", 6, a=0.6)
    rect(side, -61.8, -45.0, 9, 45, C_MOD, "模块 18", 6, a=0.5)
    rect(side, -62, -27, 40, 46, "#e67e22", "6V 降压", 5.6)


def main():
    fig, axes = plt.subplots(2, 3, figsize=(16.2, 9.6))
    case_A(axes[0][0], axes[1][0])
    case_B(axes[0][1], axes[1][1])
    case_C(axes[0][2], axes[1][2])
    for ax in axes[0]:
        ax.set_xlabel("x 前 / mm"); ax.set_ylabel("y 左 / mm")
    for ax in axes[1]:
        ax.set_xlabel("x 前 / mm"); ax.set_ylabel("z 上 / mm")
    fig.suptitle("电池 / 背板安装方案对比（内腔 136.8×126.8×42，电池 67×37×22 居中）", fontsize=12)
    txt = ("对比要点\n"
           "A：板最大（100×80），模块朝下悬在电池两侧空档；重心不变、接线集中；换电池要拆 4 颗板螺丝（内置充电，平时不换）\n"
           "B：板 100×34 贴底盘（6 个安装凸台把可用宽度压到 ~34 mm），模块朝上；电池随时可取；板偏左，重心左移约 2 mm，HC-05/MPU 需背面或立装\n"
           "C：板 100×36 贴后壁，电池上方全空；板面积最小，后壁 Type-C 插头空间紧，模块朝前占 x −62~−45")
    fig.text(0.012, 0.01, txt, fontsize=8.2, va="bottom",
             bbox=dict(boxstyle="round,pad=0.5", fc="#eef4fa", ec="#4a6d8c"))
    fig.tight_layout(rect=(0, 0.10, 1, 0.95))
    out = "figures/fig72_电池背板布局对比.png"
    fig.savefig(out, dpi=170, facecolor="white")
    print("  图：", out)


if __name__ == "__main__":
    main()
