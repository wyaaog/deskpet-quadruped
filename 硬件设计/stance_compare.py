# -*- coding: utf-8 -*-
"""俯视比例对比：现状 / A 外挂 / A + 加长机身
输出：figures/fig57_站距比例对比.png
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

BASE = Path(__file__).resolve().parent
FIG = BASE / "figures"
CFG = json.load(open(BASE / "params_v4.json", encoding="utf-8"))
BODY = CFG["body"]
BL, BW = BODY["length"], BODY["width"]
HX, HY = BODY["hip_x"], BODY["hip_half_width"]
SHIFT = 25.0

CASES = [
    ("现状（2 自由度）", BL, HY, "#5b6b7c", "站距 104 · 长/站距 1.50"),
    ("A 外挂（机身不变）", BL, HY + SHIFT, "#c0392b", "站距 154 · 长/站距 1.01"),
    ("A + 机身加长到 200", 200.0, HY + SHIFT, "#1f4e79", "站距 154 · 长/站距 1.30"),
]

fig, axes = plt.subplots(1, 3, figsize=(15.6, 5.4))
for ax, (name, L, hy, col, note) in zip(axes, CASES):
    ax.add_patch(Rectangle((-L / 2, -BW / 2), L, BW, fc="#e8d27a", ec="#8a7420", lw=1.4, alpha=.9))
    ax.text(0, 0, f"机身 {L:.0f}×{BW:.0f}", ha="center", va="center", fontsize=9, color="#6b5a12")
    for fx in (1, -1):
        for side in (1, -1):
            hx, hyy = fx * HX, side * hy
            ax.plot([hx, hx], [side * BW / 2, hyy], color=col, lw=1.0, ls=":")
            ax.add_patch(Circle((hx, hyy), 6.0, fc="none", ec=col, lw=1.6))
            ax.add_patch(Rectangle((hx - 20.35, min(side * BW / 2, hyy)), 40.7, abs(hyy - side * BW / 2),
                                   fc=col, ec=col, lw=0.8, alpha=.18))
    ax.annotate("", xy=(-L / 2, BW / 2 + 26), xytext=(L / 2, BW / 2 + 26),
                arrowprops=dict(arrowstyle="<->", lw=0.9, color="#333"))
    ax.text(0, BW / 2 + 29, f"{L:.0f}", ha="center", fontsize=9)
    xd = L / 2 + 16
    ax.annotate("", xy=(xd, -hy), xytext=(xd, hy), arrowprops=dict(arrowstyle="<->", lw=0.9, color=col))
    ax.text(xd + 6, 0, f"站距 {2 * hy:.0f}", fontsize=9, color=col, rotation=90, va="center")
    ax.set_xlim(-118, 132)
    ax.set_ylim(-96, 96)
    ax.set_aspect("equal")
    ax.grid(alpha=0.18, ls=":")
    ax.set_xlabel("x 前 / mm")
    ax.set_ylabel("y 左 / mm")
    ax.set_title(f"{name}\n{note}", fontsize=10)

fig.suptitle("俯视比例对比（同比例尺）：腿外扩 25 mm 后，加长机身能把长/站距比拉回 1.3", fontsize=11)
fig.tight_layout()
fig.savefig(FIG / "fig57_站距比例对比.png", dpi=190)
print("图：", FIG / "fig57_站距比例对比.png")
