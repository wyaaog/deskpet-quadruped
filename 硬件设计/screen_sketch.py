# -*- coding: utf-8 -*-
"""屏位草图：OLED 贴到机身前面（上沿与机身顶面齐平）"""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

BASE = Path(__file__).resolve().parent
CFG = json.load(open(BASE / "params_v4.json", encoding="utf-8"))
B, D = CFG["body"], CFG["display"]
CX, CY = B["length"] / 2, B["width"] / 2
Z0 = B["mount_from_hip_mm"]
Z1 = Z0 + B["height"]
SY, SH, ST = D["module_mm"][0] / 2, D["module_mm"][1], D["module_mm"][2]
SZC = Z1 - SH / 2

fig, (a, b) = plt.subplots(1, 2, figsize=(12.6, 5.4))
a.add_patch(Rectangle((-CX, Z0), B["length"], B["height"], fc="#e8d27a", ec="#8a7420", lw=1.2))
a.add_patch(Rectangle((CX, Z1 - SH), ST, SH, fc="#3aa6d8", ec="#1f5f80", lw=1.4))
a.add_patch(Rectangle((CX - 4, Z1 - SH + 1.5), 8, 7.5, fill=False, ec="#c0392b", lw=1.2, ls="--"))
a.plot([-90, 110], [-107, -107], color="#666", lw=1.2)
for hx in (-54, 54):
    a.plot([hx, hx - 34.4], [0, -53.9], color="#1f4e79", lw=4, solid_capstyle="round")
    a.plot([hx - 34.4, hx], [-53.9, -108], color="#2e9e57", lw=3.4, solid_capstyle="round")
a.add_patch(Rectangle((-CX - 70, -6), 70, 12, fc="#d35400", ec="#7a3000"))
a.annotate(f"屏 {ST}×{SH:.1f}", (CX + ST + 2, Z1 - 8), fontsize=8, color="#1f5f80", va="center")
a.annotate("Ø8 走线孔", (CX - 5, Z0 + 4.2), fontsize=7, color="#c0392b", ha="right")
a.annotate("", xy=(CX + ST + 26, Z1), xytext=(CX + ST + 26, -107), arrowprops=dict(arrowstyle="<->", lw=0.9))
a.text(CX + ST + 29, (Z1 - 107) / 2, "总高 123", rotation=90, va="center", fontsize=8)
a.set_xlim(-95, 120); a.set_ylim(-125, 30); a.set_aspect("equal")
a.grid(alpha=0.22, ls=":"); a.set_xlabel("x 前 / mm"); a.set_ylabel("z 上 / mm")
a.set_title("(a) 侧视：屏贴前脸，上沿与机身顶面齐平", fontsize=10)

b.add_patch(Rectangle((-CX, Z0), B["length"], B["height"], fc="#e8d27a", ec="#8a7420", lw=1.0, alpha=0.5))
b.add_patch(Rectangle((-SY, Z1 - SH), 2 * SY, SH, fc="#3aa6d8", ec="#1f5f80", lw=1.4))
for hy in (-11.75, 11.75):
    for hz in (SZC - 11.75, SZC + 11.75):
        b.plot(hy, hz, "o", ms=3.5, mfc="w", mec="#1f5f80")
b.annotate(f"{2 * SY:.1f}×{SH:.1f}", (0, Z1 - SH / 2), ha="center", va="center", fontsize=9, color="w")
b.set_xlim(-70, 70); b.set_ylim(-40, 30); b.set_aspect("equal")
b.grid(alpha=0.22, ls=":"); b.set_xlabel("y 左 / mm"); b.set_ylabel("z 上 / mm")
b.set_title("(b) 前视：屏居中，四角 M2 固定在前壁", fontsize=10)
fig.tight_layout(); fig.savefig(BASE / "figures" / "fig45_屏位草图.png", dpi=180)
print("草图：", BASE / "figures" / "fig45_屏位草图.png", "  屏中心 z =", round(SZC, 1))
