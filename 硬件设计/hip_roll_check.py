# -*- coding: utf-8 -*-
"""髋外展（roll，绕 x 轴）贴壁横装空间校核
在垂直于 x 的 y-z 剖面里排布：侧壁 / 俯仰舵机 / 外展舵机 / 摇架 / 腿面。
输出：figures/fig58_外展贴壁校核.png
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

BASE = Path(__file__).resolve().parent
FIG = BASE / "figures"
FIG.mkdir(exist_ok=True)
CFG = json.load(open(BASE / "params_v4.json", encoding="utf-8"))
BODY = CFG["body"]
S = CFG["servo_body"]
T = BODY["shell_thickness_mm"]
HY = BODY["hip_half_width"]
BH = BODY["height"]
Z0 = BODY["mount_from_hip_mm"]
M996 = S["MG996R"]["size"]
M92 = S["MG92B"]["size"]

WALL_IN, WALL_OUT = HY - T, HY
PITCH_OUT = 43.0                 # 俯仰舵机外侧面（由 hip_yaw_check 得出）
SLOT = WALL_IN - PITCH_OUT       # 舵机可用的净槽
THICK = M92[1]                   # 12.2，绕 x 时占 y 向厚度
NEED = THICK + 1.0
SHORT = NEED - SLOT
YOKE = 2.0
OUT = max(0.0, SHORT - T) + YOKE  # 穿过壁厚之后露在外面的部分 + 摇架
STANCE = 2 * (HY + OUT)

print("=" * 68)
print("髋外展（roll）贴壁横装空间校核")
print("=" * 68)
print(f"  侧壁 {WALL_IN:.1f}..{WALL_OUT:.1f}（厚 {T}），俯仰舵机外侧面 y={PITCH_OUT:.1f}")
print(f"  净槽 {SLOT:.1f} mm，外展舵机厚 {THICK:.1f} + 间隙 1.0 = {NEED:.1f} → 差 {SHORT:.1f} mm")
print(f"  壳内高度可用 {-Z0 - T:.1f}..{Z0 + BH - T:.1f}（{BH - 2 * T:.1f} mm），舵机高 {M92[0]:.1f} → "
      f"{'放得下' if M92[0] <= BH - 2 * T else '放不下'}")
print(f"  处理：侧壁开窗/局部加厚 {SHORT:.1f} mm，腿面外移 {OUT:.1f} mm，站距 {2 * HY:.0f} → {STANCE:.0f} mm")
print(f"  对比：竖轴 yaw 方案外移 25 mm，站距 154 mm")
print("-" * 68)
print("  结论：", "可行（需改侧壁 + 髋板加摇架）" if OUT <= 8 else "不可行")

fig, ax = plt.subplots(figsize=(9.2, 5.6))
ax.set_aspect("equal")
ax.grid(alpha=0.2, ls=":")
ax.set_xlabel("y 侧向 / mm")
ax.set_ylabel("z 上 / mm")
ax.axhline(0, color="#888", lw=0.6, ls=":")
ax.text(0.5, 1.0, "髋轴", fontsize=7, color="#888")

ax.add_patch(Rectangle((WALL_IN, Z0), T, BH, fc="#9fb8d4", ec="#5b6874", lw=1.0))
ax.add_patch(Rectangle((0, Z0), WALL_IN, T, fc="#9fb8d4", ec="#5b6874", lw=1.0))
ax.add_patch(Rectangle((0, Z0 + BH - T), WALL_IN - T, T, fc="#d6b64a", ec="#8a7420", lw=1.0, alpha=.85))
ax.add_patch(Rectangle((0.2, -M996[1] / 2), PITCH_OUT, M996[1], fc="#9aa7b4", ec="#5b6874", lw=1.0, alpha=.8))
ax.text(22, -2, "MG996R 俯仰", fontsize=8, ha="center")

ax.add_patch(Rectangle((PITCH_OUT, -M92[0] / 2), THICK, M92[0], fc="#e4eef7", ec="#1f4e79", lw=1.4))
ax.add_patch(Rectangle((WALL_OUT, -M92[0] / 2), OUT - YOKE, M92[0], fc="#e4eef7", ec="#1f4e79",
                       lw=1.2, ls="--", alpha=.5))
ax.add_patch(Rectangle((WALL_OUT + OUT - YOKE, -14), YOKE, 28, fc="#e6f2e6", ec="#2e7d32", lw=1.2))
ax.add_patch(Rectangle((WALL_OUT + OUT, -14), 5, 28, fc="#1f4e79", ec="#123", lw=0.8, alpha=.85))
ax.text(WALL_OUT + OUT + 2.5, 16, "腿", fontsize=8, ha="left")

ax.annotate("外展舵机 12.2", (PITCH_OUT + THICK / 2, M92[0] / 2), (24, 22), fontsize=8,
            arrowprops=dict(arrowstyle="->", lw=0.8))
ax.annotate(f"净槽仅 {SLOT:.1f}", (WALL_IN - 0.5, -M92[0] / 2), (40, -22), fontsize=8, color="#c0392b",
            arrowprops=dict(arrowstyle="->", lw=0.8, color="#c0392b"))
ax.annotate("侧壁开窗 / 凸台", (WALL_OUT, 12), (60, 24), fontsize=8,
            arrowprops=dict(arrowstyle="->", lw=0.8))
ax.annotate("", xy=(WALL_OUT, -20), xytext=(WALL_OUT + OUT, -20),
            arrowprops=dict(arrowstyle="<->", lw=1.0, color="#c0392b"))
ax.text(WALL_OUT + OUT / 2, -24.5, f"外移 {OUT:.0f} mm", fontsize=8, ha="center", color="#c0392b")

ax.set_xlim(0, 92)
ax.set_ylim(-30, 34)
ax.set_title(f"髋外展贴壁横装：y-z 剖面，站距 {2 * HY:.0f} → {STANCE:.0f} mm", fontsize=10)
fig.tight_layout()
fig.savefig(FIG / "fig58_外展贴壁校核.png", dpi=190)
print("  图：", FIG / "fig58_外展贴壁校核.png")
