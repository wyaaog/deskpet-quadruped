# -*- coding: utf-8 -*-
"""髋偏航空间与传动校核（B 同轴内置 vs A 外挂）
在髋轴处取 y-z 剖面，逐个包络排布，输出可行性结论。
输出：figures/fig56_偏航空间校核.png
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
BODY, SERVO = CFG["body"], CFG["servo_body"]

HY = BODY["hip_half_width"]
BH = BODY["height"]
Z0 = BODY["mount_from_hip_mm"]
T = BODY["shell_thickness_mm"]
M996 = SERVO["MG996R"]["size"]
M92 = SERVO["MG92B"]["size"]

LEG = HY                                  # 腿平面（现有）
PLATE = (LEG - 9.0, LEG - 5.0)            # 髋板
M996_Y = (LEG - 9.0 - M996[2], LEG - 9.0)  # 俯仰舵机（壳内）
Z_UP = M996[1] / 2.0
WALL_IN, WALL_OUT = HY - T, HY
COVER_IN = Z0 + BH - T
FLOOR_IN = Z0 + T

free = min(COVER_IN - Z_UP, -Z_UP - FLOOR_IN)
need = M92[1] + 1.5
gap_a = M92[1] + 4.0                       # A：舵机 + 转台
shift_a = gap_a + 4.0 + 5.0                # 再叠髋板 4 + 腿面间隙 5

print("=" * 70)
print("髋偏航空间 / 传动校核")
print("=" * 70)
print(f"  机身 {BODY['length']:.0f}×{BODY['width']:.0f}×{BH:.0f}，壁厚 {T}，髋轴 y=±{HY:.0f}，腿面 y={LEG:.0f}")
print(f"  MG996R {M996}，垂直占 ±{Z_UP:.2f}，壳内 y {M996_Y[0]:.1f}..{M996_Y[1]:.1f}")
print(f"  同轴可用余量 上 {COVER_IN - Z_UP:.2f} / 下 {-Z_UP - FLOOR_IN:.2f} mm；MG92B 需 {need:.2f} mm → 差 {need - free:.2f} mm")
print(f"  侧置方案：MG996R 占 x ±{M996[0] / 2:.1f}，剩余 x<{HY - M996[0] / 2 - M92[0] / 2:.1f}，"
      f"带轮必须绕髋轴 → 与舵机本体 ±{Z_UP:.1f} 高度冲突")
print(f"  A 方案：外移 {shift_a:.1f} mm，站距 {2 * LEG:.0f} → {2 * (LEG + shift_a):.0f} mm")
print("-" * 70)
print("  结论：B 不可行（同轴差 %.1f mm；侧置无通道）" % (need - free))

fig, ax = plt.subplots(1, 2, figsize=(12.6, 6.0))
for a in ax:
    a.set_aspect("equal")
    a.grid(alpha=0.2, ls=":")
    a.set_xlabel("y 侧向 / mm")
    a.set_ylabel("z 上 / mm")
    a.axhline(0, color="#888", lw=0.6, ls=":")
    a.set_ylim(-26, 34)

# ---------------- (a) B 同轴内置
a = ax[0]
a.set_xlim(-8, 86)
a.set_title("(a) B 同轴内置：垂直空间差 %.1f mm" % (need - free), fontsize=10)
a.add_patch(Rectangle((WALL_IN, Z0), T, BH, fc="#9fb8d4", ec="#5b6874", lw=1.0))
a.add_patch(Rectangle((0, Z0), WALL_IN, T, fc="#9fb8d4", ec="#5b6874", lw=1.0))
a.add_patch(Rectangle((0, COVER_IN), WALL_OUT + 6, T, fc="#d6b64a", ec="#8a7420", lw=1.0, alpha=.85))
a.add_patch(Rectangle((M996_Y[0], -Z_UP), M996_Y[1] - M996_Y[0], M996[1],
                      fc="#9aa7b4", ec="#5b6874", lw=1.0, alpha=.8))
a.text((M996_Y[0] + M996_Y[1]) / 2, -2.5, "MG996R 俯仰", fontsize=8, ha="center")
a.add_patch(Rectangle((PLATE[0], -14), PLATE[1] - PLATE[0], 31, fc="#cfe0ef", ec="#1f4e79", lw=1.1))
a.add_patch(Rectangle((LEG, -14), 5, 31, fc="#1f4e79", ec="#123", lw=0.8, alpha=.85))
a.text(LEG + 3.5, 18, "腿", fontsize=8)
a.add_patch(Rectangle((M996_Y[0], Z_UP + 0.4), M92[0], M92[1], fc="none", ec="#c0392b", lw=1.5, ls="--"))
a.annotate("MG92B 需 13.7", (M996_Y[1] + 1, Z_UP + M92[1] / 2), (48, 26),
           fontsize=8, color="#c0392b", arrowprops=dict(arrowstyle="->", lw=0.9, color="#c0392b"))
a.annotate("实际只剩 4.8", (WALL_IN - 2, COVER_IN), (4, 30), fontsize=8, color="#c0392b",
           arrowprops=dict(arrowstyle="->", lw=0.9, color="#c0392b"))
a.text(2, 10, "壳内顶部\n被俯仰舵机\n占满", fontsize=7.5, color="#5b6b7c", va="top")

# ---------------- (b) A 外挂
a = ax[1]
a.set_xlim(-8, 96)
a.set_title("(b) A 外挂：外移 %.0f mm，站距 %.0f mm" % (shift_a, 2 * (LEG + shift_a)), fontsize=10)
a.add_patch(Rectangle((WALL_IN, Z0), T, BH, fc="#9fb8d4", ec="#5b6874", lw=1.0))
a.add_patch(Rectangle((0, Z0), WALL_IN, T, fc="#9fb8d4", ec="#5b6874", lw=1.0))
a.add_patch(Rectangle((0, COVER_IN), WALL_OUT + shift_a + 6, T, fc="#d6b64a", ec="#8a7420", lw=1.0, alpha=.85))
a.add_patch(Rectangle((M996_Y[0], -Z_UP), M996_Y[1] - M996_Y[0], M996[1],
                      fc="#9aa7b4", ec="#5b6874", lw=1.0, alpha=.8))
a.text((M996_Y[0] + M996_Y[1]) / 2, -2.5, "MG996R 俯仰", fontsize=8, ha="center")
a.add_patch(Rectangle((WALL_OUT, -M92[1] / 2), M92[1], M92[1], fc="#e4eef7", ec="#1f4e79", lw=1.2))
a.add_patch(Rectangle((WALL_OUT + M92[1], -8), 4, 16, fc="#e6f2e6", ec="#2e7d32", lw=1.2))
a.add_patch(Rectangle((WALL_OUT + M92[1] + 4, -14), 4, 31, fc="#cfe0ef", ec="#1f4e79", lw=1.1))
a.add_patch(Rectangle((WALL_OUT + M92[1] + 8 + 5, -14), 5, 31, fc="#1f4e79", ec="#123", lw=0.8, alpha=.85))
a.annotate("MG92B", (WALL_OUT + M92[1] / 2, -M92[1] / 2), (56, 12), fontsize=8,
           arrowprops=dict(arrowstyle="->", lw=0.8))
a.annotate("转台", (WALL_OUT + M92[1] + 2, 6), (62, 20), fontsize=8,
           arrowprops=dict(arrowstyle="->", lw=0.8))
a.annotate("髋板", (WALL_OUT + M92[1] + 6, -12), (66, 26), fontsize=8,
           arrowprops=dict(arrowstyle="->", lw=0.8))
a.annotate("", xy=(WALL_OUT, -20), xytext=(WALL_OUT + shift_a, -20),
           arrowprops=dict(arrowstyle="<->", lw=0.9, color="#c0392b"))
a.text(WALL_OUT + shift_a / 2, -24, "外移 %.0f" % shift_a, fontsize=8, ha="center", color="#c0392b")

fig.suptitle("髋偏航空间校核：y-z 剖面，单位 mm", fontsize=11)
fig.tight_layout()
fig.savefig(FIG / "fig56_偏航空间校核.png", dpi=190)
print("  图：", FIG / "fig56_偏航空间校核.png")
