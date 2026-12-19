# -*- coding: utf-8 -*-
"""V2 腿工作空间与动作能力评估
================================
2 自由度（髋俯仰 + 主动膝），评估：
  - 足端可达区域（腿长 r、相对髋的角度）
  - 站立高度范围（膝折叠）
  - 前后伸腿范围（最大步长）
  - 抬腿高度
  - 机身高度/俯仰/侧倾的姿态调节能力（左右/前后腿长差）
输出：figures/fig24_工作空间.png、data/workspace_v2.csv
"""
import json
import math
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

BASE = Path(__file__).resolve().parent
FIG = BASE / "figures"
DATA = BASE / "data"
CFG = json.load(open(BASE / "params_v2.json", encoding="utf-8"))
L1 = L2 = CFG["leg"]["L1_thigh"]
BODY = CFG["body"]

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


def foot(pitch_deg, knee_deg):
    """pitch 为大相对竖直向前的角度；knee 为相对角（负=后折）"""
    th1 = -90 + pitch_deg
    th2 = th1 + knee_deg
    x = L1 * math.cos(math.radians(th1)) + L2 * math.cos(math.radians(th2))
    y = L1 * math.sin(math.radians(th1)) + L2 * math.sin(math.radians(th2))
    return x, y


def leg_len(knee_deg):
    return 2 * L1 * math.cos(math.radians(-knee_deg) / 2.0)


print("=" * 66)
print("V2 腿工作空间（L1=L2=64）")
print("=" * 66)
print(f"  腿长（膝 −15°~−125°）：{leg_len(-15):.1f} ~ {leg_len(-125):.1f} mm")
print(f"  站立高度（足在髋下）：{leg_len(-125):.1f} ~ {leg_len(-15):.1f} mm（+脚垫 6）")
# 前后伸腿：在站立高度 108 时
for h in (95, 108, 118):
    ks = []
    for k in np.arange(-125, -14, 0.5):
        if abs(leg_len(k) - h) < 0.5:
            ks.append(k)
    k = ks[0] if ks else None
    if k is None:
        continue
    # 保持该膝角，扫 pitch
    xs = [foot(p, k)[0] for p in np.linspace(-30, 85, 400)]
    print(f"  高度 {h} mm（膝 {k:.0f}°）：足端 x {min(xs):.1f} ~ {max(xs):.1f} mm，"
          f"前后行程 {max(xs)-min(xs):.1f} mm")

# 姿态能力：左右腿长差 -> roll；前后腿长差 -> pitch
half_w = BODY["hip_half_width"]
half_l = BODY["hip_x"]
d_len = leg_len(-40) - leg_len(-80)
print(f"  单腿长度可调 {d_len:.1f} mm → 左右差 ±{d_len/2:.1f} mm 时 "
      f"roll ≈ ±{math.degrees(math.atan((d_len/2)/(2*half_w))):.1f}°"
      f"（按轮距 2×{half_w}）")
print(f"  前后差 ±{d_len/2:.1f} mm 时 pitch ≈ "
      f"±{math.degrees(math.atan((d_len/2)/(2*half_l))):.1f}°（按轴距 2×{half_l}）")
print("  可做动作：站立/蹲伏/前后倾/左右倾/四拍前进/后退/单腿抬起挥手/跨 15mm 台阶")
print("  做不了：侧移、原地纯转向（无外展，只能靠左右腿差动滑移转向）")

# 图：工作空间 + 当前步态
fig, ax = plt.subplots(figsize=(7.6, 6.4))
pitch = np.linspace(-30, 85, 160)
knee = np.linspace(-128, -12, 160)
P, K = np.meshgrid(pitch, knee)
TH1 = np.radians(-90 + P)
TH2 = TH1 + np.radians(K)
X = L1 * np.cos(TH1) + L2 * np.cos(TH2)
Y = L1 * np.sin(TH1) + L2 * np.sin(TH2)
ax.contourf(X, Y, np.ones_like(X), levels=[0.5, 1.5], colors=["#eaf1f8"])
ax.contour(X, Y, K, levels=np.arange(-120, -9, 20), colors="#b9c9da", linewidths=0.8)
ax.contour(X, Y, P, levels=np.arange(-20, 86, 20), colors="#d0b9a0", linewidths=0.8)

# 当前步态轨迹
g = CFG["gait"]
X0, H, LIFT = g["stroke_x"], CFG["leg"]["H0"], g["lift"]
xs = list(np.linspace(X0, -X0, 30)) + list(np.linspace(-X0, X0, 30))
ys = [-H] * 30 + [-H + LIFT * math.sin(math.pi * i / 29) for i in range(30)]
ax.plot(xs, ys, "-", color="#c0392b", lw=2.2, label="当前爬行足端轨迹")
ax.plot(0, 0, "k+", ms=12)
ax.annotate("O2 髋", (0, 0), textcoords="offset points", xytext=(8, 6), fontsize=10)
ax.plot(0, -H, "o", color="#1f4e79", ms=6)
ax.annotate(f"站立 {H} mm", (0, -H), textcoords="offset points", xytext=(10, -16), fontsize=9)
ax.set_aspect("equal")
ax.grid(alpha=0.25)
ax.set_xlabel("x / mm（相对髋，前）")
ax.set_ylabel("y / mm（上）")
ax.set_title("V2 足端可达域（灰线=膝角/俯仰等值线）", fontsize=11)
ax.legend(fontsize=9, loc="lower right")
fig.tight_layout()
fig.savefig(FIG / "fig24_工作空间.png", dpi=190)
plt.close(fig)
print("\n图：", FIG / "fig24_工作空间.png")
