# -*- coding: utf-8 -*-
"""对比：当前浮动推杆(V2.1) vs "推杆相对大腿平移"的滑套方案
==============================================================
结论先行：
 - 纯"打印滑套(移动副)+两端铰接"在平面机构上是过约束(DOF=0)，且膝销 K
   随膝角在绕膝圆弧上运动，滑套只能沿大腿直线 -> 需要 ~2mm 横向浮动，
   必须做成"套+槽/滚子(高副)"或把舵机搬到大腿，否则会卡死。
 - 即便做成理想解耦，传动角也会在大角度折膝时变差（γK=180+q），
   并不比当前浮动推杆更好；唯一好处是把可达域从"斜带"补成"矩形"。
输出：figures/fig26_滑套方案对比.png
"""
import json
import math
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import leg_pushrod as LP

BASE = Path(__file__).resolve().parent
FIG = BASE / "figures"
CFG = json.load(open(BASE / "params_v2.json", encoding="utf-8"))
LEG, PUSH, J = CFG["leg"], CFG["knee_pushrod"], CFG["joint"]
L1, RK, RC, LP_ = LEG["L1_thigh"], PUSH["lever_r"], PUSH["crank_r"], PUSH["rod_len"]

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

TH1N, QN = LP.ik(0.0, -LEG["H0"])
TN = LP.servo(TH1N, QN)[0]


def reach(th1, q, gmin=50, gmax=130, dcr=60):
    s = LP.servo(th1, q)
    if s is None:
        return None
    tm, gk, gm = s[0], s[1], s[2]
    if not (gmin <= gk <= gmax and gmin <= gm <= gmax):
        return None
    if abs(tm - TN) > dcr:
        return None
    return gk, gm, tm


# ---------------- 1. 当前 V2.1 可达域 ----------------
ths = np.arange(-100, -24.5, 0.5)
qs = np.arange(-120, -44.5, 0.5)
pts = []
for t in ths:
    for q in qs:
        r = reach(t, q)
        if r:
            pts.append((t, q, r[0]))
pts = np.array(pts)
print("== 当前 V2.1（浮动推杆） ==")
print(f"  可达域：大腿 {pts[:,0].min():.1f}~{pts[:,0].max():.1f}°，"
      f"膝 {pts[:,1].min():.1f}~{pts[:,1].max():.1f}°")
print(f"  γK {pts[:,2].min():.1f}~{pts[:,2].max():.1f}°")

# ---------------- 2. 理想解耦（滑套）可达域 ----------------
# 解耦：q 只由滑移决定 => 名义矩形整体可达
nom_t = (J["pitch_min_deg"] - 90, J["pitch_max_deg"] - 90)
nom_q = (J["knee_min_deg"], J["knee_max_deg"])
print("\n== 理想解耦（滑套） ==")
print(f"  可达域 = 名义矩形：大腿 {nom_t[0]:.0f}~{nom_t[1]:.0f}°，"
      f"膝 {nom_q[0]:.0f}~{nom_q[1]:.0f}°（θ1、q 独立）")

# ---------------- 3. 滑套可实现性：横向浮动 & 滑移 ----------------
# 大腿坐标系内，膝销 K'=(L1+RK cos q, RK sin q)
qq = np.linspace(-120, -44, 200)
Ky = RK * np.sin(np.radians(qq))          # 相对大腿轴的横向偏移
Ks = L1 + RK * np.cos(np.radians(qq))     # 沿大腿方向的滑移位置
float_mm = Ky.max() - Ky.min()
print("\n== 纯滑套的几何要求 ==")
print(f"  膝销相对大腿轴横向偏移：{Ky.min():.1f}~{Ky.max():.1f} mm（需浮动 {float_mm:.1f} mm）")
print(f"  沿大腿滑移位置：{Ks.min():.1f}~{Ks.max():.1f} mm（滑移行程 {Ks.max()-Ks.min():.1f} mm）")
print(f"  → 纯移动副(1DOF)无法跟随 {float_mm:.1f}mm 横移，必须加槽/滚子或把舵机移到大腿")

# ---------------- 4. 传动角逐点对比 ----------------
print("\n== 传动角随膝角（当前 vs 解耦） ==")
for qv in (-115, -100, -85, -70, -64.9, -55, -45):
    cur = [reach(t, qv) for t in ths]
    cur = [c[0] for c in cur if c]
    dec = 180 + qv        # 推杆∥大腿、推杆沿大腿时 γK=大腿-小腿夹角
    if cur:
        print(f"  膝 {qv:+.1f}°: 当前 γK {min(cur):.0f}~{max(cur):.0f}° | 解耦 γK {dec:.0f}°")

# ---------------- 5. 图 ----------------
fig, ax = plt.subplots(1, 3, figsize=(15.0, 5.2))

# (a) 可达域
sc = ax[0].scatter(pts[:, 0], pts[:, 1], c=pts[:, 2], s=6, cmap="viridis", vmin=90, vmax=135)
ax[0].add_patch(plt.Rectangle((nom_t[0], nom_q[0]), nom_t[1] - nom_t[0],
                              nom_q[1] - nom_q[0], fill=False, ec="#c0392b", lw=2,
                              ls="--", label="滑套解耦矩形(名义)"))
ax[0].plot(TH1N, QN, "r*", ms=14, label="中立位")
ax[0].set_xlabel("大腿绝对角 θ1 / °")
ax[0].set_ylabel("膝相对角 q / °")
ax[0].set_title("(a) 可达域：彩色=当前V2.1，红框=滑套解耦", fontsize=10)
ax[0].legend(fontsize=8, loc="lower left")
ax[0].grid(alpha=0.3)
plt.colorbar(sc, ax=ax[0], label="γK / °")

# (b) γK vs q
for t in (-85, -70, -57.5, -45, -30):
    xs, ys = [], []
    for q in qs:
        r = reach(t, q)
        if r:
            xs.append(q); ys.append(r[0])
    if xs:
        ax[1].plot(xs, ys, lw=1.4, label=f"当前 θ1={t}°")
ax[1].plot(qq, 180 + qq, color="#c0392b", lw=2.6, ls="--", label="滑套解耦 γK=180+q")
ax[1].axhline(90, color="0.5", lw=0.8, ls=":")
ax[1].set_xlabel("膝相对角 q / °")
ax[1].set_ylabel("传动角 γK / °")
ax[1].set_title("(b) 传动角：当前浮动推杆 vs 滑套解耦", fontsize=10)
ax[1].legend(fontsize=7.2)
ax[1].grid(alpha=0.3)

# (c) 滑套几何要求
ax2 = ax[2]
ax2.plot(qq, Ky, color="#7d3c98", lw=2, label="K 相对大腿轴横移 /mm")
ax2.plot(qq, Ks, color="#e67e22", lw=2, label="K 沿大腿滑移位置 /mm")
ax2.fill_between(qq, Ky.min(), Ky.max(), color="#7d3c98", alpha=0.12)
ax2.annotate(f"需横向浮动 {float_mm:.1f} mm", (-95, (Ky.min()+Ky.max())/2),
             fontsize=9, color="#5b2c6f")
ax2.set_xlabel("膝相对角 q / °")
ax2.set_ylabel("mm")
ax2.set_title("(c) 纯滑套无法跟随膝销圆弧（需浮动）", fontsize=10)
ax2.legend(fontsize=8, loc="center left")
ax2.grid(alpha=0.3)

fig.tight_layout()
out = FIG / "fig26_滑套方案对比.png"
fig.savefig(out, dpi=190)
print("\n图：", out)
