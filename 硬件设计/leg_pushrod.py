# -*- coding: utf-8 -*-
"""V2 主动推杆膝：运动学、推杆综合与足端轨迹
=================================================
 大腿：MG996R 直驱 O2，L1=64
 小腿：MG90S 经曲柄 r=14 + 推杆 L=97.7 推动膝下 10mm 处的销 K
 取消外展，整机 8 舵机（4×MG996R + 4×MG90S）
 坐标：O2 为原点，x 前、y 上；足端目标 (x,z) 相对 O2，z 为负向下。
输出：figures/fig20_推杆膝原理.png、data/pushrod_check.csv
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
FIG.mkdir(exist_ok=True)
DATA.mkdir(exist_ok=True)

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

CFG = json.load(open(BASE / "params_v2.json", encoding="utf-8"))
LEG = CFG["leg"]
PUSH = CFG["knee_pushrod"]
GAIT = CFG["gait"]

L1, L2 = LEG["L1_thigh"], LEG["L2_shank"]
H0 = LEG["H0"]
C0 = np.array(PUSH["C0_xy"], float)
RC = PUSH["crank_r"]
RK = PUSH["lever_r"]
PHIK = math.radians(PUSH["lever_phi_deg"])
LP = PUSH["rod_len"]


def ik(x, z):
    """足端相对 O2 -> (大腿绝对角 th1, 膝相对角 q)，度"""
    d = min(math.hypot(x, z), L1 + L2 - 0.5)
    al = math.degrees(math.atan2(z, x))
    be = math.degrees(math.acos(max(-1, min(1, (d * d + L1 * L1 - L2 * L2) / (2 * d * L1)))))
    ga = math.degrees(math.acos(max(-1, min(1, (L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2)))))
    return al + be, -(180.0 - ga)


def fk(th1, q):
    th2 = th1 + q
    A = np.array([L1 * math.cos(math.radians(th1)), L1 * math.sin(math.radians(th1))])
    F = A + L2 * np.array([math.cos(math.radians(th2)), math.sin(math.radians(th2))])
    K = A + RK * np.array([math.cos(math.radians(th2) + PHIK), math.sin(math.radians(th2) + PHIK)])
    return A, F, K, th2


def servo(th1, q):
    """给定大腿/膝角，返回曲柄角（度）与传动角"""
    A, F, K, th2 = fk(th1, q)
    d = float(np.linalg.norm(K - C0))
    if d > RC + LP or d < abs(LP - RC):
        return None
    ang = math.atan2(K[1] - C0[1], K[0] - C0[0])
    al = math.acos(max(-1, min(1, (d * d + RC * RC - LP * LP) / (2 * d * RC))))
    tm = ang + al
    M = C0 + RC * np.array([math.cos(tm), math.sin(tm)])
    gk = _ang(K - M, A - K)
    gm = _ang(M - C0, K - M)
    return math.degrees(tm), gk, gm, M, K, A, F


def _ang(u, v):
    c = np.dot(u, v) / (np.linalg.norm(u) * np.linalg.norm(v) + 1e-12)
    return math.degrees(math.acos(max(-1, min(1, c))))


def foot_target(lg, t):
    ph = (t * GAIT["freq_hz"] + GAIT["phase"][lg]) % 1.0
    X0, H = GAIT["stroke_x"], H0
    if ph < GAIT["duty"]:
        u = ph / GAIT["duty"]
        return X0 - 2 * X0 * u, -H, "支撑"
    u = (ph - GAIT["duty"]) / (1 - GAIT["duty"])
    w = 0.5 - 0.5 * math.cos(math.pi * u)
    return -X0 + 2 * X0 * w, -H + GAIT["lift"] * math.sin(math.pi * u), "摆动"


def workspace(n=25):
    """一个完整周期的足端目标 + 解算"""
    out = []
    for i in range(n):
        t = i / n / GAIT["freq_hz"]
        x, z, ph = foot_target("FL", t)
        th1, q = ik(x, z)
        s = servo(th1, q)
        if s is None:
            out.append(dict(t=t, x=x, z=z, phase=ph, ok=False))
            continue
        tm, gk, gm, M, K, A, F = s
        out.append(dict(t=t, x=x, z=z, phase=ph, th1=th1, q=q, tm=tm,
                        gk=gk, gm=gm, M=M, K=K, A=A, F=F, ok=True))
    return out


def main():
    print("=" * 68)
    print("V2 主动推杆膝（取消外展）")
    print("=" * 68)
    print(f"  L1=L2={L1}  H0={H0}  曲柄 r={RC}  推杆 L={LP}  膝销 r={RK}  伺服位 C0={tuple(C0)}")

    # 中立位
    th1, q = ik(0.0, -H0)
    s = servo(th1, q)
    print(f"  中立位：大腿 {th1:.2f}°，膝 {q:.2f}°，曲柄 {s[0]:.2f}°，"
          f"γK {s[1]:.1f}°，γM {s[2]:.1f}°")
    A, F, K, th2 = fk(th1, q)
    print(f"  中立位足端 ({F[0]:.1f}, {F[1]:.1f})，膝销 K ({K[0]:.1f}, {K[1]:.1f})，"
          f"推杆长 {np.linalg.norm(s[3]-K):.2f}")

    ws = workspace(30)
    ok = [w for w in ws if w["ok"]]
    tms = [w["tm"] for w in ok]
    gks = [w["gk"] for w in ok]
    gms = [w["gm"] for w in ok]
    ths = [w["th1"] for w in ok]
    qs = [w["q"] for w in ok]
    print(f"  工作空间：大腿 {min(ths):.1f}~{max(ths):.1f}°，膝 {min(qs):.1f}~{max(qs):.1f}°")
    print(f"  曲柄角 {min(tms):.1f}~{max(tms):.1f}°（行程 {max(tms)-min(tms):.1f}°）")
    print(f"  传动角：K 处 {min(gks):.1f}~{max(gks):.1f}°，曲柄处 {min(gms):.1f}~{max(gms):.1f}°")
    ratio = max((RC * math.sin(math.radians(w["gm"]))) /
                (RK * math.sin(math.radians(w["gk"]))) for w in ok)
    print(f"  舵机力矩 / 膝力矩 需要倍数 ≤ {ratio:.2f}"
          f"（MG90S 0.22 N·m → 膝可承受 {0.22/ratio:.3f} N·m）")

    np.savetxt(DATA / "pushrod_check.csv",
               np.column_stack([[w["t"] for w in ok], [w["x"] for w in ok],
                                [w["z"] for w in ok], [w["th1"] for w in ok],
                                [w["q"] for w in ok], [w["tm"] for w in ok],
                                [w["gk"] for w in ok], [w["gm"] for w in ok]]),
               delimiter=",", fmt="%.3f",
               header="t_s,foot_x_mm,foot_z_mm,thigh_deg,knee_deg,servo_deg,gamma_K_deg,gamma_M_deg",
               comments="")

    # ---------- 图 ----------
    fig = plt.figure(figsize=(14.4, 5.6))
    ax1 = fig.add_subplot(1, 3, 1)
    picks = [11, 0, 26]       # 中立 / 支撑前端 / 摆动顶
    cols = ["#1f4e79", "#2e7d32", "#c0392b"]
    for idx, c in zip(picks, cols):
        w = ws[idx]
        if not w["ok"]:
            continue
        A, F, K = w["A"], w["F"], w["K"]
        M = w["M"]
        ax1.plot([0, A[0]], [0, A[1]], color=c, lw=5, solid_capstyle="round")
        ax1.plot([A[0], F[0]], [A[1], F[1]], color=c, lw=5, solid_capstyle="round", alpha=0.55)
        ax1.plot([C0[0], M[0]], [C0[1], M[1]], color="#7d3c98", lw=3)
        ax1.plot([M[0], K[0]], [M[1], K[1]], color="#e67e22", lw=2.2)
        ax1.plot([A[0], K[0]], [A[1], K[1]], color="#c0392b", lw=2)
        ax1.plot([K[0]], [K[1]], "o", color="#e67e22", ms=5)
        ax1.plot([F[0]], [F[1]], "o", color=c, ms=5)
    ax1.plot(*C0, "s", color="#7d3c98", ms=8)
    ax1.annotate("MG90S 曲柄", C0, textcoords="offset points", xytext=(-58, 10), fontsize=9,
                 color="#7d3c98")
    ax1.annotate("推杆", ((C0[0] + ws[0]["K"][0]) / 2, (C0[1] + ws[0]["K"][1]) / 2),
                 textcoords="offset points", xytext=(10, 8), fontsize=9, color="#e67e22")
    ax1.annotate("K 膝销", ws[0]["K"], textcoords="offset points", xytext=(6, -14), fontsize=9)
    ax1.set_aspect("equal")
    ax1.grid(alpha=0.3)
    ax1.set_title("推杆膝机构（3 个位姿）", fontsize=10)
    ax1.set_xlabel("x / mm"); ax1.set_ylabel("y / mm")

    ax2 = fig.add_subplot(1, 3, 2)
    px = [w["x"] for w in ws]; pz = [w["z"] for w in ws]
    ax2.plot(px, pz, "-", color="0.6", lw=1.2)
    st = [(w["x"], w["z"]) for w in ws if w["phase"] == "支撑"]
    sw = [(w["x"], w["z"]) for w in ws if w["phase"] == "摆动"]
    ax2.plot(*zip(*st), "-", color="#c0392b", lw=4, label="支撑")
    ax2.plot(*zip(*sw), "-", color="#2e7d32", lw=2, label="摆动")
    ax2.set_aspect("equal"); ax2.grid(alpha=0.3); ax2.legend(fontsize=8)
    ax2.set_title("足端目标轨迹（闭环）", fontsize=10)
    ax2.set_xlabel("x / mm"); ax2.set_ylabel("y / mm")

    ax3 = fig.add_subplot(1, 3, 3)
    ax3.plot([w["t"] for w in ok], [w["th1"] + 90 for w in ok],
             color="#1f4e79", lw=1.6, label="髋俯仰")
    ax3.plot([w["t"] for w in ok], [-w["q"] for w in ok],
             color="#2e7d32", lw=1.6, label="膝角(绝对值)")
    ax3.plot([w["t"] for w in ok], [w["tm"] for w in ok],
             color="#7d3c98", lw=1.6, label="MG90S 曲柄")
    ax3.set_xlabel("t / s"); ax3.set_ylabel("角度 / °")
    ax3.grid(alpha=0.3); ax3.legend(fontsize=8)
    ax3.set_title("一个步态周期内的关节角", fontsize=10)
    fig.tight_layout()
    fig.savefig(FIG / "fig20_推杆膝原理.png", dpi=190)
    plt.close(fig)
    print("\n图：", FIG / "fig20_推杆膝原理.png")
    print("数据：", DATA / "pushrod_check.csv")


if __name__ == "__main__":
    main()
