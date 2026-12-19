# -*- coding: utf-8 -*-
"""
单腿平面四连杆运动学分析与尺度综合
=====================================
构型（膝被动联动）
  机架  : 髋座，含髋俯仰铰点 O2 与连杆固定铰点 D
  大腿  : O2 - A（A 为膝铰），由髋俯仰舵机驱动，摆角 ±45°
  小腿  : A - C - F（F 为足端），与大腿在 A 处铰接
  连杆  : D - C，把机架与小腿相连，构成闭链

  闭环 O2-A-C-D-O2：4 个构件（机架/大腿/小腿/连杆），4 个转动低副
  => F = 3*(4-1) - 2*4 = 1，单腿再加外展转动副 = 2，整机 8

  注意：连杆若改接在大腿上的某点，则 A、B、C 三点距离全被锁死，
        退化为刚性三角形，膝角将不随髋俯仰变化（曾用此错版验证过）。

坐标：O2 为原点，x 向前，y 向上；pitch=0 时大腿指向正下方。
所有尺寸来自 params.json。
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


def u(deg):
    r = math.radians(deg)
    return np.array([math.cos(r), math.sin(r)])


def circle_intersect(A, rA, B, rB, branch):
    """两圆交点：距 A 为 rA、距 B 为 rB 的点；无解返回 None"""
    d_vec = B - A
    d = float(np.linalg.norm(d_vec))
    if d < 1e-9 or d > rA + rB - 1e-9 or d < abs(rA - rB) + 1e-9:
        return None
    a = (rA ** 2 - rB ** 2 + d ** 2) / (2.0 * d)
    h2 = rA ** 2 - a ** 2
    if h2 < 0:
        return None
    ex = d_vec / d
    perp = np.array([-ex[1], ex[0]])
    return A + a * ex + branch * math.sqrt(h2) * perp


def effective_mu(angle_deg):
    a = angle_deg % 360.0
    if a > 180.0:
        a = 360.0 - a
    return min(a, 180.0 - a)


def solve_leg(leg, pitches_deg, branch0=+1):
    """位置分析：给定 hip pitch 序列，解小腿角、足端、传动角"""
    L1, L2 = leg["L1_thigh"], leg["L2_shank"]
    rC, betaC, L3 = leg["rC"], leg["betaC_deg"], leg["L3_coupler"]
    D = np.array([leg["Dx"], leg["Dy"]])

    out = {k: [] for k in ("pitch", "thigh_abs", "shank_abs", "knee_rel",
                           "mu", "ok", "A", "C")}
    foot, prev = [], None

    for p in pitches_deg:
        thigh = -90.0 + p
        A = L1 * u(thigh)
        cands = []
        for br in (branch0, -branch0):
            C = circle_intersect(A, rC, D, L3, br)
            if C is None:
                continue
            shank = math.degrees(math.atan2(*(C - A)[::-1])) - betaC
            shank = (shank + 180.0) % 360.0 - 180.0
            cands.append((C, shank))

        out["pitch"].append(p)
        out["thigh_abs"].append(thigh)
        out["A"].append(A)
        if not cands:
            out["ok"].append(False)
            out["shank_abs"].append(np.nan)
            out["knee_rel"].append(np.nan)
            out["mu"].append(np.nan)
            out["C"].append(np.array([np.nan, np.nan]))
            foot.append([np.nan, np.nan])
            continue

        if prev is None:
            C, shank = min(cands, key=lambda t: abs(abs(t[1] + 90.0)))
        else:
            C, shank = min(cands, key=lambda t: abs(t[1] - prev))
        prev = shank

        v1, v2 = A - C, D - C
        ang = math.degrees(math.acos(float(np.clip(
            np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2)), -1, 1))))

        out["ok"].append(True)
        out["shank_abs"].append(shank)
        out["knee_rel"].append(shank - thigh)
        out["mu"].append(effective_mu(ang))
        out["C"].append(C)
        foot.append(A + L2 * u(shank))

    for k in ("pitch", "thigh_abs", "shank_abs", "knee_rel", "mu", "A", "C"):
        out[k] = np.array(out[k])
    out["foot"] = np.array(foot)
    out["ok"] = np.array(out["ok"])
    return out


def stance_metrics(foot, ok, win_ratio=0.5):
    """在最平直的一段上定义支撑相，返回 (起, 止, 直线度RMS, 步长, 抬腿高度)"""
    if not np.all(ok):
        return None
    n = len(foot)
    m = max(4, int(n * win_ratio))
    best = None
    for i in range(0, n - m + 1):
        seg = foot[i:i + m]
        c = seg.mean(axis=0)
        _, _, vh = np.linalg.svd(seg - c)
        proj = (seg - c) @ vh[0]
        rms = float(np.sqrt(np.mean((seg - c - np.outer(proj, vh[0])) ** 2)))
        step = float(proj.max() - proj.min())
        if best is None or rms < best[2]:
            best = (i, i + m - 1, rms, step)
    i0, i1, rms, step = best
    lift = float(foot[:, 1].max() - foot[i0:i1 + 1, 1].mean())
    return i0, i1, rms, step, lift


def scan_synthesis(leg0, joint, synth):
    pitches = np.arange(joint["hip_pitch_min_deg"], joint["hip_pitch_max_deg"] + 0.01, 3.0)
    i0p = int(np.argmin(np.abs(pitches)))
    rows = []
    for dx in (-45, -35, -25, -15, -10):
        for dy in (-30, -20, -10, 0):
            for rC in (15, 20, 25, 30, 35):
                for betaC in (-90, -45, 0):
                    for L3 in range(30, 91, 5):
                        leg = dict(leg0, rC=float(rC), betaC_deg=float(betaC),
                                   L3_coupler=float(L3), Dx=float(dx), Dy=float(dy))
                        res = solve_leg(leg, pitches)
                        if not np.all(res["ok"]):
                            continue
                        if np.any(np.abs(np.diff(res["shank_abs"])) > 15):
                            continue
                        if (np.nanmin(res["knee_rel"]) < joint["knee_min_deg"]
                                or np.nanmax(res["knee_rel"]) > joint["knee_max_deg"]):
                            continue
                        foot_x0 = float(res["foot"][i0p, 0])
                        m = stance_metrics(res["foot"], res["ok"])
                        if m is None:
                            continue
                        i0, i1, rms, step, lift = m
                        mu_min = float(np.nanmin(res["mu"]))
                        if mu_min < synth["mu_min_deg"] or lift < synth["lift_min_mm"]:
                            continue
                        knee_swing = float(np.nanmax(res["knee_rel"]) - np.nanmin(res["knee_rel"]))
                        rows.append((dx, dy, rC, betaC, L3, mu_min, rms, step, lift,
                                     knee_swing, foot_x0, step * max(0.0, 1.0 - rms / 2.0)))
    return rows


def plot_schematic(leg, res, idx, path):
    fig, ax = plt.subplots(figsize=(6.4, 6.8))
    D = np.array([leg["Dx"], leg["Dy"]])
    for j in (max(0, idx - 15), min(len(res["pitch"]) - 1, idx + 15)):
        A, C, F = res["A"][j], res["C"][j], res["foot"][j]
        ax.plot([0, A[0]], [0, A[1]], "-", color="0.9", lw=4)
        ax.plot([A[0], F[0]], [A[1], F[1]], "-", color="0.9", lw=4)
        ax.plot([D[0], C[0]], [D[1], C[1]], "-", color="0.93", lw=2)

    A, C, F = res["A"][idx], res["C"][idx], res["foot"][idx]
    ax.plot([0, A[0]], [0, A[1]], "-", color="#1f4e79", lw=6, solid_capstyle="round",
            label="大腿 $L_1$=%.0f" % leg["L1_thigh"])
    ax.plot([A[0], F[0]], [A[1], F[1]], "-", color="#2e7d32", lw=6, solid_capstyle="round",
            label="小腿 $L_2$=%.0f" % leg["L2_shank"])
    ax.plot([D[0], C[0]], [D[1], C[1]], "-", color="#c62828", lw=3,
            label="连杆 $L_3$=%.0f" % leg["L3_coupler"])
    ax.plot([A[0], C[0]], [A[1], C[1]], "--", color="#c62828", lw=1, alpha=0.55)

    for pt, name, off in [(np.zeros(2), "$O_2$", (10, 6)), (A, "$A$ 膝", (12, 4)),
                          (C, "$C$", (-38, -6)), (D, "$D$", (-36, 10)),
                          (F, "足端", (8, -14))]:
        ax.plot(*pt, "o", color="k", ms=6, zorder=5)
        ax.annotate(name, pt, textcoords="offset points", xytext=off, fontsize=11)

    for pt in (np.zeros(2), D):
        ax.plot([pt[0] - 12, pt[0] + 12], [pt[1], pt[1]], "-", color="k", lw=2)
        for x in np.arange(pt[0] - 12, pt[0] + 13, 5):
            ax.plot([x, x - 4], [pt[1], pt[1] - 5], "-", color="k", lw=1)

    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x / mm（向前）")
    ax.set_ylabel("y / mm（向上）")
    ax.set_title("单腿四连杆机构简图（俯仰 0°，灰线为 %.0f° / %.0f° 极限位）"
                 % (res["pitch"][0], res["pitch"][-1]))
    ax.legend(loc="upper left", fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=200)
    plt.close(fig)


def plot_trajectory(res, win, path):
    foot = res["foot"]
    i0, i1 = win[0], win[1]
    fig, ax = plt.subplots(figsize=(6, 5))
    ax.plot(foot[:, 0], foot[:, 1], "-", color="0.55", lw=1.6, label="足端轨迹")
    ax.plot(foot[i0:i1 + 1, 0], foot[i0:i1 + 1, 1], "-", color="#c62828", lw=3, label="支撑相")
    ax.plot(*foot[0], "o", color="#1f4e79", ms=8,
            label="俯仰 %.0f°" % res["pitch"][0])
    ax.plot(*foot[-1], "s", color="#2e7d32", ms=8,
            label="俯仰 %.0f°" % res["pitch"][-1])
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x / mm")
    ax.set_ylabel("y / mm")
    ax.set_title("足端轨迹（被动膝约束下的单自由度曲线）")
    ax.legend(fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=200)
    plt.close(fig)


def plot_curves(res, synth, win, path):
    fig, axes = plt.subplots(2, 1, figsize=(7, 6.4), sharex=True)
    p = res["pitch"]
    axes[0].plot(p, res["knee_rel"], color="#2e7d32", lw=2)
    if win:
        axes[0].axvspan(p[win[0]], p[win[1]], color="#c62828", alpha=0.1, label="支撑相")
        axes[0].legend(fontsize=9)
    axes[0].set_ylabel("膝角 / °（相对大腿）")
    axes[0].grid(alpha=0.3)
    axes[0].set_title("膝角与传动角随髋俯仰变化")

    axes[1].plot(p, res["mu"], color="#c62828", lw=2, label="传动角 μ")
    axes[1].axhline(synth["mu_min_deg"], color="k", ls="--", lw=1,
                    label="许用 μ=%.0f°" % synth["mu_min_deg"])
    axes[1].axhline(synth["deadpoint_mu_deg"], color="#c62828", ls=":", lw=1, label="死点阈值")
    axes[1].set_xlabel("髋俯仰角 / °")
    axes[1].set_ylabel("μ / °")
    axes[1].set_ylim(0, 100)
    axes[1].grid(alpha=0.3)
    axes[1].legend(fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=200)
    plt.close(fig)


def plot_scan(rows, synth, leg, path):
    arr = np.array(rows)
    fig, ax = plt.subplots(figsize=(7.2, 5.2))
    sc = ax.scatter(arr[:, 9], arr[:, 5], c=arr[:, 7], s=30, cmap="viridis")
    ax.axhline(synth["mu_min_deg"], color="k", ls="--", lw=1,
               label="许用 μ=%.0f°" % synth["mu_min_deg"])
    hit = np.where(np.isclose(arr[:, 0], leg["Dx"]) & np.isclose(arr[:, 1], leg["Dy"])
                   & np.isclose(arr[:, 2], leg["rC"]) & np.isclose(arr[:, 3], leg["betaC_deg"])
                   & np.isclose(arr[:, 4], leg["L3_coupler"]))[0]
    if len(hit):
        r = arr[hit[0]]
        ax.scatter(r[9], r[5], s=200, facecolors="none", edgecolors="#c62828", lw=2,
                   label="当前基线")
    fig.colorbar(sc, label="支撑相步长 / mm")
    ax.set_xlabel("膝角摆幅 / °")
    ax.set_ylabel("最小传动角 / °")
    ax.set_title("尺度综合权衡：膝摆幅 vs 传动角（颜色=步长）")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=200)
    plt.close(fig)


def main():
    with open(BASE / "params.json", encoding="utf-8") as f:
        cfg = json.load(f)
    leg, synth = cfg["leg"], cfg["synthesis"]

    print("=" * 64)
    print("自由度复核：n=4（机架/大腿/小腿/连杆），pl=4（O2/A/C/D）")
    print("           F = 3(n-1) - 2pl = 3*3 - 8 = 1；叠加外展副 => 单腿 2，整机 8")
    print("=" * 64)

    pitches = np.arange(cfg["joint"]["hip_pitch_min_deg"],
                        cfg["joint"]["hip_pitch_max_deg"] + 0.01, 1.0)
    res = solve_leg(leg, pitches)
    if not np.all(res["ok"]):
        print("[警告] 无法装配的俯仰角：", np.round(res["pitch"][~res["ok"]], 1))

    win = stance_metrics(res["foot"], res["ok"])
    idx0 = int(np.argmin(np.abs(res["pitch"])))

    print("\n--- 基线杆长 ---")
    for k in ("L1_thigh", "L2_shank", "rC", "betaC_deg", "L3_coupler", "Dx", "Dy"):
        print(f"  {k:12s} = {leg[k]}")
    print("\n--- 位置分析 ---")
    print(f"  膝角范围     : {np.nanmin(res['knee_rel']):.1f}° ~ {np.nanmax(res['knee_rel']):.1f}°"
          f"（变化 {np.nanmax(res['knee_rel']) - np.nanmin(res['knee_rel']):.1f}°）")
    print(f"  传动角最小值 : {np.nanmin(res['mu']):.1f}°（许用 {synth['mu_min_deg']}°）")
    print(f"  死点         : {'存在' if np.nanmin(res['mu']) < synth['deadpoint_mu_deg'] else '不存在'}")
    print(f"  足端 x 范围  : {np.nanmin(res['foot'][:,0]):.1f} ~ {np.nanmax(res['foot'][:,0]):.1f} mm")
    print(f"  足端 y 范围  : {np.nanmin(res['foot'][:,1]):.1f} ~ {np.nanmax(res['foot'][:,1]):.1f} mm")
    if win:
        i0, i1, rms, step, lift = win
        print(f"  支撑相窗口   : 俯仰 {res['pitch'][i0]:.0f}° ~ {res['pitch'][i1]:.0f}°")
        print(f"  直线度 RMS   : {rms:.2f} mm")
        print(f"  步长         : {step:.1f} mm")
        print(f"  抬腿高度     : {lift:.1f} mm")

    plot_schematic(leg, res, idx0, FIG / "fig1_机构简图.png")
    if win:
        plot_trajectory(res, win, FIG / "fig2_足端轨迹.png")
    plot_curves(res, synth, win, FIG / "fig3_膝角与传动角.png")

    np.savetxt(DATA / "leg_curve.csv",
               np.column_stack([res["pitch"], res["thigh_abs"], res["shank_abs"],
                                res["knee_rel"], res["foot"][:, 0], res["foot"][:, 1],
                                res["mu"]]),
               delimiter=",", fmt="%.3f",
               header="pitch_deg,thigh_abs_deg,shank_abs_deg,knee_rel_deg,foot_x_mm,foot_y_mm,mu_deg",
               comments="")

    print("\n--- 尺度综合扫描 ---")
    rows = scan_synthesis(leg, cfg["joint"], synth)
    print(f"  可行解数量 : {len(rows)}")
    if rows:
        rows.sort(key=lambda r: -r[11])
        print("  表头: Dx, Dy, rC, betaC, L3, mu_min, RMS, 步长, 抬腿, 膝摆幅, 静止位偏移, 评分")
        for r in rows[:5]:
            print("   " + ", ".join(f"{v:.1f}" for v in r))
        plot_scan(rows, synth, leg, FIG / "fig4_尺度综合扫描.png")
        with open(DATA / "synthesis_scan.csv", "w", encoding="utf-8") as f:
            f.write("Dx,Dy,rC,betaC,L3,mu_min_deg,straight_rms_mm,step_mm,lift_mm,"
                    "knee_swing_deg,foot_x0_mm,score\n")
            for r in rows:
                f.write(",".join(f"{v:.3f}" for v in r) + "\n")
    else:
        print("  [警告] 无可行解，需放宽 mu_min 或 lift_min")

    print("\n图：", FIG)
    print("数据：", DATA)


if __name__ == "__main__":
    main()
