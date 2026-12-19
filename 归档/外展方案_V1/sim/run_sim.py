# -*- coding: utf-8 -*-
"""四足整机仿真：站立验证 + 小跑步态 + 稳定性指标
=================================================
运行：python sim/run_sim.py
输出：sim/data/gait_log.csv、sim/data/summary.json、
      sim/figures/fig11_步态时序.png、fig11_步态快照.png
"""
import json
import math
from pathlib import Path

import numpy as np
import mujoco

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

BASE = Path(__file__).resolve().parent.parent
SIM = Path(__file__).resolve().parent
DATA = SIM / "data"
FIG = SIM / "figures"
DATA.mkdir(exist_ok=True)
FIG.mkdir(exist_ok=True)

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

LEGS = ["FL", "FR", "RL", "RR"]


def gait_cmd(lg, t, g):
    """小跑：俯仰推进 + 摆动相外展抬腿
    - 单腿只有 1 个俯仰自由度，足端轨迹是弧线；若只摆动俯仰，摆动相足端
      仍贴着地面，净推进为零（仿真已复现）。利用腿面相对外展轴外移 22mm，
      外展 10° 可把足端抬起约 8mm，从而形成完整摆动。
    """
    f = g["freq_hz"]
    ph = (t * f) % 1.0
    if lg in ("FR", "RL"):
        ph = (ph + 0.5) % 1.0
    front = lg[0] == "F"
    side = 1 if lg[1] == "L" else -1
    pf, pb = g["pitch_front_deg"], g["pitch_back_deg"]
    duty = g["duty"]
    if ph < duty:                       # 支撑相：足端匀速后移
        u = ph / duty
        p = (pf + (pb - pf) * u) if not front else (pb + (pf - pb) * u)
        a = 0.0
    else:                               # 摆动相：抬腿并回到前端
        u = (ph - duty) / (1.0 - duty)
        w = 0.5 - 0.5 * math.cos(math.pi * u)
        p = (pb + (pf - pb) * w) if not front else (pf + (pb - pf) * w)
        a = side * g["lift_deg"] * math.sin(math.pi * u)
        if front:
            a = -a
    return p, a


def set_pose(model, data):
    meta = json.load(open(SIM / "initial_pose.json", encoding="utf-8"))
    data.qpos[:] = model.qpos0
    data.qpos[0:3] = [0, 0, 0.16]
    data.qpos[3:7] = [1, 0, 0, 0]
    for n in LEGS:
        data.qpos[model.jnt_qposadr[model.joint("pitch_" + n).id]] = meta["q1"]
        data.qpos[model.jnt_qposadr[model.joint("knee_" + n).id]] = meta["q2"]
        data.qpos[model.jnt_qposadr[model.joint("coup_" + n).id]] = meta["q3"]
        data.qpos[model.jnt_qposadr[model.joint("abd_" + n).id]] = 0.0
    mujoco.mj_forward(model, data)
    # 让最低足端落到地面
    zmin = min(data.site("foot_" + n).xpos[2] for n in LEGS) - 0.006
    data.qpos[2] -= zmin - 0.0015
    mujoco.mj_forward(model, data)
    return meta


def verify(model, data, meta, cfg):
    print("=" * 66)
    print("几何/闭环自检")
    print("=" * 66)
    F = meta["foot_rel"]
    hipx = cfg["sim"]["hip_offset_x"] / 1000.0
    hipy = cfg["sim"]["hip_half_width"] / 1000.0
    off = cfg["hip_bracket"]["pitch_axis_z"] / 1000.0
    O2x = cfg["hip_bracket"]["O2_in_bracket_xy"][0] / 1000.0
    worst_foot = 0.0
    for n in LEGS:
        fx = 1 if n[0] == "F" else -1
        side = 1 if n[1] == "L" else -1
        yoff = (-1 if fx > 0 else 1) * side * off
        if fx > 0:
            wx = fx * hipx - (O2x + F[0] / 1000.0)
            wy = side * hipy - yoff
        else:
            wx = fx * hipx + (O2x + F[0] / 1000.0)
            wy = side * hipy + yoff
        wz = data.qpos[2] + F[1] / 1000.0
        d = np.linalg.norm(data.site("foot_" + n).xpos - np.array([wx, wy, wz]))
        worst_foot = max(worst_foot, d)
    worst_loop = max(np.linalg.norm(data.site("cend_" + n).xpos
                                    - data.site("D_" + n).xpos) for n in LEGS)
    knee = -math.degrees(data.joint("knee_FL").qpos[0])
    print(f"  足端位置 vs 解析解   最大偏差 {worst_foot*1000:.3f} mm")
    print(f"  闭环 D 点残差        最大 {worst_loop*1000:.3f} mm")
    print(f"  中立位膝角           {knee:.2f}°（解析 {meta['knee_deg']:.2f}°）")
    return dict(foot_err_mm=worst_foot * 1000, loop_err_mm=worst_loop * 1000,
                knee_deg=knee, knee_analytic=meta["knee_deg"])


def run(model, data, ctrl_fn, duration, log_dt=0.02, snap_times=None):
    n = int(duration / model.opt.timestep)
    stride = max(1, int(log_dt / model.opt.timestep))
    rows = []
    snaps = []
    snap_times = snap_times or []
    for i in range(n):
        t = i * model.opt.timestep
        if ctrl_fn is not None:
            data.ctrl[:] = ctrl_fn(t)
        mujoco.mj_step(model, data)
        if i % stride == 0:
            q = data.qpos[3:7]
            w, x, y, z = q
            roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
            pitch = math.asin(np.clip(2 * (w * y - z * x), -1, 1))
            rows.append([t, data.qpos[0], data.qpos[1], data.qpos[2],
                         math.degrees(roll), math.degrees(pitch),
                         -math.degrees(data.joint("knee_FL").qpos[0])])
        for st in snap_times:
            if abs(t - st) < model.opt.timestep * 0.5:
                snaps.append(snapshot(model, data))
    return np.array(rows), snaps


def snapshot(model, data):
    pts = {}
    for n in LEGS:
        hip = data.body("hip_" + n).xpos.copy()
        O2 = data.body("thigh_" + n).xpos.copy()
        A = data.body("shank_" + n).xpos.copy()
        F = data.site("foot_" + n).xpos.copy()
        C = data.body("coupler_" + n).xpos.copy()
        D = data.site("D_" + n).xpos.copy()
        pts[n] = dict(hip=hip, O2=O2, A=A, F=F, C=C, D=D)
    tq = data.body("torso").xpos.copy()
    R = data.body("torso").xmat.reshape(3, 3)
    corners = []
    sx, sy, sz = 0.075, 0.044, 0.017
    for dx in (-sx, sx):
        for dy in (-sy, sy):
            for dz in (-sz, sz):
                corners.append(tq + R @ np.array([dx, dy, dz]))
    pts["torso"] = dict(corners=np.array(corners), c=tq)
    return pts


def plot_timeseries(log, path, gait):
    t = log[:, 0]
    fig, ax = plt.subplots(3, 1, figsize=(8.6, 7.4), sharex=True)
    ax[0].plot(t, log[:, 3] * 1000, color="#1f4e79", lw=1.6)
    ax[0].set_ylabel("机身高度 z / mm")
    ax[0].grid(alpha=0.3)
    ax[0].set_title("小跑步态时序（%.1f Hz，俯仰行程 %.0f°，外展抬腿 %.0f°）"
                    % (gait["freq_hz"],
                       gait["pitch_front_deg"] - gait["pitch_back_deg"],
                       gait["lift_deg"]))
    ax[1].plot(t, log[:, 4], color="#c0392b", lw=1.2, label="roll")
    ax[1].plot(t, log[:, 5], color="#2e7d32", lw=1.2, label="pitch")
    ax[1].set_ylabel("姿态 / °")
    ax[1].legend(fontsize=8)
    ax[1].grid(alpha=0.3)
    ax[2].plot(t, log[:, 1] * 1000, color="#8e44ad", lw=1.6)
    ax[2].set_ylabel("前进 x / mm")
    ax[2].set_xlabel("t / s")
    ax[2].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=190)
    plt.close(fig)


def plot_snapshots(snaps, times, path):
    n = len(snaps)
    fig = plt.figure(figsize=(12.5, 7.2))
    for k, s in enumerate(snaps):
        ax = fig.add_subplot(2, (n + 1) // 2, k + 1, projection="3d")
        cx = s["torso"]["c"][0]
        sh = lambda p: np.array([p[0] - cx, p[1], p[2]])
        c = s["torso"]["corners"] - np.array([cx, 0, 0])
        idx = [(0, 1), (1, 3), (3, 2), (2, 0), (4, 5), (5, 7), (7, 6), (6, 4),
               (0, 4), (1, 5), (2, 6), (3, 7)]
        for a, b in idx:
            ax.plot(*zip(c[a], c[b]), color="0.45", lw=1.0)
        for name in LEGS:
            p = s[name]
            col = "#1f4e79" if name[1] == "L" else "#7fa6c9"
            ax.plot(*zip(sh(p["hip"]), sh(p["O2"]), sh(p["A"]), sh(p["F"])),
                    color=col, lw=2.2)
            ax.plot(*zip(sh(p["D"]), sh(p["C"])), color="#c0392b", lw=1.4)
            F = sh(p["F"])
            ax.plot([F[0]], [F[1]], [F[2]], "o", color="k", ms=3)
        ax.plot([-0.2, 0.2, 0.2, -0.2, -0.2], [-0.12, -0.12, 0.12, 0.12, -0.12],
                [0, 0, 0, 0, 0], color="0.85", lw=0.8)
        ax.set_xlim(-0.2, 0.2)
        ax.set_ylim(-0.12, 0.12)
        ax.set_zlim(0, 0.19)
        ax.set_box_aspect((0.40, 0.24, 0.19))
        ax.set_xticks([-0.2, 0, 0.2])
        ax.set_yticks([-0.1, 0, 0.1])
        ax.set_zticks([0, 0.05, 0.10, 0.15])
        ax.view_init(elev=12, azim=-72)
        ax.set_title("t=%.1fs" % times[k], fontsize=9)
        ax.tick_params(labelsize=6)
    fig.suptitle("步态快照（深蓝 左侧腿，浅蓝 右侧腿，红 连杆，灰 机身）", fontsize=11)
    fig.tight_layout()
    fig.savefig(path, dpi=180)
    plt.close(fig)


def main():
    cfg = json.load(open(BASE / "硬件设计" / "params.json", encoding="utf-8"))
    model = mujoco.MjModel.from_xml_path(str(SIM / "quadruped.xml"))
    data = mujoco.MjData(model)
    meta = set_pose(model, data)
    ver = verify(model, data, meta, cfg)

    # 站立 1.2s
    log, _ = run(model, data, lambda t: np.zeros(model.nu), 1.2)
    z_stand = log[-1, 3]
    print(f"  站立 1.2s 后机身高度 {z_stand*1000:.1f} mm，"
          f"膝角 {abs(log[-1,6]):.2f}°，滚转 {log[-1,4]:+.2f}°，俯仰 {log[-1,5]:+.2f}°")

    # 复位后跑步态
    data2 = mujoco.MjData(model)
    set_pose(model, data2)
    gait = cfg["sim"]["gait"]
    f = gait["freq_hz"]
    amp = gait["pitch_front_deg"] - gait["pitch_back_deg"]
    print("\n" + "=" * 66)
    print(f"小跑步态 {f} Hz，俯仰行程 {amp:.0f}°，外展抬腿 {gait['lift_deg']}°，"
          f"时长 {gait['duration_s']} s")
    print("=" * 66)

    def ctrl(t):
        s = min(1.0, t / 0.8)             # 起步幅值渐变，避免瞬间冲击
        u = np.zeros(model.nu)
        for n in LEGS:
            p, a = gait_cmd(n, t, gait)
            u[model.actuator("p_" + n).id] = -math.radians(p * s)
            u[model.actuator("a_" + n).id] = math.radians(a * s)
        return u

    T = gait["duration_s"]
    snaps = []
    snap_times = [1.5, 2.0, 2.5, 3.0]
    log, snaps = run(model, data2, ctrl, T, snap_times=snap_times)

    # 指标（取后 60%）
    k0 = int(len(log) * 0.4)
    seg = log[k0:]
    z = seg[:, 3]
    summary = dict(
        verify=ver,
        stand_height_mm=float(z_stand * 1000),
        gait=dict(freq_hz=f, amp_deg=amp, duration_s=T),
        height_mean_mm=float(z.mean() * 1000),
        height_std_mm=float(z.std() * 1000),
        roll_rms_deg=float(np.sqrt(np.mean(seg[:, 4] ** 2))),
        pitch_rms_deg=float(np.sqrt(np.mean(seg[:, 5] ** 2))),
        roll_max_deg=float(np.abs(seg[:, 4]).max()),
        pitch_max_deg=float(np.abs(seg[:, 5]).max()),
        travel_mm=float((seg[-1, 1] - seg[0, 1]) * 1000),
        travel_total_mm=float((log[-1, 1] - log[0, 1]) * 1000),
        lateral_mm=float((seg[-1, 2] - seg[0, 2]) * 1000),
        speed_mm_s=float((seg[-1, 1] - seg[0, 1]) * 1000 / (seg[-1, 0] - seg[0, 0])),
        knee_min_deg=float(seg[:, 6].min()),
        knee_max_deg=float(seg[:, 6].max()),
        fell=bool(z.min() < 0.06 or np.abs(seg[:, 4]).max() > 55),
    )
    print(f"  机身高度   {summary['height_mean_mm']:.1f} ± {summary['height_std_mm']:.1f} mm")
    print(f"  roll RMS   {summary['roll_rms_deg']:.2f}°（max {summary['roll_max_deg']:.2f}°）")
    print(f"  pitch RMS  {summary['pitch_rms_deg']:.2f}°（max {summary['pitch_max_deg']:.2f}°）")
    print(f"  前进位移   全程 {summary['travel_total_mm']:.1f} mm / {T:.1f}s，"
          f"稳态 {summary['speed_mm_s']:.1f} mm/s，横向漂移 {summary['lateral_mm']:.1f} mm")
    print(f"  膝角范围   {-summary['knee_max_deg']:.1f}° ~ {-summary['knee_min_deg']:.1f}°")
    print(f"  是否跌倒   {'是' if summary['fell'] else '否'}")

    np.savetxt(DATA / "gait_log.csv", log, delimiter=",", fmt="%.5f",
               header="t_s,x_m,y_m,z_m,roll_deg,pitch_deg,knee_FL_deg", comments="")
    json.dump(summary, open(DATA / "summary.json", "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)
    plot_timeseries(log, FIG / "fig11_步态时序.png", gait)
    plot_snapshots(snaps, snap_times, FIG / "fig12_步态快照.png")
    print("\n数据：", DATA)
    print("图：", FIG)


if __name__ == "__main__":
    main()
