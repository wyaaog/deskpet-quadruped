# -*- coding: utf-8 -*-
"""3 自由度（髋外展）转向仿真：原地左/右转、弧线行走、直行基线

输出（sim/pet/）：
  summary_turn3d.json
  fig55_转向3dof.png
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
import mujoco
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

BASE = Path(__file__).resolve().parent.parent
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE / "硬件设计"))
sys.path.insert(0, str(HERE))

import build_pet_model as BM  # noqa: E402
import leg_kin as LK  # noqa: E402
from turn_gait import TurnGait  # noqa: E402

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

OUT = HERE / "pet"
OUT.mkdir(exist_ok=True)
LEGS = LK.LEGS
TH1N, QN = LK.neutral_m()
STALL_YAW = BM.ROLL_STALL
STALL_HIP = 9.4 * 0.0980665
STALL_KNEE = 2.2 * 0.0980665


def qpos_of(th, q):
    return -(math.radians(th) - math.radians(TH1N)), -(math.radians(q) - math.radians(QN))


def euler_deg(q):
    w, x, y, z = q
    roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = math.degrees(math.asin(max(-1, min(1, 2 * (w * y - z * x)))))
    yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return roll, pitch, yaw


def simulate(model, gait, duration, log_dt=0.02):
    data = mujoco.MjData(model)
    data.qpos[:] = model.qpos0
    data.qpos[0:3] = [0, 0, (gait.height + 6.0) / 1000.0]
    data.qpos[3:7] = [1, 0, 0, 0]
    for n in LEGS:
        phi, xp, zp = gait.targets(0.0)[n]
        q1, q2 = qpos_of(*LK.ik_m(xp, zp))
        data.qpos[model.jnt_qposadr[model.joint("roll_" + n).id]] = math.radians(phi)
        data.qpos[model.jnt_qposadr[model.joint("pitch_" + n).id]] = q1
        data.qpos[model.jnt_qposadr[model.joint("knee_" + n).id]] = q2
    mujoco.mj_forward(model, data)
    zmin = min(data.site("footsite_" + n).xpos[2] for n in LEGS) - 0.006
    data.qpos[2] -= zmin - 0.0015
    mujoco.mj_forward(model, data)

    rows, peak = [], np.zeros(model.nu)
    stride = max(1, int(log_dt / model.opt.timestep))
    for i in range(int(duration / model.opt.timestep)):
        t = i * model.opt.timestep
        tg = gait.targets(t)
        for n in LEGS:
            phi, xp, zp = tg[n]
            q1, q2 = qpos_of(*LK.ik_m(xp, zp))
            data.ctrl[model.actuator("r_" + n).id] = math.radians(phi)
            data.ctrl[model.actuator("p_" + n).id] = q1
            data.ctrl[model.actuator("k_" + n).id] = q2
        data.ctrl[model.actuator("tail").id] = math.radians(gait.tail(t))
        mujoco.mj_step(model, data)
        peak = np.maximum(peak, np.abs(data.actuator_force))
        if i % stride == 0:
            roll, pitch, yaw = euler_deg(data.qpos[3:7])
            roll_j = [math.degrees(data.joint("roll_" + n).qpos[0]) for n in LEGS]
            rows.append([t, data.qpos[0], data.qpos[1], data.qpos[2], roll, pitch, yaw,
                         min(roll_j), max(roll_j),
                         math.degrees(data.joint("roll_FL").qpos[0]),
                         tg["FL"][0]])
    return np.array(rows), peak


def summarize(model, log, peak):
    seg = log[int(len(log) * 0.4):]
    yaw = np.unwrap(np.radians(seg[:, 6]))
    dt = seg[-1, 0] - seg[0, 0]
    rate = math.degrees(yaw[-1] - yaw[0]) / dt
    dist = math.hypot(seg[-1, 1] - seg[0, 1], seg[-1, 2] - seg[0, 2])
    speed = dist * 1000 / dt
    yid = [model.actuator("r_" + n).id for n in LEGS]
    yt = float(peak[yid].max())
    return dict(
        yaw_rate_dps=round(rate, 1),
        yaw_total_deg=round(float(math.degrees(yaw[-1] - yaw[0])), 1),
        speed_mm_s=round(speed, 1),
        radius_mm=round(speed / math.radians(abs(rate)), 0) if abs(rate) > 0.5 else None,
        height_mean_mm=round(float(seg[:, 3].mean() * 1000), 1),
        height_std_mm=round(float(seg[:, 3].std() * 1000), 1),
        roll_rms_deg=round(float(np.sqrt(np.mean(seg[:, 4] ** 2))), 2),
        pitch_rms_deg=round(float(np.sqrt(np.mean(seg[:, 5] ** 2))), 2),
        yaw_joint_min=round(float(seg[:, 7].min()), 1),
        yaw_joint_max=round(float(seg[:, 8].max()), 1),
        torque_yaw_nm=round(yt, 3),
        usage_yaw=round(yt / STALL_YAW, 2),
        torque_hip_nm=round(float(peak[[model.actuator("p_" + n).id for n in LEGS]].max()), 3),
        torque_knee_nm=round(float(peak[[model.actuator("k_" + n).id for n in LEGS]].max()), 3),
        fell=bool(seg[:, 3].min() < 0.06 or np.abs(seg[:, 4]).max() > 50),
    )


SCENARIOS = [
    ("fwd", "直行基线", 0.0, 24.0, 0.0, 6.0),
    ("spot_l", "原地左转 20°/s", 20.0, 0.0, 0.0, 6.0),
    ("spot_r", "原地右转 20°/s", -20.0, 0.0, 0.0, 6.0),
    ("spot_l25", "原地左转 25°/s", 25.0, 0.0, 0.0, 6.0),
    ("arc_l", "弧线实验 A（icr=250）", 20.0, 24.0, 250.0, 8.0),
    ("arc_tight", "弧线实验 B（icr=150）", 20.0, 24.0, 150.0, 8.0),
]


def main():
    BM.build_mjcf()
    BM.build_urdf()
    model = mujoco.MjModel.from_xml_path(str(OUT / "pet_v5.xml"))
    print("=" * 78)
    print(f"V5 3 自由度转向仿真  nq={model.nq} nu={model.nu} 质量 {sum(model.body_mass):.3f} kg  "
          f"外展舵机 MG90S {STALL_YAW:.3f} N·m")
    print("=" * 78)

    res, logs = {}, {}
    for key, label, omega, stride, icr, dur in SCENARIOS:
        gait = TurnGait(omega, stride=stride, icr_mm=icr)
        log, peak = simulate(model, gait, dur)
        m = summarize(model, log, peak)
        m["label"] = label
        m["cmd_yaw_dps"] = omega
        res[key] = m
        logs[key] = log
        r = f"{m['radius_mm']:.0f} mm" if m["radius_mm"] else "—"
        print(f"  {label:<14} 航向 {m['yaw_rate_dps']:>+6.1f}°/s  速度 {m['speed_mm_s']:>6.1f}mm/s  "
              f"半径 {r:>8}  高度 {m['height_mean_mm']:.1f}mm  roll {m['roll_rms_deg']:.2f}°  "
              f"外展轴 {m['yaw_joint_min']:+.0f}~{m['yaw_joint_max']:+.0f}°  "
              f"外展力矩 {m['torque_yaw_nm']:.3f}({m['usage_yaw']*100:.0f}%)  "
              f"跌倒 {'是' if m['fell'] else '否'}")

    json.dump(res, open(OUT / "summary_turn3d.json", "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)

    fig = plt.figure(figsize=(10.4, 7.0))
    a = fig.add_subplot(2, 2, 1)
    for k, c in (("spot_l", "#c0392b"), ("spot_r", "#2e7d32"), ("spot_l25", "#8e44ad")):
        a.plot(logs[k][:, 0], np.unwrap(np.radians(logs[k][:, 6])) * 180 / math.pi, lw=1.5,
               color=c, label=res[k]["label"])
    a.set_xlabel("t/s"); a.set_ylabel("航向角/°"); a.grid(alpha=.3); a.legend(fontsize=8)
    a.set_title("(a) 原地转向航向")

    a = fig.add_subplot(2, 2, 2)
    for k, c in (("arc_l", "#e67e22"), ("arc_tight", "#8e44ad")):
        a.plot(logs[k][:, 1] * 1000, logs[k][:, 2] * 1000, lw=1.6, color=c, label=res[k]["label"])
        a.plot(logs[k][-1, 1] * 1000, logs[k][-1, 2] * 1000, "o", color=c, ms=4)
    a.set_xlabel("x/mm"); a.set_ylabel("y/mm"); a.set_aspect("equal"); a.grid(alpha=.3)
    a.legend(fontsize=8); a.set_title("(b) 弧线行走轨迹（8 s）")

    a = fig.add_subplot(2, 2, 3)
    keys = [k for k, *_ in SCENARIOS]
    a.bar(range(len(keys)), [res[k]["torque_yaw_nm"] for k in keys], .55, color="#1f4e79")
    a.axhline(STALL_YAW, color="#c0392b", ls="--", lw=1, label=f"MG90S 堵转 {STALL_YAW:.2f}")
    a.set_xticks(range(len(keys))); a.set_xticklabels([res[k]["label"] for k in keys], rotation=25, fontsize=8)
    a.set_ylabel("峰值外展力矩/N·m"); a.grid(alpha=.3, axis="y"); a.legend(fontsize=8)
    a.set_title("(c) 外展关节力矩")

    a = fig.add_subplot(2, 2, 4)
    a.plot(logs["spot_l"][:, 0], logs["spot_l"][:, 10], lw=1.2, color="#7f8c8d", label="指令（左转 20°/s）")
    a.plot(logs["spot_l"][:, 0], logs["spot_l"][:, 9], lw=1.2, color="#c0392b", label="实际（FL）")
    a.axhline(BM.ROLL_RANGE * 180 / math.pi, color="k", ls=":", lw=1)
    a.axhline(-BM.ROLL_RANGE * 180 / math.pi, color="k", ls=":", lw=1)
    a.set_xlabel("t/s"); a.set_ylabel("外展关节角/°"); a.grid(alpha=.3); a.legend(fontsize=7)
    a.set_title("(d) FL 外展关节：指令 vs 实际")

    fig.suptitle("3 自由度（髋外展）转向验证", fontsize=12)
    fig.tight_layout(); fig.savefig(OUT / "fig55_转向3dof.png", dpi=190); plt.close(fig)
    print("-" * 78)
    print("  指标：", OUT / "summary_turn3d.json")
    print("  图：", OUT / "fig55_转向3dof.png")


if __name__ == "__main__":
    main()
