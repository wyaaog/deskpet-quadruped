# -*- coding: utf-8 -*-
"""V2.1 整机仿真：8 舵机（髋俯仰 + 推杆主动膝），四拍爬行
==========================================================
- 每条腿 2 自由度，足端走闭环轨迹（支撑相水平后移 + 摆动相抬腿 18mm）
- 膝关节在 MuJoCo 里用等效位置伺服（推杆的减速/传动已在 leg_pushrod.py 中校验）
- 两舵机同层上下叠置、推杆走大腿后侧（几何见 hip_bracket_v2.py）
- 输出曲柄舵机角、机身高度/roll/pitch/速度
输出：sim/v2/quadruped_v2.xml、sim/v2/fig21_步态.png、sim/v2/summary_v2.json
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
SIM = Path(__file__).resolve().parent
MECH = BASE / "硬件设计"
OUT = SIM / "v2"
OUT.mkdir(exist_ok=True)
sys.path.insert(0, str(MECH))
import leg_pushrod as LP  # noqa: E402

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

CFG = json.load(open(MECH / "params_v2.json", encoding="utf-8"))
LEG, BODY, GAIT = CFG["leg"], CFG["body"], CFG["gait"]
LEGS = ["FL", "FR", "RL", "RR"]
L1, L2 = LEG["L1_thigh"] / 1000.0, LEG["L2_shank"] / 1000.0
H0 = LEG["H0"]


def build():
    hipx, hipy = BODY["hip_x"] / 1000.0, BODY["hip_half_width"] / 1000.0
    J = CFG["joint"]
    pv = [-math.radians(J["pitch_min_deg"]), -math.radians(J["pitch_max_deg"])]
    kv = [-math.radians(J["knee_min_deg"]), -math.radians(J["knee_max_deg"])]
    p_lo, p_hi = min(pv), max(pv)
    k_lo, k_hi = min(kv), max(kv)
    parts = []
    for name, fx, side in [("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1)]:
        parts.append(f"""
      <body name="hip_{name}" pos="{fx*hipx:.4f} {side*hipy:.4f} 0.0">
        <geom type="box" size="0.024 0.016 0.020" mass="0.040" rgba="0.55 0.65 0.8 1"/>
        <body name="thigh_{name}" pos="0 0 0">
          <joint name="pitch_{name}" type="hinge" axis="0 1 0" range="{p_lo:.4f} {p_hi:.4f}"/>
          <geom type="capsule" fromto="0 0 0 0 0 {-L1:.4f}" size="0.008" mass="0.0088"
                rgba="0.15 0.35 0.55 1"/>
          <body name="shank_{name}" pos="0 0 {-L1:.4f}">
            <joint name="knee_{name}" type="hinge" axis="0 1 0" range="{k_lo:.4f} {k_hi:.4f}"/>
            <geom type="capsule" fromto="0 0 0 0 0 {-L2:.4f}" size="0.007" mass="0.0081"
                  rgba="0.15 0.45 0.2 1"/>
            <geom name="footgeo_{name}" type="sphere" pos="0 0 {-L2:.4f}" size="0.006"
                  mass="0.002" contype="1" conaffinity="1" friction="0.9 0.02 0.001"
                  rgba="0.1 0.1 0.1 1"/>
            <site name="foot_{name}" pos="0 0 {-L2:.4f}" size="0.002"/>
          </body>
        </body>
      </body>""")
    act = []
    for n in LEGS:
        act.append(f'    <position name="p_{n}" joint="pitch_{n}" kp="30" kv="1.5" '
                   f'ctrlrange="{p_lo:.4f} {p_hi:.4f}" forcerange="-1.2 1.2"/>')
        act.append(f'    <position name="k_{n}" joint="knee_{n}" kp="12" kv="0.8" '
                   f'ctrlrange="{k_lo:.4f} {k_hi:.4f}" forcerange="-0.35 0.35"/>')
    xml = f"""<mujoco model="quadruped_v2_pushrod">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.002" iterations="60" integrator="implicitfast"
          cone="elliptic" impratio="10"/>
  <default>
    <geom contype="0" conaffinity="0" condim="3" friction="0.9 0.02 0.001"
          rgba="0.6 0.6 0.6 1"/>
    <joint damping="0.03" armature="0.001" frictionloss="0.01"/>
  </default>
  <worldbody>
    <geom name="floor" type="plane" size="3 3 0.05" contype="1" conaffinity="1"
          rgba="0.92 0.92 0.9 1"/>
    <light pos="0 0 2" dir="0 0 -1"/>
    <body name="torso" pos="0 0 0.122">
      <freejoint name="root"/>
      <geom name="torso_geom" type="box" size="{BODY['length']/2000:.4f} {BODY['width']/2000:.4f} {BODY['height']/2000:.4f}"
            mass="{BODY['mass_kg']}" rgba="0.85 0.75 0.35 1"/>{''.join(parts)}
    </body>
  </worldbody>
  <actuator>
{chr(10).join(act)}
  </actuator>
</mujoco>
"""
    p = OUT / "quadruped_v2.xml"
    p.write_text(xml, encoding="utf-8")
    return p


def neutral():
    th, q = LP.ik(0.0, -H0)
    return -math.radians(th + 90), -math.radians(q)


def set_pose(model, data):
    q1, q2 = neutral()
    data.qpos[:] = model.qpos0
    data.qpos[0:3] = [0, 0, 0.122]
    data.qpos[3:7] = [1, 0, 0, 0]
    for n in LEGS:
        data.qpos[model.jnt_qposadr[model.joint("pitch_" + n).id]] = q1
        data.qpos[model.jnt_qposadr[model.joint("knee_" + n).id]] = q2
    mujoco.mj_forward(model, data)
    zmin = min(data.site("foot_" + n).xpos[2] for n in LEGS) - 0.006
    data.qpos[2] -= zmin - 0.0015
    mujoco.mj_forward(model, data)


def run(model, data, duration, gait=True, log_dt=0.02):
    q1n, q2n = neutral()
    rows = []
    stride = max(1, int(log_dt / model.opt.timestep))
    for i in range(int(duration / model.opt.timestep)):
        t = i * model.opt.timestep
        s = min(1.0, t / 0.8)
        ctrl = np.zeros(model.nu)
        for n in LEGS:
            if gait:
                x, z, _ = LP.foot_target(n, t)
                th, q = LP.ik(x, z)
                q1, q2 = -math.radians(th + 90), -math.radians(q)
            else:
                q1, q2 = q1n, q2n
            ctrl[model.actuator("p_" + n).id] = q1n + s * (q1 - q1n)
            ctrl[model.actuator("k_" + n).id] = q2n + s * (q2 - q2n)
        data.ctrl[:] = ctrl
        mujoco.mj_step(model, data)
        if i % stride == 0:
            qq = data.qpos[3:7]
            w, xx, yy, zz = qq
            roll = math.degrees(math.atan2(2 * (w * xx + yy * zz), 1 - 2 * (xx * xx + yy * yy)))
            pitch = math.degrees(math.asin(max(-1, min(1, 2 * (w * yy - zz * xx)))))
            th = -math.degrees(data.joint("pitch_FL").qpos[0]) - 90
            kn = -math.degrees(data.joint("knee_FL").qpos[0])
            sv = LP.servo(th, kn)
            rows.append([t, data.qpos[0], data.qpos[1], data.qpos[2], roll, pitch,
                         th + 90, kn, sv[0] if sv else np.nan])
    return np.array(rows)


def main():
    xml = build()
    model = mujoco.MjModel.from_xml_path(str(xml))
    data = mujoco.MjData(model)
    set_pose(model, data)
    th, q = LP.ik(0.0, -H0)
    print("=" * 66)
    print("V2 整机（8 舵机，推杆主动膝）")
    print("=" * 66)
    print(f"  中立位：大腿 {th:.1f}°，膝 {q:.1f}°，站立高约 {H0 + LEG['foot_r']:.0f} mm")
    f0 = data.site("foot_FL").xpos
    print(f"  足端 ({f0[0]*1000:.1f}, {f0[1]*1000:.1f}, {f0[2]*1000:.1f}) mm")

    log0 = run(model, data, 1.2, gait=False)
    print(f"  站立 1.2s：机身 {log0[-1,3]*1000:.1f} mm，膝 {abs(log0[-1,7]):.1f}°，"
          f"roll {log0[-1,4]:+.3f}°，pitch {log0[-1,5]:+.3f}°")

    d2 = mujoco.MjData(model)
    set_pose(model, d2)
    T = 6.0
    log = run(model, d2, T)
    k0 = int(len(log) * 0.4)
    seg = log[k0:]
    z = seg[:, 3]
    summary = dict(
        height_mean_mm=float(z.mean() * 1000), height_std_mm=float(z.std() * 1000),
        roll_rms_deg=float(np.sqrt(np.mean(seg[:, 4] ** 2))),
        pitch_rms_deg=float(np.sqrt(np.mean(seg[:, 5] ** 2))),
        speed_mm_s=float((seg[-1, 1] - seg[0, 1]) * 1000 / (seg[-1, 0] - seg[0, 0])),
        travel_total_mm=float((log[-1, 1] - log[0, 1]) * 1000),
        lateral_mm=float((seg[-1, 2] - seg[0, 2]) * 1000),
        servo_min_deg=float(np.nanmin(seg[:, 8])),
        servo_max_deg=float(np.nanmax(seg[:, 8])),
        fell=bool(z.min() < 0.06 or np.abs(seg[:, 4]).max() > 55))
    print(f"  四拍爬行 {GAIT['freq_hz']}Hz：机身 {summary['height_mean_mm']:.1f}±"
          f"{summary['height_std_mm']:.1f} mm，roll RMS {summary['roll_rms_deg']:.2f}°，"
          f"pitch RMS {summary['pitch_rms_deg']:.2f}°")
    print(f"  全程 {summary['travel_total_mm']:.1f} mm / {T:.0f}s，稳态 "
          f"{summary['speed_mm_s']:.1f} mm/s，横向 {summary['lateral_mm']:.1f} mm，"
          f"跌倒 {'是' if summary['fell'] else '否'}")
    print(f"  MG90S 曲柄角 {summary['servo_min_deg']:.1f}~{summary['servo_max_deg']:.1f}°"
          f"（行程 {summary['servo_max_deg']-summary['servo_min_deg']:.1f}°）")
    json.dump(summary, open(OUT / "summary_v2.json", "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)

    fig, ax = plt.subplots(3, 1, figsize=(8.4, 7.2), sharex=True)
    ax[0].plot(log[:, 0], log[:, 3] * 1000, color="#1f4e79")
    ax[0].set_ylabel("机身高度 / mm"); ax[0].grid(alpha=.3)
    ax[0].set_title(f"V2 推杆主动膝 · 四拍爬行（{GAIT['freq_hz']} Hz，抬腿 {GAIT['lift']:.0f} mm）")
    ax[1].plot(log[:, 0], log[:, 4], color="#c0392b", lw=1.1, label="roll")
    ax[1].plot(log[:, 0], log[:, 5], color="#2e7d32", lw=1.1, label="pitch")
    ax[1].legend(fontsize=8); ax[1].grid(alpha=.3); ax[1].set_ylabel("姿态 / °")
    ax[2].plot(log[:, 0], log[:, 1] * 1000, color="#8e44ad")
    ax[2].set_ylabel("前进 x / mm"); ax[2].set_xlabel("t / s"); ax[2].grid(alpha=.3)
    fig.tight_layout()
    fig.savefig(OUT / "fig21_步态.png", dpi=190)
    print("图：", OUT / "fig21_步态.png")


if __name__ == "__main__":
    main()
