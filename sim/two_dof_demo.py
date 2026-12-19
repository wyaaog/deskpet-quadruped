# -*- coding: utf-8 -*-
"""对照组：把被动四连杆换成「髋 + 膝」两自由度直驱（V2 方案）
================================================================
目的：用同一套 MuJoCo 流程量化「加 4 个膝关节舵机」能带来多少改善。
  - 去掉连杆 D-C 与 equality 闭环，膝关节由 MG90S 位置伺服驱动；
  - 足端走标准“支撑相水平后移 + 摆动相抬腿回摆”闭环轨迹（逆运动学）；
  - 腿不再需要前腿 180° 翻转（足端就在髋正下方），支撑多边形更紧凑。
输出：sim/quadruped_2dof.xml、sim/data/summary_2dof.json、
      sim/figures/fig13_2dof步态.png
"""
import json
import math
from pathlib import Path

import numpy as np
import mujoco

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

BASE = Path(__file__).resolve().parent.parent
SIM = Path(__file__).resolve().parent
DATA = SIM / "data"
FIG = SIM / "figures"
DATA.mkdir(exist_ok=True)
FIG.mkdir(exist_ok=True)

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

LEGS = ["FL", "FR", "RL", "RR"]
L1 = L2 = 80.0
H0 = 138.0          # 中立位足端到 O2 的垂直距离
X0 = 24.0           # 支撑相前后行程
LIFT = 18.0
FREQ = 1.4
DUTY = 0.80
PHASE = {"FL": 0.0, "RR": 0.25, "FR": 0.5, "RL": 0.75}   # 四拍爬行，任意时刻 3 足支撑


def ik(x, z):
    """足端在腿平面内相对 O2 的坐标 -> (thigh_abs_deg, knee_rel_deg)"""
    d = math.hypot(x, z)
    d = min(d, L1 + L2 - 0.5)
    al = math.degrees(math.atan2(z, x))
    be = math.degrees(math.acos(max(-1, min(1, (d * d + L1 * L1 - L2 * L2) / (2 * d * L1)))))
    ga = math.degrees(math.acos(max(-1, min(1, (L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2)))))
    thigh = al + be
    knee = -(180.0 - ga)
    return thigh, knee


def foot_target(lg, t):
    ph = (t * FREQ + PHASE[lg]) % 1.0
    if ph < DUTY:
        u = ph / DUTY
        x = X0 - 2 * X0 * u
        z = -H0
    else:
        u = (ph - DUTY) / (1.0 - DUTY)
        w = 0.5 - 0.5 * math.cos(math.pi * u)
        x = -X0 + 2 * X0 * w
        z = -H0 + LIFT * math.sin(math.pi * u)
    return x, z


def build():
    body = BODY
    hipx, hipy = 52.0, 46.0
    parts = []
    for name, fx, side in [("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1)]:
        parts.append(f"""
      <body name="hip_{name}" pos="{fx*hipx/1000:.4f} {side*hipy/1000:.4f} 0.0">
        <joint name="abd_{name}" type="hinge" axis="1 0 0" range="-0.3142 0.3142"/>
        <geom type="box" size="0.020 0.014 0.025" mass="0.066" rgba="0.55 0.65 0.8 1"/>
        <body name="thigh_{name}" pos="0.020 {side*0.022:.4f} 0.0">
          <joint name="pitch_{name}" type="hinge" axis="0 1 0" range="-0.7854 0.7854"/>
          <geom type="capsule" fromto="0 0 0 0 0 -0.08" size="0.008" mass="0.0107"
                rgba="0.15 0.35 0.55 1"/>
          <body name="shank_{name}" pos="0 0 -0.08">
            <joint name="knee_{name}" type="hinge" axis="0 1 0" range="-0.1745 2.094"/>
            <geom type="capsule" fromto="0 0 0 0 0 -0.08" size="0.007" mass="0.0098"
                  rgba="0.15 0.45 0.2 1"/>
            <geom name="footgeo_{name}" type="sphere" pos="0 0 -0.08" size="0.006"
                  mass="0.002" contype="1" conaffinity="1" friction="0.9 0.02 0.001"
                  rgba="0.1 0.1 0.1 1"/>
            <site name="foot_{name}" pos="0 0 -0.08" size="0.002"/>
          </body>
        </body>
      </body>""")
    act = []
    for n in LEGS:
        act.append(f'    <position name="p_{n}" joint="pitch_{n}" kp="30" kv="1.5" '
                   f'ctrlrange="-0.7854 0.7854" forcerange="-1.2 1.2"/>')
        act.append(f'    <position name="k_{n}" joint="knee_{n}" kp="12" kv="0.8" '
                   f'ctrlrange="-0.1745 2.094" forcerange="-0.35 0.35"/>')
        act.append(f'    <position name="a_{n}" joint="abd_{n}" kp="4" kv="0.3" '
                   f'ctrlrange="-0.3142 0.3142" forcerange="-0.45 0.45"/>')
    xml = f"""<mujoco model="quadruped_2dof">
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
    <body name="torso" pos="0 0 0.148">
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
    p = SIM / "quadruped_2dof.xml"
    p.write_text(xml, encoding="utf-8")
    return p


BODY = {"length": 150.0, "width": 88.0, "height": 34.0, "mass_kg": 0.22}


def set_pose(model, data):
    q1, q2 = ik(0.0, -H0)
    data.qpos[:] = model.qpos0
    data.qpos[0:3] = [0, 0, 0.148]
    data.qpos[3:7] = [1, 0, 0, 0]
    for n in LEGS:
        data.qpos[model.jnt_qposadr[model.joint("pitch_" + n).id]] = -math.radians(q1 + 90)
        data.qpos[model.jnt_qposadr[model.joint("knee_" + n).id]] = -math.radians(q2)
        data.qpos[model.jnt_qposadr[model.joint("abd_" + n).id]] = 0.0
    mujoco.mj_forward(model, data)
    zmin = min(data.site("foot_" + n).xpos[2] for n in LEGS) - 0.006
    data.qpos[2] -= zmin - 0.0015
    mujoco.mj_forward(model, data)


def neutral_ctrl():
    th, kn = ik(0.0, -H0)
    return -math.radians(th + 90), -math.radians(kn)


def run(model, data, duration, gait=True, log_dt=0.02):
    rows = []
    q1n, q2n = neutral_ctrl()
    stride = max(1, int(log_dt / model.opt.timestep))
    for i in range(int(duration / model.opt.timestep)):
        t = i * model.opt.timestep
        s = min(1.0, t / 0.8)
        ctrl = np.zeros(model.nu)
        for n in LEGS:
            if gait:
                x, z = foot_target(n, t)
                th, kn = ik(x, z)
                q1, q2 = -math.radians(th + 90), -math.radians(kn)
            else:
                q1, q2 = q1n, q2n
            ctrl[model.actuator("p_" + n).id] = q1n + s * (q1 - q1n)
            ctrl[model.actuator("k_" + n).id] = q2n + s * (q2 - q2n)
        data.ctrl[:] = ctrl
        mujoco.mj_step(model, data)
        if i % stride == 0:
            q = data.qpos[3:7]
            w, xx, yy, zz = q
            roll = math.degrees(math.atan2(2 * (w * xx + yy * zz), 1 - 2 * (xx * xx + yy * yy)))
            pitch = math.degrees(math.asin(max(-1, min(1, 2 * (w * yy - zz * xx)))))
            rows.append([t, data.qpos[0], data.qpos[1], data.qpos[2], roll, pitch,
                         math.degrees(data.joint("knee_FL").qpos[0])])
    return np.array(rows)


def main():
    xml = build()
    model = mujoco.MjModel.from_xml_path(str(xml))
    data = mujoco.MjData(model)
    set_pose(model, data)
    th, kn = ik(0.0, -H0)
    print("=" * 66)
    print("2-DOF 直驱对照（髋 MG996R + 膝 MG90S）")
    print("=" * 66)
    print(f"  中立位 IK：大腿 {th:.2f}°，膝 {kn:.2f}°，足端 (0, -{H0:.0f})")
    f0 = data.site("foot_FL").xpos
    print(f"  模型足端：({f0[0]*1000:.1f}, {f0[1]*1000:.1f}, {f0[2]*1000:.1f}) mm，"
          f"相对 O2 的垂距 {(data.qpos[2]-f0[2])*1000:.1f} mm")

    log0 = run(model, data, 1.2, gait=False)
    print(f"  站立 1.2s：机身 {log0[-1,3]*1000:.1f} mm，膝 {abs(log0[-1,6]):.2f}°，"
          f"roll {log0[-1,4]:+.2f}°，pitch {log0[-1,5]:+.2f}°")

    d2 = mujoco.MjData(model)
    set_pose(model, d2)
    T = 6.0
    log = run(model, d2, T)
    k0 = int(len(log) * 0.4)
    seg = log[k0:]
    z = seg[:, 3]
    s = dict(height_mean_mm=float(z.mean() * 1000), height_std_mm=float(z.std() * 1000),
             roll_rms_deg=float(np.sqrt(np.mean(seg[:, 4] ** 2))),
             pitch_rms_deg=float(np.sqrt(np.mean(seg[:, 5] ** 2))),
             speed_mm_s=float((seg[-1, 1] - seg[0, 1]) * 1000 / (seg[-1, 0] - seg[0, 0])),
             travel_total_mm=float((log[-1, 1] - log[0, 1]) * 1000),
             lateral_mm=float((seg[-1, 2] - seg[0, 2]) * 1000),
             fell=bool(z.min() < 0.06 or np.abs(seg[:, 4]).max() > 55))
    print(f"  四拍爬行 {FREQ}Hz：机身 {s['height_mean_mm']:.1f}±{s['height_std_mm']:.1f} mm，"
          f"roll RMS {s['roll_rms_deg']:.2f}°，pitch RMS {s['pitch_rms_deg']:.2f}°")
    print(f"  全程 {s['travel_total_mm']:.1f} mm / {T:.0f}s，稳态 {s['speed_mm_s']:.1f} mm/s，"
          f"横向 {s['lateral_mm']:.1f} mm，跌倒 {'是' if s['fell'] else '否'}")
    json.dump(s, open(DATA / "summary_2dof.json", "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)

    fig, ax = plt.subplots(3, 1, figsize=(8.4, 7.0), sharex=True)
    ax[0].plot(log[:, 0], log[:, 3] * 1000, color="#1f4e79")
    ax[0].set_ylabel("机身高度 / mm"); ax[0].grid(alpha=.3)
    ax[0].set_title(f"2-DOF 直驱四拍爬行对照（{FREQ} Hz，抬腿 {LIFT:.0f} mm）")
    ax[1].plot(log[:, 0], log[:, 4], color="#c0392b", lw=1.1, label="roll")
    ax[1].plot(log[:, 0], log[:, 5], color="#2e7d32", lw=1.1, label="pitch")
    ax[1].legend(fontsize=8); ax[1].grid(alpha=.3); ax[1].set_ylabel("姿态 / °")
    ax[2].plot(log[:, 0], log[:, 1] * 1000, color="#8e44ad")
    ax[2].set_ylabel("前进 x / mm"); ax[2].set_xlabel("t / s"); ax[2].grid(alpha=.3)
    fig.tight_layout()
    fig.savefig(FIG / "fig13_2dof步态.png", dpi=190)
    print("图：", FIG / "fig13_2dof步态.png")


if __name__ == "__main__":
    main()
