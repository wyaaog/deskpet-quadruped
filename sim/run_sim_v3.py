# -*- coding: utf-8 -*-
"""V3（C 方案）整机：生成 MuJoCo MJCF + URDF，并跑四拍爬行仿真
================================================================
C 方案：髋俯仰 MG996R 直驱大腿；MG90S 在髋下方，经曲柄1+连杆驱动与 O2 同轴
的双头曲柄2；曲柄2 上端接推杆、膝摇杆∥曲柄2 -> 小腿绝对角 θ2 = β（与髋角解耦）。
仿真按等效 2 自由度（髋 + 膝）建模，膝位置伺服等价于推杆膝；报告 MG90S 转角 β。
输出：sim/v3/quadruped_v3.xml、quadruped_v3.urdf、summary_v3.json、fig31_步态.png
"""
import json, math, sys
from pathlib import Path
import numpy as np
import mujoco
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

BASE = Path(__file__).resolve().parent.parent
SIM = Path(__file__).resolve().parent
MECH = BASE / "硬件设计"
OUT = SIM / "v3"
OUT.mkdir(exist_ok=True)
sys.path.insert(0, str(MECH))
import leg_kin as LK  # noqa

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

CFG = json.load(open(MECH / "params_v4.json", encoding="utf-8"))
LEG, BODY, GAIT, KP = CFG["leg"], CFG["body"], CFG["gait"], CFG["knee_para"]
LEGS = ["FL", "FR", "RL", "RR"]
L1, L2 = LEG["L1_thigh"] / 1000.0, LEG["L2_shank"] / 1000.0
H0 = LEG["H0"]
DELTA = KP["delta_deg"]

# ---------------- MuJoCo MJCF ----------------
def build_mjcf():
    hipx, hipy = BODY["hip_x"] / 1000.0, BODY["hip_half_width"] / 1000.0
    J = CFG["joint"]
    pv = [-math.radians(J["pitch_min_deg"]), -math.radians(J["pitch_max_deg"])]
    kv = [-math.radians(J["knee_min_deg"]), -math.radians(J["knee_max_deg"])]
    p_lo, p_hi = min(pv), max(pv); k_lo, k_hi = min(kv), max(kv)
    parts = []
    for name, fx, side in [("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1)]:
        parts.append(f"""
      <body name="hip_{name}" pos="{fx*hipx:.4f} {side*hipy:.4f} 0.0">
        <geom type="box" size="0.026 0.018 0.020" mass="0.028" rgba="0.55 0.65 0.8 1"/>
        <body name="thigh_{name}" pos="0 0 0">
          <joint name="pitch_{name}" type="hinge" axis="0 1 0" range="{p_lo:.4f} {p_hi:.4f}"/>
          <geom type="capsule" fromto="0 0 0 0 0 {-L1:.4f}" size="0.008" mass="0.0091" rgba="0.15 0.35 0.55 1"/>
          <body name="shank_{name}" pos="0 0 {-L1:.4f}">
            <joint name="knee_{name}" type="hinge" axis="0 1 0" range="{k_lo:.4f} {k_hi:.4f}"/>
            <geom type="capsule" fromto="0 0 0 0 0 {-L2:.4f}" size="0.007" mass="0.0125" rgba="0.15 0.45 0.2 1"/>
            <geom name="footgeo_{name}" type="sphere" pos="0 0 {-L2:.4f}" size="0.006" mass="0.002"
                  contype="1" conaffinity="1" friction="0.9 0.02 0.001" rgba="0.1 0.1 0.1 1"/>
            <site name="foot_{name}" pos="0 0 {-L2:.4f}" size="0.002"/>
          </body>
        </body>
      </body>""")
    act = []
    for n in LEGS:
        act.append(f'    <position name="p_{n}" joint="pitch_{n}" kp="30" kv="1.5" ctrlrange="{p_lo:.4f} {p_hi:.4f}" forcerange="-1.2 1.2"/>')
        act.append(f'    <position name="k_{n}" joint="knee_{n}" kp="12" kv="0.8" ctrlrange="{k_lo:.4f} {k_hi:.4f}" forcerange="-0.35 0.35"/>')
    xml = f"""<mujoco model="quadruped_v3_para">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.002" iterations="60" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <default>
    <geom contype="0" conaffinity="0" condim="3" friction="0.9 0.02 0.001" rgba="0.6 0.6 0.6 1"/>
    <joint damping="0.03" armature="0.001" frictionloss="0.01"/>
  </default>
  <worldbody>
    <geom name="floor" type="plane" size="3 3 0.05" contype="1" conaffinity="1" rgba="0.92 0.92 0.9 1"/>
    <light pos="0 0 2" dir="0 0 -1"/>
    <body name="torso" pos="0 0 0.122">
      <freejoint name="root"/>
      <geom name="torso_geom" type="box" size="{BODY['length']/2000:.4f} {BODY['width']/2000:.4f} {BODY['height']/2000:.4f}" mass="{BODY['mass_kg']}" rgba="0.85 0.75 0.35 1"/>{''.join(parts)}
    </body>
  </worldbody>
  <actuator>
{chr(10).join(act)}
  </actuator>
</mujoco>
"""
    p = OUT / "quadruped_v3.xml"; p.write_text(xml, encoding="utf-8"); return p

# ---------------- URDF ----------------
def build_urdf():
    hipx, hipy = BODY["hip_x"] / 1000.0, BODY["hip_half_width"] / 1000.0
    J = CFG["joint"]
    p_lo, p_hi = math.radians(J["pitch_min_deg"]), math.radians(J["pitch_max_deg"])
    k_lo, k_hi = math.radians(J["knee_min_deg"]), math.radians(J["knee_max_deg"])
    L = []
    L.append(f"""  <link name="base_link">
    <inertial><mass value="{BODY['mass_kg']}"/><inertia ixx="0.0006" iyy="0.0009" izz="0.0012" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><box size="{BODY['length']/1000:.4f} {BODY['width']/1000:.4f} {BODY['height']/1000:.4f}"/></geometry></visual>
    <collision><geometry><box size="{BODY['length']/1000:.4f} {BODY['width']/1000:.4f} {BODY['height']/1000:.4f}"/></geometry></collision>
  </link>""")
    Jl = []
    for name, fx, side in [("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1)]:
        px, py = fx * hipx, side * hipy
        L.append(f"""  <link name="hip_{name}">
    <inertial><mass value="0.028"/><inertia ixx="1e-5" iyy="1e-5" izz="1e-5" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><box size="0.052 0.036 0.040"/></geometry></visual>
    <collision><geometry><box size="0.052 0.036 0.040"/></geometry></collision>
  </link>""")
        L.append(f"""  <link name="thigh_{name}">
    <inertial><mass value="0.0091"/><inertia ixx="3.2e-6" iyy="3.2e-6" izz="1e-7" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0 0 {-L1/2:.4f}"/><geometry><cylinder radius="0.008" length="{L1:.4f}"/></geometry></visual>
    <collision><origin xyz="0 0 {-L1/2:.4f}"/><geometry><cylinder radius="0.008" length="{L1:.4f}"/></geometry></collision>
  </link>""")
        L.append(f"""  <link name="shank_{name}">
    <inertial><mass value="0.0125"/><inertia ixx="4e-6" iyy="4e-6" izz="1e-7" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0 0 {-L2/2:.4f}"/><geometry><cylinder radius="0.007" length="{L2:.4f}"/></geometry></visual>
    <collision><origin xyz="0 0 {-L2/2:.4f}"/><geometry><cylinder radius="0.007" length="{L2:.4f}"/></geometry></collision>
  </link>""")
        L.append(f"""  <link name="foot_{name}">
    <inertial><mass value="0.002"/><inertia ixx="1e-7" iyy="1e-7" izz="1e-7" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><sphere radius="0.006"/></geometry></visual>
    <collision><geometry><sphere radius="0.006"/></geometry></collision>
  </link>""")
        Jl.append(f"""  <joint name="hipfix_{name}" type="fixed">
    <parent link="base_link"/><child link="hip_{name}"/><origin xyz="{px:.4f} {py:.4f} 0" rpy="0 0 0"/>
  </joint>""")
        Jl.append(f"""  <joint name="pitch_{name}" type="revolute">
    <parent link="hip_{name}"/><child link="thigh_{name}"/><origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="{p_lo:.4f}" upper="{p_hi:.4f}" effort="1.2" velocity="8"/>
  </joint>""")
        Jl.append(f"""  <joint name="knee_{name}" type="revolute">
    <parent link="thigh_{name}"/><child link="shank_{name}"/><origin xyz="0 0 {-L1:.4f}" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="{k_lo:.4f}" upper="{k_hi:.4f}" effort="0.35" velocity="8"/>
  </joint>""")
        Jl.append(f"""  <joint name="ankle_{name}" type="fixed">
    <parent link="shank_{name}"/><child link="foot_{name}"/><origin xyz="0 0 {-L2:.4f}" rpy="0 0 0"/>
  </joint>""")
    urdf = ('<?xml version="1.0"?>\n<robot name="quadruped_v3_para">\n'
            + "\n".join(L) + "\n" + "\n".join(Jl) + "\n</robot>\n")
    p = OUT / "quadruped_v3.urdf"; p.write_text(urdf, encoding="utf-8"); return p

# ---------------- 仿真 ----------------
def neutral():
    th, q = LK.ik(0.0, -H0)
    return -math.radians(th + 90), -math.radians(q)

def set_pose(model, data):
    q1, q2 = neutral()
    data.qpos[:] = model.qpos0
    data.qpos[0:3] = [0, 0, 0.122]; data.qpos[3:7] = [1, 0, 0, 0]
    for n in LEGS:
        data.qpos[model.jnt_qposadr[model.joint("pitch_" + n).id]] = q1
        data.qpos[model.jnt_qposadr[model.joint("knee_" + n).id]] = q2
    mujoco.mj_forward(model, data)
    zmin = min(data.site("foot_" + n).xpos[2] for n in LEGS) - 0.006
    data.qpos[2] -= zmin - 0.0015
    mujoco.mj_forward(model, data)

def run(model, data, duration, gait=True, log_dt=0.02):
    q1n, q2n = neutral(); rows = []
    stride = max(1, int(log_dt / model.opt.timestep))
    for i in range(int(duration / model.opt.timestep)):
        t = i * model.opt.timestep; s = min(1.0, t / 0.8)
        ctrl = np.zeros(model.nu)
        for n in LEGS:
            if gait:
                x, z, _ = LK.foot_target(n, t); th, q = LK.ik(x, z)
                q1, q2 = -math.radians(th + 90), -math.radians(q)
            else:
                q1, q2 = q1n, q2n
            ctrl[model.actuator("p_" + n).id] = q1n + s * (q1 - q1n)
            ctrl[model.actuator("k_" + n).id] = q2n + s * (q2 - q2n)
        data.ctrl[:] = ctrl
        mujoco.mj_step(model, data)
        if i % stride == 0:
            w, xx, yy, zz = data.qpos[3:7]
            roll = math.degrees(math.atan2(2*(w*xx+yy*zz), 1-2*(xx*xx+yy*yy)))
            pitch = math.degrees(math.asin(max(-1, min(1, 2*(w*yy-zz*xx)))))
            th = -math.degrees(data.joint("pitch_FL").qpos[0]) - 90
            kn = -math.degrees(data.joint("knee_FL").qpos[0])
            beta = th + kn - DELTA          # MG90S 曲柄2 角 = θ2-δ = θ1+q-δ
            rows.append([t, data.qpos[0], data.qpos[1], data.qpos[2], roll, pitch, th + 90, kn, beta])
    return np.array(rows)

def main():
    xml = build_mjcf(); urdf = build_urdf()
    print("=" * 68); print("V3（C 方案 · 同轴平行四边形解耦）")
    print("=" * 68)
    print(f"  MJCF: {xml}\n  URDF: {urdf}")
    model = mujoco.MjModel.from_xml_path(str(xml)); data = mujoco.MjData(model); set_pose(model, data)
    th, q = LK.ik(0.0, -H0)
    print(f"  中立位：大腿 {th:.1f}°，膝 {q:.1f}°，MG90S β={th+q-DELTA:.1f}°，站立高≈{H0+LEG['foot_r']:.0f}mm")
    log0 = run(model, data, 1.2, gait=False)
    print(f"  站立 1.2s：机身 {log0[-1,3]*1000:.1f}mm，膝 {abs(log0[-1,7]):.1f}°，roll {log0[-1,4]:+.3f}°，pitch {log0[-1,5]:+.3f}°")
    d2 = mujoco.MjData(model); set_pose(model, d2); T = 6.0; log = run(model, d2, T)
    seg = log[int(len(log)*0.4):]; z = seg[:,3]
    summ = dict(height_mean_mm=float(z.mean()*1000), height_std_mm=float(z.std()*1000),
                roll_rms_deg=float(np.sqrt(np.mean(seg[:,4]**2))), pitch_rms_deg=float(np.sqrt(np.mean(seg[:,5]**2))),
                speed_mm_s=float((seg[-1,1]-seg[0,1])*1000/(seg[-1,0]-seg[0,0])),
                travel_total_mm=float((log[-1,1]-log[0,1])*1000), lateral_mm=float((seg[-1,2]-seg[0,2])*1000),
                beta_min_deg=float(np.nanmin(seg[:,8])), beta_max_deg=float(np.nanmax(seg[:,8])),
                fell=bool(z.min() < 0.06 or np.abs(seg[:,4]).max() > 55))
    print(f"  四拍爬行 1.4Hz：机身 {summ['height_mean_mm']:.1f}±{summ['height_std_mm']:.1f}mm，roll {summ['roll_rms_deg']:.2f}°，pitch {summ['pitch_rms_deg']:.2f}°")
    print(f"  全程 {summ['travel_total_mm']:.1f}mm/{T:.0f}s，稳态 {summ['speed_mm_s']:.1f}mm/s，横向 {summ['lateral_mm']:.1f}mm，跌倒 {'是' if summ['fell'] else '否'}")
    print(f"  MG90S 曲柄2 β {summ['beta_min_deg']:.1f}~{summ['beta_max_deg']:.1f}°")
    json.dump(summ, open(OUT / "summary_v3.json", "w", encoding="utf-8"), ensure_ascii=False, indent=2)
    fig, ax = plt.subplots(3, 1, figsize=(8.4, 7.2), sharex=True)
    ax[0].plot(log[:,0], log[:,3]*1000, color="#1f4e79"); ax[0].set_ylabel("机身高度/mm"); ax[0].grid(alpha=.3)
    ax[0].set_title("V3 同轴平行四边形解耦 · 四拍爬行（1.4Hz，抬腿18mm）")
    ax[1].plot(log[:,0], log[:,4], color="#c0392b", lw=1.1, label="roll"); ax[1].plot(log[:,0], log[:,5], color="#2e7d32", lw=1.1, label="pitch")
    ax[1].legend(fontsize=8); ax[1].grid(alpha=.3); ax[1].set_ylabel("姿态/°")
    ax[2].plot(log[:,0], log[:,1]*1000, color="#8e44ad"); ax[2].set_ylabel("前进 x/mm"); ax[2].set_xlabel("t/s"); ax[2].grid(alpha=.3)
    fig.tight_layout(); fig.savefig(OUT / "fig31_步态.png", dpi=190); print("  图：", OUT / "fig31_步态.png")

if __name__ == "__main__":
    main()
