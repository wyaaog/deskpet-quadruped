# -*- coding: utf-8 -*-
"""V3 真闭链 MuJoCo MJCF：用 equality connect 闭合两个平行四边形环
环1: Cs-P1-E-O2 (crank1 + coupler + crank2下臂 + 机架)
环2: O2-Q-K-A   (crank2上臂 + pushrod + 膝摇杆 + 大腿)
每腿 6 个转动副 + 2 个 connect 约束 -> 有效 2 自由度(髋/膝驱动)
所有 body quat=identity、pos 用中立位世界向量 -> qpos=0 即中立位。
输出: sim/v3/quadruped_v3_closed.xml
"""
import json, math
from pathlib import Path
import numpy as np
import mujoco

BASE = Path(__file__).resolve().parent.parent
SIM = Path(__file__).resolve().parent
OUT = SIM / "v3"; OUT.mkdir(exist_ok=True)
CFG = json.load(open(BASE / "硬件设计" / "params_v4.json", encoding="utf-8"))
LEG, KP, BODY = CFG["leg"], CFG["knee_para"], CFG["body"]
L1, L2, H0 = LEG["L1_thigh"], LEG["L2_shank"], LEG["H0"]
BETA = KP["beta0_deg"]; R1, R2 = KP["r1"], KP["r2"]; DELTA = KP["delta_deg"]
CS = KP["Cs_xy"]
TH1 = -57.5356; QN = -64.923  # = ik(0,-H0)
TH2 = TH1 + QN
def e(a): return (math.cos(math.radians(a)), math.sin(math.radians(a)))
Ax, Az = L1*e(TH1)[0], L1*e(TH1)[1]
Fx, Fz = Ax + L2*e(TH2)[0], Az + L2*e(TH2)[1]
Qx, Qz = R2*e(BETA)[0], R2*e(BETA)[1]
Ex, Ez = R1*e(BETA+180)[0], R1*e(BETA+180)[1]
Kx, Kz = Ax+Qx, Az+Qz
P1x, P1z = Ex+CS[0], Ez+CS[1]
Csx, Csz = CS
LEGS = [("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1)]

def leg(n, hx, hy):
    return f"""
      <body name="thigh_{n}" pos="{hx:.4f} {hy:.4f} 0">
        <joint name="pitch_{n}" type="hinge" axis="0 1 0" range="-1.66 0.14"/>
        <geom type="capsule" fromto="0 0 0 {Ax:.4f} 0 {Az:.4f}" size="0.008" mass="0.0091" rgba="0.15 0.35 0.55 1"/>
        <site name="sA_{n}" pos="{Ax:.4f} 0 {Az:.4f}"/>
        <body name="shank_{n}" pos="{Ax:.4f} 0 {Az:.4f}">
          <joint name="knee_{n}" type="hinge" axis="0 1 0" range="-2.0 -0.78"/>
          <geom type="capsule" fromto="0 0 0 {Fx-Ax:.4f} 0 {Fz-Az:.4f}" size="0.007" mass="0.0125" rgba="0.15 0.45 0.2 1"/>
          <geom name="foot_{n}" type="sphere" pos="{Fx-Ax:.4f} 0 {Fz-Az:.4f}" size="0.006" mass="0.002" contype="1" conaffinity="1" friction="0.9 0.02 0.001" rgba="0.1 0.1 0.1 1"/>
          <geom type="capsule" fromto="0 0 0 {Kx-Ax:.4f} 0 {Kz-Az:.4f}" size="0.005" mass="0.002" rgba="0.10 0.55 0.35 1"/>
          <site name="sF_{n}" pos="{Fx-Ax:.4f} 0 {Fz-Az:.4f}" size="0.002"/>
          <site name="sK_{n}" pos="{Kx-Ax:.4f} 0 {Kz-Az:.4f}" size="0.002"/>
          <body name="pushrod_{n}" pos="{Kx-Ax:.4f} 0 {Kz-Az:.4f}">
            <joint name="push_{n}" type="hinge" axis="0 1 0"/>
            <geom type="capsule" fromto="0 0 0 {Qx-Kx:.4f} 0 {Qz-Kz:.4f}" size="0.005" mass="0.0035" rgba="0.9 0.5 0.15 1"/>
            <site name="sQp_{n}" pos="{Qx-Kx:.4f} 0 {Qz-Kz:.4f}" size="0.002"/>
          </body>
        </body>
      </body>
      <body name="crank2_{n}" pos="{hx:.4f} {hy:.4f} 0">
        <joint name="cr2_{n}" type="hinge" axis="0 1 0"/>
        <geom type="capsule" fromto="{Ex:.4f} 0 {Ez:.4f} {Qx:.4f} 0 {Qz:.4f}" size="0.004" mass="0.0035" rgba="0.75 0.22 0.17 1"/>
        <site name="sQc_{n}" pos="{Qx:.4f} 0 {Qz:.4f}" size="0.002"/>
        <site name="sEc_{n}" pos="{Ex:.4f} 0 {Ez:.4f}" size="0.002"/>
        <body name="coupler_{n}" pos="{Ex:.4f} 0 {Ez:.4f}">
          <joint name="coup_{n}" type="hinge" axis="0 1 0"/>
          <geom type="capsule" fromto="0 0 0 {P1x-Ex:.4f} 0 {P1z-Ez:.4f}" size="0.003" mass="0.0016" rgba="0.55 0.27 0.6 1"/>
          <site name="sP1c_{n}" pos="{P1x-Ex:.4f} 0 {P1z-Ez:.4f}" size="0.002"/>
        </body>
      </body>
      <body name="crank1_{n}" pos="{hx+Csx:.4f} {hy:.4f} {Csz:.4f}">
        <joint name="cr1_{n}" type="hinge" axis="0 1 0"/>
        <geom type="capsule" fromto="0 0 0 {P1x-Csx:.4f} 0 {P1z-Csz:.4f}" size="0.004" mass="0.0015" rgba="0.49 0.24 0.6 1"/>
        <site name="sP1d_{n}" pos="{P1x-Csx:.4f} 0 {P1z-Csz:.4f}" size="0.002"/>
      </body>"""

def build():
    hipx, hipy = BODY["hip_x"]/1000.0, BODY["hip_half_width"]/1000.0
    bodies = "".join(leg(n, fx*hipx, s*hipy) for n, fx, s in LEGS)
    eq = []
    act = []
    for n, _, _ in LEGS:
        eq.append(f'<connect site1="sQp_{n}" site2="sQc_{n}" solref="0.02 1"/>')
        eq.append(f'<connect site1="sP1c_{n}" site2="sP1d_{n}" solref="0.02 1"/>')
        act.append(f'<position name="p_{n}" joint="pitch_{n}" kp="30" kv="1.5" ctrlrange="-1.66 0.14" forcerange="-1.2 1.2"/>')
        act.append(f'<position name="c_{n}" joint="cr1_{n}" kp="8" kv="0.6" ctrlrange="-1.2 1.2" forcerange="-0.35 0.35"/>')
    xml = f"""<mujoco model="quadruped_v3_closed">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.0005" iterations="120" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <default>
    <geom contype="0" conaffinity="0" condim="3" friction="0.9 0.02 0.001"/>
    <joint damping="0.08" armature="0.02" frictionloss="0.01"/>
  </default>
  <worldbody>
    <geom name="floor" type="plane" size="3 3 0.05" contype="1" conaffinity="1" rgba="0.92 0.92 0.9 1"/>
    <light pos="0 0 2" dir="0 0 -1"/>
    <body name="torso" pos="0 0 0.122">
      <freejoint name="root"/>
      <geom type="box" size="{BODY['length']/2000:.4f} {BODY['width']/2000:.4f} {BODY['height']/2000:.4f}" mass="{BODY['mass_kg']}" rgba="0.85 0.75 0.35 1"/>{bodies}
    </body>
  </worldbody>
  <actuator>
    {chr(10).join('    '+a for a in act)}
  </actuator>
  <equality>
    {chr(10).join('    '+x for x in eq)}
  </equality>
</mujoco>
"""
    p = OUT / "quadruped_v3_closed.xml"; p.write_text(xml, encoding="utf-8"); return p

def main():
    xml = build()
    m = mujoco.MjModel.from_xml_path(str(xml)); d = mujoco.MjData(m)
    print(f"MJCF: {xml}")
    print(f"  nq={m.nq} nv={m.nv} neq={m.neq} nu={m.nu}")
    mujoco.mj_forward(m, d)
    err = 0.0
    for n, _, _ in LEGS:
        for a, b in ((f"sQp_{n}", f"sQc_{n}"), (f"sP1c_{n}", f"sP1d_{n}")):
            err = max(err, float(np.linalg.norm(d.site(a).xpos - d.site(b).xpos)))
    print(f"  q0 connect 最大误差 {err*1000:.4f} mm （应≈0）")
    # 站立 2s
    for i in range(2000):
        d.ctrl[:] = 0; mujoco.mj_step(m, d)
    print(f"  站立 2s：机身 z={d.qpos[2]*1000:.1f}mm，四足最低 z="
          f"{min(d.site('sF_'+n).xpos[2] for n,_,_ in LEGS)*1000:.1f}mm")
    # 标定：无重力、给 ctrl，步进稳定后读相对角（闭链下必须用仿真而非 qpos 赋值）
    g0 = m.opt.gravity.copy(); m.opt.gravity[:] = 0
    def calib(pp, cc):
        dd = mujoco.MjData(m); dd.qpos[:] = m.qpos0; dd.qpos[2] = 0.122; dd.qpos[3:7] = [1, 0, 0, 0]
        mujoco.mj_forward(m, dd)
        for _ in range(2500):
            dd.ctrl[:] = 0
            dd.ctrl[m.actuator("p_FL").id] = pp; dd.ctrl[m.actuator("c_FL").id] = cc
            mujoco.mj_step(m, dd)
        hip = dd.body("thigh_FL").xpos; A = dd.site("sA_FL").xpos; F = dd.site("sF_FL").xpos
        t1 = math.degrees(math.atan2(A[2]-hip[2], A[0]-hip[0]))
        t2 = math.degrees(math.atan2(F[2]-A[2], F[0]-A[0]))
        return t1, t2
    print("  标定(仿真) (pitch_ctrl, cr1_ctrl) -> θ1, θ2:")
    for pp, cc in [(0,0),(0.10,0),(-0.10,0),(0,0.15),(0,-0.15),(0.15,0.15),(-0.15,-0.15)]:
        t1, t2 = calib(pp, cc)
        print(f"    ({pp:+.2f},{cc:+.2f}) -> θ1={t1:+.2f}° θ2={t2:+.2f}°")
    m.opt.gravity[:] = g0
    print(f"  基准 θ1={TH1:.2f}° θ2={TH2:.2f}°")

if __name__ == "__main__":
    main()
