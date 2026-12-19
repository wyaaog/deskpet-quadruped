# -*- coding: utf-8 -*-
"""MuJoCo MJCF 生成：四足 + 真实连杆闭环
=========================================
- 单腿保留真实的「大腿-小腿-连杆」三构件，连杆末端与髋座 D 点用
  equality/connect 约束闭合成四连杆（不是用多项式近似膝角）。
- 前腿整体绕竖直轴转 180°：因为本机构中立位足端在髋后 44mm，
  前腿翻转后前后足端对称跨在质心两侧，静态支撑多边形才合理。
- 所有尺寸来自 params.json；质量按 STL 体积 × PLA 密度 + 舵机实重。

输出：sim/quadruped.xml
"""
import json
import math
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parent.parent
SIM = Path(__file__).resolve().parent
PARAMS = BASE / "硬件设计" / "params.json"
sys_path = str(BASE / "硬件设计")
import sys
if sys_path not in sys.path:
    sys.path.insert(0, sys_path)
from leg_analysis import solve_leg  # noqa: E402


def leg_state(cfg):
    """中立位解析解（pitch=0）"""
    leg = cfg["leg"]
    res = solve_leg(leg, np.array([0.0]))
    return dict(A=res["A"][0], C=res["C"][0], F=res["foot"][0],
                knee=float(res["knee_rel"][0]), leg=leg)


def build(cfg):
    leg = cfg["leg"]
    sim = cfg["sim"]
    L1, L2 = leg["L1_thigh"] / 1000, leg["L2_shank"] / 1000
    rC = leg["rC"] / 1000
    bC = math.radians(leg["betaC_deg"])
    L3 = leg["L3_coupler"] / 1000
    Dx, Dy = leg["Dx"] / 1000, leg["Dy"] / 1000
    O2x = cfg["hip_bracket"]["O2_in_bracket_xy"][0] / 1000
    off = cfg["hip_bracket"]["pitch_axis_z"] / 1000        # 腿平面相对外展轴的外移
    st = leg_state(cfg)
    q2 = -st["knee"] * math.pi / 180.0

    C_loc = np.array([rC * math.sin(bC), 0.0, -rC * math.cos(bC)])
    C_hip = np.array([O2x + st["C"][0] / 1000.0, 0.0, st["C"][1] / 1000.0])
    D_hip = np.array([O2x + Dx, 0.0, Dy])

    # 四连杆初始角：Σq = atan2(ux, uz)，coupler 局部 +z 指向 D
    dvec = D_hip - C_hip
    sigma = math.atan2(dvec[0], dvec[2])
    q3 = sigma - 0.0 - q2

    body = sim["body"]
    hipx = sim["hip_offset_x"] / 1000
    hipy = sim["hip_half_width"] / 1000
    hips = [("FL", +1, +1), ("FR", +1, -1), ("RL", -1, +1), ("RR", -1, -1)]

    parts = []
    for name, fx, side in hips:
        yaw = ' quat="0 0 0 1"' if fx > 0 else ""
        hy = side * hipy
        yoff = (-1 if fx > 0 else 1) * side * off
        parts.append(f"""
      <body name="hip_{name}" pos="{fx*hipx:.4f} {hy:.4f} 0.0"{yaw}>
        <joint name="abd_{name}" type="hinge" axis="1 0 0" range="-0.3142 0.3142"/>
        <geom type="box" size="0.020 0.014 0.025" mass="0.066" rgba="0.55 0.65 0.8 1"/>
        <site name="D_{name}" pos="{O2x + Dx:.4f} {yoff:.4f} {Dy:.4f}" size="0.002"/>
        <body name="thigh_{name}" pos="{O2x:.4f} {yoff:.4f} 0.0">
          <joint name="pitch_{name}" type="hinge" axis="0 1 0" range="-0.5236 0.5236"/>
          <geom type="capsule" fromto="0 0 0 0 0 {-L1:.4f}" size="0.008" mass="0.0088"
                rgba="0.15 0.35 0.55 1"/>
          <body name="shank_{name}" pos="0 0 {-L1:.4f}">
            <joint name="knee_{name}" type="hinge" axis="0 1 0"/>
            <geom type="capsule" fromto="0 0 0 0 0 {-L2:.4f}" size="0.007" mass="0.0081"
                  rgba="0.15 0.45 0.2 1"/>
            <site name="foot_{name}" pos="0 0 {-L2:.4f}" size="0.002"/>
            <geom name="footgeo_{name}" type="sphere" pos="0 0 {-L2:.4f}" size="0.006"
                  mass="0.002" contype="1" conaffinity="1" friction="0.9 0.02 0.001"
                  rgba="0.1 0.1 0.1 1"/>
            <body name="coupler_{name}" pos="{C_loc[0]:.5f} 0 {C_loc[2]:.5f}">
              <joint name="coup_{name}" type="hinge" axis="0 1 0"/>
              <geom type="capsule" fromto="0 0 0 0 0 {L3:.4f}" size="0.0045" mass="0.0026"
                    rgba="0.7 0.7 0.7 1"/>
              <site name="cend_{name}" pos="0 0 {L3:.4f}" size="0.002"/>
            </body>
          </body>
        </body>
      </body>""")

    eq = "\n".join(
        f'    <connect name="loop_{n}" site1="cend_{n}" site2="D_{n}" '
        f'solref="0.004 1" solimp="0.95 0.99 0.001"/>'
        for n, _, _ in hips)
    act = []
    for n, _, _ in hips:
        act.append(f'    <position name="p_{n}" joint="pitch_{n}" kp="20" kv="1.0" '
                   f'ctrlrange="-0.5236 0.5236" forcerange="-1.0 1.0"/>')
        act.append(f'    <position name="a_{n}" joint="abd_{n}" kp="4" kv="0.3" '
                   f'ctrlrange="-0.3142 0.3142" forcerange="-0.45 0.45"/>')

    xml = f"""<mujoco model="quadruped_fourbar">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="{sim['timestep']}" iterations="{sim['solver_iterations']}"
          integrator="implicitfast" cone="elliptic" impratio="10"/>
  <default>
    <geom contype="0" conaffinity="0" condim="3" friction="0.9 0.02 0.001"
          rgba="0.6 0.6 0.6 1"/>
    <joint damping="0.03" armature="0.001" frictionloss="0.01"/>
  </default>
  <worldbody>
    <geom name="floor" type="plane" size="3 3 0.05" contype="1" conaffinity="1"
          rgba="0.92 0.92 0.9 1"/>
    <light pos="0 0 2" dir="0 0 -1"/>
    <body name="torso" pos="0 0 0.158">
      <freejoint name="root"/>
      <geom name="torso_geom" type="box" size="{body['length']/2000:.4f} {body['width']/2000:.4f} {body['height']/2000:.4f}"
            mass="{body['mass_kg']}" rgba="0.85 0.75 0.35 1"/>
      <site name="imu" pos="0 0 0" size="0.005"/>{''.join(parts)}
    </body>
  </worldbody>
  <equality>
{eq}
  </equality>
  <actuator>
{chr(10).join(act)}
  </actuator>
  <sensor>
    <framepos name="torso_pos" objtype="body" objname="torso"/>
    <framequat name="torso_quat" objtype="body" objname="torso"/>
    <jointpos name="knee_FL" joint="knee_FL"/>
  </sensor>
</mujoco>
"""
    out = SIM / "quadruped.xml"
    out.write_text(xml, encoding="utf-8")
    meta = dict(q1=0.0, q2=q2, q3=q3, C_loc=C_loc.tolist(), D_loc=D_hip.tolist(),
                knee_deg=st["knee"], foot_rel=st["F"].tolist())
    (SIM / "initial_pose.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    print("MJCF ->", out)
    print(f"  初始关节角 q1=0  q2={math.degrees(q2):.2f}°  q3={math.degrees(q3):.2f}°")
    print(f"  解析膝角 {st['knee']:.2f}°，足端(相对 O2) {np.round(st['F'],1).tolist()}")
    return out


if __name__ == "__main__":
    cfg = json.load(open(PARAMS, encoding="utf-8"))
    build(cfg)
