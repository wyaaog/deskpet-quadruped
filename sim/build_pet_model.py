# -*- coding: utf-8 -*-
"""桌宠整机 URDF + MJCF（V5 前后轴串联，4 腿 × 3 DOF + 尾 1）

坐标：机身原点在髋轴平面，x 前、y 左、z 上。
V5.2 腿链：机身 → 外展 MG90S（轴沿 x，位于 ±42/±42）→ 外展臂 → 俯仰 MG996R
（位于 ±93/±70）→ 大腿 → 小腿；膝 MG90S 经 2:1 四连杆驱动（有效堵转 ×2×0.9），
尾舵机 MG90S；2S 电池。外展臂矢量 (51, 28, 0) mm。
"""
import json
import math
import sys
from pathlib import Path

BASE = Path(__file__).resolve().parent.parent
SIM = Path(__file__).resolve().parent
MECH = BASE / "硬件设计"
sys.path.insert(0, str(MECH))
import leg_kin as LK  # noqa: E402

OUT = SIM / "pet"
MESH = MECH / "v3" / "meshes"
OUT.mkdir(exist_ok=True)

CFG = json.load(open(MECH / "params_v4.json", encoding="utf-8"))
RAW_LINKS = json.load(open(MECH / "data" / "leg_links.json", encoding="utf-8"))
LEG, BODY, GAIT, KP = CFG["leg"], CFG["body"], CFG["gait"], CFG["knee_para"]
TAIL, EL = CFG["tail"], CFG["electronics"]
DISP = CFG["display"]
HR = CFG["hip_roll"]

L1, L2, H0 = LEG["L1_thigh"] / 1000.0, LEG["L2_shank"] / 1000.0, LEG["H0"]
TH1 = math.radians(LK.TH1M)
QN = math.radians(LK.QNM)
A = (L1 * math.cos(TH1), 0.0, L1 * math.sin(TH1))
F = (0.0, 0.0, -H0 / 1000.0)
F_REL = (F[0] - A[0], 0.0, F[2] - A[2])

# ---------------- V5 整机几何 ----------------
HIP_X, HIP_Y = BODY["hip_x"] / 1000.0, BODY["hip_half_width"] / 1000.0
AB_X, AB_Y = HR["abduct_pos_mm"][0] / 1000.0, HR["abduct_pos_mm"][1] / 1000.0
P_DX, P_DY = HR["pitch_offset_mm"][0] / 1000.0, HR["pitch_offset_mm"][1] / 1000.0
BODY_MOUNT = BODY["mount_from_hip_mm"] / 1000.0
BODY_C = BODY_MOUNT + BODY["height"] / 2000.0

# ---------------- 质量 ----------------
ELECTRONICS_MASS = EL["mass_g"] / 1000.0
AUX_MASS = (CFG["layout"]["backplane"]["mass_g"]
            + sum(EL.get("aux_mass_g", {}).values())) / 1000.0
FASTENER_MASS = EL["fastener_g"] / 1000.0
LINKAGE_MASS = EL["linkage_per_leg_g"] / 1000.0
TAIL_MASS = TAIL["tail_mass_g"] / 1000.0
TAIL_SERVO_MASS = TAIL["tail_servo_g"] / 1000.0
TAIL_POD = json.load(open(MECH / "data" / "tail_unit.json", encoding="utf-8"))["tail_pod"]
BATTERY_MASS = CFG["layout"]["battery"]["mass_g"] / 1000.0
ABDUCT_MASS = (HR["mass_g"] + HR["bracket_mass_g"]) / 1000.0      # 外展舵机 + 外展臂
KNEE_SERVO = KP["servo"]
HIP_MASS = (15.2 + CFG["servo_body"]["MG996R"]["mass_g"]
            + CFG["servo_body"][KNEE_SERVO]["mass_g"]) / 1000.0      # 髋座 + 俯仰 + 膝
ROLL_RANGE = math.radians(HR["range_deg"])
ROLL_STALL = CFG["servo_body"][HR["servo"]]["torque_kgcm"] * 0.0980665
STALL_HIP = CFG["servo_body"]["MG996R"]["torque_kgcm"] * 0.0980665
KNEE_CURVE = KP.get("ratio_curve", [[0.0, KP.get("servo_to_knee_ratio", 1.0)]])
KNEE_RATIO = KP.get("servo_to_knee_ratio", 1.0)      # 名义均值 2:1
KNEE_RATIO_MIN = min(float(v) for _, v in KNEE_CURVE)  # 非线性下限，按最不利比值保守校核
KNEE_EFF = KP.get("link_efficiency", 1.0)            # 连杆/铰链效率
STALL_KNEE = (CFG["servo_body"][KNEE_SERVO]["torque_kgcm"] * 0.0980665
              * KNEE_RATIO_MIN * KNEE_EFF)           # 折算到膝关节的有效堵转（取非线性下限）
STALL_TAIL = CFG["servo_body"][TAIL["servo"]]["torque_kgcm"] * 0.0980665
STALL_MG90S = CFG["servo_body"][KNEE_SERVO]["torque_kgcm"] * 0.0980665
KNEE_SPEED_RAD_S = math.radians(60.0) / CFG["servo_body"][KNEE_SERVO]["speed_s_60deg"]  # 舵机空载角速度


def knee_ratio(q_knee):
    """膝关节 qpos（rad，相对中立位）→ 2:1 四连杆瞬时传动比（ratio_curve 分段线性）"""
    pts = [(float(x), float(y)) for x, y in KNEE_CURVE]
    if q_knee <= pts[0][0]:
        return pts[0][1]
    if q_knee >= pts[-1][0]:
        return pts[-1][1]
    for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
        if q_knee <= x1:
            return y0 + (y1 - y0) * (q_knee - x0) / (x1 - x0)
    return pts[-1][1]


def knee_stall_torque(q_knee):
    """全非线性 2:1 映射下膝关节瞬时堵转力矩（N·m）"""
    return STALL_MG90S * knee_ratio(q_knee) * KNEE_EFF


def knee_speed_limit(q_knee):
    """膝 2:1 速度折减：膝关节最大角速度（rad/s）= 舵机空载角速度 / 传动比"""
    return KNEE_SPEED_RAD_S / knee_ratio(q_knee)


def knee_torque_limit(q_knee, omega=0.0):
    """舵机力矩-转速折减后的膝关节可用力矩上限（N·m）"""
    stall = knee_stall_torque(q_knee)
    wmax = knee_speed_limit(q_knee)
    if wmax <= 0.0:
        return 0.0
    return stall * max(0.0, 1.0 - min(1.0, abs(omega) / wmax))


def apply_knee_model(model, data):
    """每步按膝角与膝角速度更新 4 路膝执行器力矩上限（全非线性映射 + 速度折减）"""
    for n in ("FL", "FR", "RL", "RR"):
        jid = model.joint("knee_" + n).id
        q = float(data.qpos[model.jnt_qposadr[jid]])
        w = float(data.qvel[model.jnt_dofadr[jid]])
        lim = knee_torque_limit(q, w)
        aid = model.actuator("k_" + n).id
        model.actuator_forcerange[aid][0] = -lim
        model.actuator_forcerange[aid][1] = lim

TORSO_MASS = (BODY["mass_kg"] + ELECTRONICS_MASS + AUX_MASS + FASTENER_MASS
              + TAIL_POD["mass_g"] / 1000.0 + TAIL_SERVO_MASS + BATTERY_MASS)
TORSO_COM_X = -0.0018
TORSO_COM_Z = 0.0271


def box_diag(m, sx, sy, sz):
    return [m * (sy * sy + sz * sz) / 12.0,
            m * (sx * sx + sz * sz) / 12.0,
            m * (sx * sx + sy * sy) / 12.0]


def scaled_link(name, mass):
    d = dict(RAW_LINKS[name])
    k = mass / d["mass"]
    d["mass"] = mass
    d["inertia_mj"] = [[v * k for v in row] for row in d["inertia_mj"]]
    return d


def composite(parts):
    """按分件质量与质心（前左腿局部坐标，m）合成总质量、质心与相对质心的惯量张量。
    parts: [(mass, (x, y, z), (sx, sy, sz) 或 None)]"""
    m = sum(p[0] for p in parts)
    c = [sum(p[0] * p[1][i] for p in parts) / m for i in range(3)]
    I = [[0.0] * 3 for _ in range(3)]
    for pm, pp, dims in parts:
        dx, dy, dz = (pp[i] - c[i] for i in range(3))
        d2 = dx * dx + dy * dy + dz * dz
        bi = box_diag(pm, *dims) if dims else [0.0, 0.0, 0.0]
        I[0][0] += bi[0] + pm * (d2 - dx * dx)
        I[1][1] += bi[1] + pm * (d2 - dy * dy)
        I[2][2] += bi[2] + pm * (d2 - dz * dz)
        I[0][1] -= pm * dx * dy
        I[0][2] -= pm * dx * dz
        I[1][2] -= pm * dy * dz
    I[1][0], I[2][0], I[2][1] = I[0][1], I[0][2], I[1][2]
    return m, c, I


# 外展组件（前左腿，原点=外展轴 ±42/±42/-11.4）：外展 MG90S + 外展臂（质心 x+22.3）
ABDUCT_PARTS = [
    (CFG["servo_body"][HR["servo"]]["mass_g"] / 1000.0, (0.0, 0.0, 0.0), (0.0285, 0.0122, 0.0228)),
    (HR["bracket_mass_g"] / 1000.0, (0.0223, 0.0, 0.0), (0.0165, 0.038, 0.022)),
]
# 俯仰组件（前左腿，原点=俯仰轴 ±93/±70/-11.4）：髋座背板 + MG996R + 膝 MG90S
# 与 make_web_viewer.py / layout_check.py 一致：MG996R 在 y=±45.4、膝舵机在 (±109, ±43.2, -29.4)
HIP_PARTS = [
    (0.0152, (0.0040, -0.0425, -0.0220), (0.0513, 0.009, 0.056)),          # 髋座背板
    (CFG["servo_body"]["MG996R"]["mass_g"] / 1000.0,
     (0.0, -0.0246, 0.0), (0.0407, 0.0365, 0.0197)),                        # 俯仰 MG996R
    (CFG["servo_body"][KNEE_SERVO]["mass_g"] / 1000.0,
     (0.0160, -0.0268, -0.0180), (0.0228, 0.0224, 0.0122)),                 # 膝 MG90S
]
AB_M, AB_COM, AB_I = composite(ABDUCT_PARTS)
HP_M, HP_COM, HP_I = composite(HIP_PARTS)

# V5 连杆质量：大腿 8.5 g、小腿 10.0 g；外展/俯仰按实际舵机与背板分件合成
LINKS = {
    "thigh": scaled_link("thigh", 0.0085),
    "shank": scaled_link("shank", 0.0100),
    "abduct": {"mass": AB_M, "com_mj": AB_COM, "inertia_mj": AB_I},
    "hip": {"mass": HP_M, "com_mj": HP_COM, "inertia_mj": HP_I},
}

P_BASE = math.degrees(TH1) + 90.0
P_LO = -CFG["joint"]["pitch_max_deg"]
P_HI = -CFG["joint"]["pitch_min_deg"]
K_LO = -CFG["joint"]["knee_max_deg"]
K_HI = -CFG["joint"]["knee_min_deg"]
P_RANGE = (math.radians(-(P_HI - P_BASE)), math.radians(-(P_LO - P_BASE)))
K_RANGE = (math.radians(-(K_HI - math.degrees(QN))), math.radians(-(K_LO - math.degrees(QN))))
P_RANGE = (min(P_RANGE), max(P_RANGE))
K_RANGE = (min(K_RANGE), max(K_RANGE))

LEGS = [("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1)]
TAIL_LEN = TAIL["length_mm"] / 1000.0
TAIL_SWEEP = math.radians(TAIL["sweep_deg"])
TAIL_RISE = math.radians(TAIL["plane_tilt_deg"])
TAIL_TIP = (-TAIL_LEN * math.cos(TAIL_RISE), 0.0, TAIL_LEN * math.sin(TAIL_RISE))


def tail_mount():
    return (TAIL["mount_x_mm"] / 1000.0, 0.0, TAIL["axis_height_mm"] / 1000.0)


def inertial_xml(name, mirror=False, off=(0.0, 0.0, 0.0), add_mass=0.0, mirror_x=False):
    d = LINKS[name]
    mass = d["mass"] + add_mass
    k = mass / d["mass"]
    I = [[v * k for v in row] for row in d["inertia_mj"]]
    cx, cy, cz = (d["com_mj"][0] - off[0], d["com_mj"][1] - off[1], d["com_mj"][2] - off[2])
    sx = -1.0 if mirror_x else 1.0
    sy = -1.0 if mirror else 1.0
    return (f'<inertial pos="{sx * cx:.6f} {sy * cy:.6f} {cz:.6f}" '
            f'mass="{mass:.6f}" fullinertia="{I[0][0]:.3e} {I[1][1]:.3e} {I[2][2]:.3e} '
            f'{sx * sy * I[0][1]:.3e} {sx * I[0][2]:.3e} {sy * I[1][2]:.3e}"/>')


def build_mjcf():
    legs, acts = [], []
    for n, fx, side in LEGS:
        tag = "L" if side > 0 else "R"
        legs.append(f"""
      <body name="abduct_{n}" pos="{fx * AB_X:.4f} {side * AB_Y:.4f} 0">
        <joint name="roll_{n}" type="hinge" axis="1 0 0" range="{-ROLL_RANGE:.4f} {ROLL_RANGE:.4f}"/>
        {inertial_xml("abduct", side < 0, mirror_x=fx < 0)}
        <geom name="servo_abduct_{n}" type="box" size="0.01425 0.0061 0.0114"
              mass="0" contype="0" conaffinity="0" rgba="0.20 0.29 0.37 1"/>
        <geom name="arm_abduct_{n}" type="box" size="0.00825 0.019 0.011" pos="{fx * 0.02245:.4f} 0 0"
              mass="0" contype="0" conaffinity="0" rgba="0.31 0.53 0.66 1"/>
        <body name="hip_bracket_{n}" pos="{fx * P_DX:.4f} {side * P_DY:.4f} 0">
          {inertial_xml("hip", side < 0)}
          <geom name="hip_carrier_{n}" type="box" size="0.02565 0.0045 0.028"
                pos="0.00535 {-side * 0.0425:.4f} -0.0186"
                mass="0" contype="0" conaffinity="0" rgba="0.62 0.75 0.85 1"/>
          <geom name="servo_pitch_{n}" type="box" size="0.02035 0.01825 0.00985"
                pos="0 {-side * 0.0246:.4f} 0"
                mass="0" contype="0" conaffinity="0" rgba="0.20 0.29 0.37 1"/>
          <geom name="servo_knee_{n}" type="box" size="0.0114 0.0112 0.0061"
                pos="0.0160 {-side * 0.0268:.4f} -0.018"
                mass="0" contype="0" conaffinity="0" rgba="0.20 0.29 0.37 1"/>
        </body>
        <body name="hip_{n}" pos="{fx * P_DX:.4f} {side * P_DY:.4f} 0">
          <joint name="pitch_{n}" type="hinge" axis="0 1 0" range="{P_RANGE[0]:.4f} {P_RANGE[1]:.4f}"/>
          {inertial_xml("thigh", side < 0)}
          <geom type="mesh" mesh="thigh_{tag}" mass="0" contype="0" conaffinity="0" rgba="0.12 0.30 0.47 1"/>
          <geom type="capsule" fromto="0 0 0 {A[0]:.5f} 0 {A[2]:.5f}" size="0.009" mass="0"
                contype="4" conaffinity="5" rgba="0.12 0.30 0.47 0.25"/>
          <body name="shank_{n}" pos="{A[0]:.5f} 0 {A[2]:.5f}">
            {inertial_xml("shank", side < 0, A, LINKAGE_MASS)}
            <joint name="knee_{n}" type="hinge" axis="0 1 0" range="{K_RANGE[0]:.4f} {K_RANGE[1]:.4f}"/>
            <geom type="mesh" mesh="shank_{tag}" mass="0" contype="0" conaffinity="0"
                  pos="{-A[0]:.5f} 0 {-A[2]:.5f}" rgba="0.18 0.49 0.20 1"/>
            <geom type="capsule" fromto="0 0 0 {F_REL[0]:.5f} 0 {F_REL[2]:.5f}" size="0.008" mass="0"
                  contype="4" conaffinity="5" rgba="0.18 0.49 0.20 0.25"/>
            <geom name="foot_{n}" type="sphere" pos="{F_REL[0]:.5f} 0 {F_REL[2]:.5f}" size="0.006" mass="0"
                  contype="4" conaffinity="5" friction="0.9 0.02 0.001" rgba="0.1 0.1 0.1 1"/>
            <site name="footsite_{n}" pos="{F_REL[0]:.5f} 0 {F_REL[2]:.5f}" size="0.002"/>
          </body>
        </body>
      </body>""")
        acts.append(f'    <position name="r_{n}" joint="roll_{n}" kp="8" kv="0.2" '
                    f'ctrlrange="{-ROLL_RANGE:.4f} {ROLL_RANGE:.4f}" forcerange="{-ROLL_STALL:.4f} {ROLL_STALL:.4f}"/>')
        acts.append(f'    <position name="p_{n}" joint="pitch_{n}" kp="30" kv="1.5" '
                    f'ctrlrange="{P_RANGE[0]:.4f} {P_RANGE[1]:.4f}" forcerange="{-STALL_HIP:.4f} {STALL_HIP:.4f}"/>')
        acts.append(f'    <position name="k_{n}" joint="knee_{n}" kp="12" kv="0.8" '
                    f'ctrlrange="{K_RANGE[0]:.4f} {K_RANGE[1]:.4f}" forcerange="{-STALL_KNEE:.4f} {STALL_KNEE:.4f}"/>')
    tm = tail_mount()
    tail = f"""
      <body name="tail" pos="{tm[0]:.4f} 0 {tm[2]:.3f}">
        <inertial pos="{TAIL_TIP[0] / 2:.4f} 0 {TAIL_TIP[2] / 2:.4f}" mass="{TAIL_MASS:.4f}"
                  diaginertia="{6.0e-7 * TAIL_MASS / 0.012:.3e} {4.9e-6 * TAIL_MASS / 0.012:.3e} {4.9e-6 * TAIL_MASS / 0.012:.3e}"/>
        <joint name="tail_yaw" type="hinge" axis="0 0 1" range="{-TAIL_SWEEP:.4f} {TAIL_SWEEP:.4f}"/>
        <geom type="capsule" fromto="0 0 0 {TAIL_TIP[0]:.4f} 0 {TAIL_TIP[2]:.4f}" size="0.006" mass="0"
              contype="0" conaffinity="0" rgba="0.85 0.35 0.25 1"/>
      </body>"""
    acts.append(f'    <position name="tail" joint="tail_yaw" kp="3" kv="0.3" '
                f'ctrlrange="{-TAIL_SWEEP:.4f} {TAIL_SWEEP:.4f}" forcerange="{-STALL_TAIL:.4f} {STALL_TAIL:.4f}"/>')

    xml = f"""<mujoco model="pet_v5">
  <compiler angle="radian" autolimits="true" meshdir="../../硬件设计"/>
  <option timestep="0.002" iterations="60" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <default>
    <geom contype="0" conaffinity="0" condim="3" friction="0.9 0.02 0.001" rgba="0.6 0.6 0.6 1"/>
    <joint damping="0.03" armature="0.001" frictionloss="0.01"/>
  </default>
  <asset>{''.join(f'<mesh name="{n}_{t}" file="v3/meshes/{n}_{t}.stl" scale="0.001 0.001 0.001"/>' for n in ("thigh", "shank") for t in ("L", "R"))}
  </asset>
  <worldbody>
    <geom name="floor" type="plane" size="3 3 0.05" contype="1" conaffinity="7" rgba="0.92 0.92 0.9 1"/>
    <light pos="0 0 2" dir="0 0 -1"/>
    <body name="torso" pos="0 0 {H0 / 1000.0 + 0.006:.4f}">
      <freejoint name="root"/>
      <inertial pos="{TORSO_COM_X:.4f} 0 {TORSO_COM_Z:.4f}" mass="{TORSO_MASS:.4f}"
                diaginertia="{TORSO_MASS * (BODY['width'] ** 2 + BODY['height'] ** 2) / 12e6:.3e} {TORSO_MASS * (BODY['length'] ** 2 + BODY['height'] ** 2) / 12e6:.3e} {TORSO_MASS * (BODY['length'] ** 2 + BODY['width'] ** 2) / 12e6:.3e}"/>
      <geom name="torso_geom" type="box" size="{BODY['length'] / 2000:.4f} {BODY['width'] / 2000:.4f} {BODY['height'] / 2000:.4f}"
            pos="0 0 {BODY_C:.4f}" mass="0" contype="2" conaffinity="1" rgba="0 0 0 0"/>
      <geom name="torso_vis" type="box" size="{BODY['length'] / 2000:.4f} {BODY['width'] / 2000:.4f} {BODY['height'] / 2000:.4f}"
            pos="0 0 {BODY_C:.4f}" mass="0" contype="0" conaffinity="0" rgba="0.85 0.75 0.35 1"/>
      <geom name="screen" type="box" size="{DISP['module_mm'][2] / 2000:.4f} {DISP['module_mm'][0] / 2000:.4f} {DISP['module_mm'][1] / 2000:.4f}"
            pos="{DISP['pos_mm'][0] / 1000:.4f} 0 {DISP['pos_mm'][2] / 1000:.4f}" mass="0"
            contype="0" conaffinity="0" rgba="0.05 0.06 0.08 1"/>
      <geom name="servo_tail" type="box" size="0.0114 0.0061 0.01425" pos="-0.084 0 0.0034"
            mass="0" contype="0" conaffinity="0" rgba="0.20 0.29 0.37 1"/>{''.join(legs)}{tail}
    </body>
  </worldbody>
  <actuator>
{chr(10).join(acts)}
  </actuator>
</mujoco>
"""
    p = OUT / "pet_v5.xml"
    p.write_text(xml, encoding="utf-8")
    return p


def inertial_urdf(name, mirror=False, off=(0.0, 0.0, 0.0), add_mass=0.0, mirror_x=False):
    d = LINKS[name]
    mass = d["mass"] + add_mass
    k = mass / d["mass"]
    I = [[v * k for v in row] for row in d["inertia_mj"]]
    cx, cy, cz = (d["com_mj"][0] - off[0], d["com_mj"][1] - off[1], d["com_mj"][2] - off[2])
    sx = -1.0 if mirror_x else 1.0
    sy = -1.0 if mirror else 1.0
    return (f'<inertial><origin xyz="{sx * cx:.5f} {sy * cy:.5f} {cz:.5f}"/>'
            f'<mass value="{mass:.5f}"/>'
            f'<inertia ixx="{I[0][0]:.3e}" iyy="{I[1][1]:.3e}" izz="{I[2][2]:.3e}" '
            f'ixy="{sx * sy * I[0][1]:.3e}" ixz="{sx * I[0][2]:.3e}" iyz="{sy * I[1][2]:.3e}"/></inertial>')


def build_urdf():
    L = []
    L.append(f"""  <link name="base_link">
    <inertial><origin xyz="{TORSO_COM_X:.4f} 0 {TORSO_COM_Z:.4f}"/><mass value="{TORSO_MASS:.4f}"/>
      <inertia ixx="{TORSO_MASS * (BODY['width'] ** 2 + BODY['height'] ** 2) / 12e6:.3e}"
               iyy="{TORSO_MASS * (BODY['length'] ** 2 + BODY['height'] ** 2) / 12e6:.3e}"
               izz="{TORSO_MASS * (BODY['length'] ** 2 + BODY['width'] ** 2) / 12e6:.3e}"
               ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0 0 {BODY_C:.4f}"/><geometry><box size="{BODY['length'] / 1000:.4f} {BODY['width'] / 1000:.4f} {BODY['height'] / 1000:.4f}"/></geometry></visual>
    <visual><origin xyz="-0.084 0 0.0034"/><geometry><box size="0.0228 0.0122 0.0285"/></geometry></visual>
    <collision><origin xyz="0 0 {BODY_C:.4f}"/><geometry><box size="{BODY['length'] / 1000:.4f} {BODY['width'] / 1000:.4f} {BODY['height'] / 1000:.4f}"/></geometry></collision>
  </link>""")
    J = []
    for n, fx, side in LEGS:
        tag = "L" if side > 0 else "R"
        rel = f"../../硬件设计/v3/meshes/{tag}"
        L.append(f"""  <link name="abduct_{n}">
    {inertial_urdf("abduct", side < 0, mirror_x=fx < 0)}
    <visual><geometry><box size="0.0285 0.0122 0.0228"/></geometry></visual>
    <visual><origin xyz="{fx * 0.02245:.4f} 0 0"/><geometry><box size="0.0165 0.038 0.022"/></geometry></visual>
  </link>""")
        L.append(f"""  <link name="hip_bracket_{n}">
    {inertial_urdf("hip", side < 0)}
    <visual><origin xyz="0.00535 {-side * 0.0425:.4f} -0.0186"/><geometry><box size="0.0513 0.009 0.056"/></geometry></visual>
    <visual><origin xyz="0 {-side * 0.0246:.4f} 0"/><geometry><box size="0.0407 0.0365 0.0197"/></geometry></visual>
    <visual><origin xyz="0.0160 {-side * 0.0268:.4f} -0.018"/><geometry><box size="0.0228 0.0224 0.0122"/></geometry></visual>
  </link>""")
        L.append(f"""  <link name="thigh_{n}">
    {inertial_urdf("thigh", side < 0)}
    <visual><geometry><mesh filename="{rel}/thigh_{tag}.stl" scale="0.001 0.001 0.001"/></geometry></visual>
    <collision><geometry><cylinder radius="0.009" length="{L1:.4f}"/></geometry></collision>
  </link>""")
        L.append(f"""  <link name="shank_{n}">
    {inertial_urdf("shank", side < 0, A, LINKAGE_MASS)}
    <visual><origin xyz="{-A[0]:.5f} 0 {-A[2]:.5f}"/><geometry><mesh filename="{rel}/shank_{tag}.stl" scale="0.001 0.001 0.001"/></geometry></visual>
    <collision><origin xyz="{-A[0]:.5f} 0 {-A[2]:.5f}"/><geometry><cylinder radius="0.008" length="{L2:.4f}"/></geometry></collision>
  </link>""")
        J.append(f"""  <joint name="roll_{n}" type="revolute">
    <parent link="base_link"/><child link="abduct_{n}"/><origin xyz="{fx * AB_X:.4f} {side * AB_Y:.4f} 0"/><axis xyz="1 0 0"/>
    <limit lower="{-ROLL_RANGE:.4f}" upper="{ROLL_RANGE:.4f}" effort="{ROLL_STALL:.4f}" velocity="6"/>
  </joint>""")
        J.append(f"""  <joint name="hip_bracket_{n}" type="fixed">
    <parent link="abduct_{n}"/><child link="hip_bracket_{n}"/><origin xyz="{fx * P_DX:.4f} {side * P_DY:.4f} 0"/>
  </joint>""")
        J.append(f"""  <joint name="pitch_{n}" type="revolute">
    <parent link="abduct_{n}"/><child link="thigh_{n}"/><origin xyz="{fx * P_DX:.4f} {side * P_DY:.4f} 0"/><axis xyz="0 1 0"/>
    <limit lower="{P_RANGE[0]:.4f}" upper="{P_RANGE[1]:.4f}" effort="{STALL_HIP:.4f}" velocity="8"/>
  </joint>""")
        J.append(f"""  <joint name="knee_{n}" type="revolute">
    <parent link="thigh_{n}"/><child link="shank_{n}"/><origin xyz="{A[0]:.5f} 0 {A[2]:.5f}"/><axis xyz="0 1 0"/>
    <limit lower="{K_RANGE[0]:.4f}" upper="{K_RANGE[1]:.4f}" effort="{STALL_KNEE:.4f}" velocity="8"/>
  </joint>""")
    tm = tail_mount()
    L.append(f"""  <link name="tail">
    <inertial><origin xyz="{-TAIL_LEN / 2:.4f} 0 0"/><mass value="{TAIL_MASS:.4f}"/>
      <inertia ixx="6.0e-7" iyy="4.9e-6" izz="4.9e-6" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><capsule radius="0.006" length="{TAIL_LEN:.4f}"/></geometry></visual>
  </link>""")
    J.append(f"""  <joint name="tail_yaw" type="revolute">
    <parent link="base_link"/><child link="tail"/><origin xyz="{tm[0]:.4f} 0 {tm[2]:.3f}"/><axis xyz="0 0 1"/>
    <limit lower="{-TAIL_SWEEP:.4f}" upper="{TAIL_SWEEP:.4f}" effort="{STALL_TAIL:.4f}" velocity="6"/>
  </joint>""")
    urdf = '<?xml version="1.0"?>\n<robot name="pet_v5">\n' + "\n".join(L) + "\n" + "\n".join(J) + "\n</robot>\n"
    p = OUT / "pet_v5.urdf"
    p.write_text(urdf, encoding="utf-8")
    return p


def main():
    print("=" * 68)
    print("桌宠整机模型 V5（4 腿 × 3 DOF + 尾 1）")
    print("=" * 68)
    print(f"  L1={L1*1000:.0f} L2={L2*1000:.0f} 髋轴 A=({A[0]*1000:.1f}, {A[2]*1000:.1f}) mm")
    print(f"  外展轴 (±{AB_X*1000:.0f}, ±{AB_Y*1000:.0f})  俯仰轴 (±{HIP_X*1000:.0f}, ±{HIP_Y*1000:.0f})")
    total = (TORSO_MASS + 4 * (ABDUCT_MASS + HIP_MASS + LINKS['thigh']['mass'] + LINKS['shank']['mass'] + LINKAGE_MASS) + TAIL_MASS) * 1000
    print(f"  机身：{BODY['length']:.0f}×{BODY['width']:.0f}×{BODY['height']:.0f} mm，"
          f"安装面高 {BODY_MOUNT*1000:.0f} mm，整机质量约 {total:.0f} g")
    print(f"  电子：模块/屏/6V降压 {ELECTRONICS_MASS*1000:.0f} g + 背板/语音/喇叭/线束/充电/开关/5V降压 {AUX_MASS*1000:.0f} g")
    print("  MJCF:", build_mjcf())
    print("  URDF:", build_urdf())


if __name__ == "__main__":
    main()
