# -*- coding: utf-8 -*-
"""桌宠整机 URDF + MJCF（V5 前后轴串联，4 腿 × 3 DOF + 尾 1）

坐标：机身原点在髋轴平面，x 前、y 左、z 上。
V5 腿链：机身 → 外展 MG90S（轴沿 x，位于 ±42/±42）→ 外展臂 → 俯仰 MG996R
（位于 ±93/±70）→ 大腿 → 小腿。外展臂矢量 (51, 28, 0) mm。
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
FASTENER_MASS = EL["fastener_g"] / 1000.0
LINKAGE_MASS = EL["linkage_per_leg_g"] / 1000.0
TAIL_MASS = TAIL["tail_mass_g"] / 1000.0
TAIL_SERVO_MASS = TAIL["tail_servo_g"] / 1000.0
TAIL_POD = json.load(open(MECH / "data" / "tail_unit.json", encoding="utf-8"))["tail_pod"]
BATTERY_MASS = CFG["layout"]["battery"]["mass_g"] / 1000.0
ABDUCT_MASS = (HR["mass_g"] + HR["bracket_mass_g"]) / 1000.0      # 外展舵机 + 外展臂
HIP_MASS = (15.2 + CFG["servo_body"]["MG996R"]["mass_g"]
            + CFG["servo_body"]["MG90S"]["mass_g"]) / 1000.0      # 髋座 + 俯仰 + 膝
ROLL_RANGE = math.radians(HR["range_deg"])
ROLL_STALL = HR["torque_kgcm"] * 0.0980665
STALL_HIP = CFG["servo_body"]["MG996R"]["torque_kgcm"] * 0.0980665
STALL_KNEE = CFG["servo_body"]["MG90S"]["torque_kgcm"] * 0.0980665

TORSO_MASS = (BODY["mass_kg"] + ELECTRONICS_MASS + FASTENER_MASS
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


# V5 连杆质量：大腿 8.5 g、小腿 10.0 g；髋座/外展用等效长方体
LINKS = {
    "thigh": scaled_link("thigh", 0.0085),
    "shank": scaled_link("shank", 0.0100),
    "abduct": {
        "mass": ABDUCT_MASS,
        "com_mj": [P_DX / 2, P_DY / 2, 0.0],
        "inertia_mj": [[box_diag(ABDUCT_MASS, P_DX, P_DY, 0.010)[0], 0.0, 0.0],
                       [0.0, box_diag(ABDUCT_MASS, P_DX, P_DY, 0.010)[1], 0.0],
                       [0.0, 0.0, box_diag(ABDUCT_MASS, P_DX, P_DY, 0.010)[2]]],
    },
    "hip": {
        "mass": HIP_MASS,
        "com_mj": [0.0, 0.0, -0.0067],
        "inertia_mj": [[box_diag(HIP_MASS, 0.040, 0.020, 0.034)[0], 0.0, 0.0],
                       [0.0, box_diag(HIP_MASS, 0.040, 0.020, 0.034)[1], 0.0],
                       [0.0, 0.0, box_diag(HIP_MASS, 0.040, 0.020, 0.034)[2]]],
    },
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


def inertial_xml(name, mirror=False, off=(0.0, 0.0, 0.0), add_mass=0.0):
    d = LINKS[name]
    mass = d["mass"] + add_mass
    k = mass / d["mass"]
    I = [[v * k for v in row] for row in d["inertia_mj"]]
    cx, cy, cz = (d["com_mj"][0] - off[0], d["com_mj"][1] - off[1], d["com_mj"][2] - off[2])
    s = -1.0 if mirror else 1.0
    return (f'<inertial pos="{cx:.6f} {s * cy:.6f} {cz:.6f}" '
            f'mass="{mass:.6f}" fullinertia="{I[0][0]:.3e} {I[1][1]:.3e} {I[2][2]:.3e} '
            f'{s * I[0][1]:.3e} {I[0][2]:.3e} {s * I[1][2]:.3e}"/>')


def build_mjcf():
    legs, acts = [], []
    for n, fx, side in LEGS:
        tag = "L" if side > 0 else "R"
        legs.append(f"""
      <body name="abduct_{n}" pos="{fx * AB_X:.4f} {side * AB_Y:.4f} 0">
        <joint name="roll_{n}" type="hinge" axis="1 0 0" range="{-ROLL_RANGE:.4f} {ROLL_RANGE:.4f}"/>
        {inertial_xml("abduct", side < 0)}
        <geom type="capsule" fromto="0 0 0 {fx * P_DX:.4f} {side * P_DY:.4f} 0" size="0.006"
              mass="0" contype="0" conaffinity="0" rgba="0.55 0.65 0.78 1"/>
        <body name="hip_{n}" pos="{fx * P_DX:.4f} {side * P_DY:.4f} 0">
          <joint name="pitch_{n}" type="hinge" axis="0 1 0" range="{P_RANGE[0]:.4f} {P_RANGE[1]:.4f}"/>
          {inertial_xml("hip", side < 0)}
          <geom type="box" size="0.020 0.010 0.017" mass="0" contype="0" conaffinity="0"
                rgba="0.62 0.72 0.85 1"/>
          <body name="thigh_{n}" pos="0 0 0">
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
                f'ctrlrange="{-TAIL_SWEEP:.4f} {TAIL_SWEEP:.4f}" forcerange="{-STALL_KNEE:.4f} {STALL_KNEE:.4f}"/>')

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
            contype="0" conaffinity="0" rgba="0.05 0.06 0.08 1"/>{''.join(legs)}{tail}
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


def inertial_urdf(name, mirror=False, off=(0.0, 0.0, 0.0), add_mass=0.0):
    d = LINKS[name]
    mass = d["mass"] + add_mass
    k = mass / d["mass"]
    I = [[v * k for v in row] for row in d["inertia_mj"]]
    cx, cy, cz = (d["com_mj"][0] - off[0], d["com_mj"][1] - off[1], d["com_mj"][2] - off[2])
    s = -1.0 if mirror else 1.0
    return (f'<inertial><origin xyz="{cx:.5f} {s * cy:.5f} {cz:.5f}"/>'
            f'<mass value="{mass:.5f}"/>'
            f'<inertia ixx="{I[0][0]:.3e}" iyy="{I[1][1]:.3e}" izz="{I[2][2]:.3e}" '
            f'ixy="{s * I[0][1]:.3e}" ixz="{I[0][2]:.3e}" iyz="{s * I[1][2]:.3e}"/></inertial>')


def build_urdf():
    L = []
    L.append(f"""  <link name="base_link">
    <inertial><origin xyz="{TORSO_COM_X:.4f} 0 {TORSO_COM_Z:.4f}"/><mass value="{TORSO_MASS:.4f}"/>
      <inertia ixx="{TORSO_MASS * (BODY['width'] ** 2 + BODY['height'] ** 2) / 12e6:.3e}"
               iyy="{TORSO_MASS * (BODY['length'] ** 2 + BODY['height'] ** 2) / 12e6:.3e}"
               izz="{TORSO_MASS * (BODY['length'] ** 2 + BODY['width'] ** 2) / 12e6:.3e}"
               ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0 0 {BODY_C:.4f}"/><geometry><box size="{BODY['length'] / 1000:.4f} {BODY['width'] / 1000:.4f} {BODY['height'] / 1000:.4f}"/></geometry></visual>
    <collision><origin xyz="0 0 {BODY_C:.4f}"/><geometry><box size="{BODY['length'] / 1000:.4f} {BODY['width'] / 1000:.4f} {BODY['height'] / 1000:.4f}"/></geometry></collision>
  </link>""")
    J = []
    for n, fx, side in LEGS:
        tag = "L" if side > 0 else "R"
        rel = f"../../硬件设计/v3/meshes/{tag}"
        L.append(f"""  <link name="abduct_{n}">
    {inertial_urdf("abduct", side < 0)}
    <visual><origin xyz="{fx * P_DX / 2:.4f} {side * P_DY / 2:.4f} 0"/><geometry><capsule radius="0.006" length="{math.hypot(P_DX, P_DY):.4f}"/></geometry></visual>
  </link>""")
        L.append(f"""  <link name="hip_{n}">
    {inertial_urdf("hip", side < 0)}
    <visual><geometry><box size="0.040 0.020 0.034"/></geometry></visual>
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
        J.append(f"""  <joint name="pitch_{n}" type="revolute">
    <parent link="abduct_{n}"/><child link="hip_{n}"/><origin xyz="{fx * P_DX:.4f} {side * P_DY:.4f} 0"/><axis xyz="0 1 0"/>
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
    <limit lower="{-TAIL_SWEEP:.4f}" upper="{TAIL_SWEEP:.4f}" effort="{STALL_KNEE:.4f}" velocity="6"/>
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
    print(f"  机身：{BODY['length']:.0f}×{BODY['width']:.0f}×{BODY['height']:.0f} mm，"
          f"安装面高 {BODY_MOUNT*1000:.0f} mm，整机质量约 "
          f"{(TORSO_MASS + 4 * (ABDUCT_MASS + HIP_MASS + LINKS['thigh']['mass'] + LINKS['shank']['mass'] + LINKAGE_MASS) + TAIL_MASS) * 1000:.0f} g")
    print("  MJCF:", build_mjcf())
    print("  URDF:", build_urdf())


if __name__ == "__main__":
    main()
