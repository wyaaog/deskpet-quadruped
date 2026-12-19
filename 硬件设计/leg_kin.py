# -*- coding: utf-8 -*-
"""桌宠整机运动学（唯一参数源：params_v4.json）"""
import json
import math
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parent
CFG = json.load(open(BASE / "params_v4.json", encoding="utf-8"))
LEG, GAIT, KP = CFG["leg"], CFG["gait"], CFG["knee_para"]
L1, L2 = LEG["L1_thigh"], LEG["L2_shank"]
H0 = LEG["H0"]
DELTA = KP["delta_deg"]
LEGS = ["FL", "FR", "RL", "RR"]


def ik(x, z):
    """足端相对 O2 -> (大腿绝对角, 膝相对角)，度"""
    d = min(math.hypot(x, z), L1 + L2 - 0.5)
    al = math.degrees(math.atan2(z, x))
    be = math.degrees(math.acos(max(-1, min(1, (d * d + L1 * L1 - L2 * L2) / (2 * d * L1)))))
    ga = math.degrees(math.acos(max(-1, min(1, (L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2)))))
    return al + be, -(180.0 - ga)


def fk(th1, q):
    th2 = th1 + q
    A = np.array([L1 * math.cos(math.radians(th1)), L1 * math.sin(math.radians(th1))])
    F = A + L2 * np.array([math.cos(math.radians(th2)), math.sin(math.radians(th2))])
    return A, F, th2


def beta_from_knee(th1, q):
    return th1 + q - DELTA


def knee_from_beta(th1, beta):
    return beta - th1 + DELTA


def neutral(height=None):
    return ik(0.0, -(H0 if height is None else height))


TH1N = ik(0.0, -H0)[0]
QN = ik(0.0, -H0)[1]
TH1M = 180.0 - TH1N
TH1M = TH1M - 360.0 if TH1M > 180.0 else TH1M
QNM = -QN


def ik_m(x, z):
    """膝后凸方案的逆解：膝在髋–足连线后方，返回 (大腿绝对角, 膝相对角)"""
    d = min(math.hypot(x, z), L1 + L2 - 0.5)
    al = math.degrees(math.atan2(z, x))
    be = math.degrees(math.acos(max(-1, min(1, (d * d + L1 * L1 - L2 * L2) / (2 * d * L1)))))
    ga = math.degrees(math.acos(max(-1, min(1, (L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2)))))
    return al - be, 180.0 - ga


def neutral_m(height=None):
    return ik_m(0.0, -(H0 if height is None else height))


def joint_deg_m(x, z):
    th, q = ik_m(x, z)
    return -(th - TH1M), -(q - QNM), th + q


def foot_target(lg, t, freq=None, stroke=None, lift=None, duty=None):
    f = GAIT["freq_hz"] if freq is None else freq
    x0 = GAIT["stroke_x"] if stroke is None else stroke
    h = GAIT["lift"] if lift is None else lift
    du = GAIT["duty"] if duty is None else duty
    ph = (t * f + GAIT["phase"][lg]) % 1.0
    if ph < du:
        return x0 - 2 * x0 * (ph / du), -H0, "支撑"
    u = (ph - du) / (1 - du)
    w = 0.5 - 0.5 * math.cos(math.pi * u)
    return -x0 + 2 * x0 * w, -H0 + h * math.sin(math.pi * u), "摆动"


def foot_target_stance(lg, t, height, freq=None, stroke=None, lift=None, duty=None):
    """可蹲伏版本：支撑相足端高度为 -height"""
    f = GAIT["freq_hz"] if freq is None else freq
    x0 = GAIT["stroke_x"] if stroke is None else stroke
    h = GAIT["lift"] if lift is None else lift
    du = GAIT["duty"] if duty is None else duty
    ph = (t * f + GAIT["phase"][lg]) % 1.0
    if ph < du:
        return x0 - 2 * x0 * (ph / du), -height, "支撑"
    u = (ph - du) / (1 - du)
    w = 0.5 - 0.5 * math.cos(math.pi * u)
    return -x0 + 2 * x0 * w, -height + h * math.sin(math.pi * u), "摆动"


def joint_deg(lg, t, height=None):
    """步态时刻 -> (髋 qpos, 膝 qpos, MG90S β)，度/弧度约定与 run_sim_v3 一致"""
    hgt = GAIT["stance_height_mm"] if height is None else height
    x, z, _ = foot_target_stance(lg, t, hgt)
    th, q = ik(x, z)
    return th, q, beta_from_knee(th, q)


def to_mj_qpos(th, q):
    return -math.radians(th + 90.0), -math.radians(q)


HIP_X = CFG["body"]["hip_x"]
HIP_Y = CFG["body"]["hip_half_width"]
HIP_POS = {"FL": (HIP_X, HIP_Y), "FR": (HIP_X, -HIP_Y),
           "RL": (-HIP_X, HIP_Y), "RR": (-HIP_X, -HIP_Y)}

# V5 前后轴串联：外展轴在内侧，俯仰轴经外展臂外移
ABDUCT_X = CFG["hip_roll"]["abduct_pos_mm"][0]
ABDUCT_Y = CFG["hip_roll"]["abduct_pos_mm"][1]
PITCH_DX = CFG["hip_roll"]["pitch_offset_mm"][0]
PITCH_DY = CFG["hip_roll"]["pitch_offset_mm"][1]


def roll_ik_offset(dy, z, side):
    """足端相对外展轴 (dy, z) -> (外展角°, 平面内 z)

    俯仰轴相对外展轴有 (side*28, 0) 的臂矢量；绕 x 转 φ 后：
        dy = side*28*cosφ - z2*sinφ
        z  = side*28*sinφ + z2*cosφ
    即 (side*28, z2) 旋转 φ 得到 (dy, z)，故半径守恒，可解析求 φ 与 z2。
    """
    a = side * PITCH_DY
    r = math.hypot(dy, z)
    if r <= abs(a) + 1e-9:
        return 0.0, -r
    z2 = -math.sqrt(max(r * r - a * a, 0.0))
    phi = math.degrees(math.atan2(z, dy) - math.atan2(z2, a))
    return phi, z2


def hip3_target(lg, body_xy, z):
    """机身系足端 (x, y) + 高度 z -> (外展角°, 平面内 x, 平面内 z)"""
    fx = 1.0 if lg in ("FL", "FR") else -1.0
    side = 1.0 if lg in ("FL", "RL") else -1.0
    ax, ay = fx * ABDUCT_X, side * ABDUCT_Y
    x_rel = body_xy[0] - ax
    y_rel = body_xy[1] - ay
    x_plane = x_rel - fx * PITCH_DX
    phi, z_plane = roll_ik_offset(y_rel, z, side)
    return phi, x_plane, z_plane
