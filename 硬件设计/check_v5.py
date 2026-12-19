# -*- coding: utf-8 -*-
"""V5 装配干涉自检
================================================================
检查七类干涉（cm³）：
  1 俯仰 MG996R 包络 × 腿件（thigh/shank/crank2/crank1/coupler/pushrod）
  2 膝 MG90S 包络 × 腿件
  3 外展 MG90S 包络 × 底盘托板
  4 髋座 × 腿件
  5 外展臂 × 底盘
  6 大腿俯仰扫掠 × 膝轴（膝轴固定，不得被大腿扫到）
  7 尾部 × 后腿

腿件坐标：x 前 / y 沿腿向下 / z 叠层向外，O2 在原点
整机映射：X = LEG_X*fx + x_t，Y = LEG_Y*sy + z_t*sy，Z = Z_HIP + y_t
"""
import json
import math
from pathlib import Path

import numpy as np
import trimesh

import hip_bracket_v3 as HV3
import chassis_lower as CH
import hip_abduct_mount as HA
import hip_carrier as HC
import body_upper as BU

BASE = Path(__file__).resolve().parent
CFG = json.load(open(BASE / "params_v4.json", encoding="utf-8"))
SERVO = CFG["servo_body"]

LEG_X, LEG_Y, Z_HIP = 93.0, 70.0, -11.4
AB_X, AB_Y = 42.0, 42.0
LEGS = [(1, 1), (1, -1), (-1, 1), (-1, -1)]


def mirror_axis(m, axis):
    mm = m.copy()
    v = mm.vertices.copy()
    v[:, axis] = -v[:, axis]
    mm.vertices = v
    mm.faces = mm.faces[:, ::-1]
    return mm


def leg_to_machine(mesh, fx, sy):
    v = mesh.vertices.copy()
    out = np.column_stack([LEG_X * fx + v[:, 0],
                           LEG_Y * sy + sy * v[:, 2],
                           Z_HIP + v[:, 1]])
    f = mesh.faces if sy > 0 else mesh.faces[:, ::-1]
    mm = trimesh.Trimesh(vertices=out, faces=f, process=False)
    if mm.volume < 0:
        mm.invert()
    return mm


def box_at(center, dims):
    m = trimesh.creation.box(extents=dims)
    m.apply_translation(center)
    return m


def iv(a, b):
    try:
        return abs(float(trimesh.boolean.intersection([a, b], engine="manifold").volume)) / 1000.0
    except Exception:
        return -1.0


def swing(mesh, center, angle_deg):
    R = trimesh.transformations.rotation_matrix(math.radians(angle_deg),
                                                [1, 0, 0], center)
    m = mesh.copy()
    m.apply_transform(R)
    return m


def main():
    print("=" * 74)
    print("V5 装配干涉自检（单位 cm³，0 表示无干涉）")
    print("=" * 74)

    legs = {
        "thigh": HV3.build_thigh().mesh(),
        "shank": HV3.build_shank().mesh(),
        "crank2": HV3.build_crank2().mesh(),
        "crank1": HV3.build_crank1().mesh(),
        "coupler": HV3.build_coupler().mesh(),
        "pushrod": HV3.build_pushrod().mesh(),
    }
    chassis = CH.build()
    arm_F = HA.build_arm()
    carr_F = HC.build_carrier(1)

    m90 = SERVO["MG90S"]
    m996 = SERVO["MG996R"]

    rows = []
    for fx, sy in LEGS:
        tag = ("前" if fx > 0 else "后") + ("左" if sy > 0 else "右")
        L = {k: leg_to_machine(m, fx, sy) for k, m in legs.items()}
        carr = HC.build_carrier(fx)
        if sy < 0:
            carr = mirror_axis(carr, 1)
        arm = arm_F if fx > 0 else HA.mirror_x(arm_F)
        if sy < 0:
            arm = mirror_axis(arm, 1)

        # 本体包络（不含输出轴；轴 Ø6 穿大腿 Ø5.2 孔，需扩至 Ø6.2）
        pitch = box_at((LEG_X * fx, 45.35 * sy, Z_HIP),
                       (m996["size"][0], 36.5, m996["size"][1]))
        knee = box_at((LEG_X * fx + HC.K_DX, 43.20 * sy, HC.K_Z),
                      (m90["size"][0], 22.4, m90["size"][1]))
        abd = box_at((AB_X * fx, AB_Y * sy, Z_HIP),
                     (m90["size"][2], m90["size"][1], m90["size"][0]))

        worst = 0.0
        names = []
        for k, lm in L.items():
            v = max(iv(pitch, lm), 0.0)
            if v > 0.01:
                names.append(f"俯仰×{k}={v:.2f}")
                worst = max(worst, v)
            v = max(iv(knee, lm), 0.0)
            if v > 0.01:
                names.append(f"膝×{k}={v:.2f}")
                worst = max(worst, v)
            v = max(iv(carr, lm), 0.0)
            if v > 0.01:
                names.append(f"髋座×{k}={v:.2f}")
                worst = max(worst, v)
        v = max(iv(knee, pitch), 0.0)
        if v > 0.01:
            names.append(f"膝×俯仰舵机={v:.2f}")
            worst = max(worst, v)
        v = max(iv(L["crank1"], L["crank2"]), 0.0)
        if v > 0.01:
            names.append(f"曲柄1×曲柄2={v:.2f}")
            worst = max(worst, v)
        v = max(iv(carr, arm), 0.0)
        if v > 0.01:
            names.append(f"髋座×外展臂={v:.2f}")
            worst = max(worst, v)
        v = max(iv(abd, chassis), 0.0)
        if v > 0.01:
            names.append(f"外展×底盘={v:.2f}")
            worst = max(worst, v)
        v = max(iv(arm, chassis), 0.0)
        if v > 0.01:
            names.append(f"外展臂×底盘={v:.2f}")
            worst = max(worst, v)
        rows.append((tag, worst, names))

    ok = True
    for tag, worst, names in rows:
        flag = "OK" if worst <= 0.01 else "干涉"
        ok &= worst <= 0.01
        print(f"  {tag}腿  {flag:4s}  " + ("；".join(names) if names else "无"))
    print("-" * 74)

    # ---- 大腿俯仰扫掠 × 膝轴：膝轴固定在髋座上，必须让开大腿杆 ----
    print("  大腿俯仰扫掠（−45°~+10°）× 膝轴")
    worst_s, det_s = 0.0, []
    for fx, sy in LEGS:
        th = leg_to_machine(legs["thigh"], fx, sy)
        ks = HC.build_knee_shaft(fx)
        if sy < 0:
            ks = mirror_axis(ks, 1)
        for ang in (-45, -40, -35, -30, -25, -20, -15, -10, -5, 0, 5, 10):
            R = trimesh.transformations.rotation_matrix(
                math.radians(ang), [0, 1, 0], (LEG_X * fx, 0.0, Z_HIP))
            t = th.copy()
            t.apply_transform(R)
            v = max(iv(t, ks), 0.0)
            if v > 0.01:
                det_s.append(f"{ang}°@({fx:+d},{sy:+d})={v:.2f}")
                worst_s = max(worst_s, v)
    ok &= worst_s <= 0.01
    print(f"    {'OK 全程无接触' if worst_s <= 0.01 else '干涉：' + '；'.join(det_s[:6])}")
    print("-" * 74)

    # ---- 外展旋转扫掠：MG996R 绕 x 轴 ±25° 不得撞底盘/上层壳 ----
    print("  外展扫掠（MG996R 绕 x 轴 −25°~+25°）")
    shell = BU.build().mesh()
    shell.apply_translation((0, 0, CH.T))
    m996 = SERVO["MG996R"]
    worst_sw = 0.0
    detail = []
    for fx in (1, -1):
        for sy in (1, -1):
            box0 = box_at((LEG_X * fx, 45.35 * sy, Z_HIP),
                          (m996["size"][0], 36.5, m996["size"][1]))
            for ang in (-25, -15, -8, 0, 8, 15, 25):
                b = swing(box0, (LEG_X * fx, 0, Z_HIP), ang * sy)
                for nm, target in (("底盘", chassis), ("上壳", shell)):
                    v = max(iv(b, target), 0.0)
                    if v > 0.01:
                        detail.append(f"{nm}@{ang}°={v:.2f}")
                        worst_sw = max(worst_sw, v)
    ok &= worst_sw <= 0.01
    print(f"    {'OK 全程无接触' if worst_sw <= 0.01 else '干涉：' + '；'.join(detail[:6])}")
    print("-" * 74)

    # ---- 尾部：尾座静态 + 尾臂摆 ±35° 不得碰后腿髋座 / 外展臂 ----
    import tail_unit as TU
    pod_m, arm_m = TU.build_pod(), TU.build_arm()
    print("  尾部（尾座静态 + 尾臂绕竖轴摆 ±35°）")
    worst_t, det_t = 0.0, []
    for sy in (1, -1):
        carr = HC.build_carrier(-1)
        armo = HA.mirror_x(arm_F)
        if sy < 0:
            carr = mirror_axis(carr, 1)
            armo = mirror_axis(armo, 1)
        for nm, tgt in (("髋座", carr), ("外展臂", armo)):
            v = max(iv(pod_m, tgt), 0.0)
            if v > 0.01:
                det_t.append(f"尾座×{nm}={v:.2f}")
                worst_t = max(worst_t, v)
            for ang in (-35, -18, 0, 18, 35):
                R = trimesh.transformations.rotation_matrix(
                    math.radians(ang), [0, 0, 1], (-84.0, 0.0, 0.0))
                a2 = arm_m.copy()
                a2.apply_transform(R)
                v = max(iv(a2, tgt), 0.0)
                if v > 0.01:
                    det_t.append(f"尾臂@{ang}°×{nm}={v:.2f}")
                    worst_t = max(worst_t, v)
    ok &= worst_t <= 0.01
    print(f"    {'OK 全程无接触' if worst_t <= 0.01 else '干涉：' + '；'.join(det_t[:6])}")
    print("-" * 74)

    # ---- 尾部三件：尾座 / 尾舵机 / 尾臂 不得与上层机身重叠 ----
    print("  尾部 × 上层机身（尾座 / MG90S / 尾臂）")
    shell = BU.build().mesh()
    shell.apply_translation((0, 0, CH.T))
    servo_t = box_at((-84.0, 0.0, -8.0), (22.8, 12.2, 28.5))
    worst_n, det_n = 0.0, []
    for nm, a, b in (("尾座×上壳", pod_m, shell), ("90S×上壳", servo_t, shell),
                     ("尾臂×上壳", arm_m, shell), ("90S×尾座", servo_t, pod_m),
                     ("上壳×底盘", shell, chassis)):
        v = max(iv(a, b), 0.0)
        if v > 0.01:
            det_n.append(f"{nm}={v:.2f}")
            worst_n = max(worst_n, v)
    ok &= worst_n <= 0.01
    print(f"    {'OK 全程无接触' if worst_n <= 0.01 else '干涉：' + '；'.join(det_n)}")
    print("-" * 74)
    print(f"  结论：{'全部通过，无穿模' if ok else '存在干涉，需调整'}")
    return ok


if __name__ == "__main__":
    main()
