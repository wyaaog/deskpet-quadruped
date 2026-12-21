# -*- coding: utf-8 -*-
"""桌宠整机仿真：V5 3 自由度/腿（4 腿 × 3 + 尾），真实零件网格
输出：sim/pet/summary_v5.json、sim/pet/fig42_整机步态.png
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
sys.path.insert(0, str(BASE / "硬件设计"))

import build_pet_model as BM  # noqa: E402
import leg_kin as LK  # noqa: E402

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

SIM = Path(__file__).resolve().parent
OUT = SIM / "pet"
LEGS = LK.LEGS
TH1N, QN = LK.neutral_m()
STANCE = LK.GAIT["stance_height_mm"]


def qpos_of(th, q):
    return -(math.radians(th) - math.radians(TH1N)), -(math.radians(q) - math.radians(QN))


def set_pose(model, data, stance=None, t0=None):
    h = STANCE if stance is None else stance
    data.qpos[:] = model.qpos0
    data.qpos[0:3] = [0, 0, (h + 6.0) / 1000.0]
    data.qpos[3:7] = [1, 0, 0, 0]
    for n in LEGS:
        if t0 is None:
            th, q = LK.ik_m(0.0, -h)
        else:
            x, z, _ = LK.foot_target_stance(n, t0, h)
            th, q = LK.ik_m(x, z)
        q1, q2 = qpos_of(th, q)
        data.qpos[model.jnt_qposadr[model.joint("pitch_" + n).id]] = q1
        data.qpos[model.jnt_qposadr[model.joint("knee_" + n).id]] = q2
    mujoco.mj_forward(model, data)
    zmin = min(data.site("footsite_" + n).xpos[2] for n in LEGS) - 0.006
    data.qpos[2] -= zmin - 0.0015
    mujoco.mj_forward(model, data)


def run(model, data, duration, gait=True, log_dt=0.02, tail=True):
    q1n, q2n = qpos_of(*LK.neutral_m(STANCE))
    start = {}
    for n in LEGS:
        if gait:
            x0, z0, _ = LK.foot_target_stance(n, 0.0, STANCE)
            start[n] = qpos_of(*LK.ik_m(x0, z0))
        else:
            start[n] = (q1n, q2n)
    rows = []
    stride = max(1, int(log_dt / model.opt.timestep))
    for i in range(int(duration / model.opt.timestep)):
        t = i * model.opt.timestep
        s = min(1.0, t / 0.8)
        ctrl = np.zeros(model.nu)
        for n in LEGS:
            if gait:
                x, z, _ = LK.foot_target_stance(n, t, STANCE)
                q1, q2 = qpos_of(*LK.ik_m(x, z))
            else:
                q1, q2 = q1n, q2n
            s1, s2 = start[n]
            ctrl[model.actuator("p_" + n).id] = s1 + s * (q1 - s1)
            ctrl[model.actuator("k_" + n).id] = s2 + s * (q2 - s2)
        if tail:
            amp = math.radians(LK.CFG["tail"]["sweep_deg"])
            ctrl[model.actuator("tail").id] = s * amp * math.sin(2 * math.pi * LK.CFG["tail"]["freq_hz"] * t)
        data.ctrl[:] = ctrl
        BM.apply_knee_model(model, data)
        mujoco.mj_step(model, data)
        if i % stride == 0:
            w, x, y, z = data.qpos[3:7]
            roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
            pitch = math.degrees(math.asin(max(-1, min(1, 2 * (w * y - z * x)))))
            th = -math.degrees(data.joint("pitch_FL").qpos[0]) + TH1N
            kn = -math.degrees(data.joint("knee_FL").qpos[0]) + QN
            beta = (th + kn + LK.DELTA + 180.0) % 360.0 - 180.0
            tail_deg = math.degrees(data.joint("tail_yaw").qpos[0])
            rows.append([t, data.qpos[0], data.qpos[1], data.qpos[2], roll, pitch, th, kn, beta, tail_deg])
    return np.array(rows)


def main():
    xml = BM.build_mjcf()
    urdf = BM.build_urdf()
    print("=" * 70)
    print("桌宠整机（V5 · 3 DOF/腿 · 13 路舵机）")
    print("=" * 70)
    print(f"  MJCF: {xml}\n  URDF: {urdf}")
    model = mujoco.MjModel.from_xml_path(str(xml))
    data = mujoco.MjData(model)
    print(f"  nq={model.nq} nv={model.nv} nu={model.nu} nbody={model.nbody} nmesh={model.nmesh}")
    print(f"  整机质量 {sum(model.body_mass):.3f} kg")
    set_pose(model, data)
    th, q = LK.ik_m(0.0, -STANCE)
    beta0 = (th + q + LK.DELTA + 180.0) % 360.0 - 180.0
    print(f"  蹲伏位：大腿 {th:.1f}°，膝 {q:.1f}°，β {beta0:.1f}°，"
          f"机身中心高 {(STANCE + 6 + BM.BODY_C * 1000) / 1000:.3f} m")

    log0 = run(model, data, 1.5, gait=False)
    print(f"  站立 1.5s：高度 {log0[-1, 3] * 1000:.1f} mm，roll {log0[-1, 4]:+.2f}°，pitch {log0[-1, 5]:+.2f}°")

    d2 = mujoco.MjData(model)
    set_pose(model, d2, t0=0.0)
    T = 8.0
    log = run(model, d2, T)
    seg = log[int(len(log) * 0.4):]
    z = seg[:, 3]
    summ = dict(height_mean_mm=float(z.mean() * 1000), height_std_mm=float(z.std() * 1000),
                roll_rms_deg=float(np.sqrt(np.mean(seg[:, 4] ** 2))),
                pitch_rms_deg=float(np.sqrt(np.mean(seg[:, 5] ** 2))),
                speed_mm_s=float((seg[-1, 1] - seg[0, 1]) * 1000 / (seg[-1, 0] - seg[0, 0])),
                travel_total_mm=float((log[-1, 1] - log[0, 1]) * 1000),
                lateral_mm=float((seg[-1, 2] - seg[0, 2]) * 1000),
                beta_min_deg=float(np.nanmin(seg[:, 8])), beta_max_deg=float(np.nanmax(seg[:, 8])),
                tail_amp_deg=float(np.nanmax(np.abs(seg[:, 9]))),
                fell=bool(z.min() < 0.06 or np.abs(seg[:, 4]).max() > 50))
    print(f"  四拍爬行 {LK.GAIT['freq_hz']:.1f}Hz + 摇尾：高度 {summ['height_mean_mm']:.1f}±{summ['height_std_mm']:.1f} mm，"
          f"roll {summ['roll_rms_deg']:.2f}°，pitch {summ['pitch_rms_deg']:.2f}°")
    print(f"  全程 {summ['travel_total_mm']:.1f}mm/{T:.0f}s，稳态 {summ['speed_mm_s']:.1f}mm/s，"
          f"横向 {summ['lateral_mm']:.1f}mm，跌倒 {'是' if summ['fell'] else '否'}")
    print(f"  MG90S β {summ['beta_min_deg']:.1f}~{summ['beta_max_deg']:.1f}°，尾巴 {summ['tail_amp_deg']:.1f}°")
    json.dump(summ, open(OUT / "summary_v5.json", "w", encoding="utf-8"), ensure_ascii=False, indent=2)

    fig, ax = plt.subplots(4, 1, figsize=(8.6, 9.2), sharex=True)
    ax[0].plot(log[:, 0], log[:, 3] * 1000, color="#1f4e79"); ax[0].set_ylabel("高度/mm"); ax[0].grid(alpha=.3)
    ax[0].set_title("桌宠整机 V5 · 13 路舵机 · 四拍爬行 + 摇尾")
    ax[1].plot(log[:, 0], log[:, 4], color="#c0392b", lw=1.1, label="roll")
    ax[1].plot(log[:, 0], log[:, 5], color="#2e7d32", lw=1.1, label="pitch")
    ax[1].legend(fontsize=8); ax[1].grid(alpha=.3); ax[1].set_ylabel("姿态/°")
    ax[2].plot(log[:, 0], log[:, 1] * 1000, color="#8e44ad", label="x")
    ax[2].plot(log[:, 0], log[:, 2] * 1000, color="#e67e22", lw=1.0, label="y")
    ax[2].legend(fontsize=8); ax[2].grid(alpha=.3); ax[2].set_ylabel("位移/mm")
    ax[3].plot(log[:, 0], log[:, 7], color="#2e7d32", lw=1.0, label="膝角")
    ax[3].plot(log[:, 0], log[:, 9], color="#c0392b", lw=1.0, label="尾巴")
    ax[3].legend(fontsize=8); ax[3].grid(alpha=.3); ax[3].set_ylabel("角度/°"); ax[3].set_xlabel("t/s")
    fig.tight_layout(); fig.savefig(OUT / "fig42_整机步态.png", dpi=190)
    print("  图：", OUT / "fig42_整机步态.png")
    try:
        from PIL import Image
        cam = mujoco.MjvCamera()
        mujoco.mjv_defaultCamera(cam)
        cam.lookat[:] = [0, 0, 0.10]
        cam.distance = 0.70
        cam.elevation = -20
        cam.azimuth = 105
        renderer = mujoco.Renderer(model, 480, 640)
        d3 = mujoco.MjData(model)
        set_pose(model, d3, t0=0.0)
        run(model, d3, 3.0)
        cam.lookat[:] = [d3.qpos[0], d3.qpos[1], d3.qpos[2] + 0.02]
        renderer.update_scene(d3, camera=cam)
        Image.fromarray(renderer.render()).save(OUT / "pet_render.png")
        print("  渲染：", OUT / "pet_render.png")
    except Exception as exc:
        print("  渲染跳过：", type(exc).__name__, exc)


if __name__ == "__main__":
    main()
