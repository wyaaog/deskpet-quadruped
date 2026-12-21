# -*- coding: utf-8 -*-
"""桌宠仿真场景套件：站立 / 蹲伏 / 爬行 / 后退 / 转向能力验证 / 动作库 + 力矩校核

执行器力矩按真实舵机堵转值限幅：外展/俯仰/膝 MG996R 9.4 kg·cm，尾 MG90S 2.2 kg·cm。

输出（sim/pet/）：
  summary_suite.json      全部场景指标
  summary_turn_sweep.json 步幅比—航向扫描
  fig50_场景总览.png
  fig51_转向能力.png
  fig52_动作库.png
  fig53_关节力矩.png
  fig54_姿态拼图.png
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
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE / "硬件设计"))
sys.path.insert(0, str(HERE))

import build_pet_model as BM  # noqa: E402
import leg_kin as LK  # noqa: E402

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

OUT = HERE / "pet"
OUT.mkdir(exist_ok=True)
LEGS = LK.LEGS
TH1N, QN = LK.neutral_m()
STANCE = LK.GAIT["stance_height_mm"]
STROKE = LK.GAIT["stroke_x"]
TAIL_CFG = LK.CFG["tail"]
CROUCH = 78.0
SLEEP_H = 76.0

STALL_HIP = BM.STALL_HIP         # MG996R 0.922 N·m
STALL_KNEE = BM.STALL_KNEE       # 膝 MG90S 2:1 折算下限 0.375 N·m（实际每步按 ratio_curve 更新）
STALL_ROLL = BM.ROLL_STALL       # 外展 MG90S 0.216 N·m
STALL_TAIL = BM.STALL_TAIL       # 尾 MG90S 0.216 N·m


def qpos_of(th, q):
    return -(math.radians(th) - math.radians(TH1N)), -(math.radians(q) - math.radians(QN))


def leg_q(x, z):
    return qpos_of(*LK.ik_m(x, z))


def init_pose(model, data, targets, ref_height):
    data.qpos[:] = model.qpos0
    data.qpos[0:3] = [0, 0, (ref_height + 6.0) / 1000.0]
    data.qpos[3:7] = [1, 0, 0, 0]
    for n in LEGS:
        q1, q2 = leg_q(*targets[n])
        data.qpos[model.jnt_qposadr[model.joint("pitch_" + n).id]] = q1
        data.qpos[model.jnt_qposadr[model.joint("knee_" + n).id]] = q2
    mujoco.mj_forward(model, data)
    zmin = min(data.site("footsite_" + n).xpos[2] for n in LEGS) - 0.006
    data.qpos[2] -= zmin - 0.0015
    mujoco.mj_forward(model, data)


def euler_deg(q):
    w, x, y, z = q
    roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = math.degrees(math.asin(max(-1, min(1, 2 * (w * y - z * x)))))
    yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return roll, pitch, yaw


def simulate(model, targets0, ref_height, duration, ctrl_fn, log_dt=0.02):
    """ctrl_fn(t) -> (targets: {leg:(x,z)}, tail_deg)"""
    data = mujoco.MjData(model)
    init_pose(model, data, targets0, ref_height)
    rows = []
    peak = np.zeros(model.nu)
    peak_knee_use = 0.0
    knee_ids = [model.actuator("k_" + n).id for n in LEGS]
    stride = max(1, int(log_dt / model.opt.timestep))
    for i in range(int(duration / model.opt.timestep)):
        t = i * model.opt.timestep
        targets, tail_deg = ctrl_fn(t)
        for n in LEGS:
            q1, q2 = leg_q(*targets[n])
            data.ctrl[model.actuator("p_" + n).id] = q1
            data.ctrl[model.actuator("k_" + n).id] = q2
        data.ctrl[model.actuator("tail").id] = math.radians(tail_deg)
        BM.apply_knee_model(model, data)
        lims = [BM.knee_torque_limit(float(data.qpos[model.jnt_qposadr[model.joint("knee_" + n).id]]),
                                     float(data.qvel[model.jnt_dofadr[model.joint("knee_" + n).id]]))
                for n in LEGS]
        mujoco.mj_step(model, data)
        peak = np.maximum(peak, np.abs(data.actuator_force))
        for j, aid in enumerate(knee_ids):
            if lims[j] > 1e-9:
                peak_knee_use = max(peak_knee_use, abs(float(data.actuator_force[aid])) / lims[j])
        if i % stride == 0:
            roll, pitch, yaw = euler_deg(data.qpos[3:7])
            th = -math.degrees(data.joint("pitch_FL").qpos[0]) + TH1N
            kn = -math.degrees(data.joint("knee_FL").qpos[0]) + QN
            beta = (th + kn + LK.DELTA + 180.0) % 360.0 - 180.0
            rows.append([t, data.qpos[0], data.qpos[1], data.qpos[2],
                         roll, pitch, yaw, th, kn, beta,
                         math.degrees(data.joint("tail_yaw").qpos[0])])
    return np.array(rows), peak, peak_knee_use


def metrics(log, peak, model, win=None, peak_knee_use=None):
    if win is None:
        seg = log[int(len(log) * 0.4):]
    else:
        seg = log[(log[:, 0] >= win[0]) & (log[:, 0] <= win[1])]
    z = seg[:, 3]
    yaw = np.unwrap(np.radians(seg[:, 6]))
    dt = seg[-1, 0] - seg[0, 0]
    speed = math.hypot(seg[-1, 1] - seg[0, 1], seg[-1, 2] - seg[0, 2]) * 1000 / dt
    hip = peak[[model.actuator("p_" + n).id for n in LEGS]].max()
    knee = peak[[model.actuator("k_" + n).id for n in LEGS]].max()
    knee_use = peak / STALL_KNEE if peak_knee_use is None else peak_knee_use
    return dict(
        height_mean_mm=round(float(z.mean() * 1000), 1),
        height_std_mm=round(float(z.std() * 1000), 1),
        height_min_mm=round(float(z.min() * 1000), 1),
        roll_rms_deg=round(float(np.sqrt(np.mean(seg[:, 4] ** 2))), 2),
        roll_max_deg=round(float(np.abs(seg[:, 4]).max()), 2),
        pitch_rms_deg=round(float(np.sqrt(np.mean(seg[:, 5] ** 2))), 2),
        pitch_max_deg=round(float(np.abs(seg[:, 5]).max()), 2),
        yaw_rate_dps=round(float(math.degrees(yaw[-1] - yaw[0]) / dt), 1),
        yaw_total_deg=round(float(math.degrees(yaw[-1] - yaw[0])), 1),
        speed_mm_s=round(speed, 1),
        travel_mm=round(float(seg[-1, 1] * 1000), 1),
        lateral_mm=round(float((seg[-1, 2] - seg[0, 2]) * 1000), 1),
        beta_min_deg=round(float(np.nanmin(seg[:, 9])), 1),
        beta_max_deg=round(float(np.nanmax(seg[:, 9])), 1),
        tail_amp_deg=round(float(np.nanmax(np.abs(seg[:, 10]))), 1),
        torque_hip_nm=round(float(hip), 3),
        torque_knee_nm=round(float(knee), 3),
        torque_tail_nm=round(float(peak[model.actuator("tail").id]), 3),
        usage_hip=round(float(hip / STALL_HIP), 2),
        usage_knee=round(float(knee_use), 2),
        fell=bool(z.min() < 0.06 or np.abs(seg[:, 4]).max() > 50),
    )


# ---------------------------------------------------------------- 场景定义
def gait_targets(t, height=STANCE, scale=None):
    out = {}
    for n in LEGS:
        s = 1.0 if scale is None else (scale if n[0] == "L" else 0.0)
        out[n] = LK.foot_target_stance(n, t, height, stroke=STROKE * s)[:2]
    return out


def sc_stand(t):
    return {n: (0.0, -STANCE) for n in LEGS}, 0.0


def sc_crouch(t):
    if t < 1.2:
        h = STANCE + (CROUCH - STANCE) * (t / 1.2)
    elif t < 3.0:
        h = CROUCH
    else:
        h = CROUCH + (STANCE - CROUCH) * min(1.0, (t - 3.0) / 1.2)
    return {n: (0.0, -h) for n in LEGS}, 0.0


def sc_crawl(t):
    amp = TAIL_CFG["sweep_deg"]
    return gait_targets(t), amp * math.sin(2 * math.pi * TAIL_CFG["freq_hz"] * t)


def sc_back(t):
    amp = TAIL_CFG["sweep_deg"]
    return gait_targets(t, scale=-1.0), amp * math.sin(2 * math.pi * TAIL_CFG["freq_hz"] * t)


def make_turn(ratio):
    """左右腿步幅比：left=ratio，right=2-ratio"""
    def f(t):
        out = {}
        for n in LEGS:
            s = ratio if n[0] == "L" else (2.0 - ratio)
            out[n] = LK.foot_target_stance(n, t, STANCE, stroke=STROKE * s)[:2]
        return out, 12.0 * math.sin(2 * math.pi * TAIL_CFG["freq_hz"] * t)
    return f


def sc_wave(t):
    out = {n: (0.0, -STANCE) for n in LEGS}
    u = max(0.0, min(1.0, t / 0.6))
    lift = 18.0 * u
    sway = 12.0 * math.sin(2 * math.pi * 1.6 * max(0.0, t - 0.6))
    out["FL"] = (sway, -STANCE + lift)
    return out, 15.0 * math.sin(2 * math.pi * 1.2 * t)


def sc_dance(t):
    h = STANCE - 6.0 + 5.0 * math.sin(2 * math.pi * 1.5 * t)
    out = {}
    s = math.sin(2 * math.pi * 1.5 * t)
    for n in LEGS:
        lift = 7.0 * max(0.0, s if n in ("FL", "RR") else -s)
        out[n] = (0.0, -h + lift)
    return out, 28.0 * math.sin(2 * math.pi * 1.5 * t + 0.4)


def sc_sleep(t):
    h = STANCE + (SLEEP_H - STANCE) * min(1.0, t / 1.5)
    out = {n: (0.0, -h) for n in LEGS}
    return out, 10.0 * math.sin(2 * math.pi * 0.4 * t)


def sc_stretch(t):
    if t < 1.2:
        u = t / 1.2
    elif t < 2.6:
        u = 1.0
    else:
        u = max(0.0, 1.0 - (t - 2.6) / 1.2)
    h = STANCE + (96.0 - STANCE) * u
    out = {}
    for n in LEGS:
        x = 18.0 * u if n[0] == "F" else -18.0 * u
        out[n] = (x, -h)
    return out, 20.0 * math.sin(2 * math.pi * 1.0 * t)


SCENARIOS = [
    ("stand", "站立保持", 3.0, sc_stand, STANCE, None),
    ("crouch", "蹲伏保持", 4.5, sc_crouch, STANCE, (1.6, 2.9)),
    ("crawl", "四拍爬行+摇尾", 30.0, sc_crawl, STANCE, None),
    ("back", "后退", 6.0, sc_back, STANCE, None),
    ("turn_left", "差动左转", 6.0, make_turn(1.35), STANCE, None),
    ("turn_right", "差动右转", 6.0, make_turn(0.65), STANCE, None),
    ("wave", "挥爪", 4.5, sc_wave, STANCE, (1.0, 4.0)),
    ("dance", "跳舞", 5.0, sc_dance, STANCE, None),
    ("sleep", "睡觉", 5.0, sc_sleep, STANCE, (2.0, 5.0)),
    ("stretch", "伸懒腰", 4.0, sc_stretch, STANCE, (2.6, 3.9)),
]

TURN_RATIOS = [0.40, 0.60, 0.80, 1.00, 1.20, 1.40, 1.60]


def apply_real_torque(model):
    for n in LEGS:
        model.actuator_forcerange[model.actuator("r_" + n).id] = [-STALL_ROLL, STALL_ROLL]
        model.actuator_forcerange[model.actuator("p_" + n).id] = [-STALL_HIP, STALL_HIP]
        model.actuator_forcerange[model.actuator("k_" + n).id] = [-STALL_KNEE, STALL_KNEE]
    model.actuator_forcerange[model.actuator("tail").id] = [-STALL_TAIL, STALL_TAIL]


def render_sheet(model):
    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.distance, cam.elevation, cam.azimuth = 0.46, -22, 120
    renderer = mujoco.Renderer(model, 420, 560)
    shots = [("站立", sc_stand, 1.2), ("蹲伏", sc_crouch, 2.2),
             ("爬行", sc_crawl, 3.0), ("跳舞", sc_dance, 2.0)]
    tiles = []
    for label, fn, dur in shots:
        targets, _ = fn(0.0)
        data = mujoco.MjData(model)
        init_pose(model, data, targets, STANCE)
        for i in range(int(dur / model.opt.timestep)):
            t = i * model.opt.timestep
            tg, tail = fn(t)
            for n in LEGS:
                q1, q2 = leg_q(*tg[n])
                data.ctrl[model.actuator("p_" + n).id] = q1
                data.ctrl[model.actuator("k_" + n).id] = q2
            data.ctrl[model.actuator("tail").id] = math.radians(tail)
            BM.apply_knee_model(model, data)
            mujoco.mj_step(model, data)
        cam.lookat[:] = [data.qpos[0], data.qpos[1], data.qpos[2] + 0.02]
        renderer.update_scene(data, camera=cam)
        img = renderer.render()
        fig, ax = plt.subplots(figsize=(2.4, 1.9))
        ax.imshow(img)
        ax.set_title(label, fontsize=10)
        ax.axis("off")
        p = OUT / f"_shot_{label}.png"
        fig.tight_layout(pad=0.1)
        fig.savefig(p, dpi=150)
        plt.close(fig)
        tiles.append(p)
    from PIL import Image
    ims = [Image.open(p) for p in tiles]
    w, h = ims[0].size
    sheet = Image.new("RGB", (w * 2, h * 2), "white")
    for k, im in enumerate(ims):
        sheet.paste(im, ((k % 2) * w, (k // 2) * h))
    sheet.save(OUT / "fig54_姿态拼图.png")
    for p in tiles:
        p.unlink(missing_ok=True)


def main():
    xml = BM.build_mjcf()
    BM.build_urdf()
    model = mujoco.MjModel.from_xml_path(str(xml))
    apply_real_torque(model)
    print("=" * 76)
    print(f"桌宠仿真套件  nq={model.nq} nu={model.nu} 质量 {sum(model.body_mass):.3f} kg  "
          f"执行器限幅 髋 {STALL_HIP:.3f} / 膝 {STALL_KNEE:.3f} N·m")
    print("=" * 76)

    results, logs = {}, {}
    for key, label, dur, fn, ref_h, win in SCENARIOS:
        targets0, _ = fn(0.0)
        log, peak, kuse = simulate(model, targets0, ref_h, dur, fn)
        m = metrics(log, peak, model, win, kuse)
        m["label"] = label
        results[key] = m
        logs[key] = log
        print(f"  {label:<9} 高度 {m['height_mean_mm']:>5.1f}±{m['height_std_mm']:<4.1f}mm  "
              f"roll {m['roll_rms_deg']:>4.2f}°  pitch {m['pitch_rms_deg']:>4.2f}°  "
              f"速度 {m['speed_mm_s']:>6.1f}mm/s  航向 {m['yaw_rate_dps']:>+5.1f}°/s  "
              f"膝力矩 {m['torque_knee_nm']:.2f}({m['usage_knee']*100:.0f}%)  跌倒 {'是' if m['fell'] else '否'}")

    json.dump(results, open(OUT / "summary_suite.json", "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)

    # ---------- 转向能力扫描
    sweep = []
    for r in TURN_RATIOS:
        fn = make_turn(r)
        log, peak, kuse = simulate(model, fn(0.0)[0], STANCE, 5.0, fn)
        m = metrics(log, peak, model, None, kuse)
        sweep.append(dict(ratio=r, yaw_rate=m["yaw_rate_dps"], yaw_total=m["yaw_total_deg"],
                          speed=m["speed_mm_s"], lateral=m["lateral_mm"]))
        print(f"  步幅比 {r:.2f}：航向 {m['yaw_total_deg']:+.1f}°（{m['yaw_rate_dps']:+.1f}°/s），"
              f"速度 {m['speed_mm_s']:.1f} mm/s")
    json.dump(sweep, open(OUT / "summary_turn_sweep.json", "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)

    # ---------- 图 50：场景总览
    fig, ax = plt.subplots(2, 2, figsize=(10.2, 7.2))
    a = ax[0, 0]
    for k in ("stand", "crouch", "crawl", "back"):
        a.plot(logs[k][:, 0], logs[k][:, 3] * 1000, lw=1.3, label=results[k]["label"])
    a.set_xlabel("t/s"); a.set_ylabel("机身高度/mm"); a.grid(alpha=.3); a.legend(fontsize=8)
    a.set_title("(a) 机身高度")
    a = ax[0, 1]
    a.plot(logs["crawl"][:, 0], logs["crawl"][:, 4], lw=1.0, color="#c0392b", label="roll")
    a.plot(logs["crawl"][:, 0], logs["crawl"][:, 5], lw=1.0, color="#2e7d32", label="pitch")
    a.set_xlabel("t/s"); a.set_ylabel("姿态/°"); a.grid(alpha=.3); a.legend(fontsize=8)
    a.set_title("(b) 爬行姿态")
    a = ax[1, 0]
    for k, c in (("crawl", "#1f4e79"), ("back", "#e67e22")):
        a.plot(logs[k][:, 0], logs[k][:, 1] * 1000, lw=1.4, color=c, label=results[k]["label"])
        a.plot(logs[k][:, 0], logs[k][:, 2] * 1000, lw=1.0, color=c, ls="--", alpha=.7)
    a.axhline(0, color="k", lw=.6)
    a.set_xlabel("t/s"); a.set_ylabel("位移/mm"); a.grid(alpha=.3); a.legend(fontsize=8)
    a.set_title("(c) 前进/后退位移（实线 x，虚线 y）")
    a = ax[1, 1]
    a.plot(logs["crawl"][:, 0], logs["crawl"][:, 9], lw=1.0, color="#2e7d32", label="膝角 β")
    a.plot(logs["crawl"][:, 0], logs["crawl"][:, 10], lw=1.0, color="#c0392b", label="尾巴")
    a.set_xlabel("t/s"); a.set_ylabel("角度/°"); a.grid(alpha=.3); a.legend(fontsize=8)
    a.set_title("(d) 关节角")
    fig.suptitle("桌宠 V5 整机（13 路舵机）· 场景总览（执行器按真实舵机力矩限幅）", fontsize=12)
    fig.tight_layout(); fig.savefig(OUT / "fig50_场景总览.png", dpi=190); plt.close(fig)

    # ---------- 图 51：转向能力
    fig, ax = plt.subplots(1, 2, figsize=(9.6, 3.8))
    ratios = [s["ratio"] for s in sweep]
    ax[0].plot(ratios, [s["yaw_total"] for s in sweep], "o-", color="#c0392b", lw=1.4)
    ax[0].axhline(0, color="k", lw=.6)
    ax[0].set_xlabel("左右腿步幅比"); ax[0].set_ylabel("5 s 累计航向/°")
    ax[0].set_title("(a) 差动步幅对航向的影响（≈0）")
    ax[0].grid(alpha=.3)
    ax[1].plot(ratios, [s["speed"] for s in sweep], "s-", color="#1f4e79", lw=1.4, label="速度")
    ax[1].plot(ratios, [s["lateral"] for s in sweep], "^-", color="#e67e22", lw=1.2, label="横向位移")
    ax[1].set_xlabel("左右腿步幅比"); ax[1].set_ylabel("mm 或 mm/s")
    ax[1].set_title("(b) 步幅比只改变速度，不改变航向")
    ax[1].grid(alpha=.3); ax[1].legend(fontsize=8)
    fig.suptitle("转向能力验证：无髋外展自由度，差动步幅无法产生偏航", fontsize=11)
    fig.tight_layout(); fig.savefig(OUT / "fig51_转向能力.png", dpi=190); plt.close(fig)

    # ---------- 图 52：动作库
    acts = ("wave", "dance", "sleep", "stretch")
    fig, ax = plt.subplots(2, 2, figsize=(10.2, 6.4), sharex=True)
    for i, k in enumerate(acts):
        a = ax[i // 2, i % 2]
        a.plot(logs[k][:, 0], logs[k][:, 3] * 1000, lw=1.3, color="#1f4e79")
        a.set_ylabel("高度/mm"); a.grid(alpha=.3)
        a.set_title(f"{results[k]['label']}  高度 {results[k]['height_mean_mm']:.0f}mm  "
                    f"roll(峰) {results[k]['roll_max_deg']:.1f}°", fontsize=9)
        a2 = a.twinx()
        a2.plot(logs[k][:, 0], logs[k][:, 9], lw=0.9, color="#c0392b", alpha=.8)
        a2.set_ylabel("膝角 β/°", fontsize=8)
    ax[1, 0].set_xlabel("t/s"); ax[1, 1].set_xlabel("t/s")
    fig.suptitle("动作库：挥爪 / 跳舞 / 睡觉 / 伸懒腰", fontsize=12)
    fig.tight_layout(); fig.savefig(OUT / "fig52_动作库.png", dpi=190); plt.close(fig)

    # ---------- 图 53：力矩
    keys = [k for k, *_ in SCENARIOS]
    fig, ax = plt.subplots(1, 2, figsize=(10.6, 3.9))
    x = np.arange(len(keys))
    ax[0].bar(x - .2, [results[k]["torque_hip_nm"] for k in keys], .4, label="髋峰值", color="#1f4e79")
    ax[0].bar(x + .2, [results[k]["torque_knee_nm"] for k in keys], .4, label="膝峰值", color="#2e7d32")
    ax[0].axhline(STALL_HIP, color="#1f4e79", ls="--", lw=1, label="MG996R 堵转 0.92")
    ax[0].axhline(STALL_KNEE, color="#2e7d32", ls="--", lw=1, label=f"膝 MG90S×2:1 等效 {STALL_KNEE:.2f}")
    ax[0].set_xticks(x); ax[0].set_xticklabels([results[k]["label"] for k in keys], rotation=35, fontsize=8)
    ax[0].set_ylabel("峰值力矩/N·m"); ax[0].grid(alpha=.3, axis="y"); ax[0].legend(fontsize=7)
    ax[0].set_title("(a) 各场景峰值力矩（已按真实舵机限幅）")

    usage = [(results[k]["label"], results[k]["usage_hip"], results[k]["usage_knee"]) for k in keys]
    labels = [u[0] for u in usage]
    ax[1].bar(np.arange(len(usage)) - .2, [u[1] * 100 for u in usage], .4, label="俯仰/MG996R", color="#1f4e79")
    ax[1].bar(np.arange(len(usage)) + .2, [u[2] * 100 for u in usage], .4, label="膝/MG90S(2:1等效)", color="#2e7d32")
    ax[1].axhline(100, color="#c0392b", ls="--", lw=1)
    ax[1].set_xticks(np.arange(len(usage))); ax[1].set_xticklabels(labels, rotation=35, fontsize=8)
    ax[1].set_ylabel("力矩利用率/%"); ax[1].grid(alpha=.3, axis="y"); ax[1].legend(fontsize=8)
    ax[1].set_title("(b) 相对舵机堵转的利用率")
    fig.tight_layout(); fig.savefig(OUT / "fig53_关节力矩.png", dpi=190); plt.close(fig)

    try:
        render_sheet(model)
        print("  图：fig54_姿态拼图.png")
    except Exception as exc:
        print("  渲染跳过：", type(exc).__name__, exc)

    print("-" * 76)
    print("  指标：", OUT / "summary_suite.json")
    print("  扫描：", OUT / "summary_turn_sweep.json")


if __name__ == "__main__":
    main()
