# -*- coding: utf-8 -*-
"""模型真实化：舵机一阶延迟/死区/齿隙 + 足端摩擦随机化 + 蒙特卡洛

用同一个 V5 MuJoCo 模型，在 50 Hz 舵机更新下比较：
  理想执行器 vs 有延迟/死区/齿隙的执行器
并扫摩擦系数，统计跌倒率、速度、roll/pitch。

输出：sim/realism/out/realism.json、fig_realism.png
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

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))
sys.path.insert(0, str(SIM.parent / "硬件设计"))

import leg_kin as LK  # noqa: E402
import run_sim_suite as RSS  # noqa: E402

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
OUT = Path(__file__).resolve().parent / "out"
OUT.mkdir(exist_ok=True)

MODEL_PATH = SIM / "pet" / "pet_v5.xml"
LEGS = RSS.LEGS
H = RSS.STANCE
DUR = 8.0
CTRL_HZ = 50.0
LOG_DT = 0.02


N_CH = 13   # 4 roll + 4 pitch + 4 knee + 1 tail


class ServoModel:
    def __init__(self, tau=0.0, deadband_deg=0.0, backlash_deg=0.0):
        self.tau = tau
        self.db = math.radians(deadband_deg)
        self.bl = math.radians(backlash_deg)
        self.out = np.zeros(N_CH)
        self.cmd = np.zeros(N_CH)

    def step(self, target, dt):
        for i in range(N_CH):
            t = target[i]
            # 齿隙：输出轴在 ±bl/2 内不带动负载
            if t > self.out[i] + self.bl / 2:
                self.out[i] = t - self.bl / 2
            elif t < self.out[i] - self.bl / 2:
                self.out[i] = t + self.bl / 2
            # 死区：目标与当前差太小则不动
            if abs(self.out[i] - self.cmd[i]) < self.db:
                continue
            # 一阶延迟
            if self.tau > 1e-6:
                self.cmd[i] += (self.out[i] - self.cmd[i]) * min(1.0, dt / self.tau)
            else:
                self.cmd[i] = self.out[i]
        return self.cmd


def set_friction(model, mu):
    for name in ["floor"] + [f"foot_{n}" for n in LEGS]:
        gid = model.geom(name).id
        model.geom_friction[gid] = [mu, 0.02, 0.001]


def simulate(tau, deadband, backlash, mu, seed=0):
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    set_friction(model, mu)
    data = mujoco.MjData(model)
    targets0 = {n: (0.0, -H) for n in LEGS}
    RSS.init_pose(model, data, targets0, H)

    servo = ServoModel(tau, deadband, backlash)
    n_ctrl = int(1.0 / CTRL_HZ / model.opt.timestep)
    stride = max(1, int(LOG_DT / model.opt.timestep))
    rows = []
    ctrl_t = 0.0
    for i in range(int(DUR / model.opt.timestep)):
        t = i * model.opt.timestep
        if i % n_ctrl == 0:
            target = np.zeros(N_CH)
            for j, n in enumerate(LEGS):
                x, z, _ = LK.foot_target_stance(n, t, H)
                q1, q2 = RSS.qpos_of(*LK.ik_m(x, z))
                target[4 + j] = q1
                target[8 + j] = q2
            target[12] = math.radians(
                LK.CFG["tail"]["sweep_deg"]) * math.sin(2 * math.pi * LK.CFG["tail"]["freq_hz"] * t)
            cmd = servo.step(target, 1.0 / CTRL_HZ)
            for j, n in enumerate(LEGS):
                data.ctrl[model.actuator("r_" + n).id] = cmd[j]
                data.ctrl[model.actuator("p_" + n).id] = cmd[4 + j]
                data.ctrl[model.actuator("k_" + n).id] = cmd[8 + j]
            data.ctrl[model.actuator("tail").id] = cmd[12]
            ctrl_t = t
        RSS.BM.apply_knee_model(model, data)
        mujoco.mj_step(model, data)
        if i % stride == 0:
            roll, pitch, _ = RSS.euler_deg(data.qpos[3:7])
            rows.append([t, data.qpos[0], data.qpos[1], data.qpos[2], roll, pitch])
    log = np.array(rows)
    seg = log[int(len(log) * 0.4):]
    dt = seg[-1, 0] - seg[0, 0]
    speed = math.hypot(seg[-1, 1] - seg[0, 1], seg[-1, 2] - seg[0, 2]) * 1000 / dt
    fell = bool(seg[:, 3].min() < 0.06 or np.abs(seg[:, 4]).max() > 50)
    return dict(
        tau=tau, deadband_deg=deadband, backlash_deg=backlash, mu=mu,
        speed_mm_s=round(speed, 1),
        height_mean_mm=round(float(seg[:, 3].mean() * 1000), 1),
        height_std_mm=round(float(seg[:, 3].std() * 1000), 1),
        roll_rms_deg=round(float(np.sqrt(np.mean(seg[:, 4] ** 2))), 2),
        roll_max_deg=round(float(np.abs(seg[:, 4]).max()), 2),
        pitch_rms_deg=round(float(np.sqrt(np.mean(seg[:, 5] ** 2))), 2),
        fell=fell,
    ), log


def main():
    rng = np.random.default_rng(20261126)
    configs = []
    for tau in (0.0, 0.03, 0.06, 0.10, 0.15):
        for mu in (0.5, 0.7, 0.9):
            configs.append(dict(tau=tau, deadband=0.0, backlash=0.0, mu=mu))
    for _ in range(12):
        configs.append(dict(tau=float(rng.uniform(0.0, 0.15)),
                            deadband=float(rng.uniform(0.0, 2.0)),
                            backlash=float(rng.uniform(0.0, 2.0)),
                            mu=float(rng.uniform(0.5, 1.0))))

    results = []
    logs = {}
    for k, c in enumerate(configs):
        r, log = simulate(c["tau"], c["deadband"], c["backlash"], c["mu"], seed=k)
        r["id"] = k
        results.append(r)
        if k == 0:
            logs["ideal"] = log
        if c["tau"] > 0.05 and "lagged" not in logs:
            logs["lagged"] = log
        print(f"[{k + 1:02d}/{len(configs)}] tau={c['tau']:.2f}s db={c['deadband']:.1f}° "
              f"bl={c['backlash']:.1f}° mu={c['mu']:.2f}  "
              f"v={r['speed_mm_s']:5.1f}mm/s roll={r['roll_rms_deg']:.2f}°  "
              f"{'跌倒' if r['fell'] else 'OK'}")

    fall = sum(1 for r in results if r["fell"])
    summary = dict(
        trials=len(results), falls=fall, success_pct=round(100 * (1 - fall / len(results)), 1),
        speed_mean=round(float(np.mean([r["speed_mm_s"] for r in results])), 1),
        roll_rms_mean=round(float(np.mean([r["roll_rms_deg"] for r in results])), 2),
        results=results,
    )
    json.dump(summary, open(OUT / "realism.json", "w", encoding="utf-8"), ensure_ascii=False, indent=2)

    # 按 tau 分箱统计成功率与 roll
    taus = sorted(set(r["tau"] for r in results))
    bins = [0.0, 0.03, 0.06, 0.10, 0.15]
    labels = ["0-3", "3-6", "6-10", "10-15"]
    succ, rolls = [], []
    for lo, hi in zip(bins[:-1], bins[1:]):
        group = [r for r in results if lo <= r["tau"] < hi] if hi > 0 else [r for r in results if r["tau"] == 0]
        succ.append(100 * (1 - sum(1 for r in group if r["fell"]) / max(1, len(group))))
        rolls.append(np.mean([r["roll_rms_deg"] for r in group]) if group else 0)

    fig, ax = plt.subplots(1, 3, figsize=(13.2, 4.0))
    ax[0].bar(labels, succ, color="#1f4e79")
    ax[0].set_xlabel("舵机时间常数 τ / ms"); ax[0].set_ylabel("成功率 / %")
    ax[0].set_ylim(0, 105); ax[0].set_title("(a) 延迟 vs 成功率")
    ax[0].grid(alpha=.3, axis="y")
    for i, v in enumerate(succ):
        ax[0].text(i, v + 1, f"{v:.0f}%", ha="center", fontsize=8)

    ax[1].bar(labels, rolls, color="#e67e22")
    ax[1].set_xlabel("舵机时间常数 τ / ms"); ax[1].set_ylabel("roll RMS / °")
    ax[1].set_title("(b) 延迟 vs 姿态")
    ax[1].grid(alpha=.3, axis="y")

    for key, color, label in (("ideal", "#1f4e79", "理想执行器"),
                              ("lagged", "#c0392b", "有延迟/齿隙")):
        if key in logs:
            log = logs[key]
            ax[2].plot(log[:, 0], log[:, 4], lw=1.0, color=color, label=label)
    ax[2].axhline(0, color="k", lw=0.6)
    ax[2].set_xlabel("t / s"); ax[2].set_ylabel("roll / °")
    ax[2].set_title("(c) 典型 roll 轨迹")
    ax[2].grid(alpha=.3); ax[2].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "fig_realism.png", dpi=190)
    plt.close(fig)

    print("=" * 72)
    print(f"模型真实化：{len(results)} 组，跌倒 {fall} 组，成功率 {summary['success_pct']}%")
    print(f"  平均速度 {summary['speed_mean']} mm/s，平均 roll RMS {summary['roll_rms_mean']}°")
    print(f"  指标：{OUT / 'realism.json'}")
    print(f"  图：{OUT / 'fig_realism.png'}")


if __name__ == "__main__":
    main()
