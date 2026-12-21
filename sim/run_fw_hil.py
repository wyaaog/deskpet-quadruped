# -*- coding: utf-8 -*-
"""固件在环：PC 版固件输出的关节指令直接驱动 MuJoCo，复算整机指标"""
import csv
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import mujoco

SIM = Path(__file__).resolve().parent
ROOT = SIM.parent
FW = ROOT / "嵌入式"
sys.path.insert(0, str(SIM))
import run_pet_sim as RPS  # noqa: E402

DUR = 8.0
LEGS = ("FL", "FR", "RL", "RR")


def fw_run():
    exe = FW / "tests" / "build" / "pc_sim.exe"
    if not exe.exists():
        subprocess.run([sys.executable, str(FW / "tests" / "test_pc.py")], check=False)
    out = subprocess.run([str(exe), str(DUR)], capture_output=True, text=True, check=True).stdout
    rows = list(csv.DictReader(out.strip().splitlines()))
    t = np.array([float(r["t"]) for r in rows])
    r = np.array([[float(r[f"r{i}"]) for i in range(4)] for r in rows])
    p = np.array([[float(r[f"p{i}"]) for i in range(4)] for r in rows])
    k = np.array([[float(r[f"k{i}"]) for i in range(4)] for r in rows])
    tail = np.array([float(r["tail"]) for r in rows])
    return t, r, p, k, tail


def main():
    t, r, p, k, tail = fw_run()
    model = mujoco.MjModel.from_xml_path(str(SIM / "pet" / "pet_v5.xml"))
    data = mujoco.MjData(model)
    RPS.set_pose(model, data)

    ids_r = [model.actuator("r_" + n).id for n in LEGS]
    ids_p = [model.actuator("p_" + n).id for n in LEGS]
    ids_k = [model.actuator("k_" + n).id for n in LEGS]
    id_t = model.actuator("tail").id

    rows = []
    for i in range(int(DUR / model.opt.timestep)):
        now = i * model.opt.timestep
        ctrl = np.zeros(model.nu)
        for j in range(4):
            ctrl[ids_r[j]] = np.interp(now, t, r[:, j])
            ctrl[ids_p[j]] = np.interp(now, t, p[:, j])
            ctrl[ids_k[j]] = np.interp(now, t, k[:, j])
        ctrl[id_t] = np.interp(now, t, tail)
        data.ctrl[:] = ctrl
        RPS.BM.apply_knee_model(model, data)
        mujoco.mj_step(model, data)
        if i % 10 == 0:
            w, x, y, z = data.qpos[3:7]
            roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
            pitch = math.degrees(math.asin(max(-1, min(1, 2 * (w * y - z * x)))))
            rows.append([now, data.qpos[0], data.qpos[1], data.qpos[2], roll, pitch])

    a = np.array(rows)
    m = a[:, 0] >= 1.5
    h = a[m, 3] * 1000.0
    speed = (a[-1, 1] - a[np.argmin(np.abs(a[:, 0] - 1.5)), 1]) * 1000.0 / (a[-1, 0] - 1.5)
    print(f"  高度 {h.mean():.1f} ± {h.std():.1f} mm")
    print(f"  roll {np.sqrt(np.mean(a[m, 4] ** 2)):.2f}°  pitch {np.sqrt(np.mean(a[m, 5] ** 2)):.2f}°")
    print(f"  速度 {speed:.1f} mm/s  横向 {abs(a[-1, 2] - a[np.argmin(np.abs(a[:, 0] - 1.5)), 2]) * 1000:.1f} mm")
    ok = h.mean() > 95 and np.sqrt(np.mean(a[m, 4] ** 2)) < 5 and speed > 30
    print("结果：", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
