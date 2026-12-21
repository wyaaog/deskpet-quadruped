# -*- coding: utf-8 -*-
"""MuJoCo 整机步态动画：渲染一个完整步态周期的 GIF
输出：sim/pet/pet_gait.gif
"""
import math
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

BASE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(BASE / "硬件设计"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import build_pet_model as BM  # noqa: E402
import leg_kin as LK  # noqa: E402
import run_pet_sim as RS  # noqa: E402

OUT = Path(__file__).resolve().parent / "pet"
OUT.mkdir(exist_ok=True)
FRAMES, FPS = 40, 16


def main():
    model = mujoco.MjModel.from_xml_path(str(BM.build_mjcf()))
    data = mujoco.MjData(model)
    RS.set_pose(model, data, t0=0.0)
    RS.run(model, data, 2.0)

    amp = math.radians(LK.CFG["tail"]["sweep_deg"])
    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.distance = 0.70
    cam.elevation = -20
    cam.azimuth = 105
    renderer = mujoco.Renderer(model, 400, 300)

    frames = []
    step = model.opt.timestep
    per = max(1, int(round(1.0 / FPS / step)))
    t0 = 2.0
    for k in range(FRAMES):
        for i in range(per):
            t = t0 + k * per * step + i * step
            ctrl = np.zeros(model.nu)
            for n in LK.LEGS:
                x, z, _ = LK.foot_target_stance(n, t, RS.STANCE)
                q1, q2 = RS.qpos_of(*LK.ik_m(x, z))
                ctrl[model.actuator("p_" + n).id] = q1
                ctrl[model.actuator("k_" + n).id] = q2
            ctrl[model.actuator("tail").id] = amp * math.sin(2 * math.pi * LK.CFG["tail"]["freq_hz"] * t)
            data.ctrl[:] = ctrl
            BM.apply_knee_model(model, data)
            mujoco.mj_step(model, data)
        cam.lookat[:] = [data.qpos[0], data.qpos[1], data.qpos[2] + 0.02]
        renderer.update_scene(data, camera=cam)
        frames.append(Image.fromarray(renderer.render()).resize((400, 300), Image.LANCZOS))

    gif = OUT / "pet_gait.gif"
    frames[0].save(gif, save_all=True, append_images=frames[1:], duration=int(1000 / FPS),
                   loop=0, optimize=True)
    print(f"步态动画：{gif}（{gif.stat().st_size / 1024:.0f} KB，{FRAMES} 帧 @ {FPS} fps）")


if __name__ == "__main__":
    main()
