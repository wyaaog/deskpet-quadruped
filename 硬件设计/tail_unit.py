# -*- coding: utf-8 -*-
"""尾座（电机横放、轴竖直）+ 上翘 45° 尾臂"""
import json
import math
from pathlib import Path

import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches

BASE = Path(__file__).resolve().parent
V3 = BASE / "v3"
CFG = json.load(open(BASE / "params_v4.json", encoding="utf-8"))
T, B, PR = CFG["tail"], CFG["body"], CFG["print"]
RHO = PR["density_g_cm3"]

P = np.array([T["mount_x_mm"], 0.0, T["axis_height_mm"]])
RISE = math.radians(T["plane_tilt_deg"])
D = np.array([-math.cos(RISE), 0.0, math.sin(RISE)])
L, SWEEP = T["length_mm"], math.radians(T["sweep_deg"])
AX, AY = T["arm_section_mm"]

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = min(x0, x1), max(x0, x1)
    y0, y1 = min(y0, y1), max(y0, y1)
    z0, z1 = min(z0, z1), max(z0, z1)
    m = trimesh.creation.box(extents=(x1 - x0, y1 - y0, z1 - z0))
    m.apply_translation(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
    return m


def cyl(r, h, c, axis=(0, 0, 1)):
    m = trimesh.creation.cylinder(radius=r, height=h, sections=64)
    m.apply_transform(trimesh.geometry.align_vectors([0, 0, 1], axis))
    m.apply_translation(c)
    return m


def rbox(ext, c, ang):
    m = trimesh.creation.box(extents=ext)
    m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(ang), [0, 1, 0]))
    m.apply_translation(c)
    return m


def rodrigues(v, axis, ang):
    axis = axis / np.linalg.norm(axis)
    return v * math.cos(ang) + np.cross(axis, v) * math.sin(ang) + axis * np.dot(axis, v) * (1 - math.cos(ang))


def build_pod():
    """V5 尾座托板
    修正三点：
      1) 取消压耳（原压耳穿过上层机身后壁，三者重叠）
      2) 前端 x -70~-61 伸到底盘下方，2×M3 从下往上拧进底盘（Ø6×2.5 沉台）
      3) 舵机让位/围裙内腔加宽到 22.8+2×0.8，舵机不再蹭板与围裙
    """
    plate = box(-104.0, -61.0, -14.0, 14.0, -4.0, 0.0)
    # 舵机让位（MG90S 22.8 × 12.2 穿过托板）
    plate = trimesh.boolean.difference(
        [plate, box(-96.2, -72.2, -6.8, 6.8, -5.0, 1.0)], engine="manifold")
    # 托板下 1.5mm 围裙（内腔 x -97~-71.6，z -22 ~ -3 与托板融合）
    walls = [box(-98.5, -97.0, -10.5, 10.5, -22.0, -3.0),
             box(-71.6, -70.1, -10.5, 10.5, -22.0, -3.0),
             box(-97.0, -71.6, -10.5, -9.0, -22.0, -3.0),
             box(-97.0, -71.6, 9.0, 10.5, -22.0, -3.0)]
    plate = trimesh.boolean.union([plate] + walls, engine="manifold")
    # 前端 2×M3（从底盘下方拧入，沉台 Ø6×2.5）
    for sy in (-1, 1):
        plate = trimesh.boolean.difference(
            [plate, cyl(1.7, 6, (-66.0, sy * 8.5, -2.0), (0, 0, 1))], engine="manifold")
        plate = trimesh.boolean.difference(
            [plate, cyl(3.0, 2.5, (-66.0, sy * 8.5, -2.75), (0, 0, 1))], engine="manifold")
    # 舵机轴孔
    plate = trimesh.boolean.difference(
        [plate, cyl(3.6, 6, (-84.0, 0.0, -2.0), (0, 0, 1))], engine="manifold")
    # 舵机两侧 M3 固定孔
    for sy in (-1, 1):
        plate = trimesh.boolean.difference(
            [plate, cyl(1.6, 6, (-84.0, sy * 7.0, -2.0), (0, 0, 1))], engine="manifold")
    return plate


def build_arm():
    hub = cyl(6.0, 6.0, (P[0], 0, 3.0))
    ang = 180.0 + math.degrees(RISE)      # 绕 y 转 225°：长轴指向后上方 (-x, +z)
    mid = P + np.array([0, 0, 3.0]) + (L / 2) * D
    beam = rbox((L, AX, AY), mid, ang)
    tip = rbox((10, 16, 5), P + np.array([0, 0, 3.0]) + L * D, ang)
    return trimesh.boolean.union([hub, beam, tip])


def export_step(pod, arm):
    import cadquery as cq

    def box_s(x0, x1, y0, y1, z0, z1):
        return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))

    def cyl_s(r, z0, z1, cx, cy, axis="z", a0=0.0, cz=0.0):
        if axis == "z":
            return cq.Solid.makeCylinder(r, z1 - z0, cq.Vector(cx, cy, z0), cq.Vector(0, 0, 1))
        return cq.Solid.makeCylinder(r, z1 - z0, cq.Vector(a0, cy, cz), cq.Vector(1, 0, 0))

    # 尾座（V5 托板式）布尔较多，STEP 省略，仅导出 STL
    hub = cyl_s(6.0, 0, 6, P[0], 0)
    ang = 180.0 + math.degrees(RISE)
    mid = P + np.array([0, 0, 3.0]) + (L / 2) * D
    beam = cq.Solid.makeBox(L, AX, AY, cq.Vector(-L / 2, -AX / 2, -AY / 2))
    beam = beam.rotate((0, 0, 0), (0, 1, 0), ang).translate(cq.Vector(*mid))
    tip = cq.Solid.makeBox(10, 16, 5, cq.Vector(-5, -8, -2.5))
    tip = tip.rotate((0, 0, 0), (0, 1, 0), ang).translate(cq.Vector(*(P + np.array([0, 0, 3.0]) + L * D)))
    a = hub.fuse(beam).fuse(tip)
    cq.exporters.export(a.clean(), str(V3 / "tail_arm.step"))
    for n, s, m in (("tail_arm", a, arm),):
        err = abs(float(s.Volume()) - float(m.volume)) / float(m.volume) * 100
        print(f"  {n}.step 体积校验偏差 {err:.2f}%  {'OK' if err < 1.0 else '超差'}")


def main():
    pod, arm = build_pod(), build_arm()
    V3.mkdir(exist_ok=True)
    out = {}
    for n, m in (("tail_pod", pod), ("tail_arm", arm)):
        m.export(V3 / (n + ".stl"))
        g = float(m.volume) / 1000 * RHO
        out[n] = {"mass_g": round(g, 1), "com": [round(float(c), 1) for c in m.centroid],
                  "watertight": bool(m.is_watertight),
                  "bbox": [[round(float(v), 1) for v in m.bounds[i]] for i in (0, 1)]}
        print(f"  {n:9s} {float(m.volume) / 1000:6.2f}cm³ {g:5.1f}g  水密{'是' if m.is_watertight else '否'}"
              f"  x{out[n]['bbox'][0][0]:.0f}~{out[n]['bbox'][1][0]:.0f} z{out[n]['bbox'][0][2]:.0f}~{out[n]['bbox'][1][2]:.0f}")
    shells = [trimesh.load(BASE / "body" / "body_upper.stl", force="mesh")]
    for n, m in (("尾座", pod), ("尾臂", arm)):
        try:
            iv_ = max(float(trimesh.boolean.intersection([m, s], engine="manifold").volume)
                      for s in shells) / 1000.0
            print(f"  {n}/上壳干涉：{'0 mm³' if iv_ < 1e-3 else f'{iv_:.3f} cm³'}")
        except Exception as e:
            print(f"  {n}/上壳干涉：跳过（{e}）")
    (BASE / "data" / "tail_unit.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    export_step(pod, arm)

    sweep = [P + np.array([0, 0, 3.0]) + L * rodrigues(D, np.array([0, 0, 1]), SWEEP * k / 6) for k in range(-6, 7)]
    fig, (a, b) = plt.subplots(1, 2, figsize=(13, 5.6))
    CX, Z0 = B["length"] / 2, B["mount_from_hip_mm"]
    a.add_patch(mpatches.Rectangle((-CX, Z0), B["length"], B["height"], fc="#e8d27a", ec="#8a7420"))
    a.add_patch(mpatches.Rectangle((P[0] - 26, -14), 26, 14, fc="#8d6e63", ec="#5d4037"))
    a.plot([P[0] - 26, -78], [-11, -11], color="#5d4037", lw=0)
    for ang, ls, lw, al in ((0, "-", 5, 1.0), (SWEEP, "--", 2.4, 0.55), (-SWEEP, "--", 2.4, 0.55)):
        q = P + np.array([0, 0, 3.0]) + L * rodrigues(D, np.array([0, 0, 1]), ang)
        a.plot([P[0], q[0]], [3, q[2]], ls, color="#c0392b", lw=lw, alpha=al, solid_capstyle="round")
        a.add_patch(plt.Circle((q[0], q[2]), 5, fc="#c0392b", alpha=al))
    a.plot([q[0] for q in sweep], [q[2] for q in sweep], ":", color="#7f8c8d", lw=1)
    a.plot(P[0], 0, "o", ms=6, mfc="w", mec="#1f4e79", mew=1.6)
    a.annotate("舵机轴竖直（横放）", (P[0] - 24, 2), fontsize=8, color="#1f4e79")
    a.set_aspect("equal"); a.grid(alpha=0.22, ls=":"); a.set_xlim(-160, 30); a.set_ylim(-40, 70)
    a.set_xlabel("x 前 / mm"); a.set_ylabel("z 上 / mm")
    a.set_title("(a) 侧视：横放舵机 + 45° 上翘尾臂", fontsize=10)

    b.add_patch(mpatches.Rectangle((-B["width"] / 2, Z0), B["width"], B["height"], fc="#e8d27a", ec="#8a7420", alpha=0.7))
    b.add_patch(mpatches.Rectangle((P[0] - 26, -14), 26, 14, fc="#8d6e63", ec="#5d4037"))
    b.plot([q[1] for q in sweep], [q[2] for q in sweep], "-o", ms=2, lw=1.4, color="#c0392b")
    b.set_aspect("equal"); b.grid(alpha=0.22, ls=":"); b.set_xlim(-75, 75); b.set_ylim(-40, 65)
    b.set_xlabel("y 左 / mm"); b.set_ylabel("z 上 / mm")
    b.set_title("(b) 后视：绕竖直轴摆 ±35°，尖端沿圆周", fontsize=10)
    fig.tight_layout(); fig.savefig(BASE / "figures" / "fig46_尾座尾臂.png", dpi=180)
    print("  图：figures/fig46_尾座尾臂.png")


if __name__ == "__main__":
    main()
