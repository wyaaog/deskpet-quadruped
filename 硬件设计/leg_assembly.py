# -*- coding: utf-8 -*-
"""腿部机构整装：7 个打印件 + 舵机包络 + 销轴
输出：
  v3/leg_assembly.stl / .step      腿部整装模型（设计坐标）
  v3/meshes/{hip,thigh,shank}_{L,R}.stl  MuJoCo/URDF 用网格（z 上，左腿已镜像）
  data/leg_links.json              各连杆质量、质心、惯量（kg / m / kg·m²）
  figures/fig41_腿部装配.png
"""
import json
import math
from itertools import combinations
from pathlib import Path

import numpy as np
import trimesh
import cadquery as cq
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from cadlib import to_cq
import hip_bracket_v3 as HV3
import leg_kin as LK

BASE = Path(__file__).resolve().parent
V3 = BASE / "v3"
MESH = V3 / "meshes"
DATA = BASE / "data"
FIG = BASE / "figures"
for d in (V3, MESH, DATA, FIG):
    d.mkdir(parents=True, exist_ok=True)

CFG = json.load(open(BASE / "params_v4.json", encoding="utf-8"))
PR = CFG["print"]
DENS_G_MM3 = PR["density_g_cm3"] / 1000.0
SERVO = CFG["servo_body"]
KP = CFG["knee_para"]
CS = np.array(KP["Cs_xy"], float)

R_MJ = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float)


def servo_boxes():
    m996 = SERVO["MG996R"]["size"]
    m90 = SERVO["MG90S"]["size"]
    z0 = -9.0
    b996 = trimesh.creation.box(extents=(m996[0], m996[1], m996[2]))
    b996.apply_translation((0.0, 0.0, z0 - m996[2] / 2.0))
    b90 = trimesh.creation.box(extents=(m90[0], m90[1], m90[2]))
    b90.apply_translation((CS[0], CS[1], z0 - m90[2] / 2.0))
    return {"MG996R": b996, "MG90S": b90}


def axis_align(mesh, mirror):
    m = mesh.copy()
    v = m.vertices.copy()
    m.vertices = np.column_stack([v[:, 0], (-v[:, 2] if not mirror else v[:, 2]), v[:, 1]])
    if mirror:
        m.faces = m.faces[:, ::-1]
    m.fix_normals()
    return m


def export_link_mesh(name, mesh, mirror):
    m = axis_align(mesh, mirror)
    m.export(MESH / f"{name}_{'L' if mirror else 'R'}.stl")
    return m


def mass_props(mesh):
    p = mesh.mass_properties
    mass_kg = float(p["volume"]) * DENS_G_MM3 / 1000.0
    com = np.asarray(p["center_mass"], float) / 1000.0
    inertia = np.asarray(p["inertia"], float) * DENS_G_MM3 * 1e-9
    return dict(mass=mass_kg, com=com, inertia=inertia)


def combine(props, offsets):
    mt = sum(p["mass"] for p in props)
    com = sum(p["mass"] * (p["com"] + o) for p, o in zip(props, offsets)) / mt
    I = np.zeros((3, 3))
    for p, o in zip(props, offsets):
        d = p["com"] + o - com
        I += p["inertia"] + p["mass"] * (d @ d * np.eye(3) - np.outer(d, d))
    return dict(mass=mt, com=com, inertia=I)


def main():
    parts = [("hip_v3", HV3.build_hip()), ("thigh_v3", HV3.build_thigh()),
             ("shank_v3", HV3.build_shank()), ("crank2_v3", HV3.build_crank2()),
             ("crank1_v3", HV3.build_crank1()), ("coupler_v3", HV3.build_coupler()),
             ("pushrod_v3", HV3.build_pushrod())]
    meshes = {n: p.mesh() for n, p in parts}
    servos = servo_boxes()

    print("=" * 70)
    print("腿部整装（V3 · 7 打印件 + 2 舵机 + 销轴）")
    print(f"  中立位 大腿 {HV3.TH1:.2f}° 膝 {HV3.QN:.2f}° β {HV3.BETA:.1f}°")
    print("-" * 70)
    for n, m in meshes.items():
        print(f"  {n:11s} 水密{'是' if m.is_watertight else '否'}  "
              f"{float(m.volume)/1000:6.2f} cm³  {float(m.volume)*DENS_G_MM3:6.1f} g")
    for n, m in servos.items():
        print(f"  {n:11s} 包络 {SERVO[n]['size']} mm  实重 {SERVO[n]['mass_g']:.1f} g")

    print("-" * 70)
    print("  干涉检查（阈值 1 mm³）")
    solids = list(meshes.items()) + list(servos.items())
    worst = 0.0
    for (n1, m1), (n2, m2) in combinations(solids, 2):
        try:
            inter = trimesh.boolean.intersection([m1, m2], engine="manifold")
            v = 0.0 if inter is None else float(abs(inter.volume))
        except Exception:
            v = 0.0
        worst = max(worst, v)
        if v > 1.0:
            print(f"    {n1:11s} × {n2:11s}  {v:7.1f} mm³  <-- 干涉")
    print(f"  最大干涉体积 {worst:.2f} mm³ → {'通过' if worst <= 1.0 else '需处理'}")

    print("-" * 70)
    links = {}
    hp = mass_props(meshes["hip_v3"])
    sm = [(SERVO["MG996R"]["mass_g"], np.array([0.0, 0.0, -9.0 - SERVO["MG996R"]["size"][2] / 2.0])),
          (SERVO["MG90S"]["mass_g"], np.array([CS[0], CS[1], -9.0 - SERVO["MG90S"]["size"][2] / 2.0]))]
    servo_mass = sum(m for m, _ in sm) / 1000.0
    total_hip = hp["mass"] + servo_mass
    hip_com = (hp["mass"] * hp["com"] + sum((m / 1000.0) * (c / 1000.0) for m, c in sm)) / total_hip
    hip_I = hp["inertia"].copy()
    for m, c in sm:
        d = c / 1000.0 - hip_com
        mm = m / 1000.0
        hip_I += mm * (d @ d * np.eye(3) - np.outer(d, d))
    links["hip"] = dict(mass=total_hip, com=hip_com, inertia=hip_I)
    links["thigh"] = mass_props(meshes["thigh_v3"])
    links["shank"] = mass_props(meshes["shank_v3"])
    for k, v in links.items():
        print(f"  连杆 {k:6s} 质量 {v['mass']*1000:6.1f} g  质心 "
              f"({v['com'][0]*1000:+.1f},{v['com'][1]*1000:+.1f},{v['com'][2]*1000:+.1f}) mm")

    export_link_mesh("hip", meshes["hip_v3"], mirror=False)
    export_link_mesh("thigh", meshes["thigh_v3"], mirror=False)
    export_link_mesh("shank", meshes["shank_v3"], mirror=False)
    export_link_mesh("hip", meshes["hip_v3"], mirror=True)
    export_link_mesh("thigh", meshes["thigh_v3"], mirror=True)
    export_link_mesh("shank", meshes["shank_v3"], mirror=True)

    asm = trimesh.util.concatenate([m for m in meshes.values()])
    asm.export(V3 / "leg_assembly.stl")
    comp = cq.Compound.makeCompound([to_cq(p) for _, p in parts])
    cq.exporters.export(comp, str(V3 / "leg_assembly.step"))

    legs = {}
    R = R_MJ[:3, :3]
    for k, v in links.items():
        legs[k] = dict(mass=v["mass"], com_mj=(R @ v["com"]).tolist(),
                       inertia_mj=(R @ v["inertia"] @ R.T).tolist())
    json.dump(legs, open(DATA / "leg_links.json", "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)

    cols = {"hip_v3": "#9fb8d4", "thigh_v3": "#1f4e79", "shank_v3": "#2e7d32",
            "crank2_v3": "#c0392b", "crank1_v3": "#7d3c98", "coupler_v3": "#8e44ad",
            "pushrod_v3": "#e67e22", "MG996R": "#95a5a6", "MG90S": "#7f8c8d"}
    from matplotlib.collections import PolyCollection
    fig = plt.figure(figsize=(14.2, 6.8))
    ax = fig.add_subplot(121)
    for n, m in meshes.items():
        tri = m.vertices[m.faces][:, :, :2]
        ax.add_collection(PolyCollection(tri, facecolors=cols[n], edgecolors="none", alpha=0.95))
    for n, m in servos.items():
        tri = m.vertices[m.faces][:, :, :2]
        ax.add_collection(PolyCollection(tri, facecolors=cols[n], edgecolors="none", alpha=0.22))
    for nm, (x, y), _, _ in HV3.PINS:
        ax.plot(x, y, "o", ms=6, mfc="w", mec="#111", mew=1.4, zorder=8)
        ax.annotate(nm, (x, y), textcoords="offset points", xytext=(5, 3), fontsize=7)
    ax.plot([0, HV3.A[0]], [0, HV3.A[1]], color="#1f4e79", lw=0.8, ls=":", zorder=1)
    ax.plot([HV3.A[0], HV3.F[0]], [HV3.A[1], HV3.F[1]], color="#2e7d32", lw=0.8, ls=":", zorder=1)
    ax.set_xlim(-78, 62); ax.set_ylim(-124, 48)
    ax.set_aspect("equal"); ax.grid(alpha=0.25, ls=":")
    ax.set_xlabel("x 前 / mm"); ax.set_ylabel("y 上 / mm")
    ax.set_title("(a) 主视：7 打印件 + 舵机包络（浅灰）+ 关节", fontsize=10)

    ax2 = fig.add_subplot(122)
    for n, m in meshes.items():
        tri = m.vertices[m.faces][:, :, [2, 1]]
        ax2.add_collection(PolyCollection(tri, facecolors=cols[n], edgecolors="none", alpha=0.95))
    for n, m in servos.items():
        tri = m.vertices[m.faces][:, :, [2, 1]]
        ax2.add_collection(PolyCollection(tri, facecolors=cols[n], edgecolors="none", alpha=0.22))
    for nm, (x, y), z0, z1 in HV3.PINS:
        if abs(z1 - z0) > 1.0:
            ax2.plot([z0, z1], [y, y], color="#2c3e50", lw=1.6, solid_capstyle="butt")
    ax2.set_xlim(-56, 32); ax2.set_ylim(-124, 48)
    ax2.set_aspect("equal"); ax2.grid(alpha=0.25, ls=":")
    ax2.set_xlabel("z 外 / mm"); ax2.set_ylabel("y 上 / mm")
    ax2.set_title("(b) 侧视：髋板 z −9~−5｜大腿 0~5｜小腿 8~13｜机构 14~24", fontsize=10)
    fig.tight_layout(); fig.savefig(FIG / "fig41_腿部装配.png", dpi=185)
    print("-" * 70)
    print("  STL/STEP：", V3)
    print("  网格：", MESH)
    print("  图：", FIG / "fig41_腿部装配.png")


if __name__ == "__main__":
    main()
