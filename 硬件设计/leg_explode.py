# -*- coding: utf-8 -*-
"""腿部结构 3D 打印爆炸图（含髋外展：7 打印件 + 外展摇架 + 3 舵机 + 销轴）
每个零件沿叠层方向平移到独立站位，配气球编号 + 零件表。
输出：figures/fig59_腿部爆炸图.png
"""
from pathlib import Path

import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

import hip_bracket_v3 as HV3
from leg_assembly import servo_boxes

BASE = Path(__file__).resolve().parent
FIG = BASE / "figures"
FIG.mkdir(exist_ok=True)

BUILD = {
    "hip": HV3.build_hip, "thigh": HV3.build_thigh, "shank": HV3.build_shank,
    "crank2": HV3.build_crank2, "crank1": HV3.build_crank1,
    "coupler": HV3.build_coupler, "pushrod": HV3.build_pushrod,
}
COLOR = {"MG92B": "#2e7d32", "yoke": "#5b8fa8", "hip": "#9fb8d4", "MG996R": "#7f8c8d",
         "MG90S": "#95a5a6", "thigh": "#1f4e79", "shank": "#2e9e57", "crank2": "#c0392b",
         "crank1": "#7d3c98", "coupler": "#8e44ad", "pushrod": "#e67e22"}
ORDER = ["MG92B", "yoke", "hip", "MG996R", "MG90S", "thigh", "shank",
         "crank2", "crank1", "coupler", "pushrod"]
NUM = {k: i + 1 for i, k in enumerate(ORDER)}
NAME = {"MG92B": "MG92B 外展舵机", "yoke": "外展臂（新件）", "hip": "髋座",
        "MG996R": "MG996R 俯仰舵机", "MG90S": "MG90S 膝舵机", "thigh": "大腿",
        "shank": "小腿", "crank2": "曲柄 2", "crank1": "曲柄 1",
        "coupler": "连杆", "pushrod": "推杆"}


def roll_servo():
    b = trimesh.creation.box((28.5, 22.8, 12.2))
    b.apply_translation((0, 0, -19.1))
    return b


def yoke():
    b = trimesh.creation.box((24, 12, 12))
    b.apply_translation((12, 0, 0))
    return b


meshes = {k: f().mesh() for k, f in BUILD.items()}
meshes["yoke"] = yoke()
servos = servo_boxes()
servos["MG92B"] = roll_servo()


def geom(key):
    return meshes.get(key) or servos.get(key)


# 站位
STEP = 30.0
place = {}
for i, key in enumerate(ORDER):
    m = geom(key)
    zc = 0.5 * (m.bounds[0][2] + m.bounds[1][2])
    place[key] = i * STEP - zc


def tri(m, idx, shift=0.0):
    v = m.vertices[:, idx].copy()
    v[:, 0] += shift
    return v[m.faces]


fig, (a, b) = plt.subplots(1, 2, figsize=(16.4, 8.4), gridspec_kw=dict(width_ratios=[1.9, 1]))

for key in ORDER:
    m = geom(key)
    t = tri(m, [2, 1], place[key])
    if key in servos:
        a.add_collection(PolyCollection(t, facecolors=COLOR[key], edgecolors="#4a5556",
                                        linewidths=0.4, alpha=0.45))
    else:
        a.add_collection(PolyCollection(t, facecolors=COLOR[key], edgecolors="none", alpha=0.96))
    zc = 0.5 * (m.bounds[0][2] + m.bounds[1][2]) + place[key]
    a.text(zc, m.bounds[1][1] + 9, str(NUM[key]), ha="center", va="bottom", fontsize=11,
           fontweight="bold", color=COLOR[key],
           bbox=dict(boxstyle="circle,pad=0.18", fc="white", ec=COLOR[key], lw=1.2))

a.set_xlabel("z 外（爆炸后）/ mm")
a.set_ylabel("y 上 / mm")
a.set_title("(a) 爆炸侧视：外展 → 髋座 → 俯仰/膝 → 腿杆 → 膝机构", fontsize=11)
a.grid(alpha=0.2, ls=":")
a.set_aspect("equal")

rows = [ORDER[:4], ORDER[4:8], ORDER[8:]]
for i, row in enumerate(rows):
    line = "   ".join(f"{NUM[k]} {NAME[k]}" for k in row)
    a.text(0.0, -0.115 - i * 0.05, line, transform=a.transAxes, fontsize=8.5, color="#3d4a58")

for key in list(BUILD) + ["yoke"]:
    b.add_collection(PolyCollection(tri(meshes[key], [0, 1]), facecolors=COLOR[key],
                                    edgecolors="none", alpha=0.95))
for name in ("MG92B", "MG996R", "MG90S"):
    b.add_collection(PolyCollection(tri(servos[name], [0, 1]), facecolors=COLOR[name],
                                    edgecolors="#4a5556", linewidths=0.4, alpha=0.28))
for nm, (x, y), z0, z1 in HV3.PINS:
    b.plot(x, y, "o", ms=6, mfc="w", mec="#111", mew=1.4, zorder=8)
    b.annotate(nm, (x, y), textcoords="offset points", xytext=(5, 3), fontsize=7)
b.set_xlabel("x 前 / mm")
b.set_ylabel("y 上 / mm")
b.set_title("(b) 装配主视：销轴位置与连杆关系", fontsize=11)
b.set_xlim(-82, 66)
b.set_ylim(-126, 50)
b.grid(alpha=0.2, ls=":")
b.set_aspect("equal")

fig.suptitle("腿部结构爆炸图（含髋外展：7 件打印 + 外展摇架 + 3 舵机 + 销轴）", fontsize=12)
fig.tight_layout(rect=(0, 0.06, 1, 0.97))
fig.savefig(FIG / "fig59_腿部爆炸图.png", dpi=190)
print("图：", FIG / "fig59_腿部爆炸图.png")
