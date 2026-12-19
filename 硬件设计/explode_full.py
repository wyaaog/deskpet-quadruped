# -*- coding: utf-8 -*-
"""V5 全零件 3D 爆炸图（静态 PNG）
================================================================
复用 make_web_viewer 的几何与场景定义，用自写画家算法渲染：
  左栏  整机爆炸（45 件 + 13 舵机）
  右栏  单腿机构爆炸（8 件 + 2 舵机）
  下栏  零件清单表

输出：figures/fig70_全零件爆炸图_v5.png
"""
import math
from pathlib import Path

import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import Rectangle, FancyBboxPatch

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

import make_web_viewer as WV

BASE = Path(__file__).resolve().parent
FIG = BASE / "figures"

KEY = np.array([-0.35, 0.55, 0.76]); KEY /= np.linalg.norm(KEY)
FILL = np.array([0.62, -0.38, 0.30]); FILL /= np.linalg.norm(FILL)


def camera(elev_deg, azim_deg):
    e, a = math.radians(elev_deg), math.radians(azim_deg)
    d = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    right = np.cross([0.0, 0.0, 1.0], d)
    right /= np.linalg.norm(right)
    up = np.cross(d, right)
    return d, right, up


def hex_rgb(c):
    c = c.lstrip("#")
    return np.array([int(c[i:i + 2], 16) / 255.0 for i in (0, 2, 4)])


def collect(items, cam):
    d, right, up = cam
    poly, cols, dep = [], [], []
    for m, base, alpha in items:
        v = np.asarray(m.vertices, float)
        f = np.asarray(m.faces)
        if len(f) == 0:
            continue
        tri = v[f]
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        ln = np.linalg.norm(n, axis=1, keepdims=True)
        ln[ln < 1e-12] = 1.0
        n /= ln
        inten = np.clip(0.44 + 0.40 * np.abs(n @ KEY) + 0.16 * np.abs(n @ FILL), 0, 1)
        rgba = np.hstack([np.clip(base[None, :] * inten[:, None], 0, 1),
                          np.full((len(f), 1), alpha)])
        poly.append(np.stack([tri @ right, tri @ up], axis=-1))
        cols.append(rgba)
        dep.append(tri.mean(axis=1) @ d)
    if not poly:
        return np.zeros((0, 3, 2))
    return np.concatenate(poly), (np.concatenate(cols), np.concatenate(dep))


def draw(ax, items, elev, azim):
    p2, (rgba, dep) = collect(items, camera(elev, azim))
    idx = np.argsort(dep)
    ax.add_collection(PolyCollection(list(p2[idx]), facecolors=rgba[idx],
                                     edgecolors="none", antialiased=False))
    ax.set_aspect("equal"); ax.axis("off")
    pts = p2.reshape(-1, 2)
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    pad = 0.04 * max(hi - lo)
    ax.set_xlim(lo[0] - pad, hi[0] + pad)
    ax.set_ylim(lo[1] - pad, hi[1] + pad)


def servo_mesh(dims, center):
    m = trimesh.creation.box(extents=dims)
    m.apply_translation(center)
    return m


def main():
    print("=" * 74)
    print("V5 全零件爆炸图（静态）")
    print("=" * 74)

    geoms = WV.build_geoms()
    parts, _, _ = WV.build_scene()
    servos = WV.build_servos()
    for p in parts:
        gid = p["g"]
        k = next((o for o in WV.ORDER if gid.startswith(o)), "chassis")
        p["color"] = WV.COLOR[k]
    sc = hex_rgb(WV.SERVO_COLOR)

    T = 1.0
    items_all = []
    for p in parts:
        m = geoms[p["g"]].copy()
        m.apply_translation(np.array(p["pos"]) + np.array(p["off"]) * T)
        items_all.append((m, hex_rgb(p["color"]), 1.0))
    for s in servos:
        c = np.array(s["pos"]) + np.array(s["off"]) * T
        items_all.append((servo_mesh(s["dims"], c), sc, 0.92))

    # 单腿（左前）：装配态，突出"俯仰 + 膝同框"与叠层关系
    leg_keys = ("abduct_FL", "carrier_FL", "thigh_L", "shank_L",
                "crank2_L", "crank1_L", "coupler_L", "pushrod_L",
                "o2shaft_FL", "kshaft_FL")
    items_leg = []
    for p in parts:
        if p["g"] not in leg_keys:
            continue
        m = geoms[p["g"]].copy()
        m.apply_translation(np.array(p["pos"]))
        items_leg.append((m, hex_rgb(p["color"]), 1.0))
    for s in servos:
        if s["lb"]:
            c = np.array(s["pos"])
            items_leg.append((servo_mesh(s["dims"], c), sc, 0.92))

    fig = plt.figure(figsize=(19.0, 9.6))
    ax1 = fig.add_axes([0.01, 0.30, 0.52, 0.68])
    ax2 = fig.add_axes([0.52, 0.26, 0.33, 0.72])
    ax3 = fig.add_axes([0.845, 0.02, 0.15, 0.96])

    draw(ax1, items_all, 26, -58)
    ax1.set_title("(a) 整机爆炸：外展 MG90S（轴 x）→ 套筒臂 → 髋座（俯仰 + 膝）→ 腿",
                  fontsize=11, pad=6)
    draw(ax2, items_leg, 18, -48)
    ax2.set_title("(b) 单腿装配态（左前）：俯仰 + 膝同框，舵机在叠层内侧", fontsize=10, pad=4)

    # ---------------- 清单 ----------------
    ax3.axis("off")
    ax3.set_xlim(0, 1); ax3.set_ylim(0, 1)
    ax3.text(0.02, 0.985, "打印件清单", fontsize=11.5, fontweight="bold", va="top")
    ax3.text(0.02, 0.952, f"15 种 / 45 件 · {sum(WV.MASS.values()):.1f} g", fontsize=9,
             va="top", color="#555")
    y = 0.918
    for k in WV.ORDER:
        ax3.add_patch(Rectangle((0.02, y - 0.006), 0.05, 0.016, fc=WV.COLOR[k], ec="none"))
        ax3.text(0.09, y, f"{WV.NUM[k]:>2d} {WV.NAME[k]}", fontsize=8.6, va="center")
        ax3.text(0.72, y, f"×{WV.QTY[k]}", fontsize=8.2, va="center", color="#666")
        ax3.text(0.86, y, f"{WV.MASS[k]:.0f}g", fontsize=8.2, va="center",
                 ha="right", color="#333")
        y -= 0.0235
    ax3.plot([0.02, 0.96], [y + 0.006, y + 0.006], color="#bbb", lw=0.8)
    ax3.text(0.72, y - 0.012, "合计", fontsize=9, fontweight="bold", va="center")
    ax3.text(0.86, y - 0.012, f"{sum(WV.MASS.values()):.1f}g", fontsize=9,
             fontweight="bold", va="center", ha="right")

    y2 = y - 0.045
    ax3.text(0.02, y2, "舵机 13 个 / 341 g", fontsize=10, fontweight="bold", va="top")
    yy = y2 - 0.028
    for k, role, n, m in WV.SERVO_INFO:
        ax3.add_patch(Rectangle((0.02, yy - 0.006), 0.05, 0.016, fc=WV.SERVO_COLOR, ec="none"))
        ax3.text(0.09, yy, f"{k} {role}", fontsize=8.4, va="center")
        ax3.text(0.72, yy, f"×{n}", fontsize=8.2, va="center", color="#666")
        ax3.text(0.86, yy, f"{m*n:.0f}g", fontsize=8.2, va="center", ha="right")
        yy -= 0.024

    box = dict(boxstyle="round,pad=0.45", fc="#eef4fa", ec="#4a6d8c", lw=1.0)
    ax3.text(0.02, yy - 0.02,
             "V5 关键改动\n"
             "· 外展/俯仰沿前后 x 串联\n"
             "· 俯仰 + 膝同一髋座固定\n"
             "· 膝轴 Cs 上移 16 mm，大腿前摆 45° 无碰\n"
             "· 10 号 T 型曲柄2，Q/K 臂 30→20，推杆贴近大腿\n"
             "· 后腿组与腿件同向（不镜像）\n"
             "· MG996R 完全出托板投影\n"
             "· 外展 ±25° 扫掠无接触\n"
             "· 站距 186×140，翻角 32.5°/40.2°",
             fontsize=8.2, va="top", linespacing=1.65, bbox=box)

    fig.savefig(FIG / "fig70_全零件爆炸图_v5.png", dpi=170, facecolor="white")
    print(f"  图：{FIG / 'fig70_全零件爆炸图_v5.png'}")


if __name__ == "__main__":
    main()
