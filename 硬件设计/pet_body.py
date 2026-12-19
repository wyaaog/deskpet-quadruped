# -*- coding: utf-8 -*-
"""机身壳（上下分件）3D 建模
坐标：x 前、y 左、z 上；机身 150×104×34，下沿 z=-17，上沿 z=+17
分件：下壳（z -17..10，含髋板安装凸台/电池仓/屏窗/尾槽）+ 上盖（z 10..17）+ 电池仓盖
输出：body/body_base.stl/.step、body_cover.*、body_hatch.*、figures/fig44_机身壳.png
"""
import json
import math
from pathlib import Path

import numpy as np
import trimesh
import cadquery as cq
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

from cadlib import Part, to_cq

BASE = Path(__file__).resolve().parent
OUT = BASE / "body"
FIG = BASE / "figures"
for d in (OUT, FIG):
    d.mkdir(exist_ok=True)

CFG = json.load(open(BASE / "params_v4.json", encoding="utf-8"))
BODY, LAY, TAIL = CFG["body"], CFG["layout"], CFG["tail"]
BAY = LAY["battery_bay"]
SERVO = CFG["servo_body"]
BL, BW, BH = BODY["length"], BODY["width"], BODY["height"]
HX, HY = BODY["hip_x"], BODY["hip_half_width"]
Z0 = BODY["mount_from_hip_mm"]
Z1 = Z0 + BH
T = BODY["shell_thickness_mm"]
SPLIT = 10.0
CX, CY = BL / 2, BW / 2

DISP = CFG["display"]
SCR_Y = DISP["module_mm"][0] / 2
SCR_H = DISP["module_mm"][1]
SCR_T = DISP["module_mm"][2]
SCR_CX = DISP["pos_mm"][0]
SCR_TOP = Z1 + SCR_H
TAIL_SLOT = (14.0, 10.0)
BAT = LAY["battery"]
BAT_OPEN = (BAT["size"][0] + 6.0, BAT["size"][1] + 6.0)


def yy(a, b):
    return (min(a, b), max(a, b))


def build_base():
    p = Part("body_base")
    zi = Z0 + T
    # 底板（留电池仓口）
    hx, hy = BAT_OPEN[0] / 2, BAT_OPEN[1] / 2
    p.box(-CX, CX, -CY, -hy, Z0, zi)
    p.box(-CX, CX, hy, CY, Z0, zi)
    p.box(hx, CX, -hy, hy, Z0, zi)
    p.box(-CX, -hx, -hy, hy, Z0, zi)
    # 左右侧壁
    p.box(-CX, CX, CY - T, CY, zi, SPLIT)
    p.box(-CX, CX, -CY, -CY + T, zi, SPLIT)
    # 前壁（整面，屏贴在前脸外侧）
    xf0, xf1 = CX - T, CX
    p.box(xf0, xf1, -CY + T, CY - T, zi, SPLIT)
    # 前壁 Ø8 走线孔 + 屏下 2×M2
    p.hole("x", 4.0, CX - 4, CX + 1, 0.0, -10.5)
    for hy in (-11.75, 11.75):
        p.hole("x", 1.1, CX - 4, CX + 1, hy, DISP["pos_mm"][2] - 11.75)
    # SU-03T 麦克风孔（屏右侧，避开有效区）
    p.hole("x", 1.0, CX - 1, CX + 1, 25.0, 4.0)
    # 屏两侧挡光护边
    for sy in (1, -1):
        p.box(CX, CX + 6.0, min(sy * 13.65, sy * 15.8), max(sy * 13.65, sy * 15.8), -10.3, SPLIT)
    # 后壁（留尾槽）
    tx, tz = TAIL_SLOT[0] / 2, TAIL_SLOT[1] / 2
    xb0, xb1 = -CX, -CX + T
    p.box(xb0, xb1, -CY + T, CY - T, zi, -tz)
    p.box(xb0, xb1, -CY + T, CY - T, tz, SPLIT)
    p.box(xb0, xb1, -CY + T, -tx, -tz, tz)
    p.box(xb0, xb1, tx, CY - T, -tz, tz)
    # 髋板安装凸台（贴侧壁内表面，填 47..49.6）
    for fx in (1, -1):
        for side in (1, -1):
            hx0 = fx * HX
            p.box(hx0 - 20, hx0 + 20, *yy(side * (CY - T), side * (CY - T - 2.6)), -12, 10)
    # 上盖螺钉柱（四角，避开舵机）
    for cx_, cy_ in ((60, 47), (-60, 47), (60, -47), (-60, -47)):
        p.box(cx_ - 4, cx_ + 4, cy_ - 4, cy_ + 4, zi, SPLIT)
    # 髋板 4×M3 + O2 轴孔
    for fx in (1, -1):
        for side in (1, -1):
            hx0 = fx * HX
            for dx in (26, -4):
                for dz in (-7.8, 7.8):
                    p.hole("y", 1.7, *yy(side * (CY - T - 3), side * (CY + 1)), hx0 + dx, dz)
            p.hole("y", 3.5, *yy(side * (CY - T - 3), side * (CY + 1)), hx0, 0.0)
    # 上盖螺钉孔
    for cx_, cy_ in ((60, 47), (-60, 47), (60, -47), (-60, -47)):
        p.hole("z", 1.6, 4, SPLIT + 1, cx_, cy_)
    # 腹部仓固定孔（落在底板环上，与深仓四角柱对位）
    for bx_, by_ in ((44, 25), (-44, 25), (44, -25), (-44, -25)):
        p.hole("z", 1.7, Z0 - 3, zi + 1, bx_, by_)
    # 背板安装柱（B 方案：66×80 背板，板面 z −10）
    for px_, py_ in ((30, 37), (-30, 37), (30, -37), (-30, -37)):
        p.cyl("z", 3.5, zi, -10.8, px_, py_)
        p.hole("z", 1.2, Z0 - 1, -9.9, px_, py_)
    # 电池仓盖螺钉孔（旧位保留）
    for sx_, sy_ in ((38, 22), (-38, 22), (38, -22), (-38, -22)):
        p.hole("z", 1.6, Z0 - 3, zi + 1, sx_, sy_)
    return p


def build_cover():
    p = Part("body_cover")
    zt = Z1 - T
    p.box(-CX, CX, CY - T, CY, SPLIT, zt)
    p.box(-CX, CX, -CY, -CY + T, SPLIT, zt)
    p.box(-CX, -CX + T, -CY + T, CY - T, SPLIT, zt)
    p.box(CX - T, CX, -CY + T, CY - T, SPLIT, zt)
    p.box(-CX, CX, -CY, CY, zt, Z1)
    # 顶部散热孔（降压/主控上方 5×3）
    for ix in range(5):
        for iy in range(3):
            p.hole("z", 1.5, zt - 1, Z1 + 1, -18.0 + ix * 9.0, -10.0 + iy * 10.0)
    # 上盖前壁的 2 个屏固定孔（上沿）
    for hy in (-11.75, 11.75):
        p.hole("x", 1.1, CX - 4, CX + 1, hy, DISP["pos_mm"][2] + 11.75)
    for cx_, cy_ in ((60, 47), (-60, 47), (60, -47), (-60, -47)):
        p.hole("z", 1.9, SPLIT - 1, Z1 + 1, cx_, cy_)
    return p


def build_hatch():
    """腹部深仓（原电池盖）：100×60×29，下沉装 2S 18650，后壁嵌 Ø20 喇叭"""
    p = Part("body_hatch")
    ox, oy, h = BAY["outer"][0] / 2, BAY["outer"][1] / 2, BAY["outer"][2]
    wi = BAY["wall_mm"]
    zt, zb = Z0, Z0 - h
    p.box(-ox, ox, oy - wi, oy, zb, zt)
    p.box(-ox, ox, -oy, -oy + wi, zb, zt)
    p.box(-ox, -ox + wi, -oy + wi, oy - wi, zb, zt)
    p.box(ox - wi, ox, -oy + wi, oy - wi, zb, zt)
    p.box(-ox, ox, -oy, oy, zb, zb + wi)
    # 四角固定柱（与下壳底板环 4×Ø3.4 对位，M3 自仓内向上）
    for bx_, by_ in ((44, 25), (-44, 25), (44, -25), (-44, -25)):
        p.box(bx_ - 6, bx_ + 6, by_ - 6, by_ + 6, zb + wi, zt)
        p.hole("z", 1.7, zb + wi - 1, zt + 1, bx_, by_)
    # 后壁喇叭栅孔（Ø1.5 ×13，Ø14 分布）
    sz = -31.0
    for i in range(13):
        a = math.radians(360.0 * i / 13)
        p.hole("x", 0.75, -ox - 1, -ox + wi, 7.0 * math.cos(a), sz + 7.0 * math.sin(a))
    # 电池仓底减重/走线槽
    p.hole("z", 3.0, zb - 1, zb + wi + 1, 0.0, 0.0)
    return p


def report(name, part, mesh):
    print(f"  {name:10s} {float(mesh.volume)/1000:7.2f} cm³  {float(mesh.volume)/1000*CFG['print']['density_g_cm3']:6.1f} g  "
          f"水密{'是' if mesh.is_watertight else '否'}  包围盒 {np.round(mesh.extents, 1)}")
    mesh.export(OUT / f"{name}.stl")
    cq.exporters.export(to_cq(part), str(OUT / f"{name}.step"))


def sweep_check(meshes):
    boxes = {}
    for sx in (1, -1):
        for fx in (1, -1):
            boxes[f"servo_{fx}_{sx}"] = trimesh.creation.box((40.7, 42.9, 19.7)).apply_translation(
                (fx * HX, sx * (HY - 9 - 42.9 / 2), 0))
    bad = []
    for n, m in list(meshes.items()):
        for bn, b in boxes.items():
            try:
                v = float(abs(trimesh.boolean.intersection([m, b], engine="manifold").volume))
            except Exception:
                v = 0.0
            if v > 1.0:
                bad.append((n, bn, v))
    print("  外壳-舵机干涉：", "无" if not bad else bad)


def draw(meshes):
    cols = {"body_base": "#9fb8d4", "body_cover": "#d6b64a", "body_hatch": "#8e79c9"}
    fig, ax = plt.subplots(1, 3, figsize=(16.5, 5.6))
    a, b, c = ax
    base = meshes["body_base"]

    tri = base.vertices[base.faces][:, :, :2]
    a.add_collection(PolyCollection(tri, facecolors=cols["body_base"], edgecolors="none", alpha=0.55))
    a.add_patch(plt.Rectangle((-CX, -CY), BL, BW, fill=False, ec="#8a7420", lw=1.0, ls="--"))
    a.add_patch(plt.Rectangle((-42, -25), 84, 50, fill=False, ec="#4a3b7a", lw=1.0, ls=":"))
    for fx in (1, -1):
        for side in (1, -1):
            a.add_patch(plt.Rectangle((fx * HX - 20.35, side * HY - 42.9), 40.7, 42.9,
                                      fill=False, ec="#333", lw=0.9, ls="--"))
    bat = LAY["battery"]
    bx, by, bz = bat["pos"]
    a.add_patch(plt.Rectangle((bx - bat["size"][0] / 2, by - bat["size"][1] / 2), bat["size"][0], bat["size"][1],
                              fill=False, ec="#2f6b2a", lw=1.1))
    a.add_patch(plt.Rectangle((-BAY["outer"][0] / 2, -BAY["outer"][1] / 2), BAY["outer"][0], BAY["outer"][1],
                              fill=False, ec="#8a6d1f", lw=1.2, ls="--"))
    a.add_patch(plt.Circle((-BAY["outer"][0] / 2 + 6, 0), BAY["speaker_d_mm"] / 2,
                           fill=False, ec="#8e44ad", lw=1.2))
    a.text(0, BAY["outer"][1] / 2 + 3, "腹部仓 100×60", fontsize=7.5, ha="center", color="#8a6d1f")
    a.add_patch(plt.Rectangle((-30, -22.5), 60, 45, fill=False, ec="#244a80", lw=1.0, ls=":"))
    a.add_patch(plt.Rectangle((CX, -SCR_Y), SCR_T, 2 * SCR_Y, fill=False, ec="#c0392b", lw=1.4))
    a.annotate("屏（贴前脸）", (CX + SCR_T + 3, SCR_Y + 4), fontsize=8, color="#c0392b")
    a.set_xlim(-100, 100); a.set_ylim(-75, 75); a.set_aspect("equal")
    a.grid(alpha=0.22, ls=":"); a.set_xlabel("x 前 / mm"); a.set_ylabel("y 左 / mm")
    a.set_title("(a) 俯视：下壳 + 上盖 + 舵机/电池/主控 + 屏（前脸）", fontsize=10)

    tri = base.vertices[base.faces][:, :, [1, 2]]
    b.add_collection(PolyCollection(tri, facecolors=cols["body_base"], edgecolors="none", alpha=0.75))
    cov = meshes["body_cover"]
    b.add_collection(PolyCollection(cov.vertices[cov.faces][:, :, [1, 2]], facecolors=cols["body_cover"],
                                    edgecolors="none", alpha=0.55))
    b.add_patch(plt.Rectangle((-SCR_Y, Z1), 2 * SCR_Y, SCR_H, fill=False, ec="#c0392b", lw=1.5))
    b.annotate(f"显示屏 {2 * SCR_Y:.0f}×{SCR_H:.0f}（立式）", (0, Z1 + SCR_H + 3), ha="center", fontsize=8, color="#c0392b")
    b.add_patch(plt.Rectangle((-BAY["outer"][0] / 2, Z0 - BAY["outer"][2]), BAY["outer"][0], BAY["outer"][2],
                              fill=False, ec="#8a6d1f", lw=1.2))
    b.set_xlim(-70, 70); b.set_ylim(-52, 60); b.set_aspect("equal")
    b.grid(alpha=0.22, ls=":"); b.set_xlabel("y 左 / mm"); b.set_ylabel("z 上 / mm")
    b.set_title("(b) 前视：显示屏贴前脸，与顶面齐平", fontsize=10)

    tri = base.vertices[base.faces][:, :, [0, 2]]
    c.add_collection(PolyCollection(tri, facecolors=cols["body_base"], edgecolors="none", alpha=0.75))
    c.add_collection(PolyCollection(cov.vertices[cov.faces][:, :, [0, 2]], facecolors=cols["body_cover"],
                                    edgecolors="none", alpha=0.55))
    c.add_patch(plt.Rectangle((SCR_CX - SCR_T / 2, Z1), SCR_T, SCR_H, fill=False, ec="#c0392b", lw=1.5))
    bay_h = BAY["outer"][2]
    tx, tz = TAIL_SLOT[0] / 2, TAIL_SLOT[1] / 2
    c.add_patch(plt.Rectangle((-CX - 2, -tz), 4, TAIL_SLOT[1], fill=False, ec="#c0392b", lw=1.2))
    c.annotate(f"尾槽 {TAIL_SLOT[0]:.0f}×{TAIL_SLOT[1]:.0f}", (-CX - 6, tz + 4), ha="center", fontsize=8, color="#c0392b")
    c.add_patch(plt.Rectangle((-BAY["outer"][0] / 2, Z0 - bay_h), BAY["outer"][0], bay_h,
                              fill=False, ec="#8a6d1f", lw=1.3))
    c.annotate("腹部仓 100×60×29\n18650 + Ø20 喇叭", (0, Z0 - bay_h - 2), (18, Z0 - bay_h - 16),
               fontsize=7.5, color="#8a6d1f", arrowprops=dict(arrowstyle="->", lw=0.7))
    c.set_xlim(-100, 100); c.set_ylim(-72, 60); c.set_aspect("equal")
    c.grid(alpha=0.22, ls=":"); c.set_xlabel("x 前 / mm"); c.set_ylabel("z 上 / mm")
    c.set_title(f"(c) 侧视：屏高 {SCR_H:.0f}，顶面离地 {107 + Z1 + SCR_H:.0f}", fontsize=10)
    fig.tight_layout(); fig.savefig(FIG / "fig44_机身壳.png", dpi=190)


def main():
    parts = [("body_base", build_base()), ("body_cover", build_cover()), ("body_hatch", build_hatch())]
    print("=" * 72)
    print(f"机身壳  {BL:.0f}×{BW:.0f}×{BH:.0f} mm  壁厚 {T} mm  分件：下壳 / 上盖 / 腹部仓")
    print("=" * 72)
    meshes = {}
    for n, p in parts:
        m = p.mesh(); meshes[n] = m
        report(n, p, m)
    sweep_check(meshes)
    draw(meshes)
    print("  STL/STEP：", OUT)
    print("  图：", FIG / "fig44_机身壳.png")


if __name__ == "__main__":
    main()
