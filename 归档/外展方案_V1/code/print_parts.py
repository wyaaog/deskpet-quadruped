# -*- coding: utf-8 -*-
"""可直接打印的杆件 STL 生成（不依赖任何 CAD 软件）
=====================================================
思路：把每根杆件看成「两点之间的胶囊形板 + 端部铰孔」，用 shapely 做 2D 布尔，
再用 trimesh 拉伸成实体并导出 STL。整个流程纯 Python，可被我直接调用。

输出：硬件设计/stl/*.stl（单位 mm，已做水密性检查）
"""
import json
from pathlib import Path

import numpy as np
from shapely.geometry import LineString, Point

import trimesh

from leg_analysis import solve_leg

BASE = Path(__file__).resolve().parent
OUT = BASE / "stl"
OUT.mkdir(exist_ok=True)


def plate(p, q, width, thick, holes, name):
    """两点之间加胶囊外形，挖去铰孔，拉伸成板"""
    body = LineString([tuple(p), tuple(q)]).buffer(width / 2.0, cap_style="round")
    for c, d in holes:
        body = body.difference(Point(tuple(c)).buffer(d / 2.0))
    if body.geom_type != "Polygon":
        raise RuntimeError("%s: 外形不是单一面，检查孔位是否越界" % name)
    mesh = trimesh.creation.extrude_polygon(body, height=thick)
    mesh.apply_translation([0, 0, 0])
    path = OUT / (name + ".stl")
    mesh.export(path)
    return path, mesh


def main():
    cfg = json.load(open(BASE / "params.json", encoding="utf-8"))
    leg, pr = cfg["leg"], cfg["print"]
    hd = pr["hole_d"]

    # 中立位几何
    pitch0 = np.array([0.0])
    res = solve_leg(leg, pitch0)
    A = res["A"][0]
    C = res["C"][0]
    F = res["foot"][0]
    O2 = np.zeros(2)
    D = np.array([leg["Dx"], leg["Dy"]])

    parts = [
        ("thigh_大腿", O2, A, pr["thigh_width"], pr["thigh_thickness"],
         [(O2, hd["O2"]), (A, hd["A"])]),
        ("shank_小腿", A, F, pr["shank_width"], pr["shank_thickness"],
         [(A, hd["A"]), (C, hd["C"]), (F, hd["F"])]),
        ("coupler_连杆", D, C, pr["coupler_width"], pr["coupler_thickness"],
         [(D, hd["D"]), (C, hd["C"])]),
    ]

    print("=" * 62)
    print("打印件 STL 生成（单位 mm）")
    print("=" * 62)
    for name, p, q, w, t, holes in parts:
        path, mesh = plate(p, q, w, t, holes, name)
        if name.startswith("shank"):
            # C 点外置凸台：把连杆架到 z=39 层（双剪/单剪均可），避免与大腿同层
            boss = trimesh.creation.cylinder(radius=5.0, height=7.2, sections=40)
            boss.apply_translation((C[0], C[1], t + 3.6))
            cut = trimesh.creation.cylinder(radius=hd["C"] / 2.0, height=20.0, sections=40)
            cut.apply_translation((C[0], C[1], t / 2.0))
            mesh = trimesh.boolean.union([mesh, boss], engine="manifold")
            mesh = trimesh.boolean.difference([mesh, cut], engine="manifold")
            mesh.export(path)
        bb = mesh.bounds
        print(f"  {name:12s} 长 {np.linalg.norm(q - p):6.1f}  宽 {w:4.1f}  厚 {t:3.1f}"
              f"  体积 {mesh.volume:8.1f} mm³  水密 {'是' if mesh.is_watertight else '否'}")
        print(f"               包围盒 x[{bb[0][0]:.1f},{bb[1][0]:.1f}] "
              f"y[{bb[0][1]:.1f},{bb[1][1]:.1f}] z[{bb[0][2]:.1f},{bb[1][2]:.1f}]")
    print("\n输出目录：", OUT)


if __name__ == "__main__":
    main()
