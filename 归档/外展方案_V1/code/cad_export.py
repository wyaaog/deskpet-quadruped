# -*- coding: utf-8 -*-
"""导出 STEP（B-rep 实体），供 SolidWorks / Fusion / FreeCAD 直接打开修改
=====================================================================
同一套 params.json + hip_bracket.py 的几何定义，用 CadQuery 重建为真实实体
（不是网格），并导出 hip_assembly.step 装配体。STL 用于打印，STEP 用于改图。

校验：每个零件用 CadQuery 计算的体积与 trimesh 网格体积对比，误差 <1% 才通过。
输出：硬件设计/step/*.step
"""
import json
import math
from pathlib import Path

import numpy as np
import cadquery as cq
import trimesh
from shapely.geometry import LineString, Point

from hip_bracket import (load_dims, build_fixed, build_swing, build_sector,
                         build_pinion, Part, boxm, cylm)
from leg_analysis import solve_leg

BASE = Path(__file__).resolve().parent
OUT = BASE / "step"
OUT.mkdir(exist_ok=True)


# ------------------------------------------------------------ shapely -> CQ
def wire(ring, z):
    pts = [cq.Vector(x, y, z) for x, y in ring.coords[:-1]]
    return cq.Wire.makePolygon(pts, close=True)


def face(poly, z):
    outer = wire(poly.exterior, z)
    inners = [wire(r, z) for r in poly.interiors]
    return cq.Face.makeFromWires(outer, inners)


def solid_poly(poly, z0, z1):
    return cq.Solid.extrudeLinear(face(poly, z0), cq.Vector(0, 0, z1 - z0))


def shape_of(f):
    k, p = f
    if k == "box":
        x0, x1, y0, y1, z0, z1 = p
        return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))
    if k == "cylx":
        r, a0, a1, c1, c2 = p
        return cq.Solid.makeCylinder(r, a1 - a0, cq.Vector(a0, c1, c2), cq.Vector(1, 0, 0))
    if k == "cyly":
        r, a0, a1, c1, c2 = p
        return cq.Solid.makeCylinder(r, a1 - a0, cq.Vector(c1, a0, c2), cq.Vector(0, 1, 0))
    if k == "cylz":
        r, a0, a1, c1, c2 = p
        return cq.Solid.makeCylinder(r, a1 - a0, cq.Vector(c1, c2, a0), cq.Vector(0, 0, 1))
    if k == "poly":
        return solid_poly(*p)
    raise ValueError("未知几何类型 %s" % k)


def to_cq(part):
    body = None
    for f in part.solids:
        s = shape_of(f)
        body = s if body is None else body.fuse(s)
    for f in part.holes:
        body = body.cut(shape_of(f))
    return body.clean()


def mesh_of(part):
    return part.mesh()


def report(name, body, mesh):
    vc = float(body.Volume())
    vm = float(mesh.volume)
    err = abs(vc - vm) / vm * 100
    ok = err < 1.0
    print(f"  {name:14s} CQ {vc/1000:7.2f} cm³  网格 {vm/1000:7.2f} cm³  "
          f"偏差 {err:4.2f}%  {'OK' if ok else '超差'}")
    return ok


def link_poly(p0, p1, width, holes):
    g = LineString([tuple(p0), tuple(p1)]).buffer(width / 2.0, cap_style="round")
    for c, d in holes:
        g = g.difference(Point(tuple(c)).buffer(d / 2.0))
    return g


def main():
    d = load_dims()
    cfg = d["cfg"]
    pr, leg = d["pr"], cfg["leg"]
    hd = pr["hole_d"]

    res = solve_leg(leg, np.array([0.0]))
    A = res["A"][0]
    C = res["C"][0]
    F = res["foot"][0]
    O2 = np.zeros(2)
    D = np.array([leg["Dx"], leg["Dy"]])

    print("=" * 70)
    print("STEP 导出（B-rep 实体，单位 mm）")
    print("=" * 70)

    ok_all = True
    bodies = {}
    for name, part in (("hip_fixed", build_fixed(d)), ("hip_swing", build_swing(d))):
        body = to_cq(part)
        mesh = mesh_of(part)
        ok_all &= report(name, body, mesh)
        cq.exporters.export(body, str(OUT / (name + ".step")))
        bodies[name] = body

    # 齿轮：直接用二维轮廓拉伸
    geo, gear_mesh = build_sector(d)
    gear = solid_poly(geo, 0, d["gt"]["gear_thickness_mm"])
    ok_all &= report("sector_gear", gear, gear_mesh)

    pgeo, pin_mesh = build_pinion(d)
    pin = solid_poly(pgeo, 0, d["gt"]["pinion_thickness_mm"])
    ok_all &= report("pinion", pin, pin_mesh)

    # 杆件
    links = [
        ("thigh_大腿", link_poly(O2, A, pr["thigh_width"],
                                 [(O2, hd["O2"]), (A, hd["A"])]),
         pr["thigh_thickness"], None),
        ("shank_小腿", link_poly(A, F, pr["shank_width"],
                                 [(A, hd["A"]), (F, hd["F"])]),
         pr["shank_thickness"], C),
        ("coupler_连杆", link_poly(D, C, pr["coupler_width"],
                                   [(D, hd["D"]), (C, hd["C"])]),
         pr["coupler_thickness"], None),
    ]
    link_bodies = {}
    for name, poly, t, boss_c in links:
        s = solid_poly(poly, 0, t)
        if boss_c is not None:
            s = s.fuse(cq.Solid.makeCylinder(5.0, 7.2, cq.Vector(float(boss_c[0]),
                                                                 float(boss_c[1]), t),
                                             cq.Vector(0, 0, 1)))
            s = s.cut(cq.Solid.makeCylinder(hd["C"] / 2.0, 30.0,
                                            cq.Vector(float(boss_c[0]),
                                                      float(boss_c[1]), -5),
                                            cq.Vector(0, 0, 1)))
        s = s.clean()
        # 体积对比：用同一多边形做 trimesh
        m = trimesh.creation.extrude_polygon(poly, height=t)
        if boss_c is not None:
            b = trimesh.creation.cylinder(radius=5.0, height=7.2, sections=48)
            b.apply_translation((C[0], C[1], t + 3.6))
            cut = trimesh.creation.cylinder(radius=hd["C"] / 2.0, height=30.0, sections=48)
            cut.apply_translation((C[0], C[1], -5.0))
            m = trimesh.boolean.union([m, b], engine="manifold")
            m = trimesh.boolean.difference([m, cut], engine="manifold")
        ok_all &= report(name, s, m)
        cq.exporters.export(s, str(OUT / (name.split("_")[0] + ".step")))
        link_bodies[name] = s

    # 装配体（髋座四件套，按设计坐标摆放）
    gear_d = gear.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), 90).translate(
        cq.Vector(d["gx"][0], 0, 0))
    pin_d = pin.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), 90).translate(
        cq.Vector(d["gx"][0], 0, d["pin"][1]))
    comp = cq.Compound.makeCompound([bodies["hip_fixed"], bodies["hip_swing"],
                                     gear_d, pin_d])
    cq.exporters.export(comp, str(OUT / "hip_assembly.step"))
    cq.exporters.export(gear_d, str(OUT / "sector_gear.step"))
    cq.exporters.export(pin_d, str(OUT / "pinion.step"))

    print(f"\n  装配体 hip_assembly.step（4 个实体，设计坐标）")

    # 回读校验
    chk = cq.importers.importStep(str(OUT / "hip_fixed.step"))
    v = sum(s.Volume() for s in chk.solids().vals()) if hasattr(chk, "solids") else chk.val().Volume()
    print(f"  回读 hip_fixed.step 体积 {v/1000:.2f} cm³")
    print(f"  全部体积校验：{'通过' if ok_all else '有超差，请检查'}")
    print("输出：", OUT)


if __name__ == "__main__":
    main()
