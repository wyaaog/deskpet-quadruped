# -*- coding: utf-8 -*-
"""公共几何库：参数化实体建模 + trimesh 网格 + STEP(B-rep) 导出"""
import math

import numpy as np
import trimesh
from shapely.geometry import box, Polygon
from shapely.ops import unary_union

ENGINE = "manifold"


def boxm(x0, x1, y0, y1, z0, z1):
    m = trimesh.creation.box(extents=(x1 - x0, y1 - y0, z1 - z0))
    m.apply_translation(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
    return m


def cylm(axis, r, a0, a1, c1, c2, n=48):
    m = trimesh.creation.cylinder(radius=r, height=a1 - a0, sections=n)
    if axis == "z":
        m.apply_translation((c1, c2, (a0 + a1) / 2))
    elif axis == "x":
        m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0]))
        m.apply_translation(((a0 + a1) / 2, c1, c2))
    else:
        m.apply_transform(trimesh.transformations.rotation_matrix(-math.pi / 2, [1, 0, 0]))
        m.apply_translation((c1, (a0 + a1) / 2, c2))
    return m


def poly_layers(poly, z0, z1, bevel=0.0, steps=3):
    """把拉伸体拆成"中间主体 + 上下台阶"：用 3 层台阶近似 45° 倒角（台阶 ≤0.27mm）"""
    if bevel <= 0 or (z1 - z0) < 2.6 * bevel:
        return [(poly, z0, z1)]
    c, h = bevel, bevel / steps
    out = [(poly, z0 + c, z1 - c)]
    if poly.buffer(-c, join_style=2).is_empty:
        return [(poly, z0, z1)]
    for k in range(steps):
        inset = c * (k + 1) / steps
        p2 = poly.buffer(-inset, join_style=2)
        if p2.is_empty:
            continue
        out.append((p2, z1 - c + k * h, z1 - c + (k + 1) * h))
        out.append((p2, z0 + c - (k + 1) * h, z0 + c - k * h))
    return out


class Part:
    def __init__(self, name):
        self.name = name
        self.solids = []
        self.holes = []

    def box(self, x0, x1, y0, y1, z0, z1):
        self.solids.append(("box", (x0, x1, y0, y1, z0, z1)))

    def cyl(self, axis, r, a0, a1, c1, c2):
        self.solids.append(("cyl" + axis, (r, a0, a1, c1, c2)))

    def add_mesh(self, m):
        self.solids.append(("mesh", m))

    def add_poly(self, poly, z0, z1, bevel=0.0):
        self.solids.append(("poly", (poly, z0, z1, bevel)))

    def hole(self, axis, r, a0, a1, c1, c2):
        self.holes.append(("cyl" + axis, (r, a0, a1, c1, c2)))

    @staticmethod
    def _extrude(poly, z0, z1):
        m = trimesh.creation.extrude_polygon(poly, height=z1 - z0)
        m.apply_translation((0, 0, z0))
        return m

    @classmethod
    def _mesh(cls, f):
        if f[0] == "mesh":
            return [f[1]]
        if f[0] == "poly":
            poly, z0, z1, bev = f[1]
            return [cls._extrude(p, a, b) for p, a, b in poly_layers(poly, z0, z1, bev)]
        k, p = f
        if k == "box":
            return [boxm(*p)]
        return [cylm(k[-1], *p)]

    def mesh(self):
        solids = [m for f in self.solids for m in self._mesh(f)]
        body = trimesh.boolean.union(solids, engine=ENGINE)
        if self.holes:
            body = trimesh.boolean.difference(
                [body] + [m for f in self.holes for m in self._mesh(f)], engine=ENGINE)
        return body

    @staticmethod
    def _project(f, view):
        from shapely.geometry import Point
        if f[0] == "mesh":
            idx = {"front": (0, 1), "side": (2, 1), "top": (0, 2)}[view]
            tri = f[1].vertices[f[1].faces][:, :, idx]
            polys = [Polygon(t) for t in tri if Polygon(t).area > 1e-7]
            return unary_union(polys).buffer(0)
        if f[0] == "poly":
            poly, z0, z1, _b = f[1]
            x0, y0, x1, y1 = poly.bounds
            if view == "front":
                return poly
            if view == "side":
                return box(z0, y0, z1, y1)
            return box(x0, z0, x1, z1)
        k, p = f
        if view == "front":
            if k == "box":
                x0, x1, y0, y1, z0, z1 = p
                return box(x0, y0, x1, y1)
            if k == "cylx":
                r, a0, a1, cy, cz = p
                return box(a0, cy - r, a1, cy + r)
            if k == "cyly":
                r, a0, a1, cx, cz = p
                return box(cx - r, a0, cx + r, a1)
            r, a0, a1, cx, cy = p
            return Point(cx, cy).buffer(r, resolution=24)
        if view == "side":
            if k == "box":
                x0, x1, y0, y1, z0, z1 = p
                return box(z0, y0, z1, y1)
            if k == "cylx":
                r, a0, a1, cy, cz = p
                return Point(cz, cy).buffer(r, resolution=24)
            if k == "cyly":
                r, a0, a1, cx, cz = p
                return box(cz - r, a0, cz + r, a1)
            r, a0, a1, cx, cy = p
            return box(a0, cy - r, a1, cy + r)
        if k == "box":
            x0, x1, y0, y1, z0, z1 = p
            return box(x0, z0, x1, z1)
        if k == "cylx":
            r, a0, a1, cy, cz = p
            return box(a0, cz - r, a1, cz + r)
        if k == "cyly":
            r, a0, a1, cx, cz = p
            return Point(cx, cz).buffer(r, resolution=24)
        r, a0, a1, cx, cy = p
        return box(cx - r, a0, cx + r, a1)

    def view(self, view):
        from shapely.geometry import Point
        axis_of_view = {"front": "z", "side": "x", "top": "y"}[view]
        body = unary_union([self._project(f, view) for f in self.solids])
        hidden = []
        for f in self.holes:
            if f[0] == "mesh":
                continue
            if f[0][-1] == axis_of_view:
                body = body.difference(self._project(f, view))
            else:
                hidden.append(self._project(f, view))
        return body, hidden


def to_print_pose(mesh):
    m = mesh.copy()
    m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
    m.apply_translation((0, 0, -m.bounds[0][2]))
    return m


def dim_h(ax, x0, x1, y, text, fs=7.0):
    ax.annotate("", xy=(x0, y), xytext=(x1, y),
                arrowprops=dict(arrowstyle="<->", color="k", lw=0.7,
                                shrinkA=0, shrinkB=0, mutation_scale=6))
    ax.text((x0 + x1) / 2, y + 0.8, text, ha="center", va="bottom", fontsize=fs)


def dim_v(ax, y0, y1, x, text, fs=7.0):
    ax.annotate("", xy=(x, y0), xytext=(x, y1),
                arrowprops=dict(arrowstyle="<->", color="k", lw=0.7,
                                shrinkA=0, shrinkB=0, mutation_scale=6))
    ax.text(x - 1.2, (y0 + y1) / 2, text, ha="right", va="center",
            fontsize=fs, rotation=90)


def draw_view(ax, part, view, title, xs, ys, xlabel, ylabel):
    from matplotlib.patches import Polygon as MplPolygon
    body, hidden = part.view(view)
    geoms = body.geoms if hasattr(body, "geoms") else [body]
    for g in geoms:
        if g.is_empty or g.geom_type != "Polygon":
            continue
        ax.add_patch(MplPolygon(np.array(g.exterior.coords), closed=True,
                                fc="#dce6f1", ec="#1f4e79", lw=1.1, zorder=2))
        for ring in g.interiors:
            ax.add_patch(MplPolygon(np.array(ring.coords), closed=True,
                                    fc="white", ec="#1f4e79", lw=1.0, zorder=3))
    for g in hidden:
        gs = g.geoms if hasattr(g, "geoms") else [g]
        for gg in gs:
            if gg.geom_type == "Polygon":
                ax.add_patch(MplPolygon(np.array(gg.exterior.coords), closed=True,
                                        fill=False, ec="0.55", lw=0.6,
                                        ls=(0, (3, 2)), zorder=4))
    ax.set_xlim(*xs)
    ax.set_ylim(*ys)
    ax.set_aspect("equal")
    ax.grid(alpha=0.25, ls=":")
    ax.set_xlabel(xlabel, fontsize=8)
    ax.set_ylabel(ylabel, fontsize=8)
    ax.set_title(title, fontsize=9.5)
    ax.tick_params(labelsize=7)


def _wire(ring, z, cq):
    pts = [cq.Vector(x, y, z) for x, y in ring.coords[:-1]]
    return cq.Wire.makePolygon(pts, close=True)


def _poly_shape(poly, z0, z1, cq):
    outer = _wire(poly.exterior, z0, cq)
    inners = [_wire(r, z0, cq) for r in poly.interiors]
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(outer, inners),
                                  cq.Vector(0, 0, z1 - z0))


def _shape_of(f, cq):
    if f[0] == "box":
        x0, x1, y0, y1, z0, z1 = f[1]
        return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))
    if f[0] in ("cylx", "cyly", "cylz"):
        r, a0, a1, c1, c2 = f[1]
        axis = f[0][-1]
        vec = {"x": cq.Vector(1, 0, 0), "y": cq.Vector(0, 1, 0), "z": cq.Vector(0, 0, 1)}[axis]
        if axis == "x":
            origin = cq.Vector(a0, c1, c2)
        elif axis == "y":
            origin = cq.Vector(c1, a0, c2)
        else:
            origin = cq.Vector(c1, c2, a0)
        return cq.Solid.makeCylinder(r, a1 - a0, origin, vec)
    if f[0] == "poly":
        poly, z0, z1, bev = f[1]
        if bev <= 0:
            return _poly_shape(poly, z0, z1, cq)
        s = None
        for p2, a, b in poly_layers(poly, z0, z1, bev):
            ss = _poly_shape(p2, a, b, cq)
            s = ss if s is None else s.fuse(ss)
        return s
    raise ValueError("未知几何类型 %s" % f[0])


def to_cq(part):
    import cadquery as cq
    body = None
    for f in part.solids:
        s = _shape_of(f, cq)
        body = s if body is None else body.fuse(s)
    for f in part.holes:
        body = body.cut(_shape_of(f, cq))
    return body.clean()
