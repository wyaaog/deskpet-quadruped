# -*- coding: utf-8 -*-
"""髋座三件套参数化设计（纯 Python，可直接生成可打印 STL）
=========================================================
髋座局部坐标：x 向前、y 向上、z 向外侧，单位 mm
  Q  外展轴    : (y,z)=(0,0)，沿 x；扇形齿轮与 688ZZ 轴承同轴
  O2 俯仰轴    : (x,y)=(20,0)，z=22；MG996R 输出轴直接驱动大腿
  D  连杆机架点: O2+(Dx,Dy)=(-5,-20)

打印件
  hip_fixed   固定座  : 机身连接法兰 + MG90S 舵机仓 + 688ZZ 轴承座
  hip_swing   摆动座  : 外展轴颈 + 扇形齿轮安装法兰 + MG996R 安装板 + D 摆臂
  sector_gear 扇形齿轮: m=0.5 z=40，6 齿（54°），单独打印
  pinion_z20  小齿轮  : 粘在 MG90S 圆盘舵盘上
所有接口尺寸来自 params.json，本文件只保留由接口推导的板厚等工艺尺寸。
"""
import json
import math
from pathlib import Path

import numpy as np
import trimesh
from shapely.geometry import Point, Polygon, LineString, box
from shapely.ops import unary_union

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MplPolygon
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

BASE = Path(__file__).resolve().parent
STL = BASE / "stl"
FIG = BASE / "figures"
DATA = BASE / "data"
for _d in (STL, FIG, DATA):
    _d.mkdir(exist_ok=True)

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

ENGINE = "manifold"


# ---------------------------------------------------------------- 基本体
def boxm(x0, x1, y0, y1, z0, z1):
    m = trimesh.creation.box(extents=(x1 - x0, y1 - y0, z1 - z0))
    m.apply_translation(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
    return m


def cylm(axis, r, a0, a1, c1, c2, n=48):
    """axis='x'：沿 x 从 a0 到 a1，中心 (y=c1,z=c2)"""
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


class Part:
    def __init__(self, name):
        self.name = name
        self.solids = []      # (kind, params) 或 ("mesh", Trimesh)
        self.holes = []

    def box(self, x0, x1, y0, y1, z0, z1):
        self.solids.append(("box", (x0, x1, y0, y1, z0, z1)))

    def cyl(self, axis, r, a0, a1, c1, c2):
        self.solids.append(("cyl" + axis, (r, a0, a1, c1, c2)))

    def add_mesh(self, m):
        self.solids.append(("mesh", m))

    def add_poly(self, poly, z0, z1):
        self.solids.append(("poly", (poly, z0, z1)))

    def hole(self, axis, r, a0, a1, c1, c2):
        self.holes.append(("cyl" + axis, (r, a0, a1, c1, c2)))

    @staticmethod
    def _mesh(f):
        if f[0] == "mesh":
            return f[1]
        if f[0] == "poly":
            poly, z0, z1 = f[1]
            m = trimesh.creation.extrude_polygon(poly, height=z1 - z0)
            m.apply_translation((0, 0, z0))
            return m
        k, p = f
        if k == "box":
            return boxm(*p)
        return cylm(k[-1], *p)

    def mesh(self):
        body = trimesh.boolean.union([self._mesh(f) for f in self.solids], engine=ENGINE)
        if self.holes:
            body = trimesh.boolean.difference(
                [body] + [self._mesh(f) for f in self.holes], engine=ENGINE)
        return body

    @staticmethod
    def _project(f, view):
        if f[0] == "mesh":
            idx = {"front": (0, 1), "side": (2, 1), "top": (0, 2)}[view]
            tri = f[1].vertices[f[1].faces][:, :, idx]
            polys = [Polygon(t) for t in tri if Polygon(t).area > 1e-7]
            return unary_union(polys).buffer(0)
        if f[0] == "poly":
            poly, z0, z1 = f[1]
            x0, y0, x1, y1 = poly.bounds
            if view == "front":
                return poly
            if view == "side":
                return box(z0, y0, z1, y1)
            return box(x0, z0, x1, z1)
        k, p = f
        if view == "front":            # x-y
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
        if view == "side":             # z-y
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
        # top: x-z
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


# ---------------------------------------------------------------- 渐开线齿形
def involute_tooth(z, m, alpha_deg=20.0, center_ang=0.0, backlash=0.03):
    al = math.radians(alpha_deg)
    r = m * z / 2.0
    rb = r * math.cos(al)
    ra = r + m
    rf = r - 1.25 * m
    half = math.pi / (2.0 * z) - backlash / (2.0 * r)
    inv_a = math.tan(al) - al

    def phi(rho):
        if rho <= rb:
            return half + inv_a
        th = math.acos(rb / rho)
        return half + inv_a - (math.tan(th) - th)

    rr = np.linspace(max(rb, rf), ra, 9)
    right = [(rho * math.cos(phi(rho)), rho * math.sin(phi(rho))) for rho in rr]
    left = [(rho * math.cos(-phi(rho)), rho * math.sin(-phi(rho))) for rho in rr]
    pts = ([(rf * math.cos(phi(rf)), rf * math.sin(phi(rf)))] + right
           + left[::-1] + [(rf * math.cos(-phi(rf)), rf * math.sin(-phi(rf)))])
    ca, sa = math.cos(center_ang), math.sin(center_ang)
    pts = [(x * ca - y * sa, x * sa + y * ca) for x, y in pts]
    return Polygon(pts).buffer(0)


def gear_polygon(z, m, alpha_deg, teeth_used=0, span_deg=360.0, bore=0.0, hub=0.0):
    r = m * z / 2.0
    rf = r - 1.25 * m
    if teeth_used:
        span = math.radians(span_deg)
        arc = [(rf * math.cos(t), rf * math.sin(t))
               for t in np.linspace(-span / 2, span / 2, 60)]
        geo = Polygon(arc + [(0.0, 0.0)])
        pitch = 2 * math.pi / z
        for k in range(teeth_used):
            geo = geo.union(involute_tooth(z, m, alpha_deg,
                                           (k - (teeth_used - 1) / 2.0) * pitch))
    else:
        geo = Point(0, 0).buffer(rf, resolution=96)
        for k in range(z):
            geo = geo.union(involute_tooth(z, m, alpha_deg, 2 * math.pi * k / z))
    if hub > 0:
        geo = geo.union(Point(0, 0).buffer(hub, resolution=48))
    if bore > 0:
        geo = geo.difference(Point(0, 0).buffer(bore / 2.0, resolution=48))
    return geo


# ---------------------------------------------------------------- 参数
def load_dims():
    cfg = json.load(open(BASE / "params.json", encoding="utf-8"))
    hb, gt, sv, pr = (cfg["hip_bracket"], cfg["abduct_transmission"],
                      cfg["servo_body"], cfg["print"])
    d = dict(cfg=cfg, hb=hb, gt=gt, sv=sv, pr=pr)
    d["O2"] = tuple(hb["O2_in_bracket_xy"])
    d["D"] = (d["O2"][0] + cfg["leg"]["Dx"], d["O2"][1] + cfg["leg"]["Dy"])
    d["Q"] = tuple(hb["abduct_axis_yz"])
    d["pz"] = hb["pitch_axis_z"]
    d["pin"] = tuple(hb["pinion_center_yz"])
    d["gx"] = tuple(hb["gear_station_x"])
    d["bx"] = tuple(hb["bearing_station_x"])
    d["tz"] = tuple(hb["thigh_z"])
    d["dz"] = (d["tz"][1] + 1.0, d["tz"][1] + 7.0)     # D 摆臂层，离大腿 1mm
    d["cz"] = tuple(hb["coupler_z"])
    d["hz"] = tuple(hb["horn_z"])
    d["wall"] = hb["wall_mm"]
    return d


# ---------------------------------------------------------------- 固定座
def build_fixed(d):
    b0, b1 = d["bx"]
    r_bear = d["hb"]["bearing_688"]["D"] / 2.0
    wall = d["wall"]
    p = Part("hip_fixed")

    # 顶法兰（与机身连接，4×M3）
    p.box(-40, 14, 16, 20, -20, 20)
    for hx in (-32, -2):
        for hz in (-14, 14):
            p.hole("y", 1.7, 15.5, 20.5, hx, hz)

    # MG90S 后安装板（舵机底部两耳 M2）
    p.box(-41, -39, -18, 18, -28, -2)
    for hy in (-13.75, 13.75):
        p.hole("x", 1.1, -41.5, -38.5, hy, -15.0)

    # 两侧夹壁 + 顶部压条
    for s in (-1, 1):
        y0, y1 = sorted((s * 6.6, s * (6.6 + wall)))
        p.box(-39, -12, y0, y1, -27, -2.5)
    p.box(-36, -16, -10, 10, -3.4, -1.4)

    # 688ZZ 轴承座
    p.cyl("x", 10.0, b0, b1, 0.0, 0.0)
    p.hole("x", r_bear, b0 - 0.2, b0 + 5.0, 0.0, 0.0)
    p.hole("x", 4.15, b0 - 0.5, b1 + 0.5, 0.0, 0.0)

    # 上筋 + 立柱（全部避开齿轮、舵机与摆动件）
    p.box(-39, 0, 7, 13, 4, 10)
    p.box(-6, 2, 6, 18, 4, 10)
    p.box(b0, b1, -3, 3, -10, -8.5)
    return p


# ---------------------------------------------------------------- 摆动座
def build_swing(d):
    O2x, O2y = d["O2"]
    D = d["D"]
    dz0, dz1 = d["dz"]
    tz0, tz1 = d["tz"]
    p = Part("hip_swing")

    # 外展轴颈 Ø8 + 轴肩
    p.cyl("x", 4.0, -14, 8, 0, 0)
    p.cyl("x", 5.5, -14.0, -12.0, 0, 0)

    # 扇形齿轮安装法兰（3×M2 沉头，从齿轮正面拧入）
    p.cyl("x", 8.5, -12.0, -10.0, 0, 0)
    for th in (0.0, 120.0, 240.0):
        a = math.radians(th)
        p.hole("x", 1.1, -12.5, -9.5, 6.2 * math.sin(a), -6.2 * math.cos(a))

    # 轴承前方轮毂
    p.cyl("x", 7.0, 2.0, 8.0, 0, 0)

    # 立筋（x=2..6，y=-2..7）：连外展轴、伺服板、D 摆臂；避开大腿扫掠
    p.box(2, 6, -2, 7, -23.0, dz1)

    # MG996R 安装板（舵机底壳朝下）
    p.box(6, 52, -12, 12, -23.0, -21.0)
    for hx in (-8, 28):
        for hy in (-7.8, 7.8):
            p.hole("z", 1.4, -23.5, -20.5, O2x + hx, hy)

    # D 摆臂（z=33..39，在大腿外侧 1mm）
    arm2d = LineString([(6.0, 0.0), (D[0], D[1])]).buffer(6.0, cap_style="round")
    p.add_poly(arm2d, dz0, dz1)
    p.hole("z", 1.7, dz0 - 0.5, dz1 + 0.5, D[0], D[1])
    return p


# ---------------------------------------------------------------- 齿轮
def build_sector(d):
    gt = d["gt"]
    geo = gear_polygon(gt["z_sector"], gt["module_mm"], gt["pressure_angle_deg"],
                       teeth_used=gt["sector_teeth_used"],
                       span_deg=gt["sector_span_deg"], bore=8.4, hub=8.0)
    for th in (0.0, 120.0, 240.0):
        a = math.radians(th)
        geo = geo.difference(Point(6.2 * math.cos(a), 6.2 * math.sin(a)).buffer(1.1))
    mesh = trimesh.creation.extrude_polygon(geo, height=gt["gear_thickness_mm"])
    return geo, mesh


def build_pinion(d):
    gt = d["gt"]
    geo = gear_polygon(gt["z_pinion"], gt["module_mm"], gt["pressure_angle_deg"], bore=5.0)
    mesh = trimesh.creation.extrude_polygon(geo, height=gt["pinion_thickness_mm"])
    return geo, mesh


def to_print_pose(mesh):
    m = mesh.copy()
    m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
    m.apply_translation((0, 0, -m.bounds[0][2]))
    return m


# ---------------------------------------------------------------- 三视图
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


def draw_part_views(part, path, extra=None):
    fig, axes = plt.subplots(1, 3, figsize=(15.5, 5.6))
    fig.suptitle("%s 三视图（mm，投影轮廓；虚线为不可见孔）" % part.name, fontsize=12)
    draw_view(axes[0], part, "front", "主视（x-y）", (-52, 60), (-34, 28), "x 前", "y 上")
    draw_view(axes[1], part, "side", "侧视（z-y）", (-36, 46), (-34, 28), "z 外", "y 上")
    draw_view(axes[2], part, "top", "俯视（x-z）", (-52, 60), (-36, 30), "x 前", "z 外")
    if extra:
        extra(axes)
    fig.tight_layout()
    fig.savefig(path, dpi=190)
    plt.close(fig)


# ---------------------------------------------------------------- 装配图
def draw_assembly(d, meshes, path):
    from leg_analysis import solve_leg
    fig = plt.figure(figsize=(9.2, 7.6))
    ax = fig.add_subplot(111, projection="3d")
    colors = {"hip_fixed": "#8fb3d9", "hip_swing": "#f0b27a",
              "sector_gear": "#c0392b", "pinion": "#7d3c98"}
    for name, m in meshes.items():
        ax.add_collection3d(Poly3DCollection(m.vertices[m.faces],
                                             facecolor=colors[name], edgecolor="none",
                                             alpha=0.92))
    leg = d["cfg"]["leg"]
    res = solve_leg(leg, np.array([0.0]))
    O2 = np.array(d["O2"])
    A2 = O2 + res["A"][0]
    C2 = O2 + res["C"][0]
    F2 = O2 + res["foot"][0]
    D = np.array(d["D"])
    tz = 0.5 * (d["tz"][0] + d["tz"][1])
    cz = 0.5 * (d["cz"][0] + d["cz"][1])
    for p0, p1, w, t, zc, col in [
            (O2, A2, d["pr"]["thigh_width"], d["pr"]["thigh_thickness"], tz, "#1f4e79"),
            (A2, F2, d["pr"]["shank_width"], d["pr"]["shank_thickness"], tz, "#2e7d32"),
            (D, C2, d["pr"]["coupler_width"], d["pr"]["coupler_thickness"], cz, "#7f8c8d")]:
        v = p1 - p0
        b = trimesh.creation.box(extents=(np.linalg.norm(v), w, t))
        b.apply_transform(trimesh.transformations.rotation_matrix(
            math.atan2(v[1], v[0]), [0, 0, 1]))
        b.apply_translation(((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2, zc))
        ax.add_collection3d(Poly3DCollection(b.vertices[b.faces], facecolor=col,
                                             edgecolor="none", alpha=0.95))
    allb = np.vstack([m.bounds for m in meshes.values()])
    lo, hi = allb.min(axis=0), allb.max(axis=0)
    ax.set_xlim(lo[0] - 8, hi[0] + 8)
    ax.set_ylim(lo[2] - 8, hi[2] + 8)
    ax.set_zlim(lo[1] - 8, hi[1] + 8)
    ax.set_box_aspect((hi[0] - lo[0], hi[2] - lo[2], hi[1] - lo[1]))
    ax.view_init(elev=20, azim=-62)
    ax.set_xlabel("x 前")
    ax.set_ylabel("z 外")
    ax.set_zlabel("y 上")
    ax.set_title("髋座装配（中立位）：蓝 固定座 / 橙 摆动座 / 红 扇形齿轮 / 紫 小齿轮",
                 fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=190)
    plt.close(fig)


# ---------------------------------------------------------------- 干涉
def interference_report(d):
    from leg_analysis import solve_leg
    leg = d["cfg"]["leg"]
    pitches = np.arange(-30, 30.01, 1.0)
    res = solve_leg(leg, pitches)
    O2 = np.array(d["O2"])
    A = O2 + res["A"]
    D = np.array(d["D"])

    def pt_seg(x, a, b):
        ab = b - a
        t = np.clip(np.dot(x - a, ab) / (np.dot(ab, ab) + 1e-12), 0, 1)
        return np.linalg.norm(x - (a + t * ab))

    def seg_seg(p, q, r, s):
        return min(pt_seg(p, r, s), pt_seg(q, r, s), pt_seg(r, p, q), pt_seg(s, p, q))

    # 摆动座立筋下前角 (6,-2) 与大腿的最近距离
    corner = np.array([6.0, -2.0])
    mind, arg = 1e9, 0.0
    for i, p in enumerate(pitches):
        dd = pt_seg(corner, O2, A[i])
        if dd < mind:
            mind, arg = dd, p
    need = d["pr"]["thigh_width"] / 2.0      # 大腿半宽 8
    return mind, need, arg


# ---------------------------------------------------------------- 主流程
def main():
    d = load_dims()
    fixed = build_fixed(d)
    swing = build_swing(d)
    gear_geo, gear_mesh = build_sector(d)
    pin_geo, pin_mesh = build_pinion(d)

    m_fixed = fixed.mesh()
    m_swing = swing.mesh()

    # 齿轮坐标系 (u,v,w) -> 设计坐标 x=w+gx0, y=v, z=-u
    T = np.array([[0, 0, 1, d["gx"][0]],
                  [0, 1, 0, 0.0],
                  [-1, 0, 0, 0.0],
                  [0, 0, 0, 1]], float)
    m_gear = gear_mesh.copy()
    m_gear.apply_transform(T)
    m_pin = pin_mesh.copy()
    m_pin.apply_transform(T)
    c = m_pin.bounds.mean(axis=0)
    m_pin.apply_translation((0, -c[1], d["pin"][1] - c[2]))

    dens = d["pr"]["density_g_cm3"]
    out = {}
    for name, mesh in (("hip_fixed", m_fixed), ("hip_swing", m_swing)):
        mp = to_print_pose(mesh)
        mp.export(STL / (name + ".stl"))
        out[name] = (mp, mesh, STL / (name + ".stl"))
    gear_mesh.export(STL / "sector_gear.stl")
    pin_mesh.export(STL / "pinion_z20.stl")
    out["sector_gear"] = (gear_mesh, m_gear, STL / "sector_gear.stl")
    out["pinion"] = (pin_mesh, m_pin, STL / "pinion_z20.stl")

    print("=" * 70)
    print("髋座打印件（mm；STL 已按打印姿态摆正）")
    print("=" * 70)
    for name, (pm, _dm, _p) in out.items():
        v = float(pm.volume)
        print(f"  {name:12s} 体积 {v/1000:7.2f} cm³  质量 {v*dens/1000:6.1f} g  "
              f"水密 {'是' if pm.is_watertight else '否'}  外形 "
              f"{np.round(pm.bounds[1]-pm.bounds[0], 1).tolist()}")

    def extra_fixed(axes):
        dim_h(axes[0], -41, 14, -26, "55")
        dim_v(axes[0], -28, 20, -46, "48")
        axes[0].plot(*d["O2"], "r+", ms=9, zorder=6)
        axes[0].text(d["O2"][0] + 1, d["O2"][1] + 1, "O2 俯仰轴", color="r", fontsize=7)
        dim_h(axes[1], -27, -3, 12.5, "MG90S 仓 24")
        dim_v(axes[1], -20, 20, 26, "40")
        dim_h(axes[2], -40, 14, -24, "54")
        dim_v(axes[2], -20, 20, 20, "40")

    def extra_swing(axes):
        O2, D = d["O2"], d["D"]
        axes[0].plot(*O2, "r+", ms=9, zorder=6)
        axes[0].plot(*D, "r+", ms=9, zorder=6)
        axes[0].annotate("", xy=O2, xytext=D,
                         arrowprops=dict(arrowstyle="<->", color="r", lw=1))
        axes[0].text((O2[0] + D[0]) / 2 + 1, (O2[1] + D[1]) / 2, "|O2D|=32.0",
                     color="r", fontsize=7.2)
        dim_h(axes[0], 6, 52, -16, "MG996R 板 46")
        dim_h(axes[1], -23, 0, -27, "23")
        dim_h(axes[1], 0, d["pz"], -33, "22")
        axes[1].axhline(0, color="0.6", lw=0.5)
        axes[1].text(d["pz"] + 0.6, -8, "俯仰轴 z=22", fontsize=6.6)
        dim_v(axes[2], -12, 12, 56, "24")

    draw_part_views(fixed, FIG / "fig7_固定座三视图.png", extra_fixed)
    draw_part_views(swing, FIG / "fig8_摆动座三视图.png", extra_swing)

    fig, axs = plt.subplots(1, 2, figsize=(12.5, 5.6))
    for ax, geo, tt in zip(axs, (gear_geo, pin_geo),
                           ("扇形齿轮 z=40（6 齿，54°）", "小齿轮 z=20")):
        gs = geo.geoms if hasattr(geo, "geoms") else [geo]
        for g in gs:
            if g.geom_type != "Polygon":
                continue
            ax.add_patch(MplPolygon(np.array(g.exterior.coords), closed=True,
                                    fc="#f5d6d0", ec="#c0392b", lw=0.9))
            for ring in g.interiors:
                ax.add_patch(MplPolygon(np.array(ring.coords), closed=True,
                                        fc="white", ec="#c0392b", lw=0.8))
        ax.set_aspect("equal")
        ax.grid(alpha=0.25, ls=":")
        ax.set_title(tt, fontsize=10)
        ax.tick_params(labelsize=7)
    axs[0].set_xlim(-13, 13)
    axs[0].set_ylim(-13, 13)
    axs[1].set_xlim(-8, 8)
    axs[1].set_ylim(-8, 8)
    axs[0].text(-12, 12, "m=%.1f  α=%.0f°\nda=%.1f  df=%.1f\n6 齿弧长 %.2f mm"
                % (d["gt"]["module_mm"], d["gt"]["pressure_angle_deg"],
                   10 + 2 * d["gt"]["module_mm"], 10 - 2.5 * d["gt"]["module_mm"],
                   6 * math.pi * d["gt"]["module_mm"]), fontsize=7.5, va="top")
    fig.tight_layout()
    fig.savefig(FIG / "fig9_扇形齿轮.png", dpi=200)
    plt.close(fig)

    draw_assembly(d, {"hip_fixed": m_fixed, "hip_swing": m_swing,
                      "sector_gear": m_gear, "pinion": m_pin},
                  FIG / "fig10_髋座装配.png")

    mind, need, ang = interference_report(d)
    print("\n--- 运动干涉检查（摆动座立筋前下角 vs 大腿，全俯仰行程）---")
    print(f"  最近距离 {mind:.2f} mm ≥ 大腿半宽 {need:.1f} mm → "
          f"{'通过' if mind >= need else '不通过'}（危险角 {ang:+.0f}°）")

    rows = [
        ("hip_fixed", "固定座", 1, "PLA", float(m_fixed.volume) * dens / 1000,
         "3 壁 30% 填充", "顶法兰 4×M3 与机身连接"),
        ("hip_swing", "摆动座", 1, "PLA", float(m_swing.volume) * dens / 1000,
         "3 壁 30% 填充", "含扇形齿安装法兰"),
        ("sector_gear", "扇形齿轮 6 齿", 1, "PLA/SLA", float(gear_mesh.volume) * dens / 1000,
         "平放 0.16mm 层高", "3×M2 从法兰背面拧入"),
        ("pinion", "小齿轮 z=20", 1, "PLA/SLA", float(pin_mesh.volume) * dens / 1000,
         "平放", "Ø5 孔粘接 MG90S 圆盘舵盘"),
        ("688ZZ", "轴承 8×16×5", 1, "轴承钢", 3.0, "压入固定座", "外展轴支承"),
        ("MG90S", "外展舵机", 1, "-", 13.4, "固定座", "2:1 扇形齿减速"),
        ("MG996R", "俯仰舵机", 1, "-", 55.0, "摆动座", "直接驱动大腿"),
    ]
    with open(DATA / "hip_bom.csv", "w", encoding="utf-8") as f:
        f.write("part,name,qty,material,mass_g,process,note\n")
        for r in rows:
            f.write(",".join(str(x) for x in r) + "\n")

    print("\n--- BOM ---")
    for r in rows:
        print(f"  {r[0]:12s} {r[1]:14s} ×{r[2]}  {r[3]:7s} {r[4]:6.1f} g  {r[6]}")

    print("\n--- 关键接口 ---")
    print(f"  外展轴 Q   : (y,z)=({d['Q'][0]:.1f},{d['Q'][1]:.1f})，沿 x")
    print(f"  俯仰轴 O2  : (x,y,z)=({d['O2'][0]:.1f},{d['O2'][1]:.1f},{d['pz']:.1f})")
    print(f"  D 点       : (x,y)=({d['D'][0]:.1f},{d['D'][1]:.1f})，z 层 {d['dz']}")
    print(f"  齿轮 x 站位: {d['gx']}，小齿轮中心 (y,z)={d['pin']}")
    print(f"  大腿 z 层  : {d['tz']}；连杆 z 层 {d['cz']}；轴肩 {d['hz']}")
    print("\n图：", FIG)
    print("STL：", STL)


if __name__ == "__main__":
    main()
