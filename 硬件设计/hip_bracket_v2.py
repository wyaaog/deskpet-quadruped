# -*- coding: utf-8 -*-
"""V2.1 髋座 + 推杆主动膝（双舵机同层上下叠置，推杆走大腿后侧）
=================================================================
坐标：O2=(0,0)，x 前、y 上、z 外；中立位大腿 -57.54°、膝 -64.92°
z 向分层（从内到外）：
  -21..-17  舵机背板（两舵机同板安装）
  -17..26   舵机本体：MG996R 直出轴到 z=26；MG90S 垫高 14.4 后同高
  26..28    舵机圆盘 → 大腿/曲柄
  28..34    大腿
  24.5..27.5 小腿内侧耳（683ZZ），夹住大腿
  34.5..40.5 小腿主梁 + 曲柄臂（同层）
  40.5..44.5 打印推杆（在大腿外侧偏后）
输出：v2/stl/*.stl、v2/step/*.step、figures/fig22_髋座V2三视图.png、
      figures/fig23_V2装配.png、data/hip_v2_bom.csv
"""
import json
import math
from pathlib import Path

import numpy as np
import trimesh
from shapely.geometry import LineString, Point, Polygon

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MplPolygon
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from cadlib import Part, boxm, cylm, dim_h, dim_v, draw_view, to_cq
import leg_pushrod as lpv

BASE = Path(__file__).resolve().parent
V2 = BASE / "v2"
for sub in ("stl", "step"):
    (V2 / sub).mkdir(parents=True, exist_ok=True)
FIG = BASE / "figures"
DATA = BASE / "data"

CFG = json.load(open(BASE / "params_v2.json", encoding="utf-8"))
LEG, PUSH, Z, PR = CFG["leg"], CFG["knee_pushrod"], CFG["z_layers"], CFG["print"]
SB = CFG["servo_body"]
L1, L2 = LEG["L1_thigh"], LEG["L2_shank"]
C0 = np.array(PUSH["C0_xy"], float)
RC, RK, LP = PUSH["crank_r"], PUSH["lever_r"], PUSH["rod_len"]

ZP0, ZP1 = Z["servo_plate"]          # -21, -17
ZT0, ZT1 = Z["thigh"]                # 28, 34
ZE0, ZE1 = Z["inner_ear"]            # 24.5, 27.5
ZB0, ZB1 = Z["shank"]                # 34.5, 40.5
ZR0, ZR1 = Z["pushrod"]              # 40.5, 44.5
ZS = 26.0                            # 舵机出轴 z（两舵机同高）
Z_RISER_TOP = ZS - SB["MG90S"]["size"][2]   # MG90S 底面（-2.5）


# ---------------------------------------------------------------- 中立位
def neutral():
    th1, q = lpv.ik(0.0, -LEG["H0"])
    s = lpv.servo(th1, q)
    return th1, q, s


TH1, QN, SV = neutral()
TH2 = TH1 + QN
TM = SV[0]
MN, KN, AN, FN = SV[3], SV[4], SV[5], SV[6]   # 曲柄销 / 膝销 / 膝 / 足


def rot2(z_deg):
    return trimesh.transformations.rotation_matrix(math.radians(z_deg), [0, 0, 1])


# ---------------------------------------------------------------- 髋座
def build_hip():
    p = Part("hip_v2")
    # 舵机背板（x-y 平面，两舵机同板；-z 侧走线）
    p.box(-48, 14, -13, 35, ZP0, ZP1)
    # MG996R 安装孔 4×M2.6（机身沿 -x 后置，出轴在 O2）
    for hx in (-26.0, 4.0):
        for hy in (-7.8, 7.8):
            p.hole("z", 1.4, ZP0 - 0.5, ZP1 + 0.5, hx, hy)
    # MG90S 安装孔 4×M2（垫高座顶面，出轴在 C0）
    for hx in (C0[0] - 13.75, C0[0] + 13.75):
        for hy in (C0[1] - 5.0, C0[1] + 5.0):
            p.hole("z", 1.1, ZP0 - 0.5, ZP1 + 0.5, hx, hy)
    # MG90S 垫高座（把上舵机抬到与下舵机同出轴 z）
    p.box(-46, -22, 19, 33, ZP1 - 0.6, Z_RISER_TOP)
    p.hole("z", 4.0, ZP1 - 0.9, Z_RISER_TOP + 0.3, -34.0, 26.0)   # 走线/减重
    # 顶部机身法兰（x-z 平面，4×M3 向上连接机身底）
    p.box(-48, 14, 34, 38, ZP0, 2)
    for hx in (-42, -2):
        for hz in (-16, -4):
            p.hole("y", 1.7, 33.5, 38.5, hx, hz)
    # 背板内侧竖筋（避开舵机本体），提升扭转刚度
    for sx0, sx1 in ((-48, -44), (10, 14)):
        p.box(sx0, sx1, -13, 35, ZP0 - 4, ZP1)
    return p


# ---------------------------------------------------------------- 大腿
def build_thigh():
    p = Part("thigh_v2")
    plate = LineString([(0, 0), (0, -L1)]).buffer(PR["thigh_width"] / 2.0, cap_style="round")
    plate = plate.difference(Point(0, 0).buffer(4.5))
    p.add_poly(plate, ZT0, ZT1)
    # 髋部轮毂：包住 MG996R 圆盘舵盘（z 26..28）
    p.cyl("z", 11.0, ZS, ZT1, 0.0, 0.0)
    p.hole("z", 10.4, ZS - 0.5, ZT0 + 2.0, 0.0, 0.0)
    for k in range(4):
        a = math.radians(45 + 90 * k)
        p.hole("z", 1.4, ZT0 + 1.0, ZT1 + 0.6, 7.0 * math.cos(a), 7.0 * math.sin(a))
    # 膝孔（Ø3.4 销）
    p.hole("z", 1.7, ZT0 - 1, ZT1 + 1, 0.0, -L1)
    return p


# ---------------------------------------------------------------- 小腿
def build_shank():
    p = Part("shank_v2")
    plate = LineString([(0, 0), (0, -L2)]).buffer(PR["shank_width"] / 2.0, cap_style="round")
    plate = plate.difference(Point(0, 0).buffer(9.2))
    p.add_poly(plate, ZB0, ZB1)
    # 膝叉：内侧耳(24.5..27.5) + 外耳(主梁端)，夹住大腿(28..34) 两侧各一枚 683ZZ
    ring = Point(0, 0).buffer(12.4, resolution=64).difference(
        Point(0, 0).buffer(8.7, resolution=64))
    gap = [(0, 0)] + [(40 * math.cos(math.radians(a)), 40 * math.sin(math.radians(a)))
                      for a in np.linspace(78, 168, 12)]
    ring = ring.difference(Polygon(gap))
    p.add_poly(ring, ZE0, ZB1)
    p.cyl("z", 9.0, ZE0, ZE1, 0.0, 0.0)          # 内侧耳
    p.cyl("z", 9.0, ZB0, ZB1, 0.0, 0.0)          # 外侧耳
    p.hole("z", 3.5, ZE0 - 0.3, ZE1 + 0.3, 0.0, 0.0)     # 683ZZ 内耳
    p.hole("z", 3.5, ZB0 - 0.3, ZB1 + 0.3, 0.0, 0.0)     # 683ZZ 外耳
    p.hole("z", 1.7, ZE0 - 0.5, ZB1 + 0.5, 0.0, 0.0)     # Ø3.4 膝销
    # 膝销以下 10mm 处的推杆销孔 K（主梁上）
    p.hole("z", 1.7, ZB0 - 0.5, ZB1 + 0.5, 0.0, -RK)
    # 脚垫
    p.cyl("z", 8.0, ZB0 - 1.0, ZB1, 0.0, -L2)
    p.cyl("z", 9.5, ZB0 - 1.0, ZB0 + 0.6, 0.0, -L2)
    return p


# ---------------------------------------------------------------- 曲柄
def build_crank():
    p = Part("crank_v2")
    # 局部坐标：舵盘中心 (0,0)，销 (RC,0)
    p.cyl("z", 4.5, ZS, ZB0, 0.0, 0.0)                    # Ø9 轮毂（26→34.5）
    p.box(-5, RC + 4, -4.5, 4.5, ZB0, ZB1)                # 曲柄臂
    p.hole("z", 1.7, ZB0 - 0.5, ZB1 + 0.5, RC, 0.0)       # M3 销孔
    for s in (3.2,):
        p.hole("z", 1.1, ZB0 - 0.5, ZB1 + 0.5, s, 0.0)
        p.hole("z", 1.1, ZB0 - 0.5, ZB1 + 0.5, -s, 0.0)
    p.hole("z", 3.0, ZS - 0.3, ZS + 3.0, 0.0, 0.0)        # Ø6 舵盘让位
    return p


# ---------------------------------------------------------------- 打印推杆
def build_pushrod():
    """局部坐标：轴沿 +x，长 LP；两端 Ø10 眼，Ø3.3 孔；厚 4（z 0..4）"""
    p = Part("pushrod_v2")
    bar = LineString([(6, 0), (LP - 6, 0)]).buffer(3.0, cap_style="round")
    p.add_poly(bar, 0.0, 4.0)
    for cx in (0.0, LP):
        p.cyl("z", 5.0, 0.0, 4.0, cx, 0.0)
        p.hole("z", 1.65, -0.5, 4.5, cx, 0.0)
    return p


# ---------------------------------------------------------------- 打印衬套
def build_bushing():
    p = Part("bushing_v2")
    p.cyl("z", 3.5, 0.0, 3.0, 0.0, 0.0)
    p.cyl("z", 5.5, 0.0, 1.2, 0.0, 0.0)
    p.hole("z", 1.6, -0.5, 3.5, 0.0, 0.0)
    return p


def print_pose(mesh):
    m = mesh.copy()
    m.apply_translation((0, 0, -m.bounds[0][2]))
    return m


# ---------------------------------------------------------------- 侧视连杆图
def draw_linkage_2d(path):
    fig, ax = plt.subplots(figsize=(7.4, 8.2))
    for (x0, x1, y0, y1, c) in [(-48, 14, -13, 35, "#eef3f9"),
                                (-46, -22, 19, 33, "#e6eef7"),
                                (-48, 14, 34, 38, "#dce6f1")]:
        ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, fc=c, ec="#9fb8d4", lw=1))
    ax.add_patch(plt.Rectangle((-30.7, -9.85), 40.7, 19.7, fc="#f6d7c4", ec="#e8a87c", lw=1))
    ax.text(-10, 0, "MG996R", ha="center", va="center", fontsize=8, color="#a0522d")
    ax.add_patch(plt.Rectangle((C0[0] - 11.4, C0[1] - 6.1), 22.8, 12.2,
                               fc="#fbe0bd", ec="#f7b26b", lw=1))
    ax.text(C0[0], C0[1], "MG90S", ha="center", va="center", fontsize=7.5, color="#a0601d")
    ax.add_patch(plt.Circle(C0, RC, fill=False, ec="#7d3c98", ls="--", lw=1.1))

    poses = [(24, -108, "支撑前", "#2e7d32"), (0, -108, "中立", "#1f4e79"),
             (-24, -108, "支撑后", "#8e44ad"), (0, -90, "摆动顶", "#c0392b")]
    for (x, z, lab, c) in poses:
        th1, q = lpv.ik(x, z)
        s = lpv.servo(th1, q)
        tm, gk, gm, M, K, A, F = s
        ax.plot([0, A[0]], [0, A[1]], color=c, lw=4.5, solid_capstyle="round", alpha=0.9)
        ax.plot([A[0], F[0]], [A[1], F[1]], color=c, lw=3, alpha=0.5)
        ax.plot([C0[0], M[0]], [C0[1], M[1]], color="#7d3c98", lw=2.2)
        ax.plot([M[0], K[0]], [M[1], K[1]], color="#e67e22", lw=1.8)
        ax.plot([K[0]], [K[1]], "o", color="#e67e22", ms=4)
        ax.plot([F[0]], [F[1]], "o", color=c, ms=5)
        ax.annotate(lab, (F[0], F[1]), textcoords="offset points",
                    xytext=(6, -12), fontsize=8, color=c)
    ax.plot(0, 0, "r+", ms=12)
    ax.annotate("O2 髋俯仰", (0, 0), textcoords="offset points", xytext=(5, 5),
                color="r", fontsize=9)
    ax.plot(*C0, "m+", ms=10)
    ax.annotate("C0（上舵机）", C0, textcoords="offset points", xytext=(5, 5),
                color="m", fontsize=9)
    ax.annotate("推杆", (0.5 * (MN[0] + KN[0]), 0.5 * (MN[1] + KN[1])),
                textcoords="offset points", xytext=(-30, 6), fontsize=9, color="#e67e22")
    ax.set_aspect("equal")
    ax.grid(alpha=0.25)
    ax.set_xlabel("x 前 / mm")
    ax.set_ylabel("y 上 / mm")
    ax.set_title("V2.1 侧视：推杆(橙)恒在大腿后侧，曲柄(紫)位于膝铰点后上方", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=190)
    plt.close(fig)


# ---------------------------------------------------------------- 装配变换
def placed_parts():
    hip = build_hip().mesh()
    thigh = build_thigh().mesh()
    m = thigh.copy()
    m.apply_transform(rot2(TH1 + 90))
    shank = build_shank().mesh()
    ms = shank.copy()
    ms.apply_transform(rot2(TH2 + 90))
    ms.apply_translation((AN[0], AN[1], 0))
    crank = build_crank().mesh()
    mc = crank.copy()
    mc.apply_transform(rot2(TM))
    mc.apply_translation((C0[0], C0[1], 0))
    rod = build_pushrod().mesh()
    ang = math.degrees(math.atan2(KN[1] - MN[1], KN[0] - MN[0]))
    mr = rod.copy()
    mr.apply_transform(rot2(ang))
    mr.apply_translation((MN[0], MN[1], ZR0))
    return hip, m, ms, mc, mr


def servo_boxes():
    out = []
    sx, sy, sz = SB["MG996R"]["size"]
    b = trimesh.creation.box(extents=(sx, sy, sz))
    b.apply_translation((0 - sx / 2 + SB["MG996R"]["shaft_from_end_x"], 0.0, ZP1 + sz / 2))
    out.append((b, "#e8a87c", "MG996R"))
    sx, sy, sz = SB["MG90S"]["size"]
    b = trimesh.creation.box(extents=(sx, sy, sz))
    b.apply_translation((C0[0], C0[1], Z_RISER_TOP + sz / 2))
    out.append((b, "#f7b26b", "MG90S"))
    return out


# ---------------------------------------------------------------- 主流程
def main():
    hip = build_hip()
    thigh = build_thigh()
    shank = build_shank()
    crank = build_crank()
    rod = build_pushrod()
    bush = build_bushing()

    m_hip, m_thigh, m_shank = hip.mesh(), thigh.mesh(), shank.mesh()
    m_crank, m_rod, m_bush = crank.mesh(), rod.mesh(), bush.mesh()

    def rep(name, mesh):
        v = float(mesh.volume)
        print(f"  {name:12s} 体积 {v/1000:6.2f} cm³  质量 {v*PR['density_g_cm3']/1000:5.1f} g  "
              f"水密 {'是' if mesh.is_watertight else '否'}  外形 "
              f"{np.round(mesh.bounds[1]-mesh.bounds[0],1).tolist()}")

    print("=" * 70)
    print("V2.1 零件（mm；两舵机同层上下叠置，推杆走大腿后侧）")
    print("=" * 70)
    for n, m in (("hip_v2", m_hip), ("thigh_v2", m_thigh), ("shank_v2", m_shank),
                 ("crank_v2", m_crank), ("pushrod_v2", m_rod), ("bushing_v2", m_bush)):
        rep(n, m)

    for n, m in (("hip_v2", m_hip), ("thigh_v2", m_thigh), ("shank_v2", m_shank),
                 ("crank_v2", m_crank), ("pushrod_v2", m_rod), ("bushing_v2", m_bush)):
        print_pose(m).export(V2 / "stl" / (n + ".stl"))

    # ---------- 三视图（髋座） ----------
    fig, axes = plt.subplots(1, 3, figsize=(15.5, 5.6))
    fig.suptitle("hip_v2 三视图（mm，双舵机同层叠置 + 垫高座）", fontsize=12)
    draw_view(axes[0], hip, "front", "主视（x-y）", (-52, 20), (-18, 42), "x 前", "y 上")
    draw_view(axes[1], hip, "side", "侧视（z-y）", (-26, 20), (-18, 42), "z 外", "y 上")
    draw_view(axes[2], hip, "top", "俯视（x-z）", (-52, 20), (-26, 20), "x 前", "z 外")
    axes[0].plot(0, 0, "r+", ms=9)
    axes[0].text(1, 1, "O2", color="r", fontsize=7)
    axes[0].plot(*C0, "m+", ms=9)
    axes[0].text(C0[0] + 1, C0[1] + 1, "MG90S", color="m", fontsize=7)
    dim_h(axes[0], -48, 14, -16, "62")
    dim_v(axes[0], -13, 38, -51, "51")
    dim_h(axes[1], -21, 13, 40, "34")
    fig.tight_layout()
    fig.savefig(FIG / "fig22_髋座V2三视图.png", dpi=190)
    plt.close(fig)

    # ---------- 装配图 ----------
    hip_m, th_m, sh_m, cr_m, rd_m = placed_parts()
    fig = plt.figure(figsize=(9.6, 7.8))
    ax = fig.add_subplot(111, projection="3d")
    cols = {"hip": "#9fb8d4", "thigh": "#1f4e79", "shank": "#2e7d32",
            "crank": "#7d3c98", "rod": "#e67e22"}

    def add(mesh, color, alpha=0.95):
        v = mesh.vertices[:, [0, 2, 1]]
        ax.add_collection3d(Poly3DCollection(v[mesh.faces], facecolor=color,
                                             edgecolor="none", alpha=alpha))

    add(hip_m, cols["hip"], 0.55)
    for b, col, _ in servo_boxes():
        add(b, col, 0.25)
    add(th_m, cols["thigh"])
    add(sh_m, cols["shank"])
    add(cr_m, cols["crank"])
    add(rd_m, cols["rod"])
    ax.scatter(*C0, ZB0, color="#7d3c98", s=40)
    ax.scatter(*MN, ZR0 + 2, color="#e67e22", s=40)
    ax.scatter(*KN, ZR0 + 2, color="#e67e22", s=40)
    ax.set_xlim(-55, 45)
    ax.set_ylim(-24, 48)
    ax.set_zlim(-115, 40)
    ax.set_box_aspect((100, 72, 155))
    ax.view_init(elev=10, azim=-62)
    ax.set_xlabel("x 前"); ax.set_ylabel("z 外"); ax.set_zlabel("y 上")
    ax.set_title("V2.1 装配（中立位）：浅蓝 髋座 / 深蓝 大腿 / 绿 小腿 / 紫 曲柄 / 橙 推杆",
                 fontsize=10)
    fig.tight_layout()
    fig.savefig(FIG / "fig23_V2装配.png", dpi=190)
    plt.close(fig)

    # ---------- 侧视连杆关系 ----------
    draw_linkage_2d(FIG / "fig25_推杆在大腿后侧.png")

    # ---------- STEP ----------
    ok = True
    cq_bodies = {}
    import cadquery as cq
    for n, part, mesh in (("hip_v2", hip, m_hip), ("thigh_v2", thigh, m_thigh),
                          ("shank_v2", shank, m_shank), ("crank_v2", crank, m_crank),
                          ("pushrod_v2", rod, m_rod), ("bushing_v2", bush, m_bush)):
        body = to_cq(part)
        err = abs(float(body.Volume()) - float(mesh.volume)) / float(mesh.volume) * 100
        ok &= err < 1.0
        print(f"  STEP {n:12s} 体积偏差 {err:4.2f}%")
        cq.exporters.export(body, str(V2 / "step" / (n + ".step")))
        cq_bodies[n] = body
    print(f"  STEP 校验：{'通过' if ok else '有超差'}")

    # 装配体（中立位，设计坐标）
    ang_deg = math.degrees(math.atan2(KN[1] - MN[1], KN[0] - MN[0]))
    asm = cq.Compound.makeCompound([
        cq_bodies["hip_v2"],
        cq_bodies["thigh_v2"].rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), TH1 + 90),
        cq_bodies["shank_v2"].rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), TH2 + 90)
        .translate(cq.Vector(float(AN[0]), float(AN[1]), 0)),
        cq_bodies["crank_v2"].rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), TM)
        .translate(cq.Vector(float(C0[0]), float(C0[1]), 0)),
        cq_bodies["pushrod_v2"].rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), ang_deg)
        .translate(cq.Vector(float(MN[0]), float(MN[1]), float(ZR0))),
    ])
    cq.exporters.export(asm, str(V2 / "step" / "hip_assembly_v2.step"))
    print("  装配体 v2/step/hip_assembly_v2.step")

    # ---------- BOM ----------
    dens = PR["density_g_cm3"]
    rows = [
        ("hip_v2", "髋座（双舵机同层）", 1, "PLA", float(m_hip.volume)*dens/1000, "打印", "含 MG90S 垫高座"),
        ("thigh_v2", "大腿", 1, "PLA", float(m_thigh.volume)*dens/1000, "打印", "包 MG996R 舵盘"),
        ("shank_v2", "小腿（含膝叉/脚垫）", 1, "PLA", float(m_shank.volume)*dens/1000, "打印", "两侧 683ZZ"),
        ("crank_v2", "膝推杆曲柄 r16", 1, "PLA", float(m_crank.volume)*dens/1000, "打印", "MG90S 圆盘"),
        ("pushrod_v2", "打印推杆 104mm", 1, "PLA", float(m_rod.volume)*dens/1000, "打印", "两端 Ø3.3 眼"),
        ("bushing_v2", "膝轴打印衬套（替代683ZZ）", 2, "PLA/POM", float(m_bush.volume)*dens/1000, "打印", "可选"),
        ("MG996R", "髋俯仰舵机", 1, "-", 55.0, "外购", "直驱大腿"),
        ("MG90S", "膝推杆舵机", 1, "-", 13.4, "外购", "曲柄 r16"),
        ("683ZZ", "轴承 3×7×3", 2, "轴承钢", 0.6, "外购/可打印替代", "膝叉两侧"),
        ("M3×12", "膝销/推杆销", 3, "钢", 1.0, "外购", "Ø3 销 + 螺母"),
    ]
    with open(DATA / "hip_v2_bom.csv", "w", encoding="utf-8") as f:
        f.write("part,name,qty,material,mass_g,process,note\n")
        for r in rows:
            f.write(",".join(str(x) for x in r) + "\n")
    print("\n--- BOM ---")
    for r in rows:
        print(f"  {r[0]:12s} {r[1]:22s} ×{r[2]}  {r[3]:7s} {r[4]:6.1f} g  {r[6]}")

    print(f"\n  中立位：大腿 {TH1:.2f}°  膝 {QN:.2f}°  曲柄 {TM:.2f}°  "
          f"γK {SV[1]:.1f}°  γM {SV[2]:.1f}°")
    print(f"  膝销 K ({KN[0]:.1f}, {KN[1]:.1f})  曲柄销 M ({MN[0]:.1f}, {MN[1]:.1f})  "
          f"推杆 {LP:.1f}mm")
    print("  图：", FIG)
    print("  STL/STEP：", V2)


if __name__ == "__main__":
    main()
