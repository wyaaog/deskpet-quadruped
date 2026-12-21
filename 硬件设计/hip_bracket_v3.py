# -*- coding: utf-8 -*-
"""V3（C 方案）3D 零件 —— 面向装配（含销轴/凸台/分层间隙）
================================================================
坐标 O2=(0,0)，x 前、y 上、z 外（z 为各杆叠层方向）。
中立位：大腿 -57.54°、β=30°、θ2=-122.46°。
z 分层(每层带凸台/轴孔，销轴贯穿)：
  髋板 -9..-5 | 大腿 0..5 | 小腿 8..13 | 机构面(曲柄2/1/连杆/推杆/膝摇杆顶) 17..22
关节：
  A 膝：大腿(0..5) + 小腿凸台(8..13)，M3 销贯穿 -1..14
  K 推杆销：膝摇杆顶(17..22) + 推杆(17..22)
  Q 推杆销：曲柄2上端(17..22) + 推杆(17..22)
  E 连杆销：曲柄2下端(17..22) + 连杆(17..22)
  P1 连杆销：曲柄1(17..22) + 连杆(17..22)
  O2 同轴：髋座轴承凸台(Ø9) 支承曲柄2，MG996R 轴穿过其内孔到大腿舵盘
输出：v3/stl/*.stl、v3/step/*.step、figures/fig33_V3装配.png、data/hip_v3_bom.csv
"""
import json, math
from pathlib import Path
import numpy as np
import trimesh
from shapely.geometry import LineString, Point

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

from cadlib import Part, to_print_pose, to_cq
import leg_kin as LK

BASE = Path(__file__).resolve().parent
V3 = BASE / "v3"
for s in ("stl", "step"):
    (V3 / s).mkdir(parents=True, exist_ok=True)
FIG = BASE / "figures"; DATA = BASE / "data"
CFG = json.load(open(BASE / "params_v4.json", encoding="utf-8"))
LEG, KP, PR = CFG["leg"], CFG["knee_para"], CFG["print"]
L1, L2, H0 = LEG["L1_thigh"], LEG["L2_shank"], LEG["H0"]
TH1, QN = LK.ik_m(0.0, -H0); TH2 = TH1 + QN
BETA = 180.0 - KP["beta0_deg"]; R1, R2 = KP["r1"], KP["r2"]
CS = np.array(KP["Cs_xy"], float)
EROT = KP.get("e_rot_deg", 0.0)      # E 臂相对 (β+180) 的附加转角：把曲柄2 做成 T 型
CRANK_R = KP.get("crank_r_mm", R1)   # V5.2：伺服曲柄1半径（默认与旧平行四边形一致时取 R1）
COUPLER = KP["coupler_len"]
def e(a): return np.array([math.cos(math.radians(a)), math.sin(math.radians(a))])
def solve_p1(E_, ri, L):
    """伺服摇臂 CS 半径 ri 与连杆 E--P1 长 L 的交点，取 x 较大的外侧分支"""
    d = np.linalg.norm(E_ - CS)
    a = (ri * ri - L * L + d * d) / (2.0 * d)
    h = math.sqrt(max(0.0, ri * ri - a * a))
    u = (E_ - CS) / d; n = np.array([-u[1], u[0]])
    return max([CS + a * u + s * h * n for s in (1, -1)], key=lambda p: p[0])

A = L1 * e(TH1); Q = R2 * e(BETA); E = R1 * e(BETA + 180.0 + EROT)
K = A + R2 * e(BETA); F = A + L2 * e(TH2); P1 = solve_p1(E, CRANK_R, COUPLER)
# z 层
ZP0, ZP1 = -9.0, -5.0
ZT0, ZT1 = 0.0, 5.0
ZS0, ZS1 = 8.0, 13.0
ZL0, ZL1 = 14.0, 18.0   # 低机构层：曲柄2 / 曲柄1 / 膝摇杆顶
ZH0, ZH1 = 20.0, 24.0   # 高机构层：连杆 / 推杆
PIN = 1.65   # M3 销半径

print("=" * 70); print("V3 零件（装配版 · V5.2 膝 2:1 连杆）")
print(f"  中立位 大腿 {TH1:.2f}° 膝 {QN:.2f}° β {BETA:.1f}°  "
      f"曲柄1 r={CRANK_R:.1f} / 连杆 {COUPLER:.1f} / 曲柄2 E臂 {R1:.0f}")
print(f"  P1=({P1[0]:.2f},{P1[1]:.2f})  E=({E[0]:.2f},{E[1]:.2f})  Q=({Q[0]:.2f},{Q[1]:.2f})")

def bar(a, b, w):
    return LineString([tuple(a), tuple(b)]).buffer(w / 2.0, cap_style="round")

def build_hip():
    p = Part("hip_v3")
    p.box(-14, 46, -14, 17, ZP0, ZP1)
    for hx in (26, -4):
        for hy in (-7.8, 7.8):
            p.hole("z", 1.4, ZP0 - .5, ZP1 + .5, hx, hy)
    for hx in (CS[0] - 11, CS[0] + 11):
        for hy in (CS[1] - 5, CS[1] + 5):
            p.hole("z", 1.1, ZP0 - .5, ZP1 + .5, hx, hy)
    # O2 同轴轴承凸台（Ø9 外，支撑曲柄2；内孔 Ø6.4 过 MG996R 轴）
    p.cyl("z", 4.5, ZP1, ZL1 + 2.0, 0.0, 0.0)
    p.hole("z", 3.2, ZP0 - .5, ZL1 + 2.5, 0.0, 0.0)
    return p

def build_thigh():
    p = Part("thigh_v3")
    poly = bar((0, 0), A, PR["thigh_width"]) - Point(0, 0).buffer(4.5)
    p.add_poly(poly, ZT0, ZT1, bevel=0.8)
    p.cyl("z", 11.0, ZT0 - 1.0, ZT1, 0.0, 0.0)          # 髋部轮毂
    p.hole("z", 5.2, ZT0 - 1.5, ZT1 + 1.0, 0.0, 0.0)     # 让开髋座 Ø9 凸台，扣 MG996R 舵盘
    p.cyl("z", 7.0, ZT0 - 1.0, ZT1 + 2.0, float(A[0]), float(A[1]))  # 膝凸台
    p.hole("z", 1.7, ZT0 - 2.0, ZT1 + 2.5, float(A[0]), float(A[1]))
    return p

def build_shank():
    p = Part("shank_v3")
    body = bar(A, F, PR["shank_width"]) - Point(A[0], A[1]).buffer(9.0)
    p.add_poly(body, ZS0, ZS1, bevel=0.8)
    p.cyl("z", 9.0, ZS0, ZS1, float(A[0]), float(A[1]))             # 膝凸台
    p.hole("z", 1.7, ZT0 - 2.0, ZS1 + 1.0, float(A[0]), float(A[1]))
    # 膝摇杆：从膝升到机构面（17..22），A->K
    tab = bar(A, K, 9.0)
    p.add_poly(tab, ZS0, ZL1, bevel=0.6)
    p.cyl("z", 6.5, ZL0 - 1.0, ZL1 + 1.0, float(K[0]), float(K[1]))  # K 凸台(低层)
    p.hole("z", 1.7, ZL0 - 1.5, ZH1 + 1.5, float(K[0]), float(K[1]))
    # 脚垫
    p.cyl("z", 8.0, ZS0 - 1.0, ZS1, float(F[0]), float(F[1]))
    p.cyl("z", 9.5, ZS0 - 1.0, ZS0 + 0.6, float(F[0]), float(F[1]))
    return p

def build_crank2():
    p = Part("crank2_v3")
    p.add_poly(bar(E, Q, 8.0), ZL0, ZL1, bevel=0.6)          # T 横杆：两端接 E（连杆）/ Q（推杆）
    t = (0.0 - E[0]) / (Q[0] - E[0])
    top = E + t * (Q - E)                          # 横杆与 x=0 的交点（横杆水平时 y=10）
    p.add_poly(bar((0.0, 0.0), tuple(top), 8.0), ZL0, ZL1, bevel=0.6)   # T 竖杆：接 O2 舵机轴
    p.cyl("z", 6.0, ZL0 - 1.5, ZL1 + 1.5, 0.0, 0.0)
    p.hole("z", 4.6, ZL0 - 2.0, ZL1 + 2.0, 0.0, 0.0)
    for c in (Q, E):
        p.cyl("z", 5.5, ZL0 - .5, ZL1 + .5, float(c[0]), float(c[1]))
        p.hole("z", 1.7, ZL0 - 1.0, ZH1 + 1.0, float(c[0]), float(c[1]))
    return p

def build_crank1():
    p = Part("crank1_v3")
    p.add_poly(bar(CS, P1, 8.0), ZL0, ZL1, bevel=0.6)
    p.cyl("z", 5.0, ZL0 - 1.5, ZL1 + 1.5, float(CS[0]), float(CS[1]))
    p.hole("z", 3.0, ZL0 - 2.0, ZL1 + 2.0, float(CS[0]), float(CS[1]))
    p.cyl("z", 5.5, ZL0 - .5, ZL1 + .5, float(P1[0]), float(P1[1]))
    p.hole("z", 1.7, ZL0 - 1.0, ZH1 + 1.0, float(P1[0]), float(P1[1]))
    return p

def build_coupler():
    p = Part("coupler_v3")
    p.add_poly(bar(P1, E, 6.0), ZH0, ZH1, bevel=0.5)
    for c in (P1, E):
        p.cyl("z", 5.5, ZH0 - .5, ZH1 + .5, float(c[0]), float(c[1]))
        p.hole("z", 1.7, ZH0 - 1.0, ZH1 + 1.0, float(c[0]), float(c[1]))
    return p

def build_pushrod():
    p = Part("pushrod_v3")
    p.add_poly(bar(Q, K, 6.0), ZH0, ZH1, bevel=0.5)
    for c in (Q, K):
        p.cyl("z", 5.0, ZH0, ZH1, float(c[0]), float(c[1]))
        p.hole("z", PIN, ZH0 - .5, ZH1 + .5, float(c[0]), float(c[1]))
    return p

# 关节销（装配图用，非打印件）
PINS = [("O2轴(996R)", (0, 0), ZT0 - 2, ZT1 + 2),
        ("O2承(曲柄2)", (0, 0), ZL0 - 1, ZL1 + 1),
        ("A膝销", tuple(A), ZT0 - 2, ZS1 + 1),
        ("K推杆销", tuple(K), ZL0 - 1, ZH1 + 1),
        ("Q推杆销", tuple(Q), ZL0 - 1, ZH1 + 1),
        ("E连杆销", tuple(E), ZL0 - 1, ZH1 + 1),
        ("P1连杆销", tuple(P1), ZL0 - 1, ZH1 + 1),
        ("Cs舵盘", tuple(CS), ZL0 - 1, ZL1 + 1)]

def main():
    parts = [("hip_v3", build_hip()), ("thigh_v3", build_thigh()), ("shank_v3", build_shank()),
             ("crank2_v3", build_crank2()), ("crank1_v3", build_crank1()),
             ("coupler_v3", build_coupler()), ("pushrod_v3", build_pushrod())]
    meshes = {}
    for n, p in parts:
        m = p.mesh(); meshes[n] = m
        print(f"  {n:12s} {float(m.volume)/1000:6.2f}cm³ {float(m.volume)*PR['density_g_cm3']/1000:5.1f}g 水密{'是' if m.is_watertight else '否'}")
        to_print_pose(m).export(V3 / "stl" / (n + ".stl"))
    ok = True; import cadquery as cq
    for n, p in parts:
        body = to_cq(p); m = meshes[n]
        err = abs(float(body.Volume()) - float(m.volume)) / float(m.volume) * 100
        ok &= err < 1.0
        cq.exporters.export(body, str(V3 / "step" / (n + ".step")))
    print(f"  STEP 校验：{'通过' if ok else '有超差'}")

    cols = {"hip_v3": "#9fb8d4", "thigh_v3": "#1f4e79", "shank_v3": "#2e7d32",
            "crank2_v3": "#c0392b", "crank1_v3": "#7d3c98", "coupler_v3": "#8e44ad", "pushrod_v3": "#e67e22"}
    # (a) 3D 装配（含销轴）
    fig = plt.figure(figsize=(15, 7))
    ax = fig.add_subplot(121, projection="3d")
    ZS_ = 2.2   # z 方向放大，便于看清分层
    for n, _ in parts:
        vv = meshes[n].vertices.copy(); vv[:, 2] *= ZS_
        v = vv[meshes[n].faces][:, [0, 2, 1]]
        ax.add_collection3d(Poly3DCollection(v, facecolor=cols[n], edgecolor="none",
                                             alpha=0.72 if n == "hip_v3" else 0.95))
    for nm, (x, y), z0, z1 in PINS:
        pin = trimesh.creation.cylinder(radius=1.5, height=(z1 - z0), sections=16)
        pin.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
        pin.apply_translation((x, y, (z0 + z1) / 2))
        vv = pin.vertices.copy(); vv[:, 2] *= ZS_
        v = vv[pin.faces][:, [0, 2, 1]]
        ax.add_collection3d(Poly3DCollection(v, facecolor="#2c3e50", edgecolor="none"))
    ax.set_xlim(-55, 70); ax.set_ylim(-22, 56); ax.set_zlim(-115, 45)
    ax.set_box_aspect((125, 78, 160)); ax.view_init(elev=12, azim=-62)
    ax.set_xlabel("x 前"); ax.set_ylabel("z 外(×2.2)"); ax.set_zlabel("y 上")
    ax.set_title("(a) 装配（z 放大2.2×）：四杆分低层L/高层H错开，销贯穿", fontsize=10)

    # (b) 平面装配：逐个关节标注"由 M3 销连接哪两根杆"
    ax2 = fig.add_subplot(122)
    def seg2(a, b, c, w):
        ax2.plot([a[0], b[0]], [a[1], b[1]], color=c, lw=w, solid_capstyle="round", zorder=2)
    seg2((0, 0), A, "#1f4e79", 7)   # 大腿
    seg2(A, F, "#2e7d32", 6)        # 小腿
    seg2(A, K, "#27ae60", 5)        # 膝摇杆
    seg2(E, Q, "#c0392b", 5)        # 曲柄2 横杆
    seg2((0.0, 0.0), tuple(E + (0.0 - E[0]) / (Q[0] - E[0]) * (Q - E)), "#c0392b", 5)  # T 竖杆
    seg2(CS, P1, "#7d3c98", 5)      # 曲柄1
    seg2(P1, E, "#8e44ad", 4)       # 连杆
    seg2(Q, K, "#e67e22", 4)        # 推杆
    jl = [((0, 0), "O2", "髋座–大腿–曲柄2(同轴)", (-46, 14)),
          (tuple(A), "A", "大腿–小腿(膝)", (8, -10)),
          (tuple(K), "K", "膝摇杆–推杆", (10, 4)),
          (tuple(Q), "Q", "曲柄2–推杆", (10, 8)),
          (tuple(E), "E", "曲柄2–连杆", (-74, 10)),
          (tuple(P1), "P1", "曲柄1–连杆", (-74, -10)),
          (tuple(CS), "Cs", "MG90S–曲柄1", (-70, -2))]
    for p, nm, t, off in jl:
        ax2.plot(p[0], p[1], "o", ms=7, mfc="w", mec="#111", mew=1.6, zorder=6)
        ax2.annotate(f"{nm}: {t}", p, xytext=off, textcoords="offset points",
                     fontsize=7.4, color="#243b53")
    ax2.set_aspect("equal"); ax2.grid(alpha=.25)
    ax2.set_xlim(-60, 76); ax2.set_ylim(-116, 46)
    ax2.set_xlabel("x 前 / mm"); ax2.set_ylabel("y 上 / mm")
    ax2.set_title("(b) 平面装配：每个关节由 M3 销连接哪两根杆", fontsize=10)
    fig.tight_layout(); fig.savefig(FIG / "fig33_V3装配.png", dpi=185); plt.close(fig)

    dens = PR["density_g_cm3"]
    rows = [("hip_v3", "髋座(双轴)", 1, float(meshes["hip_v3"].volume)*dens/1000),
            ("thigh_v3", "大腿", 1, float(meshes["thigh_v3"].volume)*dens/1000),
            ("shank_v3", "小腿(膝摇杆/脚垫)", 1, float(meshes["shank_v3"].volume)*dens/1000),
            ("crank2_v3", "T型曲柄2", 1, float(meshes["crank2_v3"].volume)*dens/1000),
            ("crank1_v3", "曲柄1", 1, float(meshes["crank1_v3"].volume)*dens/1000),
            ("coupler_v3", "连杆24", 1, float(meshes["coupler_v3"].volume)*dens/1000),
            ("pushrod_v3", "推杆64", 1, float(meshes["pushrod_v3"].volume)*dens/1000),
            ("MG996R", "髋俯仰", 1, 55.0), ("MG90S", "膝驱动", 1, 13.4),
            ("M3销", "A/K/Q/E/P1 销+螺母", 5, 5.0)]
    with open(DATA / "hip_v3_bom.csv", "w", encoding="utf-8") as f:
        f.write("part,name,qty,mass_g\n")
        for r in rows: f.write(f"{r[0]},{r[1]},{r[2]},{r[3]:.2f}\n")
    print("\n--- BOM ---")
    for r in rows: print(f"  {r[0]:12s} {r[1]:20s} ×{r[2]} {r[3]:6.1f}g")
    print("\n图：", FIG / "fig33_V3装配.png"); print("STL/STEP：", V3)

if __name__ == "__main__":
    main()
