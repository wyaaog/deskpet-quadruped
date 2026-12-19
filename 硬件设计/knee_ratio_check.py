# -*- coding: utf-8 -*-
"""曲柄 1 半径 r1 变更后的行程与力矩校核
机构：伺服(CS) -> 曲柄1(r1) -> 连杆(34) -> 曲柄2(O2, 销 E 半径 r1) -> 平行四边形推杆(64) -> 膝摇杆(半径 30)
β = 曲柄 2 角，膝角范围 143~175°。
"""
import json
import math
from pathlib import Path

BASE = Path(__file__).resolve().parent
CFG = json.load(open(BASE / "params_v4.json", encoding="utf-8"))
KP = CFG["knee_para"]
CS = KP["Cs_xy"]
LC, R2, RK = KP["coupler_len"], KP["r2"], KP["r2"]
BETA_MIN, BETA_MAX = 143.0, 175.0


def e(a):
    return (math.cos(math.radians(a)), math.sin(math.radians(a)))


def reach(beta, r1):
    ex = r1 * e(beta + 180.0)[0]
    ey = r1 * e(beta + 180.0)[1]
    dx, dy = ex - CS[0], ey - CS[1]
    d = math.hypot(dx, dy)
    return abs(LC - r1) <= d <= LC + r1, d


def sweep(r1):
    ok = [b for b in [143 + 0.5 * i for i in range(65)] if reach(b, r1)[0]]
    if not ok:
        return None
    # 伺服角：圆交点
    def phi_of(beta):
        c, s = e(beta + 180.0)
        ex, ey = r1 * c, r1 * s
        dx, dy = ex - CS[0], ey - CS[1]
        d = math.hypot(dx, dy)
        a = (r1 * r1 - LC * LC + d * d) / (2 * d)
        h2 = r1 * r1 - a * a
        if h2 < 0:
            return None
        h = math.sqrt(h2)
        ux, uy = dx / d, dy / d
        px, py = CS[0] + a * ux - h * uy, CS[1] + a * uy + h * ux
        return math.degrees(math.atan2(py - CS[1], px - CS[0]))
    phis = [p for p in (phi_of(b) for b in ok) if p is not None]
    return min(ok), max(ok), (max(phis) - min(phis)) if phis else None


print("=" * 66)
print("曲柄 1 半径校核（膝角 β 需求 143~175°）")
print("=" * 66)
for r1 in (16.0, 17.0, 18.0, 18.5, 19.0, 20.0):
    r = sweep(r1)
    if r is None:
        print(f"  r1={r1:4.1f}  不可达")
        continue
    b0, b1, dphi = r
    gain = 16.0 / r1
    print(f"  r1={r1:4.1f}  可达 β {b0:.0f}~{b1:.0f}°  "
          f"伺服行程 {dphi if dphi is None else round(dphi,1)}°  "
          f"力矩比 {gain:.2f}×  → MG90S@6V 0.216 N·m 等效 {0.216 * gain:.3f}")

print("-" * 66)
print("外展摆臂：24 → 20 mm")
for L in (24.0, 20.0):
    print(f"  臂长 {L:.0f} mm：±25° 时足端横移 {L * math.sin(math.radians(25)):.1f} mm，"
          f"力矩需求 = 基准 × {L / 24.0:.2f}")
