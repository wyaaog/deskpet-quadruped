# -*- coding: utf-8 -*-
"""髋外展一级齿轮传动计算
=========================
外展关节为 ±18° 的往复摆动，采用小齿轮(装舵机) + 扇形齿轮(装外展座)的一级传动。
扇形齿轮是 r=10mm 节圆弧上的一段齿，啮合本质上就是标准直齿圆柱齿轮副。

注意：齿轮传动没有"传动角"这一概念（那只属于连杆机构），
      评价指标应为 压力角、重合度、根切与齿顶变尖。
"""
import json
import math
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Arc, Circle

BASE = Path(__file__).resolve().parent
FIG = BASE / "figures"
DATA = BASE / "data"
FIG.mkdir(exist_ok=True)
DATA.mkdir(exist_ok=True)

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

HA = 1.0      # 齿顶高系数
C_STAR = 0.25  # 顶隙系数


def gear_params(m, z1, z2, alpha_deg):
    d1, d2 = m * z1, m * z2
    da1, da2 = d1 + 2 * HA * m, d2 + 2 * HA * m
    df1, df2 = d1 - 2 * (HA + C_STAR) * m, d2 - 2 * (HA + C_STAR) * m
    a = (d1 + d2) / 2.0
    al = math.radians(alpha_deg)
    db1, db2 = d1 * math.cos(al), d2 * math.cos(al)

    aa1 = math.acos(db1 / da1)
    aa2 = math.acos(db2 / da2)
    eps = (z1 * (math.tan(aa1) - math.tan(al)) + z2 * (math.tan(aa2) - math.tan(al))) \
        / (2 * math.pi)

    z_min = 2 * HA / math.sin(al) ** 2  # 标准直齿不根切最少齿数
    return dict(d1=d1, d2=d2, da1=da1, da2=da2, df1=df1, df2=df2,
                db1=db1, db2=db2, a=a, eps=eps, z_min=z_min,
                h=2.25 * m, p=math.pi * m, ha=HA * m, hf=(HA + C_STAR) * m)


def draw(g, gt, path):
    r1, r2 = g["d1"] / 2, g["d2"] / 2
    x2 = g["a"]

    fig, ax = plt.subplots(figsize=(7.2, 5.4))
    ax.add_patch(Circle((0, 0), r1, fill=False, ec="#1f4e79", lw=2))
    ax.add_patch(Circle((0, 0), g["da1"] / 2, fill=False, ec="#1f4e79", lw=1, ls="--", alpha=0.6))
    ax.add_patch(Circle((x2, 0), r2, fill=False, ec="#c62828", lw=2))
    ax.add_patch(Circle((x2, 0), g["da2"] / 2, fill=False, ec="#c62828", lw=1, ls="--", alpha=0.6))
    ax.add_patch(Arc((x2, 0), 2 * r2, 2 * r2, theta1=-18, theta2=18,
                     color="#c62828", lw=7, alpha=0.85))

    ax.plot([0, x2], [0, 0], "-", color="k", lw=1)
    ax.annotate("", xy=(0, 0), xytext=(x2 / 2, 0),
                arrowprops=dict(arrowstyle="<->", color="k", lw=1))
    ax.text(g["a"] / 2, 2.2, "a = %.2f mm" % g["a"], fontsize=10, ha="center")

    ax.plot(0, 0, "o", color="#1f4e79", ms=8)
    ax.plot(x2, 0, "o", color="#c62828", ms=8)
    ax.annotate("小齿轮 $z_1$=%d\n$d_1$=%.1f" % (gt["z_pinion"], g["d1"]),
                (0, 0), textcoords="offset points", xytext=(-42, -40), fontsize=10)
    ax.annotate("扇形齿轮 $z_2$=%d\n$d_2$=%.1f" % (gt["z_sector"], g["d2"]),
                (x2, 0), textcoords="offset points", xytext=(6, -46), fontsize=10)
    ax.annotate("外展轴\n±%.0f°" % 18, (x2 + r2, 0), textcoords="offset points",
                xytext=(14, 8), fontsize=9,
                arrowprops=dict(arrowstyle="->", color="#c62828", lw=1))

    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x / mm")
    ax.set_ylabel("y / mm")
    ax.set_title("髋外展一级齿轮传动（m=%.1f，α=%.0f°，i=%.1f）"
                 % (gt["module_mm"], gt["pressure_angle_deg"],
                    gt["z_sector"] / gt["z_pinion"]))
    ax.margins(0.35)
    fig.tight_layout()
    fig.savefig(path, dpi=200)
    plt.close(fig)


def main():
    cfg = json.load(open(BASE / "params.json", encoding="utf-8"))
    gt = cfg["abduct_transmission"]
    lim = cfg["joint"]["hip_abduct_limit_deg"]

    g = gear_params(gt["module_mm"], gt["z_pinion"], gt["z_sector"],
                    gt["pressure_angle_deg"])
    i = gt["z_sector"] / gt["z_pinion"]
    servo_sweep = 2 * lim * i

    print("=" * 58)
    print("髋外展一级齿轮传动")
    print("=" * 58)
    print(f"  模数 m           : {gt['module_mm']} mm")
    print(f"  压力角 α         : {gt['pressure_angle_deg']}°")
    print(f"  齿数 z1 / z2     : {gt['z_pinion']} / {gt['z_sector']}")
    print(f"  传动比 i         : {i:.2f}")
    print(f"  分度圆 d1 / d2   : {g['d1']:.2f} / {g['d2']:.2f} mm")
    print(f"  齿顶圆 da1 / da2 : {g['da1']:.2f} / {g['da2']:.2f} mm")
    print(f"  齿根圆 df1 / df2 : {g['df1']:.2f} / {g['df2']:.2f} mm")
    print(f"  中心距 a         : {g['a']:.2f} mm")
    print(f"  齿距 p           : {g['p']:.3f} mm")
    print(f"  全齿高 h         : {g['h']:.3f} mm（ha={g['ha']:.3f}, hf={g['hf']:.3f}）")
    print(f"  重合度 εα        : {g['eps']:.2f}"
          f"  {'达标(≥1.2)' if g['eps'] >= 1.2 else '偏低'}")
    print(f"  不根切最少齿数   : {g['z_min']:.1f}"
          f"  {'小齿轮合格' if gt['z_pinion'] >= g['z_min'] else '小齿轮会根切'}")
    print(f"  外展行程         : ±{lim:.0f}°（共 {2 * lim:.0f}°）")
    print(f"  舵机所需行程     : ±{lim * i:.0f}°（共 {servo_sweep:.0f}°）")

    arc = (g["d2"] / 2) * math.radians(2 * lim)
    teeth_needed = math.ceil(arc / g["p"])
    print(f"  扇形齿弧长       : {arc:.2f} mm ≈ {teeth_needed} 齿，"
          f"取 {teeth_needed + 2} 齿（两端各留 1 齿余量）")

    print("\n  评价口径提醒：齿轮副无传动角，报告里应写压力角 α=%.0f°、"
          "重合度 εα=%.2f" % (gt["pressure_angle_deg"], g["eps"]))

    draw(g, gt, FIG / "fig5_外展齿轮传动.png")
    rows = [("模数", gt["module_mm"], "mm"), ("压力角", gt["pressure_angle_deg"], "deg"),
            ("z1", gt["z_pinion"], "-"), ("z2", gt["z_sector"], "-"),
            ("传动比", i, "-"), ("d1", g["d1"], "mm"), ("d2", g["d2"], "mm"),
            ("da1", g["da1"], "mm"), ("da2", g["da2"], "mm"),
            ("df1", g["df1"], "mm"), ("df2", g["df2"], "mm"),
            ("中心距a", g["a"], "mm"), ("重合度", g["eps"], "-"),
            ("舵机行程", servo_sweep, "deg")]
    with open(DATA / "gear_calc.csv", "w", encoding="utf-8") as f:
        f.write("item,value,unit\n")
        for name, val, unit in rows:
            f.write(f"{name},{val:.3f},{unit}\n")
    print("\n图：", FIG / "fig5_外展齿轮传动.png")


if __name__ == "__main__":
    main()
