# -*- coding: utf-8 -*-
"""整机装配示意（侧视 + 俯视）+ BOM"""
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as mp

BASE = Path(__file__).resolve().parent
CFG = json.load(open(BASE / "params_v4.json", encoding="utf-8"))
B, T = CFG["body"], CFG["tail"]
TAIL = json.load(open(BASE / "data" / "tail_unit.json", encoding="utf-8"))
CX, CY = B["length"] / 2, B["width"] / 2
Z0 = B["mount_from_hip_mm"]
Z1 = Z0 + B["height"]
HX, HY = B["hip_x"], B["hip_half_width"]
DENS = CFG["print"]["density_g_cm3"]

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


def leg(ax, hx, sgn=1.0, dy=0.0):
    ax.plot([hx, hx - 34.4], [0, -53.9], color="#1f4e79", lw=5, solid_capstyle="round")
    ax.plot([hx - 34.4, hx], [-53.9, -108], color="#2e7d32", lw=4, solid_capstyle="round")
    ax.plot(hx, 0, "o", ms=5, mfc="w", mec="#1f4e79", mew=1.4)


def main():
    fig, (a, b) = plt.subplots(1, 2, figsize=(14.5, 6.4))

    a.add_patch(mp.Rectangle((-CX, Z0), 2 * CX, B["height"], fc="#e8d27a", ec="#8a7420", lw=1.4))
    a.text(0, Z0 + B["height"] / 2, "下壳 base 90.5 g\n+ 上盖 cover 54.8 g", ha="center", va="center", fontsize=8)
    bay = CFG["layout"]["battery_bay"]
    bw, bd, bh = bay["outer"]
    a.add_patch(mp.Rectangle((-bw / 2, Z0 - bh), bw, bh, fc="#c9a227", ec="#8a7420", lw=1))
    a.annotate(f"腹部仓 {bw:.0f}×{bd:.0f}×{bh:.0f}\n18650 下沉 + Ø20 喇叭", (-bw / 2 + 6, Z0 - bh / 2),
               (0, Z0 - bh - 18), fontsize=8, ha="center",
               arrowprops=dict(arrowstyle="->", lw=0.8))
    D = CFG["display"]
    a.add_patch(mp.Rectangle((CX, Z1 - D["module_mm"][1]), D["module_mm"][2], D["module_mm"][1],
                             fc="#3aa6d8", ec="#1f5f80"))
    for hx in (-HX, HX):
        leg(a, hx)
    a.add_patch(mp.Rectangle((T["mount_x_mm"] - 26, -14), 26, 14, fc="#8d6e63", ec="#5d4037"))
    ang = math.radians(T["plane_tilt_deg"])
    a.plot([T["mount_x_mm"], T["mount_x_mm"] - T["length_mm"] * math.cos(ang)],
           [3, 3 + T["length_mm"] * math.sin(ang)], "-", color="#c0392b", lw=6, solid_capstyle="round")
    a.annotate("尾座 9.8 g\nMG90S 横放", (T["mount_x_mm"] - 6, -6), (T["mount_x_mm"] - 34, -34), fontsize=7.5,
               arrowprops=dict(arrowstyle="->", lw=0.8))
    a.annotate("尾臂 8.1 g\n上翘 45°", (T["mount_x_mm"] - 40, 40), (T["mount_x_mm"] - 8, 58), fontsize=7.5,
               arrowprops=dict(arrowstyle="->", lw=0.8))
    a.annotate("OLED 0.96\" 蓝", (CX + 5, Z1 - 6), (CX + 14, Z1 + 18), fontsize=7.5,
               arrowprops=dict(arrowstyle="->", lw=0.8))
    a.plot([-90, 40], [-108, -108], color="#666", lw=1.2)
    a.set_aspect("equal"); a.grid(alpha=0.2, ls=":"); a.set_xlim(-170, 120); a.set_ylim(-125, 70)
    a.set_xlabel("x 前 / mm"); a.set_ylabel("z 上 / mm")
    a.set_title("(a) 侧视装配：膝后凸四腿 + 机身壳 + 尾座/尾臂", fontsize=10)

    b.add_patch(mp.Rectangle((-CX, -CY), 2 * CX, 2 * CY, fc="#f3e3a3", ec="#8a7420", lw=1.4))
    bat = CFG["layout"]["battery"]
    b.add_patch(mp.Rectangle((-36.5, -21.5), 73, 43, fc="#d5d8dc", ec="#7f8c8d"))
    b.add_patch(mp.Rectangle((bat["pos"][0] - 33.5, -18.5), 67, 37, fc="#bdc3c7", ec="#2f6b2a"))
    b.text(bat["pos"][0], 0, "电池 67×37", ha="center", va="center", fontsize=8)
    bay = CFG["layout"]["battery_bay"]
    b.add_patch(mp.Rectangle((-bay["outer"][0] / 2, -bay["outer"][1] / 2), bay["outer"][0], bay["outer"][1],
                             fill=False, ec="#8a6d1f", ls="--"))
    b.add_patch(mp.Rectangle((-33, -40), 66, 80, fill=False, ec="#2c3e50", ls="--"))
    b.text(0, 34, "66×80 THT 背板", fontsize=7.5, color="#2c3e50", ha="center")
    for hx in (-HX, HX):
        for sy in (-1, 1):
            b.add_patch(mp.Rectangle((hx - 15, sy * HY - 8), 30, 16, fc="#9fb8d4", ec="#1f4e79", lw=1))
            b.add_patch(mp.Rectangle((hx - 42, sy * HY - 6), 22, 12, fc="#1f4e79", ec="none", alpha=0.8))
            b.add_patch(mp.Rectangle((hx - 20, sy * HY - 12), 22, 6, fc="#2e7d32", ec="none", alpha=0.85))
            b.plot([hx - 42, hx - 4], [sy * HY, sy * HY], color="#1f4e79", lw=3.2)
    b.add_patch(mp.Rectangle((CX, -13.65), 5, 27.3, fc="#3aa6d8", ec="#1f5f80"))
    b.add_patch(mp.Rectangle((T["mount_x_mm"] - 26, -14), 26, 28, fc="#8d6e63", ec="#5d4037"))
    b.plot([T["mount_x_mm"], T["mount_x_mm"] - 49.5], [0, 0], color="#c0392b", lw=5)
    b.annotate("屏 27.3 宽", (CX + 6, 0), (CX + 10, 34), fontsize=7.5, arrowprops=dict(arrowstyle="->", lw=0.8))
    b.annotate("髋舵机 ×4\n(hip_x ±54, y ±52)", (HX, HY), (60, 72), fontsize=7.5,
               arrowprops=dict(arrowstyle="->", lw=0.8))
    b.set_aspect("equal"); b.grid(alpha=0.2, ls=":"); b.set_xlim(-100, 100); b.set_ylim(-80, 80)
    b.set_xlabel("x 前 / mm"); b.set_ylabel("y 左 / mm")
    b.set_title("(b) 俯视布局：舵机四角、腹部电池仓、下腔 66×80 背板、前脸屏", fontsize=10)
    fig.tight_layout()
    fig.savefig(BASE / "figures" / "fig47_整机装配.png", dpi=180)

    rows = [("下壳 body_base", 1, 90.5, "PLA", "侧壁 + 髋座凸台 + 屏护边 + 背板柱"),
            ("上盖 body_cover", 1, 54.8, "PLA", "屏位 2×M2 + 散热孔（无 PCB 吊柱）"),
            ("腹部仓 body_hatch", 1, 53.5, "PLA", "100×60×29，4×M3，Ø20 喇叭栅孔"),
            ("髋座 hip_v3", 4, 9.9, "PLA", "不含舵机，含 MG90S 座"),
            ("大腿 thigh_v3", 4, 8.7, "PLA", ""),
            ("小腿 shank_v3", 4, 11.3, "PLA", ""),
            ("曲柄1 crank1_v3", 4, 1.2, "PLA", "MG90S 舵盘侧"),
            ("曲柄2 crank2_v3", 4, 2.4, "PLA", "与 O2 同轴"),
            ("连杆 coupler_v3", 4, 1.6, "PLA", ""),
            ("推杆 pushrod_v3", 4, 1.0, "PLA", ""),
            ("尾座 tail_pod", 1, TAIL["tail_pod"]["mass_g"], "PLA", "卧装 MG90S"),
            ("尾臂 tail_arm", 1, TAIL["tail_arm"]["mass_g"], "PLA", "上翘 45°"),
            ("MG996R 髋舵机", 4, 55.0, "成品", "6.0~7.4 V"),
            ("MG90S 膝舵机", 4, 13.4, "成品", "4.8~6 V"),
            ("MG90S 尾舵机", 1, 13.4, "成品", ""),
            ("THT 背板 66×80", 1, 16.0, "成品", "双层，仅插件焊"),
            ("STM32F411 Black Pill", 1, 20.0, "成品", "2×20 排母插拔"),
            ("PCA9685 模块", 1, 8.0, "成品", "0x40，16 路，插拔"),
            ("MPU6050 模块", 1, 3.0, "成品", "GY-521"),
            ("SU-03T 语音模块", 1, 5.0, "成品", "UART2，离线 150 词"),
            ("HC-05 蓝牙模块", 1, 5.0, "成品", "6P 排母可插拔，UART1"),
            ("Ø20 8Ω 2W 喇叭", 1, 5.0, "成品", "腹仓后壁，SU-03T 直驱"),
            ("SSD1306 0.96\" OLED", 1, 5.0, "成品", "单色蓝 I2C"),
            ("5V 降压模块", 1, 20.0, "成品", "≥6 A，后壁立装"),
            ("18650 电池组 2S", 1, 95.0, "成品", "带保护板，腹仓"),
            ("排针/排母/线束", 1, 25.0, "成品", "2.54 插件 + JST"),
            ("关节销 Ø3×12", 16, 0.6, "钢", "髋/膝/曲柄"),
            ("M3 螺钉", 30, 0.6, "钢", "M3×8/×12/×30"),
            ("M2 螺钉", 14, 0.3, "钢", "屏/背板/模块")]
    total = sum(r[1] * r[2] for r in rows)
    p = BASE / "data" / "bom_v4.csv"
    with open(p, "w", encoding="utf-8-sig") as f:
        f.write("件名,数量,单件g,小计g,材料,备注\n")
        for n, q, m, mat, note in rows:
            f.write(f"{n},{q},{m},{q * m:.1f},{mat},{note}\n")
        f.write(f"合计,,,{total:.1f},,\n")
    print(f"  BOM: {p}  合计 {total:.1f} g，件数 {sum(r[1] for r in rows)}")
    print("  图: figures/fig47_整机装配.png")


if __name__ == "__main__":
    main()
