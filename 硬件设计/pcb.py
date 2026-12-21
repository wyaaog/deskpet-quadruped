# -*- coding: utf-8 -*-
"""B 方案：66×80 THT 背板 + 模块插拔（无 SMT）
输出：
  figures/fig48_原理框图.png
  figures/fig49_PCB布局.png
  data/netlist_v4.csv
  data/pcb_components.csv
"""
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as mp
from matplotlib.patches import FancyBboxPatch

BASE = Path(__file__).resolve().parent
FIG, DATA = BASE / "figures", BASE / "data"
CFG = json.load(open(BASE / "params_v4.json", encoding="utf-8"))
B, LAY, EL = CFG["body"], CFG["layout"], CFG["electronics"]
BP = LAY["backplane"]
MOD = LAY["modules"]
BUCK = LAY["buck"]
BW, BH, BT = BP["size"]
BX, BY, BZ = BP["pos"]
PM = EL["pinmap"]

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

MODULES = [
    ("M1", "STM32F411 Black Pill", *MOD["mcu"]["pos"], *MOD["mcu"]["size"][:2], MOD["mcu"]["size"][2], "#f5b7b1", "#922b21"),
    ("M2", "PCA9685 0x40", *MOD["pca"][0]["pos"], *MOD["pca"][0]["size"][:2], MOD["pca"][0]["size"][2], "#aed6f1", "#1a5276"),
    ("M3", "MPU6050 GY-521", *MOD["mpu"]["pos"], *MOD["mpu"]["size"][:2], MOD["mpu"]["size"][2], "#d5f5e3", "#1e8449"),
    ("M4", "HC-05", *MOD["hc05"]["pos"], *MOD["hc05"]["size"][:2], MOD["hc05"]["size"][2], "#d7bde2", "#6c3483"),
]

# 插座：ref, 名称, x, y, 宽, 深, 说明（按 V5.2 网表编号）
SOCKETS = [
    ("J1", "OLED 4P", 22.0, 10.5, 2.54, 10.16, "I2C"),
    ("J2", "SU-03T 4P", 21.0, 2.5, 2.54, 10.16, "UART2"),
    ("J3", "DFPlayer 5P", 21.0, -11.5, 2.54, 12.7, "预留"),
    ("J4", "SWD 4P", 30.0, 29.0, 2.54, 10.16, "调试"),
    ("J5", "BAT 2S", -30.4, 23.0, 5.08, 2.54, "VBAT"),
    ("J6", "6V IN", -30.4, 15.0, 5.08, 2.54, "VBAT"),
    ("J7", "PCA 6P", -26.0, 5.0, 2.54, 15.24, "I2C/3V3"),
    ("J8", "6V OUT", -30.4, -8.0, 5.08, 2.54, "6V"),
    ("J9", "MPU 8P", 10.5, -29.8, 2.54, 20.32, "I2C"),
    ("J10", "HC-05 6P", -26.0, -32.0, 2.54, 15.24, "UART1"),
    ("J11", "5V IN", -30.4, 7.0, 5.08, 2.54, "VBAT"),
    ("J12", "5V OUT", -30.4, -1.0, 5.08, 2.54, "5V"),
    ("J13", "TP5100", 0.0, 37.0, 5.08, 2.54, "充电"),
]
THT = [("R1", "4.7k", -31.0, 14.0), ("R2", "4.7k", -31.0, 9.0),
       ("R3", "100k", -31.0, 4.0), ("R4", "33k", -31.0, -1.0),
       ("R5", "10k", -31.0, -6.0)]


def draw_sch():
    fig, ax = plt.subplots(figsize=(15.2, 10.2))
    ax.set_xlim(0, 218); ax.set_ylim(0, 152); ax.axis("off")
    ax.set_title("B 方案原理框图：66×80 THT 背板 + 模块插拔（无 SMT）", fontsize=13, pad=8)

    def blk(x, y, w, h, title, sub="", fc="#eef3f9", ec="#1f4e79"):
        ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h,
                                    boxstyle="round,pad=1.0,rounding_size=2",
                                    fc=fc, ec=ec, lw=1.1, zorder=4))
        ax.text(x, y + (4 if sub else 0), title, ha="center", va="center", fontsize=8.6, zorder=5)
        if sub:
            ax.text(x, y - 5.0, sub, ha="center", va="center", fontsize=7.0, color="#444", zorder=5)

    def wire(pts, c="#333", lw=1.3, ls="-"):
        xs, ys = zip(*pts)
        ax.plot(xs, ys, color=c, lw=lw, ls=ls, zorder=2, solid_capstyle="round")

    def tag(x, y, text, c="#333", fs=7.0):
        ax.text(x, y, text, fontsize=fs, color=c, ha="center", va="center",
                bbox=dict(fc="white", ec="none", pad=0.7), zorder=6)

    blk(30, 137, 36, 15, "2S 18650", "6.0–8.4 V / 95 g", "#fdf0d5", "#8a6d1f")
    blk(77, 137, 30, 15, "保护板 + 开关", "10 A", "#fdf0d5", "#8a6d1f")
    blk(123, 137, 36, 15, "6 V / 8 A + 5 V / 1 A", "舵机轨 / 逻辑轨", "#fde2e2", "#a33")
    blk(172, 137, 34, 15, "Black Pill 3.3V", "核心板 LDO", "#fde2e2", "#a33")
    wire([(48, 137), (62, 137)], "#8a6d1f", 2.2)
    wire([(92, 137), (105, 137)], "#8a6d1f", 2.2)
    wire([(141, 137), (155, 137)], "#c0392b", 2.2)

    blk(82, 88, 46, 34, "STM32F411 Black Pill",
        "100 MHz · 512 KB · 128 KB\n2×20 排母插拔 · USB/SWD", "#e8f0fb")
    blk(30, 104, 36, 26, "SU-03T 离线语音",
        "USART2 · 9600 · 5 V / 60 mA\n唤醒词 + ≤150 命令词\n内置 1.8 W 功放", "#eaf5ea", "#2e7d32")
    blk(30, 68, 36, 22, "HC-05 排母（可插拔）",
        "USART1 · 115200 · 5 V\n经典蓝牙 SPP", "#eaf5ea", "#2e7d32")
    blk(30, 34, 36, 22, "DFPlayer（预留）",
        "PB8/PB9 软串口 · 9600 · 5 V\nTF 卡 / 3 W 功放", "#f4f4f4", "#777")
    blk(82, 24, 32, 16, "Ø20 喇叭", "8 Ω · 2 W", "#f6eef8", "#8e44ad")

    blk(136, 104, 38, 24, "舵机输出 16 路",
        "PCA CH0–15\n主用 13 + 预留 3\n50 Hz · 12 bit", "#e8f0fb")
    blk(136, 54, 38, 26, "PCA9685 模块 ×1",
        "0x40 · 50 Hz\n插拔 · 板载 1000 µF", "#e8f0fb")
    blk(182, 104, 34, 20, "MPU6050 + OLED", "0x68 / 0x3C", "#e8f0fb")
    blk(198, 70, 26, 16, "USB-C", "供电 + 串口", "#f0f0f0", "#555")
    blk(198, 44, 26, 14, "SWD + 按键", "调试 / 复位", "#f0f0f0", "#555")
    blk(198, 18, 26, 14, "电池分压", "100k/33k → ADC", "#f0f0f0", "#555")

    wire([(59, 100), (48, 100)], "#2e7d32", 1.6)
    wire([(59, 84), (52, 84), (52, 68), (48, 68)], "#2e7d32", 1.6)
    wire([(59, 76), (50, 76), (50, 34), (48, 34)], "#2e7d32", 1.6)
    tag(49.5, 94, "USART2\n9600", "#2e7d32", 6.4)
    tag(49.5, 76.5, "USART1\n115200", "#2e7d32", 6.4)
    tag(49.0, 58, "USART6\n9600", "#2e7d32", 6.4)

    wire([(105, 78), (112, 78), (112, 54), (117, 54)], "#1f4e79", 1.6)
    wire([(112, 54), (112, 90), (165, 90), (165, 104)], "#1f4e79", 1.6)
    tag(118, 70, "I2C1\n400 kHz", "#1f4e79", 6.6)
    wire([(136, 67), (136, 92)], "#1f4e79", 1.6)
    tag(131, 80, "PWM×16", "#1f4e79", 6.2)
    wire([(48, 100), (12, 100), (12, 24), (66, 24)], "#8e44ad", 1.4, (0, (4, 2)))
    tag(37, 15, "SPK±（DFPlayer 时 0Ω 二选一）", "#8e44ad", 6.6)

    wire([(105, 88), (185, 88), (185, 70)], "#555", 1.2, (0, (3, 2)))
    tag(168, 84, "USB FS", "#555", 6.2)
    wire([(105, 84), (160, 84), (160, 44), (185, 44)], "#555", 1.2, (0, (3, 2)))
    tag(165, 60, "SWD", "#555", 6.2)
    wire([(105, 80), (112, 80), (112, 18), (185, 18)], "#555", 1.2, (0, (3, 2)))
    tag(120, 26, "VBAT_ADC", "#555", 6.2)

    for x, y0, y1 in ((30, 120, 117), (136, 128, 116), (182, 128, 114)):
        wire([(x, y0), (x, y1)], "#c0392b", 1.1, (0, (3, 2)))
        ax.plot(x, y1 - 1, "o", ms=3.2, color="#c0392b", zorder=5)
    wire([(198, 128), (214, 128), (214, 70), (211, 70)], "#c0392b", 1.1, (0, (3, 2)))
    ax.plot(211, 70, "o", ms=3.2, color="#c0392b", zorder=5)
    wire([(172, 129), (172, 114)], "#e67e22", 1.1, (0, (3, 2)))
    ax.plot(172, 114, "o", ms=3.2, color="#e67e22", zorder=5)
    ax.text(140, 125, "5 V", color="#c0392b", fontsize=8, ha="center")
    ax.text(176, 124, "3V3", color="#e67e22", fontsize=8, ha="center")

    ax.text(82, 8, "全部连接经 66×80 THT 背板：2.54 排针/排母手焊，无贴片", fontsize=8,
            ha="center", bbox=dict(fc="#fffdf5", ec="#d6c68a", lw=0.7, pad=3))
    lg = [("5 V", "#c0392b"), ("3.3 V", "#e67e22"), ("I2C1", "#1f4e79"),
          ("UART", "#2e7d32"), ("音频", "#8e44ad")]
    for i, (t, c) in enumerate(lg):
        ax.plot([130 + i * 16, 136 + i * 16], [8, 8], color=c, lw=2)
        ax.text(138 + i * 16, 8, t, fontsize=6.6, va="center")

    fig.tight_layout()
    p = FIG / "fig48_原理框图.png"
    fig.savefig(p, dpi=180)
    plt.close(fig)
    return p


def draw_layout():
    fig, ax = plt.subplots(figsize=(10.4, 11.6))
    ax.set_xlim(-42, 42); ax.set_ylim(-48, 50); ax.set_aspect("equal")
    ax.add_patch(mp.Rectangle((-BW / 2, -BH / 2), BW, BH, fc="#1f6b3a", ec="#0d3a1f", lw=1.6, zorder=1))
    ax.add_patch(mp.Rectangle((-BW / 2 + 1.2, -BH / 2 + 1.2), BW - 2.4, BH - 2.4,
                              fc="#2e8b57", ec="none", zorder=1))
    for hx, hy in BP["holes"]:
        ax.add_patch(mp.Circle((hx, hy), 2.6, fc="#d9d9d9", ec="#7f8c8d", lw=0.8, zorder=2))
        ax.add_patch(mp.Circle((hx, hy), BP["hole_d_mm"] / 2, fc="white", ec="#555", lw=0.8, zorder=3))
        ax.text(hx, hy - 4.3, f"({hx:+.0f},{hy:+.0f})", ha="center", fontsize=5.4, color="#555")

    for ref, name, x, y, w, h, hgt, fc, ec in MODULES:
        ax.add_patch(mp.Rectangle((x - w / 2, y - h / 2), w, h, fc=fc, ec=ec,
                                  lw=1.1, alpha=0.28, ls="--", zorder=3))
        ax.text(x, y + 2.2, f"{ref} {name}", ha="center", fontsize=6.6, color=ec, zorder=5)
        ax.text(x, y - 1.5, f"{w:.0f}×{h:.0f}×{hgt:.0f}", ha="center", fontsize=5.4, color=ec, zorder=5)

    for ref, name, x, y, w, h, note in SOCKETS:
        ax.add_patch(mp.Rectangle((x - w / 2, y - h / 2), w, h, fc="#c0392b", ec="#7b241c",
                                  lw=0.6, zorder=4))
        ax.text(x, y, ref, fontsize=4.8, color="white", ha="center", va="center", zorder=5)
    for ref, val, x, y in THT:
        ax.add_patch(mp.Rectangle((x - 1.2, y - 2.0), 2.4, 4.0, fc="#f5cba7", ec="#a04000", lw=0.5, zorder=4))
        ax.text(x + 2.2, y, f"{ref} {val}", fontsize=5.0, va="center", color="#7b241c", zorder=5)

    # 降压模块（板外，后壁立装）
    ax.add_patch(mp.Rectangle((-17.5, 41), 35, 6, fc="#f0b27a", ec="#a04000", lw=0.9, zorder=4))
    ax.text(0, 44, "6V/8A 降压（立装）", fontsize=6.4, ha="center", va="center", zorder=5)

    ax.annotate("", xy=(-BW / 2, -BH / 2 - 3.5), xytext=(BW / 2, -BH / 2 - 3.5),
                arrowprops=dict(arrowstyle="<->", lw=0.8, color="#333"))
    ax.text(0, -BH / 2 - 6.0, "66 mm", ha="center", fontsize=8)
    ax.annotate("", xy=(-BW / 2 - 3.5, -BH / 2), xytext=(-BW / 2 - 3.5, BH / 2),
                arrowprops=dict(arrowstyle="<->", lw=0.8, color="#333"))
    ax.text(-BW / 2 - 6.2, 0, "80 mm", va="center", fontsize=8, rotation=90)
    handles = [mp.Patch(fc="#f5b7b1", ec="#922b21", alpha=0.4, label="模块（插上）"),
               mp.Patch(fc="#c0392b", ec="#7b241c", label="2.54 插座"),
               mp.Patch(fc="#f5cba7", ec="#a04000", label="THT 阻容")]
    ax.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, 1.10), ncol=3,
              frameon=False, fontsize=8)
    ax.set_title("B 方案背板：66×80×1.6，双层 THT，4×M2（±30, ±37）", fontsize=12, pad=28)
    ax.set_xlabel("x / mm", fontsize=8); ax.set_ylabel("y / mm", fontsize=8)
    ax.grid(alpha=0.18, ls=":")
    ax.text(-40, -46, "模块在板上方；Black Pill 最高 18 mm，其余 ≤12 mm；板面 z −10", fontsize=6.4, color="#444")
    fig.tight_layout()
    p = FIG / "fig49_PCB布局.png"
    fig.savefig(p, dpi=190)
    plt.close(fig)
    return p


def check():
    inner_x = 2 * (B["hip_x"] - CFG["servo_body"]["MG996R"]["size"][0] / 2)
    inner_y = B["width"] - 2 * B["shell_thickness_mm"]
    print("=" * 76)
    print("B 方案背板校核（THT + 模块插拔）")
    print("=" * 76)
    print(f"  背板 {BW:.0f}×{BH:.0f}×{BT} mm；髋舵机之间净宽 {inner_x:.1f} mm，内腔深 {inner_y:.1f} mm："
          f"{'通过' if BW <= inner_x and BH <= inner_y else '超限'}")
    holes = " ".join(f"({hx:+.0f},{hy:+.0f})" for hx, hy in BP["holes"])
    print(f"  安装孔 4×Ø{BP['hole_d_mm']} @ {holes}：与 4 个下壳柱对位")
    top = max(m[6] for m in MODULES)
    room = (B["mount_from_hip_mm"] + B["height"]) - (BZ + BT / 2)
    print(f"  模块最高 {top:.0f} mm（Black Pill），板面到分型面 {room:.1f} mm："
          f"{'通过' if top <= room else '干涉'}")
    print(f"  降压立装 {BUCK['size'][0]:.0f}×{BUCK['size'][1]:.0f}×{BUCK['size'][2]:.0f} @ y={BUCK['pos'][1]:.0f}："
          f"后壁余量 {B['width'] / 2 - (BUCK['pos'][1] + BUCK['size'][1] / 2):.1f} mm")

    bad = []
    for i in range(len(MODULES)):
        for j in range(i + 1, len(MODULES)):
            a, b = MODULES[i], MODULES[j]
            if (abs(a[2] - b[2]) < (a[4] + b[4]) / 2 and abs(a[3] - b[3]) < (a[5] + b[5]) / 2):
                bad.append(f"{a[0]}/{b[0]}")
    print(f"  模块平面重叠：{'无' if not bad else bad}")
    inb = all(abs(s[2]) + s[4] / 2 <= BW / 2 and abs(s[3]) + s[5] / 2 <= BH / 2 for s in SOCKETS)
    print(f"  插座均在板内：{'是' if inb else '否'}")

    aux = EL.get("aux_mass_g", {})
    mass = (BP["mass_g"] + EL["mass_g"] + sum(aux.values())
            + CFG["layout"]["battery"]["mass_g"])
    print(f"  电子件质量：模块/屏/6V降压 {EL['mass_g']:.0f} + 背板 {BP['mass_g']:.0f}"
          f" + 语音/喇叭/线束/充电/开关/5V降压 {sum(aux.values()):.0f}"
          f" + 电池 {CFG['layout']['battery']['mass_g']:.0f} ≈ {mass:.0f} g")
    pw_path = BASE.parent / "sim" / "embedded" / "out" / "power.json"
    if pw_path.exists():
        pw = json.load(open(pw_path, encoding="utf-8"))["base"]
        i5 = 0.232
        i6_avg = (pw["avg_a"] * 7.4 * 0.9 - i5 * 5.0) / 6.0
        i6_peak = (pw["peak_a"] * 7.4 * 0.9 - i5 * 5.0) / 6.0
    else:
        i5, i6_avg, i6_peak = 0.232, 5.57, 6.50
    print(f"  6V 舵机轨 均值 {i6_avg:.2f} A / 峰值 {i6_peak:.2f} A ≤ 8 A："
          f"{'通过' if i6_peak <= 8.0 else '超限'}（余量 {8.0 - i6_peak:.2f} A）")
    print(f"  5V 逻辑轨 {i5:.3f} A ≤ 1 A：{'通过' if i5 <= 1.0 else '超限'}")


def netlist():
    rows = [
        ("VBAT", "J5-1 / J6-1 / J11-1 / J13-1", "BAT / 6V IN / 5V IN / TP5100", "2S 7.4 V"),
        ("GND", "J5-2 / J6-2 / J8-2 / J11-2 / J12-2 / J13-2", "GND", "功率地/逻辑地单点共地"),
        ("6V", "J8-1 / C1 / C2 / C3", "6V OUT", "舵机轨 6 V / 8 A"),
        ("5V", "U1-11 / J1-1 / J2-1 / J3-1 / J10-1 / J12-1", "5V OUT", "OLED/语音/DFPlayer/HC-05"),
        ("3V3", "U1-21 / J4-1 / J7-1 / J9-1 / R1-1 / R2-1 / R5-2", "3V3", "PCA VCC/MPU/SWD/I2C 上拉/OE 上拉"),
        ("SCL", "U1-17 / J1-3 / J7-3 / J9-3 / R1-2", "I2C1_SCL", "4.7k → 3V3"),
        ("SDA", "U1-3 / J1-4 / J7-4 / J9-4 / R2-2", "I2C1_SDA", "4.7k → 3V3"),
        ("PCA_OE", "U1-4 / J7-5 / R5-1", "PB5", "低有效，10k 上拉到 3V3"),
        ("VOICE_RX", "PA2", "J2-4", "→ SU-03T RX"),
        ("VOICE_TX", "PA3", "J2-3", "← SU-03T TX"),
        ("BT_RX", "PA9", "J10-3", "→ HC-05 RXD"),
        ("BT_TX", "PA10", "J10-4", "← HC-05 TXD"),
        ("DFP_RX", "PB8", "J3-3", "软串口 → DFPlayer RX（预留）"),
        ("DFP_TX", "PB9", "J3-4", "软串口 ← DFPlayer TX（预留）"),
        ("DFP_BUSY", "PA4", "J3-5", "播放同步"),
        ("VBAT_ADC", "PA1", "R3/R4", "100k/33k，6.6 V 阈值"),
        ("USB_DM/DP", "PA11/PA12", "Black Pill USB", "调试/供电"),
        ("SWDIO/SWCLK", "PA13/PA14", "J4", "调试"),
    ]
    for ch in range(16):
        grp = "主用" if ch < 13 else "预留"
        rows.append((f"SERVO_{ch}", f"PCA CH{ch}", "模块 3P 排针", grp))
    p = DATA / "netlist_v4.csv"
    with open(p, "w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["net", "连接", "引脚/功能", "备注"])
        w.writerows(rows)
    return p, len(rows)


def comps_csv():
    p = DATA / "pcb_components.csv"
    with open(p, "w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["ref", "name", "x_mm", "y_mm", "w_mm", "h_mm", "height_mm", "note"])
        for m in MODULES:
            w.writerow([m[0], m[1], m[2], m[3], m[4], m[5], m[6], "模块（插上）"])
        for s in SOCKETS:
            w.writerow([s[0], s[1], s[2], s[3], s[4], s[5], 8.5, s[6]])
        for r in THT:
            w.writerow([r[0], r[1], r[2], r[3], 2.4, 4.0, 6.0, "THT"])
    return p


def main():
    sp, lp = draw_sch(), draw_layout()
    check()
    np_, n = netlist()
    cp = comps_csv()
    print(f"  原理框图：{sp}")
    print(f"  布局图：{lp}")
    print(f"  网表：{np_}（{n} 条）")
    print(f"  元件表：{cp}")


if __name__ == "__main__":
    main()
