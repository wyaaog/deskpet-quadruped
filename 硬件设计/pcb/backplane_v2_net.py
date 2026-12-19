# -*- coding: utf-8 -*-
"""背板 v2 原理图初稿：电源树 + MCU 引脚表 + 连接器引脚定义 + 网络表
输出：backplane_v2_nets.csv、backplane_v2_sch.png
"""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
BASE = Path(__file__).resolve().parent

PINS = [
    ("PA1", "VBAT_ADC", "ADC1_IN1", "in"),
    ("PA2", "VOICE_RX", "USART2_TX", "out"),
    ("PA3", "VOICE_TX", "USART2_RX", "in"),
    ("PA4", "DFP_BUSY", "GPIO", "in"),
    ("PA9", "BT_RX", "USART1_TX", "out"),
    ("PA10", "BT_TX", "USART1_RX", "in"),
    ("PA13", "SWDIO", "SWD", "io"),
    ("PA14", "SWCLK", "SWD", "in"),
    ("PB0", "KEY", "GPIO", "in"),
    ("PB5", "PCA_OE", "GPIO", "out"),
    ("PB6", "I2C_SCL", "I2C1_SCL", "io"),
    ("PB7", "I2C_SDA", "I2C1_SDA", "io"),
    ("PB8", "DFP_RX", "GPIO", "out"),
    ("PB9", "DFP_TX", "GPIO", "in"),
]
CONNS = {
    "J1 OLED 4P": ["5V", "GND", "SCL", "SDA"],
    "J2 SU-03T 4P": ["5V", "GND", "TX", "RX"],
    "J3 DFPlayer 5P": ["5V", "GND", "RX", "TX", "BUSY"],
    "J4 SWD 4P": ["3V3", "SWDIO", "SWCLK", "GND"],
    "J5 电池 2P": ["VBAT", "GND"],
    "J6 6V 降压入 2P": ["VBAT", "GND"],
    "J7 PCA 6P": ["5V", "GND", "SCL", "SDA", "OE", "INT"],
    "J8 6V 伺服出 2P": ["6V", "GND"],
    "J9 MPU 8P": ["3V3", "GND", "SCL", "SDA", "XDA", "XCL", "AD0", "INT"],
    "J10 HC-05 6P": ["5V", "GND", "TXD", "RXD", "STATE", "EN"],
}
NETS = {
    "VBAT": ["J5.1", "J6.1", "R3.1", "TP5100+"],
    "GND": ["J5.2", "J6.2", "J8.2", "U1.G", "U2.G", "U3.G", "U4.G",
            "J1.2", "J2.2", "J3.2", "J4.4", "J9.2", "R4.2"],
    "5V": ["U1.5V", "J1.1", "J2.1", "J3.1", "J7.1", "J10.1", "U5.3"],
    "3V3": ["U1.3V3", "J4.1", "J9.1", "R1.2", "R2.2"],
    "6V": ["J8.1", "U6.2"],
    "SCL": ["U1.PB6", "J1.3", "J7.3", "J9.3", "R1.1"],
    "SDA": ["U1.PB7", "J1.4", "J7.4", "J9.4", "R2.1"],
    "PCA_OE": ["U1.PB5", "J7.5"],
    "VOICE_RX": ["U1.PA2", "J2.4"],
    "VOICE_TX": ["U1.PA3", "J2.3"],
    "BT_RX": ["U1.PA9", "J10.4"],
    "BT_TX": ["U1.PA10", "J10.3"],
    "DFP_RX": ["U1.PB8", "J3.3"],
    "DFP_TX": ["U1.PB9", "J3.4"],
    "DFP_BUSY": ["U1.PA4", "J3.5"],
    "SWDIO": ["U1.PA13", "J4.2"],
    "SWCLK": ["U1.PA14", "J4.3"],
    "VBAT_ADC": ["U1.PA1", "R3.2", "R4.1"],
    "KEY": ["U1.PB0", "SW1.1"],
}
SERVO = [("0", "外展 FL"), ("1", "外展 FR"), ("2", "外展 RL"), ("3", "外展 RR"),
         ("4", "俯仰 FL"), ("5", "俯仰 FR"), ("6", "俯仰 RL"), ("7", "俯仰 RR"),
         ("8", "膝 FL"), ("9", "膝 FR"), ("10", "膝 RL"), ("11", "膝 RR"),
         ("12", "尾")]


def box(ax, x, y, w, h, title, lines, fc="#eef4fa", ec="#4a6d8c", fs=7.2):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.4",
                                fc=fc, ec=ec, lw=1.1))
    ax.text(x + w / 2, y + h - 1.2, title, fontsize=fs + 0.6, ha="center",
            va="top", fontweight="bold")
    for i, t in enumerate(lines):
        ax.text(x + 1.2, y + h - 4.2 - i * 2.6, t, fontsize=fs, va="top")


def main():
    fig = plt.figure(figsize=(16.0, 9.4))
    a = fig.add_axes([0.01, 0.50, 0.31, 0.43])
    b = fig.add_axes([0.34, 0.50, 0.30, 0.43])
    c = fig.add_axes([0.66, 0.50, 0.33, 0.43])
    d = fig.add_axes([0.01, 0.03, 0.47, 0.42])
    e = fig.add_axes([0.50, 0.03, 0.49, 0.42])
    for ax in (a, b, c, d, e):
        ax.set_xlim(0, 100); ax.set_ylim(0, 100); ax.axis("off")

    # (a) 电源树
    a.set_title("(a) 电源树", fontsize=10)
    box(a, 6, 74, 40, 14, "2S 电池 7.4V", ["J5 → VBAT"], "#dff0d8", "#3c763d")
    box(a, 54, 74, 40, 16, "TP5100 2S 充电", ["Type-C 口 → 电池", "（独立模块，后壁）"], "#fcf8e3", "#8a6d3b")
    box(a, 6, 52, 40, 14, "6V/8A 降压", ["入 J6 ← VBAT", "出 → J8 → PCA V+"], "#d9edf7", "#31708f")
    box(a, 54, 52, 40, 14, "5V/1A 降压 U5", ["入 VBAT，出 5V", "→ 逻辑/模块"], "#d9edf7", "#31708f")
    box(a, 30, 30, 40, 14, "Black Pill 3V3", ["3.3V → MPU / SWD / 上拉"], "#e8e0f0", "#5b3a8c")
    for p, q in (((26, 74), (26, 68)), ((26, 52), (26, 45)), ((26, 74), (54, 78)),
                 ((74, 70), (74, 66)), ((26, 66), (54, 58))):
        a.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", color="#333", lw=1.0))
    box(a, 6, 8, 88, 14, "伺服轨", ["PCA 的 V+ 由 J8 提供 6 V；13 路舵机信号由 PCA9685 直接输出（板上 1×6 控制口）"], "#f2dede", "#a94442")

    # (b) MCU 引脚
    b.set_title("(b) STM32F411 Black Pill 引脚", fontsize=10)
    b.text(2, 94, "引脚", fontsize=7.6, fontweight="bold")
    b.text(14, 94, "网络", fontsize=7.6, fontweight="bold")
    b.text(40, 94, "功能", fontsize=7.6, fontweight="bold")
    for i, (pin, net, func, dr) in enumerate(PINS):
        b.text(2, 90 - i * 5.4, pin, fontsize=7.2)
        b.text(14, 90 - i * 5.4, net, fontsize=7.2)
        b.text(40, 90 - i * 5.4, func, fontsize=7.2)
    b.text(2, 90 - len(PINS) * 5.4 - 2,
           "电源：5V / 3V3 / GND；板载 PC13 LED；HSE 25 MHz 已含", fontsize=6.8, color="#555")

    # (c) 连接器
    c.set_title("(c) 背板连接器引脚", fontsize=10)
    y = 94
    for name, pins in list(CONNS.items())[:7]:
        c.text(2, y, name, fontsize=7.4, fontweight="bold"); y -= 4.2
        c.text(6, y, " / ".join(pins), fontsize=6.8, color="#333"); y -= 5.2
    y = 94
    for name, pins in list(CONNS.items())[7:]:
        c.text(54, y, name, fontsize=7.4, fontweight="bold"); y -= 4.2
        c.text(58, y, " / ".join(pins), fontsize=6.8, color="#333"); y -= 5.2

    # (d) 网络表
    d.set_title("(d) 关键网络（完整见 backplane_v2_nets.csv）", fontsize=10)
    y = 92
    for net, items in list(NETS.items()):
        d.text(2, y, net, fontsize=7.0, color="#1f4e79", fontweight="bold")
        d.text(18, y, "，".join(items), fontsize=6.6)
        y -= 4.7
        if y < 4:
            break

    # (e) 伺服通道 + 元件
    e.set_title("(e) PCA9685 伺服通道与板上分立件", fontsize=10)
    for i, (ch, name) in enumerate(SERVO):
        col = i // 7
        e.text(4 + col * 26, 92 - (i % 7) * 6.0, f"CH{ch:<2}  {name}", fontsize=7.0)
    e.text(54, 50, "分立件：\n· R1/R2 4.7k I2C 上拉\n· R3/R4 100k/33k 电池分压 → PA1\n"
                   "· SW1 用户键 → PB0（内部上拉）\n· U5 5V/1A 降压模块\n"
                   "· PCA 控制口 1×6：5V/GND/SCL/SDA/OE/INT", fontsize=6.8, va="top")

    fig.suptitle("背板 v2 原理图初稿 · STM32F411 + PCA9685 + MPU6050 + HC-05 + SU-03T",
                 fontsize=12, y=0.985)
    fig.savefig(BASE / "backplane_v2_sch.png", dpi=170, facecolor="white")

    with open(BASE / "backplane_v2_nets.csv", "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["net", "pins"])
        for net, items in NETS.items():
            w.writerow([net, " ".join(items)])
    print("  输出：backplane_v2_sch.png / backplane_v2_nets.csv")


if __name__ == "__main__":
    main()
