# -*- coding: utf-8 -*-
"""课堂展示用分模块原理图：总览 + 5 个模块

输出：docs/展示材料/figures/fig00~fig05_*.png
数据来源：硬件设计/pcb/backplane_v2_nets.csv、docs/大作业报告.md、嵌入式/firmware
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Arc, Circle, FancyBboxPatch

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

OUT = Path(__file__).resolve().parent.parent / "docs" / "展示材料" / "figures"
OUT.mkdir(parents=True, exist_ok=True)

INK = "#1f2937"
BLUE, BLUE_FC = "#1f4e79", "#eaf2fb"
GREEN, GREEN_FC = "#2e7d32", "#e9f5ea"
ORANGE, ORANGE_FC = "#d97706", "#fff4e5"
RED, RED_FC = "#c0392b", "#fdecea"
PURPLE, PURPLE_FC = "#6b3fa0", "#f3e9fb"
TEAL, TEAL_FC = "#0f766e", "#e6f4f1"
GRAY, GRAY_FC = "#64748b", "#f1f5f9"


def canvas(title, subtitle=""):
    fig, ax = plt.subplots(figsize=(16, 9))
    fig.subplots_adjust(left=0, right=1, top=1, bottom=0)
    fig.patch.set_facecolor("white")
    ax.set_xlim(0, 160)
    ax.set_ylim(0, 90)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.text(80, 87.2, title, ha="center", va="center", fontsize=17,
            fontweight="bold", color="#0f172a")
    if subtitle:
        ax.text(80, 83.2, subtitle, ha="center", va="center", fontsize=10.2, color="#475569")
    return fig, ax


def box(ax, x, y, w, h, title, lines=(), fc=BLUE_FC, ec=BLUE, tfs=10.8, fs=8.6,
        gap=3.0, lw=1.5, tc=None, align="left", ls="-"):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=1.3",
                                fc=fc, ec=ec, lw=lw, ls=ls, zorder=2))
    ax.text(x + w / 2, y + h - 2.9, title, ha="center", va="center", fontsize=tfs,
            fontweight="bold", color=tc or ec, zorder=3)
    for i, s in enumerate(lines):
        tx = x + w / 2 if align == "center" else x + 2.2
        ax.text(tx, y + h - 6.2 - i * gap, s, ha=align, va="center",
                fontsize=fs, color=INK, zorder=3)


def arrow(ax, p, q, color=INK, lw=1.7, ls="-", both=False, zorder=1, rad=0.0):
    ax.annotate("", xy=q, xytext=p,
                arrowprops=dict(arrowstyle="<|-|>" if both else "-|>", color=color, lw=lw,
                                ls=ls, shrinkA=0, shrinkB=0, mutation_scale=13,
                                connectionstyle=f"arc3,rad={rad}"), zorder=zorder)


def wire(ax, pts, color=INK, lw=1.7, ls="-", zorder=1):
    ax.plot([p[0] for p in pts], [p[1] for p in pts], color=color, lw=lw, ls=ls,
            solid_capstyle="round", solid_joinstyle="round", zorder=zorder)


def dot(ax, x, y, color=INK, r=0.55):
    ax.add_patch(Circle((x, y), r, fc=color, ec=color, zorder=4))


def txt(ax, x, y, s, color=INK, fs=8.2, ha="center", va="center", weight="normal",
        rot=0, bbox=False):
    kw = {}
    if bbox:
        kw["bbox"] = dict(fc="white", ec="none", pad=0.8, alpha=0.95)
    ax.text(x, y, s, color=color, fontsize=fs, ha=ha, va=va, fontweight=weight,
            rotation=rot, zorder=5, **kw)


def gnd(ax, x, y, color=INK, scale=1.0):
    wire(ax, [(x, y), (x, y - 1.2 * scale)], color, lw=1.4)
    for i, half in enumerate((1.7, 1.1, 0.55)):
        yy = y - (1.2 + i * 0.65) * scale
        wire(ax, [(x - half, yy), (x + half, yy)], color, lw=1.4)


def res_h(ax, x0, x1, y, label, color=INK, amp=1.3, fs=7.8):
    n = 6
    seg = (x1 - x0 - 1.2) / n
    pts = [(x0, y), (x0 + 0.6, y)]
    for i in range(n):
        pts.append((x0 + 0.6 + seg * (i + 0.5), y + (amp if i % 2 == 0 else -amp)))
    pts += [(x1 - 0.6, y), (x1, y)]
    ax.plot([p[0] for p in pts], [p[1] for p in pts], color=color, lw=1.5, zorder=3)
    txt(ax, (x0 + x1) / 2, y + amp + 1.5, label, color=color, fs=fs)


def res_v(ax, x, y0, y1, label, color=INK, amp=1.3, fs=7.8, side="right"):
    n = 6
    seg = (y1 - y0 - 1.2) / n
    pts = [(x, y0), (x, y0 + 0.6)]
    for i in range(n):
        pts.append((x + (amp if i % 2 == 0 else -amp), y0 + 0.6 + seg * (i + 0.5)))
    pts += [(x, y1 - 0.6), (x, y1)]
    ax.plot([p[0] for p in pts], [p[1] for p in pts], color=color, lw=1.5, zorder=3)
    dx = 2.4 if side == "right" else -2.4
    txt(ax, x + dx, (y0 + y1) / 2, label, color=color, fs=fs,
        ha="left" if side == "right" else "right")


def cap_v(ax, x, ytop, ybot, label, color=INK, fs=7.6, ly=None):
    ym = (ytop + ybot) / 2
    wire(ax, [(x, ytop), (x, ym + 0.55)], color, lw=1.4)
    wire(ax, [(x, ym - 0.55), (x, ybot)], color, lw=1.4)
    wire(ax, [(x - 2.3, ym + 0.55), (x + 2.3, ym + 0.55)], color, lw=2.2, zorder=3)
    wire(ax, [(x - 2.3, ym - 0.55), (x + 2.3, ym - 0.55)], color, lw=2.2, zorder=3)
    txt(ax, x, ym + 2.3 if ly is None else ly, label, color=color, fs=fs)


def badge(ax, x, y, w, h, s, fc, ec, fs=8.2):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.9",
                                fc=fc, ec=ec, lw=1.2, zorder=2))
    ax.text(x + w / 2, y + h / 2, s, ha="center", va="center", fontsize=fs,
            color=ec, fontweight="bold", zorder=3)


def save(fig, name):
    fig.savefig(OUT / f"{name}.png", dpi=170, facecolor="white")
    plt.close(fig)
    print("  ->", OUT / f"{name}.png")


# ---------------------------------------------------------------- fig00 总览
def fig00():
    fig, ax = canvas("桌宠四足机器人 V5.2 · 系统总览",
                     "STM32F411 ｜ 13 路舵机（4×MG996R 俯仰 + 9×MG90S）｜ 整机 0.9995 kg ｜ 2S 18650 → 6 V/8 A 舵机轨 + 5 V/1 A 逻辑轨")

    # 电源列
    box(ax, 10, 62, 38, 15, "2S 18650 · 7.4 V（6.0–8.4 V）",
        ["2600 / 3000 mAh · 保护板 + 开关 · 95 g",
         "TP5100 充电（Type-C）· 分压→PA1（6.6 V 告警）"],
        fc=GREEN_FC, ec=GREEN, fs=8.2, gap=3.0)
    box(ax, 10, 42, 38, 13, "6 V / 8 A 降压（舵机轨）",
        ["→ PCA9685 V+（J8 / J7）· 13 路舵机",
         "峰值 ≈ 6.5 A · 余量 1.5 A"],
        fc=ORANGE_FC, ec=ORANGE, fs=8.2, gap=2.9)
    box(ax, 10, 22, 38, 13, "5 V / 1 A 降压（逻辑轨）",
        ["→ MCU / OLED / 蓝牙 / 语音",
         "负载 ≈ 0.23 A · 余量 0.77 A"],
        fc=GREEN_FC, ec=GREEN, fs=8.2, gap=2.9)
    box(ax, 10, 4, 38, 12, "Black Pill 板载 3.3 V LDO",
        ["3V3 → PCA VCC / MPU6050 / 4.7k 上拉 / SWD"],
        fc=PURPLE_FC, ec=PURPLE, fs=8.4)

    # VBAT 母线
    wire(ax, [(10, 68), (5.5, 68), (5.5, 28.5)], GREEN, lw=1.9)
    arrow(ax, (5.5, 48.5), (10, 48.5), GREEN)
    arrow(ax, (5.5, 28.5), (10, 28.5), GREEN)
    txt(ax, 3.2, 48, "VBAT", GREEN, fs=7.8, rot=90, weight="bold")
    arrow(ax, (29, 22), (29, 16), ORANGE)

    # 主控
    box(ax, 56, 44, 44, 28, "STM32F411 Black Pill",
        ["Cortex-M4F 100 MHz · 512 KB / 128 KB",
         "HSE 25 MHz → PLL（M25 N400 P4）",
         "SWD · KEY(PB0) · 状态灯 PC13",
         "10 ms 节拍：gait → robot → PCA → OLED"],
        fc=BLUE_FC, ec=BLUE, fs=8.6, gap=3.1)

    # PCA9685
    box(ax, 56, 10, 44, 24, "PCA9685 · 0x40 · 16 路 PWM",
        ["I2C1 400 kHz（PB6/PB7，4.7k 上拉）",
         "50 Hz · 12 bit · VCC 3.3 V · V+ 6 V",
         "CH0–3 外展 · CH4–7 俯仰 · CH8–11 膝",
         "CH12 尾 · CH13–15 预留 · OE←PB5"],
        fc=ORANGE_FC, ec=ORANGE, fs=8.4, gap=3.0)
    arrow(ax, (78, 44), (78, 34), BLUE, lw=1.9, both=True)
    txt(ax, 79.5, 39, "I2C1 + OE", BLUE, fs=7.8, ha="left")

    # 电源 → 主控 / PCA
    wire(ax, [(48, 48.5), (52, 48.5), (52, 18.5), (56, 18.5)], ORANGE, lw=1.7, ls="--")
    txt(ax, 52, 21.5, "6 V", ORANGE, fs=7.8, rot=90, weight="bold")
    wire(ax, [(48, 28.5), (52, 28.5), (52, 62), (56, 62)], GREEN, lw=1.7)
    wire(ax, [(52, 28.5), (52, 26), (56, 26)], GREEN, lw=1.7)
    dot(ax, 52, 28.5, GREEN)
    txt(ax, 52, 58, "5 V", GREEN, fs=7.8, rot=90, weight="bold")

    # 右侧外设
    box(ax, 108, 68, 49, 12, "OLED SSD1306 · 0x3C（J1）",
        ["128×64 · 8 页帧缓存 · I2C1",
         "整帧 23.98 ms → 分页 3.03 ms / 页"],
        fc=BLUE_FC, ec=BLUE, fs=8.2, gap=2.9)
    box(ax, 108, 54, 49, 12, "MPU6050 · 0x68（J9）",
        ["3V3 · 姿态 / 跌倒检测（硬件已留）",
         "注：固件尚未读取，待接驱动"],
        fc=GRAY_FC, ec=GRAY, fs=8.2, gap=2.9)
    box(ax, 108, 40, 49, 12, "HC-05 蓝牙 · J10 · USART1 115200",
        ["PA9(TX) / PA10(RX) · 手机 / 上位机"],
        fc=TEAL_FC, ec=TEAL, fs=8.4)
    box(ax, 108, 26, 49, 12, "SU-03T 语音 · J2 · USART2 9600",
        ["PA2(TX) / PA3(RX) · 离线唤醒（预留）"],
        fc=TEAL_FC, ec=TEAL, fs=8.4)
    box(ax, 108, 5, 49, 17, "13 路舵机（6 V 轨）",
        ["4× MG996R 俯仰 + 9× MG90S（外展/膝/尾）",
         "PWM 50 Hz · 12 bit · 整机 0.9995 kg",
         "膝 2:1 连杆：峰值 86% 不饱和 · 转向外展仍触限"],
        fc=RED_FC, ec=RED, fs=8.2, gap=3.0)

    # 总线
    wire(ax, [(100, 62), (104, 62)], BLUE, lw=1.7)
    wire(ax, [(104, 60), (104, 74)], BLUE, lw=1.7)
    dot(ax, 104, 62, BLUE)
    arrow(ax, (104, 74), (108, 74), BLUE)
    arrow(ax, (104, 60), (108, 60), BLUE)
    txt(ax, 104, 77.2, "I2C1 400 kHz", BLUE, fs=7.8)

    wire(ax, [(100, 49), (105, 49), (105, 46), (108, 46)], TEAL, lw=1.7)
    txt(ax, 102.5, 50.8, "USART1", TEAL, fs=7.6)
    wire(ax, [(96, 44), (96, 39), (106, 39), (106, 32), (108, 32)], TEAL, lw=1.7)
    txt(ax, 101, 40.6, "USART2", TEAL, fs=7.6)

    wire(ax, [(100, 18), (104, 18), (104, 14), (108, 14)], RED, lw=1.7)
    txt(ax, 104, 21.2, "PWM CH0–12", RED, fs=7.8)

    txt(ax, 2.5, 1.2, "注：数据源 参数 params_v4.json · 网表 deskpet_backplane_v5_netlist.txt · 固件 firmware/ ；"
        "MPU6050 / SU-03T / DFPlayer 为硬件预留，当前固件未接入驱动。", "#64748b", fs=8.0, ha="left")
    save(fig, "fig00_系统总览")


# ---------------------------------------------------------------- fig01 电源
def fig01():
    fig, ax = canvas("模块一 · 电源与电池采样：2S 18650 → 6 V / 8 A 舵机轨 + 5 V / 1 A 逻辑轨",
                     "对应代码：port/stm32/stm32_port.c · hal_adc_mv() ｜ 仿真：sim/embedded/sim_power.py、sim_circuit.py")

    box(ax, 4, 62, 30, 15, "2S 18650 · 7.4 V",
        ["6.0–8.4 V · 3000 mAh 低内阻", "保护板 10 A + 总开关 + 8 A 保险丝", "J5 / J6 ← VBAT（防反接）"],
        fc=GREEN_FC, ec=GREEN, fs=8.2, gap=2.9)
    box(ax, 40, 74, 36, 6.5, "TP5100 2S 充电（Type-C → 电池）", [],
        fc=GREEN_FC, ec=GREEN, tfs=8.8)
    arrow(ax, (40, 77.2), (34, 75.5), GREEN)

    # VBAT 母线
    wire(ax, [(34, 68), (38.5, 68), (38.5, 14)], GREEN, lw=2.0)
    dot(ax, 38.5, 62, GREEN)
    dot(ax, 38.5, 44, GREEN)

    box(ax, 44, 56, 36, 12, "6 V / 8 A 降压模块",
        ["入：VBAT（J6）· 出：6 V 舵机轨", "峰值 6.5 A → 余量 1.5 A"],
        fc=ORANGE_FC, ec=ORANGE, fs=8.4)
    arrow(ax, (38.5, 62), (44, 62), ORANGE)

    box(ax, 44, 38, 36, 12, "5 V / 1 A 降压 U5",
        ["入：VBAT · 出：5 V 逻辑轨", "负载 0.23 A → 余量 0.77 A"],
        fc=GREEN_FC, ec=GREEN, fs=8.4)
    arrow(ax, (38.5, 44), (44, 44), GREEN)

    box(ax, 44, 20, 36, 12, "Black Pill 板载 3.3 V LDO",
        ["入：5 V · 出：3V3", "供 MPU6050 / 上拉 / SWD"],
        fc=PURPLE_FC, ec=PURPLE, fs=8.4)
    arrow(ax, (62, 38), (62, 32), GREEN)

    # 电池分压
    wire(ax, [(38.5, 14), (44, 14)], GREEN, lw=1.8)
    res_h(ax, 44, 53, 14, "R3 100k", INK)
    wire(ax, [(53, 14), (57, 14)], INK)
    dot(ax, 57, 14, INK)
    res_v(ax, 57, 6.5, 14, "R4 33k", INK, side="left")
    gnd(ax, 57, 6.5)
    arrow(ax, (57, 13.5), (70, 13.5), INK)
    txt(ax, 60.5, 16.5, "VBAT_ADC", INK, fs=7.8)

    box(ax, 70, 5, 34, 15, "PA1 / ADC1_IN1（12 bit）",
        ["V_PA1 = VBAT × 33/133 = 0.2481 VBAT", "6.6 V → 1.638 V（告警阈值）", "固件：raw/4095 × 3.3 × 4.03"],
        fc=GRAY_FC, ec=GRAY, fs=8.2, gap=2.9)

    # 6V 轨 + 电容
    wire(ax, [(80, 62), (108, 62)], ORANGE, lw=2.0)
    for cx, cap_label in ((85.5, "2200µF"), (92.5, "0.1µF"), (99.5, "1000µF")):
        cap_v(ax, cx, 62, 55.5, cap_label, ORANGE, ly=64.0)
        gnd(ax, cx, 55.5, ORANGE, scale=0.8)
        dot(ax, cx, 62, ORANGE)
    arrow(ax, (101.5, 62), (108, 62), ORANGE)
    box(ax, 108, 54, 48, 16, "PCA9685 V+ → 13 路舵机（6 V）",
        ["4× MG996R 俯仰 + 9× MG90S（外展/膝/尾）", "50 Hz PWM · 整机 0.9995 kg（含补全电子件）· 6 V 轨峰值 6.5 A", "2200µF + 0.1µF 入口 · 1000µF 就近"],
        fc=ORANGE_FC, ec=ORANGE, fs=8.1, gap=3.0)

    box(ax, 108, 34, 48, 16, "5 V 逻辑轨（1 A）",
        ["Black Pill 5V · OLED · HC-05", "SU-03T · DFPlayer · 5V 逻辑负载", "单点共地：功率地 / 逻辑地汇于电池负端"],
        fc=GREEN_FC, ec=GREEN, fs=8.3, gap=3.0)
    arrow(ax, (80, 44), (108, 44), GREEN)

    box(ax, 108, 19, 48, 13, "3V3 逻辑轨",
        ["PCA9685 VCC（J7）· MPU6050（J9）", "R1/R2 4.7k I2C 上拉 · R5 10k OE 上拉 · SWD J4"],
        fc=PURPLE_FC, ec=PURPLE, fs=8.2, gap=2.9)
    arrow(ax, (80, 26), (108, 26), PURPLE)

    box(ax, 108, 3, 48, 14, "采样校核（sim_circuit.py）",
        ["12 bit：0.806 mV/LSB @引脚 ≈ 3.25 mV @电池", "满量程上限 13.30 V · 固件系数 4.03",
         "6.0/6.6/7.4/8.4 V 误差 < ±2 mV；欠压降速待实现"],
        fc=GRAY_FC, ec=GRAY, fs=7.9, gap=2.9)

    txt(ax, 4, 1.2, "说明：V5.2 2S 政策限制版（俯仰 MG996R + 外展/膝/尾 MG90S）；6 V 轨峰值 6.5 A，8 A 余量 1.5 A；逻辑 5 V / 1 A；ADC 参考 3.3 V，欠压阈值 6.6 V。",
        "#64748b", fs=8.0, ha="left")
    save(fig, "fig01_模块一_电源")


# ---------------------------------------------------------------- fig02 主控
def fig02():
    fig, ax = canvas("模块二 · 主控最小系统：STM32F411 Black Pill（100 MHz）",
                     "对应代码：port/stm32/main.c ｜ 仿真：Renode 固件级启动、sim/embedded/sim_sched.py")

    box(ax, 56, 26, 48, 42, "STM32F411CEU6 · Black Pill",
        ["Cortex-M4F · 100 MHz · 512 KB Flash / 128 KB RAM",
         "HSE 25 MHz → PLL：M=25, N=400, P=4 → 100 MHz",
         "AHB 100 MHz · APB1 50 MHz · APB2 100 MHz",
         "SysTick 1 ms（HAL_GetTick）",
         "10 ms 节拍：behavior_tick → robot_step",
         "→ robot_apply → face_flush_step（1 页 OLED）",
         "Flash 等待周期 3 · 电压档 Scale1"],
        fc=BLUE_FC, ec=BLUE, fs=8.4, gap=3.2)

    box(ax, 4, 60, 42, 15, "25 MHz 无源晶振（HSE）",
        ["PH0 / PH1 · 板载晶振",
         "25 ÷ 25 × 400 ÷ 4 = 100 MHz"],
        fc=ORANGE_FC, ec=ORANGE, fs=8.4, gap=3.0)
    arrow(ax, (46, 66), (56, 62), ORANGE)
    txt(ax, 50, 66.5, "HSE", ORANGE, fs=7.8)

    box(ax, 4, 40, 42, 15, "供电：5 V → 板载 3.3 V LDO",
        ["5 V ← 5 V 轨（排母）· Type-C 也可供电", "板载 3V3 输出 → 3V3 轨", "USB FS：PA11 / PA12（仅供电/调试）"],
        fc=GREEN_FC, ec=GREEN, fs=8.2, gap=3.0)
    arrow(ax, (46, 47.5), (56, 48), GREEN)
    txt(ax, 50, 49.2, "5V", GREEN, fs=7.8)

    box(ax, 4, 20, 42, 15, "复位与启动",
        ["NRST 复位按键（板载）", "BOOT0 下拉 → 从 Flash 启动"],
        fc=GRAY_FC, ec=GRAY, fs=8.4, gap=3.0)
    arrow(ax, (46, 27.5), (56, 31), GRAY)

    box(ax, 110, 60, 46, 15, "J4 · SWD 4P 调试口",
        ["3V3 / SWDIO(PA13) / SWCLK(PA14) / GND", "Keil MDK + ST-Link 烧录调试"],
        fc=PURPLE_FC, ec=PURPLE, fs=8.3, gap=3.0)
    arrow(ax, (104, 62), (110, 67.5), PURPLE, both=True)
    txt(ax, 107, 69.5, "SWD", PURPLE, fs=7.8)

    box(ax, 110, 42, 46, 14, "用户按键 SW1 → PB0",
        ["内部上拉 · 按下为低（预留）"],
        fc=GRAY_FC, ec=GRAY, fs=8.4)
    arrow(ax, (104, 48), (110, 49), GRAY)

    box(ax, 110, 25, 46, 13, "状态灯 PC13",
        ["低电平点亮（板载 LED）"],
        fc=GRAY_FC, ec=GRAY, fs=8.4)
    arrow(ax, (104, 36), (110, 31.5), GRAY)

    box(ax, 4, 3, 100, 14, "主循环节拍（main.c，10 ms 截止期）",
        ["uart 轮询 → behavior_tick → robot_step → robot_apply → face_flush_step（每次 1 页 OLED）",
         "时序仿真：步态 100 Hz · 表情 12.5 fps · CPU 59.3% · OLED 总线 30.3%"],
        fc=BLUE_FC, ec=BLUE, fs=8.4, gap=3.1)

    box(ax, 108, 3, 48, 14, "Renode 固件级仿真（sim/renode）",
        ["exit_code 0 · booted true · faults []", "heartbeats 3 · USART1 → 'R\\nR\\nR\\n'", "PASS（2 s 内 3 个心跳）"],
        fc=TEAL_FC, ec=TEAL, fs=8.3, gap=2.9)
    save(fig, "fig02_模块二_主控")


# ---------------------------------------------------------------- fig03 舵机驱动
def fig03():
    fig, ax = canvas("模块三 · 舵机驱动链：I2C1 → PCA9685 → 13 路 50 Hz / 12 bit PWM",
                     "对应代码：port/stm32/stm32_port.c、app/pet_params.h ｜ 仿真：sim_circuit.py（映射 / 总线）+ MuJoCo 力矩校核")

    box(ax, 3, 52, 28, 22, "STM32F411",
        ["PB6 → I2C1_SCL", "PB7 → I2C1_SDA", "PB5 → PCA_OE（低有效）", "I2C1 400 kHz"],
        fc=BLUE_FC, ec=BLUE, fs=8.2, gap=2.9)

    # I2C 总线 + 上拉（R2 竖线跨过 SCL 处画跨线弧）
    wire(ax, [(31, 66), (62, 66)], BLUE, lw=1.9)
    wire(ax, [(31, 60), (62, 60)], BLUE, lw=1.9)
    txt(ax, 34.3, 67.6, "SCL", BLUE, fs=7.8)
    txt(ax, 34.3, 58.4, "SDA", BLUE, fs=7.8)

    wire(ax, [(38, 66), (38, 68.5)], BLUE, lw=1.4)
    res_v(ax, 38, 68.5, 74.5, "R1 4.7k", INK, fs=7.6, side="right")
    wire(ax, [(38, 74.5), (38, 76.5)], BLUE, lw=1.4)

    wire(ax, [(52, 60), (52, 65.2)], BLUE, lw=1.4)
    ax.add_patch(Arc((52, 66), 1.8, 1.8, theta1=0, theta2=180, color=BLUE, lw=1.4, zorder=4))
    wire(ax, [(52, 66.9), (52, 68.5)], BLUE, lw=1.4)
    res_v(ax, 52, 68.5, 74.5, "R2 4.7k", INK, fs=7.6, side="right")
    wire(ax, [(52, 74.5), (52, 76.5)], BLUE, lw=1.4)

    wire(ax, [(34, 76.5), (56, 76.5)], BLUE, lw=1.6)
    txt(ax, 45, 78.6, "3V3（I2C 上拉）", BLUE, fs=7.8, weight="bold")

    # OE
    wire(ax, [(31, 54), (57, 54), (57, 47.5), (62, 47.5)], INK, lw=1.5)
    txt(ax, 44, 55.5, "PCA_OE", INK, fs=7.6)

    # PCA9685
    box(ax, 62, 40, 44, 34, "PCA9685 模块 · 0x40",
        ["16 路 · 12 bit PWM · 内部 25 MHz 振荡器",
         "PRESCALE = 121 → 50.03 Hz",
         "VCC = 3.3 V（逻辑）· V+ = 6 V（舵机）",
         "A0–A5 = 0 → 7 bit 地址 0x40",
         "OE ← PB5（J7.5）· R5 10k 上拉到 3V3 · INT 未用",
         "I2C 写：LED0_ON_L + 4×CH（5 B）"],
        fc=ORANGE_FC, ec=ORANGE, fs=8.2, gap=3.0)
    badge(ax, 66, 75.2, 16, 4.2, "3.3 V → VCC", GREEN_FC, GREEN, fs=7.8)
    badge(ax, 86, 75.2, 16, 4.2, "6 V → V+", ORANGE_FC, ORANGE, fs=7.8)

    # PWM 输出母线
    wire(ax, [(106, 57), (109.5, 57)], ORANGE, lw=1.8)
    wire(ax, [(109.5, 21), (109.5, 73)], ORANGE, lw=1.8)
    dot(ax, 109.5, 57, ORANGE)

    rows = [
        (73, "CH0–3 外展 ×4 · MG90S", "FL / FR / RL / RR（±25°）", BLUE_FC, BLUE),
        (60, "CH4–7 俯仰 ×4 · MG996R", "FL / FR / RL / RR（大腿）", BLUE_FC, BLUE),
        (47, "CH8–11 膝 ×4 · MG90S", "FL / FR / RL / RR（小腿 · 2:1 连杆）", BLUE_FC, BLUE),
        (34, "CH12 尾 · MG90S", "±35° · 与步态同频 1.3 Hz", BLUE_FC, BLUE),
        (21, "CH13–15 预留 ×3", "同一 6 V 轨 / 模块 3P 排针", GRAY_FC, GRAY),
    ]
    for cy, t, sub, fc, ec in rows:
        box(ax, 112, cy - 5, 45, 10, t, [sub], fc=fc, ec=ec, tfs=9.8, fs=8.2, gap=2.7)
        arrow(ax, (109.5, cy), (112, cy), ORANGE, lw=1.6)

    box(ax, 3, 3, 52, 28, "PWM 映射与总线开销（sim_circuit.py）",
        ["us = 1500 + rad × 636.62（限幅 500–2500 µs）",
         "OFF = us / 20000 × 4096 · ON = 0",
         "1 LSB = 4.88 µs ≈ 0.44°（12 bit）",
         "中位 1500 µs → OFF 307；500 / 2500 → 102 / 512",
         "命令限幅：P −0.654~+0.568 · K −0.874~+0.348 rad",
         "　　　　　ROLL ±0.436 rad（±25°）",
         "I2C：单路 5 B = 152.5 µs · 13 路 1.98 ms / 20 ms（9.9%）"],
        fc=GRAY_FC, ec=GRAY, tfs=10.0, fs=8.0, gap=3.1)

    box(ax, 58, 3, 48, 28, "驱动时序（stm32_port.c）",
        ["① MODE1 = 0x10（SLEEP）",
         "② PRESCALE = 121 → 50.03 Hz",
         "③ MODE1 = 0x20（RESTART + AI）",
         "④ 每路写 4 B：ON_L=0, ON_H=0,",
         "　　OFF_L = off & 0xFF, OFF_H = off >> 8",
         "⑤ 主循环每 10 ms 全量写 13 路（≈ 1.98 ms）",
         "⑥ PB5 拉低使能 OE（main.c 启动时）"],
        fc=GRAY_FC, ec=GRAY, tfs=10.0, fs=8.0, gap=3.1)
    save(fig, "fig03_模块三_舵机驱动")


# ---------------------------------------------------------------- fig04 显示与通信
def fig04():
    fig, ax = canvas("模块四 · 显示与通信：OLED 表情（I2C）+ 蓝牙 / 语音（USART）+ 0xAA 协议",
                     "对应代码：app/face.c、app/protocol.c、main.c ｜ 仿真：sim/embedded/sim_bus.py、sim_proto.py")

    box(ax, 54, 34, 34, 32, "STM32F411",
        ["I2C1 400 kHz", "USART1 115200", "USART2 9600", "PB8/PB9 软串口", "主循环 10 ms"],
        fc=BLUE_FC, ec=BLUE, fs=8.4, gap=3.3)

    box(ax, 4, 58, 44, 20, "SSD1306 OLED 0.96\" · 0x3C（J1）",
        ["128×64 单色 · 8 页 × 128 B = 1024 B 帧缓存",
         "J1：5V / GND / SCL / SDA",
         "初始化命令 27 B（face_init）",
         "7 种表情：中性/开心/眨眼/好奇/困/怒/晕"],
        fc=BLUE_FC, ec=BLUE, fs=8.2, gap=3.0)
    wire(ax, [(48, 68), (54, 68)], BLUE, lw=1.8)
    wire(ax, [(48, 64), (54, 64)], BLUE, lw=1.8)
    txt(ax, 51, 70.6, "I2C1", BLUE, fs=7.8)

    box(ax, 4, 43, 44, 12, "分页刷新策略（face_flush_step）",
        ["每 10 ms 只刷 1 页 → 避开 24 ms 整帧阻塞", "g_page 0→7 循环，刷完清 dirty"],
        fc=GRAY_FC, ec=GRAY, tfs=10.0, fs=8.2, gap=2.9)

    box(ax, 4, 21, 44, 20, "刷新时序（sim_bus.py）",
        ["整帧：1064 B = 23.98 ms（8 × 133 B）",
         "分页：133 B = 3.03 ms / 页",
         "每 10 ms 1 页 → 表情 12.5 fps",
         "整帧 20 fps 总线 61.6% → 分页 44.0%",
         "CPU 59.3% · I2C 余量约 56%"],
        fc=GRAY_FC, ec=GRAY, tfs=10.2, fs=8.2, gap=3.0)

    box(ax, 4, 1.5, 44, 17.5, "通信可靠性（sim_proto.py）",
        ["BER 1e-2：61.8% → 重试 3 次 97.8%",
         "整帧丢失 30%：70.5% → 重试 4 次 99.6%",
         "I2C NACK 1%：任一路失败 12.2% → 1.3e-5%",
         "看门狗 100 ms · 余量 62.8 ms · 无重试（改进项）"],
        fc=RED_FC, ec=RED, tfs=10.0, fs=7.9, gap=3.1)

    box(ax, 112, 62, 44, 15, "HC-05 蓝牙 · J10",
        ["USART1 115200 · PA9(TX) / PA10(RX)", "TXD→PA10 · RXD→PA9 · 5V / GND / STATE / EN"],
        fc=TEAL_FC, ec=TEAL, fs=8.2, gap=3.0)
    wire(ax, [(88, 58), (100, 58), (100, 69.5), (112, 69.5)], TEAL, lw=1.7)
    txt(ax, 98.5, 59.2, "USART1", TEAL, fs=7.6, ha="right")

    box(ax, 112, 46, 44, 13, "SU-03T 离线语音 · J2",
        ["USART2 9600 · PA2(TX) / PA3(RX)", "TX→PA3 · RX→PA2 · 5V / GND（预留）"],
        fc=TEAL_FC, ec=TEAL, fs=8.2, gap=2.9)
    wire(ax, [(88, 54), (104, 54), (104, 52.5), (112, 52.5)], TEAL, lw=1.7)
    txt(ax, 98.5, 55.2, "USART2", TEAL, fs=7.6, ha="right")

    box(ax, 112, 31, 44, 13, "DFPlayer Mini · J3（预留）",
        ["PB8→RX(J3.3) · PB9←TX(J3.4)", "PA4←BUSY(J3.5) · 5V / GND"],
        fc=GRAY_FC, ec=GRAY, fs=8.2, gap=2.9)
    wire(ax, [(88, 40), (104, 40), (104, 37.5), (112, 37.5)], GRAY, lw=1.7)
    txt(ax, 98.5, 41.2, "软串口", GRAY, fs=7.6, ha="right")

    # 协议帧
    box(ax, 54, 2, 102, 26, "0xAA 协议帧（protocol.c）· 状态机解析 + CRC8 校验",
        [], fc=TEAL_FC, ec=TEAL, tfs=10.6)
    cells = [(59, "0xAA", 15, TEAL_FC), (76, "LEN", 13, GREEN_FC), (91, "CMD", 13, ORANGE_FC),
             (106, "PAYLOAD…", 28, BLUE_FC), (136, "CRC8", 15, PURPLE_FC)]
    for cx, label, cw, fc in cells:
        ax.add_patch(FancyBboxPatch((cx, 14.5), cw, 7, boxstyle="round,pad=0,rounding_size=0.8",
                                    fc=fc, ec=INK, lw=1.3, zorder=3))
        ax.text(cx + cw / 2, 18, label, ha="center", va="center", fontsize=8.6,
                fontweight="bold", color=INK, zorder=4)
    txt(ax, 66.5, 11.6, "帧头", TEAL, fs=7.6)
    txt(ax, 82.5, 11.6, "长度", GREEN, fs=7.6)
    txt(ax, 97.5, 11.6, "命令", ORANGE, fs=7.6)
    txt(ax, 120, 11.6, "数据 0–32 B", BLUE, fs=7.6)
    txt(ax, 143.5, 11.6, "校验", PURPLE, fs=7.6)
    txt(ax, 58, 7.2, "LEN = 1(CMD) + payload + 1(CRC) · CRC8 多项式 0x07 / 初值 0x00 · 示例 AA 03 02 01 2D → 表情 HAPPY",
        INK, fs=8.0, ha="left")
    txt(ax, 58, 3.8, "CMD：0x01 动作 · 0x02 表情 · 0x03 站高 · 0x10 状态（状态/表情/电压/混合比）· 0x11 回读",
        INK, fs=8.0, ha="left")
    save(fig, "fig04_模块四_显示与通信")


# ---------------------------------------------------------------- fig05 运动控制
def fig05():
    fig, ax = canvas("模块五 · 运动控制：3-DOF 逆运动学 → 四拍步态 → 13 路舵机",
                     "对应代码：app/gait.c、app/robot.c、app/behavior.c ｜ 仿真：MuJoCo pet_v5、run_fw_hil.py、sim/realism")

    # 腿链
    box(ax, 8, 68, 40, 9, "机身（x 前 / y 左 / z 上）", [], fc=BLUE_FC, ec=BLUE, tfs=9.6)
    wire(ax, [(16, 68), (16, 62)], INK, lw=2.2)
    ax.add_patch(Circle((16, 62), 1.5, fc="white", ec=ORANGE, lw=1.8, zorder=4))
    txt(ax, 18.5, 64.6, "外展 roll (±42, ±42)", ORANGE, fs=7.8, ha="left")
    wire(ax, [(16, 62), (36, 52)], INK, lw=2.5)
    txt(ax, 24, 59.5, "外展臂 (51, 28)", INK, fs=7.8)
    ax.add_patch(Circle((36, 52), 1.5, fc="white", ec=BLUE, lw=1.8, zorder=4))
    txt(ax, 38.5, 49.5, "俯仰 (±93, ±70)", BLUE, fs=7.8, ha="left")
    wire(ax, [(36, 52), (30, 35)], INK, lw=2.5)
    txt(ax, 30, 44.5, "L1 = 64", INK, fs=7.8, ha="right")
    ax.add_patch(Circle((30, 35), 1.5, fc="white", ec=PURPLE, lw=1.8, zorder=4))
    txt(ax, 28, 35, "膝 knee", PURPLE, fs=7.8, ha="right")
    wire(ax, [(30, 35), (38, 18)], INK, lw=2.5)
    txt(ax, 36.5, 26.5, "L2 = 64", INK, fs=7.8, ha="left")
    ax.add_patch(Circle((38, 18), 1.6, fc=RED_FC, ec=RED, lw=1.8, zorder=4))
    txt(ax, 41, 16.2, "足端 H0=108", RED, fs=7.8, ha="left")
    wire(ax, [(22, 8), (46, 8)], GRAY, lw=1.0, ls=":")
    txt(ax, 34, 5.6, "膝后凸 · 足端球 Ø12 · 摩擦 0.9", GRAY, fs=7.6)
    txt(ax, 4, 80.6, "腿链几何（V5 前后轴串联）", BLUE, fs=9.6, ha="left", weight="bold")

    # IK
    box(ax, 56, 46, 48, 34, "3-DOF 逆运动学（gait.c）",
        ["外展：a = ±PITCH_DY(28) · dy = a + y",
         "r = √(dy² + z²) · z2 = −√(r² − a²)",
         "roll = atan2(z, dy) − atan2(z2, a)",
         "平面 2-DOF：d = √(x² + z2²) · α = atan2(z2, x)",
         "β = acos((d²+L1²−L2²) / (2 d L1))",
         "θ = α − β（膝后凸）· q = 180° − γ",
         "γ = acos((L1²+L2²−d²) / (2 L1 L2))",
         "→ 限幅 → 6 rad/s 斜率 → 50 Hz PWM"],
        fc=GRAY_FC, ec=GRAY, tfs=10.4, fs=8.2, gap=3.05)

    # 步态相位
    box(ax, 56, 12, 48, 30, "四拍爬行步态（中间档：0.85 Hz · 占空比 0.82）", [], fc=ORANGE_FC, ec=ORANGE, tfs=10.2)
    legs = [("FL 0.00", 0.00), ("RR 0.25", 0.25), ("FR 0.50", 0.50), ("RL 0.75", 0.75)]
    x0, x1 = 69, 101
    duty = 0.82
    for i, (leg, ph) in enumerate(legs):
        y = 34.5 - i * 5.2
        txt(ax, 68, y, leg, INK, fs=8.2, weight="bold", ha="right")
        ax.plot([x0, x1], [y, y], color="#cbd5e1", lw=1.0, zorder=2)
        # 支撑 0.84（从 ph 到 ph+duty，环绕），摆动 0.16
        a = ph
        b = ph + duty
        spans = [(a, min(b, 1.0))]
        if b > 1.0:
            spans.append((0.0, b - 1.0))
        for s0, s1 in spans:
            ax.add_patch(plt.Rectangle((x0 + (x1 - x0) * s0, y - 1.1),
                                       (x1 - x0) * (s1 - s0), 2.2,
                                       fc=BLUE, ec="none", alpha=0.85, zorder=3))
        # 摆动段（凸起）
        sw0 = (ph + duty) % 1.0
        sw_len = 1.0 - duty
        if sw0 + sw_len <= 1.0:
            segs = [(sw0, sw0 + sw_len)]
        else:
            segs = [(sw0, 1.0), (0.0, sw0 + sw_len - 1.0)]
        for s0, s1 in segs:
            ax.add_patch(plt.Rectangle((x0 + (x1 - x0) * s0, y - 1.1),
                                       (x1 - x0) * (s1 - s0), 2.2,
                                       fc=ORANGE, ec="none", alpha=0.95, zorder=4))
    txt(ax, 80, 16.4, "■ 支撑 82%（蓝）  ■ 摆动 18%（橙）  ·  步幅 23 · 抬腿 11 · 站高 100 mm",
        INK, fs=7.8)

    # 状态机
    box(ax, 108, 54, 49, 26, "状态机与平滑（robot.c）",
        ["ST_STAND 可切 ST_WALK / ST_TURN / ST_CROUCH / ST_SLEEP",
         "任意状态 → ST_FAULT（13 路归零）",
         "blend 0.8 s 起落 · 高度 40 mm/s",
         "关节命令 6 rad/s 斜率 · 故障归零",
         "阶跃 / 转向 / 表情由 behavior.c 调度"],
        fc=BLUE_FC, ec=BLUE, tfs=10.2, fs=8.2, gap=3.1)

    box(ax, 108, 26, 49, 26, "MuJoCo 关键结果（pet_v5 · V5.2）",
        ["整机 0.9995 kg · 20 自由度 · 13 执行器",
         "10 场景全部不跌倒（站/蹲/爬/退/挥爪/舞/睡/伸懒腰等）",
         "爬行 48.5 mm/s · 30 s 1453 mm",
         "roll RMS 1.30° · pitch RMS 0.91°",
         "原地转向 L +19.5 / R −19.6 °/s（约 98%）",
         "膝 2:1 连杆：峰值 0.311 N·m / 83%",
         "直行俯仰 0.922 N·m / 100%，后退/转向外展与膝触限"],
        fc=RED_FC, ec=RED, tfs=10.2, fs=8.0, gap=3.0)

    box(ax, 108, 4, 49, 19, "模型真实化（sim/realism · 27 组）",
        ["延迟 τ 0 → 150 ms：速度 40.4 → 33.7 mm/s",
         "27 组全部不跌倒 · 平均 40.3 mm/s",
         "死区 / 齿隙 1–2° 仍稳定；均值 40.3 mm/s"],
        fc=GRAY_FC, ec=GRAY, tfs=10.0, fs=8.1, gap=3.1)
    save(fig, "fig05_模块五_运动控制")


# ---------------------------------------------------------------- fig06 完整原理图
def fig06():
    fig, ax = canvas("桌宠背板 V5 · 完整原理图（电源 / 主控 / I2C 外设 / 接口网表）",
                     "依据 deskpet_backplane_v5_netlist.txt + params_v4.json + firmware/pet_params.h；同名网络相连；圆角框 = 模块或连接器")
    ncol = {"5V": GREEN, "3V3": PURPLE, "GND": GRAY, "6V": ORANGE, "VBAT": GREEN,
            "VBAT_ADC": GREEN, "SCL": BLUE, "SDA": BLUE, "PCA_OE": ORANGE,
            "BT_RX": TEAL, "BT_TX": TEAL, "VOICE_RX": TEAL, "VOICE_TX": TEAL,
            "DFP_RX": GRAY, "DFP_TX": GRAY, "DFP_BUSY": GRAY,
            "SWDIO": PURPLE, "SWCLK": PURPLE, "KEY": GRAY, "LED": GRAY}

    # ---- 左列：电源与采样 ----
    box(ax, 2, 68, 23, 11, "J5 电池 2P",
        ["1 VBAT · 2 GND", "总开关/8A 保险丝/防反接", "TP5100 充电（Type-C）"],
        fc=GREEN_FC, ec=GREEN, tfs=8.8, fs=7.1, gap=2.7)
    box(ax, 2, 53, 23, 12, "U6 6V/8A Buck",
        ["IN VBAT / GND（J6）", "OUT 6V → J8 / PCA V+"],
        fc=ORANGE_FC, ec=ORANGE, tfs=8.8, fs=7.1, gap=2.7)
    box(ax, 2, 38, 23, 12, "U5 5V/1A Buck",
        ["IN VBAT / GND", "OUT 5V → 逻辑负载"],
        fc=GREEN_FC, ec=GREEN, tfs=8.8, fs=7.1, gap=2.7)
    box(ax, 2, 23, 23, 12, "U1 板载 3.3V LDO",
        ["5V → 3V3", "供 U3 / 上拉 / J4"],
        fc=PURPLE_FC, ec=PURPLE, tfs=8.8, fs=7.1, gap=2.7)

    # 分压采样
    txt(ax, 3.2, 16.5, "VBAT", GREEN, fs=7.6, ha="left", weight="bold")
    wire(ax, [(7.8, 16.5), (8.5, 16.5)], GREEN, lw=1.5)
    res_h(ax, 8.5, 17.5, 16.5, "R3 100k", INK, fs=7.4)
    wire(ax, [(17.5, 16.5), (22, 16.5)], INK, lw=1.5)
    dot(ax, 22, 16.5, INK)
    txt(ax, 22, 19.6, "VBAT_ADC", GREEN, fs=7.4, weight="bold")
    res_v(ax, 22, 8, 16.5, "R4 33k", INK, fs=7.4, side="left")
    gnd(ax, 22, 8)
    arrow(ax, (22, 16.5), (31, 16.5), GREEN, lw=1.5)
    txt(ax, 32, 16.5, "→ PA1", GREEN, fs=7.6, ha="left", weight="bold")

    # ---- 主控 U1 ----
    x, y, w, h = 38, 10, 34, 68
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=1.5",
                                fc=BLUE_FC, ec=BLUE, lw=1.8, zorder=2))
    txt(ax, x + w / 2, y + h - 2.9, "U1 · STM32F411 Black Pill", BLUE, fs=11.2, weight="bold")
    txt(ax, x + w / 2, y + h - 6.6, "100 MHz · 512 KB Flash / 128 KB SRAM", "#475569", fs=7.8)
    left = [("3V3", "3V3", 67), ("5V", "5V", 59), ("GND", "GND", 51), ("PA1", "VBAT_ADC", 43),
            ("PA13", "SWDIO", 34), ("PA14", "SWCLK", 27), ("PB0", "KEY", 20), ("PC13", "LED", 13)]
    right = [("PB6", "SCL", 70), ("PB7", "SDA", 63.5), ("PB5", "PCA_OE", 57),
             ("PA9", "BT_RX", 50.5), ("PA10", "BT_TX", 44), ("PA2", "VOICE_RX", 37.5),
             ("PA3", "VOICE_TX", 31), ("PB8", "DFP_RX", 24.5), ("PB9", "DFP_TX", 18),
             ("PA4", "DFP_BUSY", 11.6)]
    for pin, net, py in left:
        wire(ax, [(x - 2.4, py), (x, py)], ncol[net], lw=1.5)
        txt(ax, x + 1.4, py, pin, "#334155", fs=7.1, ha="left")
        txt(ax, x - 2.9, py, net, ncol[net], fs=7.5, ha="right", weight="bold")
    for pin, net, py in right:
        wire(ax, [(x + w, py), (x + w + 2.4, py)], ncol[net], lw=1.5)
        txt(ax, x + w - 1.4, py, pin, "#334155", fs=7.1, ha="right")
        txt(ax, x + w + 2.9, py, net, ncol[net], fs=7.5, ha="left", weight="bold")

    # ---- 右列：I2C 外设与接口 ----
    box(ax, 98, 66, 60, 14, "I2C1 总线（400 kHz · R1/R2 4.7k 上拉至 3V3）",
        ["SCL：U1.PB6 · J1.3 · J7.3 · J9.3 · R1",
         "SDA：U1.PB7 · J1.4 · J7.4 · J9.4 · R2",
         "地址：0x40 PCA9685 · 0x3C SSD1306 · 0x68 MPU6050"],
        fc=BLUE_FC, ec=BLUE, tfs=9.6, fs=7.9, gap=2.9)
    box(ax, 98, 54, 60, 10, "U4 · SSD1306 OLED 0x3C（J1 4P）",
        ["1 5V · 2 GND · 3 SCL · 4 SDA · 128×64 单色"],
        fc=BLUE_FC, ec=BLUE, tfs=9.6, fs=7.8)
    box(ax, 98, 42, 60, 10, "U3 · MPU6050 0x68（J9）",
        ["1 3V3 · 2 GND · 3 SCL · 4 SDA（XDA/XCL/AD0/INT 未用）"],
        fc=GRAY_FC, ec=GRAY, tfs=9.6, fs=7.6)
    box(ax, 98, 24, 60, 16, "U2 · PCA9685 0x40（J7 6P + 16×3P）",
        ["J7：1 3V3 · 2 GND · 3 SCL · 4 SDA · 5 OE(PB5) · 6 INT(NC)",
         "V+ ← 6V（U6 → J8）；PWM：CH0–3 外展 · 4–7 俯仰 · 8–11 膝 · 12 尾",
         "CH13–15 预留；16 路 3P 排针（6V / GND / PWM）"],
        fc=ORANGE_FC, ec=ORANGE, tfs=9.6, fs=7.6, gap=2.9)
    box(ax, 98, 2, 60, 20, "J10 / J2 / J3 / J4 / 按键引脚",
        ["J10 HC-05 6P：1 5V · 2 GND · 3 PA9→RXD · 4 PA10←TXD · 5/6 NC",
         "J2 SU-03T 4P：1 5V · 2 GND · 3 TX→PA3 · 4 RX←PA2",
         "J3 DFPlayer 5P：1 5V · 2 GND · 3 RX←PB8 · 4 TX→PB9 · 5 BUSY→PA4",
         "J4 SWD 4P：1 3V3 · 2 SWDIO(PA13) · 3 SWCLK(PA14) · 4 GND",
         "SW1：PB0 → GND（内部上拉）；PC13 → 板载 LED（低亮）"],
        fc=TEAL_FC, ec=TEAL, tfs=9.6, fs=7.4, gap=2.9)

    txt(ax, 2, 1.1, "注：U2/U3/U4 为排针插装模块；电源地与信号地单点共地；导线的颜色仅区分网络类别（绿=电源，蓝=I2C，橙=6V/OE，青=UART，紫=SWD/3V3，灰=其他）。",
        "#64748b", fs=7.8, ha="left")
    save(fig, "fig06_背板完整原理图")


if __name__ == "__main__":
    fig00()
    fig01()
    fig02()
    fig03()
    fig04()
    fig05()
    fig06()
