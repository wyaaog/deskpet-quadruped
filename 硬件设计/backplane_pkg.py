# -*- coding: utf-8 -*-
"""阶段 A：背板生产包（DXF 板框/孔/焊盘 + 摆放表 + 接线表 + 1:1 图）
输出：
  pcb/backplane_outline.dxf
  pcb/backplane_placement.csv
  pcb/backplane_wiring.csv
  pcb/backplane_1to1.pdf
  figures/fig50_背板1比1.png
"""
import csv
import json
from pathlib import Path

import ezdxf
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as mp

import pcb as P

BASE = Path(__file__).resolve().parent
OUT = BASE / "pcb"
OUT.mkdir(exist_ok=True)
CFG = json.load(open(BASE / "params_v4.json", encoding="utf-8"))
BP = CFG["layout"]["backplane"]
BW, BH = BP["size"][0], BP["size"][1]


def pin_positions(s):
    _, _, x, y, w, h, _ = s
    if w >= h:
        n = round(w / 2.54)
        return [(x - (n - 1) * 1.27 + i * 2.54, y) for i in range(n)]
    n = round(h / 2.54)
    return [(x, y - (n - 1) * 1.27 + i * 2.54) for i in range(n)]


def dxf():
    doc = ezdxf.new("R2010")
    doc.header["$INSUNITS"] = 4
    for name, color in (("BOARD", 1), ("HOLES", 2), ("PADS", 3), ("SILK", 7)):
        doc.layers.add(name, color=color)
    msp = doc.modelspace()
    msp.add_lwpolyline([(-BW / 2, -BH / 2), (BW / 2, -BH / 2), (BW / 2, BH / 2),
                        (-BW / 2, BH / 2)], close=True, dxfattribs={"layer": "BOARD"})
    for hx, hy in BP["holes"]:
        msp.add_circle((hx, hy), BP["hole_d_mm"] / 2, dxfattribs={"layer": "HOLES"})
        msp.add_circle((hx, hy), 2.6, dxfattribs={"layer": "SILK"})
    for s in P.SOCKETS:
        pts = pin_positions(s)
        for i, (px, py) in enumerate(pts):
            msp.add_circle((px, py), 0.9, dxfattribs={"layer": "PADS"})
            msp.add_circle((px, py), 0.5, dxfattribs={"layer": "HOLES"})
            if i == 0:
                msp.add_lwpolyline([(px - 1.1, py - 1.1), (px + 1.1, py - 1.1),
                                    (px + 1.1, py + 1.1), (px - 1.1, py + 1.1)],
                                   close=True, dxfattribs={"layer": "SILK"})
        msp.add_text(s[0], height=1.2, dxfattribs={"layer": "SILK"}).set_placement((s[2] + 2.0, s[3] + 1.5))
    for ref, val, x, y in P.THT:
        for dy in (-2.54, 2.54):
            msp.add_circle((x, y + dy), 0.8, dxfattribs={"layer": "PADS"})
            msp.add_circle((x, y + dy), 0.45, dxfattribs={"layer": "HOLES"})
        msp.add_text(f"{ref} {val}", height=1.0, dxfattribs={"layer": "SILK"}).set_placement((x + 2.0, y))
    p = OUT / "backplane_outline.dxf"
    doc.saveas(p)
    return p


def placement():
    rows = [
        ("J1", "PinSocket_1x20_P2.54mm_Vertical", 0.0, 34.12, 0, "MCU 上排"),
        ("J2", "PinSocket_1x20_P2.54mm_Vertical", 0.0, 18.88, 0, "MCU 下排"),
        ("J3", "PinSocket_1x06_P2.54mm_Vertical", -26.0, 5.0, 90, "PCA 模块"),
        ("J5", "PinSocket_1x08_P2.54mm_Vertical", 10.5, -29.8, 90, "MPU6050"),
        ("J6", "PinSocket_1x06_P2.54mm_Vertical", -26.0, -32.0, 90, "HC-05（可选）"),
        ("J7", "PinSocket_1x04_P2.54mm_Vertical", 22.0, 10.5, 90, "OLED"),
        ("J8", "PinSocket_1x05_P2.54mm_Vertical", 21.0, -11.5, 90, "DFPlayer 预留"),
        ("J9", "PinSocket_1x04_P2.54mm_Vertical", 21.0, 2.5, 90, "SU-03T"),
        ("J10", "PinHeader_1x02_P2.54mm_Vertical", -30.4, 23.0, 0, "电池/5V 入"),
        ("J11", "PinHeader_1x04_P2.54mm_Vertical", 30.0, 29.0, 90, "SWD"),
        ("J12", "PinHeader_1x02_P2.54mm_Vertical", 0.0, 37.0, 0, "降压 5V 入"),
        ("R1", "R_Axial_DIN0207_P5.08mm", -31.0, 14.0, 90, "4.7k 上拉"),
        ("R2", "R_Axial_DIN0207_P5.08mm", -31.0, 9.0, 90, "4.7k 上拉"),
        ("R3", "R_Axial_DIN0207_P5.08mm", -31.0, 4.0, 90, "100k 分压"),
        ("R4", "R_Axial_DIN0207_P5.08mm", -31.0, -1.0, 90, "33k 分压"),
    ]
    p = OUT / "backplane_placement.csv"
    with open(p, "w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["ref", "footprint", "x_mm", "y_mm", "rot_deg", "note"])
        w.writerows(rows)
    return p


def wiring():
    rows = [
        ("J1/J2", "5V", "5V", "Black Pill 5V"),
        ("J1/J2", "3V3", "3V3", "Black Pill 3V3"),
        ("J1/J2", "GND", "GND", ""),
        ("J1/J2", "PA2", "VOICE_RX", "→ SU-03T RX"),
        ("J1/J2", "PA3", "VOICE_TX", "← SU-03T TX"),
        ("J1/J2", "PA9", "BT_RX", "→ HC-05 RX"),
        ("J1/J2", "PA10", "BT_TX", "← HC-05 TX"),
        ("J1/J2", "PC6", "DFP_RX", "→ DFPlayer RX"),
        ("J1/J2", "PC7", "DFP_TX", "← DFPlayer TX"),
        ("J1/J2", "PA4", "DFP_BUSY", "DFPlayer BUSY"),
        ("J1/J2", "PB5", "PCA_OE", "PCA OE（模块无引出则接地）"),
        ("J1/J2", "PB6", "I2C_SCL", "4.7k → 3V3"),
        ("J1/J2", "PB7", "I2C_SDA", "4.7k → 3V3"),
        ("J1/J2", "PA0", "VBAT_ADC", "R3/R4 中点"),
        ("J1/J2", "PA13", "SWDIO", "J11"),
        ("J1/J2", "PA14", "SWCLK", "J11"),
        ("J3", "1", "5V", "PCA V+（舵机电源）"),
        ("J3", "2", "GND", ""),
        ("J3", "3", "I2C_SCL", ""),
        ("J3", "4", "I2C_SDA", ""),
        ("J3", "5", "PCA_OE", "模块无 OE 时接 GND"),
        ("J3", "6", "NC", "INT 不接"),
        ("J5", "1", "3V3", "GY-521 VCC"),
        ("J5", "2", "GND", ""),
        ("J5", "3", "I2C_SCL", ""),
        ("J5", "4", "I2C_SDA", ""),
        ("J5", "5-8", "NC", "XDA/XCL/AD0/INT 不接"),
        ("J6", "1", "5V", "HC-05 VCC"),
        ("J6", "2", "GND", ""),
        ("J6", "3", "BT_TX", "HC-05 TXD"),
        ("J6", "4", "BT_RX", "HC-05 RXD"),
        ("J6", "5", "NC", "KEY"),
        ("J6", "6", "NC", "STATE"),
        ("J7", "1", "GND", "OLED"),
        ("J7", "2", "5V", "OLED VCC"),
        ("J7", "3", "I2C_SCL", ""),
        ("J7", "4", "I2C_SDA", ""),
        ("J8", "1", "5V", "DFPlayer VCC"),
        ("J8", "2", "GND", ""),
        ("J8", "3", "DFP_RX", "DFPlayer RX"),
        ("J8", "4", "DFP_TX", "DFPlayer TX"),
        ("J8", "5", "DFP_BUSY", "BUSY"),
        ("J9", "1", "5V", "SU-03T VCC"),
        ("J9", "2", "GND", ""),
        ("J9", "3", "VOICE_TX", "SU-03T TX"),
        ("J9", "4", "VOICE_RX", "SU-03T RX"),
        ("J10", "1", "VBAT", "电池 +"),
        ("J10", "2", "GND", "电池 −"),
        ("J12", "1", "5V", "降压输出"),
        ("J12", "2", "GND", ""),
        ("J11", "1", "3V3", "SWD"),
        ("J11", "2", "SWDIO", ""),
        ("J11", "3", "SWCLK", ""),
        ("J11", "4", "GND", ""),
        ("R1", "1/2", "3V3 / I2C_SCL", "4.7k"),
        ("R2", "1/2", "3V3 / I2C_SDA", "4.7k"),
        ("R3", "1/2", "VBAT / VBAT_ADC", "100k"),
        ("R4", "1/2", "VBAT_ADC / GND", "33k"),
    ]
    p = OUT / "backplane_wiring.csv"
    with open(p, "w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["connector", "pin", "net", "note"])
        w.writerows(rows)
    return p


def draw():
    fig = plt.figure(figsize=(BW / 25.4, BH / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(-BW / 2, BW / 2); ax.set_ylim(-BH / 2, BH / 2)
    ax.set_aspect("equal"); ax.axis("off")
    ax.add_patch(mp.Rectangle((-BW / 2, -BH / 2), BW, BH, fc="#1f6b3a", ec="#0d3a1f", lw=0.5))
    for hx, hy in BP["holes"]:
        ax.add_patch(mp.Circle((hx, hy), BP["hole_d_mm"] / 2, fc="white", ec="black", lw=0.3))
    for s in P.SOCKETS:
        pts = pin_positions(s)
        for i, (px, py) in enumerate(pts):
            ax.add_patch(mp.Circle((px, py), 0.9, fc="#f5b041", ec="#7e5109", lw=0.2, zorder=3))
            ax.add_patch(mp.Circle((px, py), 0.45, fc="white", ec="none", zorder=4))
            if i == 0:
                ax.add_patch(mp.Rectangle((px - 1.1, py - 1.1), 2.2, 2.2, fill=False, ec="white", lw=0.4))
        ax.text(s[2] + 2.2, s[3] + 1.4, s[0], fontsize=4, color="white", zorder=5)
    for ref, val, x, y in P.THT:
        for dy in (-2.54, 2.54):
            ax.add_patch(mp.Circle((x, y + dy), 0.8, fc="#f5b041", ec="#7e5109", lw=0.2, zorder=3))
            ax.add_patch(mp.Circle((x, y + dy), 0.4, fc="white", ec="none", zorder=4))
        ax.text(x + 2.0, y, f"{ref}", fontsize=3.6, color="white", zorder=5)
    p = OUT / "backplane_1to1.pdf"
    fig.savefig(p, dpi=300)
    fig.savefig(BASE / "figures" / "fig50_背板1比1.png", dpi=300)
    plt.close(fig)
    return p


def main():
    d = dxf()
    pl = placement()
    wr = wiring()
    pdf = draw()
    print("=" * 72)
    print("阶段 A 生产包")
    print("=" * 72)
    print(f"  板框/焊盘 DXF：{d}")
    print(f"  摆放表：{pl}")
    print(f"  接线表：{wr}")
    print(f"  1:1 PDF：{pdf}")
    print(f"  1:1 PNG：{BASE / 'figures' / 'fig50_背板1比1.png'}")


if __name__ == "__main__":
    main()
