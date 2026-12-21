# -*- coding: utf-8 -*-
"""功耗/电池/ADC 仿真：13 路舵机按步态相位取电流

输出：out/power.json、out/fig_power.png
"""
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from common import CFG, leg_phase

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
OUT = Path(__file__).resolve().parent / "out"
OUT.mkdir(exist_ok=True)

LEGS = ["FL", "FR", "RL", "RR"]
DUTY = CFG["gait"]["duty"]
FREQ = CFG["gait"]["freq_hz"]
V_NOM = 7.4           # 2S 18650 标称电压
V_LOW = 6.6           # 2S 欠压阈值（3.3 V/cell）
EFF = 0.9             # 降压效率


def current_profile(t):
    """返回 6V 轨电流、5V 轨电流（A）"""
    i6 = 0.0
    for lg in LEGS:
        swing = leg_phase(t, lg) >= DUTY
        i6 += 0.7 if swing else 0.2           # 外展 MG90S
        i6 += 2.5 if swing else 0.35          # 俯仰 MG996R
        i6 += 0.7 if swing else 0.2           # 膝 MG90S（2:1 连杆只降舵机负载，电流上限按堵转保守取）
    i6 += 0.3 + 0.05 * math.sin(2 * math.pi * FREQ * t)   # 尾 MG90S
    i5 = 0.232                                 # MCU/OLED/HC-05/SU-03T/MPU
    return i6, i5


def simulate(cap_mah=2600.0, rint=0.15, vnom=V_NOM, duration=10.0, dt=0.002):
    n = int(duration / dt)
    ts, ib, vb, i6s = [], [], [], []
    for k in range(n):
        t = k * dt
        i6, i5 = current_profile(t)
        ibat = (i6 * 6.0 + i5 * 5.0) / (vnom * EFF)
        vbat = vnom - ibat * rint
        ts.append(t); ib.append(ibat); vb.append(vbat); i6s.append(i6)
    avg = sum(ib) / len(ib)
    peak = max(ib)
    vmin = min(vb)
    low = sum(1 for v in vb if v < V_LOW)
    runtime_h = cap_mah / 1000.0 / avg
    return dict(cap_mah=cap_mah, rint=rint, vnom=vnom, vlow=V_LOW,
                avg_a=round(avg, 2), peak_a=round(peak, 2),
                vmin_v=round(vmin, 2), low_voltage_s=round(low * dt, 2),
                runtime_h=round(runtime_h, 2), runtime_min=round(runtime_h * 60, 0),
                ts=ts, ib=ib, vb=vb, i6=i6s)


def main():
    a = simulate(3000, 0.08)
    b = simulate(3000, 0.06)
    out = {k: {kk: vv for kk, vv in v.items() if kk not in ("ts", "ib", "vb", "i6")}
           for k, v in (("base", a), ("upgraded", b))}
    json.dump(out, open(OUT / "power.json", "w", encoding="utf-8"), ensure_ascii=False, indent=2)

    fig, ax = plt.subplots(1, 2, figsize=(11.2, 4.0))
    ax[0].plot(a["ts"], a["i6"], lw=1.0, color="#c0392b", label="6 V 轨电流")
    ax[0].plot(a["ts"], a["ib"], lw=1.0, color="#1f4e79", label="电池电流")
    ax[0].set_xlabel("t / s"); ax[0].set_ylabel("电流 / A")
    ax[0].set_title("(a) 四拍步态电流（V6 慢速档，含 0.84 占空比）")
    ax[0].grid(alpha=.3); ax[0].legend(fontsize=8)

    ax[1].plot(a["ts"], a["vb"], lw=1.2, color="#c0392b", label="2S 3000 mAh / 0.08 Ω")
    ax[1].plot(b["ts"], b["vb"], lw=1.2, color="#2e7d32", label="2S 3000 mAh / 0.06 Ω")
    ax[1].axhline(6.6, color="k", ls="--", lw=1, label="6.6 V 低压阈值")
    ax[1].set_xlabel("t / s"); ax[1].set_ylabel("电池电压 / V")
    ax[1].set_title("(b) 峰值电流下的电压跌落（2S）")
    ax[1].grid(alpha=.3); ax[1].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "fig_power.png", dpi=190)
    plt.close(fig)

    print("=" * 72)
    print("功耗/电池仿真")
    print("=" * 72)
    for name, r in (("2S 3000 mAh / 0.08 Ω", a), ("2S 3000 mAh / 0.06 Ω", b)):
        print(f"  {name:<22} 平均 {r['avg_a']:.2f} A  峰值 {r['peak_a']:.2f} A  "
              f"最低 {r['vmin_v']:.2f} V  续航 {r['runtime_h']:.2f} h  "
              f"低于 6.6 V {r['low_voltage_s']:.2f} s")
    print(f"  指标：{OUT / 'power.json'}")
    print(f"  图：{OUT / 'fig_power.png'}")


if __name__ == "__main__":
    main()
