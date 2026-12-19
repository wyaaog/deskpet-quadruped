# -*- coding: utf-8 -*-
"""I2C 总线与外设时序仿真：OLED / PCA9685 / MPU6050

输出：out/bus.json、out/fig_bus.png
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from common import i2c_us, I2C_BYTE_US, I2C_OVERHEAD_US

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
OUT = Path(__file__).resolve().parent / "out"
OUT.mkdir(exist_ok=True)


def tx(name, nbytes, rate, note=""):
    us = i2c_us(nbytes)
    return dict(name=name, bytes=nbytes, rate_hz=rate, time_ms=round(us / 1000, 3),
                util_pct=round(us * 1e-6 * rate * 100, 2), note=note)


def main():
    base = [
        tx("PCA9685 单路", 5, 13 * 50, "13 路 × 50 Hz，每路 5 B"),
        tx("MPU6050 读", 15, 100, "14 B 数据 + 1 B 寄存器"),
    ]
    oled_full20 = tx("OLED 整帧 20 fps", 1064, 20, "8 页 × (4 命令 + 129 数据)")
    oled_full10 = tx("OLED 整帧 10 fps", 1064, 10, "同上，降帧率")
    oled_q20 = tx("OLED 1/4 帧 20 fps", 266, 20, "每次 2 页")
    oled_q10 = tx("OLED 1/4 帧 10 fps", 266, 10, "每次 2 页")
    oled_eighth = tx("OLED 1/8 帧 12.5 fps", 133, 100, "当前固件：每 10 ms 1 页（整帧 12.5 fps）")

    base_util = sum(x["util_pct"] for x in base)
    scenarios = []
    for oled in (oled_full20, oled_full10, oled_q20, oled_q10, oled_eighth):
        scenarios.append(dict(oled=oled["name"], oled_util_pct=oled["util_pct"],
                              total_util_pct=round(base_util + oled["util_pct"], 2),
                              oled_frame_ms=oled["time_ms"]))

    out = dict(
        i2c_hz=400000,
        byte_us=round(I2C_BYTE_US, 2),
        overhead_us=I2C_OVERHEAD_US,
        base=base,
        oled=dict(full20=oled_full20, full10=oled_full10, quarter20=oled_q20,
                  quarter10=oled_q10, eighth12=oled_eighth),
        base_util_pct=round(base_util, 2),
        scenarios=scenarios,
    )
    json.dump(out, open(OUT / "bus.json", "w", encoding="utf-8"), ensure_ascii=False, indent=2)

    fig, ax = plt.subplots(1, 2, figsize=(11.2, 4.0))
    names = ["整帧 20fps", "整帧 10fps", "1/4 帧 20fps", "1/4 帧 10fps", "1/8 帧 12.5fps"]
    vals = [s["total_util_pct"] for s in scenarios]
    colors = ["#c0392b", "#e67e22", "#2e7d32", "#1f4e79", "#8e44ad"]
    ax[0].bar(names, vals, color=colors)
    ax[0].axhline(80, color="k", ls="--", lw=1, label="80% 经验上限")
    ax[0].set_ylabel("I2C 总线占用 / %")
    ax[0].set_title("(a) 不同 OLED 刷新策略的总线占用")
    ax[0].grid(alpha=.3, axis="y"); ax[0].legend(fontsize=8)
    for i, v in enumerate(vals):
        ax[0].text(i, v + 1, f"{v:.1f}%", ha="center", fontsize=8)

    tx_names = ["PCA 单路", "MPU 读", "OLED 整帧", "OLED 1/4 帧"]
    tx_ms = [i2c_us(5) / 1000, i2c_us(15) / 1000, i2c_us(1064) / 1000, i2c_us(266) / 1000]
    ax[1].barh(tx_names, tx_ms, color=["#e67e22", "#2e7d32", "#c0392b", "#1f4e79"])
    ax[1].set_xlabel("单次事务耗时 / ms")
    ax[1].set_title("(b) 单次 I2C 事务耗时")
    ax[1].grid(alpha=.3, axis="x")
    for i, v in enumerate(tx_ms):
        ax[1].text(v + 0.2, i, f"{v:.2f} ms", va="center", fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "fig_bus.png", dpi=190)
    plt.close(fig)

    print("=" * 72)
    print("I2C 总线时序仿真 @400 kHz")
    print("=" * 72)
    for x in base + [oled_full20, oled_full10, oled_q20, oled_q10, oled_eighth]:
        print(f"  {x['name']:<18} {x['bytes']:>5} B  {x['time_ms']:>7.2f} ms  "
              f"{x['util_pct']:>6.1f}%")
    print(f"  基础负载（PCA + MPU）: {base_util:.1f}%")
    for s in scenarios:
        print(f"  {s['oled']:<18} 总占用 {s['total_util_pct']:>6.1f}%  单帧 {s['oled_frame_ms']:.2f} ms")
    print(f"  指标：{OUT / 'bus.json'}")
    print(f"  图：{OUT / 'fig_bus.png'}")


if __name__ == "__main__":
    main()
