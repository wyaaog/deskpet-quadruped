# -*- coding: utf-8 -*-
"""电路参数校核：电池分压/ADC、PCA9685 PWM 映射与电源轨余量

与 sim_power/sim_bus 共用工况假设，补充“电路原理”一层的数值依据。
输出：out/circuit.json、out/fig_circuit.png
"""
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
OUT = Path(__file__).resolve().parent / "out"
OUT.mkdir(exist_ok=True)

# 分压：VBAT -- R3 100k --+-- R4 33k -- GND，节点 -> PA1(ADC1_IN1)
R_TOP = 100.0
R_BOT = 33.0
VREF = 3.3
ADC_FULL = 4095.0
FW_FACTOR = 4.03          # stm32_port.c hal_adc_mv() 中写死的换算系数
VBAT_FAULT = 6.6          # 2S 低压告警阈值（3.3 V/cell）
V_BAT_NOM = 7.4           # 2S 标称电压

# PCA9685：内部 25 MHz 振荡器，PRESCALE=121，12 bit
OSC_HZ = 25_000_000.0
PRESCALE = 121
PWM_FULL = 4096.0
PWM_PERIOD_US = 20_000.0
SERVO_CENTER_US = 1500.0
SERVO_US_PER_RAD = 636.62
SERVO_US_MIN = 500
SERVO_US_MAX = 2500
I2C_HZ = 400_000.0
I2C_BYTE_US = 9.0 / I2C_HZ * 1e6
I2C_OVERHEAD_US = 40.0


def adc_check():
    ratio = R_BOT / (R_TOP + R_BOT)
    lsb_pin_mv = VREF / ADC_FULL * 1000.0
    rows = []
    for vbat in (6.0, VBAT_FAULT, 7.4, 8.4):
        vpin = vbat * ratio
        code = int(round(vpin / VREF * ADC_FULL))
        raw = int(vpin / VREF * 4095)
        vbat_fw = raw * VREF * FW_FACTOR / 4095.0
        rows.append(dict(vbat=round(vbat, 2), vpin=round(vpin, 3), code=code,
                         raw=raw, vbat_fw=round(vbat_fw, 3),
                         err_mv=round((vbat_fw - vbat) * 1000.0, 1)))
    return dict(r_top_k=R_TOP, r_bot_k=R_BOT, ratio=round(ratio, 4),
                factor=round((R_TOP + R_BOT) / R_BOT, 4),
                vref=VREF, bits=12, lsb_pin_mv=round(lsb_pin_mv, 3),
                lsb_vbat_mv=round(lsb_pin_mv / ratio, 2),
                vbat_max_ok=round(VREF / ratio, 3),
                rows=rows)


def pwm_check():
    div = PRESCALE + 1
    freq = OSC_HZ / (PWM_FULL * div)
    tick_us = 1e6 / (freq * PWM_FULL)
    deg_per_rad = 180.0 / math.pi

    def map_cmd(rad):
        us = int(SERVO_CENTER_US + rad * SERVO_US_PER_RAD)
        us = max(SERVO_US_MIN, min(SERVO_US_MAX, us))
        off = int(us * PWM_FULL / PWM_PERIOD_US)
        return dict(rad=round(rad, 4), deg=round(rad * deg_per_rad, 1),
                    us=us, off=off, on=0)

    # 固件命令限幅（pet_params.h，已换算到舵机中位相对角）
    cmd_lim = [("P_CMD_MIN", -0.65383), ("P_CMD_MAX", 0.56790),
               ("K_CMD_MIN", -0.87400), ("K_CMD_MAX", 0.34773),
               ("ROLL_CMD_MIN", -0.43633), ("ROLL_CMD_MAX", 0.43633)]
    tx_us = 5 * I2C_BYTE_US + I2C_OVERHEAD_US

    def us_to_off(us):
        return int(us * PWM_FULL / PWM_PERIOD_US)

    return dict(osc_hz=OSC_HZ, prescale_reg=PRESCALE, divider=div,
                pwm_hz=round(freq, 2), tick_us=round(tick_us, 3),
                deg_per_lsb=round(tick_us / SERVO_US_PER_RAD * deg_per_rad, 3),
                center=map_cmd(0.0),
                us_bounds=[dict(us=SERVO_US_MIN, off=us_to_off(SERVO_US_MIN)),
                           dict(us=SERVO_US_MAX, off=us_to_off(SERVO_US_MAX))],
                cmd_limits=[dict(name=n, **map_cmd(r)) for n, r in cmd_lim],
                i2c=dict(byte_us=round(I2C_BYTE_US, 2), tx_per_ch_us=round(tx_us, 2),
                         tx_13ch_ms=round(13 * tx_us / 1000.0, 3),
                         load_13ch_pct=round(13 * tx_us * 1e-6 * 50 * 100, 2)))


def rail_check():
    pw = json.load(open(OUT / "power.json", encoding="utf-8"))
    i5 = 0.232
    res = {}
    for k in ("base", "upgraded"):
        r = pw[k]
        p_bat = r["avg_a"] * V_BAT_NOM * 0.9     # 与 sim_power 同一效率假设
        i6_avg = (p_bat - i5 * 5.0) / 6.0
        i6_pk = (r["peak_a"] * V_BAT_NOM * 0.9 - i5 * 5.0) / 6.0
        res[k] = dict(cap_mah=r["cap_mah"], rint=r["rint"],
                      i6_avg_a=round(i6_avg, 2), i6_peak_a=round(i6_pk, 2),
                      buck_rating_a=8.0, buck_margin_a=round(8.0 - i6_pk, 2),
                      i5_a=i5, logic_rating_a=1.0,
                      logic_margin_a=round(1.0 - i5, 2),
                      vbat_min_v=r["vmin_v"], runtime_min=r["runtime_min"])
    return res


def main():
    adc = adc_check()
    pwm = pwm_check()
    rails = rail_check()
    out = dict(adc=adc, pwm=pwm, rails=rails,
               note="参数表估算；分压/ PWM 为解析校核，电源轨沿用 sim_power 工况")
    json.dump(out, open(OUT / "circuit.json", "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)

    fig, ax = plt.subplots(1, 2, figsize=(11.2, 4.0))
    xs = [6.0 + i * 0.02 for i in range(int((8.4 - 6.0) / 0.02) + 1)]
    ys = [x * adc["ratio"] for x in xs]
    ax[0].plot(xs, ys, color="#1f4e79", lw=1.6, label="V_PA1 = VBAT×0.2481")
    ax[0].axhline(VREF, color="#c0392b", ls="--", lw=1, label="ADC 参考 3.3 V")
    ax[0].axvline(VBAT_FAULT, color="#e67e22", ls=":", lw=1.2, label="6.6 V 低压阈值")
    for r in adc["rows"]:
        ax[0].plot(r["vbat"], r["vpin"], "o", ms=5, color="#1f4e79")
        ax[0].annotate(f'{r["vbat"]:.1f}V→{r["vpin"]:.2f}V',
                       (r["vbat"], r["vpin"]), textcoords="offset points",
                       xytext=(4, 6), fontsize=7.5)
    ax[0].set_xlabel("电池电压 VBAT / V"); ax[0].set_ylabel("PA1 引脚电压 / V")
    ax[0].set_title("(a) 100k/33k 分压进 ADC1_IN1（2S，12 bit）")
    ax[0].grid(alpha=.3); ax[0].legend(fontsize=8, loc="upper left")

    rs = [-0.95, 0.95]
    us = [SERVO_CENTER_US + r * SERVO_US_PER_RAD for r in rs]
    offs = [u * PWM_FULL / PWM_PERIOD_US for u in us]
    ax[1].plot(rs, us, color="#e67e22", lw=1.8, label="脉宽 us")
    ax[1].set_xlabel("关节命令 rad（相对中位）"); ax[1].set_ylabel("PWM 脉宽 / µs", color="#e67e22")
    ax[1].tick_params(axis="y", labelcolor="#e67e22")
    ax2 = ax[1].twinx()
    ax2.plot(rs, offs, color="#2e7d32", lw=1.4, ls="--", label="OFF 计数")
    ax2.set_ylabel("OFF 计数（/4096）", color="#2e7d32")
    ax2.tick_params(axis="y", labelcolor="#2e7d32")
    ax2.set_ylim(0, 600)
    for c in pwm["cmd_limits"]:
        ax[1].plot(c["rad"], c["us"], "o", ms=4, color="#c0392b")
    ax[1].set_title(f'(b) PCA9685 映射：{pwm["pwm_hz"]:.1f} Hz，{pwm["tick_us"]:.2f} µs/LSB')
    ax[1].grid(alpha=.3)
    h1, l1 = ax[1].get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax[1].legend(h1 + h2, l1 + l2, fontsize=8, loc="upper left")
    fig.tight_layout()
    fig.savefig(OUT / "fig_circuit.png", dpi=190)
    plt.close(fig)

    print("=" * 72)
    print("电路参数校核")
    print("=" * 72)
    a = adc
    print(f"  分压比 {a['ratio']:.4f}（×{a['factor']}）  12 bit 分辨率 "
          f"{a['lsb_pin_mv']:.3f} mV @引脚 ≈ {a['lsb_vbat_mv']:.2f} mV @电池")
    print(f"  满量程上限 {a['vbat_max_ok']:.2f} V；固件系数 {FW_FACTOR}")
    for r in a["rows"]:
        print(f"    VBAT {r['vbat']:.2f} V → PA1 {r['vpin']:.3f} V  raw {r['raw']:>4d}  "
              f"固件换算 {r['vbat_fw']:.3f} V  误差 {r['err_mv']:+.1f} mV")
    p = pwm
    print(f"  PCA9685 PRESCALE={p['prescale_reg']}（÷{p['divider']}）→ {p['pwm_hz']:.2f} Hz，"
          f"1 LSB = {p['tick_us']:.3f} µs ≈ {p['deg_per_lsb']:.2f}°")
    print(f"  中位：us={p['center']['us']} off={p['center']['off']}；"
          f"输出限幅 {p['us_bounds'][0]['us']}–{p['us_bounds'][1]['us']} µs → "
          f"off {p['us_bounds'][0]['off']}–{p['us_bounds'][1]['off']}")
    for c in p["cmd_limits"]:
        print(f"    {c['name']:<12} {c['rad']:+.4f} rad ({c['deg']:+.1f}°) → "
              f"{c['us']} µs  off={c['off']}")
    print(f"  I2C：单路 {p['i2c']['tx_per_ch_us']} µs，13 路 {p['i2c']['tx_13ch_ms']} ms/周期，"
          f"占用 {p['i2c']['load_13ch_pct']}%")
    for k, r in rails.items():
        print(f"  {k}: 6V 轨 平均 {r['i6_avg_a']} A / 峰值 {r['i6_peak_a']} A，"
              f"8 A 余量 {r['buck_margin_a']} A；5V 轨 {r['i5_a']} A / 1 A")
    print(f"  指标：{OUT / 'circuit.json'}")
    print(f"  图：{OUT / 'fig_circuit.png'}")


if __name__ == "__main__":
    main()
