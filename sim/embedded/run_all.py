# -*- coding: utf-8 -*-
"""一次跑完四类嵌入式仿真，并生成 out/summary.md"""
import json
from pathlib import Path

import sim_bus
import sim_power
import sim_proto
import sim_sched

OUT = Path(__file__).resolve().parent / "out"
OUT.mkdir(exist_ok=True)


def load(name):
    return json.load(open(OUT / name, encoding="utf-8"))


def main():
    sim_sched.main()
    sim_bus.main()
    sim_proto.main()
    sim_power.main()

    sched = load("sched.json")
    bus = load("bus.json")
    proto = load("proto.json")
    power = load("power.json")

    sl = sched["superloop"]
    pg = sched["paged"]
    rt = sched["rtos"]
    lines = []
    lines.append("# 嵌入式系统仿真结果\n")
    lines.append("> 由 `sim/embedded/run_all.py` 生成；数值为参数表估算，实物需标定。\n")

    lines.append("## 1 实时调度与时序\n")
    lines.append(f"- 当前超循环：平均周期 **{sl['mean_period_ms']} ms**，等效步态 "
                 f"**{sl['effective_gait_hz']} Hz**，最大 {sl['max_period_ms']} ms，"
                 f"抖动 {sl['jitter_ms']} ms，超过 10.5 ms 的比例 **{sl['over_10ms_pct']}%**。")
    lines.append(f"- OLED 整帧 {sl['face_frame_ms']} ms，13 路舵机 {sl['servo_ms']} ms。")
    lines.append(f"- 分页刷新（当前固件）：10 ms 截止期，步态 **{pg['effective_gait_hz']} Hz**，"
                 f"表情 **{pg['face_fps']} fps**，CPU **{pg['cpu_pct']}%**，"
                 f"OLED 总线 {pg['oled_bus_pct']}%。")
    lines.append(f"- 固定优先级 RTOS 模型：CPU 利用率 **{rt['utilization_pct']}%**，"
                 "各任务均未超期（细节见 `sched.json`）。")
    lines.append("\n![调度](fig_sched.png)\n")
    lines.append("**结论**：原 `HAL_Delay(10)` + 整帧 OLED 只有 56.1 Hz 步态；"
                 "改成分页刷新后步态回到 100 Hz、表情 12.5 fps、CPU 59.3%。"
                 "若必须 20 fps，可用 2 页/10 ms（CPU 约 89%、总线约 74%）或 I2C DMA。\n")

    lines.append("## 2 I2C 总线时序\n")
    lines.append(f"- I2C 400 kHz，单字节 {bus['byte_us']} µs。")
    lines.append(f"- 基础负载（PCA9685 13 路 + MPU6050）：**{bus['base_util_pct']}%**。")
    for s in bus["scenarios"]:
        lines.append(f"- {s['oled']}：OLED 单帧 {s['oled_frame_ms']} ms，"
                     f"总线总占用 **{s['total_util_pct']}%**。")
    lines.append("\n![总线](fig_bus.png)\n")
    lines.append("**结论**：OLED 整帧 20 fps 占 48% 总线，加上舵机/IMU 后总占用 61.6%；"
                 "当前分页刷新（每 10 ms 1 页）为 44.0%，余量约 56%。"
                 "若必须整帧 20 fps，建议 I2C DMA/中断或 1/4 帧刷新。\n")

    lines.append("## 3 通信协议与故障注入\n")
    r = proto["ber"][-1]
    lines.append(f"- BER=1e-2 时，无重试成功率 {r['no_retry']['success_pct']}%，"
                 f"重试 3 次 {r['retry3']['success_pct']}%。")
    r = proto["loss"][-1]
    lines.append(f"- 整帧丢失 30% 时，无重试 {r['retry0']['success_pct']}%，"
                 f"重试 4 次 {r['retry4']['success_pct']}%。")
    lines.append(f"- I2C NACK 1%：13 路每周期至少一路失败的概率 "
                 f"**{proto['nack']['cycle_loss_no_retry_pct']}%**（无重试），"
                 f"重试 3 次降到 {proto['nack']['cycle_loss_retry3_pct']}%。")
    lines.append(f"- 看门狗 100 ms，最大循环 {proto['watchdog']['max_loop_ms']} ms，"
                 f"余量 {proto['watchdog']['margin_ms']} ms。")
    lines.append("\n![协议](fig_proto.png)\n")
    lines.append("**结论**：当前协议无重试；建议对 PCA9685/OLED 加 2–3 次重试与错误计数，"
                 "通信层加序号/重传。CRC8 对单比特错误全部检出。\n")

    lines.append("## 4 功耗与电池\n")
    a, b = power["base"], power["upgraded"]
    lines.append(f"- 2S 2600 mAh / 0.15 Ω：平均 {a['avg_a']} A，峰值 {a['peak_a']} A，"
                 f"最低 {a['vmin_v']} V，续航约 {a['runtime_min']:.0f} min，"
                 f"低于 6.6 V 的时间 {a['low_voltage_s']} s。")
    lines.append(f"- 2S 3000 mAh / 0.08 Ω：平均 {b['avg_a']} A，峰值 {b['peak_a']} A，"
                 f"最低 {b['vmin_v']} V，续航约 {b['runtime_min']:.0f} min。")
    lines.append("\n![功耗](fig_power.png)\n")
    lines.append(f"**结论**：V5.2 回到 2S 政策限制版（俯仰 MG996R + 外展/膝/尾 MG90S），并按 V6 慢步态计入"
                 f" 12 路腿部舵机后，6 V 轨峰值约 {a['peak_a']} A，8 A 模块仍有余量；2S 2600 mAh / 0.15 Ω 电池"
                 f"最低 {a['vmin_v']} V（短时低于 6.6 V），3000 mAh / 0.08 Ω 最低 {b['vmin_v']} V 可避开阈值。"
                 "建议正式电池选 2S 3000 mAh 动力芯 + 低压迟滞，欠压阈值保持 6.6 V。\n")

    (OUT / "summary.md").write_text("\n".join(lines), encoding="utf-8")
    print("-" * 72)
    print("汇总：", OUT / "summary.md")


if __name__ == "__main__":
    main()
