# DeskPet V5.2 · 桌宠四足机器人（嵌入式系统大作业）

一台 0.9995 kg 的 3-DOF 桌宠四足机器人（V5.2 为 **2S 电池政策限制版**：俯仰 4 路 MG996R，外展/膝/尾 9 路 MG90S；膝四连杆改为约 2:1——曲柄 1 由 16→7.6 mm、连杆由 24.1→28.6 mm；前进步态取 0.75 Hz / 占空比 0.82 / 步幅 25 mm / 抬腿 8 mm / 侧序相位；电源 2S 3000 mAh 低内阻 + 6V/8A + TP5100 充电）：**STM32F411 + PCA9685 驱动 13 路舵机**；当前答辩范围为**仅仿真、仅前进步态**，用 MuJoCo 验证前进速度/姿态/力矩/功耗。

| 指标 | 要求 | 当前结果（V5.2 2S 轻量版 + 膝 2:1 连杆 + 中间档步态） |
| --- | --- | --- |
| 整机质量 | ≤ 1.0 kg | 0.9995 kg（底盘 4→3 mm、上壳 1.6→1.2 mm、线束/紧固件减重后；模型估算值） |
| 直线爬行 | ≥ 40 mm/s，不跌倒 | 47.1 mm/s（30 s 1410 mm，达标；膝 77%、俯仰峰值 52%） |
| 姿态 | roll RMS ≤ 4°，pitch ≤ 5° | 0.61° / 0.50° |
| 表情 | ≥ 6 种 | 7 种（分页刷新 12.5 fps） |
| 舵机 | 13 路限位内 | 4×MG996R 俯仰 + 9×MG90S（外展 / 膝 2:1 / 尾） |
| 实时性 | 步态 100 Hz | 100 Hz（CPU 59.3%，I2C 占用 44%） |
| 膝力矩 | MG90S 不超膝等效上限 | 2:1 全非线性映射（1.93–2.23×）+ 力矩-转速折减；直行膝峰值 0.294 N·m=77%、俯仰 0.477 N·m=52% |
| 电源 | 6 V / 8 A 舵机轨 | 2S 3000 mAh/0.08 Ω：峰值 6.5 A / 余量 1.5 A；最低 6.92 V，低于 6.6 V 时间 0 s；续航约 35 min |

## 目录导览

| 路径 | 内容 |
| --- | --- |
| [`docs/大作业报告.md`](docs/大作业报告.md) | 主报告：方案、原理、代码、仿真、测试与结论（V5.2 前进步态仿真版） |
| [`docs/展示材料.md`](docs/展示材料.md) | 课堂展示材料包：总述 / 5 个模块（电路原理图 + 代码 + 仿真数据）/ 总结 / Q&A / Wokwi 指南 |
| [`docs/展示材料/figures/`](docs/展示材料/figures) | 7 张展示原理图（系统总览、模块一~五、背板完整原理图） |
| [`docs/项目规划.md`](docs/项目规划.md) | 唯一总纲：范围/验收指标/冻结参数/里程碑（V5.2 前进步态仿真结项版） |
| [`docs/仿真报告.md`](docs/仿真报告.md) | 前进步态专项仿真报告（V5.2） |
| [`嵌入式/firmware/`](嵌入式/firmware) | 应用层纯 C（gait / robot / behavior / face / protocol）+ HAL + PC/STM32 移植 |
| [`嵌入式/mdk/deskpet.uvprojx`](嵌入式/mdk/deskpet.uvprojx) | Keil MDK 工程（0 Error / 0 Warning，编译验证） |
| [`嵌入式/tests/test_pc.py`](嵌入式/tests/test_pc.py) | PC 版与 Python 参考逐点对照（251 点，最大偏差 0.023°） |
| [`sim/`](sim) | MuJoCo 模型与场景、固件在环、真实化、嵌入式系统仿真、Renode |
| [`sim/wokwi/`](sim/wokwi) | Wokwi 在线仿真工程（`diagram.json` + `sketch.ino`） |
| [`硬件设计/`](硬件设计) | 参数源 `params_v4.json`、结构/CAD 脚本、STEP/STL、原理图生成脚本 |
| [`硬件设计/pcb/out/`](硬件设计/pcb/out) | 历史存档（本期不做 PCB 打样） |
| [`整机3D可拖动爆炸图.html`](整机3D可拖动爆炸图.html) | 浏览器打开可拖动查看整机 3D 装配（含质量汇总：打印件 377.5 g + 舵机 340.6 g + 电池 100 g + 电子/辅件 122 g + 紧固件 58.4 g ≈ 998.5 g，模型 0.9995 kg） |

## 快速开始

**1）固件编译（本期仅编译验证，不烧录）**

用 Keil MDK 打开 `嵌入式/mdk/deskpet.uvprojx` 编译（需 Keil.STM32F4xx_DFP 2.17.1），产物 `嵌入式/mdk/Objects/deskpet.hex`；当前结果 0 Error / 0 Warning。本期不做 STM32 硬件落地与烧录。

**2）复现仿真（Python 3.13 + numpy / matplotlib / mujoco）**

```bash
python sim/build_pet_model.py       # 生成 V5.2 MuJoCo 模型（2S + 膝 2:1 连杆）
python sim/run_sim_suite.py         # 场景套件（验收取前进步态 crawl）
python sim/run_pet_sim.py           # 单场景前进步态 + fig42
python sim/render_gait_gif.py       # 步态动画 pet_gait.gif
python sim/run_fw_hil.py            # 固件在环
python sim/embedded/run_all.py      # 调度 / 总线 / 协议 / 功耗
python sim/embedded/sim_circuit.py  # 电路参数校核（分压、PCA9685 映射、电源轨）
python sim/realism/run_realism.py   # 舵机延迟 / 死区 / 齿隙 / 摩擦
python sim/renode/run_renode.py     # Renode F411 固件级启动
python 嵌入式/tools/gen_params.py   # params_v4.json → pet_params.h
python 嵌入式/tests/test_pc.py      # PC 版回归
```

**3）Wokwi 在线演示**

打开 <https://wokwi.com> → New Project → STM32（Blue Pill），用 `sim/wokwi/diagram.json` 与 `sim/wokwi/sketch.ino` 覆盖模板文件后运行。串口输入 `help` 查看命令，示例：`walk`、`expr 4`、`hex AA 03 02 01 2D`、`simv 6400`、`status`。Wokwi 无 PCA9685，用 5 路舵机直驱代替；详见 [`docs/展示材料.md`](docs/展示材料.md) §7。

**4）原理图**

`硬件设计/make_show_schematics.py` 可重新生成 `docs/展示材料/figures/fig00–fig06_*.png`；网表数据源为 `硬件设计/pcb/deskpet_backplane_v5_netlist.txt`。

## 系统结构速览

```text
2S 18650 ×2 (7.4 V 标称 / 8.4 V 满充，6.6 V 欠压阈值)  [V5.2 2S 政策限制版]
  ├─ 6 V / 8 A Buck ──→ PCA9685 V+  ──→ 13 路舵机 (4 外展 MG90S + 4 俯仰 MG996R + 4 膝 MG90S[2:1 连杆] + 1 尾 MG90S)
  ├─ 5 V / 1 A Buck ──→ STM32F411 5V / OLED / HC-05 / SU-03T / DFPlayer
  ├─ 3V3 (Black Pill LDO) ──→ PCA9685 VCC / MPU6050 / I2C 上拉 / OE 10k 上拉 / SWD
  ├─ 100k/33k 分压 ───→ PA1 (ADC1_IN1，6.6 V 告警)
  └─ J13 ← TP5100 2S 充电板（Type-C，内置充电）
STM32F411 Black Pill (100 MHz)
  ├─ I2C1 400 kHz (PB6/PB7, 4.7k 上拉)：PCA9685(0x40) + SSD1306(0x3C) + MPU6050(0x68)
  ├─ USART1 115200 (PA9/PA10)：HC-05 蓝牙，0xAA 帧 + CRC8 协议
  ├─ USART2 9600 (PA2/PA3)：SU-03T 离线语音（预留）
  └─ PB5 → PCA9685 OE（R5 10k 上拉到 3V3，上电禁能）；PB0 按键；PC13 状态灯；PA13/PA14 → SWD
```

## 已知限制与说明

- **力矩与结构（V5.2 膝 2:1 连杆 + 前进步态优化）**：2S 政策限制版保持俯仰 4×MG996R、外展/膝/尾 9×MG90S；膝四连杆只改曲柄1（r 16→7.6 mm）和连杆（24.1→28.6 mm），曲柄2/推杆/膝摇杆/髋座/腿壳不变。底盘托板 4→3 mm、上层壳 1.6→1.2 mm，打印件 379.1 g；补全背板/语音/喇叭/线束/充电/开关/5V 降压后整机模型 0.9995 kg。前进步态 0.75 Hz / 占空比 0.82 / 步幅 25 mm / 抬腿 8 mm / 侧序相位 FL0-RL0.25-FR0.5-RR0.75：30 s 爬行 47.1 mm/s、roll/pitch RMS 0.61°/0.50°，直行膝峰值 0.294 N·m（77%，按全非线性 2:1 映射 + 力矩-转速折减）、俯仰 0.477 N·m（52%）；真实化 13 路 27 组全部不跌倒、平均 38.9 mm/s。
- **电源（V5.2 回到 2S）**：`sim_power.py` 补上 4 路外展后，6 V 轨均值/峰值约 5.57/6.5 A，6V/8A 模块余量 1.5 A；正式电池改为 2S 3000 mAh/0.08 Ω：最低 6.92 V，低于 6.6 V 时间 0 s，续航约 35 min。背板 BOM 标注 BAT 2S、6V IN/OUT、5V IN/OUT、TP5100；固件已加 6.6 V 连续 200 ms 欠压进入 ST_FAULT。
- **其他步态**：后退/原地转向/蹲伏/摇尾等不纳入本期答辩范围；当前只保留前进步态仿真结果。
- **预留接口**：MPU6050 硬件已留但正式固件未读取（Wokwi 演示版已实现读取与跌倒判定）；SU-03T / DFPlayer 仅初始化/留接口；欠压保护（6.6 V 连续 200 ms 进入 ST_FAULT）、急停、看门狗、UART 中断接收已加入 F411 固件。
- 当前答辩范围已收敛为**仅仿真、仅前进步态**，以 `docs/项目规划.md`（V5.2 前进步态仿真结项版）为唯一总纲；不做实物/PCB/其他步态。
- 说明：`docs/大作业报告.md`、`docs/展示材料.md`、`docs/仿真报告.md` 已按 `docs/项目规划.md` 同步为 V5.2 前进步态版；最新结果以 `硬件设计/params_v4.json`、`sim/pet/summary_suite.json`、`sim/realism/out/realism.json`、`sim/embedded/out/power.json` 为准。

## 许可与致谢

课程大作业项目，仅供学习交流；引用的 STM32 HAL / CMSIS、Three.js、MuJoCo 等遵循各自开源许可。
