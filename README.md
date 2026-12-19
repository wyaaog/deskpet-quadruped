# DeskPet V5 · 桌宠四足机器人（嵌入式系统大作业）

一台 0.983 kg 的 3-DOF 桌宠四足机器人：**STM32F411 + PCA9685 驱动 13 路舵机**，实现四拍爬行、原地转向与 OLED 表情交互；在打样前用“电路校核 → Renode → 嵌入式时序/总线/协议/功耗 → MuJoCo + 固件在环”四层仿真验证可行性。

| 指标 | 要求 | 当前结果 |
| --- | --- | --- |
| 整机质量 | ≤ 1.0 kg | 0.983 kg |
| 直线爬行 | ≥ 45 mm/s，不跌倒 | 54.9 mm/s（8 s 433 mm，漂移 2.9%） |
| 姿态 | roll RMS ≤ 4°，pitch ≤ 5° | 2.05° / 1.32° |
| 原地转向 | ±20°/s | 左 18.1°/s、右 17.8°/s（跟踪 90%） |
| 表情 | ≥ 6 种 | 7 种（分页刷新 12.5 fps） |
| 舵机 | 13 路限位内 | 4 外展 + 4 俯仰 + 4 膝 + 1 尾 |
| 实时性 | 步态 100 Hz | 100 Hz（CPU 59.3%，I2C 占用 44%） |

## 目录导览

| 路径 | 内容 |
| --- | --- |
| [`docs/大作业报告.md`](docs/大作业报告.md) | 主报告：方案、原理、代码、仿真、测试与结论（V5） |
| [`docs/展示材料.md`](docs/展示材料.md) | 课堂展示材料包：总述 / 5 个模块（电路原理图 + 代码 + 仿真数据）/ 总结 / Q&A / Wokwi 指南 |
| [`docs/展示材料/figures/`](docs/展示材料/figures) | 7 张展示原理图（系统总览、模块一~五、背板完整原理图） |
| [`docs/项目规划.md`](docs/项目规划.md) | 机械/电子/成本/阶段规划（含背板生产包说明） |
| [`docs/仿真报告.md`](docs/仿真报告.md) | V4.2 / 2DOF 历史基线（现行以主报告为准） |
| [`嵌入式/firmware/`](嵌入式/firmware) | 应用层纯 C（gait / robot / behavior / face / protocol）+ HAL + PC/STM32 移植 |
| [`嵌入式/mdk/deskpet.uvprojx`](嵌入式/mdk/deskpet.uvprojx) | Keil MDK 工程（0 Error / 0 Warning，ST-Link 烧录） |
| [`嵌入式/tests/test_pc.py`](嵌入式/tests/test_pc.py) | PC 版与 Python 参考逐点对照（251 点，最大偏差 0.03°） |
| [`sim/`](sim) | MuJoCo 模型与场景、转向、固件在环、真实化、嵌入式系统仿真、Renode |
| [`sim/wokwi/`](sim/wokwi) | Wokwi 在线仿真工程（`diagram.json` + `sketch.ino`） |
| [`硬件设计/`](硬件设计) | 参数源 `params_v4.json`、结构/CAD 脚本、STEP/STL、原理图生成脚本 |
| [`硬件设计/pcb/out/`](硬件设计/pcb/out) | 背板下单包：Gerber、BOM、CPL（66×80 双层 THT 插板） |
| [`整机3D可拖动爆炸图.html`](整机3D可拖动爆炸图.html) | 浏览器打开可拖动查看整机 3D 装配 |

## 快速开始

**1）固件编译与烧录**

用 Keil MDK 打开 `嵌入式/mdk/deskpet.uvprojx`，编译后通过 ST-Link（J4 SWD 4P）烧录 `嵌入式/mdk/Objects/deskpet.hex`（需 Keil.STM32F4xx_DFP 2.17.1）。

**2）复现仿真（Python 3.13 + numpy / matplotlib / mujoco）**

```bash
python sim/build_pet_model.py       # 生成 V5 MuJoCo 模型
python sim/run_sim_suite.py         # 8 场景套件
python sim/run_turn_sim.py          # 3-DOF 原地转向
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

`硬件设计/make_show_schematics.py` 可重新生成 `docs/展示材料/figures/fig00–fig06_*.png`；网表数据源为 `硬件设计/pcb/backplane_v2_nets.csv`。

## 系统结构速览

```text
2S 18650 (7.4 V)
  ├─ 6 V / 8 A Buck ──→ PCA9685 V+  ──→ 13 路舵机 (4 外展 MG90S + 4 俯仰 MG996R + 4 膝 MG90S + 1 尾 MG90S)
  ├─ 5 V / 1 A Buck ──→ STM32F411 5V / OLED / HC-05 / SU-03T / PCA VCC
  └─ 100k/33k 分压 ───→ PA1 (ADC1_IN1，6.6 V 告警)
STM32F411 Black Pill (100 MHz)
  ├─ I2C1 400 kHz (PB6/PB7, 4.7k 上拉)：PCA9685(0x40) + SSD1306(0x3C) + MPU6050(0x68)
  ├─ USART1 115200 (PA9/PA10)：HC-05 蓝牙，0xAA 帧 + CRC8 协议
  ├─ USART2 9600 (PA2/PA3)：SU-03T 离线语音（预留）
  └─ PB5 → PCA9685 OE；PB0 按键；PC13 状态灯；PA13/PA14 → SWD
```

## 已知限制与说明

- **力矩瓶颈**：MuJoCo 显示膝 / 外展 MG90S 在动态场景力矩 100% 吃满，是实物首要风险（应对：6 V 轨满力矩 / 曲柄比 / 减重 / 换舵机）。
- **电源余量**：2600 mAh / 0.15 Ω 电池峰值下最低 6.67 V，距 6.6 V 阈值仅约 70 mV；建议 3000 mAh 动力芯 + 低压迟滞。
- **预留接口**：MPU6050 硬件已留但正式固件未读取（Wokwi 演示版已实现读取与跌倒判定）；SU-03T / DFPlayer 仅初始化/留接口；6.6 V 欠压降速在 Wokwi 原型验证，待移植回 F411 固件。
- **弧线步态**：现有 `TurnGait` 瞬心映射在 V5 外展臂下未收敛，当前交付能力为直线爬行 + 原地转向。
- 旧文档 `docs/项目规划.md` §6 中 5 V/6 A 与旧 PCA 通道表为 V4 规划值，现行以 V5 为准（6 V/8 A、CH0–3 外展 / 4–7 俯仰 / 8–11 膝 / 12 尾）。

## 许可与致谢

课程大作业项目，仅供学习交流；引用的 STM32 HAL / CMSIS、Three.js、MuJoCo 等遵循各自开源许可。
