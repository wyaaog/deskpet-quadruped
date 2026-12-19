# -*- coding: utf-8 -*-
"""嵌入式仿真公共参数：MCU、I2C、任务集

所有数值来自 params_v4.json 与固件实现，属于“参数表估算”，
实物阶段需用示波器/逻辑分析仪标定。
"""
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
CFG = json.load(open(ROOT / "硬件设计" / "params_v4.json", encoding="utf-8"))

F_CPU_MHZ = 100.0
F_CPU = F_CPU_MHZ * 1e6
I2C_HZ = 400_000.0
UART_BAUD = 115_200.0

# I2C：每字节 9 bit（8 数据 + ACK），再加 start/stop/地址开销
I2C_BYTE_US = 9.0 / I2C_HZ * 1e6          # 22.5 us @400 kHz
I2C_OVERHEAD_US = 40.0                    # start + address + stop 的粗略值

# 任务集：name, period_ms, chunks_ms, priority（0 最高）
# chunks 表示一次激活内不可抢占的临界区序列；I2C 传输按“每页/每路”切块
TASKS = [
    dict(name="安全/看门狗", period=1.0, chunks=[0.005], prio=0, color="#c0392b"),
    dict(name="步态 100Hz", period=10.0, chunks=[0.040], prio=1, color="#1f4e79"),
    dict(name="舵机 50Hz", period=20.0, chunks=[0.135] * 13, prio=2, color="#e67e22"),
    dict(name="IMU 100Hz", period=10.0, chunks=[0.340], prio=3, color="#2e7d32"),
    dict(name="表情 20fps", period=50.0, chunks=[3.0] * 8, prio=4, color="#8e44ad"),
    dict(name="通信 20Hz", period=50.0, chunks=[0.870], prio=5, color="#7f8c8d"),
]

# 总线事务：name, bytes, rate_hz
BUS_TX = [
    dict(name="PCA9685 单路", bytes=5, rate=13 * 50, note="13 路 × 50 Hz"),
    dict(name="MPU6050 读", bytes=15, rate=100, note="14 B 数据 + 寄存器"),
    dict(name="OLED 整帧", bytes=1064, rate=20, note="8 页 × (4 命令 + 129 数据)"),
    dict(name="UART 命令帧", bytes=10, rate=20, note="0xAA 帧 @115200"),
]


def i2c_us(nbytes):
    return nbytes * I2C_BYTE_US + I2C_OVERHEAD_US


def bus_util(nbytes, rate):
    return i2c_us(nbytes) * 1e-6 * rate


def crc8(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def frame(cmd, payload=b""):
    body = bytes([cmd]) + bytes(payload)
    return bytes([0xAA, len(body) + 1]) + body + bytes([crc8(body)])


def leg_phase(t, leg):
    ph = CFG["gait"]["phase"][leg]
    return (t * CFG["gait"]["freq_hz"] + ph) % 1.0
