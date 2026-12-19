# -*- coding: utf-8 -*-
"""通信协议与故障注入仿真

- 0xAA 帧 + CRC8 在误码/丢包下的成功率
- I2C NACK 对 13 路舵机更新的影响
- 看门狗余量

输出：out/proto.json、out/fig_proto.png
"""
import json
import random
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from common import crc8, frame

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
OUT = Path(__file__).resolve().parent / "out"
OUT.mkdir(exist_ok=True)
random.seed(20261126)


def flip_bits(data, ber):
    out = bytearray(data)
    for i in range(len(out)):
        if random.random() < ber * 8:
            out[i] ^= 1 << random.randrange(8)
    return bytes(out)


def decode(data):
    if len(data) < 4 or data[0] != 0xAA:
        return None
    ln = data[1]
    if ln < 2 or len(data) != ln + 2:
        return None
    body = data[2:2 + ln - 1]
    if crc8(body) != data[2 + ln - 1]:
        return None
    return body


def channel(ber=0.0, loss=0.0, retries=0, n=3000):
    cmd = 0x01
    payload = bytes([1, 0x20])
    tx = frame(cmd, payload)
    ok = crc_err = undetected = lost = 0
    latency_ms = 0.0
    for _ in range(n):
        got = False
        for _try in range(retries + 1):
            if random.random() < loss:
                continue
            rx = flip_bits(tx, ber)
            body = decode(rx)
            if body is None:
                crc_err += 1
                continue
            if body[0] != cmd or body[1:] != payload:
                undetected += 1
                continue
            ok += 1
            latency_ms += (len(tx) * 10.0 / 115200 * 1e3) * (_try + 1)
            got = True
            break
        if not got:
            lost += 1
    return dict(ok=ok, crc_err=crc_err, undetected=undetected, lost=lost,
                success_pct=round(100.0 * ok / n, 2),
                avg_latency_ms=round(latency_ms / max(ok, 1), 2))


def main():
    bers = [1e-6, 1e-5, 1e-4, 1e-3, 3e-3, 1e-2]
    ber_rows = []
    for ber in bers:
        r0 = channel(ber=ber, retries=0)
        r3 = channel(ber=ber, retries=3)
        ber_rows.append(dict(ber=ber, no_retry=r0, retry3=r3))

    losses = [0.0, 0.01, 0.05, 0.10, 0.20, 0.30]
    loss_rows = []
    for p in losses:
        loss_rows.append(dict(loss=p, retry0=channel(loss=p, retries=0),
                              retry2=channel(loss=p, retries=2),
                              retry4=channel(loss=p, retries=4)))

    p_nack = 0.01
    nack_no = 1.0 - (1.0 - p_nack) ** 13
    nack_3 = 1.0 - (1.0 - p_nack ** 4) ** 13
    wd_timeout = 100.0
    max_loop = 37.16
    out = dict(
        ber=ber_rows,
        loss=loss_rows,
        nack=dict(p_per_tx=p_nack, tx_per_cycle=13,
                  cycle_loss_no_retry_pct=round(nack_no * 100, 3),
                  cycle_loss_retry3_pct=round(nack_3 * 100, 6)),
        watchdog=dict(timeout_ms=wd_timeout, max_loop_ms=max_loop,
                      margin_ms=round(wd_timeout - max_loop, 2)),
    )
    json.dump(out, open(OUT / "proto.json", "w", encoding="utf-8"), ensure_ascii=False, indent=2)

    fig, ax = plt.subplots(1, 2, figsize=(11.2, 4.0))
    x = [r["ber"] for r in ber_rows]
    ax[0].semilogx(x, [r["no_retry"]["success_pct"] for r in ber_rows], "o-", label="无重试")
    ax[0].semilogx(x, [r["retry3"]["success_pct"] for r in ber_rows], "s-", label="重试 3 次")
    ax[0].set_xlabel("误码率 BER"); ax[0].set_ylabel("命令成功率 / %")
    ax[0].set_title("(a) 误码下的 0xAA/CRC8 帧成功率")
    ax[0].grid(alpha=.3); ax[0].legend(fontsize=8)

    x = [r["loss"] * 100 for r in loss_rows]
    for key, label, color in (("retry0", "无重试", "#c0392b"),
                              ("retry2", "重试 2 次", "#e67e22"),
                              ("retry4", "重试 4 次", "#2e7d32")):
        ax[1].plot(x, [r[key]["success_pct"] for r in loss_rows], "o-", label=label, color=color)
    ax[1].set_xlabel("整帧丢失率 / %"); ax[1].set_ylabel("命令成功率 / %")
    ax[1].set_title("(b) 丢包与重试")
    ax[1].grid(alpha=.3); ax[1].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "fig_proto.png", dpi=190)
    plt.close(fig)

    print("=" * 72)
    print("通信协议与故障注入仿真")
    print("=" * 72)
    for r in ber_rows:
        print(f"  BER={r['ber']:.0e}  无重试 {r['no_retry']['success_pct']:>6.2f}%  "
              f"重试3 {r['retry3']['success_pct']:>6.2f}%  未检出 {r['no_retry']['undetected']}")
    for r in loss_rows:
        print(f"  丢包 {r['loss']*100:>4.0f}%  无重试 {r['retry0']['success_pct']:>6.2f}%  "
              f"重试2 {r['retry2']['success_pct']:>6.2f}%  重试4 {r['retry4']['success_pct']:>6.2f}%")
    print(f"  I2C NACK 1%：每周期至少一路失败 无重试 {out['nack']['cycle_loss_no_retry_pct']}% / "
          f"重试3 {out['nack']['cycle_loss_retry3_pct']}%")
    print(f"  看门狗 100 ms，最大循环 {max_loop} ms，余量 {out['watchdog']['margin_ms']} ms")
    print(f"  指标：{OUT / 'proto.json'}")
    print(f"  图：{OUT / 'fig_proto.png'}")


if __name__ == "__main__":
    main()
