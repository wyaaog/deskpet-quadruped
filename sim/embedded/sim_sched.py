# -*- coding: utf-8 -*-
"""实时调度与时序仿真

两种模型：
1. 当前固件的超循环（main while + HAL_Delay(10) + 阻塞 I2C）
2. 若移植到固定优先级 RTOS 的可行性（任务集 + 不可抢占临界区）

输出：out/sched.json、out/fig_sched.png
"""
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from common import TASKS, i2c_us

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

OUT = Path(__file__).resolve().parent / "out"
OUT.mkdir(exist_ok=True)

TICK_MS = 0.01
WARMUP_MS = 500.0
DURATION_MS = 2000.0

# 当前 main.c 的实测/估算执行时间（ms）
T_GAIT = 0.040
T_SERVO = 13 * (i2c_us(5) * 1e-3)      # 13 路 PCA9685，阻塞
T_FACE_PAGE = i2c_us(129 + 4) * 1e-3   # 一页 129 数据 + 4 命令
T_FACE = 8 * T_FACE_PAGE               # 整帧
T_COMM = 10 * 10 / 115200 * 1e3        # 10 B @115200
T_BEHAVIOR = 0.010


def superloop(duration=DURATION_MS):
    """当前 main 循环：HAL_Delay(10) + 阻塞 I2C"""
    rows = []
    t = 0.0
    loop = 0
    while t < duration:
        exec_ms = T_GAIT + T_SERVO + T_COMM + T_BEHAVIOR
        face = (loop % 5 == 0)
        if face:
            exec_ms += T_FACE
        t += exec_ms + 10.0
        rows.append((t, exec_ms, 1 if face else 0, T_SERVO, T_FACE if face else 0.0))
        loop += 1
    # 统计稳态
    steady = [r for r in rows if r[0] > WARMUP_MS]
    periods = [steady[i][0] - steady[i - 1][0] for i in range(1, len(steady))]
    periods.sort()
    mean = sum(periods) / len(periods)
    p95 = periods[int(0.95 * (len(periods) - 1))]
    return dict(
        loops=len(rows),
        mean_period_ms=round(mean, 2),
        median_period_ms=round(periods[len(periods) // 2], 2),
        p95_period_ms=round(p95, 2),
        max_period_ms=round(max(periods), 2),
        min_period_ms=round(min(periods), 2),
        effective_gait_hz=round(1000.0 / mean, 1),
        jitter_ms=round(max(periods) - min(periods), 2),
        over_10ms_pct=round(100.0 * sum(1 for p in periods if p > 10.5) / len(periods), 1),
        face_frame_ms=round(T_FACE, 2),
        servo_ms=round(T_SERVO, 2),
        rows=[[round(r[0], 2), round(r[1], 3), r[2]] for r in rows],
    )


def paged():
    """当前固件：10 ms 截止期，每次只刷 1 页 OLED"""
    work = T_GAIT + T_SERVO + T_COMM + T_BEHAVIOR + T_FACE_PAGE
    period = max(10.0, work)
    return dict(
        work_ms=round(work, 2),
        period_ms=round(period, 2),
        effective_gait_hz=round(1000.0 / period, 1),
        face_frame_ms=round(8 * period, 2),
        face_fps=round(1000.0 / (8 * period), 1),
        cpu_pct=round(100.0 * work / period, 1),
        oled_bus_pct=round(100.0 * T_FACE_PAGE / period, 1),
        note="1 页/10 ms；2 页/10 ms 可到 25 fps，但 CPU 约 89%、总线约 74%",
    )


def rtos(duration=DURATION_MS):
    """固定优先级抢占式：每个任务由若干不可抢占 chunk 组成"""
    tasks = []
    for spec in TASKS:
        chunks = [max(1, int(round(c / TICK_MS))) for c in spec["chunks"]]
        tasks.append(dict(spec=spec, period=max(1, int(round(spec["period"] / TICK_MS))),
                          chunks=chunks, queue=[], current=None, rem=0,
                          release=0.0, next_release=0.0, active=False,
                          resp=[], misses=0, runs=[]))
    now = 0.0
    ticks = int(duration / TICK_MS)
    for i in range(ticks):
        now = i * TICK_MS
        # 释放/超期检查
        for t in tasks:
            if now + 1e-9 >= t["next_release"]:
                if t["active"] and (t["queue"] or t["current"] is not None):
                    t["misses"] += 1
                t["queue"] = list(t["chunks"])
                t["current"] = None
                t["rem"] = 0
                t["release"] = now
                t["active"] = True
                t["next_release"] += t["period"] * TICK_MS
                while t["next_release"] <= now + 1e-9:
                    t["next_release"] += t["period"] * TICK_MS
        # 选最高优先级（prio 最小）
        run = None
        for t in sorted(tasks, key=lambda x: x["spec"]["prio"]):
            if t["active"] and (t["current"] is not None or t["queue"]):
                run = t
                break
        if run is None:
            continue
        if run["current"] is None:
            run["current"] = run["queue"].pop(0)
            run["rem"] = run["current"]
        run["rem"] -= 1
        if run["runs"] and abs(run["runs"][-1][1] - now) < 1e-9:
            run["runs"][-1][1] = now + TICK_MS
        else:
            run["runs"].append([now, now + TICK_MS])
        if run["rem"] <= 0:
            run["current"] = None
            if not run["queue"]:
                run["active"] = False
                if now > WARMUP_MS:
                    run["resp"].append(now - run["release"])
    util = sum(sum(t["spec"]["chunks"]) / t["spec"]["period"] for t in tasks)
    res = {"utilization_pct": round(util * 100, 1), "tasks": []}
    for t in tasks:
        spec = t["spec"]
        resp = t["resp"] or [0.0]
        res["tasks"].append(dict(
            name=spec["name"], period_ms=spec["period"],
            wcet_ms=round(sum(spec["chunks"]), 3),
            resp_avg_ms=round(sum(resp) / len(resp), 2),
            resp_max_ms=round(max(resp), 2),
            deadline_misses=t["misses"],
        ))
    return res


def plot(sl, rt):
    fig, ax = plt.subplots(1, 2, figsize=(11.2, 4.2))
    rows = sl["rows"]
    t = [r[0] for r in rows]
    p = [rows[i][0] - rows[i - 1][0] for i in range(1, len(rows))]
    ax[0].plot(t[1:], p, lw=1.0, color="#1f4e79")
    ax[0].axhline(10.0, color="#c0392b", ls="--", lw=1, label="10 ms 目标")
    ax[0].set_xlabel("t / ms"); ax[0].set_ylabel("实际循环周期 / ms")
    ax[0].set_title("(a) 当前超循环：表情整帧刷新造成的周期抖动")
    ax[0].grid(alpha=.3); ax[0].legend(fontsize=8)

    names = [x["name"] for x in rt["tasks"]]
    wcet = [x["wcet_ms"] for x in rt["tasks"]]
    ax[1].barh(names, wcet, color=["#c0392b", "#1f4e79", "#e67e22", "#2e7d32", "#8e44ad", "#7f8c8d"])
    ax[1].set_xlabel("单次激活 WCET / ms")
    ax[1].set_title(f"(b) 固定优先级 RTOS 模型：CPU 利用率 {rt['utilization_pct']:.1f}%")
    ax[1].grid(alpha=.3, axis="x")
    fig.tight_layout()
    fig.savefig(OUT / "fig_sched.png", dpi=190)
    plt.close(fig)


def main():
    sl = superloop()
    pg = paged()
    rt = rtos()
    sl.pop("rows")
    out = {"superloop": sl, "paged": pg, "rtos": rt}
    json.dump(out, open(OUT / "sched.json", "w", encoding="utf-8"), ensure_ascii=False, indent=2)
    plot(superloop(), rt)

    print("=" * 72)
    print("实时调度与时序仿真")
    print("=" * 72)
    print(f"原超循环：平均周期 {sl['mean_period_ms']} ms，等效步态 {sl['effective_gait_hz']} Hz，"
          f"最大 {sl['max_period_ms']} ms，抖动 {sl['jitter_ms']} ms，"
          f"超过 10.5 ms 的比例 {sl['over_10ms_pct']}%")
    print(f"  OLED 整帧 {sl['face_frame_ms']} ms，舵机 13 路 {sl['servo_ms']} ms")
    print(f"分页刷新（当前固件）：{pg['period_ms']} ms 截止期，步态 {pg['effective_gait_hz']} Hz，"
          f"表情 {pg['face_fps']} fps，CPU {pg['cpu_pct']}%，OLED 总线 {pg['oled_bus_pct']}%")
    print(f"RTOS 模型：CPU 利用率 {rt['utilization_pct']}%")
    for t in rt["tasks"]:
        print(f"  {t['name']:<10} 周期 {t['period_ms']:>4.0f} ms  WCET {t['wcet_ms']:>6.2f} ms  "
              f"响应 max {t['resp_max_ms']:>6.2f} ms  超期 {t['deadline_misses']}")
    print(f"  指标：{OUT / 'sched.json'}")
    print(f"  图：{OUT / 'fig_sched.png'}")


if __name__ == "__main__":
    main()
