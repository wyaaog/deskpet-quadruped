# -*- coding: utf-8 -*-
"""编译 PC 版固件，并与 Python 参考（leg_kin 步态 + 同参数限幅/斜率）逐点对照"""
import csv
import math
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FW = ROOT / "嵌入式" / "firmware"
BUILD = ROOT / "嵌入式" / "tests" / "build"
sys.path.insert(0, str(ROOT / "硬件设计"))

import leg_kin as LK  # noqa: E402

LEGS = ("FL", "FR", "RL", "RR")
DEG = 180.0 / math.pi
DT = 0.01
SLEW = 6.0 * DT
H = LK.GAIT["stance_height_mm"]


def build_and_run(dur=8.0):
    subprocess.run([sys.executable, str(ROOT / "嵌入式" / "tools" / "gen_params.py")], check=True)
    BUILD.mkdir(parents=True, exist_ok=True)
    exe = BUILD / "pc_sim.exe"
    src = [FW / "app" / "gait.c", FW / "app" / "robot.c", FW / "app" / "behavior.c",
           FW / "app" / "face.c", FW / "app" / "protocol.c",
           FW / "port" / "pc" / "pc_main.c"]
    subprocess.run(["gcc", "-O2", "-Wall", "-Wextra", f"-I{FW / 'app'}", f"-I{FW / 'hal'}",
                    *[str(s) for s in src], "-lm", "-o", str(exe)], check=True)
    st = subprocess.run([str(exe), "0.1", "selftest"], capture_output=True, text=True, check=True).stdout
    if "expr=1" not in st:
        raise RuntimeError(f"协议/表情自测失败：{st!r}")
    out = subprocess.run([str(exe), str(dur)], capture_output=True, text=True, check=True).stdout
    return list(csv.DictReader(out.strip().splitlines()))


def limits():
    j = LK.CFG["joint"]
    p_base = LK.TH1M + 90.0
    p = sorted((math.radians(-(-j["pitch_min_deg"] - p_base)),
                math.radians(-(-j["pitch_max_deg"] - p_base))))
    k = sorted((math.radians(-(-j["knee_min_deg"] - LK.QNM)),
                math.radians(-(-j["knee_max_deg"] - LK.QNM))))
    return p, k


LIM = limits()


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def slew(cur, tgt, dmax):
    return cur + clamp(tgt - cur, -dmax, dmax)


def reference(dur):
    prev_p = [0.0] * 4
    prev_k = [0.0] * 4
    out = {}
    for i in range(int(dur / DT) + 1):
        t = (i + 1) * DT
        s = min(1.0, t / 0.8)
        p, k = [], []
        for lg in LEGS:
            fx, fz, _ = LK.foot_target_stance(lg, t, H)
            x = 0.0 + s * (fx - 0.0)
            z = -H + s * (fz + H)
            th, q = LK.ik_m(x, z)
            p.append(clamp(-(th - LK.TH1M) / DEG, *LIM[0]))
            k.append(clamp(-(q - LK.QNM) / DEG, *LIM[1]))
        for j in range(4):
            prev_p[j] = slew(prev_p[j], p[j], SLEW)
            prev_k[j] = slew(prev_k[j], k[j], SLEW)
        tail = s * LK.CFG["tail"]["sweep_deg"] / DEG * math.sin(
            2 * math.pi * LK.CFG["tail"]["freq_hz"] * t)
        out[round(t, 3)] = (prev_p[:], prev_k[:], tail)
    return out


def main():
    rows = build_and_run()
    ref = reference(8.0)
    ep = ek = et = er = 0.0
    n = 0
    for row in rows:
        t = round(float(row["t"]), 3)
        if t < 3.0 or t not in ref:
            continue
        n += 1
        rp, rk, rt = ref[t]
        er = max(er, max(abs(float(row[f"r{i}"])) for i in range(4)))
        ep = max(ep, max(abs(float(row[f"p{i}"]) - rp[i]) for i in range(4)))
        ek = max(ek, max(abs(float(row[f"k{i}"]) - rk[i]) for i in range(4)))
        et = max(et, abs(float(row["tail"]) - rt))
    print(f"对照点数 {n}（t ≥ 3 s）")
    print(f"  roll 最大偏差 {er * DEG:.3f}°（直行应为 0）")
    print(f"  hip  最大偏差 {ep * DEG:.3f}°")
    print(f"  knee 最大偏差 {ek * DEG:.3f}°")
    print(f"  tail 最大偏差 {et * DEG:.3f}°")
    ok = max(er, ep, ek, et) * DEG < 0.05
    print("结果：", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
