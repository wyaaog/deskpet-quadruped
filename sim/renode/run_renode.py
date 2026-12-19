# -*- coding: utf-8 -*-
"""Renode 固件级仿真：启动 deskpet_renode.axf，捕获 USART1 心跳

用法：
  python sim/renode/run_renode.py
  set RENODE=C:\\path\\to\\renode.exe
输出：out/renode_summary.json、out/uart.log
"""
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE / "out"
OUT.mkdir(exist_ok=True)


def find_renode():
    env = os.environ.get("RENODE")
    if env and Path(env).exists():
        return Path(env)
    cmd = shutil.which("renode")
    if cmd:
        return Path(cmd)
    candidates = [
        Path(os.environ.get("USERPROFILE", "")) / "renode-1.17.1" / "renode_1.17.1-portable" / "renode.exe",
        Path(r"C:\Program Files\Renode\renode.exe"),
    ]
    for p in candidates:
        if p.exists():
            return p
    return None


def main():
    renode = find_renode()
    if renode is None:
        print("未找到 Renode。请设置 RENODE 环境变量，或安装 Renode 1.17.1。")
        return 2

    log = OUT / "uart.log"
    # Renode 的 CreateFileBackend 在文件不存在时会阻塞；先创建空文件
    log.write_text("", encoding="utf-8")
    console = OUT / "renode_console.log"
    cmd = [str(renode), "--disable-gui", "--plain", "run_renode.resc"]
    try:
        with open(console, "w", encoding="utf-8", errors="ignore") as f:
            r = subprocess.run(cmd, cwd=HERE, stdout=f, stderr=subprocess.STDOUT, timeout=60)
        rc = r.returncode
    except subprocess.TimeoutExpired:
        rc = -1
    text = console.read_text(encoding="utf-8", errors="ignore") if console.exists() else ""
    uart = log.read_text(encoding="utf-8", errors="ignore") if log.exists() else ""
    beats = uart.count("R")

    faults = []
    for key in ("non existing peripheral", "Unhandled exception", "CPU abort", "HardFault"):
        if key.lower() in text.lower():
            faults.append(key)
    summary = dict(
        renode=str(renode),
        exit_code=rc,
        booted=("Machine started" in text) or beats > 0,
        heartbeats=beats,
        uart=uart,
        faults=faults,
        log_tail="\n".join(text.strip().splitlines()[-12:]),
    )
    json.dump(summary, open(OUT / "renode_summary.json", "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)

    print("=" * 72)
    print("Renode 固件级仿真")
    print("=" * 72)
    print(f"  Renode: {renode}")
    print(f"  退出码: {rc}  启动: {'是' if summary['booted'] else '否'}  "
          f"心跳: {beats}  故障: {faults if faults else '无'}")
    print(f"  USART1: {uart!r}")
    print(f"  指标：{OUT / 'renode_summary.json'}")
    ok = summary["booted"] and beats >= 2 and not faults
    print("  结果：", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
