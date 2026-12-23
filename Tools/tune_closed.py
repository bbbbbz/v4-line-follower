#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
V9P00 速度环 · 闭环分档实测
=====================================================================
目的
    auto_tune.py 的 PID 扫描用的是台架目标 20，但实测物理上限只有约 15.7
    计数/10ms —— 目标超过上限时 PID 永远饱和在 130，扫出来的"静差"其实
    是"物理到不了"，无法用来选增益。

    本脚本改用 v1 + vt<N>,<N> 逐档给定一个**能到达**的目标，测每一档
    在闭环下的真实表现：均值、波动、稳态 PWM、是否触发堵转。

用法
    PY="C:/Users/Jocker King/.workbuddy/binaries/python/envs/default/Scripts/python.exe"
    "$PY" Tools/tune_closed.py --port COM7
    "$PY" Tools/tune_closed.py --port COM7 --targets 4,6,8,10,12,14
    "$PY" Tools/tune_closed.py --port COM7 --vk 2.0,0.35,0

注意
    - 车必须架空。
    - 只改 RAM 里的增益，掉电恢复；不会写任何文件到固件。
=====================================================================
"""
import argparse
import re
import statistics
import sys
import time

try:
    import serial
except ImportError:
    sys.stderr.write("缺少 pyserial，请用 venv 的 python 运行\n")
    raise

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

SL_RE = re.compile(
    r"^\[SL\]\s+mode=(\d+)\s+tgt=(-?\d+),(-?\d+)\s+"
    r"act=(-?\d+),(-?\d+)\s+pwm=(-?\d+),(-?\d+)\s+"
    r"err=(-?\d+),(-?\d+)\s+kp=([\d.]+)\s+ki=([\d.]+)\s+"
    r"kd=([\d.]+)\s+flt=(\d+)"
)


def parse_sl(line):
    m = SL_RE.match(line.strip())
    if not m:
        return None
    g = m.groups()
    return {
        "mode": int(g[0]),
        "tgt": (int(g[1]), int(g[2])),
        "act": (int(g[3]), int(g[4])),
        "pwm": (int(g[5]), int(g[6])),
        "err": (int(g[7]), int(g[8])),
        "flt": int(g[12]),
    }


class Board(object):
    def __init__(self, port):
        self.ser = serial.Serial(port, 115200, timeout=0.05)
        self.buf = b""
        time.sleep(0.3)
        self.ser.reset_input_buffer()

    def send(self, cmd):
        self.ser.write((cmd + "\r").encode())

    def _eat(self, until):
        """读到 until 为止，把能解析的 [SL] 行都返回"""
        out = []
        while time.time() < until:
            data = self.ser.read(512)
            if not data:
                continue
            self.buf += data
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").strip("\r ")
                if not line.startswith("[SL]"):
                    continue
                d = parse_sl(line)
                if d:
                    out.append(d)
        return out

    def drain(self, seconds):
        return self._eat(time.time() + seconds)

    def poll(self, seconds, hz=5.0):
        """
        闭环模式下板子**不会**自动打 [SL] 行（只有台架/手动模式才每 100ms
        自动打）。所以按 hz 主动发 v 查询，每次留 1/hz 的时间读回显。
        """
        out = []
        period = 1.0 / hz
        t_end = time.time() + seconds
        while time.time() < t_end:
            self.send("v")
            out.extend(self._eat(time.time() + period * 0.85))
        return out

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


def stats(vals):
    if not vals:
        return None
    return {
        "mean": statistics.mean(vals),
        "min": min(vals),
        "max": max(vals),
        "sd": statistics.pstdev(vals) if len(vals) > 1 else 0.0,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--targets", default="4,6,8,10,12,14")
    ap.add_argument("--vk", default="", help="例如 2.0,0.35,0")
    ap.add_argument("--settle", type=float, default=1.6, help="每档稳定等待秒数")
    ap.add_argument("--sample", type=float, default=1.6, help="每档采样秒数")
    args = ap.parse_args()

    targets = [int(x) for x in args.targets.split(",") if x.strip()]

    b = Board(args.port)
    print("连接 %s @115200" % args.port)
    print("车架空了吧？现在开始逐档闭环，共 %d 档，约 %.0f 秒。\n"
          % (len(targets), len(targets) * (args.settle + args.sample) + 4))

    # 干净起步：先关、清故障
    b.send("v0")
    b.drain(0.4)
    b.send("vr")
    b.drain(0.4)
    b.send("v1")          # 开闭环，目标 0
    b.drain(0.5)
    if args.vk:
        b.send("vk" + args.vk)
        b.drain(0.5)
        print("增益已设：%s\n" % args.vk)

    rows = []
    for t in targets:
        b.send("vt%d,%d" % (t, t))
        b.poll(args.settle, hz=4.0)   # 等它稳下来（顺便持续查询）
        data = b.poll(args.sample, hz=6.0)   # 采样
        if not data:
            print("目标 %2d: 没收到 [SL] 行" % t)
            continue
        aL = [d["act"][0] for d in data]
        aR = [d["act"][1] for d in data]
        pL = [d["pwm"][0] for d in data]
        pR = [d["pwm"][1] for d in data]
        flt = max(d["flt"] for d in data)
        sL, sR = stats(aL), stats(aR)
        rows.append({
            "tgt": t, "n": len(data),
            "L": sL, "R": sR,
            "pL": statistics.mean(pL), "pR": statistics.mean(pR),
            "flt": flt,
        })
        print("目标 %2d | 左 均%5.1f 波%4.1f [%d~%d] pwm%5.1f | "
              "右 均%5.1f 波%4.1f [%d~%d] pwm%5.1f | flt=%d"
              % (t, sL["mean"], sL["max"] - sL["min"], sL["min"], sL["max"],
                 statistics.mean(pL),
                 sR["mean"], sR["max"] - sR["min"], sR["min"], sR["max"],
                 statistics.mean(pR), flt))

    b.send("vt0,0")
    b.drain(0.6)
    b.send("v0")
    b.drain(0.6)
    b.close()

    print("\n================ 判读 ================")
    if not rows:
        print("没有任何数据，检查串口/固件版本。")
        return

    ok = []
    for r in rows:
        # 稳态达标：两边均值都在目标 ±1 内，且波动 <= 2
        goodL = abs(r["L"]["mean"] - r["tgt"]) <= 1.0
        goodR = abs(r["R"]["mean"] - r["tgt"]) <= 1.0
        quiet = (r["L"]["max"] - r["L"]["min"] <= 2) and \
                (r["R"]["max"] - r["R"]["min"] <= 2)
        sat = (r["pL"] >= 129 and r["pR"] >= 129)
        if goodL and goodR and quiet and not sat:
            ok.append(r["tgt"])
            tag = "达标"
        elif sat:
            tag = "饱和(超物理上限)"
        elif not goodL and r["L"]["mean"] < r["tgt"] - 1:
            tag = "左轮追不上"
        else:
            tag = "不稳"
        print("  目标 %2d -> %s" % (r["tgt"], tag))

    if ok:
        print("\n闭环可用的目标区间：%d ~ %d 计数/10ms" % (min(ok), max(ok)))
        print("  换算约 %.0f ~ %.0f mm/s（按 968 计数/圈、204mm/圈）"
              % (min(ok) * 20.4, max(ok) * 20.4))
    else:
        print("\n没有任何一档完全达标 —— 看下面逐档现象找原因。")

    print("\n若左轮在低档明显追不上：先加大 SL_L_KICK_PWM，"
          "再考虑加 MOTOR_LEFT_TRIM。")


if __name__ == "__main__":
    main()
