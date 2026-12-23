#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
V9.0 速度环 · 自动标定脚本
=====================================================================
用途
    替你按秒表往串口发 v / vb / vp / vk 命令，同时把板子回来的
    [SL] 行收下来，最后输出 3 个文件：
        Docs/autotune/autotune_<时间>.log    原始日志（带阶段标签）
        Docs/autotune/<...>.csv              每阶段的统计表
        Docs/autotune/<...>_结论.txt         人话结论 + 建议填的参数

你只需要做
    1. 把车架空（轮子悬空，别让它跑掉）
    2. 插上 USB-TTL，看设备管理器里是 COM 几
    3. 运行：
         "C:/Users/Jocker King/.workbuddy/binaries/python/envs/default/Scripts/python.exe" Tools/auto_tune.py --list
         "C:/Users/Jocker King/.workbuddy/binaries/python/envs/default/Scripts/python.exe" Tools/auto_tune.py --port COM5
    4. 跑完把 Docs/autotune/ 里最新的「结论.txt」发给我

脚本不会改固件、不会写死任何参数；vk 改的增益只在 RAM 里，掉电就没了。
=====================================================================
"""
import argparse
import csv
import os
import queue
import re
import statistics
import sys
import threading
import time
from datetime import datetime

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.stderr.write("缺少 pyserial。请用这个 python 运行：\n"
                     "  C:/Users/Jocker King/.workbuddy/binaries/python/envs/default/Scripts/python.exe\n")
    raise

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUTDIR = os.path.join(ROOT, "Docs", "autotune")

BAUD = 115200
SL_RE = re.compile(
    r"^\[SL\]\s+mode=(\d+)\s+tgt=(-?\d+),(-?\d+)\s+"
    r"act=(-?\d+),(-?\d+)\s+pwm=(-?\d+),(-?\d+)\s+"
    r"err=(-?\d+),(-?\d+)\s+kp=([\d.]+)\s+ki=([\d.]+)\s+"
    r"kd=([\d.]+)\s+flt=(\d+)"
)

# (阶段名, 阶段开始时依次发送的命令, 采集秒数, 说明)
# 关键：vb 是 toggle，所以进入台架前一律先 v0 保证从 OFF 切过去。
STAGES = [
    ("01_online",      ["v"],                        1.2, "确认固件在线"),
    ("02_bench_dir",   ["v0", "vb"],                 4.0, "台架转起来，看编码器方向/收敛"),
    ("03_stop",        ["v0"],                       0.6, "退出台架"),
    ("04_vp40",        ["vp40,40"],                  2.5, "手动开环 40 PWM，测转速"),
    ("05_vp80",        ["vp80,80"],                  2.5, "手动开环 80 PWM，测转速"),
    ("06_vp130",       ["vp130,130"],                3.5, "手动开环 130 PWM，测速度上限"),
    ("07_stop",        ["v0"],                       0.6, "停下"),
    ("08_kp1",         ["v0", "vk1,0,0", "vb"],      4.0, "PID: Kp=1.0 Ki=0"),
    ("09_kp2",         ["v0", "vk2,0,0", "vb"],      4.0, "PID: Kp=2.0 Ki=0"),
    ("10_kp2ki02",     ["v0", "vk2,0.2,0", "vb"],    4.0, "PID: Kp=2.0 Ki=0.2"),
    ("11_kp2ki035",    ["v0", "vk2,0.35,0", "vb"],   4.0, "PID: Kp=2.0 Ki=0.35"),
    ("12_finish",      ["v0"],                       1.0, "全部停下，出结果"),
]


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
        "kp": float(g[9]), "ki": float(g[10]), "kd": float(g[11]),
        "flt": int(g[12]),
    }


def serial_reader(ser, q, stop):
    buf = b""
    while not stop.is_set():
        try:
            data = ser.read(256)
        except serial.SerialException:
            break
        if not data:
            continue
        buf += data
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            q.put(raw.decode("utf-8", "replace").strip("\r "))


def pick_port(arg):
    ports = [(p.device, p.description or "") for p in list_ports.comports()]
    if arg and arg != "auto":
        for dev, desc in ports:
            if dev.lower() == arg.lower():
                return dev, desc
        raise SystemExit("找不到串口 %s。当前可用：\n%s" %
                         (arg, "\n".join("  %s  %s" % p for p in ports) or "  (无)"))
    candidates = [(d, s) for d, s in ports
                  if "蓝牙" not in s and "bluetooth" not in s.lower()]
    if len(candidates) == 1:
        return candidates[0]
    raise SystemExit("自动识别失败，请用 --port 指定。当前可用：\n%s" %
                     "\n".join("  %s  %s" % p for p in ports) or "  (无)")


def avg(xs):
    return sum(xs) / len(xs) if xs else 0.0


def analyze(stage_data):
    """stage_data: {stage_name: [sl_dict, ...]}"""
    out = []
    sl_all = stage_data.get("01_online", [])
    if not sl_all:
        out.append("【在线检查】没收到 [SL] 行：串口号/波特率不对，或没有烧 V9 固件。")
    else:
        out.append("【在线检查】OK，收到 [SL] 行，mode=%d（上电默认 0=关，正常）。" % sl_all[-1]["mode"])

    bench = stage_data.get("02_bench_dir", [])
    if not bench:
        out.append("【台架方向】没数据（vb 没进台架？）。")
    else:
        tail = bench[-15:]
        al = avg([s["act"][0] for s in tail])
        ar = avg([s["act"][1] for s in tail])
        if al > 3 and ar > 3:
            out.append("【台架方向】OK：左 act≈%.1f，右 act≈%.1f，都是正数。" % (al, ar))
        elif al < -3 and ar < -3:
            out.append("【台架方向】两轮都是负数：编码器方向整体反了，检查 ENC_*_INVERT。")
        elif al * ar < 0:
            out.append("【台架方向】左右一正一负：只有一侧编码器方向反了，重点查那一侧 A/B 相。")
        else:
            pl = avg([s["pwm"][0] for s in tail])
            out.append("【台架方向】轮子几乎没转（act≈%.1f/%.1f，pwm≈%.0f/%.0f）："
                       "查供电、STBY、电机线。" % (al, ar, pl, avg([s["pwm"][1] for s in tail])))

    curve = []
    for name in ("04_vp40", "05_vp80", "06_vp130"):
        rows = stage_data.get(name, [])
        if not rows:
            curve.append((name, None, None))
            continue
        tail = rows[-12:]
        curve.append((name,
                      avg([s["act"][0] for s in tail]),
                      avg([s["act"][1] for s in tail])))
    out.append("【开环转速曲线】")
    for name, l, r in curve:
        if l is None:
            out.append("  %-10s 无数据" % name)
        else:
            out.append("  %-10s 左 act=%5.1f  右 act=%5.1f  (计数/10ms)" % (name, l, r))
    v130 = curve[-1][1]
    if v130 is not None and v130 > 5:
        sug = int(round(v130 * 0.9))
        out.append("  → 建议 SL_COUNTS_AT_100 从 42 改成 %d（= vp130 实测 ×0.9）。" % sug)

    pid_rows = []
    for name in ("08_kp1", "09_kp2", "10_kp2ki02", "11_kp2ki035"):
        rows = stage_data.get(name, [])
        if not rows:
            continue
        target = rows[-1]["tgt"][0]
        tail = rows[-15:]
        acts = [s["act"][0] for s in tail]
        last = acts[-8:]
        steady_err = abs(avg(last) - target)
        overshoot = max(0, max([s["act"][0] for s in rows]) - target)
        ripple = statistics.pstdev(last) if len(last) > 1 else 0.0
        score = steady_err + 0.5 * overshoot + 0.5 * ripple
        pid_rows.append((name, rows[-1]["kp"], rows[-1]["ki"],
                         steady_err, overshoot, ripple, score))
    if pid_rows:
        _rows11 = stage_data.get("11_kp2ki035") or stage_data.get("10_kp2ki02") or []
        _tgt = _rows11[-1]["tgt"][0] if _rows11 else 0
        out.append("【PID 扫描】目标 %d 计数/10ms（= 固件里的 SL_BENCH_TARGET），"
                   "取最后 1.5 秒：" % _tgt)
        if _tgt > 0:
            _mx = 0
            for _rows in stage_data.values():
                for _s in _rows:
                    _mx = max(_mx, _s["act"][0], _s["act"][1])
            if _mx > 0 and _tgt > _mx * 1.05:
                out.append("  ⚠ 本档目标是 %.0f，而实测最高只到 %.0f —— 目标超过物理上限，"
                           "PID 会一直饱和在 130，这一段的静差/评分没有参考价值。"
                           % (_tgt, _mx))
                out.append("    把 SpeedLoop.h 的 SL_BENCH_TARGET 降到上限的 60~70%% 再跑。\n")
        out.append("  阶段            Kp   Ki   静差  过冲  波动  评分")
        for n, kp, ki, se, ov, rp, sc in pid_rows:
            out.append("  %-12s %4.1f %4.2f  %4.1f  %4.1f  %4.1f  %5.1f" %
                       (n, kp, ki, se, ov, rp, sc))
        best = min(pid_rows, key=lambda x: x[6])
        out.append("  → 最佳：%s（Kp=%.1f, Ki=%.2f）。" % (best[0], best[1], best[2]))
        flt = sum(s["flt"] for rows in stage_data.values() for s in rows)
        if flt:
            out.append("  ⚠ 出现 flt=1（堵转锁死）：目标太高或轮子卡住，先发 vr 解锁。")
    return "\n".join(out)


def run(port):
    os.makedirs(OUTDIR, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = os.path.join(OUTDIR, "autotune_%s.log" % stamp)
    csv_path = os.path.join(OUTDIR, "autotune_%s.csv" % stamp)
    txt_path = os.path.join(OUTDIR, "autotune_%s_结论.txt" % stamp)

    print("连接 %s @ %d ..." % (port, BAUD))
    ser = serial.Serial(port, BAUD, timeout=0.2, write_timeout=1)
    time.sleep(0.4)
    ser.reset_input_buffer()

    q = queue.Queue()
    stop = threading.Event()
    t = threading.Thread(target=serial_reader, args=(ser, q, stop), daemon=True)
    t.start()

    stage_data = {}
    raw_lines = []
    current = {"name": "00_init"}
    print("开始自动标定，全程约 30 秒。车架空了吧？现在别碰它。")

    try:
        for name, cmds, dur, note in STAGES:
            current["name"] = name
            print("\n[%s] %s" % (name, note))
            for cmd in cmds:
                ser.write((cmd + "\r").encode("ascii"))
                ser.flush()
                print("  -> " + cmd)
                time.sleep(0.18)
            end = time.monotonic() + dur
            rows = stage_data.setdefault(name, [])
            while time.monotonic() < end:
                try:
                    line = q.get(timeout=0.05)
                except queue.Empty:
                    continue
                raw_lines.append((current["name"], line))
                d = parse_sl(line)
                if d is not None:
                    rows.append(d)
                    if name in ("02_bench_dir", "06_vp130") and len(rows) % 10 == 0:
                        print("     act=%d,%d pwm=%d,%d" %
                              (d["act"][0], d["act"][1], d["pwm"][0], d["pwm"][1]))
    finally:
        stop.set()
        ser.close()
        t.join(timeout=1)

    with open(log_path, "w", encoding="utf-8") as f:
        for stage, line in raw_lines:
            f.write("[%-12s] %s\n" % (stage, line))

    with open(csv_path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["stage", "samples", "mode", "tgtL", "tgtR",
                    "actL_avg", "actR_avg", "actL_max", "actR_max",
                    "pwmL_avg", "pwmR_avg", "flt"])
        for name, rows in stage_data.items():
            if not rows:
                w.writerow([name, 0] + [""] * 11)
                continue
            tail = rows[-15:]
            w.writerow([
                name, len(rows), rows[-1]["mode"],
                rows[-1]["tgt"][0], rows[-1]["tgt"][1],
                round(avg([s["act"][0] for s in tail]), 2),
                round(avg([s["act"][1] for s in tail]), 2),
                max(s["act"][0] for s in rows), max(s["act"][1] for s in rows),
                round(avg([s["pwm"][0] for s in tail]), 1),
                round(avg([s["pwm"][1] for s in tail]), 1),
                max(s["flt"] for s in rows),
            ])

    conclusion = analyze(stage_data)
    header = ("V9 速度环自动标定结论\n"
              "时间：%s\n串口：%s\n\n" % (stamp, port))
    with open(txt_path, "w", encoding="utf-8") as f:
        f.write(header + conclusion + "\n\n"
                + "原始日志: %s\n统计表: %s\n" % (log_path, csv_path))

    print("\n" + "=" * 60)
    print(conclusion)
    print("=" * 60)
    print("\n文件已生成：\n  %s\n  %s\n  %s" % (txt_path, csv_path, log_path))


def self_test():
    """不接板子也能验证解析与分析逻辑"""
    samples = [
        "[SL] mode=3 tgt=20,20 act=19,20 pwm=88,90 err=-1,0 kp=2.00 ki=0.35 kd=0.00 flt=0",
        "[SL] mode=2 tgt=0,0 act=40,41 pwm=130,130 err=0,0 kp=2.00 ki=0.35 kd=0.00 flt=0",
        "[SL] mode=3 tgt=20,20 act=20,20 pwm=90,91 err=0,0 kp=2.00 ki=0.35 kd=0.00 flt=0",
        "seg=3 sm=120 st=2 sle=1 slt=30,30 sla=29,30 slp=88,90",
    ]
    for s in samples:
        print(s, "->", parse_sl(s))
    stage_data = {}
    for name in STAGES:
        stage_data[name[0]] = [parse_sl(samples[0]), parse_sl(samples[0])]
    stage_data["06_vp130"] = [parse_sl(samples[1])] * 20
    print("\n" + analyze(stage_data))


def main():
    ap = argparse.ArgumentParser(description="V9 速度环自动标定")
    ap.add_argument("--port", default="auto", help="串口号，如 COM5；auto=自动识别")
    ap.add_argument("--list", action="store_true", help="只列出可用串口")
    ap.add_argument("--self-test", action="store_true", help="不接板子，自测解析逻辑")
    args = ap.parse_args()

    if args.self_test:
        self_test()
        return
    if args.list:
        ps = list(list_ports.comports())
        if not ps:
            print("没找到串口。插上 USB-TTL 再试。")
        for p in ps:
            print("%-8s %s" % (p.device, p.description or ""))
        return
    port, desc = pick_port(args.port)
    print("使用串口：%s  (%s)" % (port, desc))
    run(port)


if __name__ == "__main__":
    main()
