#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
ff_sweep.py — 前馈倍率"逐步累积"扫描（串口引导式，不用改固件）
=====================================================================
思路
    前馈只在 0→非 0（起步 / 换向 / 转弯恢复）那一下注入。脚本自己占住串口：
      1) 发 vf<档位>，确认回显 [FF] scale=xx%
      2) 提示你把车摆回起点、按 PA0 发车
      3) 监听到 ">> start" 开始记这一趟，">> stop" 结束
      4) 这一趟里算：直道稳态 slp（该目标真正需要的油门）、起步到 90% 目标用了多久、
         起步超调多少、起步第一拍给了多少 PWM、有没有顶到 240
      5) 同一档跑多趟累积成均值/中位，再换下一档
    默认自适应：先用 vf0 跑一趟 → 拿稳态 slp 反推"理论倍率" → 再自动测
    理论倍率 -10 / 本身 / +10 三档各若干趟，最后输出对比表和推荐值。

用法（先在 update6612_V1.115 目录里确认串口空闲，同一 COM 口不能再开别的程序）
    python Tools/ff_sweep.py --port COM8                 # 自适应：0 → 理论±10 三档，每档 1 趟
    python Tools/ff_sweep.py --port COM8 --laps 2        # 每档跑 2 趟（累积更稳）
    python Tools/ff_sweep.py --port COM8 --levels 0,45,50,55,60   # 指定档位逐档扫
    python Tools/ff_sweep.py --port COM8 --ramp 0:70:5            # 从 0 到 70 每 5 一档逐渐加
    python Tools/ff_sweep.py --selftest                  # 不连车，自测分析逻辑

产物（Docs/ffsweep/）
    ffsweep_<时间>.log   原始串口记录（带时间戳）
    ffsweep_<时间>.csv   每趟一行的明细
    ffsweep_<时间>.txt   每档汇总 + 推荐倍率

注意
    - 前馈要落地摩擦才有意义：桌面架空只能看"窜不窜"的趋势，稳态 slp 会偏小，
      算出的倍率偏低；最后定值请落地跑（或至少让驱动轮带着负载）。
    - 脚本发的 vf 断电就丢，所以标定期间别断电。
    - 中途 Ctrl+C 会停下并照常输出已有汇总。
=====================================================================
"""
import argparse
import csv
import os
import re
import statistics
import sys
import time

try:
    import serial
except ImportError:
    sys.stderr.write("缺少 pyserial，请用带 pyserial 的 python 运行本脚本\n")
    raise

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUTDIR = os.path.join(ROOT, "Docs", "ffsweep")

FF_BIAS_X100 = 40       # SL_FF_BIAS_X100 / 100
FF_GAIN_X100 = 5        # SL_FF_GAIN_X100 / 100

RE_SLT = re.compile(r"\bslt=\s*(-?\d+),\s*(-?\d+)")
RE_SLA = re.compile(r"\bsla=\s*(-?\d+),\s*(-?\d+)")
RE_SLP = re.compile(r"\bslp=\s*(-?\d+),\s*(-?\d+)")
RE_TCST = re.compile(r"\btcst=(-?\d+)")
RE_SFLT = re.compile(r"\bsflt=(\d+)")
RE_FF_ECHO = re.compile(r"\[FF\]\s*scale=(-?\d+)%")
RE_STOP = re.compile(r">>\s*(?:sprint lost,\s*)?stop")


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def median_or_none(vals):
    vals = [v for v in vals if v is not None]
    if not vals:
        return None
    return float(statistics.median(vals))


def fmt(v, nd=1, width=0):
    if v is None:
        return ("%*s" % (width, "-"))
    return ("%*.*f" % (width, nd, v))


def parse_frame(line):
    """主状态行 -> 速度环字段；不是主状态行返回 None"""
    m1 = RE_SLT.search(line)
    m2 = RE_SLA.search(line)
    m3 = RE_SLP.search(line)
    if not (m1 and m2 and m3):
        return None
    tc = RE_TCST.search(line)
    sf = RE_SFLT.search(line)
    return {
        "tl": int(m1.group(1)), "tr": int(m1.group(2)),
        "al": int(m2.group(1)), "ar": int(m2.group(2)),
        "pl": int(m3.group(1)), "pr": int(m3.group(2)),
        "tcst": int(tc.group(1)) if tc else 0,
        "sflt": int(sf.group(1)) if sf else 0,
    }


class LapAnalyzer(object):
    """吃一趟日志里的主状态帧，算这趟的起步指标和稳态 slp"""

    def __init__(self, target=82, tol=5):
        self.target = target
        self.tol = tol
        self.frames = []      # [(t, frame_dict), ...]

    def add(self, t, frame):
        self.frames.append((t, frame))

    def result(self):
        T = self.target
        tol = self.tol
        frames = self.frames
        out = {
            "frames": len(frames),
            "steady_l": None, "steady_r": None,
            "rise_ms": None, "peak_over": None,
            "first_slp_max": None, "first_slp_min": None,
            "sat_frames": 0, "events": 0,
        }
        if not frames:
            return out

        # ---- 1) 稳态 slp: 两轮 slt=T、sla 跟得上、不在转弯、没堵转 ----
        st_l, st_r = [], []
        for _, f in frames:
            if (f["tl"] == T and f["tr"] == T
                    and abs(f["al"] - T) <= tol and abs(f["ar"] - T) <= tol
                    and 1 <= f["pl"] <= 240 and 1 <= f["pr"] <= 240
                    and f["tcst"] == 0 and f["sflt"] == 0):
                st_l.append(f["pl"])
                st_r.append(f["pr"])
        if len(st_l) >= 3 and len(st_r) >= 3:
            out["steady_l"] = float(statistics.median(st_l))
            out["steady_r"] = float(statistics.median(st_r))

        # ---- 2) 起步事件: 目标从 0(双侧) 变成 ±T(双侧) ----
        starts = []
        prev_zero = True
        for i, (_, f) in enumerate(frames):
            now_zero = (f["tl"] == 0 and f["tr"] == 0)
            if prev_zero and abs(f["tl"]) == T and abs(f["tr"]) == T:
                starts.append(i)
            prev_zero = now_zero
        out["events"] = len(starts)

        if starts:
            i0 = starts[0]
            t0, f0 = frames[i0]
            out["first_slp_max"] = max(f0["pl"], f0["pr"])
            out["first_slp_min"] = min(f0["pl"], f0["pr"])

            # 观察窗: 1.0 秒
            win = [(t, f) for (t, f) in frames[i0:] if t - t0 <= 1.0]

            # 到 90% 目标（双侧都到）耗时
            goal = 0.9 * T
            for (t, f) in win:
                if f["al"] >= goal and f["ar"] >= goal:
                    out["rise_ms"] = (t - t0) * 1000.0
                    break

            # 超调（超过 T 的计数），负值表示没冲过头
            over = max(max(f["al"] - T, f["ar"] - T) for _, f in win)
            out["peak_over"] = float(over)

            # 窗口内顶到 240 的帧数（前 0.5s 内）
            sat = 0
            for (t, f) in win:
                if t - t0 <= 0.5 and (f["pl"] >= 239 or f["pr"] >= 239):
                    sat += 1
            out["sat_frames"] = sat

        return out


# ============================== 串口层 ==============================

class Session(object):
    def __init__(self, port, baud, logf):
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.buf = b""
        self.logf = logf
        self.t0 = time.time()
        time.sleep(0.2)
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass

    def write(self, cmd):
        self.ser.write((cmd + "\r").encode("ascii"))

    def _emit(self, t, line):
        try:
            self.logf.write("[%9.3f] %s\n" % (t - self.t0, line))
            self.logf.flush()
        except Exception:
            pass

    def readline(self, deadline):
        """读到一行 (t, line)；到 deadline 没数据返回 None"""
        while True:
            idx = self.buf.find(b"\n")
            if idx >= 0:
                raw = self.buf[:idx]
                self.buf = self.buf[idx + 1:]
                line = raw.decode("utf-8", "replace").rstrip("\r")
                t = time.time()
                self._emit(t, line)
                return t, line
            if time.time() >= deadline:
                return None
            try:
                data = self.ser.read(512)
            except Exception:
                return None
            if data:
                self.buf += data

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


def send_vf(sess, level, timeout=1.5):
    """发 vf<level>，等回显 [FF] scale=X%，返回实际回显的 scale（失败 None）"""
    sess.write("vf%d" % level)
    deadline = time.time() + timeout
    while time.time() < deadline:
        r = sess.readline(deadline)
        if r is None:
            break
        _, line = r
        m = RE_FF_ECHO.search(line)
        if m:
            return int(m.group(1))
    return None


def wait_start(sess, wait_timeout):
    """等 ">> start"，返回时间戳；超时返回 None"""
    deadline = time.time() + wait_timeout
    while time.time() < deadline:
        r = sess.readline(deadline)
        if r is None:
            break
        t, line = r
        if ">> start" in line:
            return t
    return None


def collect_lap(sess, analyzer, lap_timeout):
    """从 start 之后收集到 ">> stop"（或超时）。返回 (ended, t_end)"""
    deadline = time.time() + lap_timeout
    ended = False
    t_end = None
    while time.time() < deadline:
        r = sess.readline(deadline)
        if r is None:
            break
        t, line = r
        if RE_STOP.search(line):
            t_end = t
            ended = True
            break
        f = parse_frame(line)
        if f is not None:
            analyzer.add(t, f)
    return ended, t_end


# ============================== 汇总 ==============================

def level_summary(laps):
    """同一档多趟 -> 汇总字典"""
    steady_l = median_or_none([x["steady_l"] for x in laps])
    steady_r = median_or_none([x["steady_r"] for x in laps])
    return {
        "n": len(laps),
        "steady_l": steady_l,
        "steady_r": steady_r,
        "steady_max": max(steady_l, steady_r) if (steady_l is not None and steady_r is not None) else None,
        "rise_ms": median_or_none([x["rise_ms"] for x in laps]),
        "peak_over": median_or_none([x["peak_over"] for x in laps]),
        "first_slp_max": median_or_none([x["first_slp_max"] for x in laps]),
        "sat_frames": sum(x["sat_frames"] for x in laps),
        "events": sum(x["events"] for x in laps),
        "laps": laps,
    }


def ideal_scale_from_steady(steady_max, target):
    prog_ff = FF_BIAS_X100 + FF_GAIN_X100 * target
    return int(clamp(round(steady_max * 100.0 / prog_ff), 1, 200))


def print_summary(results, target, out=sys.stdout):
    """results: OrderedDict level -> level_summary"""
    prog_ff = FF_BIAS_X100 + FF_GAIN_X100 * target
    lines = []
    lines.append("=" * 78)
    lines.append("前馈倍率扫描汇总  (目标 slt=%d 计数/10ms, 前馈原值 = %d + %d×%d = %d PWM)"
                 % (target, FF_BIAS_X100, FF_GAIN_X100, target, prog_ff))
    lines.append("-" * 78)
    lines.append("%5s %4s %9s %9s %9s %8s %8s %9s %5s"
                 % ("vf%", "趟数", "稳态slpL", "稳态slpR", "起步首帧", "到90%ms", "超调帧", "顶240帧", "事件"))
    for lv in sorted(results.keys()):
        s = results[lv]
        lines.append("%5d %4d %9s %9s %9s %8s %8s %9d %5d"
                     % (lv, s["n"], fmt(s["steady_l"], 0, 9), fmt(s["steady_r"], 0, 9),
                        fmt(s["first_slp_max"], 0, 9), fmt(s["rise_ms"], 0, 8),
                        fmt(s["peak_over"], 1, 8), s["sat_frames"], s["events"]))
    lines.append("-" * 78)

    # 稳态反推（优先用 vf0 那一档，没有就用全部档位的稳态中位）
    steady_vals = None
    if 0 in results and results[0]["steady_max"] is not None:
        steady_vals = results[0]["steady_max"]
        src = "vf0 档"
    else:
        cand = [results[lv]["steady_max"] for lv in results if results[lv]["steady_max"] is not None]
        if cand:
            steady_vals = float(statistics.median(cand))
            src = "全部档位"
    if steady_vals is None:
        lines.append("没采到稳态 slp（slt=%d 且 sla 跟得上、不在转弯的帧太少）。" % target)
        lines.append("先确认车能直线跑到 %d 计数/10ms 并稳住；桌面架空时负载太小也可能对不上。" % target)
    else:
        ideal = ideal_scale_from_steady(steady_vals, target)
        lines.append("稳态 slp（取大侧, %s）= %.0f  =>  推荐倍率 = round(%.0f × 100 / %d) = %d%%"
                     % (src, steady_vals, steady_vals, prog_ff, ideal))
        if ideal in results:
            s = results[ideal]
            lines.append("推荐档 vf%d 实测: 起步首帧 slp=%.0f, 到90%% 耗时 %s ms, 超调 %s 计数, 顶240 %d 帧"
                         % (ideal, s["first_slp_max"] or -1,
                            ("%.0f" % s["rise_ms"]) if s["rise_ms"] is not None else "-",
                            ("%.1f" % s["peak_over"]) if s["peak_over"] is not None else "-",
                            s["sat_frames"]))
        else:
            lines.append("推荐档 vf%d 还没扫到，可以再来一趟: --levels %d" % (ideal, ideal))
        if steady_vals >= 236:
            lines.append("⚠ 稳态 slp 已顶到 240 附近: 目标 %d 可能本身偏大/已饱和，先看 sla 是否明显低于 slt。" % target)

    # 已扫档里"最快到 90% 且超调最小"的参考
    valid = [(lv, s) for lv, s in results.items() if s["rise_ms"] is not None]
    if valid:
        valid.sort(key=lambda kv: (kv[1]["rise_ms"], kv[1]["peak_over"] if kv[1]["peak_over"] is not None else 999))
        lv0, s0 = valid[0]
        lines.append("已扫档中起步最快: vf%d（到90%% %s ms，超调 %s 计数）"
                     % (lv0, fmt(s0["rise_ms"], 0), fmt(s0["peak_over"], 1)))
    lines.append("=" * 78)
    text = "\n".join(lines)
    print(text, file=out)
    return text, (ideal if steady_vals is not None else None)


# ============================== 自测 ==============================

def _synth_lap(level, target=82, steady_pwm=220):
    """造一趟假日志：起步前几帧按前馈给 pwm，随后收敛；稳态段 12 帧"""
    frames = []
    t = 0.0
    # 0.3s 目标 0
    for _ in range(6):
        frames.append((t, {"tl": 0, "tr": 0, "al": 0, "ar": 0, "pl": 0, "pr": 0, "tcst": 0, "sflt": 0}))
        t += 0.05
    pre = int(clamp((FF_BIAS_X100 + FF_GAIN_X100 * target) * level / 100, 0, 240))
    al = 0
    for k in range(24):
        if k == 0:
            al = 10 + pre // 25
        elif al < target:
            al = min(target, al + max(2, (12 if level >= 45 else 5)))
        frames.append((t, {"tl": target, "tr": target, "al": al, "ar": al,
                           "pl": max(pre if k < 2 else steady_pwm, 0),
                           "pr": max(pre if k < 2 else steady_pwm, 0), "tcst": 0, "sflt": 0}))
        t += 0.05
    for _ in range(14):
        frames.append((t, {"tl": target, "tr": target, "al": target, "ar": target,
                           "pl": steady_pwm, "pr": steady_pwm - 6, "tcst": 0, "sflt": 0}))
        t += 0.05
    a = LapAnalyzer(target)
    for tt, f in frames:
        a.add(tt, f)
    return a.result()


def selftest():
    res = {}
    for lv in (0, 40, 50, 60):
        res[lv] = level_summary([_synth_lap(lv), _synth_lap(lv)])
    print_summary(res, 82)
    return 0


# ============================== 主流程 ==============================

def parse_levels(args):
    if args.levels:
        xs = [int(x) for x in args.levels.split(",") if x.strip() != ""]
        return [int(clamp(x, 0, 200)) for x in xs]
    if args.ramp:
        parts = args.ramp.split(":")
        if len(parts) != 3:
            raise SystemExit("--ramp 格式: 起:止:步长  e.g. 0:70:5")
        a, b, st = [int(x) for x in parts]
        if st <= 0 or b < a:
            raise SystemExit("--ramp 需要 止>=起 且 步长>0")
        return list(range(a, b + 1, st))
    return [0]          # 默认自适应


def main():
    ap = argparse.ArgumentParser(description="前馈倍率逐步累积扫描（串口引导式）")
    ap.add_argument("--port", default="COM8", help="串口号, 默认 COM8")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--levels", default=None, help="手动指定档位, 如 0,45,50,55")
    ap.add_argument("--ramp", default=None, help="逐档递增, 如 0:70:5")
    ap.add_argument("--laps", type=int, default=1, help="每档跑几趟累积, 默认 1")
    ap.add_argument("--auto", action="store_true",
                    help="自适应模式(默认当既没 --levels 也没 --ramp 时启用): vf0 后测 理论±10")
    ap.add_argument("--target", type=int, default=82, help="稳态目标计数/10ms, 默认 82")
    ap.add_argument("--lap-timeout", type=float, default=30.0, help="单趟最长等多少秒, 默认 30")
    ap.add_argument("--wait-start", type=float, default=180.0, help="每趟等你按 PA0 的最长秒数, 默认 180")
    ap.add_argument("--selftest", action="store_true", help="不连车, 自测分析逻辑")
    args = ap.parse_args()

    if args.selftest:
        return selftest()

    auto = (args.levels is None and args.ramp is None)
    queue = parse_levels(args)
    nlaps = max(1, args.laps)

    os.makedirs(OUTDIR, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    base = os.path.join(OUTDIR, "ffsweep_%s" % stamp)
    logf = open(base + ".log", "w", encoding="utf-8")

    try:
        sess = Session(args.port, args.baud, logf)
    except Exception as e:
        print("打不开串口 %s: %s" % (args.port, e))
        print("确认串口号、以及没有被串口助手/日志脚本占着。")
        logf.close()
        return 2

    results = {}       # level -> [lap results]
    aborted = False
    print("ff_sweep 开始: 端口 %s, 每档 %d 趟, 目标 slt=%d" % (args.port, nlaps, args.target))
    print("（发车按 PA0 开始，跑完自动识别 >> stop；Ctrl+C 可提前结束并出汇总）\n")
    try:
        while queue:
            lv = queue.pop(0)
            if lv in results:
                continue
            got = send_vf(sess, lv)
            if got is None:
                print("!! 发 vf%d 没等到回显 [FF] scale=..%%，检查串口/固件（确认烧的是 V1.115）" % lv)
                aborted = True
                break
            print("-" * 60)
            print(">>> 档位 vf%d 已生效（回显 %d%%），共 %d 趟" % (lv, got, nlaps))
            results[lv] = []
            for k in range(nlaps):
                print("    [%d/%d] 把车摆回起点，按 PA0 发车…（等待 >> start）" % (k + 1, nlaps))
                t_start = wait_start(sess, args.wait_start)
                if t_start is None:
                    print("    等不到发车，跳过这一档")
                    break
                ana = LapAnalyzer(args.target)
                ended, t_end = collect_lap(sess, ana, args.lap_timeout)
                res = ana.result()
                results[lv].append(res)
                print("    完成: 帧数=%d 稳态slp=%s/%s 起步首帧slp=%s 到90%%耗时=%sms 超调=%s 顶240=%d帧%s"
                      % (res["frames"], fmt(res["steady_l"], 0), fmt(res["steady_r"], 0),
                         fmt(res["first_slp_max"], 0),
                         fmt(res["rise_ms"], 0), fmt(res["peak_over"], 1),
                         res["sat_frames"], "" if ended else "  (超时/没看到 stop)"))
            if auto and lv == 0 and results.get(0):
                s0 = level_summary(results[0])
                if s0["steady_max"] is not None:
                    ideal = ideal_scale_from_steady(s0["steady_max"], args.target)
                    cand = [int(clamp(ideal - 10, 0, 200)), ideal, int(clamp(ideal + 10, 0, 200))]
                    # 保留顺序去重, 只排还没测过的
                    seen = set()
                    add = []
                    for c in cand:
                        if c not in results and c not in seen:
                            seen.add(c)
                            add.append(c)
                    if add:
                        print("    稳态反推理论倍率 = %d%%，继续测: %s" % (ideal, ",".join(str(x) for x in add)))
                        queue = add + queue
                else:
                    print("    这一档没采到稳态 slp，无法自适应；请继续用 --levels 手动扫")
    except KeyboardInterrupt:
        print("\n用户中断，输出已有汇总…")

    summaries = {}
    for lv in sorted(results.keys()):
        if results[lv]:
            summaries[lv] = level_summary(results[lv])

    ideal = None
    if summaries:
        text, ideal = print_summary(summaries, args.target)
        with open(base + ".txt", "w", encoding="utf-8") as f:
            f.write(text + "\n")
    else:
        print("没有采到任何一趟数据。")

    # 每趟明细 CSV
    csv_path = base + ".csv"
    with open(csv_path, "w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["vf", "lap", "frames", "steady_l", "steady_r", "first_slp_max",
                    "first_slp_min", "rise_ms", "peak_over", "sat_frames", "events"])
        for lv in sorted(summaries.keys()):
            for i, r in enumerate(summaries[lv]["laps"], 1):
                w.writerow([lv, i, r["frames"],
                            "" if r["steady_l"] is None else "%.0f" % r["steady_l"],
                            "" if r["steady_r"] is None else "%.0f" % r["steady_r"],
                            "" if r["first_slp_max"] is None else r["first_slp_max"],
                            "" if r["first_slp_min"] is None else r["first_slp_min"],
                            "" if r["rise_ms"] is None else "%.0f" % r["rise_ms"],
                            "" if r["peak_over"] is None else "%.1f" % r["peak_over"],
                            r["sat_frames"], r["events"]])

    print("\n文件已保存:")
    print("  原始日志 %s" % (base + ".log"))
    print("  每趟明细 %s" % csv_path)
    if summaries:
        print("  汇总结论 %s" % (base + ".txt"))
    if ideal is not None:
        print("\n下一步: 想固化就把 SpeedLoop.c 里 s_ffScale 初值改成 %d，重编译烧录。" % ideal)
    sess.close()
    logf.close()
    return 1 if (aborted or not summaries) else 0


if __name__ == "__main__":
    sys.exit(main())
