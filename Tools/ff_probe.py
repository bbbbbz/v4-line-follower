#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
ff_probe.py — 从跑车日志里量"稳态占空比"，用于反推前馈倍率。

用法:
    python Tools/ff_probe.py Docs/run_xxx.log            # 默认目标 82 计数/10ms
    python Tools/ff_probe.py Docs/run_xxx.log --target 82 --tol 5

它只读日志，不发串口。
挑出同时满足下面条件的帧（= 直道稳态巡航）：
  - slt=左,右 两轮都等于 target（默认 82）
  - sla=左,右 与 target 相差不超过 --tol（默认 5）
  - slp=左,右 在 1..240 之间（排除转弯挂起时的 0）
  - tcst=0（TurnCtl 空闲，不在转弯里）
  - sflt=0
然后给出左右轮 slp 的中位数、25/75 分位、样本数，
并输出建议倍率 = round(max(左中位, 右中位) * 100 / 450)。
450 = SL_FF_BIAS_X100 + SL_FF_GAIN_X100 * 82 = 40 + 5*82。
"""
import argparse
import re
import statistics
import sys

RE_SEG = re.compile(r"\bseg=(-?\d+)")
RE_SLT = re.compile(r"\bslt=\s*(-?\d+),\s*(-?\d+)")
RE_SLA = re.compile(r"\bsla=\s*(-?\d+),\s*(-?\d+)")
RE_SLP = re.compile(r"\bslp=\s*(-?\d+),\s*(-?\d+)")
RE_TCST = re.compile(r"\btcst=(-?\d+)")
RE_SFLT = re.compile(r"\bsflt=(\d+)")
RE_TS = re.compile(r"^\[\s*([0-9.]+)\]\s*")


def pct(vals, q):
    if not vals:
        return 0
    s = sorted(vals)
    idx = int(round((len(s) - 1) * q))
    return s[idx]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log", help="serial_log.py 录的日志文件")
    ap.add_argument("--target", type=int, default=82, help="目标计数/10ms, 默认 82")
    ap.add_argument("--tol", type=int, default=5, help="|sla-target| 容差, 默认 5")
    ap.add_argument("--min-streak", type=int, default=4,
                    help="连续满足条件的最少帧数(日志约 50ms 一行), 默认 4 帧≈200ms")
    args = ap.parse_args()

    prog_ff = 40 + 5 * args.target   # 当前宏下该目标的前馈原值 (PWM, 未限幅)

    left, right, expect = [], [], []
    streaks = []          # [(起始时间, 帧数, 左中位, 右中位)]
    cur = None            # 连续满足条件的帧缓存

    with open(args.log, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            if "slt=" not in line:
                continue
            m_t = RE_SLT.search(line)
            m_a = RE_SLA.search(line)
            m_p = RE_SLP.search(line)
            if not (m_t and m_a and m_p):
                continue
            tl, tr = int(m_t.group(1)), int(m_t.group(2))
            al, ar = int(m_a.group(1)), int(m_a.group(2))
            pl, pr = int(m_p.group(1)), int(m_p.group(2))
            m_tc = RE_TCST.search(line)
            m_sf = RE_SFLT.search(line)
            ok = (tl == args.target and tr == args.target
                  and abs(al - args.target) <= args.tol
                  and abs(ar - args.target) <= args.tol
                  and 1 <= pl <= 240 and 1 <= pr <= 240
                  and (m_tc is None or int(m_tc.group(1)) == 0)
                  and (m_sf is None or int(m_sf.group(1)) == 0))
            if ok:
                ts_m = RE_TS.match(line)
                ts = float(ts_m.group(1)) if ts_m else 0.0
                if cur is None:
                    cur = {"t0": ts, "l": [], "r": []}
                cur["l"].append(pl)
                cur["r"].append(pr)
            else:
                if cur is not None:
                    streaks.append(cur)
                    cur = None
    if cur is not None:
        streaks.append(cur)

    # 只保留够长的连续段 (日志约每 50ms 一行 => 4 帧约 200ms), 太短的多半是过渡帧
    good = [s for s in streaks if len(s["l"]) >= args.min_streak]

    print("目标 slt=%d, 容差 ±%d, 前馈原值 = 40 + 5*%d = %d PWM"
          % (args.target, args.tol, args.target, prog_ff))
    print("找到连续稳态段: %d 段 (总候选 %d 段)" % (len(good), len(streaks)))
    if not good:
        print("\n没有够长的稳态段。检查:")
        print("  - 是不是真的跑到 slt=%d 且 sla 跟得上?" % args.target)
        print("  - 容差可放宽: --tol 5")
        print("  - 起步加速段不算稳态, 正常")
        return 0

    for s in good:
        left.extend(s["l"])
        right.extend(s["r"])
        expect.append((s["t0"], len(s["l"]),
                       statistics.median(s["l"]), statistics.median(s["r"])))

    print("\n各连续稳态段 (时间s | 帧数 | 左slp中位 | 右slp中位):")
    for t0, n, ml, mr in expect[:12]:
        print("  %8.3f  %5d帧   %6.1f   %6.1f" % (t0, n, ml, mr))
    if len(expect) > 12:
        print("  ... 共 %d 段" % len(expect))

    ml = statistics.median(left)
    mr = statistics.median(right)
    print("\n全部稳态样帧合计: 左 %d 帧, 右 %d 帧" % (len(left), len(right)))
    print("左 slp: 中位 %.1f  (25%%=%.0f, 75%%=%.0f, 最小 %d, 最大 %d)"
          % (ml, pct(left, 0.25), pct(left, 0.75), min(left), max(left)))
    print("右 slp: 中位 %.1f  (25%%=%.0f, 75%%=%.0f, 最小 %d, 最大 %d)"
          % (mr, pct(right, 0.25), pct(right, 0.75), min(right), max(right)))

    hi = max(ml, mr)
    scale = int(round(hi * 100.0 / prog_ff))
    if scale < 1:
        scale = 1
    if scale > 200:
        scale = 200
    print("\n取较大一侧 slp = %.0f  =>  建议倍率 = round(%.0f*100/%d) = %d"
          % (hi, hi, prog_ff, scale))
    if hi >= 236:
        print("⚠ 稳态 slp 已经顶到 240 附近: 可能 %d 这个目标本身偏大/已饱和,"
              % args.target)
        print("  先看 sla 是否明显低于 slt。若是, 前馈救不了, 先把满速刻度/齿比问题解决。")
    print("下一步: 先把车停稳, 发 vf%d, 回显 [FF] scale=%d%% 后再跑一趟验证。" % (scale, scale))
    return 0


if __name__ == "__main__":
    sys.exit(main())
