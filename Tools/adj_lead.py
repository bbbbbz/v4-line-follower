#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
按行号加减 v6.3 路线表的 leadMm，并顺手重算「累计」注释。

为什么有它 (2026-11-18):
    调车阶段用户会连续报"第 N 段加 X 厘米"，每次手改 grep+Edit 容易点错行。
    这个脚本按行号定位（就是串口里的 seg= 口径），只改 leadMm 那一列，
    改完自动调 fix_cum 重算累计注释，不会碰到动作/角度/窗口。

用法:
    python Tools/adj_lead.py 3:+20 4:-50      # 第 3 行 +20mm、第 4 行 -50mm
    python Tools/adj_lead.py 4:1750           # 不带符号 = 直接设为 1750
    python Tools/adj_lead.py 3:+20 --dry      # 只看结果不写文件

单位一律 mm（用户说"加 3"= 30mm 时自己换算好再传）。
"""
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, os.path.join(REPO, "Tools"))

import route_sync as rs  # noqa: E402

SRC = os.path.join(ROOT, "Hardware", "RouteTable.c")

#   "    {  3, 0, 0, ACT_TURN_LEFT     ,                1455,"
ROW_RE = re.compile(r"^(\s*\{\s*(\d+),\s*\d+,\s*\d+,\s*\S+\s*,\s*)(\d+)(,)")


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    dry = "--dry" in sys.argv
    if not args:
        print(__doc__)
        return 1

    req = {}
    for a in args:
        m = re.match(r"^(\d+):([+-]?\d+)$", a)
        if not m:
            print("参数看不懂: %s (要 行号:±毫米)" % a)
            return 1
        req[int(m.group(1))] = int(m.group(2))

    text = rs.read_text(SRC)
    lines = text.split("\n")
    hit = 0
    for i, line in enumerate(lines):
        m = ROW_RE.match(line)
        if not m:
            continue
        seq = int(m.group(2))
        if seq not in req:
            continue
        old = int(m.group(3))
        d = req[seq]
        new = old + d if a_is_delta(args, seq) else d
        if new <= 0:
            print("!! 第 %d 行算出来 %d, 拒绝写负数/零" % (seq, new))
            return 1
        lines[i] = ROW_RE.sub(lambda mm: mm.group(1) + str(new) + mm.group(4), line, count=1)
        print("  #%d  %d -> %d  (%+d)" % (seq, old, new, new - old))
        hit += 1

    miss = sorted(set(req) - {int(ROW_RE.match(l).group(2)) for l in lines if ROW_RE.match(l)})
    if miss:
        print("!! 找不到行号: %s" % miss)
        return 1
    if hit == 0:
        print("没有匹配到任何行")
        return 1

    if dry:
        print("(--dry, 未写回)")
        return 0
    rs.write_text(SRC, "\n".join(lines))
    # 重算累计注释
    import subprocess
    subprocess.call([sys.executable, os.path.join(HERE, "fix_cum.py"), "--write"])
    return 0


def a_is_delta(args, seq):
    """参数写成 +/-x 就是增量, 写成纯数字就是绝对值。"""
    for a in args:
        m = re.match(r"^(\d+):([+-]?\d+)$", a)
        if m and int(m.group(1)) == seq:
            return m.group(2)[0] in "+-"
    return False


if __name__ == "__main__":
    sys.exit(main())
