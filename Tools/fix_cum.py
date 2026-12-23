#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
重算 v6.3 路线表注释里的「累计 N」/「(含盲走 N)」—— 只改注释, 不动任何数字字段。

为什么需要它 (2026-11-18):
    v6.3 与 v6.2 的路线表同步已经用 [AUTO-OFF] 断开, g_route[] 现在允许直接手改。
    但手改某一行 leadMm 之后, 这一行以及后面所有行的「累计」注释都会失真 ——
    调试时看串口 dist= 对照注释会直接对错段号, 所以每次改完表跑一下这个脚本。

口径 (与 route_sync.py 的 emit_merged 完全一致):
    累计 = Σ leadMm ; 遇到 ACT_MOVE 行再加 exitWindow 里的距离(环岛盲走),
    宏名(RT_HEX_EDGE_MM 等)从本版 RouteTable.h 读, 读不到用工具内置默认值。

用法:
    python Tools/fix_cum.py            # 只报告
    python Tools/fix_cum.py --write    # 写回 Hardware/RouteTable.c
"""
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, os.path.join(REPO, "Tools"))

import route_sync as rs  # noqa: E402  复用同一个解析/宏读取实现, 避免两份口径

SRC = os.path.join(ROOT, "Hardware", "RouteTable.c")
VER = "v63"


def main():
    write = "--write" in sys.argv
    macros = rs.read_hex_macros(VER)
    text = rs.read_text(SRC)
    lines = text.split("\n")

    total = 0
    rows = 0
    fixed = 0
    for i, line in enumerate(lines):
        d = rs.parse_row(line, 13)
        if d is None:
            continue
        rows += 1
        blind = rs.eval_mm(d["win"], macros) if d["action"] == "ACT_MOVE" else 0
        total += d["lead"] + blind

        want = "累计 %d" % total
        if blind:
            want += " (含盲走 %d)" % blind
        new_note, n = re.subn(r"累计 \d+(?: \(含盲走 \d+\))?", want, d["note"], count=1)
        if n == 0:                      # 注释里没有累计字段 -> 补在开头
            new_note = want + " | " + d["note"]
        if new_note != d["note"]:
            fixed += 1
            if write:
                lines[i] = line.replace(d["note"], new_note, 1)

    print("%d 行, %d 行注释需修正, 累计总里程 %d mm" % (rows, fixed, total))
    if write and fixed:
        rs.write_text(SRC, "\n".join(lines))
        print("已写回 %s" % SRC)
    elif fixed:
        print("(未写回, 加 --write 生效)")


if __name__ == "__main__":
    main()
