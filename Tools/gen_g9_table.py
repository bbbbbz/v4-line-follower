#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gen_g9_table.py —— 从抽签格号生成 V2.115 格式的九宫格静态二元组表

用途：
    抽签换了格子（如 1-2-9），不想发 kd 动态串，而是把走法固化成静态表，
    直接替换 RoutePlan.c 里 RoutePlan_Route[] 的九宫格 "#if 1 ... #endif" 块。

表格式（V2.115 / V2.1 口径）：
    { 长度mm, 转角x10 },   /* 注释 */
    - 400 = 普通格边（走 40cm, 全程等灯型触发, 到 90° 顶点右转）
    - 800 = 共边合并（相邻两格共享边, 合并成 80cm 一段, 居中 500 保护 + 两端 150 触发）
    - -450 = 出格左 45° 回水平（进格左 45° 在 seg5 的 1500/-450, 不在本段）
    - 转角一律从表取, 九宫格段无里程兜底。

走法准则（2026-12-11 用户核定）：
    1) 每个格子都尽量顺时针绕满 4 个 90° 顶点（段 = {长度mm, 转角x10}）；
    2) 相邻格共边 -> 合并成一段 800（同时承担两格各 1 个顶点）；
    3) 不连续的格（曼哈顿距离>=2）-> 用最短路径连过去：
       横移段(|dx|*400) + 纵移段(|dy|*400) + 对准段(400,-900)，
       转场进入的那个格多绕 1 个顶点（共 5 个）以对齐出口；
    4) 表首入格 {400,-450} 左45上线，表尾出格 {400,-450} 左45回水平；
    5) 入格前的 {1500,-450}(seg5) 与出格后的 {300,900}(seg28) 不在本表内，保持不动。

角度符号：+900=右转90, -900=左转90, -450=左转45；镜像时整体取反。

用法：
    python Tools/gen_g9_table.py 1 2 9
    python Tools/gen_g9_table.py 1 2 9 --mirror          # 镜像(角度取反)
    python Tools/gen_g9_table.py 1 2 9 --out g9_129.txt   # 写文件
    python Tools/gen_g9_table.py --check                 # 自检: 1-2-9 逐行匹配核定表
"""
import sys

CELL_POS = {1: (0, 0), 2: (1, 0), 3: (2, 0),
            4: (0, 1), 5: (1, 1), 6: (2, 1),
            7: (0, 2), 8: (1, 2), 9: (2, 2)}


def manhattan(c1, c2):
    a, b = CELL_POS[c1]
    a2, b2 = CELL_POS[c2]
    return abs(a2 - a) + abs(b2 - b)


# 1-2-9 核定表（用户 2026-12-11 逐行核对；--check 用）
REF_129 = [
    (400, -450), (400, 900), (400, 900), (400, 900),
    (800, 900), (400, 900), (400, 900), (400, 900),
    (400, 900), (800, 900), (400, -900),
    (400, 900), (400, 900), (400, 900), (400, 900), (400, 900),
    (400, -450),
]


def gen_rows(cells, mirror=False):
    """返回 [(len_mm, turn_x10, comment), ...]，turn 已按镜像处理。"""
    s = -1 if mirror else 1
    rows = []

    def put(mm, turn, cmt):
        rows.append((mm, s * turn, cmt))

    # 入格：左45上线
    put(400, -450, '入格 左45上线')

    for i, c in enumerate(cells):
        if i == 0:
            nxt = cells[1] if len(cells) > 1 else None
            shared = (nxt is not None and manhattan(c, nxt) == 1)
            cnt = 3 if shared else 4          # 共边时第4顶点由共边段承担
            for k in range(cnt):
                put(400, 900, '格%d 顶点%d' % (c, k + 1))
            if shared:
                put(800, 900, '共边 %d->%d' % (c, nxt))
            else:
                put(400, 900, '格%d 顶点4' % c)
        else:
            prev = cells[i - 1]
            d = manhattan(prev, c)
            if d == 1:                        # 相邻共边：第1顶点由上一格共边段承担
                for k in range(2, 5):
                    put(400, 900, '格%d 顶点%d' % (c, k))
            else:                             # 不连续：最短路径横移+纵移+对准
                dx = CELL_POS[c][0] - CELL_POS[prev][0]
                dy = CELL_POS[c][1] - CELL_POS[prev][1]
                if dx:
                    put(abs(dx) * 400, 900, '转场横移 %d->%d (%d格)' % (prev, c, abs(dx)))
                if dy:
                    put(abs(dy) * 400, 900, '转场纵移 %d->%d (%d格)' % (prev, c, abs(dy)))
                put(400, -900, '转场对准 入格方向')
                for k in range(1, 6):         # 转场进入的格多绕 1 个顶点
                    put(400, 900, '格%d 顶点%d' % (c, k))

    # 出格：左45回水平
    put(400, -450, '出格 左45回水平')
    return rows


def render(cells, rows):
    tag = ''.join(map(str, cells))
    out = []
    out.append('#if 1   /* %s 静态绕格表, 由 gen_g9_table.py 生成 */' % '-'.join(map(str, cells)))
    for mm, turn, cmt in rows:
        out.append('    { %4d, %5d },   /* %s */' % (mm, turn, cmt))
    out.append('#else')
    out.append('    /* 原穿格 5 段回退 (保持不动) */')
    out.append('    {  424,   450 },\n    {  424,  -900 },\n    {  424,   900 },\n'
               '    {  424,  -900 },\n    {  424,  -450 },')
    out.append('#endif')
    n90 = sum(1 for _, t, _ in rows if abs(t) == 900)
    return '\n'.join(out), n90


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    mirror = '--mirror' in sys.argv
    check = '--check' in sys.argv
    out_path = None
    if '--out' in sys.argv:
        i = sys.argv.index('--out')
        if i + 1 < len(sys.argv):
            out_path = sys.argv[i + 1]

    cells = []
    for a in args:
        try:
            v = int(a)
            if 1 <= v <= 9 and v not in cells:
                cells.append(v)
        except ValueError:
            pass
    if check:
        got = [(m, t) for m, t, _ in gen_rows([1, 2, 9], False)]
        ok = (got == REF_129)
        print('[CHECK] 1-2-9 -> %d 行, 逐行匹配核定表: %s' % (len(got), 'PASS' if ok else 'FAIL'))
        if not ok:
            for i in range(max(len(got), len(REF_129))):
                g = got[i] if i < len(got) else None
                r = REF_129[i] if i < len(REF_129) else None
                if g != r:
                    print('  行%2d got=%s ref=%s' % (i + 1, g, r))
        if not cells:
            return

    if not cells:
        print('用法: python Tools/gen_g9_table.py <格号...> [--mirror] [--out FILE] [--check]')
        print('例:   python Tools/gen_g9_table.py 1 2 9')
        return

    rows = gen_rows(cells, mirror)
    block, n90 = render(cells, rows)
    print('选格 %s  N=%d  90°顶点=%d  总行=%d%s'
          % ('-'.join(map(str, cells)), len(cells), n90, len(rows),
             '  镜像' if mirror else ''))
    print()
    print(block)

    if out_path:
        with open(out_path, 'w', encoding='utf-8') as f:
            f.write(block + '\n')
        print('\n已写入 %s' % out_path)


if __name__ == '__main__':
    main()
