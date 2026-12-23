#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
grid9_cells.py —— 九宫格"选格子"辅助工具 (v8p11)

输入抽中的格子号, 直接输出可发给车的 kd 方向串命令。
公布走法后: 跑这个脚本 -> 复制 kd 命令发串口 -> kg 启动。不用改代码/重编译/重烧录。

用法:
    python Tools/grid9_cells.py 1 2 3 6 9
    python Tools/grid9_cells.py 1 2 3 6 9 --dir cw      # 写死全右转(+)
    python Tools/grid9_cells.py 1 2 3 6 9 --dir auto    # 全自适应(a), 默认

原理:
    每个抽中的格子绕满一圈 = 4 个 90° 顶点转弯;
    进九宫格 1 个 45°(3灯触发) + 出九宫格 1 个 45°(2灯触发);
    方向串长度 = 4*N + 2 + extra。

    --dir auto : 每个转弯写 'a', 车看线歪向哪边就往哪边转, 镜像赛道免改方向 (推荐先试)。
    --dir cw   : 写死 '+'(顺时针右转); ccw 写死 '-'。
    --extra M  : 转场额外转弯数(默认0)。选中格子首尾相连成链时为0;
                 若中间有跳格, 每跨一个未选格大约要补 2 个转弯, 实车用 [G9] 日志核对。

注意:
    这是方向串初值。顶点灯型(TG_VERTEX)与实际转向是否可靠, 第一次务必用
    serial_log.py 抓 [G9] 日志核对 wi=(第几个转弯) 与 st= 状态后再定稿。
"""
import sys


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    mode = "auto"
    if "--dir" in sys.argv:
        i = sys.argv.index("--dir")
        if i + 1 < len(sys.argv):
            mode = sys.argv[i + 1]
    extra = 0
    if "--extra" in sys.argv:
        i = sys.argv.index("--extra")
        if i + 1 < len(sys.argv):
            try:
                extra = int(sys.argv[i + 1])
            except ValueError:
                extra = 0

    cells = []
    for a in args:
        try:
            v = int(a)
            if 1 <= v <= 9 and v not in cells:
                cells.append(v)
        except ValueError:
            pass

    if not cells:
        print("用法: python Tools/grid9_cells.py <格子号...> [--dir auto|cw|ccw] [--extra M]")
        print("例:   python Tools/grid9_cells.py 1 2 3 6 9")
        return

    n = len(cells)
    turns = 4 * n + 2 + extra
    if mode in ("cw", "+"):
        ch = "+"
    elif mode in ("ccw", "-"):
        ch = "-"
    else:
        ch = "a"
    way = ch * turns

    print("选中格子: %s  (N=%d)" % ("-".join(map(str, cells)), n))
    print("方向串: %d 个转弯 = 进45(1) + %d格×4 + 出45(1) + 转场补(%d)" % (turns, n, extra))
    print("模式: %s" % ("自适应" if ch == "a" else ("顺时针" if ch == "+" else "逆时针")))
    print("")
    print(">>> 依次发这三条串口命令:")
    print("    ke1")
    print("    kd%s" % way)
    print("    kg")
    print("")
    print("核对: 跑起来后看 [G9] 的 w= / wl= / wi= / st= 行。")


if __name__ == "__main__":
    main()
