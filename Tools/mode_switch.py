#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
mode_switch.py —— 一键切换/查看 上车开关，并可顺带编译、烧录。

★ V7 新增第四个开关 --start（起点选择，默认关闭）：

  --start full      全程，从表 #1 发车            (= 默认，等于 v6.29 行为)
  --start post      表 #27："出环岛第一个弯(#26 特殊岔口)拐完、还没直走" ★
  --start hex1      表 #26：车自己拐出环岛第一个弯
  --start <数字>    任意表行号(1-based)，例如 --start 28

  编译期宏在 Hardware/RouteTable.h：
    RT_START_AT_HEX_EXIT  0/1   主开关，默认 0（关闭）
    RT_START_SEQ          27    主开关=1 时从这一行开始
    RT_START_PRESET_MM    0     起始段"已走里程"补偿（现场调，见 .h 注释）
  路线表 g_route[] 44 行**一行不改**，前半段只是发车时不推进。

  运行时也能切（不用重编译、不用烧录）：串口发 sf / sp / sh / s<下标>，
  发 R 看 [ROUTE] 的 start= 字段。改动只在"下一次按 PB12 发车"生效。

其它三个开关（全工程就这三处，别的都不用动）：

  --line   white|black     白线/黑线   -> Hardware/LineSensor.h  LINE_ACTIVE_LEVEL
  --drive  observe|drive   观察/接管  -> Hardware/RouteTable.h   RT_DRIVE_MODE

用法（在工程根目录下运行）：

  python Tools/mode_switch.py                          # 只看当前状态
  python Tools/mode_switch.py --line white            # 改成白线
  python Tools/mode_switch.py --start post --build --flash   # 切短起点 + 编译 + 烧录
  python Tools/mode_switch.py --start full --build --flash   # 切回全程
  python Tools/mode_switch.py --line white --build    # 改完直接编译
  python Tools/mode_switch.py --line white --build --flash   # 编译+烧录

⚠️ V7 是**独立快照**：编译时跳过组 A 路线表同步，不会把 v6.1 / v6.29
   的表推来推去。想让本版跟上 v6.29 的表，手动复制
   v6p29/Hardware/RouteTable.c 到本版即可（表格式都是 44 行合并表）。

说明：
  * 只改宏后面的数字，不碰任何注释和格式；改完会打印 before -> after。
  * 值没变就不写文件（不会制造假的修改时间）。
  * 白/黑线是全工程唯一一处极性定义（LineSensor.c 只读这个宏），
    上层掩码语义不变，所以 evt=/seg=/ct= 这些字段的判读规则完全一样。
"""

from __future__ import print_function

import argparse
import io
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

ROUTE_SYNC = os.path.join(os.path.dirname(ROOT), "Tools", "route_sync.py")

# V7 是 v6.29 的独立快照, **不参与路线表同步**:
#   编译钩子原本会把组 A 的表在 v6.1 <-> v6.29 之间互推, 但那两版都不该
#   因为"编译了 V7"而被改动; 本版的表也不该被 v6.1 的主表覆盖。
SYNC_VER = None
SYNC_GROUP = None

KEIL = r"D:\MDK-ARM\UV4\UV4.exe"
LOG_DIR = os.path.join(ROOT, "..", "_scratch", "logs", "v6_build_logs")
BUILD_LOG = "mode_switch_build.log"
# 全量重建实测 3~6 秒; 超过这个数一定是 UV4 排队卡死, 不要再傻等
BUILD_TIMEOUT_S = 180

# 名字 -> (文件, 宏名, {取值字符串: 数字})
SWITCHES = [
    ("line",  "Hardware/LineSensor.h", "LINE_ACTIVE_LEVEL",
     {"white": 0, "black": 1}, "白线/黑线"),
    ("drive", "Hardware/RouteTable.h", "RT_DRIVE_MODE",
     {"observe": 0, "drive": 1}, "观察/接管"),
    # V7: 两个实验功能各自的总开关。ALL_OFF=1 时对应整段代码不参与编译。
    ("boost", "Hardware/LineFollower.h", "LF_BOOST_ALL_OFF",
     {"on": 0, "off": 1}, "直道提速"),
    ("wedge", "Hardware/LineFollower.h", "LF_V66_ALL_OFF",
     {"on": 0, "off": 1}, "单灯楔形"),
    # V7.6: 丢线模式。route=丢线后按路线继续走, sweep=旧锯齿找线。
    ("lost",  "Hardware/LineFollower.h", "LF_LOST_MODE",
     {"sweep": 0, "route": 1}, "丢线模式"),
]

PROBE_UID = "54FF70066787524916482167"
HEX = "Objects/Project.hex"


def read_text(path):
    with io.open(path, "r", encoding="utf-8-sig", newline="") as f:
        return f.read()


def write_text(path, text):
    with io.open(path, "w", encoding="utf-8-sig", newline="") as f:
        f.write(text)


def pattern_for(macro):
    # 允许宏名和值之间任意多个空格/制表符
    return re.compile(r"(^[ \t]*#[ \t]*define[ \t]+" + re.escape(macro) + r"[ \t]+)(\d+)\b",
                      re.MULTILINE)


def get_value(fname, macro):
    text = read_text(os.path.join(ROOT, fname))
    m = pattern_for(macro).search(text)
    if not m:
        raise RuntimeError("在 %s 里找不到 #define %s" % (fname, macro))
    return int(m.group(2))


def set_value(fname, macro, value):
    path = os.path.join(ROOT, fname)
    text = read_text(path)
    pat = pattern_for(macro)
    m = pat.search(text)
    if not m:
        raise RuntimeError("在 %s 里找不到 #define %s" % (fname, macro))
    old = int(m.group(2))
    if old == value:
        return old, old
    text = text[:m.start(2)] + str(value) + text[m.end(2):]
    write_text(path, text)
    return old, value


def name_of(mapping, value):
    for k, v in mapping.items():
        if v == value:
            return k
    return "?"


# ---------------- V7 起点开关 ----------------
# 两个宏一起改: 主开关 + 起始表行号(1-based)。
#   27 = 表 #27 = "出环岛第一个弯(#26 特殊岔口)拐完、还没直走"  ★ 本次需求
#   26 = 表 #26 = 车摆在出岛清干扰盲走之后, 自己拐第一个弯
START_FILE = "Hardware/RouteTable.h"
START_ON = "RT_START_AT_HEX_EXIT"
START_SEQ = "RT_START_SEQ"
START_SEQ_POST = 27
START_SEQ_HEX1 = 26


def start_state():
    on = get_value(START_FILE, START_ON)
    seq = get_value(START_FILE, START_SEQ)
    if on == 0:
        return "full"
    if seq == START_SEQ_POST:
        return "post(#27)"
    if seq == START_SEQ_HEX1:
        return "hex1(#26)"
    return "custom(#%d)" % seq


def set_start(name):
    if name == "full":
        on, seq = 0, START_SEQ_POST
    elif name == "post":
        on, seq = 1, START_SEQ_POST
    elif name == "hex1":
        on, seq = 1, START_SEQ_HEX1
    else:
        try:
            seq = int(name)
        except ValueError:
            raise RuntimeError("--start 只接受 full|post|hex1|<表行号>, 收到 %r" % name)
        if not (1 <= seq <= 44):
            raise RuntimeError("表行号须在 1..44, 收到 %d" % seq)
        on = 1
    old_on, new_on = set_value(START_FILE, START_ON, on)
    old_seq, new_seq = set_value(START_FILE, START_SEQ, seq)
    flag = "   <-- 已改" if (old_on, old_seq) != (new_on, new_seq) else ""
    print("  %-8s %s: %d/%d -> %d/%d (%s)%s"
          % ("start", "起点", old_on, old_seq, new_on, new_seq, name, flag))


def show_state():
    print("当前状态：")
    print("  %-8s %-10s %s" % ("开关", "值", "含义"))
    print("  " + "-" * 46)
    for key, fname, macro, mapping, _desc in SWITCHES:
        val = get_value(fname, macro)
        print("  %-8s %-10s %s  (%s)" % (key, val, name_of(mapping, val), macro))
    print("  %-8s %-10s %s  (%s / %s)"
          % ("start", start_state(), "发车起点(默认关闭=全程)", START_ON, START_SEQ))
    print()


def do_route_sync():
    """编译前做**本组**的路线表同步。

    组 A (慢采样, 与 v6.1 一致): v6.1 <-> v6.29
    组 B (快环,  与 v6.3 一致): v6.2 <-> v6.3
    两组互不影响, 基线各存一份 (Tools/.route_sync_base_A/B.json)。

    以"正在编译的这一版"为准推给组内另一个版本 —— 所以组内任一版改了表,
    在它自己编译时就会同步出去。某个版本不想被碰: 在它的 RouteTable.c 里
    加 [AUTO-OFF] 注释。

    ★ V7 例外: SYNC_VER=None, 整段跳过。本版是独立快照, 编译它不该
      改动 v6.1 / v6.29 的表, 本版的表也不该被主表反向覆盖。
    """
    if SYNC_VER is None:
        print("路线表同步: V7 独立快照, 跳过 (不触碰 v6.1 / v6.29 的表)")
        return
    if not os.path.isfile(ROUTE_SYNC):
        print("  (未找到 Tools/route_sync.py，跳过路线表同步)")
        return
    print("路线表同步 (组%s, 源: %s) ..." % (SYNC_GROUP, SYNC_VER))
    subprocess.call([sys.executable, ROUTE_SYNC, "--build-hook",
                     "--group", SYNC_GROUP, "--from", SYNC_VER])


def _kill_tree(pid):
    """连整棵进程树一起杀(/T)。

    只杀 UV4 会把 armclang/armlink 留成"僵尸"(HasExited=True 但句柄不释放),
    这些残留会把**下一次全量重建**卡在 linking/compiling 数十秒甚至不返回。
    """
    try:
        subprocess.call(["taskkill", "/F", "/T", "/PID", str(pid)],
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception:
        pass


def _uv4_running():
    """Keil UV4 是单实例: 已有实例在跑时, 新调用会把任务转交给它然后排队,
    表现出来就是"编译永远不返回"。全量重建实测只要 3~6s, 卡住必有原因。
    """
    try:
        out = subprocess.check_output(
            ["tasklist", "/FI", "IMAGENAME eq UV4.exe", "/NH"],
            stderr=subprocess.PIPE)
        return b"UV4.exe" in out
    except Exception:
        return False


def do_build():
    if not os.path.isdir(LOG_DIR):
        os.makedirs(LOG_DIR)
    do_route_sync()
    uv4_busy = _uv4_running()
    print("编译中 ...")
    # -o 必须给简单相对名：给绝对路径 Keil 会 exit=15 且不产日志
    try:
        # 不传 -sg：2026-11-16 在 V7 实测，带 -sg 会让 UV4 编译完所有 .c
        # 后一直不拉起 armlink（180s 超时），去掉后同一工程 3 秒完成、0/0。
        # 与 17:42 记录的绕法一致：直接 UV4 -r -j0 -o <日志>。
        proc = subprocess.Popen([KEIL, "-r", "Project.uvprojx", "-j0",
                                 "-o", BUILD_LOG], cwd=ROOT)
        proc.wait(timeout=BUILD_TIMEOUT_S)
    except subprocess.TimeoutExpired:
        # 关键: 必须**连子进程一起杀**(taskkill /T)。只杀 UV4 会让
        # armclang/armlink 变成僵尸, 残留句柄把下一次全量重建卡死
        # (2026-11-15 实测: 一晚上攒了 8 个僵尸 armclang)。
        _kill_tree(proc.pid)
        print("  !! 编译 %.0f 秒未返回, 已清理 UV4 及其子进程 —— 本次不烧录"
              % BUILD_TIMEOUT_S)
        if uv4_busy:
            print("     编译前就有 UV4.exe 在运行 (Keil 单实例会排队), 结束它再重跑")
        else:
            print("     首次在新目录编译时可能被杀毒软件扫描拖慢, 直接重跑一次通常就正常")
        return False
    log_path = os.path.join(ROOT, BUILD_LOG)
    size = None
    err = None
    if os.path.isfile(log_path):
        try:
            txt = read_text(log_path)
        except Exception:
            txt = ""
        m = re.search(r"Program Size:(.*)", txt)
        if m:
            size = m.group(1).strip()
        m = re.search(r"(\d+)\s+Error\(s\),\s+(\d+)\s+Warning\(s\)", txt)
        if m:
            err = (int(m.group(1)), int(m.group(2)))
        try:
            os.replace(log_path, os.path.join(LOG_DIR, "mode_switch_%s.log"
                                              % re.sub(r"\W", "_", str(size))[:40]))
        except Exception:
            pass
    if size:
        print("  编译结果: " + size)
    if err:
        print("  错误 %d / 警告 %d" % err)
        if err[0] != 0:
            print("  !! 有错误，不烧录")
            return False
    else:
        print("  !! 没解析到编译结果，请手动检查")
    return True


def do_flash():
    pyocd = os.path.join(os.environ.get("APPDATA", ""),
                         "Python", "Python313", "Scripts", "pyocd.exe")
    if not os.path.isfile(pyocd):
        print("  找不到 pyocd: " + pyocd)
        return False
    cmd = [pyocd, "flash", "-t", "stm32f103c8",
           "--uid", PROBE_UID,
           "-O", "connect_mode=under-reset",
           "--erase", "chip", HEX]
    print("烧录中 ...")
    p = subprocess.Popen(cmd, cwd=ROOT, stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT)
    out = []
    for raw in iter(p.stdout.readline, b""):
        line = raw.decode("utf-8", "replace").rstrip()
        out.append(line)
        if "programmed" in line or "No available debug probe" in line \
                or "Error" in line or "error" in line:
            print("  " + line)
    p.wait()
    ok = any("programmed" in l for l in out)
    if not ok:
        print("  !! 没看到 programmed，可能探针掉线，请重插 ST-Link USB 后再跑一次")
    return ok


def main():
    ap = argparse.ArgumentParser(add_help=True,
                                 description="切换白/黑线、观察/接管、发车起点、提速/楔形")
    ap.add_argument("--line", choices=["white", "black"], help="white=白线 black=黑线")
    ap.add_argument("--drive", choices=["observe", "drive"], help="observe=观察模式 drive=接管")
    ap.add_argument("--boost", choices=["on", "off"], help="直道提速开关 (默认 on)")
    ap.add_argument("--wedge", choices=["on", "off"], help="单灯楔形纠偏开关 (默认 on)")
    ap.add_argument("--lost", choices=["sweep", "route"], help="丢线模式: route=按路线继续走(默认) sweep=旧锯齿找线")
    ap.add_argument("--start", metavar="full|post|hex1|N",
                    help="发车起点: full=全程(默认关闭) post=#27(拐完出环岛第一弯) "
                         "hex1=#26(自己拐第一弯) N=任意表行号")
    ap.add_argument("--build", action="store_true", help="改完编译")
    ap.add_argument("--flash", action="store_true", help="编译后烧录（隐含 --build）")
    args = ap.parse_args()

    wanted = {}
    if args.line:
        wanted["line"] = args.line
    if args.drive:
        wanted["drive"] = args.drive
    if args.boost:
        wanted["boost"] = args.boost
    if args.wedge:
        wanted["wedge"] = args.wedge
    if args.lost:
        wanted["lost"] = args.lost

    if wanted or args.start:
        print("修改：")
        for key, fname, macro, mapping, desc in SWITCHES:
            if key not in wanted:
                continue
            want_name = wanted[key]
            old, new = set_value(fname, macro, mapping[want_name])
            flag = "" if old == new else "   <-- 已改"
            print("  %-8s %s: %d -> %d (%s)%s"
                  % (key, desc, old, new, want_name, flag))
        if args.start:
            set_start(args.start)
        print()

    show_state()

    if args.flash:
        args.build = True
    if args.build:
        if do_build() and args.flash:
            do_flash()


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print("出错: %s" % exc)
        sys.exit(2)
