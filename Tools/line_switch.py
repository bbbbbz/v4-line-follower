#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
黑白线一键切换（改宏 -> Keil 编译 -> PyOCD 烧录）

放在工程根目录，双击 黑白线切换.bat 就是"换个线色并烧进去"。
原理只有一个数字：压线时传感器输出是高还是低。改这一行，上层一行都不用动。

自动识别工程（哪个文件在就用哪个，所以这份脚本两个工程都能直接跑）：

  V6 工程      Hardware/LineSensor.h    #define LINE_ACTIVE_LEVEL
  V6 基础版    Hardware/sensor.h        #define SENSOR_ACTIVE_LEVEL（旧名 Color_Chice）

两种工程里 0/1 的含义恰好一致：
  0 = 白线（蓝底/黑底上的白线，正式赛道）
  1 = 黑线（白纸上的黑线，训练用）

用法：
    python line_switch.py            # 黑白互换（最常用）
    python line_switch.py black      # 切到黑线      -> 1
    python line_switch.py white      # 切到白线      -> 0
    python line_switch.py status     # 只看当前是哪个，不改
    python line_switch.py flash      # 不改代码、不编译，只把现有 hex 烧进去

选项：
    --no-build   只改代码，不编译
    --no-flash   编译但不烧录
    --run        烧完立刻复位运行（不加则烧完停在 halt，车不会窜出去）
    --wait N     等 ST-Link 最多 N 秒，插上就自动开始烧（默认 0 不等待）

输出全部用 ASCII，避免 Windows 控制台编码问题。
"""

import codecs
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
HEX = ROOT / "Objects" / "Project.hex"
PROJ = ROOT / "Project.uvprojx"
BUILD_LOG = ROOT / "_build_linemode.log"  # 临时构建日志, 用完即删
BAK_SUFFIX = ".bak_linemode"

TARGET = "stm32f103c8"
SWD_FREQ = "1000000"

MODE_TEXT = {
    0: "WHITE line (blue / dark track)",
    1: "BLACK line (white paper)",
}
NAME2VAL = {"white": 0, "w": 0, "0": 0, "black": 1, "b": 1, "1": 1}

# (相对路径, 宏名候选) —— 按顺序找，第一个存在且能匹配到数字的文件说了算
CANDIDATES = (
    ("Hardware/LineSensor.h", ("LINE_ACTIVE_LEVEL",)),
    ("Hardware/sensor.h", ("SENSOR_ACTIVE_LEVEL", "Color_Chice")),
)


# ---------------------------------------------------------------- 代码读写
def read_source(path):
    """按实际编码读（UTF-8 / GBK 都试），保留换行原样，避免把 CRLF 搞乱。"""
    raw = path.read_bytes()
    if raw.startswith(codecs.BOM_UTF8):
        return raw.decode("utf-8-sig"), "utf-8-sig"
    try:
        return raw.decode("utf-8"), "utf-8"
    except UnicodeDecodeError:
        return raw.decode("gbk"), "gbk"


def write_source(path, text, enc):
    bak = path.with_name(path.name + BAK_SUFFIX)
    if not bak.exists():
        bak.write_bytes(path.read_bytes())
        print("[backup] %s -> %s" % (path.name, bak.name))
    with open(path, "w", encoding=enc, newline="") as f:
        f.write(text)


def macro_re(macro):
    # 允许 # define、宏名和值之间任意空格/制表符；要求值是纯数字
    return re.compile(r"(^[ \t]*#[ \t]*define[ \t]+" + re.escape(macro) + r"[ \t]+)(\d+)\b",
                      re.MULTILINE)


def locate():
    for rel, macros in CANDIDATES:
        path = ROOT / rel
        if not path.is_file():
            continue
        text, enc = read_source(path)
        for macro in macros:
            if macro_re(macro).search(text):
                return {"rel": rel, "path": path, "macro": macro, "enc": enc}
    raise SystemExit("[ERR] switch macro not found. Expected Hardware/LineSensor.h"
                     " (LINE_ACTIVE_LEVEL) or Hardware/sensor.h (SENSOR_ACTIVE_LEVEL).")


def get_mode(t):
    text, _enc = read_source(t["path"])
    m = macro_re(t["macro"]).search(text)
    if not m:
        raise SystemExit("[ERR] cannot find #define %s in %s" % (t["macro"], t["rel"]))
    return int(m.group(2))


def set_mode(t, value):
    text, enc = read_source(t["path"])
    m = macro_re(t["macro"]).search(text)
    if not m:
        raise SystemExit("[ERR] cannot find #define %s in %s" % (t["macro"], t["rel"]))
    old = int(m.group(2))
    if old == value:
        return old, old
    text = text[: m.start(2)] + str(value) + text[m.end(2):]
    write_source(t["path"], text, enc)
    # 回读确认，防止手写的正则把文件改坏
    now = get_mode(t)
    if now != value:
        raise SystemExit("[ERR] write failed, file says %d but expected %d" % (now, value))
    return old, now


# ---------------------------------------------------------------- 编译
def find_uv4():
    cands = []
    if os.environ.get("KEIL_UV4"):
        cands.append(Path(os.environ["KEIL_UV4"]))
    cands += [
        Path(r"D:\MDK-ARM\UV4\UV4.exe"),
        Path(r"C:\Keil_v5\UV4\UV4.exe"),
        Path(r"C:\Keil\UV4\UV4.exe"),
        Path(r"D:\Keil_v5\UV4\UV4.exe"),
        Path(r"E:\Keil_v5\UV4\UV4.exe"),
        Path(r"C:\Program Files\Keil_v5\UV4\UV4.exe"),
        Path(r"C:\Program Files (x86)\Keil_v5\UV4\UV4.exe"),
    ]
    for c in cands:
        if c.is_file():
            return c
    raise SystemExit("[ERR] UV4.exe not found. Set KEIL_UV4 env var to its full path.")


def build(rebuild=False):
    """返回 True 表示 hex 这次确实被更新了。"""
    if not PROJ.is_file():
        raise SystemExit("[ERR] %s not found, is this the project root?" % PROJ.name)
    uv4 = find_uv4()
    before = HEX.stat().st_mtime if HEX.exists() else 0.0
    flag = "-r" if rebuild else "-b"
    print("[build] %s %s %s" % (uv4.name, flag, PROJ.name))
    if BUILD_LOG.exists():
        BUILD_LOG.unlink()
    # UV4 有 warning 时也返回 1，所以不看退出码，看日志里的 "N Error(s)"
    # -o 只给简单相对名：给绝对路径 Keil 会 exit=15 且不产日志
    subprocess.run(
        [str(uv4), flag, PROJ.name, "-j0", "-o", BUILD_LOG.name],
        cwd=str(ROOT),
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    log = ""
    if BUILD_LOG.exists():
        log = BUILD_LOG.read_bytes().decode("gbk", errors="replace")
        BUILD_LOG.unlink()

    err_line = ""
    size_line = ""
    for line in log.splitlines():
        if "Error(s)" in line:
            err_line = line.strip()
        if "Program Size" in line:
            size_line = line.strip()
    if not err_line:
        for line in log.splitlines()[-25:]:
            print("    " + line)
        raise SystemExit("[ERR] build failed, no result line in Keil log")

    print("[build] %s" % err_line)
    if size_line:
        print("[build] %s" % size_line)
    m = re.search(r"(\d+)\s+Error\(s\)", err_line)
    if not m:
        raise SystemExit("[ERR] cannot parse error count from Keil log")
    if int(m.group(1)) != 0:
        for line in log.splitlines()[-25:]:
            print("    " + line)
        raise SystemExit("[ERR] build has %s error(s), not flashing" % m.group(1))
    if not HEX.exists():
        raise SystemExit("[ERR] hex missing after build")
    return HEX.stat().st_mtime > before


# ---------------------------------------------------------------- 烧录
def pyocd_cmd():
    exe = shutil.which("pyocd")
    if exe:
        return [exe]
    bases = []
    if os.environ.get("APPDATA"):
        bases.append(Path(os.environ["APPDATA"]) / "Python")
    if os.environ.get("LOCALAPPDATA"):
        bases.append(Path(os.environ["LOCALAPPDATA"]) / "Programs" / "Python")
    for base in bases:
        for cand in sorted(base.glob("Python*/Scripts/pyocd.exe")):
            return [str(cand)]
    here = Path(sys.executable).parent
    for cand in (here / "pyocd.exe", here / "Scripts" / "pyocd.exe"):
        if cand.is_file():
            return [str(cand)]
    return [sys.executable, "-m", "pyocd"]


def probe_online(pc):
    try:
        p = subprocess.run(pc + ["list"], capture_output=True, timeout=40)
    except Exception:
        return False
    out = (p.stdout + p.stderr).decode("utf-8", errors="replace").lower()
    return ("st-link" in out) or ("stlink" in out)


def wait_probe(pc, seconds):
    if probe_online(pc):
        return True
    if seconds <= 0:
        return False
    print("[wait ] no probe yet, waiting up to %ds (plug ST-Link in now)..." % seconds)
    t0 = time.time()
    while time.time() - t0 < seconds:
        time.sleep(1)
        if probe_online(pc):
            print("[wait ] probe online after %ds" % int(time.time() - t0))
            return True
    return False


def flash(run_after, wait_s=0):
    if not HEX.exists():
        raise SystemExit("[ERR] %s not found, build first" % HEX.name)
    pc = pyocd_cmd()
    if not wait_probe(pc, wait_s):
        raise SystemExit("[ERR] no ST-Link found. Plug the probe in, or use --wait 60")

    def once(extra):
        cmd = pc + ["flash", "-t", TARGET, "-f", SWD_FREQ] + extra
        if not run_after:
            cmd.append("--no-reset")
        cmd.append(str(HEX))
        p = subprocess.run(cmd, cwd=str(ROOT), capture_output=True, timeout=240)
        out = (p.stdout + p.stderr).decode("utf-8", errors="replace")
        low = out.lower()
        if "not a genuine" in low:
            print("[note ] clone ST-Link said 'Not a genuine ST Device' -- known, ignore it")
        ok = (p.returncode == 0) and ("programmed" in low)
        lines = [l.strip() for l in out.splitlines() if l.strip()]
        if ok:
            hits = [l for l in lines if "programmed" in l.lower()]
            print("[flash] %s" % (hits[-1] if hits else "ok"))
        else:
            for line in lines[-12:]:
                print("  " + line)
        return ok

    print("[flash] pyocd flash -t %s --erase chip %s%s"
          % (TARGET, HEX.name, "" if run_after else "   (no reset, MCU stays halted)"))
    if once(["--erase", "chip"]):
        return
    print("[flash] retry with connect_mode=under-reset ...")
    if not once(["--erase", "chip", "-O", "connect_mode=under-reset"]):
        raise SystemExit("[ERR] flash failed. Check ST-Link wiring / board power,"
                         " or unplug-replug the USB and run again.")


# ---------------------------------------------------------------- main
def main():
    argv = sys.argv[1:]
    wait_s = 0
    if "--wait" in argv:
        i = argv.index("--wait")
        try:
            wait_s = int(argv[i + 1])
            del argv[i:i + 2]
        except (IndexError, ValueError):
            raise SystemExit("[ERR] --wait needs a number of seconds, e.g. --wait 60")

    flags = [a for a in argv if a.startswith("--")]
    args = [a for a in argv if not a.startswith("--")]

    do_build = "--no-build" not in flags
    do_flash = "--no-flash" not in flags
    run_after = "--run" in flags

    t = locate()
    cur = get_mode(t)
    print("[file ] %s   %s = %d" % (t["rel"], t["macro"], cur))
    print("[now  ] %s" % MODE_TEXT[cur])

    sub = args[0].lower() if args else ""

    if sub == "status":
        if HEX.exists():
            print("[hex  ] %s  %s" % (time.strftime("%m-%d %H:%M:%S",
                                                    time.localtime(HEX.stat().st_mtime)),
                                      HEX.name))
        else:
            print("[hex  ] missing -- build first")
        return

    if sub == "flash":
        print("[skip ] code untouched, using existing %s" % HEX.name)
        flash(run_after, wait_s)
        print("[done ]")
        return

    if sub:
        if sub not in NAME2VAL:
            raise SystemExit("[ERR] unknown mode '%s' (use: black | white | status | flash)" % args[0])
        target = NAME2VAL[sub]
    else:
        target = 0 if cur == 1 else 1        # 不带参数 = 互换

    old, new = set_mode(t, target)
    if old == new:
        print("[edit ] already %d, file untouched" % new)
    else:
        print("[edit ] %d -> %d" % (old, new))
    print("[next ] %s" % MODE_TEXT[new])

    if do_build:
        changed = build()
        if old != new and not changed:
            # 头文件改了就一定能编译出新的 hex；没变说明增量编译漏了，强制重编一次
            print("[build] hex not updated by incremental build -> full rebuild")
            changed = build(rebuild=True)
        if not changed:
            print("[build] hex unchanged  %s"
                  % time.strftime("%m-%d %H:%M:%S", time.localtime(HEX.stat().st_mtime)))

    if do_build and do_flash:
        flash(run_after, wait_s)
    print("[done ]")


if __name__ == "__main__":
    try:
        main()
    except FileNotFoundError as exc:
        raise SystemExit("[ERR] file not found: %s" % exc)
