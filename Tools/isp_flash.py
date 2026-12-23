#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
isp_flash.py —— 用 CH340G(USB转串口) 给 STM32F103 串口 ISP 烧录的封装脚本。
替代坏掉的 ST-Link。底层调用 stm32loader (pip install stm32loader)。

用法:
    python Tools/isp_flash.py                    # 自动找 CH340 口, 烧 Objects/Project.hex
    python Tools/isp_flash.py -p COM3            # 指定串口
    python Tools/isp_flash.py -f Objects/xxx.hex # 指定 hex
    python Tools/isp_flash.py --yes              # 跳过交互确认(自动下载电路板子)

烧录前硬件操作(手动 BOOT0 板子):
    1. BOOT0 跳线拨到 1 (3.3V), BOOT1 保持 0
    2. 按一下复位键(或重新上电) -> 芯片进串口 bootloader
    3. 运行本脚本
    4. 烧完把 BOOT0 拨回 0, 再复位 -> 程序开始跑

接线(CH340G -> 板子):
    TX -> PA10 (USART1_RX)
    RX -> PA9  (USART1_TX)
    GND -> GND (必须共地)
    3.3V 一般不接(板子自己供电), 除非板子没电
"""
import argparse
import os
import subprocess
import sys

try:
    import serial.tools.list_ports
except ImportError:
    print("[错误] 缺少 pyserial, 请运行: python -m pip install pyserial")
    sys.exit(1)

HERE = os.path.dirname(os.path.abspath(__file__))
PROJ = os.path.dirname(HERE)
DEFAULT_HEX = os.path.join(PROJ, "Objects", "Project.hex")


def find_ch340_ports():
    found = []
    for p in serial.tools.list_ports.comports():
        blob = ((p.description or "") + " " + (p.hwid or "")).upper()
        if "CH340" in blob or "1A86" in blob or "7523" in blob:
            found.append((p.device, p.description))
    return found


def main():
    ap = argparse.ArgumentParser(description="STM32F103 串口 ISP 烧录 (stm32loader 封装)")
    ap.add_argument("-p", "--port", help="串口号, 如 COM3; 不填则自动找 CH340")
    ap.add_argument("-f", "--file", default=DEFAULT_HEX, help="hex 文件路径")
    ap.add_argument("-b", "--baud", type=int, default=115200, help="波特率, 默认 115200")
    ap.add_argument("-g", "--go", default="0x08000000", help="烧完跳转地址")
    ap.add_argument("--yes", action="store_true", help="跳过交互确认")
    ap.add_argument("--read-back", help="读回 flash 存成指定 bin 文件(校验用)")
    args = ap.parse_args()

    # 1. 确定串口
    port = args.port
    if not port:
        candidates = find_ch340_ports()
        if len(candidates) == 1:
            port = candidates[0][0]
            print("[信息] 自动找到 CH340 串口: %s (%s)" % (port, candidates[0][1]))
        elif len(candidates) == 0:
            print("[错误] 没找到 CH340 串口。确认 USB-TTL 插好、驱动装了。")
            print("        当前可见串口:")
            for p in serial.tools.list_ports.comports():
                print("          %s - %s" % (p.device, p.description))
            sys.exit(1)
        else:
            print("[错误] 找到多个 CH340, 请用 -p 指定:")
            for d, desc in candidates:
                print("          %s - %s" % (d, desc))
            sys.exit(1)

    # 2. 确认固件文件, 并把 hex 转成 bin
    #    stm32loader 自带的 hex 读取器只认"从地址0连续"的 hex,
    #    Keil 生成的 hex 从 0x08000000 起且有地址空洞, 会断言失败。
    #    所以用 intelhex 转成 bin (空洞补 0xFF), 再按 0x08000000 起始烧。
    src = os.path.abspath(args.file)
    if not os.path.isfile(src):
        print("[错误] 固件文件不存在: %s" % src)
        sys.exit(1)

    if src.lower().endswith(".hex"):
        try:
            from intelhex import IntelHex
        except ImportError:
            print("[错误] 缺少 intelhex, 请运行: python -m pip install intelhex")
            sys.exit(1)
        ih = IntelHex(src)
        lo = ih.minaddr()
        hi = ih.maxaddr()
        binpath = os.path.splitext(src)[0] + ".isp.bin"
        ih.padding = 0xFF
        ih.tobinfile(binpath, start=lo, size=hi - lo + 1, pad=0xFF)
        print("[信息] hex -> bin: 0x%08X..0x%08X, %d 字节" % (lo, hi, hi - lo + 1))
        print("[信息] 临时 bin: %s" % binpath)
        flash_file = binpath
        flash_addr = "0x%08X" % lo
    else:
        flash_file = src
        flash_addr = "0x08000000"

    print("[信息] 固件: %s" % src)
    print("[信息] 串口: %s  波特率: %d  起始地址: %s" % (port, args.baud, flash_addr))

    # 3. 读回模式
    if args.read_back:
        cmd = [sys.executable, "-m", "stm32loader",
               "-p", port, "-b", str(args.baud),
               "-f", "F1", "-r", "-l", "65536", args.read_back]
        print("[执行] " + " ".join(cmd))
        subprocess.run(cmd)
        return

    # 4. BOOT0 提示
    if not args.yes:
        print("")
        print("=" * 56)
        print(" 烧录前请确认:")
        print("   1) BOOT0 跳线 = 1 (3.3V), BOOT1 = 0")
        print("   2) 已按复位 / 重新上电, 芯片进入串口 bootloader")
        print("=" * 56)
        try:
            input(" 准备好后按回车开始烧录 (Ctrl+C 取消)... ")
        except KeyboardInterrupt:
            print("\n[取消]")
            sys.exit(0)

    # 5. 烧录: 全片擦除 -> 写 -> 校验 -> 跳转运行
    cmd = [sys.executable, "-m", "stm32loader",
           "-p", port, "-b", str(args.baud),
           "-f", "F1",
           "-e", "-w", "-v",
           "-a", flash_addr,
           "-g", args.go,
           flash_file]
    print("[执行] " + " ".join(cmd))
    print("")
    rc = subprocess.run(cmd).returncode
    if rc == 0:
        print("")
        print("[完成] 烧录+校验成功。现在把 BOOT0 拨回 0, 复位, 程序开始跑。")
    else:
        print("")
        print("[失败] stm32loader 返回 %d。检查: 接线/BOOT0/共地/串口号。" % rc)
    sys.exit(rc)


if __name__ == "__main__":
    main()
