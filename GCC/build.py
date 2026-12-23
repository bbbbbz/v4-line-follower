#!/usr/bin/env python3
"""命令行编译脚本 (替代 make, 方便在 Windows 上直接验证编译)。

用法:
    python GCC/build.py            # 编译, 生成 Build/LineFollower.hex / .bin
    python GCC/build.py clean      # 清理 Build 目录
"""
import os
import subprocess
import sys
import glob

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BUILD = os.path.join(ROOT, "Build")
TOOLCHAIN = r"C:\Program Files (x86)\Arm GNU Toolchain arm-none-eabi\14.2 rel1\bin"
CC = os.path.join(TOOLCHAIN, "arm-none-eabi-gcc.exe")
OBJCOPY = os.path.join(TOOLCHAIN, "arm-none-eabi-objcopy.exe")
SIZE = os.path.join(TOOLCHAIN, "arm-none-eabi-size.exe")

TARGET = os.path.join(BUILD, "LineFollower")
LDSCRIPT = os.path.join(ROOT, "GCC", "STM32F103C8Tx_FLASH.ld")

DEFS = ["-DUSE_STDPERIPH_DRIVER", "-DSTM32F10X_MD"]
INCS = ["-I" + os.path.join(ROOT, d) for d in
        ("Start", "System", "User", "Library", "Hardware")]
CPU = ["-mcpu=cortex-m3", "-mthumb"]

CFLAGS = CPU + DEFS + INCS + ["-Og", "-g3", "-Wall", "-Wextra",
                              "-fdata-sections", "-ffunction-sections"]
ASFLAGS = CPU + DEFS + INCS + ["-g3"]
LDFLAGS = CPU + ["-T" + LDSCRIPT, "-Wl,--gc-sections", "-nostartfiles",
                 "--specs=nosys.specs", "--specs=nano.specs"]


def collect():
    c_src = []
    for pat in ("Library/*.c", "System/*.c", "Hardware/*.c",
                "User/main.c", "User/stm32f10x_it.c"):
        c_src += glob.glob(os.path.join(ROOT, pat))
    # 注意: 不编译 Start/core_cm3.c。
    # 该文件是旧版 CMSIS 的手写内联汇编, 与 GCC 14 不兼容;
    # 新版 core_cm3.h 已用 __builtin 提供等价功能, 因此无需再编译它。
    c_src += [os.path.join(ROOT, "Start", "system_stm32f10x.c")]
    asm_src = [os.path.join(ROOT, "Start", "startup_stm32f10x_md_gcc.S")]
    return c_src, asm_src


def run(cmd):
    print("  " + " ".join(cmd))
    subprocess.check_call(cmd)


def obj_path(src):
    rel = os.path.relpath(src, ROOT).replace("..", "_")
    return os.path.join(BUILD, rel + ".o")


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "clean":
        if os.path.isdir(BUILD):
            for f in glob.glob(os.path.join(BUILD, "**", "*"), recursive=True):
                if os.path.isfile(f):
                    os.remove(f)
        print("cleaned")
        return

    os.makedirs(BUILD, exist_ok=True)
    c_src, asm_src = collect()
    objs = []

    print("compiling C sources...")
    for src in c_src:
        obj = obj_path(src)
        os.makedirs(os.path.dirname(obj), exist_ok=True)
        run([CC, "-c"] + CFLAGS + [src, "-o", obj])
        objs.append(obj)

    print("assembling startup...")
    for src in asm_src:
        obj = obj_path(src)
        os.makedirs(os.path.dirname(obj), exist_ok=True)
        run([CC, "-c"] + ASFLAGS + [src, "-o", obj])
        objs.append(obj)

    print("linking...")
    elf = TARGET + ".elf"
    run([CC] + objs + LDFLAGS + ["-Wl,-Map," + TARGET + ".map", "-o", elf])
    run([SIZE, elf])
    run([OBJCOPY, "-O", "ihex", elf, TARGET + ".hex"])
    run([OBJCOPY, "-O", "binary", elf, TARGET + ".bin"])
    print("OK ->", TARGET + ".hex")


if __name__ == "__main__":
    main()
