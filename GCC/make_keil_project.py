#!/usr/bin/env python3
"""从基工程派生 Keil 工程文件 (Project.uvprojx)。

保留基工程的器件/调试/下载等全部设置, 只把文件分组替换成本工程的源文件,
并补上 STM32F10X_MD 宏定义。
"""
import io
import os
import re

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BASE = os.path.join(ROOT, "..", "..", "work", "base_repo", "智能小车", "Project.uvprojx")
OUT = os.path.join(ROOT, "Project.uvprojx")

GROUPS = [
    ("Start", [
        r".\Start\startup_stm32f10x_md.s",
        r".\Start\stm32f10x.h",
        r".\Start\system_stm32f10x.c",
        r".\Start\system_stm32f10x.h",
        r".\Start\core_cm3.c",
        r".\Start\core_cm3.h",
    ]),
    ("Library", [
        r".\Library\misc.c", r".\Library\stm32f10x_gpio.c", r".\Library\stm32f10x_rcc.c",
        r".\Library\stm32f10x_tim.c", r".\Library\stm32f10x_usart.c", r".\Library\stm32f10x_exti.c",
        r".\Library\stm32f10x_adc.c", r".\Library\stm32f10x_dma.c", r".\Library\stm32f10x_flash.c",
        r".\Library\stm32f10x_i2c.c", r".\Library\stm32f10x_spi.c", r".\Library\stm32f10x_pwr.c",
        r".\Library\stm32f10x_bkp.c", r".\Library\stm32f10x_rtc.c", r".\Library\stm32f10x_iwdg.c",
        r".\Library\stm32f10x_wwdg.c", r".\Library\stm32f10x_can.c", r".\Library\stm32f10x_dac.c",
        r".\Library\stm32f10x_crc.c", r".\Library\stm32f10x_dbgmcu.c", r".\Library\stm32f10x_fsmc.c",
        r".\Library\stm32f10x_sdio.c",
    ]),
    ("System", [
        r".\System\Delay.c",
        r".\System\Delay.h",
    ]),
    ("Hardware", [
        r".\Hardware\Motor.c", r".\Hardware\Motor.h",
        r".\Hardware\LineSensor.c", r".\Hardware\LineSensor.h",
        r".\Hardware\LineFollower.c", r".\Hardware\LineFollower.h",
        r".\Hardware\Serial.c", r".\Hardware\Serial.h",
        r".\Hardware\Board.c", r".\Hardware\Board.h",
    ]),
    ("User", [
        r".\User\main.c",
        r".\User\stm32f10x_conf.h",
        r".\User\stm32f10x_it.c",
        r".\User\stm32f10x_it.h",
    ]),
]


def file_entry(path):
    name = os.path.basename(path)
    if path.endswith(".s"):
        ftype = "2"       # 汇编源文件
    elif path.endswith(".h"):
        ftype = "5"       # 头文件
    else:
        ftype = "1"       # C 源文件
    return (
        "        <File>\n"
        f"          <FileName>{name}</FileName>\n"
        f"          <FileType>{ftype}</FileType>\n"
        f"          <FilePath>{path}</FilePath>\n"
        "        </File>\n"
    )


def build_groups():
    out = []
    for name, files in GROUPS:
        out.append("      <Group>\n")
        out.append(f"        <GroupName>{name}</GroupName>\n")
        for f in files:
            out.append(file_entry(f))
        out.append("      </Group>\n")
    return "".join(out)


def main():
    with io.open(BASE, "r", encoding="utf-8", errors="replace") as fh:
        text = fh.read()

    start = text.index("<Groups>") + len("<Groups>")
    end = text.index("</Groups>")
    new_text = text[:start] + "\n" + build_groups() + "    " + text[end:]

    # 补上中容量宏定义
    new_text = new_text.replace(
        "<Define>USE_STDPERIPH_DRIVER</Define>",
        "<Define>USE_STDPERIPH_DRIVER,STM32F10X_MD</Define>", 1)

    with io.open(OUT, "w", encoding="utf-8") as fh:
        fh.write(new_text)
    print("written:", OUT)


if __name__ == "__main__":
    main()
