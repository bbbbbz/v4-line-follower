#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""左右轮驱动+编码器交叉验证 (单进程同时占 COM7 与 SWD)。
流程: 依次 vp 单轮驱动 -> 读 TIM2(左)/TIM3(右) 计数差 -> 判定左右对应。
判定: 给左轮 PWM 时 TIM2 应涨、TIM3 不动; 给右轮 PWM 时 TIM3 涨、TIM2 不动。
注意: 需架空车; 若两轮计数都不动=电机/驱动故障; 若给左却右计数涨=接线交叉。
"""
import sys
import time
import serial
from pyocd.core.helpers import ConnectHelper

PORT = "COM7"
BAUD = 115200
T2_CNT = 0x40000024  # 左编码器 TIM2
T3_CNT = 0x40000424  # 右编码器 TIM3
PWM = int(sys.argv[1]) if len(sys.argv) > 1 else 120
DUR = float(sys.argv[2]) if len(sys.argv) > 2 else 1.2

ser = serial.Serial(PORT, BAUD, timeout=0.3)
time.sleep(0.5)
ser.reset_input_buffer()
print("[wheel_check] serial open %s, PWM=%d dur=%.1fs (架空!) " % (PORT, PWM, DUR), flush=True)

session = ConnectHelper.session_with_chosen_probe(
    target_override="stm32f103c8", connect_mode="attach")
target = session.target
print("[wheel_check] SWD attached: %s" % getattr(target, "part_number", "?"), flush=True)


def rd():
    return target.read32(T2_CNT) & 0xFFFF, target.read32(T3_CNT) & 0xFFFF


def diff(now, prev):
    d = (now - prev) & 0xFFFF
    return d - 0x10000 if d > 0x8000 else d


def cmd(s, echo=False):
    ser.reset_input_buffer()
    ser.write((s + "\r").encode("ascii"))
    time.sleep(0.15)
    if echo:
        buf = b""
        t = time.time()
        while time.time() - t < 0.35:
            d = ser.read(4096)
            if d:
                buf += d
        txt = buf.decode("utf-8", errors="replace").replace("\r\n", " | ").strip(" |")
        print("   << %s" % txt[:300], flush=True)
        return txt
    return ""


def halt_read():
    target.halt()
    time.sleep(0.05)
    v = rd()
    return v


def step(name, l, r):
    target.halt()
    a = rd()
    target.resume()
    cmd("vp0,0")
    print(" [%s]" % name, flush=True)
    cmd("vp%d,%d" % (l, r), echo=True)
    time.sleep(DUR)
    b = halt_read()
    target.resume()
    cmd("vp0,0")
    time.sleep(0.3)
    dl, dr = diff(b[0], a[0]), diff(b[1], a[1])
    print("%-12s cmd=(%4d,%4d)  TIM2_LEFT=%+6d  TIM3_RIGHT=%+6d" %
          (name, l, r, dl, dr), flush=True)
    return dl, dr


with session:
    try:
        target.resume()
        cmd("vp0,0")
        time.sleep(0.3)

        print("\n--- 基线(静止) ---", flush=True)
        a = halt_read()
        time.sleep(0.5)
        b = halt_read()
        print("静止 0.5s:      TIM2_LEFT=%+6d  TIM3_RIGHT=%+6d  (应≈0)" %
              (diff(b[0], a[0]), diff(b[1], a[1])), flush=True)
        target.resume()

        print("\n--- 单轮驱动 ---", flush=True)
        step("左轮+", PWM, 0)
        step("右轮+", 0, PWM)
        step("左轮-", -PWM, 0)
        step("右轮-", 0, -PWM)

        print("\n--- 收尾 ---", flush=True)
        target.resume()
        cmd("vp0,0")
        cmd("v0")
        time.sleep(0.2)
        print("[wheel_check] DONE, 电机已停", flush=True)
    finally:
        try:
            target.resume()
            ser.write(b"vp0,0\r")
            time.sleep(0.1)
        except Exception:
            pass
        ser.close()
