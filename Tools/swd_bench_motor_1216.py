"""黄金标准: 固件自己通过台架命令 xb 驱动轮子, SWD 读编码器验证 TB6612。
流程: 清零编码器 -> 发 xb40,40 -> 每 0.3s 读编码器 3s -> 发 x0 停 -> 恢复。
"""
import time
import serial
from pyocd.core.helpers import ConnectHelper

TIM2_CNT = 0x40010024
TIM3_CNT = 0x40010C24
TIM4_CNT = 0x40000824
PORTS = ['COM8']

def delta(a, b):
    d = (b - a) & 0xFFFF
    return d - 0x10000 if d >= 0x8000 else d

# 串口发命令
ser = serial.Serial('COM8', 115200, timeout=0.3)
ser.reset_input_buffer()
time.sleep(0.2)

with ConnectHelper.session_with_chosen_probe(
        target_override='stm32f103c8', connect_mode='attach') as session:
    session.options.set('frequency', 1800000)
    t = session.target
    addrs = (TIM2_CNT, TIM3_CNT, TIM4_CNT)
    # 清零
    for a in addrs:
        t.write32(a, 0)
    c0 = [t.read32(a) & 0xFFFF for a in addrs]
    print('enc start=%r' % c0, flush=True)

    # 发 xb40,40
    ser.write(b'xb40,40\r')
    print('sent xb40,40', flush=True)
    samples = []
    for i in range(10):
        time.sleep(0.3)
        c = [t.read32(a) & 0xFFFF for a in addrs]
        samples.append((round((i+1)*0.3,1), c))
        print('  t=%.1f enc=%r' % ((i+1)*0.3, c), flush=True)

    # 读串口回显
    time.sleep(0.2)
    rx = ser.read(ser.in_waiting or 4096)
    print('serial rx:', rx.decode('utf-8', errors='replace')[:500], flush=True)

    # 停
    ser.write(b'x0\r')
    time.sleep(0.3)
    rx2 = ser.read(ser.in_waiting or 4096)
    print('after x0:', rx2.decode('utf-8', errors='replace')[:300], flush=True)

    c1 = [t.read32(a) & 0xFFFF for a in addrs]
    d = [delta(c0[i], c1[i]) for i in range(3)]
    print('enc delta=%r' % d, flush=True)
    if any(abs(x) > 50 for x in d):
        print('RESULT: 轮子转了 -> TB6612 正常, 问题在自动循迹逻辑/传感器/发车条件', flush=True)
    else:
        print('RESULT: xb 直控轮子也不转 -> TB6612 供电/STBY/接线/电机硬件', flush=True)

ser.close()
