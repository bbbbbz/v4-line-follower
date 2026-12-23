"""SWD 连续读 TIM2/TIM3 计数器, 绕开蓝牙串口验证编码器物理通断。
用法: python swd_enc_watch.py <stop_file>
      循环采样直到 stop_file 出现; 也设了 300 秒硬上限防跑飞。
TIM2=左编码器(PA15/PB3), TIM3=右编码器(PB4/PB5)
"""
import sys
import os
import time
from pyocd.core.helpers import ConnectHelper

T2_CNT = 0x40000024  # TIM2 CNT -> 左编码器
T3_CNT = 0x40000424  # TIM3 CNT -> 右编码器
STOP = sys.argv[1] if len(sys.argv) > 1 else None
HARD_MAX = 300.0


def main():
    print("SWD connecting...", flush=True)
    session = ConnectHelper.session_with_chosen_probe(
        target_override="stm32f103c8",
        connect_mode="attach",
    )
    with session:
        target = session.target
        print("connected, target=%s" % getattr(target, "part_number", "?"), flush=True)
        t0 = time.time()
        n = 0
        while True:
            if STOP and os.path.exists(STOP):
                print("STOP-FILE detected", flush=True)
                break
            if time.time() - t0 > HARD_MAX:
                print("HARD-MAX reached", flush=True)
                break
            c2 = target.read32(T2_CNT)
            c3 = target.read32(T3_CNT)
            print("t=%6.2f  TIM2_LEFT=0x%08x  TIM3_RIGHT=0x%08x" % (time.time() - t0, c2, c3), flush=True)
            n += 1
            time.sleep(0.15)
        print("DONE samples=%d" % n, flush=True)


if __name__ == "__main__":
    main()
