"""SWD 读传感器 OUT(PA5)引脚电平, 验证换脚后信号是否干净。
用法: python Tools/swd_pa5_watch.py [stop_file]
连接后 CPU 保持 halt; GPIO 输入寄存器(IDR)反映引脚实时电平, 不受 halt 影响,
所以压探头/放开时 PA5 会立即翻转, 正好用来确认“压线=0, 全白=1”。

控制台输出: PA5_OUT (1=高/全白, 0=低/压线), 以及 halt 瞬间冻结的 AD 地址。
"""
import sys
import os
import time
from pyocd.core.helpers import ConnectHelper

GPIOA_IDR = 0x40010808
GPIOB_IDR = 0x40010C08
PA5 = 1 << 5
PA4 = 1 << 4           # AD2
PB0 = 1 << 0           # AD0
PB1 = 1 << 1           # AD1

STOP = sys.argv[1] if len(sys.argv) > 1 else None
HARD_MAX = 120.0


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
            idr_a = target.read32(GPIOA_IDR)
            idr_b = target.read32(GPIOB_IDR)
            pa5 = 1 if (idr_a & PA5) else 0
            ad2 = 1 if (idr_a & PA4) else 0
            ad1 = 1 if (idr_b & PB1) else 0
            ad0 = 1 if (idr_b & PB0) else 0
            print("t=%6.2f  PA5_OUT=%d  AD[2:0]=%d%d%d" %
                  (time.time() - t0, pa5, ad2, ad1, ad0), flush=True)
            n += 1
            time.sleep(0.15)
        print("DONE samples=%d" % n, flush=True)


if __name__ == "__main__":
    main()
