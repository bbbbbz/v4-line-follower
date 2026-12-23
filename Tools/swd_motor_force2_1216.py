"""SWD 强制电机测试 v2: 先 halt CPU, 再写方向脚+CCR, 避免固件主循环把 CCR 写回 0。
带 finally: 恢复 CCR=0/方向脚低, 并 resume CPU。
"""
import time
from pyocd.core.helpers import ConnectHelper

GPIOB_ODR = 0x40010C0C
TIM1_CCR1 = 0x40012C34
TIM1_CCR4 = 0x40012C40
TIM2_CNT  = 0x40010024
TIM3_CNT  = 0x40010C24
TIM4_CNT  = 0x40000824
PB12, PB13, PB14, PB15 = (1 << 12), (1 << 13), (1 << 14), (1 << 15)
FWD = (PB12 | PB15) & ~(PB13 | PB14)
DUTY = 100

def delta(a, b):
    d = (b - a) & 0xFFFF
    return d - 0x10000 if d >= 0x8000 else d

with ConnectHelper.session_with_chosen_probe(
        target_override='stm32f103c8', connect_mode='attach') as session:
    session.options.set('frequency', 1800000)
    t = session.target
    print('halting CPU...', flush=True)
    t.halt()
    print('halted=%s' % t.is_halted(), flush=True)
    try:
        for a in (TIM2_CNT, TIM3_CNT, TIM4_CNT):
            t.write32(a, 0)
        c0 = [t.read32(a) for a in (TIM2_CNT, TIM3_CNT, TIM4_CNT)]
        odr = t.read32(GPIOB_ODR)
        t.write32(GPIOB_ODR, (odr & ~(PB12|PB13|PB14|PB15)) | FWD)
        t.write32(TIM1_CCR1, DUTY)
        t.write32(TIM1_CCR4, DUTY)
        print('CCR=100/100 dir=FWD, wait 2.5s (CPU halted, encoders still count)', flush=True)
        time.sleep(2.5)
        c1 = [t.read32(a) for a in (TIM2_CNT, TIM3_CNT, TIM4_CNT)]
        d = [delta(c0[i], c1[i]) for i in range(3)]
        print('before=%r after=%r delta=%r' % (c0, c1, d), flush=True)
        # TIM1 是否在输出: 读 GPIOA/B ODR 及 CCMR
        print('TIM1 CCR1=%d CCR4=%d' % (t.read32(TIM1_CCR1), t.read32(TIM1_CCR4)), flush=True)
        if any(abs(x) > 100 for x in d):
            print('RESULT: 轮子转了 -> TB6612/电机硬件正常, 问题在固件控制', flush=True)
        else:
            print('RESULT: 轮子几乎没转 -> 查 TB6612 供电/STBY/PWM 接线/电机', flush=True)
    finally:
        t.write32(TIM1_CCR1, 0)
        t.write32(TIM1_CCR4, 0)
        odr = t.read32(GPIOB_ODR)
        t.write32(GPIOB_ODR, odr & ~(PB12|PB13|PB14|PB15))
        print('RESTORED CCR=0 dir=low', flush=True)
        t.resume()
        print('CPU resumed, halted=%s' % t.is_halted(), flush=True)
