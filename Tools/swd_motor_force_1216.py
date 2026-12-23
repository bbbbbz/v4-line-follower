"""SWD 强制电机转动测试: 绕过固件, 直接写 TB6612 方向脚 + TIM1 CCR, 读编码器验证轮子是否转。
带 try/finally, 无论成败都恢复电机到停止态(CCR=0, 方向脚全低)。

接线(来自 Motor.c):
  左轮: PA11=TIM1_CH4, IN1=PB12, IN2=PB13
  右轮: PA8 =TIM1_CH1, IN1=PB15, IN2=PB14
  编码器: 左=TIM2(PA6/PA7 或 PB6/7), 右=TIM4/TIM3

用法: 架空车轮后运行 python Tools/swd_motor_force_1216.py
"""
import time
from pyocd.core.helpers import ConnectHelper

GPIOB_ODR = 0x40010C0C
TIM1_CCR1 = 0x40012C34   # 右轮 PA8
TIM1_CCR4 = 0x40012C40   # 左轮 PA11
TIM2_CNT  = 0x40010024
TIM3_CNT  = 0x40010C24
TIM4_CNT  = 0x40000824

# 方向脚: 左 IN1=PB12 IN2=PB13; 右 IN1=PB15 IN2=PB14
PB12, PB13, PB14, PB15 = (1 << 12), (1 << 13), (1 << 14), (1 << 15)
FWD = (PB12 | PB15) & ~(PB13 | PB14)   # 两轮正转: IN1高 IN2低
STOP_DIR = 0

ARR = 199
DUTY = 100  # 50%

with ConnectHelper.session_with_chosen_probe(
        target_override='stm32f103c8', connect_mode='attach') as session:
    session.options.set('frequency', 1800000)
    t = session.target
    print('connected. ARR=%d, forcing 50%% PWM for 2.0s' % ARR, flush=True)
    try:
        # 清编码器计数
        t.write16(TIM2_CNT, 0)
        t.write16(TIM3_CNT, 0)
        t.write16(TIM4_CNT, 0)
        c0 = (t.read16(TIM2_CNT), t.read16(TIM3_CNT), t.read16(TIM4_CNT))
        print('enc before = %r' % (c0,), flush=True)

        # 方向脚: 先整组写 GPIOB ODR 的低风险方式 —— 只改方向位, 保留其它位
        odr = t.read16(GPIOB_ODR)
        odr_new = (odr & ~(PB12 | PB13 | PB14 | PB15)) | FWD
        t.write16(GPIOB_ODR, odr_new)
        print('dir set FWD: GPIOB ODR 0x%04X -> 0x%04X' % (odr, odr_new), flush=True)

        # 给 PWM
        t.write16(TIM1_CCR1, DUTY)   # 右
        t.write16(TIM1_CCR4, DUTY)   # 左
        print('CCR1/CCR4 = %d/%d, now wait 2s...' % (DUTY, DUTY), flush=True)
        time.sleep(2.0)

        c1 = (t.read16(TIM2_CNT), t.read16(TIM3_CNT), t.read16(TIM4_CNT))
        print('enc after  = %r' % (c1,), flush=True)
        d = tuple((c1[i] - c0[i]) & 0xFFFF for i in range(3))
        print('enc delta  = %r  (TIM2=左?, TIM3=右?, TIM4=?)' % (d,), flush=True)
        if any(x > 20 for x in d):
            print('RESULT: 轮子转了 -> TB6612 和电机硬件正常, 问题在固件控制', flush=True)
        else:
            print('RESULT: 轮子没转 -> 查 TB6612 供电/STBY/接线/电机', flush=True)
    finally:
        # 恢复: CCR=0, 方向脚全低
        t.write16(TIM1_CCR1, 0)
        t.write16(TIM1_CCR4, 0)
        odr = t.read16(GPIOB_ODR)
        t.write16(GPIOB_ODR, odr & ~(PB12 | PB13 | PB14 | PB15))
        print('RESTORED: CCR=0, dir pins low (电机已停)', flush=True)
