"""SWD 活体诊断: 核心寄存器 + 故障状态 + 时钟/GPIO/TIM 关键寄存器 + Flash 一致性。
只读, 不改芯片任何内容。结束后恢复 CPU 运行(若连上后被 halt)。
"""
import os
import sys
import time
from pyocd.core.helpers import ConnectHelper

HEX = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'Objects', 'Project.hex')
FREQ = 1800000  # 昨天默认频率 Get IDCODE error, 1.8MHz 可连

def rd32(t, a):
    return t.read32(a) & 0xFFFFFFFF

def parse_hex(path):
    data = {}
    base = 0
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line.startswith(':') or len(line) < 11:
                continue
            bc = int(line[1:3], 16)
            addr = int(line[3:7], 16)
            typ = int(line[7:9], 16)
            payload = line[9:9 + bc * 2]
            if typ == 0:
                for i in range(0, len(payload), 2):
                    data[base + addr + i // 2] = int(payload[i:i + 2], 16)
            elif typ == 4:
                base = int(payload, 16) << 16
            elif typ == 1:
                break
    return data

def ufsr_desc(v):
    names = []
    for bit, name in ((0x00010000,'UNDEFINSTR'), (0x00020000,'INVSTATE'),
                      (0x00040000,'INVPC'), (0x00080000,'NOCP'),
                      (0x00100000,'STKOF'), (0x01000000,'UNALIGNED'),
                      (0x02000000,'DIVBYZERO')):
        if v & bit:
            names.append(name)
    return ','.join(names) or '-'

def bfsr_desc(v):
    names = []
    for bit, name in ((0x0100,'IBUSERR'), (0x0200,'PRECISERR'), (0x0400,'IMPRECISERR'),
                      (0x0800,'UNSTKERR'), (0x1000,'STKERR'), (0x2000,'LSPERR'),
                      (0x8000,'BFARVALID')):
        if v & bit:
            names.append(name)
    return ','.join(names) or '-'

def mfsr_desc(v):
    names = []
    for bit, name in ((0x01,'IACCVIOL'), (0x02,'DACCVIOL'), (0x08,'MUNSTKERR'),
                      (0x10,'MSTKERR'), (0x20,'MLSPERR'), (0x80,'MMARVALID')):
        if v & bit:
            names.append(name)
    return ','.join(names) or '-'

def main():
    print('=== SWD diag %s ===' % time.strftime('%Y-%m-%d %H:%M:%S'), flush=True)
    session = ConnectHelper.session_with_chosen_probe(
        target_override='stm32f103c8', connect_mode='attach')
    session.options.set('frequency', FREQ)
    was_halted = None
    with session:
        t = session.target
        try:
            was_halted = t.is_halted()
        except Exception:
            was_halted = None
        print('probe   : %s  uid=%s' % (getattr(session.probe, 'product', '?'),
              getattr(session.probe, 'unique_id', '?')), flush=True)
        cpuid = rd32(t, 0xE000ED00)
        print('CPUID   : 0x%08X  (Cortex-M3 r1p1 = 0x410FC231)' % cpuid, flush=True)
        print('halted  : %s' % was_halted, flush=True)

        # --- core regs (valid only if halted) ---
        if was_halted:
            try:
                regs = {}
                for name in ('r0','r1','r2','r3','r12','sp','lr','pc','xpsr'):
                    try:
                        regs[name] = t.read_core_register(name)
                    except Exception as e:
                        regs[name] = 'ERR:%s' % e
                print('CORE    : ' + '  '.join('%s=0x%08X' % (k, v)
                      for k, v in regs.items() if isinstance(v, int)), flush=True)
            except Exception as e:
                print('CORE read failed: %s' % e, flush=True)

        # --- vector table first 8 words ---
        vec = [rd32(t, 0x08000000 + 4 * i) for i in range(8)]
        print('VECTOR  : INIT_SP=0x%08X RESET=0x%08X NMI=0x%08X HARDFAULT=0x%08X' %
              (vec[0], vec[1], vec[2], vec[3]), flush=True)

        # --- fault status ---
        cfsr = rd32(t, 0xE000ED28)
        hfsr = rd32(t, 0xE000ED2C)
        dfsr = rd32(t, 0xE000ED30)
        mmfar = rd32(t, 0xE000ED34)
        bfar = rd32(t, 0xE000ED38)
        vtor = rd32(t, 0xE000ED08)
        print('CFSR    : 0x%08X  UFSR[%s] BFSR[%s] MFSR[%s]' %
              (cfsr, ufsr_desc(cfsr >> 16 & 0xFFFF),
               bfsr_desc(cfsr >> 8 & 0xFF), mfsr_desc(cfsr & 0xFF)), flush=True)
        print('HFSR/DFSR: 0x%08X / 0x%08X' % (hfsr, dfsr), flush=True)
        print('MMFAR/BFAR/VTOR: 0x%08X / 0x%08X / 0x%08X' % (mmfar, bfar, vtor), flush=True)

        # --- clock / power ---
        rcc_cr = rd32(t, 0x40021000)
        rcc_cfgr = rd32(t, 0x40021004)
        print('RCC     : CR=0x%08X CFGR=0x%08X SWS=%d (0=HSI 1=HSE 2=PLL)' %
              (rcc_cr, rcc_cfgr, (rcc_cfgr >> 2) & 3), flush=True)

        # --- GPIO state ---
        for name, base in (('GPIOA', 0x40010800), ('GPIOB', 0x40010C00),
                           ('GPIOC', 0x40011000)):
            crl = rd32(t, base + 0x00)
            crh = rd32(t, base + 0x04)
            idr = rd32(t, base + 0x08)
            odr = rd32(t, base + 0x0C)
            print('%s   : CRL=0x%08X CRH=0x%08X IDR=0x%04X ODR=0x%04X' %
                  (name, crl, crh, idr & 0xFFFF, odr & 0xFFFF), flush=True)
        idr_a = rd32(t, 0x40010808)
        idr_b = rd32(t, 0x40010C08)
        pins = (tuple((idr_a >> p) & 1 for p in (4, 5, 8, 11, 12)) +
                tuple((idr_b >> p) & 1 for p in (0, 1, 12, 13, 14, 15)))
        print('PINS    : PA4(AD2)=%d PA5(OUT)=%d PA8(PWMR)=%d PA11(PWML)=%d '
              'PA12(OLD_OUT)=%d PB0(AD0)=%d PB1(AD1)=%d PB12=%d PB13=%d PB14=%d PB15=%d' %
              pins, flush=True)

        # --- TIM1 PWM ---
        for name, base in (('TIM1', 0x40012C00), ('TIM2', 0x40000000),
                           ('TIM3', 0x40000400), ('TIM4', 0x40000800)):
            cr1 = rd32(t, base + 0x00)
            sr = rd32(t, base + 0x10)
            cnt = rd32(t, base + 0x24)
            if name == 'TIM1':
                bdtr = rd32(t, base + 0x44)
                ccr1 = rd32(t, base + 0x34)
                ccr2 = rd32(t, base + 0x38)
                print('TIM1    : CR1=0x%04X BDTR=0x%04X SR=0x%04X CNT=%d CCR1=%d CCR2=%d' %
                      (cr1 & 0xFFFF, bdtr & 0xFFFF, sr & 0xFFFF, cnt & 0xFFFF,
                       ccr1 & 0xFFFF, ccr2 & 0xFFFF), flush=True)
            else:
                print('%s    : CR1=0x%04X SR=0x%04X CNT=%d' %
                      (name, cr1 & 0xFFFF, sr & 0xFFFF, cnt & 0xFFFF), flush=True)

        # --- IWDG ---
        print('IWDG    : KR=0x%08X SR=0x%08X RLR=0x%08X' %
              (rd32(t, 0x40003000), rd32(t, 0x40003004), rd32(t, 0x40003008)), flush=True)

        # --- Flash vs current hex ---
        hd = parse_hex(HEX)
        start, end = min(hd), max(hd)
        buf = bytes(t.read_memory_block8(start, end - start + 1))
        mism = []
        for a, v in hd.items():
            if buf[a - start] != v:
                mism.append((a, v, buf[a - start]))
        print('FLASH   : hex 0x%08X-0x%08X (%d B) mismatch=%d' %
              (start, end, end - start + 1, len(mism)), flush=True)
        for a, w, g in mism[:6]:
            print('          0x%08X want=0x%02X got=0x%02X' % (a, w, g), flush=True)
        vec_words = [int.from_bytes(buf[i:i+4], 'little') if False else 0 for i in ()]
        print('VECTORS : SP=0x%08X RESET=0x%08X NMI=0x%08X HARDFAULT=0x%08X' %
              (int.from_bytes(buf[0:4], 'little'), int.from_bytes(buf[4:8], 'little'),
               int.from_bytes(buf[8:12], 'little'), int.from_bytes(buf[12:16], 'little')),
              flush=True)

        if was_halted:
            try:
                t.resume()
                print('CPU     : resumed', flush=True)
            except Exception as e:
                print('CPU resume failed: %s' % e, flush=True)

if __name__ == '__main__':
    main()
