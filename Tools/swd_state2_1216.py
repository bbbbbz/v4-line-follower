"""读转弯独占相关的全部状态变量。只读。"""
from pyocd.core.helpers import ConnectHelper

SYMBOLS = [
    ('TC_s_active',    0x20000079, 'turnctl 转弯独占 1=占着电机'),
    ('RP_s_active',    0x20000078, 'routeplan 路线表激活'),
    ('SP_s_active',    0x2000007a, 'sprintprofile 激活'),
    ('g_running',      0x20000068, '发车标志'),
    ('s_benchActive',  0x20000099, '台架模式'),
    ('TC_s_state',     0x2000026c, '转弯状态 0=IDLE 6=ABORT'),
    ('TC_s_phase',     0x20000000, '占位(下面用map重定位)'),
]

# 从 map 找 phase / reportedSt / active 等确切地址
import re, os
mp = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'Listings', 'Project.map')
wanted = {}
for line in open(mp, errors='ignore'):
    m = re.match(r'\s*(s_phase|s_reportedSt|s_active|s_state|s_trigType)\s+(0x2000[0-9A-Fa-f]+)\s+Data', line)
    if m:
        wanted.setdefault(m.group(1), []).append(int(m.group(2), 16))

with ConnectHelper.session_with_chosen_probe(
        target_override='stm32f103c8', connect_mode='attach') as session:
    session.options.set('frequency', 1800000)
    t = session.target
    for name, addr, desc in SYMBOLS[:-1]:
        print('%-16s 0x%08X = %d  # %s' % (name, addr, t.read8(addr), desc), flush=True)
    print('--- map symbol addresses ---', flush=True)
    for k, v in wanted.items():
        print('%-16s %s' % (k, ' '.join('0x%08X' % a for a in v)), flush=True)
    for k, addrs in wanted.items():
        for a in addrs:
            print('  [0x%08X] %-14s = %d' % (a, k, t.read8(a)), flush=True)
