"""读运行中固件的关键状态变量, 判定电机为何无输出。只读。
地址来自 Listings/Project.map (2026-12-15 19:25 构建)。
"""
from pyocd.core.helpers import ConnectHelper

SYMBOLS = [
    ('g_running',      0x20000068, 1, '发车标志 1=在跑 0=未发车'),
    ('s_benchActive',  0x20000099, 1, '台架模式 1=电机被接管'),
    ('s_dirPinExclude',0x200000e8, 2, '方向脚排除掩膜'),
    ('s_motorReady',   0x2000017c, 1, '电机初始化完成标志'),
    ('TC_s_state',     0x2000026c, 1, '转弯状态机 0=IDLE'),
]

with ConnectHelper.session_with_chosen_probe(
        target_override='stm32f103c8', connect_mode='attach') as session:
    session.options.set('frequency', 1800000)
    t = session.target
    for name, addr, size, desc in SYMBOLS:
        try:
            if size == 1:
                v = t.read8(addr)
            elif size == 2:
                v = t.read16(addr)
            else:
                v = t.read32(addr)
            print('%-16s 0x%08X = %-8d  # %s' % (name, addr, v, desc), flush=True)
        except Exception as e:
            print('%-16s 0x%08X = ERR %s' % (name, addr, e), flush=True)
    # 查找里程系数变量
    for line_sym in ('s_scale', 'g_scale', 's_scaleX1000', 's_odoScale'):
        pass
