import os
import sys
from pyocd.core.helpers import ConnectHelper

HEX = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'Objects', 'Project.hex')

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
            payload = line[9:9+bc*2]
            if typ == 0:
                for i in range(0, len(payload), 2):
                    data[base + addr + i//2] = int(payload[i:i+2], 16)
            elif typ == 4:
                base = int(payload, 16) << 16
            elif typ == 1:
                break
    return data

hd = parse_hex(HEX)
start, end = min(hd), max(hd)
print('hex range: 0x%08X - 0x%08X (%d bytes)' % (start, end, end-start+1))

with ConnectHelper.session_with_chosen_probe(target_override='stm32f103c8') as session:
    t = session.target
    buf = bytes(t.read_memory_block8(start, end-start+1))
    mism = 0
    first = []
    for a, v in hd.items():
        got = buf[a-start]
        if got != v:
            mism += 1
            if len(first) < 8:
                first.append('0x%08X want=0x%02X got=0x%02X' % (a, v, got))
    print('TOTAL hex bytes :', len(hd))
    print('MISMATCH bytes  :', mism)
    if first:
        print('first mismatches:')
        for s in first:
            print('  ' + s)
    if mism == 0:
        print('VERIFY OK: flash == hex')
    else:
        print('VERIFY FAIL')
