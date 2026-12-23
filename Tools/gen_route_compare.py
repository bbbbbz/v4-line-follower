#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""照 V2 里程表 {lenMm,turnX10} 纯累积画几何, 叠加 V1 正确赛道做对比."""
import re, math

ROOT = r'D:/codex/寻迹小车'
V1_HTML = ROOT + r'/final_ris298n_v1p11/Docs/route_v1_full_standalone.html'
V2_C = ROOT + r'/final_ris298n_v2/Hardware/RoutePlan.c'
OUT = ROOT + r'/final_ris298n_v2/Docs/route_compare_v1_v2.html'

# ---- parse V1 DATA from HTML ----
s = open(V1_HTML, encoding='utf-8').read()
pat = re.compile(
    r'\[\s*"(\w+)",\s*"([^"]*)",\s*"([^"]*)",\s*"([^"]*)",\s*"([^"]*)",\s*'
    r'([-\d.]+),\s*([-\d.]+),\s*([-\d.]+),\s*([-\d.]+),\s*'
    r'([-\d.]+|null),\s*([-\d.]+|null),\s*"([^"]*)"\s*\]')
rows = []
for m in pat.finditer(s):
    rows.append(dict(kind=m.group(1), seg=m.group(2), lab=m.group(3), code=m.group(4),
                     detail=m.group(5), x1=float(m.group(6)), y1=float(m.group(7)),
                     x2=float(m.group(8)), y2=float(m.group(9)),
                     deg=(None if m.group(10) == 'null' else float(m.group(10))),
                     sgn=(None if m.group(11) == 'null' else float(m.group(11)))))
v1_segs = [r for r in rows if r['kind'] != 'turn']
v1_pts = []
for r in v1_segs:
    if not v1_pts or v1_pts[-1] != (r['x1'], r['y1']):
        v1_pts.append((r['x1'], r['y1']))
    v1_pts.append((r['x2'], r['y2']))

# ---- parse V2 route table ----
c = open(V2_C, encoding='utf-8-sig').read()
m = re.search(r'RoutePlan_Route\s*\[\s*\]\s*=\s*\{(.*?)\n\};', c, re.S)
body = m.group(1) if m else c
body = re.sub(r'/\*.*?\*/', '', body, flags=re.S)
body = re.sub(r'//.*', '', body)
# 剥离 #if 0 ... #endif (V2 把九宫格 5 段跳过了)
body = re.sub(r'#if\s+0.*?#endif', '', body, flags=re.S)
steps = [(int(a), int(b)) for a, b in re.findall(r'\{\s*(\d+)\s*,\s*(-?\d+)\s*\}', body)]

# ---- accumulate V2 from V1 origin, heading up ----
px = 1.0
ox, oy = v1_pts[0]
dir_deg = -90.0
x, y = ox, oy
v2 = []
cum = 0.0
for i, (ln, turn) in enumerate(steps):
    d = ln / 10.0 * px
    x2 = x + d * math.cos(math.radians(dir_deg))
    y2 = y + d * math.sin(math.radians(dir_deg))
    cum += turn / 10.0
    v2.append(dict(i=i, length=ln, turn=turn, x1=x, y1=y,
                   x2=round(x2, 1), y2=round(y2, 1), cum=cum,
                   dir_before=dir_deg))
    x, y = x2, y2
    dir_deg = (dir_deg + turn / 10.0) % 360

allp = v1_pts + [(q['x1'], q['y1']) for q in v2] + [(q['x2'], q['y2']) for q in v2]
xs = [p[0] for p in allp]; ys = [p[1] for p in allp]
minx, maxx = min(xs) - 30, max(xs) + 30
miny, maxy = min(ys) - 30, max(ys) + 30
vb = '%.1f %.1f %.1f %.1f' % (minx, miny, maxx - minx, maxy - miny)

def pts_str(pts):
    return ' '.join('%.1f,%.1f' % a for a in pts)

v2_pts = [(q['x1'], q['y1']) for q in v2] + [(v2[-1]['x2'], v2[-1]['y2'])]
parts = []
parts.append('<polyline points="%s" fill="none" stroke="#4ec9b0" stroke-width="2.6" stroke-linejoin="round"/>' % pts_str(v1_pts))
parts.append('<polyline points="%s" fill="none" stroke="#ce9178" stroke-width="2.6" stroke-dasharray="6 3" stroke-linejoin="round"/>' % pts_str(v2_pts))
for q in v2:
    parts.append('<circle cx="%.1f" cy="%.1f" r="4" fill="#ce9178"/>' % (q['x1'], q['y1']))
    parts.append('<text x="%.1f" y="%.1f" fill="#ce9178" font-size="10">%d</text>' % (q['x1'] + 6, q['y1'] - 6, q['i']))

rows_html = ''.join(
    '<tr><td>%d</td><td>%d</td><td>%+.0f°</td><td>%+.0f°</td><td>%s,%s</td></tr>'
    % (q['i'], q['length'], q['turn'] / 10.0, q['cum'], q['x2'], q['y2']) for q in v2)

# ---- 诊断表: 每段"行进朝向"对比 (V1 手绘实际 vs V2 表纯累积) ----
# 行进朝向 = 走这一段时车头指向(屏幕坐标 atan2, 0=右, -90=上, +90=下, 180=左)
# V1 朝向由手绘坐标反推; V2 朝向由里程表 {里程,转角} 从起点朝上逐段累积
# 注: V1 手绘的转向是"左转120°"口径, V2 表填的是 +1200, 这里先按原样对比看形状分叉点
DIAG = [
    ('出盒50cm', 0, -90),
    ('右上15cm斜线', 1, -45),
    ('178cm大直', 2, 0),
    ('三角第1边50cm', 3, 0),
    ('纠偏8cm', 4, -120),
    ('三角第2边50cm', 5, -120),
    ('纠偏8cm', 6, -120),
    ('三角第3边50cm', 7, 121),
    ('延长30cm', 8, 123),
    ('150cm到九宫格', 9, 0),
]

def norm(a):
    while a > 180: a -= 360
    while a <= -180: a += 360
    return a

diag_rows = ''
for act, idx, v1dir in DIAG:
    v2dir = norm(v2[idx]['dir_before'])
    diff = abs(norm(v2dir - v1dir))
    flag = 'OK' if diff < 15 else ('差 %.0f°' % diff)
    color = '#4ec9b0' if diff < 15 else '#f48771'
    diag_rows += ('<tr><td style="text-align:left">%s</td><td>段%d</td><td>%+.0f°</td>'
                  '<td>%+.0f°</td><td style="color:%s">%s</td></tr>'
                  % (act, idx, v1dir, v2dir, color, flag))

doc = '''<!DOCTYPE html><html lang="zh"><head><meta charset="utf-8"><title>V2里程表 vs V1正确赛道</title>
<style>
body{background:#161616;color:#d4d4d4;font-family:Consolas,"Microsoft YaHei",monospace;margin:0;padding:18px}
h1{font-size:17px;color:#fff;margin:0 0 6px}.sub{color:#9cdcfe;font-size:12px;margin-bottom:12px}
svg{background:#1f1f1f;border:1px solid #333;border-radius:6px;width:100%%;max-height:70vh}
.legend span{display:inline-block;margin-right:18px;font-size:12px}.i{display:inline-block;width:22px;height:3px;vertical-align:middle;margin-right:6px}
.box{background:#1f1f1f;border:1px solid #333;border-radius:6px;padding:12px;margin-top:12px;font-size:12px;line-height:1.7}
table{border-collapse:collapse;margin-top:10px;font-size:11px}td,th{border:1px solid #444;padding:3px 8px;text-align:center}th{background:#252526;color:#9cdcfe}
</style></head><body>
<h1>V2 里程表纯累积 vs V1 正确赛道</h1>
<div class="sub">青绿=V1手绘正确赛道 · 橙红虚线=V2里程表 %d 段按 {里程,转角} 纯累积(起点向上) · 数字=V2段号</div>
<svg viewBox="%s" preserveAspectRatio="xMidYMid meet">%s</svg>
<div class="legend"><span><i class="i" style="background:#4ec9b0"></i>V1 正确赛道</span><span><i class="i" style="background:#ce9178"></i>V2 里程表累积</span></div>
<div class="box"><b>逐段行进朝向对照：V1 正确赛道 vs V2 里程表纯累积</b><br>
<span style="color:#f48771">红色=对不上。朝向=走这一段时车头指向：0=右，-90=上，+90=下，180=左。起点都设为朝上。</span>
<table><tr><th>段（V1 正确）</th><th>V2段号</th><th>V1应朝</th><th>V2实际朝</th><th>偏差</th></tr>%s</table></div>
<div class="box"><b>V2 逐段累积（cum=相对出发时车头的右转角：0=朝上，90=朝右，180=朝下，270=朝左）</b>
<table><tr><th>段</th><th>里程mm</th><th>转角</th><th>cum</th><th>终点(x,y)</th></tr>%s</table></div>
</body></html>''' % (len(steps), vb, ''.join(parts), diag_rows, rows_html)

open(OUT, 'w', encoding='utf-8').write(doc)
print('written', OUT)
print('V2 steps', len(steps), 'V1 segs', len(v1_segs), 'viewBox', vb)
print('--- V2 累积朝向 (前12段) ---')
for q in v2[:12]:
    print('段%2d 里程%5d 转角%+6.0f cum=%+6.0f 终点(%s,%s)' % (q['i'], q['length'], q['turn'] / 10.0, q['cum'], q['x2'], q['y2']))
print('--- V1 手绘前14段方向 ---')
for r in v1_segs[:14]:
    ang = math.degrees(math.atan2(r['y2'] - r['y1'], r['x2'] - r['x1']))
    print('%-8s %-12s 方向%+7.1f° (%s,%s)->(%s,%s)' % (r['kind'], r['lab'], ang, r['x1'], r['y1'], r['x2'], r['y2']))
