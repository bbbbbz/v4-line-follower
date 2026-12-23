# -*- coding: utf-8 -*-
"""
把 V2 正常版 + 镜像版路线合并到一幅图：
  - 两个起点(盒子)都放在画幅中央偏左
  - 正常版起点朝上(dir0=-90)，镜像版起点朝下(dir0=+90)，两版 y 拉开不重叠
  - 配色沿用 build_anim.py 单版图的段类型彩色（follow蓝/way紫/move绿/sprint红/turn黄...）
  - 深色主题；两版路径任何时刻都完整可见，当前段加粗高亮
数据源唯一：RoutePlan.c 的 RoutePlan_Route[]（经 build_anim.py --pair 解析）
"""
import json
import subprocess
import sys
import os

BASE = r"D:/codex/寻迹小车/final_ris298n_v2/Docs"
SRC = r"D:/codex/寻迹小车/final_ris298n_v2/Hardware/RoutePlan.c"
LAYOUT = os.path.join(BASE, "route_layout_v2.json")
BUILD = r"C:/Users/Jocker King/.workbuddy/skills/route-code-anim/scripts/build_anim.py"
PY = sys.executable

# 两个起点 x 相同(中央偏左)，y 一上一下；正常版朝上、镜像版朝下
# 间距 220px：两版几何各约 170px 高，中间留 ~100px 空隙，绝不重叠
ORIGIN_N = [360, 180]
DIR_N = -90.0
ORIGIN_M = [360, 400]
DIR_M = 90.0


def gen(tag, origin, dir0, mirror):
    lay = json.load(open(LAYOUT, encoding="utf-8"))
    lay["pair_origin"] = origin
    lay["pair_dir0"] = dir0
    lp = os.path.join(BASE, "_cmp_%s_layout.json" % tag)
    with open(lp, "w", encoding="utf-8") as f:
        json.dump(lay, f, ensure_ascii=False)
    jo = os.path.join(BASE, "_cmp_%s.json" % tag)
    cmd = [PY, BUILD, "--src", SRC, "--layout", lp, "--route", "RoutePlan_Route",
           "--pair", "--out", os.path.join(BASE, "_cmp_%s.html" % tag), "--json-out", jo]
    if mirror:
        cmd.append("--mirror")
    subprocess.run(cmd, check=True, capture_output=True)
    return json.load(open(jo, encoding="utf-8"))


normal = gen("n", ORIGIN_N, DIR_N, False)
mirror = gen("m", ORIGIN_M, DIR_M, True)
assert len(normal) == len(mirror), "两版段数必须一致才能同步播放"

for name, data in (("normal", normal), ("mirror", mirror)):
    xs = [s[k] for s in data for k in ("x1", "x2")]
    ys = [s[k] for s in data for k in ("y1", "y2")]
    print("%s: x %.1f..%.1f  y %.1f..%.1f  segs=%d" %
          (name, min(xs), max(xs), min(ys), max(ys), len(data)))

allx = [s[k] for s in normal + mirror for k in ("x1", "x2")]
ally = [s[k] for s in normal + mirror for k in ("y1", "y2")]
x0, x1 = min(allx) - 30, max(allx) + 30
y0, y1 = min(ally) - 78, max(ally) + 30
VB = "%.0f %.0f %.0f %.0f" % (x0, y0, x1 - x0, y1 - y0)


def to_arr(s):
    return [s["kind"], s["seg"], s["lab"], s["code"], s["detail"],
            s["x1"], s["y1"], s["x2"], s["y2"], s["deg"], s["sgn"], s["warn"]]


DATA_N = [to_arr(s) for s in normal]
DATA_M = [to_arr(s) for s in mirror]

HTML = r'''<h2 class="sr-only">V2 正常版与镜像版路线对照（同幅·同步）</h2>
<style>
.rwc2{--fg:#e8e8e8;--mutedfg:#a0a0a0;--bd:#404040;--sec:#2a2a2a;--mut:#333;--cardbg:#1c1c1c;
font-family:system-ui,-apple-system,"Segoe UI",sans-serif;color:var(--fg)}
.rwc2 .ctl{display:flex;gap:8px;align-items:center;margin:2px 0 8px;flex-wrap:wrap}
.rwc2 button{font-family:inherit;font-size:12px;padding:4px 12px;border:.5px solid var(--bd);border-radius:6px;background:var(--sec);color:var(--fg);cursor:pointer}
.rwc2 button:hover{background:var(--mut)}
.rwc2 .spd{font-size:12px;color:var(--mutedfg);cursor:pointer}
.rwc2 svg{width:100%;height:auto;display:block}
.rwc2 .seg{fill:none;stroke-linecap:round;stroke-linejoin:round;transition:stroke-width .12s}
.rwc2 .panel{margin-top:8px;padding:10px 12px;border:.5px solid var(--bd);border-radius:8px;background:var(--cardbg)}
.rwc2 .pnum{font-size:12px;color:var(--mutedfg)}
.rwc2 .row{display:flex;gap:10px;align-items:baseline;margin:3px 0}
.rwc2 .tag{font-size:12px;font-weight:500;min-width:52px}
.rwc2 .ptitle{font-size:13px}
.rwc2 .code{font-size:12px;font-family:ui-monospace,Consolas,monospace;color:var(--mutedfg)}
.rwc2 .legend{display:flex;gap:12px;flex-wrap:wrap;margin-top:8px;font-size:11px}
.rwc2 .lg{display:flex;gap:5px;align-items:center;color:var(--mutedfg)}
.rwc2 .sw{width:16px;height:3px;border-radius:2px;display:inline-block}
</style>
<div class="rwc2">
  <div class="ctl">
    <button id="cPlay">暂停</button><button id="cReplay">重播</button>
    <span class="spd" id="cSpd">速度 x1 · 点切换 0.25/0.5/0.75/1/2/4</span>
  </div>
  <svg viewBox="__VB__" role="img" xmlns="http://www.w3.org/2000/svg">
    <title>V2 正常版与镜像版路线对照</title>
    <desc>同幅显示两条完整彩色路线：上=正常版(出盒朝上)，下=镜像版(出盒朝下)，逐段同步播放</desc>
    <defs>__MARKERS__</defs>
    <g id="cMapN"></g><g id="cMapM"></g>
    <text x="__TX__" y="__TY__" style="fill:var(--fg)" font-size="15" font-weight="500">V2 路线对照 · 正常版(上) vs 镜像版(下)</text>
    <text x="__TX__" y="__TY2__" style="fill:var(--mutedfg)" font-size="11">两条完整路线始终可见 · 彩色按段类型 · 当前段加粗 · 逐段同步</text>
  </svg>
  <div class="panel">
    <div class="pnum" id="cNum">第 1 / N 段</div>
    <div class="row"><span class="tag" style="color:#60a5fa">正常版</span><span class="ptitle" id="tN">—</span><span class="code" id="cN">—</span></div>
    <div class="row"><span class="tag" style="color:#f87171">镜像版</span><span class="ptitle" id="tM">—</span><span class="code" id="cM">—</span></div>
    <div class="legend" id="cLegend"></div>
  </div>
</div>
<script>
(function(){
const DATA_N=__DATA_N__, DATA_M=__DATA_M__;
const N=DATA_N, M=DATA_M, NS='http://www.w3.org/2000/svg';
const COL={follow:'#60a5fa',straight:'#60a5fa',noturn:'#60a5fa',way:'#a78bfa',
 move:'#34d399',sprint:'#f87171',turn:'#fbbf24',wait:'#94a3b8',sweep:'#94a3b8',end:'#94a3b8'};
const KN={follow:'循迹',straight:'纠偏',noturn:'关转弯',way:'九宫格',move:'盲走',sprint:'冲刺',turn:'转弯',wait:'等待',sweep:'扫线',end:'终点'};
const KOL=['follow','straight','noturn','way','move','sprint','turn','wait','sweep','end'];
const mapN=document.getElementById('cMapN'), mapM=document.getElementById('cMapM');
function draw(map,s,mirror){
  const k=s[0],deg=s[9],sgn=s[10],x1=s[5],y1=s[6],x2=s[7],y2=s[8],out=[];
  const col=COL[k]||'#f472b6';
  const mi=KOL.indexOf(k), marker='cmpA'+mi+(mirror?'M':'N');
  const wid=k==='sprint'?3.6:2.2;
  if(k==='turn'){
    const g=document.createElementNS(NS,'g'),arc=document.createElementNS(NS,'path'),a=sgn>0?1:0;
    arc.setAttribute('d','M'+(x1-6)+' '+y1+' A6 6 0 0 '+a+' '+(x1+6)+' '+y1);
    arc.setAttribute('fill','none');arc.setAttribute('stroke',col);arc.setAttribute('stroke-width',wid);arc.setAttribute('class','seg');
    const t=document.createElementNS(NS,'text');t.setAttribute('x',x1);t.setAttribute('y',y1-9);t.setAttribute('text-anchor','middle');
    t.setAttribute('font-size','10');t.setAttribute('fill',col);t.textContent=(sgn>0?'右':'左')+Math.abs(deg)/10+'°';
    g.appendChild(arc);g.appendChild(t);map.appendChild(g);out.push({g:g,arc:arc,txt:t,w:wid});
  }else if(x1===x2&&y1===y2){
    const c=document.createElementNS(NS,'circle');c.setAttribute('cx',x1);c.setAttribute('cy',y1);c.setAttribute('r','3.2');
    c.setAttribute('fill','none');c.setAttribute('stroke',col);c.setAttribute('stroke-width',wid);c.setAttribute('class','seg');map.appendChild(c);out.push({g:c,w:wid});
  }else{
    const ln=document.createElementNS(NS,'line');ln.setAttribute('x1',x1);ln.setAttribute('y1',y1);ln.setAttribute('x2',x2);ln.setAttribute('y2',y2);
    ln.setAttribute('stroke',col);ln.setAttribute('stroke-width',wid);ln.setAttribute('class','seg');ln.setAttribute('marker-end','url(#'+marker+')');
    map.appendChild(ln);out.push({g:ln,w:wid});
  }
  return out;
}
const en=[],em=[];
N.forEach(function(s,i){en[i]=draw(mapN,s,false);em[i]=draw(mapM,M[i],true);});
const num=document.getElementById('cNum'),tN=document.getElementById('tN'),tM=document.getElementById('tM'),cN=document.getElementById('cN'),cM=document.getElementById('cM');
document.getElementById('cLegend').innerHTML=KOL.map(function(k){
  return '<span class="lg"><i class="sw" style="background:'+COL[k]+'"></i>'+KN[k]+'</span>';}).join('');
let cur=0,playing=true,spd=1,timer=null;
const SPDS=[0.25,0.5,0.75,1,2,4];
function hi(E,on){
  E.forEach(function(e){
    if(e.g.setAttribute)e.g.setAttribute('opacity',on?'1':'0.82');
    const ew=e.arc||e.g;
    if(ew.setAttribute)ew.setAttribute('stroke-width',on?e.w+1.6:e.w);
    if(e.txt)e.txt.setAttribute('font-size',on?'12':'10');
  });
}
function info(i){
  num.textContent='第 '+(i+1)+' / '+N.length+' 段 · '+N[i][1];
  tN.textContent=N[i][2];cN.textContent=N[i][3];
  tM.textContent=M[i][2];cM.textContent=M[i][3];
}
function paint(a){
  for(let i=0;i<N.length;i++){hi(en[i],i===a);hi(em[i],i===a);}
}
function dur(i){return (N[i][0]==='turn'?520:680)/spd;}
function step(){
  if(cur>=N.length){playing=false;document.getElementById('cPlay').textContent='重播';return;}
  info(cur);paint(cur);const D=dur(cur);if(timer)clearInterval(timer);
  timer=setTimeout(function(){cur++;if(playing)step();},D);
}
function reset(){if(timer)clearTimeout(timer);cur=0;paint(-1);info(0);}
document.getElementById('cPlay').onclick=function(){if(cur>=N.length){reset();playing=true;this.textContent='暂停';step();return;}playing=!playing;this.textContent=playing?'暂停':'继续';if(playing)step();};
document.getElementById('cReplay').onclick=function(){reset();playing=true;document.getElementById('cPlay').textContent='暂停';step();};
document.getElementById('cSpd').onclick=function(){spd=SPDS[(SPDS.indexOf(spd)+1)%SPDS.length];this.textContent='速度 x'+spd+' · 点切换';};
reset();step();})();
</script>'''

# 每个段类型色生成一个正常版/镜像版箭头 marker
MARKERS = []
for kind, hexv in [('follow', '#60a5fa'), ('straight', '#60a5fa'), ('noturn', '#60a5fa'),
                   ('way', '#a78bfa'), ('move', '#34d399'), ('sprint', '#f87171'),
                   ('turn', '#fbbf24'), ('wait', '#94a3b8'), ('sweep', '#94a3b8'), ('end', '#94a3b8')]:
    idx = ['follow', 'straight', 'noturn', 'way', 'move', 'sprint', 'turn', 'wait', 'sweep', 'end'].index(kind)
    for suf in ('N', 'M'):
        MARKERS.append(
            '<marker id="cmpA%d%s" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" '
            'orient="auto-start-reverse"><path d="M2 1L8 5L2 9" fill="none" stroke="%s" '
            'stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round"/></marker>' % (idx, suf, hexv))

HTML = (HTML.replace("__MARKERS__", '\n      '.join(MARKERS))
            .replace("__DATA_N__", json.dumps(DATA_N))
            .replace("__DATA_M__", json.dumps(DATA_M))
            .replace("__VB__", VB)
            .replace("__TX__", "%.0f" % (x0 + 12))
            .replace("__TY__", "%.0f" % (y0 + 20))
            .replace("__TY2__", "%.0f" % (y0 + 38)))

frag = os.path.join(BASE, "v2_route_compare.html")
with open(frag, "w", encoding="utf-8") as f:
    f.write(HTML)
stand = os.path.join(BASE, "v2_route_compare_standalone.html")
with open(stand, "w", encoding="utf-8") as f:
    f.write("<!DOCTYPE html><html><head><meta charset='utf-8'><title>V2 路线对照</title>"
            "<style>html,body{margin:0;background:#141414}</style></head><body>"
            "<div style='max-width:960px;margin:0 auto;padding:16px'>" + HTML + "</div></body></html>")
print("viewBox:", VB)
print("frag   ->", frag)
print("stand  ->", stand)
