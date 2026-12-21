"""Offline overhead view of the measured simulation paths during obstacle passage."""
from patrol_audit import crossing
import sys,numpy as np,json
from pathlib import Path
def build(folder,dest):
    dest.mkdir(exist_ok=True,parents=True)
    audit=crossing(folder)
    ref=np.loadtxt(folder/'reference.csv',delimiter=',',skiprows=1)
    panel=np.loadtxt(folder/'crossing.csv',delimiter=',',skiprows=1)
    rows=np.column_stack([panel[:,0],panel[:,1:3],*[np.interp(panel[:,0],ref[:,0],ref[:,i]) for i in [1,2,3]]])
    page="""<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>横穿障碍 · 停让核验</title><style>
body{background:#0b1622;color:#ddecf6;font:15px/1.6 system-ui;max-width:950px;margin:3% auto;padding:18px}h1{font-size:26px}span,b{color:#68f0d2}p{color:#a8bfd3}
main{display:grid;grid-template-columns:2fr 1fr;background:#122537;border-radius:12px;padding:18px;gap:15px}canvas{width:100%}strong{font:28px monospace;display:block;margin-bottom:20px}
button{background:#55dcc6;color:#102936;border:0;border-radius:6px;padding:10px 18px;font-weight:bold}input{width:75%;accent-color:#55dcc6}footer{display:flex;gap:15px;align-items:center;padding-top:20px}
@media(max-width:650px){main{display:block}}</style>
<span>SUNRAY-150　 /　 SITL　 /　 WEST</span><h1>西墙巡检 · 横穿障碍停让</h1>
<main><canvas id="map" width="800" height="820"></canvas><div><p>仿真时刻</p><strong id="tm"></strong><p>控制状态</p><strong id="state"></strong>
<p>机体中心到障碍表面的距离</p><strong id="gap"></strong><p>最近距离　<b>MINIMUM m</b><br>制动到恢复　<b>DURATION s</b></p>
<button id="closest">跳到最近时刻</button><p>青色为无人机中心，橙色为移动挡板。虚线是参考航迹，每格 1 m。</p></div></main>
<footer><button id="play">播放</button><input id="seek" type="range" min="0" step=".01"></footer>
<p>仅使用飞后独立记录作俯视核验。最近距离按离散采样计算，未扣除桨叶和机身半径，不代表整机净空。移动挡板为仿真测试物，未模拟行人行为。</p>
<script>const rows=ROWS,info=INFO,el=id=>document.getElementById(id),ctx=el('map').getContext('2d');
const slider=el('seek'),X=x=>480+84*x,Y=y=>785-84*(y-1);
slider.min=rows[0][0];slider.max=rows.at(-1)[0];slider.value=info.brake_s;
function paint(){let i=rows.findIndex(r=>r[0]>=+slider.value);if(i<0)i=rows.length-1;
let [t,x,y,u,v,z]=rows[i];let stop=t>=info.brake_s&&t<info.resume_s;
ctx.clearRect(0,0,800,820);ctx.strokeStyle='#24465a';ctx.lineWidth=1;ctx.beginPath();
for(let k=-6;k<12;k++){ctx.moveTo(X(k),0);ctx.lineTo(X(k),820);ctx.moveTo(0,Y(k));ctx.lineTo(800,Y(k))}ctx.stroke();
ctx.setLineDash([9,7]);ctx.strokeStyle='#5acbc1';ctx.lineWidth=3;ctx.beginPath();rows.forEach(r=>ctx.lineTo(X(r[3]),Y(r[4])));ctx.stroke();ctx.setLineDash([]);
ctx.fillStyle='#ffb453';ctx.fillRect(X(x-.525),Y(y+.225),88.2,37.8);
ctx.fillStyle='#50f7db';ctx.beginPath();ctx.arc(X(u),Y(v),13,0,2*Math.PI);ctx.fill();
el('tm').textContent=t.toFixed(2)+' s';el('state').textContent=stop?'制动与等待':t<info.brake_s?'巡检推进':'恢复巡检';
el('gap').textContent=Math.hypot(Math.max(0,Math.abs(u-x)-.525),Math.max(0,Math.abs(v-y)-.225),Math.max(0,Math.abs(z-1.85)-1.85)).toFixed(3)+' m'}
let active=false,last=0;function toggle(b){active=b;el('play').textContent=b?'暂停':'播放'}
function step(t){if(active){slider.value=+slider.value+Math.min(.1,(t-last)/1000);paint();if(+slider.value>=+slider.max)toggle(false)}last=t;requestAnimationFrame(step)}
slider.oninput=()=>{toggle(false);paint()};el('play').onclick=()=>{if(+slider.value>=+slider.max)slider.value=slider.min;toggle(!active)};
el('closest').onclick=()=>{toggle(false);slider.value=info.closest_s;paint()};paint();requestAnimationFrame(step)</script>"""
    (dest/'Crossing.html').write_text(page.replace('ROWS',json.dumps(rows.round(5).tolist())).replace('INFO',json.dumps(audit)).replace('MINIMUM',str(round(audit['min_center_distance_m'],3))).replace('DURATION',str(round(audit['duration_s'],3))))
if __name__=='__main__':build(Path(sys.argv[1]),Path(sys.argv[2]))
