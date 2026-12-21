"""Offline comparison only. Never imported by the flight, mapping or replay code."""
import json,sys
import numpy as np
from pathlib import Path

def coverage(edges,lines):
    result=[]
    for edge in edges:
        a,b=np.array(edge['a']),np.array(edge['b'])
        length=np.linalg.norm(b-a)
        axis=(b-a)/length
        n=int(np.ceil(length/.01))
        x=a+(b-a)*((np.arange(n)+.5)/n)[:,None]
        best=np.full(n,np.inf)
        for g in lines:
            u,v=np.array(g['a']),np.array(g['b'])
            d=v-u
            if abs(d@axis)<.97*np.linalg.norm(d) or abs(g['r']-edge['radius'])>.016:continue
            proj=u+np.clip((x-u)@d/(d@d),0,1)[:,None]*d
            best=np.minimum(best,np.linalg.norm(x-proj,axis=1))
        name=edge['id']
        kind=next(t for t in ['Header','Rise','Tap','Sleeve','north','Feed'] if t in name)
        result.append(dict(name=name,kind=kind,length=length,**{'m%d'%cm:length*np.mean(best<=cm/100) for cm in (5,10,15)}))
    return result

def main(folder):
    obs=json.loads((folder/'observations.json').read_text())
    if obs.get('automatic'):
        # Transform the design into the first launch frame only for scoring.
        origin=json.loads((Path('results')/obs['runs'][0]/'pad.json').read_text())['origin']
        for g in obs['segments']:
            for k in ['a','b']:g[k]=(np.asarray(g[k])+origin).tolist()
    rows=coverage(json.loads(Path('../layout.json').read_text())['edges'],obs['segments'])
    (folder/'coverage.json').write_text(json.dumps(rows,indent=2))
    html="""<!doctype html><meta charset=utf-8><title>低空智联 · 三架次仿真核验</title>
    <style>body{max-width:980px;padding:3vw;margin:auto;background:#0c1723;color:#d9e7fa;font:15px/1.7 system-ui}h1{font-size:30px}h2{margin-top:2em}p,small{color:#a5bcd2}strong,b{color:#66dfcb}table{border-collapse:collapse;width:100%}td,th{text-align:left;padding:10px 8px;border-bottom:1px solid #30435b}svg{width:100%;background:#122336;margin-top:10px}a{color:#66dfcb}progress{accent-color:#52cfb6}section{break-inside:avoid}</style>
    <strong>SUNRAY-150　 /　 PX4 SITL</strong><h1>居民楼外墙巡检核验</h1>
    <p>各架次独立起降，按仿真起飞点和朝向拼接。定位误差只扣除起始平移，未做事后旋转、尺度拟合。所有泄漏均为合成实验。</p>
    <h2>圆柱中心线覆盖</h2><p>仅在飞行结束后读取设计管网。沿每段中心线按不超过 1 cm 的间距采样，要求候选轴方向余弦绝对值至少 0.97，半径差不超过 16 mm。表中分别按三种空间距离阈值统计匹配长度占比。遮挡、偏移和短管漏检都会影响结果。此指标不能证明完成了燃气安全检查。</p>
    <table><tr><th>设计类别</th><th>总长</th><th>5 cm</th><th>10 cm</th><th>15 cm</th><th>15 cm 覆盖率</th></tr>"""
    for k,s in [('Header','两侧横管'),('Rise','外墙立管'),('Tap','入墙支管'),('north','北侧与转角'),('Feed','进气立管'),('','合计')]:
        sub=[e for e in rows if not k or e['kind']==k]
        l=sum(e['length'] for e in sub)
        vals=[100*sum(e['m%d'%c] for e in sub)/l for c in [5,10,15]]
        html+=f'<tr><td>{s}</td><td>{l:.2f} m</td>'+''.join(f'<td>{v:.1f}%</td>' for v in vals)+f'<td><progress max=100 value={vals[-1]}></progress></td></tr>'
        print(k,l,np.round(vals,2))
    html+='</table><p>北侧支架也可能成为圆柱候选。单独的圆柱检测无法判定管内介质。覆盖分母采用设计清单中的 91 段中心线，不含套管、管箍和支架。</p>'
    for rid in obs['runs']:
        d=Path('results')/rid
        m=json.loads((d/'score.json').read_text())
        err=np.loadtxt(d/'error.csv',delimiter=',',skiprows=1)
        t=err[:,0]-err[0,0]
        label={'west':'西墙','north':'北侧连接段','east':'东墙'}[m['side']]
        html+=f"""<section><h2>{label}　<small>{rid}</small></h2><b>{m['keyframes']} 帧　·　定位 RMSE {100*m['rmse_m']:.2f} cm　·　P95 {100*m['p95_m']:.2f} cm　·　最大 {100*m['peak_m']:.2f} cm</b>
        <p>时间 {t[-1]:.1f} s　返航水平偏差 {m['home_xy_m']*100:.2f} cm　自动回访 {m['reviewed']} 次　完成并解除武装 {'是' if m['passed'] else '否'}</p>"""
        pts=' '.join(f'{45+900*x/t[-1]:.1f},{148-y*400:.1f}' for x,y in zip(t,err[:,-1]))
        html+='<svg viewBox="0 0 970 180">'+''.join(f'<path stroke="#38516a" d="M45 {148-y*4}h900"/><text fill="#adc3dd" x="15" y="{151-y*4}">{y}</text>' for y in [0,10,20,30])+f'<polyline fill="none" stroke="#59dfcd" stroke-width="1.7" points="{pts}"/><text x="45" y="171" fill="#a5bcd2">三维误差 / cm　　0 至 {t[-1]:.1f} 仿真秒</text></svg>'
        g=json.loads((d/'gas.json').read_text())
        html+='<p>合成源沿管误差为 '+ '、'.join(f'{x*100:.2f} cm' for x in g['errors'])+'。生成和反演共用简化扩散模型及估计航迹，误差未计入真实气体传感器和气象不确定性。</p></section>'
    if obs.get('automatic'):
        html=html.replace('按仿真起飞点和朝向拼接','按已知墙面方向及相邻转角雷达点云拼接，评分时仅用西墙起飞点统一坐标原点')
    (folder/'Report.html').write_text(html)
if __name__=='__main__':main(Path(sys.argv[1]))
