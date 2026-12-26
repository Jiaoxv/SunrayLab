"""Offline audit report for a single PX4 SITL session."""
import sys,json
from pathlib import Path
import numpy as np
from loop_audit import check
def report(folder,target):
    m=check(folder)
    a=np.loadtxt(folder/'fusion.csv',skiprows=1,delimiter=',')
    r=np.loadtxt(folder/'reference.csv',skiprows=1,delimiter=',')
    e=np.loadtxt(folder/'error.csv',skiprows=1,delimiter=',')
    target.mkdir(exist_ok=True,parents=True)
    def poly(x,y,c):
        pts=' '.join('%.2f,%.2f'%(u,v) for u,v in zip(x,y))
        return f'<polyline stroke="{c}" stroke-width="2.5" fill="none" points="{pts}"/>'
    html=f"""<!doctype html><meta charset=utf-8><title>单架次航迹核验</title>
<style>body{{background:#0e1925;font:16px/1.6 system-ui;color:#d3e3ed;max-width:950px;margin:3% auto;padding:20px}}svg{{width:100%;background:#142538;border-radius:15px}}b,strong{{color:#59ebd1}}em{{font-style:normal;color:#ffbe64}}table{{width:100%;text-align:left;border-collapse:collapse}}th,td{{padding:7px;border-bottom:1px solid #284258}}text{{fill:#adbed1;font:14px sans-serif}}small,p{{color:#a2bbd4}}</style>
<b> SUNRAY-150　 /　 PX4 SITL　 /　 {folder.name} </b><h1>单架次外墙巡检核验</h1>
<p>连续航程判定 {'通过' if m['continuous'] else '未通过'}　解锁 {m['armed']} 次　落地解除武装 {m['landings']} 次　转向 {m['turns']} 次　记录 {m['duration_s']:.1f} 仿真秒</p>
<h2>水平航迹　<small>单位为米</small></h2>
<p><b>青色为在线定位</b>　<em>橙色为 Gazebo 参考轨迹</em>　起点在左下角。沿北侧原路返航。</p>
<svg viewBox="0 0 950 665">"""
    for x in range(0,34,2):
        html+=f'<path stroke="#284257" d="M{55+x*26} 23v592"/><text x="{50+x*26}" y="640">{x}</text>'
    for y in range(0,23,2):
        html+=f'<path stroke="#284257" d="M45 {610-y*26}h868"/><text x="12" y="{615-y*26}">{y}</text>'
    for arr,c in [(r,'#ffbe64'),(a,'#59ebd1')]:html+=poly(55+26*arr[:,1],610-26*arr[:,2],c)
    html+=f"""</svg><h2>三维位置误差</h2><b>RMSE {m['rmse_m']:.3f} m　P95 {m['p95_m']:.3f} m　峰值 {m['peak_m']:.3f} m</b>
<p>巡检最低参考高度 {m['cruise_min_height_m']:.3f} m。最终水平落点距起点 {m['home_xy_m']:.3f} m。定位最大更新间隔 {m['max_pose_gap_s']:.3f} s。时间插值后仅扣除初始平移。</p><svg viewBox="0 0 950 245">"""
    top=max(1,np.ceil(m['peak_m']*2)/2)
    for y in np.linspace(0,top,5):
        html+=f'<path stroke="#284257" d="M60 {210-180*y/top}h850"/><text x="5" y="{215-180*y/top}">{y:.2f}</text>'
    html+=poly(60+850*(e[:,0]-e[0,0])/np.ptp(e[:,0]),210-180*e[:,-1]/top,'#59ebd1')
    html+=f'<text x="60" y="235">0 — {m["duration_s"]:.1f} s</text></svg><h2>逐段核验</h2><table><tr><th>航段</th><th>仿真秒</th><th>真值 XYZ / m</th><th>航向</th><th>位置误差</th></tr>'
    for row in m['legs']:
        name=row['label'] if isinstance(row['label'],str) else '转向'
        xyz='　'.join('%.2f'%k for k in row['actual'])
        html+=f'<tr><td>{name}</td><td>{row["t"]:.1f}</td><td>{xyz}</td><td>{row["yaw_deg"]:.1f}°</td><td>{row["error"]:.3f} m</td></tr>'
    html+='</table><p>预设走廊，低空树下通行，未进行高层补扫、完整气体采样或动态避障验证。参考轨迹仅供飞后核验。</p>'
    if (folder/'adaptive.json').exists():
        record=json.loads((folder/'adaptive.json').read_text())
        html=html.split('<p>预设走廊')[0]
        html+='<h2>分层扫描与合成异常回访</h2><p>按预设的墙面顺序和通行范围探索，使用实测横管确定推进距离和转向位置。气体数据为合成实验，回访沿管对齐，不接触管道。回访误差按在线估计位置计算。</p>'
        html+=f"<b>观测推进 {record['advances']} 次　转角 {len(record['elbows'])} 处　上层通过 {record['upper_passes']} 段</b>"
        html+='<table><tr><th>区段</th><th>反演源数</th><th>实际回访</th><th>最大反演误差</th><th>最大沿管回访偏差</th></tr>'
        for row in record['reviews']:
            error='无法配对' if row['errors'] is None else '%.1f cm'%(100*max(row['errors'] or [0]))
            diff='%.1f cm'%(100*max(row['along_track'])) if row['along_track'] else '—'
            html+=f"<tr><td>{row['side']}</td><td>{row['found']}</td><td>{row['visits']}</td><td>{error}</td><td>{diff}</td></tr>"
        html+='</table>'
    (target/'Report.html').write_text(html)
if __name__=='__main__':report(Path(sys.argv[1]),Path(sys.argv[2]))
