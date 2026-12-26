from pathlib import Path
import json,sys
def append_summary(path):
    p=Path(path);m=json.loads((p/'patrol.json').read_text());r=p/'Report.html'
    html=r.read_text().split('<!--review-check-->')[0]
    table="""<!--review-check--><h2>独立轨迹对照</h2><p>以下均为到达事件瞬间沿管方向绝对偏差，单位为厘米。控制目标是拟合得到的位置，注入位置来自合成器。超过 30 cm 的结果用橙色标识。</p><table><tr><th>回访</th><th>参考位置至控制目标</th><th>参考位置至注入位置</th></tr>"""
    for v in m['visit_checks']:
        table+='<tr><td>'+v['visit']+'</td>'
        for key in ('along_reference_to_target_m','along_reference_to_injected_m'):
            x=v[key]
            tag='em' if x is None or x>.3 else 'b'
            val='—' if x is None else f'{x*100:.2f}'
            table+=f'<td><{tag}>{val}</{tag}></td>'
        table+='</tr>'
    c=m['crossing']
    table+=f"""</table><h2>横穿试验</h2><p>制动至恢复 {c['duration_s']:.3f} 秒。机体中心至障碍表面最小距离 {c['min_center_distance_m']:.3f} 米，未减去机体和旋翼半径。<a href="Crossing.html" style="color:#59ebd1">打开停让回放</a></p>"""
    r.write_text(html+table)
if __name__=='__main__':append_summary(sys.argv[1])
