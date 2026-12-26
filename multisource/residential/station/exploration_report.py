"""Add independent detection times and scoring criteria to the offline report."""
import json,sys
from pathlib import Path

def extend(dest):
    r=dest/'Report.html'
    page=r.read_text().split('<!--discovery-->')[0]
    m=json.loads((dest/'exploration.json').read_text())
    rows=m['visit_checks']
    table="""<!--discovery--><h2>在线识别与航点决策</h2><p>弯头位置和下引管位置来自彩色深度关键帧。下表中的坐标沿各自航段的机体左向轴表示，单位为米。低空扫描终点留有观察距离。飞行仍使用预设的通行范围和墙面顺序。</p>
    <table><tr><th>区段</th><th>特征</th><th>确认帧时间</th><th>决策时间</th><th>决策时进度</th><th>建议终点</th><th>边界</th></tr>"""
    for row in m['frontiers']:
        name='弯头' if row['kind']=='corner' else '下引管'
        table+=f"""<tr><td>{row['side']}</td><td>{name}</td><td>{row['t']:.2f} s</td><td>{row['decision_t']:.2f} s</td><td>{row['progress']:.2f}</td><td>{row['stop']:.2f}</td><td>{row['limit']:.2f}</td></tr>"""
    table+=f"""</table><h2>以合成注入源为参照</h2><p>九次回访中有 {m['source_pass_count']} 次的参考位置距离注入源沿管坐标不超过 30 cm。这个口径同时受反演、定位与控制偏差影响。最终沿管误差不能代表三维净距或真实气源定位精度。</p>"""
    table+='<table><tr><th>区段</th><th>最大反演误差</th><th>最大回访偏差</th></tr>'
    for side,record in m['gas'].items():
        errs=record['errors']
        ref=[item['along_reference_to_injected_m'] for item in rows if item['side']==side]
        val=lambda x:f'{100*max(x):.2f} cm' if x and None not in x else '无匹配'
        table+=f'<tr><td>{side}</td><td>{val(errs)}</td><td>{val(ref)}</td></tr>'
    r.write_text(page+table+'</table>')
if __name__=='__main__':extend(Path(sys.argv[1]))
