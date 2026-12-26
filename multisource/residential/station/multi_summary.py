from pathlib import Path
import json,sys
def summary(root):
    ai=json.loads((root/'defect.json').read_text())
    cards=[]
    for key,title in [('multi2','分立管判断 · 复飞'),('multi','全局峰值判断 · 首飞')]:
        d=root/key
        m=json.loads((d/'multi.json').read_text())
        f=json.loads((d/'check.json').read_text())
        err=' / '.join(f'{e:.3f}' for e in m['errors']) or '—'
        label='通过' if m['passed'] else '未通过'
        cards.append(f"""<article><header><h2>{title}</h2><span>{label}</span></header>
        <div class="num"><div>匹配源数<b>{m['matches']} / {m['expected']}</b></div><div>定位误差 · 米<b>{err}</b></div><div>返航误差 · 米<b>{f['home']:.3f}</b></div></div>
        <p>飞行 {f['duration']:.1f} 秒　复检后恢复 {m['resumed']} 次　建图 {f['frames']} 帧</p>
        <a class="launch" href="{key}/Station.html">进入三维地面站 ↗</a>
        <p><a href="{key}/Review.html">巡检航迹</a>　<a href="{key}/multi.json">双源验收</a>　<a href="{key}/DigitalTwin.blend">观测模型</a>　<a href="{key}/Context.blend">纹理参考</a></p></article>""")
    html="""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>低空智联 · 任务中心</title>
<style>body{margin:0 auto;background:#091624;color:#e0edf9;max-width:1170px;padding:40px 4%;font:15px/1.7 "Microsoft Yahei",sans-serif}
small{letter-spacing:2px;color:#5ce4c6}header,.num{display:flex;justify-content:space-between;align-items:center;gap:12px;flex-wrap:wrap}
h1{font-size:31px;margin:5px 0}h2{font-size:20px;margin:0}main{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,470px),1fr));gap:18px;margin:26px 0}
article,section{padding:24px;background:#11263a;border:1px solid #24435c;border-radius:15px}span{color:#ffc27d}main article:first-child span,b{color:#63e7d1}
.num{border-block:1px solid #29455c;padding:15px 0;margin:18px 0;color:#a6bfd2;font-size:13px}b{display:block;font:600 23px/1.8 Consolas}a{color:#8dd2fc;text-decoration:none}a:hover{text-decoration:underline}
p{color:#a7bfd2}a.launch{display:block;background:#21485e;border-radius:7px;color:white;text-align:center;padding:11px}main article:first-child .launch{background:#18786d}
</style><small>低空智联　 /　SUNRAY 150　 /　PX4 SITL</small><h1>居民楼燃气巡检任务中心</h1>
<p>双源复检 · 同一栋楼、同一对立管、来流向量 (0.15, 1.00)。两次独立仿真。按三维距离一一匹配，误差小于 0.5 米才计入。</p>
<main>"""+''.join(cards)+f"""</main><section><h2>回放与实验</h2>
<p>打开地面站后，点示踪曲线查看对应时刻，点 L01 或 L02 聚焦估计源。在任务页跳转至各次复检。建图页可导出当前观测帧。纹理参考使用原住宅资产补充外观，未扫描区域不会写进观测网格。</p>
<p>缺陷页展示随机森林对 480 张合成图的分类结果，准确率 {ai['accuracy']*100:.1f}%。正常外观样本中有 16 / 120 误报。模型尚未在真实缺陷上验证。<a href="NEXT.md">复现说明</a>　<a href="tests.log">自动化测试</a>　<a href="websocket.log">接收记录</a></p></section></html>"""
    (root/'Index.html').write_text(html)
if __name__=='__main__':summary(Path(sys.argv[1]))
