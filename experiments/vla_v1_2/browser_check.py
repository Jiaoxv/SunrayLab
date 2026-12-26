from prepare import HERE
from verify import *
OUT=HERE
import subprocess,tempfile,time,shutil
sys.path.insert(0,str(OUT.parents[3]/'work/libs'))
from playwright.sync_api import sync_playwright
def check():
    errors=[]
    with sync_playwright() as pw:
        browser=pw.chromium.launch(channel='chrome',args=['--enable-unsafe-swiftshader'])
        page=browser.new_page(viewport={'width':1440,'height':930})
        page.on('pageerror',lambda e:errors.append(str(e)))
        page.goto((ST/'VLA/Station.html').as_uri())
        sel=page.get_by_label('巡检指令')
        sel.wait_for(timeout=60000)
        assert sel.locator('option').count()==16
        for cmd in ['上行复检','下行复检','返回起点','沿管巡检']:
            page.get_by_role('button',name=cmd,exact=True).click()
            page.wait_for_function("c=>document.body.innerText.includes('记录阶段　'+c)||[...document.querySelectorAll('p b')].some(x=>x.textContent===c)",arg=cmd)
        sel.select_option(label='上行复检')
        assert '本帧三维误差' not in page.inner_text('body')
        sel.select_option(value='')
        page.get_by_text('本帧三维误差',exact=False).wait_for()
        page.screenshot(path=str(OUT/'original.png'))
        print('original: 15 commands, four jumps, counterfactual scoring guard OK')
        with tempfile.TemporaryDirectory(prefix='vla_fixture_') as tmp:
            d=Path(tmp);src=ST/'results/fleet-k6lOa7AI'
            proc=subprocess.Popen([sys.executable,'-B','-X','utf8',str(OUT/'observer.py'),'--no-browser','--watch',str(d)],stdout=subprocess.PIPE)
            try:
                url=proc.stdout.readline().decode().strip()
                page.goto(url)
                page.wait_for_function("document.querySelector('#mode').textContent.includes('增量测试')")
                with (src/'flight.csv').open() as f,(d/'flight.csv').open('w',newline='') as dest:
                    dest.write(f.readline());row=f.readline()
                    for p in sorted(src.glob('frame*.npz')):
                        a=int(p.stem.split('_')[1])/1000
                        if a<40:continue
                        if a>65:break
                        while row and float(row.split(',')[0])<=a:
                            dest.write(row);row=f.readline()
                        dest.flush()
                        shutil.copyfile(p,d/'incoming.tmp');(d/'incoming.tmp').replace(d/p.name)
                        time.sleep(.11)
                    for _ in range(20):dest.write(row);row=f.readline()
                (d/'exit.txt').write_text('0')
                page.wait_for_function("document.querySelector('#mode').textContent.includes('已结束')")
                state=page.evaluate("fetch('/state').then(r=>r.json())")
                print('watch synthetic arrival of historical frames',state)
                assert state['scored']>5
                page.get_by_text('冻结显示').click()
                page.get_by_text('恢复显示').click()
                page.screenshot(path=str(OUT/'watch_check.png'))
            finally:proc.terminate();proc.wait()
        proc=subprocess.Popen([sys.executable,'-B','-X','utf8',str(OUT/'observer.py'),'--no-browser'],stdout=subprocess.PIPE)
        try:
            page.goto(proc.stdout.readline().decode().strip())
            page.wait_for_function("document.querySelector('#mode').textContent.includes('历史记录')")
            page.wait_for_function("document.querySelector('#mode').textContent.includes('已结束')",timeout=60000)
            assert page.inner_text('#count')=='328 / 567'
            assert page.inner_text('#mean')=='4.68' and '3.48' in page.inner_text('#old')
            page.screenshot(path=str(OUT/'monitor.png'))
            print('replay: 328/567',page.inner_text('#mean'))
        finally:proc.terminate();proc.wait()
        browser.close()
    assert not errors,errors
    print('PASS')
if __name__=='__main__':check()

