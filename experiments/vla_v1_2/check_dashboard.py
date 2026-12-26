from prepare import *
sys.path.insert(0,str(HERE.parents[3]/'work/libs'))
from playwright.sync_api import sync_playwright
with sync_playwright() as pw:
    b=pw.chromium.launch(channel='chrome')
    page=b.new_page(viewport=dict(width=1280,height=880))
    errors=[]
    page.on('pageerror',lambda e:errors.append(str(e)))
    page.goto((HERE/'VLA_1_2.html').as_uri())
    assert page.locator('.record').count()==16,errors
    page.select_option('#sort','loss')
    assert '进入转角' in page.locator('.record').nth(1).inner_text()
    page.select_option('#sort','gain')
    assert '对齐立管' in page.locator('.record').nth(1).inner_text()
    page.screenshot(path=str(HERE/'comparison.png'))
    page.click('nav button:nth-child(2)')
    assert page.locator('.record').count()==37
    page.click('nav button:nth-child(3)')
    assert page.inner_text('#new')=='4.68' and page.inner_text('#old')=='3.48'
    page.select_option('#task','沿管巡检')
    page.click('#next')
    page.click('#play');page.wait_for_timeout(800);page.click('#play')
    assert int(page.input_value('#slider'))>=2 and page.inner_text('#cmd')=='沿管巡检'
    assert page.evaluate('Array.from(document.images).every(i=>i.naturalWidth>0)')
    page.screenshot(path=str(HERE/'demo.png'))
    page.select_option('#task','')
    assert page.locator('#slider').get_attribute('max')=='327'
    page.click('nav button:nth-child(4)')
    assert page.locator('#foldrows tr').count()==3
    page.set_viewport_size(dict(width=390,height=844))
    for i in range(1,5):
        page.click('nav button:nth-child(%s)'%i)
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth'),i
    assert not errors,errors
    print('PASS 15 stages / 36 runs / 328 frames / both images / 3 folds / 390px')
    b.close()

