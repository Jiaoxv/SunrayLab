from pathlib import Path
import re
d=Path(__file__).parent
html=(d/'index.html').read_text(encoding='utf8')
def inline(m):
    code=(d/m[1]).read_text(encoding='utf-8-sig')
    return '<script>\n'+code.replace('</script>',r'<\/script>')+'\n</script>'
html=re.sub(r'<script src="([^"]+)"></script>',inline,html)
html+='\n<!--\n'+(d/'THREE-LICENSE.txt').read_text()+'\n-->'
(d.parent/'无人机巡检.html').write_text(html,encoding='utf8')
