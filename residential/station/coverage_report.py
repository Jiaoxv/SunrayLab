import json,sys
from pathlib import Path

def report(dest,base=None):
    runs=[json.loads((dest/'coverage.json').read_text())]
    if base:runs.append(json.loads((base/'coverage.json').read_text()))
    plans=[e[2] for e in json.loads((dest/'events.json').read_text()) if e[1]=='vertical']
    html=Path(__file__).with_name('web').joinpath('coverage.html').read_text()
    (dest/'Coverage.html').write_text(html.replace('__RUNS__',json.dumps(runs)).replace('__PLANS__',json.dumps(plans)))

if __name__=='__main__':report(*map(Path,sys.argv[1:]))
