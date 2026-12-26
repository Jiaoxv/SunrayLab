"""Print failed checks of one or more V2 test reports:  python tests_v2/show.py api_ws [ui ...]"""
import json, sys
from pathlib import Path
R = Path(__file__).resolve().parents[1] / "reports"
for name in sys.argv[1:] or ["api_ws"]:
    p = R / f"test_v2_{name}.json"
    if not p.is_file():
        print(name, "no report"); continue
    r = json.loads(p.read_text(encoding="utf-8"))
    print(f"== {name}: {r['passed']}/{r['total']} ok={r['ok']}")
    for f in r["failed"]:
        print(f"-- {f['name']}\n{f['detail']}")
