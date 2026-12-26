"""Collect every *.path marker in a directory into a summary (dev/ablation use).

Unlike multi_suite.py (fixed frozen scenario names), this globs all markers so it
works for the independent development set and ablation configurations.
"""
import csv, json, sys
from pathlib import Path


def collect(root):
    rows = []
    for marker in sorted(root.glob('*.path')):
        run = Path(marker.read_text().strip())
        mp = run/'inspection'/'multi.json'
        cp = run/'inspection'/'check.json'
        if not mp.is_file():
            continue
        multi = json.loads(mp.read_text())
        check = json.loads(cp.read_text()) if cp.is_file() else {}
        rows.append({
            'scenario': marker.stem,
            'run': multi['run'],
            'wind_xy': multi['wind'],
            'expected': multi['expected'],
            'localized': multi['found'],
            'matches': multi['matches'],
            'missed': multi['missed'],
            'false_positives': multi['false_positives'],
            'false_alarms': multi['false_alarms'],
            'errors_m': multi['errors'],
            'max_error_m': max(multi['errors']) if multi['errors'] else None,
            'review_mean_s': multi['review_mean_s'],
            'patrol_passed': multi['patrol'],
            'passed': multi['passed'],
            'home_xy_m': check.get('home'),
            'duration_s': check.get('duration'),
            'result_path': str(run/'inspection'),
        })
    result = {'scenario_count': len(rows), 'passed_count': sum(r['passed'] for r in rows), 'rows': rows}
    (root/'summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
    if rows:
        fields = ('scenario','run','wind_xy','expected','localized','matches','missed',
            'false_positives','false_alarms','errors_m','max_error_m','review_mean_s',
            'patrol_passed','passed','home_xy_m','duration_s')
        with (root/'summary.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            for row in rows:
                writer.writerow({k: json.dumps(row[k], ensure_ascii=False) if isinstance(row[k], (list, dict)) else row[k] for k in fields})
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return result


if __name__ == '__main__':
    collect(Path(sys.argv[1]))