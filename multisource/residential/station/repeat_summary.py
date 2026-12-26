"""Aggregate repeated frozen-matrix runs: per-scenario mean / worst / success rate.

Reads a directory whose *.path markers are named <scenario>__rep<k>. Keeps every
success and failure record; never filters. Reports aggregate statistics so a
single lucky run cannot stand in for stability.
"""
import csv, json, sys, re
from pathlib import Path
import numpy as np


def collect(root):
    groups = {}
    for marker in sorted(root.glob('*.path')):
        m = re.match(r'(.+)__rep(\d+)$', marker.stem)
        if not m:
            continue
        scenario, rep = m.group(1), int(m.group(2))
        run = Path(marker.read_text().strip())
        mp = run/'inspection'/'multi.json'
        if not mp.is_file():
            continue
        multi = json.loads(mp.read_text())
        cp = run/'inspection'/'check.json'
        check = json.loads(cp.read_text()) if cp.is_file() else {}
        groups.setdefault(scenario, []).append({
            'rep': rep, 'run': multi['run'], 'expected': multi['expected'],
            'localized': multi['found'], 'matches': multi['matches'],
            'missed': multi['missed'], 'false_positives': multi['false_positives'],
            'false_alarms': multi['false_alarms'], 'errors_m': multi['errors'],
            'max_error_m': max(multi['errors']) if multi['errors'] else None,
            'patrol_passed': multi['patrol'], 'passed': multi['passed'],
            'home_xy_m': check.get('home'), 'duration_s': check.get('duration'),
            'result_path': str(run/'inspection'),
        })
    scenarios = []
    for scenario, runs in groups.items():
        runs.sort(key=lambda r: r['rep'])
        n = len(runs)
        passed = sum(r['passed'] for r in runs)
        allerr = [e for r in runs for e in r['errors_m']]
        worst_max = max((r['max_error_m'] for r in runs if r['max_error_m'] is not None), default=None)
        scenarios.append({
            'scenario': scenario, 'repeats': n, 'passed_count': passed,
            'success_rate': passed / n if n else None,
            'mean_matches': float(np.mean([r['matches'] for r in runs])),
            'mean_missed': float(np.mean([r['missed'] for r in runs])),
            'mean_false_positives': float(np.mean([r['false_positives'] for r in runs])),
            'mean_false_alarms': float(np.mean([r['false_alarms'] for r in runs])),
            'mean_error_m': float(np.mean(allerr)) if allerr else None,
            'worst_error_m': worst_max,
            'worst_home_xy_m': max((r['home_xy_m'] for r in runs if r['home_xy_m'] is not None), default=None),
            'runs': runs,
        })
    total = sum(s['repeats'] for s in scenarios)
    total_passed = sum(s['passed_count'] for s in scenarios)
    result = {'scenario_count': len(scenarios), 'total_runs': total,
              'total_passed': total_passed,
              'overall_success_rate': total_passed / total if total else None,
              'scenarios': scenarios}
    (root/'repeat_summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
    print(json.dumps({k: v for k, v in result.items() if k != 'scenarios'}, ensure_ascii=False, indent=2))
    for s in scenarios:
        print(f"  {s['scenario']}: {s['passed_count']}/{s['repeats']} "
              f"mean_err={s['mean_error_m']} worst_err={s['worst_error_m']} "
              f"worst_home={s['worst_home_xy_m']}")
    return result


if __name__ == '__main__':
    collect(Path(sys.argv[1]))