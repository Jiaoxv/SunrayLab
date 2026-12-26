"""Collect the fixed P0 SITL scenario matrix without changing any result."""
import csv
import json
import sys
from pathlib import Path

SCENARIOS = ('zero', 'neighbor', 'crosswind_neg', 'crosswind_pos')


def collect(root):
    rows = []
    for scenario in SCENARIOS:
        marker = root/f'{scenario}.path'
        if not marker.is_file():
            continue
        run = Path(marker.read_text().strip())
        multi = json.loads((run/'inspection'/'multi.json').read_text())
        check = json.loads((run/'inspection'/'check.json').read_text())
        rows.append({
            'scenario':scenario,
            'run':multi['run'],
            'wind_xy':multi['wind'],
            'expected':multi['expected'],
            'localized':multi['found'],
            'matches':multi['matches'],
            'missed':multi['missed'],
            'false_positives':multi['false_positives'],
            'false_alarms':multi['false_alarms'],
            'errors_m':multi['errors'],
            'review_durations_s':multi['review_durations_s'],
            'review_mean_s':multi['review_mean_s'],
            'patrol_passed':multi['patrol'],
            'passed':multi['passed'],
            'frames':check['frames'],
            'duration_s':check['duration'],
            'result_path':str(run/'inspection'),
        })
    result = {'scenario_count':len(rows), 'passed_count':sum(r['passed'] for r in rows), 'rows':rows}
    (root/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    if rows:
        with (root/'summary.csv').open('w',newline='') as stream:
            fields = ('scenario','run','wind_xy','expected','localized','matches','missed',
                'false_positives','false_alarms','errors_m','review_durations_s','review_mean_s',
                'patrol_passed','passed','frames','duration_s')
            writer = csv.DictWriter(stream,fieldnames=fields)
            writer.writeheader()
            for row in rows:
                writer.writerow({key:json.dumps(row[key],ensure_ascii=False) if isinstance(row[key],(list,dict)) else row[key] for key in fields})
    print(json.dumps(result,ensure_ascii=False,indent=2))
    return result


if __name__ == '__main__':
    collect(Path(sys.argv[1]))
