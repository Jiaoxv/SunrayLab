import numpy as np, csv

base = '/mnt/c/Users/111/Doubao/chats/2026-12-22/new-chat-1/Sunray-Next/residential/station/results/'

for run in ['fleet-APRkVBB1']:
    d = base + run
    # instrument.csv: find header
    with open(d + '/instrument.csv') as fh:
        r = csv.reader(fh)
        rows = list(r)
    print('=== header ===')
    print(rows[0])
    print('=== first rows ===')
    for rr in rows[1:6]:
        print(rr)
