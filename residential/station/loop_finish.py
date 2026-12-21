"""Incrementally build a single global frame from the running flight."""
from loop_export import *
from loop_audit import check
import time,shutil
folder=Path(sys.argv[1])
target=Path(sys.argv[2])
feed=Feed(folder)
while not feed.update():time.sleep(.7)
time.sleep(3)
feed.update()
rep=check(folder)
print('continuous',rep['continuous'],'home',rep['home_xy_m'],flush=True)
feed.details.update(success=rep['continuous'],side='loop',segments=lines_from_color(folder))
feed.write_output(target)
for name in ('audit-loop.json','events.json','score.json','task.log','error.csv','flight.csv'):
    shutil.copy2(folder/name,target/name)
