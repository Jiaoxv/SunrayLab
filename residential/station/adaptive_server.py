"""Run a loopback station and build portable replay once the mission stops."""
from server import *
from adaptive_audit import audit
from loop_export import lines_from_color
from loop_report import report
import shutil
def finish(feed,target):
    while not feed.done:time.sleep(.5)
    if feed.error:raise RuntimeError(feed.error)
    time.sleep(3)
    folder=feed.folder
    rep=audit(folder)
    print('audit',rep['integrated'],flush=True)
    feed.details.update(side='adaptive',success=rep['integrated'],segments=lines_from_color(folder))
    feed.write_output(target)
    report(folder,target)
    for name in ['adaptive.json','alerts.json','events.json','flight.csv','error.csv','task.log','reference.csv','fusion.csv']:
        if (folder/name).exists():shutil.copy2(folder/name,target/name)
    for a in feed.details.get('gases',[]):
        shutil.copytree(folder/a['side'],target/a['side'],dirs_exist_ok=True)
if __name__=='__main__':
    feed=Feed(Path(sys.argv[1]).resolve())
    server=uvicorn.Server(uvicorn.Config(app_for(feed),host='127.0.0.1',port=8815))
    def watch():
        try:finish(feed,Path(sys.argv[2]).resolve())
        finally:server.should_exit=True
    threading.Thread(target=watch,daemon=True).start()
    server.run()
