"""Run all LyonCity test suites, store logs in logs/ and aggregate reports/test_summary.json."""
from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LOGS = ROOT / "logs"
REPORTS = ROOT / "reports"

SUITES = [
    ("static_data", "test_static_data.py", "test_static_data.log"),
    ("api_ws", "test_api_ws.py", "test_api_ws.log"),
    ("web_ui", "test_web_ui.py", "test_web_ui.log"),
]


def main():
    env = dict(os.environ)
    env["PYTHONIOENCODING"] = "utf-8"
    env["PYTHONUTF8"] = "1"
    summary = {"started_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "python": sys.executable, "suites": []}
    all_ok = True
    for key, script, logname in SUITES:
        t0 = time.time()
        log_path = LOGS / logname
        with open(log_path, "w", encoding="utf-8") as lf:
            proc = subprocess.run([sys.executable, str(ROOT / "tests" / script)], cwd=str(ROOT),
                                  stdout=lf, stderr=subprocess.STDOUT, env=env)
        rep_path = REPORTS / ("test_" + key + ".json")
        rep = json.loads(rep_path.read_text(encoding="utf-8")) if rep_path.is_file() else {}
        entry = {"suite": key, "script": script, "log": "logs/" + logname, "exit_code": proc.returncode,
                 "seconds": round(time.time() - t0, 1), "passed": rep.get("passed"), "total": rep.get("total"),
                 "failed": rep.get("failed", [])}
        summary["suites"].append(entry)
        ok = proc.returncode == 0
        all_ok = all_ok and ok
        print(("[OK]   " if ok else "[FAIL] ") + f"{key}: {entry['passed']}/{entry['total']} passed, {len(entry['failed'])} failed, {entry['seconds']} s -> {log_path}")
        for f in entry["failed"][:8]:
            print("        FAILED: " + f.get("name", "?") + " | " + str(f.get("detail", ""))[:160])
    summary["ok"] = all_ok
    summary["finished_at"] = time.strftime("%Y-%m-%dT%H:%M:%S%z")
    (REPORTS / "test_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")
    print("\nALL SUITES PASSED" if all_ok else "\nSOME TESTS FAILED - see logs/")
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
