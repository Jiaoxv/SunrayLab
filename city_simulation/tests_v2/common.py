"""Shared helpers for the V2 test suites (server on a free port, JSON/WS helpers, simple check log)."""
from __future__ import annotations

import json
import socket, sqlite3, tempfile
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PY = sys.executable
_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


class Server:
    def __init__(self, port=None, log="logs/test_v2_server.log"):
        self.port = port or free_port()
        self.log = ROOT / log
        self.proc = None

    def start(self):
        self.tmp = tempfile.TemporaryDirectory()
        db = Path(self.tmp.name) / 'test.sqlite3'
        src = sqlite3.connect((ROOT/'data/v2/missions.sqlite3').as_uri()+'?mode=ro', uri=True)
        dst = sqlite3.connect(db)
        src.backup(dst)
        src.close()
        dst.close()
        self.db = db
        self.proc = subprocess.Popen([PY, str(ROOT / "ground_station" / "server.py"), "--db", str(db), "--port", str(self.port)],
                                     cwd=str(ROOT), stdout=open(self.log, "w", encoding="utf-8"), stderr=subprocess.STDOUT)
        t0 = time.time()
        while time.time() - t0 < 40:
            try:
                if get(f"http://127.0.0.1:{self.port}/api/v1/health")[1].get("ok"):
                    return self
            except Exception:
                pass
            if self.proc.poll() is not None:
                raise RuntimeError("server exited: " + self.log.read_text(encoding="utf-8")[-2000:])
            time.sleep(0.3)
        raise RuntimeError("server did not start")

    def stop(self):
        if self.proc:
            self.proc.terminate()
            try:
                self.proc.wait(8)
            except Exception:
                self.proc.kill()
                self.proc.wait()
            for i in range(30):
                try:
                    self.tmp.cleanup()
                    break
                except OSError:
                    if i==29: raise
                    time.sleep(.2)

    @property
    def base(self):
        return f"http://127.0.0.1:{self.port}"


def request(url, method="GET", body=None, timeout=30, raw=False):
    data = None
    headers = {}
    if body is not None:
        data = body if isinstance(body, bytes) else json.dumps(body).encode("utf-8")
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, method=method, headers=headers)
    try:
        with _OPENER.open(req, timeout=timeout) as r:
            payload = r.read()
            return r.status, (payload if raw else (json.loads(payload.decode("utf-8")) if payload and payload[:1] in (b"{", b"[") else payload.decode("utf-8", "replace")))
    except urllib.error.HTTPError as e:
        payload = e.read()
        if raw:
            return e.code, payload
        try:
            return e.code, json.loads(payload.decode("utf-8"))
        except Exception:
            return e.code, payload.decode("utf-8", "replace")


def get(url, **kw):
    return request(url, "GET", **kw)


def post(url, body=None, **kw):
    return request(url, "POST", body if body is not None else {}, **kw)


class Checks:
    def __init__(self, name):
        self.name = name
        self.passed = 0
        self.failed = []

    def check(self, cond, name, detail=""):
        cond = bool(cond)
        print(("PASS " if cond else "FAIL ") + name + ((" | " + str(detail)[:200]) if (detail and not cond) else ""))
        if cond:
            self.passed += 1
        else:
            self.failed.append(dict(name=name, detail=str(detail)[:1600]))
        return bool(cond)

    def report(self, extra=None):
        rep = dict(suite=self.name, passed=self.passed, total=self.passed + len(self.failed), failed=self.failed, ok=not self.failed,
                   finished_at=time.strftime("%Y-%m-%dT%H:%M:%S%z"))
        if extra:
            rep.update(extra)
        (ROOT / "reports" / f"test_v2_{self.name}.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"[{self.name}] {self.passed}/{rep['total']} passed" + ("" if not self.failed else f"  FAILED: {[f['name'] for f in self.failed]}"))
        return rep["ok"]
