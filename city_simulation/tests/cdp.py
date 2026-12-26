"""Minimal Chrome DevTools Protocol helper for headless UI verification.

Uses the local Chrome (or Edge) install with a throwaway user-data-dir and
the `websockets` asyncio client already present in D:/LyonCityTools/venv.
No external Python packages beyond `websockets` are required.
"""
from __future__ import annotations

import asyncio
import base64
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

import websockets

CHROME_CANDIDATES = [
    r"C:\Program Files\Google\Chrome\Application\chrome.exe",
    r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
    r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
]

_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def find_browser() -> str:
    for p in CHROME_CANDIDATES:
        if Path(p).is_file():
            return p
    raise RuntimeError("no Chrome/Edge executable found")


def http_json(url: str, timeout: float = 5.0):
    with _OPENER.open(url, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


class Chrome:
    def __init__(self, port: int = 9229, width: int = 1920, height: int = 1080, extra_args=None):
        self.port = port
        self.width = width
        self.height = height
        self.extra_args = extra_args or []
        self.proc = None
        self.user_dir = None
        self.ws = None
        self._id = 0
        self.events = []

    def start(self):
        self.user_dir = tempfile.mkdtemp(prefix="lyon_cdp_")
        exe = find_browser()
        args = [
            exe, "--headless=new",
            f"--remote-debugging-port={self.port}",
            f"--user-data-dir={self.user_dir}",
            "--no-first-run", "--no-default-browser-check", "--disable-extensions",
            "--disable-background-networking", "--disable-sync", "--mute-audio",
            "--hide-scrollbars", "--ignore-gpu-blocklist", "--enable-webgl",
            "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
            f"--window-size={self.width},{self.height}",
            "about:blank",
        ] + self.extra_args
        self.proc = subprocess.Popen(args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        deadline = time.time() + 25
        last_err = None
        while time.time() < deadline:
            try:
                js = http_json(f"http://127.0.0.1:{self.port}/json/list", timeout=2)
                pages = [t for t in js if t.get("type") == "page"]
                if pages:
                    self.ws_url = pages[0]["webSocketDebuggerUrl"]
                    return self
            except Exception as e:  # noqa: BLE001
                last_err = e
            time.sleep(0.3)
        raise RuntimeError(f"browser did not expose CDP: {last_err}")

    async def connect(self):
        self.ws = await websockets.connect(self.ws_url, max_size=64 * 1024 * 1024)
        await self.send("Page.enable")
        await self.send("Runtime.enable")
        await self.send("Emulation.setDeviceMetricsOverride",
                        {"width": self.width, "height": self.height, "deviceScaleFactor": 1, "mobile": False})
        return self

    async def send(self, method: str, params=None, timeout: float = 30.0):
        self._id += 1
        mid = self._id
        await self.ws.send(json.dumps({"id": mid, "method": method, "params": params or {}}))
        deadline = time.time() + timeout
        while True:
            left = deadline - time.time()
            if left <= 0:
                raise TimeoutError(f"CDP timeout waiting for {method}")
            raw = await asyncio.wait_for(self.ws.recv(), timeout=left)
            msg = json.loads(raw)
            if msg.get("id") == mid:
                if "error" in msg:
                    raise RuntimeError(f"CDP error for {method}: {msg['error']}")
                return msg.get("result", {})
            if "method" in msg:
                self.events.append(msg)
                if len(self.events) > 400:
                    self.events = self.events[-200:]

    async def eval(self, expr: str, await_promise: bool = True, timeout: float = 40.0):
        res = await self.send("Runtime.evaluate", {
            "expression": expr, "returnByValue": True, "awaitPromise": await_promise,
            "userGesture": True,
        }, timeout=timeout)
        if "exceptionDetails" in res:
            raise RuntimeError("JS exception: " + json.dumps(res["exceptionDetails"], ensure_ascii=False)[:800])
        return res.get("result", {}).get("value")

    async def wait_for(self, expr: str, timeout: float = 45.0, interval: float = 0.25):
        deadline = time.time() + timeout
        last = None
        while time.time() < deadline:
            try:
                last = await self.eval(expr, await_promise=False)
                if last:
                    return last
            except Exception as e:  # noqa: BLE001
                last = f"err: {e}"
            await asyncio.sleep(interval)
        raise TimeoutError(f"condition not met: {expr} (last={last!r})")

    async def navigate(self, url: str):
        await self.send("Page.navigate", {"url": url})

    async def screenshot(self, path: str, timeout: float = 90.0):
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        res = await self.send("Page.captureScreenshot", {"format": "png", "captureBeyondViewport": False}, timeout=timeout)
        Path(path).write_bytes(base64.b64decode(res["data"]))
        return path

    async def console_errors(self):
        out = []
        for ev in self.events:
            if ev.get("method") == "Runtime.exceptionThrown":
                out.append(json.dumps(ev.get("params", {}), ensure_ascii=False)[:400])
            elif ev.get("method") == "Runtime.consoleAPICalled" and ev.get("params", {}).get("type") in ("error",):
                args = ev["params"].get("args", [])
                out.append("console.error: " + " ".join(str(a.get("value") or a.get("description") or "") for a in args)[:400])
        return out

    async def close(self):
        try:
            if self.ws is not None:
                await self.ws.close()
        except Exception:  # noqa: BLE001
            pass
        if self.proc is not None:
            try:
                self.proc.terminate()
                self.proc.wait(timeout=6)
            except Exception:  # noqa: BLE001
                try:
                    self.proc.kill()
                except Exception:  # noqa: BLE001
                    pass
        if self.user_dir:
            shutil.rmtree(self.user_dir, ignore_errors=True)
