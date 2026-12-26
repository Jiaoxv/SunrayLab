"""Shared client helpers for the examples (protocol v1 encoder + resilient sender)."""
from __future__ import annotations

import argparse
import asyncio
import json
import random
import struct
import sys
import time
from pathlib import Path

import numpy as np
import websockets

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


class Sender:
    """Connects to /ws/v1/ingest, keeps per-stream sequence numbers, retries with back-off and never reuses a sequence."""

    def __init__(self, url, mission, vehicle="SUNRAY-150", source="simulated"):
        self.url = f"{url}/ws/v1/ingest?mission_id={mission}&vehicle_id={vehicle}&source={source}"
        self.mission, self.vehicle = mission, vehicle
        self.seq: dict[str, int] = {}
        self.ws = None
        self.acked = 0
        self.duplicates = 0

    def frame(self, dt, enc, payload, t, **extra):
        s = self.seq[dt] = self.seq.get(dt, -1) + 1
        h = dict(protocol_version=1, mission_id=self.mission, vehicle_id=self.vehicle, sequence=s, timestamp=float(t), frame_id="map",
                 data_type=dt, encoding=enc, **extra)
        from ground_station.protocol import encode_frame
        return encode_frame(h, payload)

    async def connect(self):
        for attempt in range(20):
            try:
                self.ws = await websockets.connect(self.url, max_size=None)
                ready = json.loads(await self.ws.recv())
                assert ready.get("type") == "ready", ready
                return
            except (OSError, websockets.WebSocketException):
                await asyncio.sleep(min(2.0, 0.25 * 2 ** attempt))
        raise RuntimeError("ground station unreachable: " + self.url)

    async def send(self, data: bytes):
        await self.ws.send(data)
        ack = json.loads(await asyncio.wait_for(self.ws.recv(), 10))
        if ack.get("duplicate"):
            self.duplicates += 1
        elif ack.get("ok"):
            self.acked += 1
        return ack

    async def finish(self, success=True):
        await self.ws.send(json.dumps(dict(type="control", action="finish", success=success)))
        return json.loads(await self.ws.recv())

    async def close(self):
        await self.ws.close()


def base_parser(description):
    ap = argparse.ArgumentParser(description=description)
    ap.add_argument("--url", default="http://127.0.0.1:8830", help="ground station base url")
    ap.add_argument("--mission", default="mission_demo")
    ap.add_argument("--vehicle", default="SUNRAY-150")
    ap.add_argument("--source", default="simulated", choices=["live", "simulated", "replay"])
    ap.add_argument("--hz", type=float, default=10.0)
    ap.add_argument("--duration", type=float, default=30.0)
    ap.add_argument("--seed", type=int, default=7)
    return ap


def flight_path(t, radius=40.0, height=12.0, speed=0.08):
    """A deterministic circular path around the city origin (synthetic, for interface tests only)."""
    a = t * speed
    return [radius * np.cos(a), radius * np.sin(a), height + 1.5 * np.sin(0.7 * a)], -a + np.pi / 2  # yaw
