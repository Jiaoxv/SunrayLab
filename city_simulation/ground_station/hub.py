"""Ingest hub: de-duplication, resume buffers, reconstruction and derived mission state.

The hub is the single writer for a mission.  Every accepted frame is appended to
``MissionState.out`` (an outbound ring buffer) so that any subscriber can resume
with ``after=N`` after a disconnect, exactly like the legacy Sunray-Next feed.
"""
from __future__ import annotations

import base64
import math
import threading
import time
from collections import deque
from typing import Optional

import numpy as np

from .protocol import ProtocolError, decode_frame, validate_payload, MISSION_STATES
from .reconstruction import Reconstructor, ReconstructConfig

RING_BYTES = 256 * 1024 * 1024
PT_COLORS = {0: (140, 140, 142), 1: (220, 225, 232), 2: (255, 180, 20), 3: (90, 220, 160)}


def yaw_from_quat(q):
    x, y, z, w = q
    return (math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))) + 360.0) % 360.0


class MissionState:
    def __init__(self, mid: str, source: str, recon_cfg: Optional[ReconstructConfig] = None, provider: str = "store"):
        self.id = mid
        self.source = source            # live | simulated | replay | simulated_history
        self.provider = provider        # store | lyoncity_file
        self.persist = True             # False while replaying history back to a client (no re-ingest into SQLite)
        self.lock = threading.RLock()
        self.revision = 0
        self.out = []                   # [(bytes_len, kind, data)] in publication order
        self.out_start = 0              # index of out[0]
        self.out_bytes = 0
        self.last_seq: dict[tuple, int] = {}
        self.duplicates = 0
        self.invalid = 0
        self.gaps = 0
        self.accepted = 0
        self.telemetry: dict = {}
        self.telemetry_hist = deque(maxlen=6000)
        self.gas = deque(maxlen=30000)
        self.wind = deque(maxlen=6000)
        self.events: list = []
        self.leaks: list = []
        self.defects: list = []
        self.pipeline: list = []
        self.patches: list = []
        self.images: dict = {}          # kind -> (header, bytes)
        self.state = "init"
        self.done = False
        self.finished_at: Optional[float] = None
        self.recon = Reconstructor(recon_cfg or ReconstructConfig())
        self.cloud_published = 0
        self.last_t: Optional[float] = None
        self.last_t_key: dict = {}
        self.time_backwards = 0
        self.created = time.time()

    # ------------------------------------------------------------- publishing
    def publish(self, kind: str, data, size: Optional[int] = None):
        size = len(data) if size is None else size
        with self.lock:
            self.out.append((kind, data))
            self.out_bytes += size + 64
            while self.out_bytes > RING_BYTES and len(self.out) > 1:
                k, d = self.out.pop(0)
                self.out_start += 1
                self.out_bytes -= (len(d) if isinstance(d, (bytes, bytearray)) else 256) + 64
            return self.out_start + len(self.out) - 1

    def publish_json(self, obj: dict):
        import json
        return self.publish("json", json.dumps(obj, ensure_ascii=False, separators=(",", ":")))

    def publish_cloud(self, header_extra: dict, payload: bytes):
        from .protocol import encode_frame
        h = dict(protocol_version=1, mission_id=self.id, vehicle_id=self.telemetry.get("vehicle_id", "unknown"), sequence=self.cloud_published,
                 timestamp=self.last_t or 0.0, frame_id="map", data_type="pointcloud", encoding="xyzrgb")
        h.update(header_extra)
        self.cloud_published += 1
        return self.publish("bin", encode_frame(h, payload), len(payload))

    def meta(self):
        with self.lock:
            return dict(type="meta", revision=self.revision, mission_id=self.id, source=self.source, provider=self.provider,
                        state=self.state, done=self.done, accepted=self.accepted, duplicates=self.duplicates, invalid=self.invalid, gaps=self.gaps,
                        time_backwards=self.time_backwards, last_seq={"|".join(k): v for k, v in self.last_seq.items()},
                        points=self.recon.n, recon=self.recon.meta(), leaks=len(self.leaks), events=len(self.events), defects=len(self.defects),
                        gas_samples=len(self.gas), finished_at=self.finished_at, server_time=time.time())

    def snapshot(self, force_reset: bool = True):
        """Messages a newly connected client needs: meta + full cloud + latest telemetry (json kind = text)."""
        import json
        msgs = [("json", json.dumps(self.meta(), ensure_ascii=False, separators=(",", ":")))]
        xyz, rgb, cnt, _ = self.recon.to_arrays()
        if len(xyz):
            payload = np.ascontiguousarray(xyz, "<f4").tobytes() + np.ascontiguousarray(rgb, "u1").tobytes()
            msgs.append(("bin", self._cloud_frame(dict(type="cloud", reset=True, count=int(len(xyz)), n=int(len(xyz)), start=0), payload)))
        if self.telemetry:
            msgs.append(("json", json.dumps({"type": "telemetry", "mission_id": self.id, **self.telemetry}, ensure_ascii=False, separators=(",", ":"))))
        return msgs

    def _cloud_frame(self, header_extra, payload):
        from .protocol import encode_frame
        h = dict(protocol_version=1, mission_id=self.id, vehicle_id=self.telemetry.get("vehicle_id", "unknown"), sequence=-1,
                 timestamp=self.last_t or 0.0, frame_id="map", data_type="pointcloud", encoding="xyzrgb")
        h.update(header_extra)
        return encode_frame(h, payload)


class Hub:
    def __init__(self, store, recon_cfg: Optional[ReconstructConfig] = None):
        self.store = store
        self.recon_cfg = recon_cfg or ReconstructConfig()
        self.missions: dict[str, MissionState] = {}
        self.lock = threading.RLock()

    def get(self, mid: str, create_source: Optional[str] = None, provider: str = "store") -> Optional[MissionState]:
        with self.lock:
            ms = self.missions.get(mid)
            if ms is None:
                row = self.store.get_mission(mid)
                if row is None:
                    if create_source is None:
                        return None
                    self.store.upsert_mission(mid, source=create_source, provider=provider, status="recording", state="init")
                    row = self.store.get_mission(mid)
                ms = MissionState(mid, row.get("source") or "live", self.recon_cfg, row.get("provider") or provider)
                ms.state = row.get("state") or "init"
                ms.done = row.get("status") in ("finished", "imported")
                ms.finished_at = row.get("ended_at")
                for ev in self.store.events(mid):
                    ms.events.append(ev)
                for t, d in self.store.samples(mid, "leak"):
                    ms.leaks.append(dict(t=t, **d))
                for t, d in self.store.samples(mid, "defect"):
                    ms.defects.append(dict(t=t, **d))
                self.missions[mid] = ms
            return ms

    def list_missions(self):
        out = []
        for row in self.store.list_missions():
            m = dict(row)
            m["truth"] = None  # never expose truth through the normal API
            ms = self.missions.get(row["id"])
            if ms:
                m["live"] = dict(points=ms.recon.n, accepted=ms.accepted, duplicates=ms.duplicates, state=ms.state)
            out.append(m)
        if self.store.legacy_dir:
            import json as _json
            for p in sorted(self.store.legacy_dir.glob("*.json")):
                try:
                    meta = _json.loads(p.read_text(encoding="utf-8")).get("meta", {})
                except Exception:
                    continue
                if any(m["id"] == meta.get("id") for m in out):
                    continue
                out.append(dict(id=meta.get("id", p.stem), name=meta.get("name"), source="simulated", provider="lyoncity_file", status="imported",
                                state="finished", created_at=None, started_at=None, ended_at=None, vehicle_id="SUNRAY-150", frame_id="map",
                                origin=meta.get("origin"), meta={k: v for k, v in meta.items() if k != "truth"}, stats=meta.get("counts"), truth=None,
                                frames=meta.get("frames"), duration_s=meta.get("duration_s")))
        return out

    # ----------------------------------------------------------------- ingest
    def ingest(self, ms: MissionState, data) -> dict:
        """Process one inbound frame. Returns a small ack dict."""
        try:
            header, payload = decode_frame(data)
            validate_payload(header, payload)
        except ProtocolError as e:
            with ms.lock:
                ms.invalid += 1
            return dict(type="ack", ok=False, error=str(e))
        key = (header["vehicle_id"], header["data_type"])
        with ms.lock:
            last = ms.last_seq.get(key, -1)
            seq = int(header["sequence"])
            if seq <= last:
                ms.duplicates += 1
                return dict(type="ack", ok=True, duplicate=True, sequence=seq, duplicates=ms.duplicates, revision=ms.revision)
            if seq > last + 1:
                ms.gaps += seq - last - 1
            ms.last_seq[key] = seq
            ms.accepted += 1
            t = float(header["timestamp"])
            # time monotonicity is checked per stream (telemetry and clouds may interleave legitimately)
            prev = ms.last_t_key.get(key)
            if prev is not None and t < prev - 1e-6:
                ms.time_backwards += 1
            ms.last_t_key[key] = t
            if ms.last_t is None or t > ms.last_t:
                ms.last_t = t
        self.store.insert_frame(ms.id, header, payload)
        self._dispatch(ms, header, payload)
        with ms.lock:
            ms.revision += 1
            rev = ms.revision
        return dict(type="ack", ok=True, duplicate=False, sequence=seq, accepted=ms.accepted, duplicates=ms.duplicates, gaps=ms.gaps, revision=rev)

    def _dispatch(self, ms: MissionState, h: dict, payload: bytes):
        dt = h["data_type"]
        if dt == "pointcloud":
            self._on_pointcloud(ms, h, payload)
        elif dt in ("rgbd", "image", "depth"):
            with ms.lock:
                ms.images[dt] = (h, payload)
            ms.publish("bin", _envelope(h, payload, type=dt), len(payload))
        else:
            import json
            try:
                obj = json.loads(payload.decode("utf-8") or "{}")
            except (UnicodeDecodeError, ValueError):
                obj = {}
            self._on_json(ms, h, obj)

    def _on_json(self, ms: MissionState, h: dict, obj: dict):
        import json
        t = float(h["timestamp"])
        dt = h["data_type"]
        base = dict(type=dt, mission_id=ms.id, t=t, vehicle_id=h["vehicle_id"], frame_id=h["frame_id"])
        if dt == "telemetry":
            tel = dict(obj)
            tel.update(t=t, vehicle_id=h["vehicle_id"], frame_id=h["frame_id"])
            if "quaternion" in tel and "yaw_deg" not in tel:
                try:
                    tel["yaw_deg"] = round(yaw_from_quat(tel["quaternion"]), 1)
                except Exception:
                    pass
            with ms.lock:
                ms.telemetry = tel
                ms.telemetry_hist.append((t, tel))
                if tel.get("state"):
                    ms.state = tel["state"]
            if ms.persist:
                self.store.add_telemetry(ms.id, t, tel)
            ms.publish_json(dict(base, **{k: v for k, v in tel.items() if k not in ("t", "vehicle_id", "frame_id")}))
        elif dt == "gas":
            with ms.lock:
                ms.gas.append((t, obj.get("signal"), obj.get("position")))
            if ms.persist:
                self.store.add_sample(ms.id, "gas", t, obj)
            ms.publish_json(dict(base, signal=obj.get("signal"), position=obj.get("position"), unit=obj.get("unit", "dimensionless"), label=obj.get("label")))
        elif dt == "wind":
            with ms.lock:
                ms.wind.append((t, obj.get("wind")))
            ms.publish_json(dict(base, wind=obj.get("wind")))
        elif dt == "leak":
            pts = obj.get("points", [])
            with ms.lock:
                ms.leaks = [dict(p, t=t) for p in pts]
            for p in pts:
                if ms.persist:
                    self.store.add_sample(ms.id, "leak", t, p)
            ms.publish_json(dict(base, points=pts, wind=obj.get("wind"), unit=obj.get("unit", "dimensionless")))
        elif dt == "defect":
            with ms.lock:
                ms.defects.append(dict(obj, t=t))
            if ms.persist:
                self.store.add_sample(ms.id, "defect", t, obj)
            ms.publish_json(dict(base, **{k: v for k, v in obj.items() if k != "type"}))
        elif dt == "pipeline":
            segs = obj.get("segments", [])
            with ms.lock:
                ms.pipeline = segs
            ms.publish_json(dict(base, segments=segs))
        elif dt == "surface_patch":
            q = obj.get("quads", [])
            with ms.lock:
                ms.patches.extend(q)
            ms.publish_json(dict(base, quads=q))
        elif dt == "event":
            ev = dict(obj, t=t)
            with ms.lock:
                ms.events.append(ev)
            if ms.persist:
                self.store.add_event(ms.id, t, obj.get("kind", "event"), obj)
            ms.publish_json(dict(base, **{k: v for k, v in obj.items() if k != "type"}))
        elif dt == "mission_state":
            st = obj.get("state")
            if st in MISSION_STATES:
                with ms.lock:
                    ms.state = st
                if ms.persist:
                    self.store.upsert_mission(ms.id, state=st)
            ms.publish_json(dict(base, state=st, target_building=obj.get("target_building")))
        elif dt == "slam":
            with ms.lock:
                ms.telemetry["slam"] = obj
            ms.publish_json(dict(base, **obj))

    def _on_pointcloud(self, ms: MissionState, h: dict, payload: bytes):
        enc = h["encoding"]
        if enc == "sunray-incremental":
            # legacy archive body: pass through untouched (points + rgba + triangles)
            ms.publish("bin", _envelope(h, payload, type="cloud", reset=False), len(payload))
            return
        n = len(payload) // (12 if enc == "xyz" else 15 if enc == "xyzrgb" else 16)
        xyz = np.frombuffer(payload, "<f4", n * 3).reshape(n, 3).astype(np.float32)
        if enc == "xyz":
            rgb = np.zeros((n, 3), np.uint8)
        elif enc == "xyzrgb":
            rgb = np.frombuffer(payload, "u1", n * 3, offset=n * 12).reshape(n, 3).copy()
        else:
            rgb = np.frombuffer(payload, "u1", n * 4, offset=n * 12).reshape(n, 4)[:, :3].copy()
        pos = ms.telemetry.get("position")
        new_idx, reset = ms.recon.integrate(xyz, rgb, int(h["sequence"]), float(h["timestamp"]), sensor_pos=pos)
        if reset or ms.cloud_published == 0:
            X, C, _, _ = ms.recon.to_arrays()
            if len(X):
                ms.publish_cloud(dict(type="cloud", reset=True, count=int(ms.recon.n), n=int(len(X)), start=0), np.ascontiguousarray(X, "<f4").tobytes() + np.ascontiguousarray(C, "u1").tobytes())
        elif len(new_idx):
            X = ms.recon.xyz[new_idx]; C = ms.recon.rgb[new_idx]
            ms.publish_cloud(dict(type="cloud", reset=False, count=int(ms.recon.n), n=int(len(new_idx)), start=int(new_idx[0])),
                              np.ascontiguousarray(X, "<f4").tobytes() + np.ascontiguousarray(C, "u1").tobytes())

    # ---------------------------------------------------------------- control
    def finish(self, ms: MissionState, success: Optional[bool] = None):
        with ms.lock:
            ms.done = True
            ms.finished_at = time.time()
            ms.state = "finished" if success is not False else "aborted"
            ms.revision += 1
        self.store.upsert_mission(ms.id, status="finished" if success is not False else "aborted", ended_at=ms.finished_at, state=ms.state,
                                  stats=self.stats(ms))
        self.store.commit()
        ms.publish_json(dict(type="end", mission_id=ms.id, done=True, accepted=ms.accepted, duplicates=ms.duplicates, gaps=ms.gaps, success=success))

    def integrity(self, ms: MissionState):
        per = self.store.frame_stats(ms.id)
        total = sum(p["frames"] for p in per)
        mono = True
        return dict(mission_id=ms.id, stored_frames=total, streams=per, duplicates=ms.duplicates, invalid=ms.invalid, gaps=ms.gaps,
                    time_backwards=ms.time_backwards, accepted=ms.accepted, done=ms.done,
                    complete=bool(ms.done and ms.gaps == 0 and ms.time_backwards == 0 and total == ms.accepted),
                    checked_at=time.time())

    def stats(self, ms: MissionState):
        tel = ms.telemetry_hist
        dist = max((v.get("distance_m", 0) or 0) for _, v in tel) if tel else 0
        return dict(points=ms.recon.n, frames=ms.accepted, duration_s=(tel[-1][0] - tel[0][0]) if len(tel) > 1 else 0,
                    distance_m=dist, leaks=len(ms.leaks), defects=len(ms.defects), events=len(ms.events), gas_samples=len(ms.gas))


def _envelope(h: dict, payload: bytes, **extra):
    """Re-wrap an already validated inbound frame for the outbound stream (keeps n/nf/count/width/height)."""
    from .protocol import encode_frame
    return encode_frame(dict(h, **extra), payload)


def b64jpeg(payload: bytes, kind: str) -> Optional[str]:
    """Extract the JPEG part of an image/rgbd payload as a data URL (for JSON consumers)."""
    try:
        if kind == "image":
            return "data:image/jpeg;base64," + base64.b64encode(payload).decode()
        if kind == "rgbd":
            import struct
            L = struct.unpack_from("<I", payload, 0)[0]
            return "data:image/jpeg;base64," + base64.b64encode(payload[4:4 + L]).decode()
    except Exception:
        return None
    return None
