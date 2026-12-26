"""SQLite mission store for the V2 ground station (thread-safe, WAL)."""
from __future__ import annotations

import json
import sqlite3
import threading
import time
from pathlib import Path
from typing import Optional

SCHEMA = """
CREATE TABLE IF NOT EXISTS missions (
  id TEXT PRIMARY KEY, name TEXT, source TEXT, provider TEXT, status TEXT, state TEXT,
  created_at REAL, started_at REAL, ended_at REAL, vehicle_id TEXT, frame_id TEXT,
  origin_json TEXT, meta_json TEXT, stats_json TEXT, truth_json TEXT
);
CREATE TABLE IF NOT EXISTS frames (
  mission_id TEXT, seq INTEGER, vehicle_id TEXT, t REAL, data_type TEXT,
  header_json TEXT, payload BLOB
);
CREATE INDEX IF NOT EXISTS frames_mission ON frames(mission_id);
CREATE TABLE IF NOT EXISTS telemetry (mission_id TEXT, t REAL, json TEXT);
CREATE INDEX IF NOT EXISTS telem_mission ON telemetry(mission_id, t);
CREATE TABLE IF NOT EXISTS events (mission_id TEXT, t REAL, kind TEXT, json TEXT);
CREATE INDEX IF NOT EXISTS events_mission ON events(mission_id, t);
CREATE TABLE IF NOT EXISTS samples (mission_id TEXT, kind TEXT, t REAL, json TEXT);
CREATE INDEX IF NOT EXISTS samples_mission ON samples(mission_id, kind, t);
"""

MISSION_COLUMNS = ("id", "name", "source", "provider", "status", "state", "created_at", "started_at", "ended_at",
                   "vehicle_id", "frame_id", "origin_json", "meta_json", "stats_json", "truth_json")


def _loads(s, default):
    try:
        return json.loads(s) if s else default
    except (TypeError, ValueError):
        return default


class Store:
    def __init__(self, path, legacy_missions_dir: Optional[Path] = None):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.legacy_dir = Path(legacy_missions_dir) if legacy_missions_dir else None
        self.lock = threading.RLock()
        self.db = sqlite3.connect(str(self.path), check_same_thread=False)
        self.db.execute("PRAGMA journal_mode=WAL")
        self.db.execute("PRAGMA busy_timeout=8000")
        self.db.execute("PRAGMA synchronous=NORMAL")
        self.db.executescript(SCHEMA)
        self.db.commit()

    def close(self):
        with self.lock:
            self.db.close()

    # ---------------------------------------------------------------- missions
    def upsert_mission(self, mid: str, **fields):
        for k in ("origin", "meta", "stats", "truth"):
            if k in fields:
                fields[k + "_json"] = fields.pop(k)
        fields = {k: v for k, v in fields.items() if k in MISSION_COLUMNS}
        with self.lock:
            cur = self.db.execute("SELECT 1 FROM missions WHERE id=?", (mid,)).fetchone()
            if cur is None:
                fields.setdefault("created_at", time.time())
                cols = ["id"] + list(fields)
                self.db.execute(f"INSERT INTO missions ({','.join(cols)}) VALUES ({','.join('?' * len(cols))})",
                                [mid] + [self._enc(fields[c]) for c in fields])
            elif fields:
                self.db.execute(f"UPDATE missions SET {','.join(c + '=?' for c in fields)} WHERE id=?",
                                [self._enc(v) for v in fields.values()] + [mid])
            self.db.commit()

    @staticmethod
    def _enc(v):
        if isinstance(v, (dict, list)):
            return json.dumps(v, ensure_ascii=False)
        return v

    def get_mission(self, mid: str):
        with self.lock:
            row = self.db.execute(f"SELECT {','.join(MISSION_COLUMNS)} FROM missions WHERE id=?", (mid,)).fetchone()
        return self._mission(row) if row else None

    def delete_mission(self, mid: str):
        with self.lock:
            for table in ("frames", "telemetry", "events", "samples"):
                self.db.execute(f"DELETE FROM {table} WHERE mission_id=?", (mid,))
            self.db.execute("DELETE FROM missions WHERE id=?", (mid,))
            self.db.commit()

    def list_missions(self):
        with self.lock:
            rows = self.db.execute(f"SELECT {','.join(MISSION_COLUMNS)} FROM missions ORDER BY created_at DESC").fetchall()
        return [self._mission(r) for r in rows]

    @staticmethod
    def _mission(row):
        m = dict(zip(MISSION_COLUMNS, row))
        for k in ("origin_json", "meta_json", "stats_json", "truth_json"):
            m[k[:-5]] = _loads(m.pop(k), None)
        return m

    # ------------------------------------------------------------------ frames
    def insert_frame(self, mid: str, header: dict, payload: bytes):
        with self.lock:
            self.db.execute("INSERT INTO frames (mission_id, seq, vehicle_id, t, data_type, header_json, payload) VALUES (?,?,?,?,?,?,?)",
                            (mid, int(header["sequence"]), header["vehicle_id"], float(header["timestamp"]), header["data_type"],
                             json.dumps(header, ensure_ascii=False, separators=(",", ":")), sqlite3.Binary(payload)))

    def commit(self):
        with self.lock:
            self.db.commit()

    def count_frames(self, mid: str):
        with self.lock:
            return self.db.execute("SELECT COUNT(*) FROM frames WHERE mission_id=?", (mid,)).fetchone()[0]

    def frames(self, mid: str, after_row: int = 0, limit: Optional[int] = None):
        q = "SELECT rowid, header_json, payload FROM frames WHERE mission_id=? AND rowid>? ORDER BY rowid"
        if limit:
            q += f" LIMIT {int(limit)}"
        with self.lock:
            return [(r, _loads(h, {}), bytes(p)) for r, h, p in self.db.execute(q, (mid, after_row)).fetchall()]

    def frame_stats(self, mid: str):
        with self.lock:
            rows = self.db.execute("SELECT vehicle_id, data_type, COUNT(*), MIN(seq), MAX(seq) FROM frames WHERE mission_id=? GROUP BY vehicle_id, data_type", (mid,)).fetchall()
        return [dict(vehicle_id=v, data_type=d, frames=int(n), min_seq=int(a), max_seq=int(b), gaps=int(b - a + 1 - n)) for v, d, n, a, b in rows]

    # ------------------------------------------------------- telemetry / events
    def add_telemetry(self, mid: str, t: float, data: dict):
        with self.lock:
            self.db.execute("INSERT INTO telemetry (mission_id, t, json) VALUES (?,?,?)", (mid, t, json.dumps(data, ensure_ascii=False)))

    def telemetry(self, mid: str, after_t: float = -1.0, limit: int = 5000):
        with self.lock:
            rows = self.db.execute("SELECT t, json FROM telemetry WHERE mission_id=? AND t>? ORDER BY t LIMIT ?", (mid, after_t, limit)).fetchall()
        return [(t, _loads(j, {})) for t, j in rows]

    def add_event(self, mid: str, t: float, kind: str, data: dict):
        with self.lock:
            self.db.execute("INSERT INTO events (mission_id, t, kind, json) VALUES (?,?,?,?)", (mid, t, kind, json.dumps(data, ensure_ascii=False)))

    def events(self, mid: str):
        with self.lock:
            rows = self.db.execute("SELECT t, kind, json FROM events WHERE mission_id=? ORDER BY t", (mid,)).fetchall()
        out = []
        for t, k, j in rows:
            d = dict(_loads(j, {}))
            d.setdefault("t", t)
            d.setdefault("kind", k)
            out.append(d)
        return out

    def add_sample(self, mid: str, kind: str, t: float, data: dict):
        with self.lock:
            self.db.execute("INSERT INTO samples (mission_id, kind, t, json) VALUES (?,?,?,?)", (mid, kind, t, json.dumps(data, ensure_ascii=False)))

    def samples(self, mid: str, kind: str):
        with self.lock:
            rows = self.db.execute("SELECT t, json FROM samples WHERE mission_id=? AND kind=? ORDER BY t", (mid, kind)).fetchall()
        return [(t, _loads(j, {})) for t, j in rows]
