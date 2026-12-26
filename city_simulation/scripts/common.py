"""Shared paths and small helpers for the Lyon Vaise city-simulation pipeline.

All paths are resolved relative to the city_simulation root so the pipeline can
run from any working directory and from a clean copy of the folder.
"""
from __future__ import annotations

import hashlib
import json
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CONFIGS = ROOT / "configs"
RAW = ROOT / "data" / "raw"
PROCESSED = ROOT / "data" / "processed"
METADATA = ROOT / "data" / "metadata"
REPORTS = ROOT / "reports"
LOGS = ROOT / "logs"
BLENDER = ROOT / "blender"
GAZEBO = ROOT / "gazebo"
WEB = ROOT / "web"
TWIN = ROOT / "digital_twin"
MISSIONS = ROOT / "data" / "missions"
for _p in (CONFIGS, RAW, PROCESSED, METADATA, REPORTS, LOGS, BLENDER, GAZEBO, WEB, TWIN, MISSIONS):
    _p.mkdir(parents=True, exist_ok=True)

USER_AGENT = "lyon-citysim-research/1.0 (local academic simulation; contact: local)"


def load_json(path, default=None):
    path = Path(path)
    if not path.is_file():
        return default
    return json.loads(path.read_text(encoding="utf-8-sig"))


def dump_json(path, obj, indent=1):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(obj, ensure_ascii=False, indent=indent, default=_default)
    path.write_text(text, encoding="utf-8")


def _default(v):
    try:
        import numpy as np
        if isinstance(v, np.ndarray):
            return v.tolist()
        if isinstance(v, (np.floating, np.integer)):
            return v.item()
    except Exception:
        pass
    try:
        return v.tolist()
    except Exception:
        return str(v)


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def now_iso():
    return time.strftime("%Y-%m-%dT%H:%M:%S%z")


def origin_config():
    return load_json(CONFIGS / "origin.json")


def area_config():
    return load_json(CONFIGS / "area.json")


def log_line(log_name, text):
    p = LOGS / log_name
    with open(p, "a", encoding="utf-8") as f:
        f.write(f"[{now_iso()}] {text}\n")
    return p
