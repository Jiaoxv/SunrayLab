"""Import the existing history into the V2 mission store (read-only on the sources).

* Sunray-Next ``Next\\multi2`` – the 567-frame re-fly archive embedded in ``Station.html``
  (gzip+base64 of ``[u32 len][chunk]``), plus trajectory / instrument / events /
  coverage / multi.json.  Algorithm outputs become ``leak`` samples; ``multi.json``
  ``sources`` and ``volume.npz`` ``sources`` go to the truth column only.
* LyonCity ``data/missions/city_patrol_demo.json`` stays file-based (provider
  ``lyoncity_file``) and is replayed through an adapter; nothing is copied.

Run:  python ground_station/legacy_import.py [--multi2 DIR]
"""
from __future__ import annotations

import argparse
import base64
import csv
import gzip
import json
import math
import re
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from ground_station.protocol import encode_frame  # noqa: E402
from ground_station.store import Store  # noqa: E402
from ground_station.hub import yaw_from_quat  # noqa: E402

DEFAULT_MULTI2 = Path(r"C:\Users\111\Doubao\chats\2026-12-22\new-chat-1\Sunray-Next\Next\multi2")
MISSION_ID = "sunray_next_multi2"
FRAME_ID = "sunray_house3_local"


def extract_archive(station_html: Path):
    html = station_html.read_text(encoding="utf-8")
    m = re.search(r'window\.archive="([A-Za-z0-9+/=]+)"', html)
    if not m:
        raise ValueError("window.archive not found in Station.html")
    raw = gzip.decompress(base64.b64decode(m.group(1)))
    chunks, i = [], 0
    while i < len(raw):
        n = struct.unpack_from("<I", raw, i)[0]; i += 4
        chunks.append(raw[i:i + n]); i += n
    return chunks


def read_csv(path: Path):
    with path.open(encoding="utf-8") as f:
        return list(csv.DictReader(f))


def import_sunray(store: Store, multi2: Path, frames_cfg: dict) -> dict:
    chunks = extract_archive(multi2 / "Station.html")
    traj = json.loads((multi2 / "trajectory.json").read_text(encoding="utf-8"))
    events = json.loads((multi2 / "events.json").read_text(encoding="utf-8"))
    multi = json.loads((multi2 / "multi.json").read_text(encoding="utf-8"))
    coverage = json.loads((multi2 / "coverage.json").read_text(encoding="utf-8"))
    check = json.loads((multi2 / "check.json").read_text(encoding="utf-8"))
    instrument = read_csv(multi2 / "instrument.csv")
    fusion = read_csv(multi2 / "fusion.csv")
    anchor = frames_cfg.get("frames", {}).get(FRAME_ID, {}).get("translation_m", [0, 0, 0])
    assert len(chunks) == len(traj) == 567, (len(chunks), len(traj))

    store.upsert_mission(MISSION_ID, name="Sunray-Next 双源复飞（历史仿真记录 multi2）", source="simulated_history", provider="store",
                         status="imported", state="finished", started_at=None, ended_at=None, vehicle_id="SUNRAY-150", frame_id=FRAME_ID,
                         origin=dict(frame_id=FRAME_ID, parent="map", translation_m=anchor, note=frames_cfg.get("frames", {}).get(FRAME_ID, {}).get("note", ""),
                                     local_axes="X right, Y forward/north, Z up (house_3 west-wall local frame), metres"),
                         meta=dict(run=multi.get("run"), asset=check.get("asset"), seed=check.get("seed"), frames=len(chunks), duration_s=check.get("duration"),
                                   path_m=check.get("path"), landed=check.get("landed"), rmse=check.get("rmse"), coverage=coverage.get("groups"),
                                   risers=check.get("risers", {}).get("detected"), note="真实 PX4 SITL 仿真飞行记录（算法 AI 产出），非实飞；气体为无量纲示踪物"))
    leaks = []
    for t, kind, value, pos in events:
        if kind == "localized":
            leaks.append(dict(t=t, position=value.get("point"), wind=value.get("wind"), peak=value.get("value"), status="confirmed",
                              confidence=None, unit="dimensionless", algorithm="Sunray-Next 复飞版搜索算法"))
        store.add_event(MISSION_ID, t, kind, dict(kind=kind, label=kind, value=value if not isinstance(value, float) else round(value, 4), position=pos))
    for lk in leaks:
        store.add_sample(MISSION_ID, "leak", lk["t"], {k: v for k, v in lk.items() if k != "t"})
    for row in instrument:
        try:
            t, s = float(row["t"]), float(row["signal"])
        except (TypeError, ValueError):
            continue
        store.add_sample(MISSION_ID, "gas", t, dict(signal=s, unit="dimensionless", position=[float(row["x"]), float(row["y"]), float(row["z"])]))
    # truth (evaluation only): sources from multi.json + volume.npz, reference trajectory
    truth = dict(note="仿真真值（泄漏源、参考位姿），仅离线评估模式可读，不进入任何普通任务接口",
                 sources=multi.get("sources"), expected=multi.get("expected"), algorithm_points=multi.get("points"), errors_m=multi.get("errors"))
    try:
        import numpy as np
        z = np.load(multi2 / "volume.npz", allow_pickle=False)
        truth["volume"] = dict(shape=list(z["c"].shape), origin=z["origin"].tolist(), h=float(z["h"]), wind=z["wind"].tolist(), sources=z["sources"].tolist(),
                               note="示踪浓度体（无量纲）网格，origin 为网格最小角，h 为格距")
    except Exception as e:  # noqa: BLE001
        truth["volume_error"] = str(e)
    ref = read_csv(multi2 / "reference.csv")
    truth["reference_trajectory"] = [[float(r["t"]), *[float(r[k]) for k in ("x", "y", "z")]] for r in ref[::20]]
    truth["reference_note"] = "仿真参考位姿（每 20 帧抽样），原文件 reference.csv"
    store.upsert_mission(MISSION_ID, truth=truth)

    # frames: archive body verbatim + derived telemetry
    for i, (chunk, tr) in enumerate(zip(chunks, traj)):
        n_json = struct.unpack_from("<I", chunk, 0)[0]
        meta = json.loads(chunk[4:4 + n_json])
        body = chunk[4 + n_json:]
        assert meta["i"] == i == tr["i"], (meta["i"], i)
        t = float(meta["t"])
        h = dict(protocol_version=1, mission_id=MISSION_ID, vehicle_id="SUNRAY-150", sequence=i, timestamp=t, frame_id=FRAME_ID,
                 data_type="pointcloud", encoding="sunray-incremental", n=int(meta["n"]), nf=int(meta["nf"]), count=int(meta["count"]),
                 i=i, dist=meta.get("dist"), leg=meta.get("leg"))
        store.insert_frame(MISSION_ID, h, body)
        q = tr["q"]; vel = tr["velocity"]
        tel = dict(position=tr["p"], quaternion=q, yaw_deg=round(yaw_from_quat(q), 1), velocity=vel, speed_h=round(math.hypot(vel[0], vel[1]), 4),
                   speed_v=round(vel[2], 4), distance_m=tr.get("dist"), slam=dict(state="tracking", matches=tr.get("matches"), revisits=tr.get("revisits"), lag_ms=tr.get("dt")),
                   lidar_points=tr.get("lidar"), valid_depth=tr.get("valid"), color=tr.get("color"))
        store.insert_frame(MISSION_ID, dict(protocol_version=1, mission_id=MISSION_ID, vehicle_id="SUNRAY-150", sequence=i, timestamp=t, frame_id=FRAME_ID,
                                            data_type="telemetry", encoding="json"), json.dumps(tel).encode("utf-8"))
        store.add_telemetry(MISSION_ID, t, tel)
        if meta.get("rgb"):
            rgb = base64.b64decode(meta["rgb"])
            store.insert_frame(MISSION_ID, dict(protocol_version=1, mission_id=MISSION_ID, vehicle_id="SUNRAY-150", sequence=i, timestamp=t, frame_id=FRAME_ID,
                                                data_type="image", encoding="jpeg", width=meta.get("width"), height=meta.get("height")), rgb)
    store.commit()
    n_pts = traj[-1]["count"]; n_faces = traj[-1]["faces"]
    store.upsert_mission(MISSION_ID, stats=dict(points=n_pts, triangles=n_faces, frames=len(chunks), duration_s=traj[-1]["t"] - traj[0]["t"],
                                                distance_m=traj[-1]["dist"], leaks=len(leaks), gas_samples=len(instrument), fusion_rows=len(fusion),
                                                voxel_rgb_m=0.036, voxel_lidar_m=0.083))
    return dict(frames=len(chunks), points=n_pts, triangles=n_faces, events=len(events), leaks=len(leaks), gas_samples=len(instrument), anchor=anchor)


def register_lyoncity(store: Store):
    """Register the file-based LyonCity mission so it appears in the same mission table."""
    p = ROOT / "data" / "missions" / "city_patrol_demo.json"
    if not p.is_file():
        return None
    meta = json.loads(p.read_text(encoding="utf-8"))["meta"]
    if store.get_mission(meta["id"]) is None:
        store.upsert_mission(meta["id"], name=meta.get("name"), source="simulated", provider="lyoncity_file", status="imported", state="finished",
                             vehicle_id="SUNRAY-150", frame_id="map", origin=meta.get("origin"), meta={k: v for k, v in meta.items() if k != "truth"},
                             stats=meta.get("counts"), truth=meta.get("truth"))
    return meta["id"]


def ensure_frames_config():
    cfg_path = ROOT / "configs" / "v2_frames.json"
    cfg = {"frames": {
        "map": {"parent": None, "axes": "x=East, y=North, z=Up", "unit": "metre", "origin": "EPSG:2154 E=840710 N=6521090, alt 170.34 m NGF-IGN69",
                "note": "城市局部 ENU；与 Gazebo world / MAVROS map 坐标系一致，不做额外旋转"},
        FRAME_ID: {"parent": "map", "translation_m": [0.0, 0.0, 0.0], "yaw_deg": 0.0,
                   "note": "Sunray-Next house_3 西墙局部系到城市坐标的锚点为**假定**位置（仅供叠加显示），不是实测配准结果"}}}
    if cfg_path.is_file():
        cfg = json.loads(cfg_path.read_text(encoding="utf-8"))
    else:
        city = ROOT / "data" / "processed" / "city_local.json"
        if city.is_file():
            c = json.loads(city.read_text(encoding="utf-8"))
            b = next((b for b in c["buildings"] if b["id"] == "B07"), None)
            if b:
                cx, cy = b["centroid"][:2]
                cfg["frames"][FRAME_ID] = dict(parent="map", translation_m=[round(cx - 45.0, 2), round(cy - 20.0, 2), 0.0], yaw_deg=0.0,
                                               note="Sunray-Next house_3 西墙局部系到城市坐标的锚点为**假定**位置（B07 质心西侧 45 m，仅供叠加显示），不是实测配准结果")
    cfg_path.parent.mkdir(parents=True, exist_ok=True)
    cfg_path.write_text(json.dumps(cfg, ensure_ascii=False, indent=1), encoding="utf-8")
    return cfg


def import_all(root: Path = ROOT, multi2: Path = DEFAULT_MULTI2, force: bool = False) -> dict:
    root = Path(root)
    (root / "data" / "v2").mkdir(parents=True, exist_ok=True)
    store = Store(root / "data" / "v2" / "missions.sqlite3")
    cfg = ensure_frames_config()
    if force:
        for mid in (MISSION_ID, "city_patrol_demo"):
            if store.get_mission(mid):
                store.delete_mission(mid)
    out = {"lyoncity": register_lyoncity(store), "sunray_next": None}
    if multi2.is_dir() and (multi2 / "Station.html").is_file():
        if store.count_frames(MISSION_ID) == 0:
            out["sunray_next"] = import_sunray(store, multi2, cfg)
        else:
            out["sunray_next"] = dict(skipped="already imported", frames=store.count_frames(MISSION_ID))
    else:
        out["sunray_next"] = dict(error=f"multi2 not found: {multi2}")
    (root / "data" / "v2" / "IMPORT_DONE").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    store.close()
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--multi2", type=Path, default=DEFAULT_MULTI2)
    ap.add_argument("--force", action="store_true", help="drop and re-import the history missions")
    a = ap.parse_args()
    print(json.dumps(import_all(ROOT, a.multi2, a.force), ensure_ascii=False, indent=1))
