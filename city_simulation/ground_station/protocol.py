"""LyonCity_V2 ground-station wire protocol (version 1).

Every message on ``/ws/v1/ingest`` and ``/ws/v1/live`` is a *frame*::

    [uint32 LE json_len][JSON header, UTF-8, space-padded to a 4-byte multiple][payload bytes]

The JSON header always carries the envelope fields below; the payload layout
depends on ``data_type`` / ``encoding`` (see PAYLOADS).  Text (non-binary)
WebSocket messages are control messages (``{"type":"control",...}``) or
server notices (``ack``, ``meta``, ``end``, ``error``).

Envelope fields (required unless noted):

    protocol_version  int      1
    mission_id        str
    vehicle_id        str
    sequence          int      per (mission, vehicle, data_type), starts at 0, +1 per frame
    timestamp         float    seconds, ROS time (sim time for SITL); see time_sync
    frame_id          str      coordinate frame of geometric payload, e.g. "map" (see COORDINATE_SYSTEM.md)
    data_type         str      one of DATA_TYPES
    encoding          str      one of PAYLOADS[data_type]
    time_sync         object   optional {"clock":"ros|sim|wall","sent_wall":epoch_s}

Invalid values are represented by NaN (float32/64 payloads) or null (JSON), never by 0 or -1.
Byte order is little-endian everywhere.
"""
from __future__ import annotations

import json
import struct
from typing import Tuple

PROTOCOL_VERSION = 1
HEADER_PAD = 4
MAX_JSON = 64 * 1024
MAX_PAYLOAD = 64 * 1024 * 1024

# data_type -> allowed encodings -> description of the payload bytes
DATA_TYPES = {
    "telemetry": {"json": "JSON object, see TELEMETRY_FIELDS"},
    "pose": {"f32x8": "float32[8] = t, x, y, z, qx, qy, qz, qw (map frame, metres, quaternion x,y,z,w)"},
    "pointcloud": {
        "xyz": "float32[n*3] little-endian, metres in frame_id",
        "xyzrgb": "float32[n*3] + uint8[n*3]",
        "xyzrgba": "float32[n*3] + uint8[n*4] (alpha byte carries sensor id in the Sunray-Next archive)",
        "sunray-incremental": "float32[n*3] + uint8[n*4] + uint32[nf*3] (legacy archive body, header carries n/nf/count)",
    },
    "rgbd": {"jpeg+depth16": "uint32 rgb_len, rgb_len bytes JPEG (BGR24 content), uint16[w*h] depth in mm (0 = invalid)"},
    "image": {"jpeg": "JPEG bytes"},
    "depth": {"depth16": "uint16[w*h] depth in mm, row-major, 0 = invalid"},
    "gas": {"json": "see GAS_FIELDS"},
    "wind": {"json": "see GAS_FIELDS"},
    "slam": {"json": "see SLAM_FIELDS"},
    "pipeline": {"json": "measured pipe segments, see PIPELINE_FIELDS"},
    "leak": {"json": "estimates from the search algorithm only, see LEAK_FIELDS"},
    "defect": {"json": "see DEFECT_FIELDS"},
    "event": {"json": "see EVENT_FIELDS"},
    "surface_patch": {"json": "facade coverage quads, see SURFACE_FIELDS"},
    "mission_state": {"json": "see MISSION_STATE_FIELDS"},
}

# ---- JSON payload schemas (documented here and mirrored in docs/WEBSOCKET_PROTOCOL.md) ----
TELEMETRY_FIELDS = {
    "position": "[x,y,z] metres, frame_id (map = local ENU)",
    "quaternion": "[x,y,z,w] body→map, Hamilton convention",
    "yaw_deg": "heading 0..360, optional (derived from quaternion if absent)",
    "velocity": "[vx,vy,vz] m/s in map frame",
    "speed_h": "horizontal speed m/s (optional)",
    "speed_v": "vertical speed m/s (optional)",
    "altitude_agl": "metres above ground (optional)",
    "distance_m": "path length since take-off (optional)",
    "flight_mode": "PX4 mode string, optional",
    "battery": {"voltage_v": "float", "current_a": "float", "remaining": "0..1"},
    "link": {"rtt_ms": "float", "loss_pct": "float"},
    "slam": {"state": "str", "confidence": "0..1", "matches": "int"},
    "state": "mission state name, optional",
}
GAS_FIELDS = {
    "signal": "dimensionless tracer reading (no ppm / %LEL conversion allowed)",
    "unit": "must be 'dimensionless' for the current simulator",
    "position": "[x,y,z] optional",
    "wind": "[wx,wy] m/s optional (wind message)",
    "label": "optional text",
}
SLAM_FIELDS = {"state": "str", "confidence": "0..1", "matches": "int", "points": "int", "lag_ms": "float"}
PIPELINE_FIELDS = {"segments": [{"a": "[x,y,z]", "b": "[x,y,z]", "r": "radius m", "axis": "x|y|z", "observed": "optional list"}]}
LEAK_FIELDS = {"points": [{"position": "[x,y,z]", "confidence": "0..1", "status": "confirmed|candidate|low_confidence", "radius_m": "float"}],
               "wind": "[wx,wy]", "unit": "dimensionless"}
DEFECT_FIELDS = {"id": "str", "position": "[x,y,z]", "kind": "corrosion|crack|valve_damage|other", "confidence": "0..1", "image_seq": "int"}
EVENT_FIELDS = {"kind": "str (takeoff, plan, arrive, turn, found, anomaly, localized, uncertain, landing ...)", "label": "str", "position": "[x,y,z] optional"}
SURFACE_FIELDS = {"quads": "[[building_id, edge, u0, u1, z0, z1], ...]"}
MISSION_STATES = ["pending", "init", "explore", "building_id", "wall_patrol", "pipe_id", "recheck", "return", "finished", "aborted"]
MISSION_STATE_FIELDS = {"state": "one of MISSION_STATES", "target_building": "optional str"}

ENVELOPE_FIELDS = ["protocol_version", "mission_id", "vehicle_id", "sequence", "timestamp", "frame_id", "data_type", "encoding"]


class ProtocolError(ValueError):
    pass


def dumps(obj) -> str:
    return json.dumps(obj, ensure_ascii=False, allow_nan=False, separators=(",", ":"))


def encode_frame(header: dict, payload: bytes = b"") -> bytes:
    """Pack a header + payload into the wire format."""
    bad = [k for k in ENVELOPE_FIELDS if k not in header]
    if bad:
        raise ProtocolError(f"missing envelope fields: {bad}")
    if header.get("protocol_version") != PROTOCOL_VERSION:
        raise ProtocolError(f"unsupported protocol_version {header.get('protocol_version')!r}")
    if header["data_type"] not in DATA_TYPES:
        raise ProtocolError(f"unknown data_type {header['data_type']!r}")
    if header.get("encoding") not in DATA_TYPES[header["data_type"]]:
        raise ProtocolError(f"encoding {header.get('encoding')!r} not valid for {header['data_type']}")
    if not isinstance(payload, (bytes, bytearray, memoryview)):
        raise ProtocolError("payload must be bytes")
    if len(payload) > MAX_PAYLOAD:
        raise ProtocolError("payload too large")
    js = dumps(header).encode("utf-8")
    js += b" " * (-len(js) % HEADER_PAD)
    if len(js) > MAX_JSON:
        raise ProtocolError("header too large")
    return struct.pack("<I", len(js)) + js + bytes(payload)


def decode_frame(buf) -> Tuple[dict, bytes]:
    """Split a received frame into (header, payload). Raises ProtocolError."""
    buf = bytes(buf)
    if len(buf) < 4:
        raise ProtocolError("frame shorter than 4 bytes")
    n = struct.unpack_from("<I", buf, 0)[0]
    if n == 0 or n > MAX_JSON or 4 + n > len(buf):
        raise ProtocolError("bad header length")
    try:
        header = json.loads(buf[4:4 + n].decode("utf-8"))
    except (UnicodeDecodeError, ValueError) as e:
        raise ProtocolError(f"bad header json: {e}")
    if not isinstance(header, dict):
        raise ProtocolError("header must be an object")
    bad = [k for k in ENVELOPE_FIELDS if k not in header]
    if bad:
        raise ProtocolError(f"missing envelope fields: {bad}")
    if header.get("protocol_version") != PROTOCOL_VERSION:
        raise ProtocolError(f"unsupported protocol_version {header.get('protocol_version')!r}")
    if header["data_type"] not in DATA_TYPES:
        raise ProtocolError(f"unknown data_type {header['data_type']!r}")
    if header.get("encoding") not in DATA_TYPES[header["data_type"]]:
        raise ProtocolError(f"encoding {header.get('encoding')!r} not valid for {header['data_type']}")
    for k in ("mission_id", "vehicle_id", "frame_id"):
        if not isinstance(header[k], str) or not header[k]:
            raise ProtocolError(f"{k} must be a non-empty string")
    if not isinstance(header["sequence"], int) or header["sequence"] < 0:
        raise ProtocolError("sequence must be a non-negative integer")
    try:
        header["timestamp"] = float(header["timestamp"])
    except (TypeError, ValueError):
        raise ProtocolError("timestamp must be a number")
    return header, buf[4 + n:]


def validate_payload(header: dict, payload: bytes) -> None:
    """Structural validation of the payload for binary encodings (JSON payloads are parsed on use)."""
    enc, n = header["encoding"], len(payload)
    dt = header["data_type"]
    if enc.startswith("xyz"):
        step = {"xyz": 12, "xyzrgb": 15, "xyzrgba": 16}[enc]
        if n % step:
            raise ProtocolError(f"payload length {n} not a multiple of {step}")
        npts = n // step
        if int(header.get("n", npts)) != npts:
            raise ProtocolError("header n does not match payload")
    elif enc == "sunray-incremental":
        npts, nf = int(header.get("n", -1)), int(header.get("nf", -1))
        if npts < 0 or nf < 0 or n != 16 * npts + 12 * nf:
            raise ProtocolError("sunray-incremental payload length mismatch")
    elif enc == "f32x8":
        if n != 32:
            raise ProtocolError("pose payload must be 32 bytes")
    elif enc == "jpeg+depth16":
        if n < 4:
            raise ProtocolError("rgbd payload too short")
        w, h = int(header.get("width", 0)), int(header.get("height", 0))
        L = struct.unpack_from("<I", payload, 0)[0]
        if w <= 0 or h <= 0 or 4 + L + 2 * w * h != n:
            raise ProtocolError("rgbd payload length mismatch")
    elif enc == "depth16":
        w, h = int(header.get("width", 0)), int(header.get("height", 0))
        if w <= 0 or h <= 0 or 2 * w * h != n:
            raise ProtocolError("depth payload length mismatch")
    elif enc == "jpeg":
        if n < 4 or payload[:2] != b"\xff\xd8":
            raise ProtocolError("image payload is not JPEG")
    elif enc == "json":
        try:
            json.loads(payload.decode("utf-8") if n else "{}")
        except (UnicodeDecodeError, ValueError) as e:
            raise ProtocolError(f"bad json payload: {e}")
