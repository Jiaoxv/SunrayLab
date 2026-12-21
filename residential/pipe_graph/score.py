"""Post-run scoring ONLY for the west/east facades of the residential simulation."""
import argparse
import json
from pathlib import Path
import re

import numpy as np
from scipy.optimize import linear_sum_assignment


def _risers(layout, prefix):
    """Merge collinear riser pieces but retain their complete extent."""
    edges = {}
    for edge in layout["edges"]:
        label = re.fullmatch(r"("+prefix+r"\d+)Rise\d+", edge["id"])
        if label:
            edges.setdefault(label[1], []).append(edge)
    targets = []
    for key, parts in sorted(edges.items()):
        low = min(p["a"][2] for p in parts)
        high = max(p["b"][2] for p in parts)
        targets.append(dict(id=key, xyz=[*parts[0]["a"][:2], low],
                            radius=parts[0]["radius"], top=high, length=high-low))
    if not targets:
        raise ValueError("No risers on the requested facade")
    return targets


def _match(cost, gate):
    if not cost.size:
        return {}
    i, j = linear_sum_assignment(np.where(cost <= gate, cost, 1e6))
    return {int(a): int(b) for a, b in zip(i, j) if cost[a, b] <= gate}


def _gaps(spans, low, high):
    """Complement of the clipped support, in local heights, for review only."""
    gaps = []
    cursor = low
    for a, b in sorted(spans):
        if b <= cursor or a >= high:
            continue
        if a > cursor:
            gaps.append([cursor, a])
        cursor = min(high, max(cursor, b))
    if cursor < high:
        gaps.append([cursor, high])
    return gaps


def assess(data, reference, layout, pad=None):
    poses = np.asarray(data["poses"], dtype=float)
    if not len(poses) or not np.isfinite(poses).all():
        raise ValueError("Missing or invalid positions")
    t = poses[:, 0]
    if not np.isfinite(reference[:, :4]).all() or not (np.diff(reference[:, 0]) > 0).all():
        raise ValueError("Invalid reference")
    if t[0] < reference[0, 0] or t[-1] > reference[-1, 0] or not (np.diff(t) > 0).all():
        raise ValueError("Timestamps outside reference or not increasing")
    truth = np.column_stack([np.interp(t, reference[:, 0], c) for c in reference[:, 1:4].T])
    if pad is None:
        if abs(reference[0, 1]) < .1:
            raise ValueError("Local reference requires pad.json alongside reference.csv")
        pad = dict(side="west", origin=[0., 0., 0.], yaw=0.)
    side = pad["side"]
    if side not in ("west", "east"):
        raise ValueError("Unsupported facade for scoring: "+side)
    prefix = "W" if side == "west" else "E"
    sign = 1 if side == "west" else -1
    if not np.isclose(np.cos(pad["yaw"]), sign):
        raise ValueError("Expected the pad to face the selected wall")
    ox, oy, oz = pad["origin"]
    wall_x = next(e["b"][0] for e in layout["edges"] if e["id"] == prefix+"0Tap0")
    truth[:, 0] += sign*(ox-wall_x)
    truth[:, 2] += oz
    # One translation set from the first accepted timestamp, no path alignment.
    offset = np.array([0., truth[0, 1], 0.])
    error = np.linalg.norm(poses[:, 1:4]+offset-truth, axis=1)
    targets = _risers(layout, prefix)
    positions = np.asarray([item["xyz"] for item in targets], dtype=float)
    positions[:, 0] = (positions[:, 0]-wall_x)*sign
    positions[:, 1] = (positions[:, 1]-oy)*sign-offset[1]
    axes = [a for a in data["axes"] if a["direction"] == "vertical"]
    centers = np.array([[a["x"], a["cross"]] for a in axes]).reshape(-1, 2)
    distance = np.linalg.norm(positions[:, None, :2]-centers, axis=2)
    for i, target in enumerate(targets):
        for j, axis in enumerate(axes):
            if not any(b > positions[i, 2] and a < target["top"] for a, b in axis["spans"]):
                distance[i, j] = np.inf
    matches = _match(distance, .10)
    tees = [a for a in data["candidates"] if a["kind"] == "tee" and "up" in a["arms"]]
    tee_pos = np.array([a["xyz"] for a in tees]).reshape(-1, 3)
    tee_matches = _match(np.linalg.norm(positions[:, None]-tee_pos, axis=2), .10)
    for i, target in enumerate(targets):
        x, y, z = positions[i].tolist()
        target.update(xyz=[x, y, z], axis=None, observed_m=0., tee=False,
                      gaps=[[z, target["top"]]])
        if i not in matches:
            continue
        axis = axes[matches[i]]
        target["gaps"] = _gaps(axis["spans"], z, target["top"])
        length = target["length"] - sum(b-a for a, b in target["gaps"])
        matched_tee = i in tee_matches and tees[tee_matches[i]]["vertical"] == axis["id"]
        target.update(axis=axis["id"], observed_m=round(length, 5), tee=matched_tee,
                      axis_error_m=float(distance[i, matches[i]]),
                      radius_error_m=abs(axis["radius"]-target["radius"]))
    length = sum(m["length"] for m in targets)
    seen = sum(m["observed_m"] for m in targets)
    return dict(run=data["run"], side=side, before_s=data.get("before_s"),
                frames=data["frames"], registered=len(t),
                y_translation_m=float(offset[1]), rmse_m=float(np.sqrt(np.mean(error**2))),
                peak_error_m=float(error.max()), risers=targets,
                risers_matched=len(matches), tee_matches=sum(m["tee"] for m in targets),
                up_tees=len(tees), supported_m=round(seen, 5), total_m=round(length, 5),
                support_ratio=seen/length)


def score(graph_path, reference, layout):
    pad = reference.with_name("pad.json")
    return assess(json.loads(graph_path.read_text(encoding="utf8")),
                  np.loadtxt(reference, delimiter=",", skiprows=1, ndmin=2),
                  json.loads(layout.read_text(encoding="utf8")),
                  json.loads(pad.read_text(encoding="utf8")) if pad.exists() else None)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("graph", type=Path)
    cli.add_argument("reference", type=Path)
    cli.add_argument("layout", type=Path)
    cli.add_argument("output", type=Path)
    args = cli.parse_args()
    report = score(args.graph, args.reference, args.layout)
    with args.output.open("x", encoding="utf8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2, allow_nan=False)
    print(report["run"], report["side"], "risers", report["risers_matched"], "tee matches",
          report["tee_matches"], "observed %.2f%%" % (100*report["support_ratio"]),
          "position RMSE %.3f m" % report["rmse_m"])


if __name__ == "__main__":
    main()
