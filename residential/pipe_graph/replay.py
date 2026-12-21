"""Read only measurements from legacy and ground-station NPZ files."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .detection import Rejected, archived_cloud
from .mapping import PipeMap


def read_frame(path):
    with np.load(path, allow_pickle=False) as row:
        if "imu" in row:
            # station/live.py stores pre-rotated extrinsics in the body frame.
            t, td = float(row["t"]), float(row["td"])
            q = row["imu"]
            optical = archived_cloud(row["depth"], q)
            scan = Rotation.from_quat(q).apply(row["scan"])
            times = np.array([t, td])
        else:
            # fusion.py has already rotated the lidar scan into the IMU frame.
            times = row["times"]
            t = float(times[0])
            scan = row["scan"]
            optical = archived_cloud(row["depth"], row["rotation"])
        if not np.isfinite(times).all() or np.ptp(times) > .15:
            raise Rejected("unsynchronized")
        return t, scan, optical


def reconstruct(folder, before=None):
    mapper = PipeMap()
    if before is not None and not np.isfinite(before):
        raise ValueError("Invalid cutoff")
    files = sorted(folder.glob("frame_*.npz"))
    if not files:
        raise ValueError("No frame_*.npz files in " + str(folder))
    for path in files:
        if before is not None:
            with np.load(path, allow_pickle=False) as row:
                stamp = float(row["t"] if "imu" in row else row["times"][0])
            if stamp >= before:
                break
        try:
            t, scan, optical = read_frame(path)
        except Rejected as exc:
            mapper.rejected.append(dict(file=path.name, reason=str(exc)))
            continue
        mapper.add(t, scan, optical)
    return dict(run=folder.name, frames=len(mapper.poses)+len(mapper.rejected),
                before_s=before, **mapper.snapshot())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("frames", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--before", type=float, help="Exclusive sensor timestamp in seconds")
    args = parser.parse_args()
    data = reconstruct(args.frames, args.before)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf8") as handle:
        json.dump(data, handle, indent=2, allow_nan=False)
    print(data["run"], "registered", len(data["poses"]), "of", data["frames"],
          "axes", len(data["axes"]), "junction candidates", len(data["candidates"]))
    return 0 if data["axes"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
