"""Send synthetic LiDAR-style point clouds (binary xyzrgb) to the ground station. SYNTHETIC data — interface test only.

    python examples/send_pointcloud.py --mission mission_demo --hz 5 --points 20000 --duration 20

Each frame is float32[n*3] + uint8[n*3]; the station voxel-fuses it and only publishes new voxels to browsers.
"""
import argparse, asyncio, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from _client import Sender, base_parser, flight_path  # noqa: E402


async def main(a):
    s = Sender(a.url, a.mission, a.vehicle, a.source)
    await s.connect()
    rng = np.random.default_rng(a.seed)
    # three synthetic facades (boxes) around the flight circle: only for interface/visual testing
    boxes = [np.array([-6, -2.5, 0.0]), np.array([30, 20, 0.0]), np.array([-35, 28, 0.0])]
    t0 = asyncio.get_running_loop().time(); k = 0
    while True:
        t = asyncio.get_running_loop().time() - t0
        if t >= a.duration:
            break
        p, yaw = flight_path(t)
        pts = []
        for b in boxes:
            n = a.points // len(boxes)
            face = rng.integers(0, 4, n)
            u = rng.uniform(-7, 7, n); v = rng.uniform(0.2, 8.5, n)
            xyz = np.c_[u, v, face]
            xyz[:, [0, 1, 2]] = np.where(face[:, None] == 0, np.c_[b[0] + u, b[1] - 2.95 + 0 * u, v],
                                  np.where(face[:, None] == 1, np.c_[b[0] + u, b[1] + 2.95 + 0 * u, v],
                                  np.where(face[:, None] == 2, np.c_[b[0] - 7 + 0 * u, b[1] + u, v], np.c_[b[0] + 7 + 0 * u, b[1] + u, v])))
            xyz += rng.normal(0, 0.01, xyz.shape)
            d = np.linalg.norm(xyz - np.array(p), axis=1)
            xyz = xyz[d < 45]
            col = np.c_[np.full(len(xyz), 205), np.full(len(xyz), 198), np.full(len(xyz), 186)]
            pts.append(np.c_[xyz, col])
        arr = np.vstack(pts).astype("<f4") if pts else np.zeros((0, 6), "<f4")
        ground = rng.uniform(-60, 60, (1500, 2)); g = np.c_[ground, np.zeros(1500), np.full((1500, 3), 110)]
        arr = np.vstack([arr, g])
        xyz = np.ascontiguousarray(arr[:, :3], "<f4"); rgb = np.ascontiguousarray(arr[:, 3:6], "u1")
        ack = await s.send(s.frame("pointcloud", "xyzrgb", xyz.tobytes() + rgb.tobytes(), t, n=len(xyz)))
        if not ack.get("ok"):
            print("rejected:", ack); break
        k += 1
        await asyncio.sleep(1.0 / a.hz)
    print(f"sent {k} point-cloud frames ({a.points} pts/frame), acked {s.acked}")
    await s.close()


if __name__ == "__main__":
    ap = base_parser("Send synthetic point clouds (protocol v1 binary).")
    ap.add_argument("--points", type=int, default=20000)
    asyncio.run(main(ap.parse_args()))
