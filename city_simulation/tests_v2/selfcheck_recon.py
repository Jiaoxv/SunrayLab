"""Self-check for ground_station.reconstruction / protocol (synthetic data only)."""
import sys, time
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ground_station import reconstruction as R  # noqa: E402
from ground_station import protocol as P  # noqa: E402

rng = np.random.default_rng(0)
rc = R.Reconstructor(R.ReconstructConfig(voxel_m=0.05, outlier_every=5))
t0 = time.perf_counter()
for i in range(20):
    xyz = rng.normal(0, 2, (20000, 3)); xyz[:, 2] = np.abs(xyz[:, 2])
    xyz = np.vstack([xyz, rng.uniform(-5, 5, (50, 3))])
    new, reset = rc.integrate(xyz, None, i, 0.1 * i, [0, 0, 1])
print('recon', rc.n, rc.stats.points_dropped_outlier, reset, round(time.perf_counter() - t0, 2), 's')
xyz, rgb, cnt, ft = rc.to_arrays(); print(xyz.shape)
v, f, c = R.occupancy_mesh(xyz, 0.2); print('occ mesh', v.shape, f.shape, c.shape, np.all(f >= 0), f.max() < len(v))
ts = R.TSDFVolume([-3, -3, 0], [6, 6, 6], voxel=0.05, trunc=0.3)
h, w = 120, 160; K = (150, 150, 80, 60)
depth = np.full((h, w), 2.5, dtype=np.float32)
pose = np.eye(4)
n = ts.integrate(depth, K, pose); print('tsdf updated', n, 'coverage', round(ts.coverage(), 3))
v, f, c = ts.extract_mesh()
print('tsdf mesh', v.shape, f.shape, 'z range', (v[:, 2].min(), v[:, 2].max(), v[:, 2].mean()) if len(v) else None)
h = {'protocol_version': 1, 'mission_id': 'm', 'vehicle_id': 'v', 'sequence': 0, 'timestamp': 1.0, 'frame_id': 'map',
     'data_type': 'pointcloud', 'encoding': 'xyzrgb'}
buf = P.encode_frame(h, np.zeros(24, '<f4').tobytes() + np.zeros(24, 'u1').tobytes())
hh, pl = P.decode_frame(buf); P.validate_payload(hh, pl); print('proto ok', hh['sequence'], len(pl))
b = R.write_glb(xyz[:100]); print('glb', len(b), b[:4])
print(R.write_pcd(xyz[:3])[:60].decode())
