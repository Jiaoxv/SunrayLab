"""Send synthetic RGB-D frames (jpeg + uint16 depth, mm) to the ground station. SYNTHETIC data — interface test only.

    python examples/send_rgbd.py --mission mission_demo --hz 2 --duration 10

payload = u32 rgb_len + JPEG + uint16[w*h] depth (0 = invalid). Header carries width/height/intrinsics/pose so the
station can run TSDF fusion (POST /api/v1/reconstruction/{mission}/tsdf).
"""
import argparse, asyncio, json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from _client import Sender, base_parser, flight_path  # noqa: E402

try:
    import cv2
except Exception:  # pragma: no cover
    cv2 = None


def synth_frame(w, h, rng):
    """A textured wall at 4 m with a window hole (depth 6 m)."""
    img = np.zeros((h, w, 3), np.uint8)
    img[:] = (190, 178, 160)
    img[:, ::40] = (120, 110, 100)
    img[h // 3: 2 * h // 3, w // 3: 2 * w // 3] = (40, 70, 110)      # window
    depth = np.full((h, w), 4.0, np.float32)
    depth[h // 3: 2 * h // 3, w // 3: 2 * w // 3] = 6.0
    depth += rng.normal(0, 0.01, depth.shape).astype(np.float32)
    return img, depth


async def main(a):
    if cv2 is None:
        raise SystemExit("opencv-python is required for the JPEG encoder")
    s = Sender(a.url, a.mission, a.vehicle, a.source)
    await s.connect()
    rng = np.random.default_rng(a.seed)
    w, h, fx, fy = 320, 240, 300.0, 300.0
    t0 = asyncio.get_running_loop().time(); k = 0
    while True:
        t = asyncio.get_running_loop().time() - t0
        if t >= a.duration:
            break
        p, yaw = flight_path(t)
        img, depth = synth_frame(w, h, rng)
        ok, jpg = cv2.imencode(".jpg", img[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 80])
        d16 = np.clip(depth * 1000, 0, 65535).astype("<u2")
        payload = len(jpg.tobytes()).to_bytes(4, "little") + jpg.tobytes() + d16.tobytes()
        cy, sy = np.cos(yaw), np.sin(yaw)
        R = [[float(cy), float(-sy), 0.0], [float(sy), float(cy), 0.0], [0.0, 0.0, 1.0]]  # camera looks along +x of body
        ack = await s.send(s.frame("rgbd", "jpeg+depth16", payload, t, width=w, height=h, intrinsics=[fx, fy, w / 2, h / 2],
                                   pose=dict(R=[v for row in R for v in row], t=[float(v) for v in p])))
        if not ack.get("ok"):
            print("rejected:", ack); break
        k += 1
        await asyncio.sleep(1.0 / a.hz)
    print(f"sent {k} RGB-D frames; TSDF: POST /api/v1/reconstruction/{a.mission}/tsdf")
    await s.close()


if __name__ == "__main__":
    asyncio.run(main(base_parser("Send synthetic RGB-D frames (protocol v1 binary).").parse_args()))
