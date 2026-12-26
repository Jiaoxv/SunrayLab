"""Drive the ground station's replay stream and optionally finish a mission.

    python examples/replay_mission.py --mission sunray_next_multi2 --speed 20
    python examples/replay_mission.py --mission city_patrol_demo --speed 50
    python examples/replay_mission.py --finish mission_demo        # close an ingested mission and print its integrity report

Prints a per-type frame count and the final meta. Used by tests and by Codex to see the stream shape.
"""
import argparse, asyncio, json, struct, sys
from pathlib import Path
import websockets
sys.path.insert(0, str(Path(__file__).resolve().parent))
from _client import Sender  # noqa: E402


async def replay(a):
    url = a.url.replace("http://", "ws://") + f"/ws/v1/replay?mission_id={a.mission}&speed={a.speed}"
    counts, last_meta = {}, None
    async with websockets.connect(url, max_size=64 * 1024 * 1024) as ws:
        while True:
            m = await ws.recv()
            if isinstance(m, bytes):
                h = json.loads(m[4:4 + struct.unpack_from("<I", m, 0)[0]])
                counts[h.get("data_type")] = counts.get(h.get("data_type"), 0) + 1
                continue
            obj = json.loads(m)
            counts[obj.get("type")] = counts.get(obj.get("type"), 0) + 1
            if obj.get("type") == "meta":
                last_meta = obj
            if obj.get("type") == "end":
                break
    print(json.dumps(dict(mission=a.mission, counts=counts, points=last_meta.get("points") if last_meta else None,
                          source=last_meta.get("source") if last_meta else None), ensure_ascii=False, indent=1))


async def finish(a):
    s = Sender(a.url, a.mission, a.vehicle, a.source)
    await s.connect()
    print(json.dumps(await s.finish(True), ensure_ascii=False, indent=1))
    await s.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:8830")
    ap.add_argument("--mission", default="sunray_next_multi2")
    ap.add_argument("--speed", type=float, default=20.0)
    ap.add_argument("--vehicle", default="SUNRAY-150")
    ap.add_argument("--source", default="simulated")
    ap.add_argument("--finish", nargs="?", const=None, default=None, help="finish this mission id instead of replaying")
    a = ap.parse_args()
    if a.finish is not None:
        a.mission = a.finish
        asyncio.run(finish(a))
    else:
        asyncio.run(replay(a))
