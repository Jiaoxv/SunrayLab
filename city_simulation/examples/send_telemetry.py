"""Send synthetic telemetry (10 Hz JSON) to the ground station. SYNTHETIC data — interface test only.

    python examples/send_telemetry.py --mission mission_demo --duration 30
"""
import argparse, asyncio, json, math, random, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from _client import Sender, base_parser, flight_path  # noqa: E402


async def main(a):
    s = Sender(a.url, a.mission, a.vehicle, a.source)
    await s.connect()
    print("connected:", s.url)
    rng = random.Random(a.seed)
    t0 = asyncio.get_running_loop().time(); k = 0
    while True:
        loop_t = asyncio.get_running_loop().time() - t0
        if loop_t >= a.duration:
            break
        p, yaw = flight_path(loop_t)
        tel = dict(position=[round(v, 4) for v in p], yaw_deg=round(math.degrees(yaw) % 360, 1), velocity=[0.0, 3.0, 0.0], speed_h=3.0, speed_v=0.0,
                   altitude_agl=round(p[2] + rng.uniform(-0.05, 0.05), 3), distance_m=round(3.0 * loop_t, 2), flight_mode="AUTO.MISSION",
                   battery=dict(voltage_v=round(15.8 - 0.01 * loop_t, 2), current_a=8.5, remaining=round(max(0.05, 0.9 - 0.002 * loop_t), 3)),
                   link=dict(rtt_ms=round(rng.uniform(8, 18), 1), loss_pct=round(rng.uniform(0, 0.4), 2)),
                   slam=dict(state="tracking", confidence=0.93, matches=420))
        ack = await s.send(s.frame("telemetry", "json", json.dumps(tel).encode(), loop_t))
        if not ack.get("ok"):
            print("rejected:", ack); break
        k += 1
        await asyncio.sleep(1.0 / a.hz)
    print(f"sent {k} telemetry frames, acked {s.acked}; now POST /api/v1/missions/{a.mission}/finish or use --finish in replay_mission.py")
    if a.duration < 1e9:
        pass
    await s.close()


if __name__ == "__main__":
    asyncio.run(main(base_parser("Send synthetic telemetry to the ground station (protocol v1).").parse_args()))
