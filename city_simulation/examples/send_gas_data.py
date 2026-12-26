"""Send synthetic gas readings, wind, an algorithm-style leak estimate and mission events. SYNTHETIC data.

    python examples/send_gas_data.py --mission mission_demo --duration 20

Signals are dimensionless tracer values (the simulator has no ppm / %LEL scale).
"""
import argparse, asyncio, json, math, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from _client import Sender, base_parser, flight_path  # noqa: E402


async def main(a):
    s = Sender(a.url, a.mission, a.vehicle, a.source)
    await s.connect()
    rng = np.random.default_rng(a.seed)
    src = np.array([40.0, 0.0, 3.0])                      # synthetic source position (not truth of any scene)
    wind = [0.15, 1.0]
    t0 = asyncio.get_running_loop().time(); k = 0; peak = (0, 0.0, None)
    await s.send(s.frame("event", "json", json.dumps(dict(kind="takeoff", label="起飞（示例）")).encode(), 0.0))
    await s.send(s.frame("mission_state", "json", json.dumps(dict(state="explore")).encode(), 0.0))
    while True:
        t = asyncio.get_running_loop().time() - t0
        if t >= a.duration:
            break
        p, _ = flight_path(t)
        d = np.linalg.norm(np.array(p) - src)
        signal = float(0.02 + 1.2 * math.exp(-d / 12.0) + rng.normal(0, 0.006))
        await s.send(s.frame("gas", "json", json.dumps(dict(signal=round(signal, 5), unit="dimensionless", position=[round(v, 3) for v in p])).encode(), t))
        if signal > peak[1]:
            peak = (t, signal, p)
        if k % 10 == 0:
            await s.send(s.frame("wind", "json", json.dumps(dict(wind=wind)).encode(), t))
        k += 1
        await asyncio.sleep(1.0 / a.hz)
    if peak[1] > 0.2:
        est = dict(points=[dict(position=[round(v, 2) for v in src + rng.normal(0, 0.2, 3)], confidence=0.75, status="confirmed", radius_m=0.4)], wind=wind, unit="dimensionless")
        await s.send(s.frame("event", "json", json.dumps(dict(kind="anomaly", label="复检", position=peak[2])).encode(), peak[0]))
        await s.send(s.frame("leak", "json", json.dumps(est).encode(), peak[0]))
        await s.send(s.frame("event", "json", json.dumps(dict(kind="localized", label="定位完成")).encode(), peak[0]))
    await s.send(s.frame("mission_state", "json", json.dumps(dict(state="return")).encode(), a.duration))
    print(f"sent {k} gas samples, peak {peak[1]:.3f} at t={peak[0]:.1f}s, leak estimate sent")
    await s.close()


if __name__ == "__main__":
    asyncio.run(main(base_parser("Send synthetic gas / wind / leak / event data.").parse_args()))
