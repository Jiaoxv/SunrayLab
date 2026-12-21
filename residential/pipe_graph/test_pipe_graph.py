"""Unit and archive tests. No ROS, no control outputs, no references in inference."""
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from .detection import Rejected, detect
from .mapping import PipeMap, topology, station_lines
from .replay import read_frame, reconstruct
from .score import assess, _gaps


def clouds(y=0., wall=3.57, yaw=.17, pipes=True, gap=False):
    """Artificial wall with a single tee, independently placed and tilted."""
    rng = np.random.default_rng(185)
    floor = rng.uniform([-2., -3., -1.81], [2., 3., -1.81], (1900, 3))
    face = rng.uniform([wall, -3., -1.6], [wall, 3., 2.6], (6500, 3))
    points = [face]
    if pipes:
        for axis in (1, 2):
            s = np.linspace(-1.6, 2.0, 105) if axis == 1 else np.linspace(.13, 2.2, 83)
            if gap and axis == 2:
                s = s[(s < .85) | (s > 1.45)]
            s, a = np.meshgrid(s, np.linspace(-1.2, 1.2, 9))
            radius = .042 if axis == 2 else .065
            p = np.column_stack([wall-.47-radius*np.cos(a.ravel()), radius*np.sin(a.ravel()), s.ravel()])
            if axis == 1:
                p = p[:, [0, 2, 1]]
            points.append(p+[0., .71-y, .10])
    q = np.vstack(points)
    q += rng.normal(0., .001, q.shape)
    r = Rotation.from_euler("zyx", [yaw, .022, -.018])
    return r.apply(floor), r.apply(q)


class TestPipeMap(unittest.TestCase):
    def test_unknown_wall_motion_and_tee(self):
        m = PipeMap()
        for t in range(6):
            pose = m.add(t, *clouds(y=t*.14, wall=3.57+t*.09))
            np.testing.assert_allclose(pose, [-3.57-t*.09, t*.14, 1.81], atol=.012)
            if t < 2:
                self.assertFalse(m.snapshot()["axes"])
        result = m.snapshot()
        self.assertEqual(len(result["axes"]), 2)
        self.assertEqual([j["kind"] for j in result["candidates"]], ["tee"])
        np.testing.assert_allclose(result["candidates"][0]["xyz"], [-.47, .71, 1.91], atol=.01)
        np.testing.assert_allclose(sorted(a["radius"] for a in result["axes"]), [.042, .065], atol=.004)

    def test_unknown_is_not_covered(self):
        m = PipeMap()
        for t in range(5):
            m.add(t, *clouds(y=t*.05, gap=True))
        axis = next(a for a in m.snapshot()["axes"] if a["direction"] == "vertical")
        self.assertEqual(len(axis["spans"]), 2)
        self.assertFalse(any(a < 3.0 < b for a, b in axis["spans"]))

    def test_station_translation_retains_gaps(self):
        m = PipeMap()
        for t in range(4):
            m.add(t, *clouds(gap=True))
        lines = station_lines(m.snapshot(), 3.57, .3)
        verticals = [l for l in lines if l["axis"] == "z"]
        self.assertEqual(len(verticals), 2)
        self.assertLess(verticals[0]["b"][2], verticals[1]["a"][2])
        np.testing.assert_allclose(verticals[0]["a"][:2], [3.10, 1.01], atol=.01)
        self.assertEqual(verticals[0]["t"], 3.)

    def test_blank_wall_and_flat_strip(self):
        m = PipeMap()
        for t in range(5):
            self.assertIsNone(m.add(t, *clouds(pipes=False)))
        self.assertFalse(m.snapshot()["axes"])
        self.assertFalse(m.poses)
        y, z = np.meshgrid(np.linspace(0., .15, 14), np.linspace(.5, 3., 100))
        self.assertEqual(detect(np.column_stack([np.full(y.size, -.5), y.ravel(), z.ravel()])), [])

    def test_missing_sensors_and_invalid_time(self):
        m = PipeMap()
        s, p = clouds()
        self.assertIsNone(m.add(0., np.full_like(s, np.nan), p))
        self.assertIsNone(m.add(1., s, np.full_like(p, np.nan)))
        self.assertIsNone(m.add(2., s, p[:0]))
        for t in [2., -1., np.nan, np.inf]:
            with self.assertRaises(ValueError):
                m.add(t, s, p)
        self.assertEqual(len(m.rejected), 3)

    def test_floor_fallback_preserves_support_threshold(self):
        s, p = clouds(yaw=0.)
        far = s[:90].copy()
        far[:, 0] += 9.
        m = PipeMap()
        self.assertIsNotNone(m.add(1., far, p))
        self.assertIsNone(m.add(2., far[:35], p))

    def test_drift_is_not_extrapolated(self):
        m = PipeMap()
        for t in range(4):
            m.add(t, *clouds())
        original = m.snapshot()["axes"]
        self.assertIsNone(m.add(4., *clouds(y=1.35)))
        self.assertIsNone(m.add(8., *clouds()))
        self.assertEqual(m.snapshot()["axes"], original)
        self.assertEqual([r["reason"] for r in m.rejected], ["no_overlap", "registration_lost"])

    def test_crossing_requires_depth_and_length_support(self):
        h = dict(id="a", direction="horizontal", x=-.6, cross=2., spans=[[-2., 2.]])
        v = dict(id="b", direction="vertical", x=-.6, cross=0., spans=[[0., 4.]])
        self.assertEqual(topology([h, v])[0]["kind"], "crossing")
        self.assertFalse(topology([h, dict(v, x=-.45)]))
        self.assertFalse(topology([h, dict(v, spans=[[0., 1.], [3., 4.]])]))

    def test_names_and_pose_fields_are_not_needed(self):
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            d = np.full((120, 160), 3., np.float32)
            raw = np.array([[1., 0., -.3], [1., 1., -1.]])
            q = Rotation.from_euler("x", .05).as_quat()
            a, b = folder/"frame_001.npz", folder/"frame_002.npz"
            np.savez(a, depth=d, scan=Rotation.from_quat(q).apply(raw), rotation=q, times=[1., 1., 1.])
            np.savez(b, depth=d, scan=raw, t=2., td=2., imu=q,
                     rotation=np.full(4, np.nan), wall=np.nan, p=np.full(3, np.nan))
            for x, y in zip(read_frame(a)[1:], read_frame(b)[1:]):
                np.testing.assert_allclose(x, y)
            self.assertEqual(len(reconstruct(folder)["rejected"]), 2)
            for extra in [dict(td=2.5, imu=q), dict(td=2., imu=np.zeros(4))]:
                np.savez(b, depth=d, scan=raw, t=2., **extra)
                with self.assertRaises(Rejected):
                    read_frame(b)

    def test_scores_require_reference_overlap(self):
        r = np.array([[1, 0, 0, 0], [2, 0, 0, 0]])
        with self.assertRaises(ValueError):
            assess(dict(poses=[[.5, 0, 0, 0]]), r, {})

    def test_clipped_and_overlapping_support(self):
        self.assertEqual(_gaps([[.1, 1.8], [1.2, 2.], [2.2, 5.]], 1., 4.), [[2., 2.2]])
        self.assertEqual(_gaps([], 1., 4.), [[1., 4.]])

    def test_local_pad_frames_are_for_scoring_only(self):
        ref = np.array([[1., 0., 0., .2], [2., 0., .3, .2]])
        graph = dict(poses=[[1., -3., 0., .2], [2., -3., .3, .2]], run="example",
                     axes=[], candidates=[], frames=2)
        with self.assertRaisesRegex(ValueError, "pad.json"):
            assess(graph, ref, {})
        for side, key, sign in (("west", "W", 1.), ("east", "E", -1.)):
            layout = dict(edges=[dict(id=key+"0Tap0", b=[8., 2., 4.]),
                                 dict(id=key+"0Rise0", a=[8.-sign*.5, 2., 1.],
                                      b=[8.-sign*.5, 2., 4.], radius=.05)])
            pad = dict(side=side, yaw=0. if sign > 0 else np.pi, origin=[8.-3.*sign, 2., 0.])
            result = assess(graph, ref, layout, pad)
            self.assertAlmostEqual(result["rmse_m"], 0.)
            self.assertEqual(result["risers"][0]["xyz"], [-.5, 0., 1.])


@unittest.skipUnless(os.getenv("PIPE_GRAPH_ARCHIVES"), "set PIPE_GRAPH_ARCHIVES for replay tests")
class TestReplay(unittest.TestCase):
    def test_simulation_archives(self):
        root = Path(os.environ["PIPE_GRAPH_ARCHIVES"])
        for name, expected in [("P6Pnguhc", 6), ("Ko5qQXRQ", 6), ("TuBLU7e2", 3),
                               ("WxpjXpsY", 3), ("CZYtNMhP", 6), ("zNxcuWVf", 6),
                               ("4jpKQxWt", 6), ("mCQGCaOU", 6)]:
            with self.subTest(batch=name):
                case = "fleet-" + name
                graph = reconstruct(root/"frames"/case)
                json.dumps(graph, allow_nan=False)
                truth = root/"evaluation"/case
                pad = truth/"pad.json"
                report = assess(graph, np.loadtxt(truth/"reference.csv", delimiter=",", skiprows=1),
                                json.loads((truth/"layout.json").read_text(encoding="utf8")),
                                json.loads(pad.read_text(encoding="utf8")) if pad.exists() else None)
                self.assertEqual(len(graph["axes"]), expected+2)
                self.assertEqual(report["risers_matched"], expected)
                self.assertEqual(report["tee_matches"], expected)
                self.assertEqual(report["up_tees"], expected)
                self.assertLess(report["rmse_m"], .05)
                if name == "4jpKQxWt":
                    low = reconstruct(root/"frames"/case, before=67.616)
                    self.assertLess(low["poses"][-1][0], 67.616)
                    self.assertGreater(report["support_ratio"], .90)
                    self.assertLess(report["support_ratio"], 1.)
                    self.assertLess(max(b for a in low["axes"] if a["direction"] == "vertical"
                                        for _, b in a["spans"]), 6.)
                elif name == "mCQGCaOU":
                    self.assertEqual(report["side"], "east")
                    self.assertGreater(report["support_ratio"], .85)
                    self.assertIn("registration_lost", [r["reason"] for r in graph["rejected"]])
                else:
                    self.assertLess(report["support_ratio"], .60)
                self.assertGreater(report["support_ratio"], .18)
                if name != "mCQGCaOU":
                    self.assertGreater(report["registered"]/report["frames"], .85)
                self.assertEqual(len(graph["rejected"])+report["registered"], report["frames"])


if __name__ == "__main__":
    unittest.main()
