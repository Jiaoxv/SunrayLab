"""Multi-frame association by vertical cylinder landmarks on a single facade."""
from collections import Counter

import numpy as np

from .detection import Rejected, detect, facade

BIN = .075
MIN_FRAMES = 3


class _Track:
    def __init__(self, key, axis):
        self.key, self.axis = key, axis
        self.values = []
        self.support = Counter()
        self.last = None

    def add(self, t, fit, y):
        offset = y if self.axis == 2 else 0.
        self.values.append((fit.x, fit.cross+offset, fit.radius))
        self.x, self.cross, self.radius = np.median(self.values, axis=0)
        self.last = t
        # Each time step gets at most one vote per occupied length bin.
        s = fit.samples + (y if self.axis == 1 else 0.)
        self.support.update(np.unique(np.floor(s/BIN).astype(int)).tolist())

    def segment(self):
        if len(self.values) < MIN_FRAMES:
            return None
        cells = sorted(k for k, votes in self.support.items() if votes >= 2)
        intervals = []
        for k in cells:
            if intervals and k == intervals[-1][1]:
                intervals[-1][1] += 1
            else:
                intervals.append([k, k+1])
        spans = [[round(a*BIN, 5), round(b*BIN, 5)] for a, b in intervals if b-a >= 2]
        length = sum(b-a for a, b in spans)
        if length < .45:
            return None
        return dict(id=self.key, direction="vertical" if self.axis == 2 else "horizontal",
                    x=float(self.x), cross=float(self.cross), radius=float(self.radius),
                    frames=len(self.values), spans=spans, supported_m=round(length, 5))


def _sides(spans, at):
    left = any(a < at-.25 and b >= at-.18 for a, b in spans)
    right = any(b > at+.25 and a <= at+.18 for a, b in spans)
    return left, right


def topology(axes):
    """Only propose connections with longitudinal support near the crossing."""
    connections = []
    for v in (a for a in axes if a["direction"] == "vertical"):
        for h in (a for a in axes if a["direction"] == "horizontal"):
            if abs(v["x"] - h["x"]) > .05:
                continue
            y, z = v["cross"], h["cross"]
            sides = [*_sides(h["spans"], y), *_sides(v["spans"], z)]
            if not any(sides[:2]) or not any(sides[2:]):
                continue
            kind = {2: "elbow", 3: "tee", 4: "crossing"}[sum(sides)]
            connections.append(dict(horizontal=h["id"], vertical=v["id"], kind=kind,
                                    xyz=[(v["x"]+h["x"])/2, y, z],
                                    arms=[a for a, ok in zip(("left", "right", "down", "up"), sides) if ok]))
    return connections


def station_lines(graph, wall_x, first_y):
    """Translate a completed snapshot to the station's local frame, z=0 at floor."""
    offset = np.array([wall_x, first_y, 0.], dtype=float)
    if not np.isfinite(offset).all():
        raise ValueError("Missing station transform")
    lines = []
    for a in graph["axes"]:
        vertical = a["direction"] == "vertical"
        for lo, hi in a["spans"]:
            ends = [[a["x"], a["cross"], v] if vertical else [a["x"], v, a["cross"]]
                    for v in (lo, hi)]
            start, end = (np.array(ends) + offset).tolist()
            lines.append(dict(axis="z" if vertical else "y", a=start, b=end,
                              r=a["radius"], hits=a["frames"], t=graph["poses"][-1][0],
                              track=a["id"]))
    return lines


class PipeMap:
    """Use one instance per wall pass. A rejected frame cannot change the tracks."""
    def __init__(self):
        self.tracks = []
        self.poses = []
        self.rejected = []
        self._clock = None
        self._speed = 0.

    def _lateral(self, t, verticals):
        if not verticals:
            raise Rejected("no_vertical_landmark")
        if not self.poses:
            return 0.
        last, _, y, _ = self.poses[-1]
        dt = t-last
        if dt > 3.5:
            raise Rejected("registration_lost")
        pred = y + self._speed*dt
        votes = []
        for i, obs in enumerate(verticals):
            for track in self.tracks:
                if track.axis != 2 or abs(obs.x-track.x) > .055 or abs(obs.radius-track.radius) > .020:
                    continue
                shift = track.cross-obs.cross
                if abs(shift-y) <= .55*dt+.06 and abs(shift-pred) < .73:
                    votes.append((shift, i, track.key))
        if not votes:
            raise Rejected("no_overlap")
        candidates = []
        for shift, _, _ in votes:
            group = [v for v in votes if abs(v[0]-shift) < .07]
            count = min(len({v[1] for v in group}), len({v[2] for v in group}))
            center = float(np.median([v[0] for v in group]))
            candidates.append((count, -abs(center-pred), center))
        n, quality, center = max(candidates)
        if any(k == n and abs(c-center) > .15 and quality-q < .06 for k, q, c in candidates):
            raise Rejected("ambiguous_overlap")
        return center

    def _observe(self, t, fits):
        y = self._lateral(t, [f for f in fits if f.axis == 2])
        if self.poses:
            t0, _, y0, _ = self.poses[-1]
            self._speed = .82*(y-y0)/(t-t0) + .18*self._speed
        for f in sorted(fits, key=lambda c: -len(c.samples)):
            cross = f.cross + (y if f.axis == 2 else 0.)
            close = [a for a in self.tracks if a.axis == f.axis and abs(a.x-f.x) < .06
                     and abs(a.cross-cross) < .09 and abs(a.radius-f.radius) <= .022]
            if close:
                track = min(close, key=lambda a: abs(a.cross-cross)+abs(a.x-f.x))
                if track.last == t:
                    continue
            else:
                prefix = "V" if f.axis == 2 else "H"
                track = _Track(prefix + ("%03d" % (len(self.tracks)+1)), f.axis)
                self.tracks.append(track)
            track.add(t, f, y)
        return y

    def add(self, t, lidar, optical):
        """Add two attitude-compensated clouds in metres relative to the vehicle."""
        t = float(t)
        if not np.isfinite(t) or (self._clock is not None and t <= self._clock):
            raise ValueError("Expected increasing finite timestamps")
        self._clock = t
        try:
            foreground, origin = facade(lidar, optical)
            y = self._observe(t, detect(foreground))
        except Rejected as exc:
            self.rejected.append(dict(t=t, reason=str(exc)))
            return None
        pose = [t, float(origin[0]), y, float(origin[2])]
        self.poses.append(pose)
        return pose[1:]

    def snapshot(self):
        axes = [s for s in (a.segment() for a in self.tracks) if s is not None]
        return dict(schema="sunray.pipe_graph.v1", units="m",
                    frame="wall x=0, first accepted y=0, floor z=0",
                    bin_m=BIN, axes=axes, candidates=topology(axes),
                    poses=list(self.poses), rejected=list(self.rejected))
