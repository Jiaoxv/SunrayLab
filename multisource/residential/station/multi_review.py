"""Incremental riser selection with wind-aware corridor and spatial deduplication.

A riser is a geometric feature in the colour-segmented point cloud (a vertical
branch above the observed header). The scalar tracer reading is a single
dimensionless value sampled along the drone trajectory. This module pairs each
riser branch with the tracer evidence downwind of it and returns every branch
that has support, so that two adjacent or nearby sources are each reviewed
independently instead of being collapsed into one merged peak.

Three truth-free mechanisms refine admission (each independently toggleable for
ablation):

* local shape — a candidate must sit at a local excess of the drift-corrected
  along-wall profile, not on a monotonic tail;
* spatial-context tail veto — a candidate that lies downwind of already
  localized sources and shows a pure falling tail (no local excess) is rejected
  as their advected plume, while a genuine downwind independent source (a local
  excess above the tail) is preserved;
* weak-source active re-inspection — a riser with sustained local support sitting
  on the rising flank of a stronger plume is still examined at closer standoff
  instead of being deferred indefinitely by the global rising-edge guard.

Only rows (trajectory + scalar), q (cloud), h (header), yaw/sign, wind and the
drone's own visited/localized estimates are used. No simulator truth is read.
"""
from volume_review import Review,world,recent,Rotation,np

# Detection floors tuned against the zero-source noise ceiling (max 0.0032 in
# the frozen no-source control). A real plume diluted by reverse crosswind still
# reaches ~0.027 and a wall-hugging plume at the closer scan standoff ~0.04, so
# these floors separate both from noise while staying far below either.
SIG_FLOOR = 0.012        # scalar peak required to admit a candidate
SIG_SUSTAIN = 0.008      # samples above this count as sustained support
SIG_SUSTAIN_MIN = 7      # minimum sustained samples
REGION_HALF = 2.8        # along-wall half-width of the signal corridor
LOCAL_HALF = 1.55        # tighter window for the local-mean check
LOCAL_MEAN = 0.006       # local mean floor, above noise
BEHIND = 0.25            # riser may sit this far behind the current scan point
VISIT_R = 0.75           # dedup radius; below the smallest riser spacing

# Ablation switches. The delivered configuration enables all three; flipping any
# one off reproduces the corresponding baseline behaviour for contribution tests.
# Environment overrides (MR_SHAPE_VETO / MR_WEAK_REVISIT, default on) let an
# ablation harness toggle a mechanism per run without editing the source.
import os
SHAPE_VETO = os.getenv('MR_SHAPE_VETO', '1') == '1'
WEAK_REVISIT = os.getenv('MR_WEAK_REVISIT', '1') == '1'
SHAPE_HALF = 2.0         # along-wall half-width used for the local shape test
SHAPE_RATIO = 1.25       # upwind/downwind mean ratio that marks a monotonic tail
BUMP_RATIO = 1.15        # peak-to-flank ratio that marks a local excess
# A rising flank within this along-wall distance of the downwind corner is a
# corner-wrap tail (plume enters at the corner, decays along the wall), not an
# independent source; a rising flank far from the corner is a weak source on
# another riser's upwind flank and merits a closer re-inspection.
CORNER_GUARD = 5.0


def local_shape(along, v, u, drift):
    """Describe the drift-corrected along-wall profile around riser ``u``.

    Returns bump (a local excess near the riser), falling (monotonic decay
    through the riser) and rising (monotonic climb through the riser). The
    coordinate is shifted by ``drift`` so a real source peaks at ``u``.
    """
    s = along - drift
    w = (s > u - SHAPE_HALF) & (s < u + SHAPE_HALF)
    if w.sum() < 8:
        return dict(bump=False, falling=False, rising=False, support=0.)
    ss, vv = s[w], v[w]
    order = np.argsort(ss)
    ss, vv = ss[order], vv[order]
    sm = np.convolve(vv, np.ones(5) / 5, mode='same')
    up = (ss < u - .3) & (ss > u - SHAPE_HALF)
    dn = (ss > u + .3) & (ss < u + SHAPE_HALF)
    upm = float(sm[up].mean()) if up.sum() else 0.
    dnm = float(sm[dn].mean()) if dn.sum() else 0.
    i = int(np.argmax(sm))
    peak = float(sm[i])
    bump = abs(ss[i] - u) < 1.0 and peak > BUMP_RATIO * max(upm, dnm)
    falling = upm > SHAPE_RATIO * dnm and upm > LOCAL_MEAN
    rising = dnm > SHAPE_RATIO * upm and dnm > LOCAL_MEAN
    return dict(bump=bool(bump), falling=bool(falling), rising=bool(rising), support=peak)


def tail_veto(shape, p, localized, wind):
    """Reject a pure falling tail that lies downwind of already localized sources.

    A genuine independent downwind source produces a local excess (``bump``) and
    is never vetoed. With no localized sources the veto is inactive, preserving
    the original single-pass behaviour.
    """
    if not SHAPE_VETO or not localized or shape['bump'] or not shape['falling']:
        return False
    w = np.asarray(wind, float)
    for s in localized:
        if float((p[:2] - s[:2]) @ w) > 0.3:
            return True
    return False


def candidates(rows, q, h, yaw, sign, wind, visited, localized=None):
    """Return every riser branch with tracer support, best-scored first."""
    if len(rows) < 10 or len(q) < 60:
        return []
    localized = localized or []
    t, x, y, z, v = np.asarray(rows).T
    if (v > SIG_SUSTAIN).sum() < SIG_SUSTAIN_MIN or v.max() < SIG_FLOOR:
        return []
    # Global rising-edge guard: a plume wrapping a corner enters the wall as a
    # monotonic tail whose recent samples sit at the window maximum. A true
    # source has a peaked profile and its recent samples fall below the peak.
    rising = v[-3:].mean() > .82 * v.max()
    if rising and not WEAK_REVISIT:
        return []
    rot = Rotation.from_euler('z', -yaw)
    along = sign * rot.apply(np.c_[x, y, z])[:, 1]
    flow = rot.apply([*wind, 0])
    # Refuse only when the wind blows strongly into the wall face and carries
    # the plume away through the building. A weak or wall-parallel breeze keeps
    # the plume hugging the wall, where diffusion still reaches the drone.
    if flow[0] > 0.25:
        return []
    drift = np.clip(2.7 * sign * flow[1] / abs(flow[0]), -2., 2.)
    a, b, c, s = q.T
    b = b * sign
    ok = (abs(a - h['x']) < .22) & (c > h['z'] + .22)
    ix = np.flatnonzero(ok)
    ix = ix[np.argsort(b[ix])]
    choices = []
    for g in np.split(ix, np.where(np.diff(b[ix]) > .15)[0] + 1):
        if len(g) < 60 or np.unique(s[g]).size < 5 or np.ptp(c[g]) < .8 or np.ptp(b[g]) > .45:
            continue
        u = float(np.median(b[g]))
        if not -BEHIND < h['u'] - u < 3.8:
            continue
        region = abs(along - u - drift) < REGION_HALF
        if region.sum() < SIG_SUSTAIN_MIN or v[region].max() < SIG_FLOOR:
            continue
        local = v[abs(along - u - drift) < LOCAL_HALF]
        if len(local) < 4 or local.mean() < LOCAL_MEAN:
            continue
        p = world(yaw, sign, h['x'], u, h['z'])
        if any(np.linalg.norm(p - r) < VISIT_R for r in visited):
            continue
        shape = local_shape(along, v, u, drift)
        if tail_veto(shape, p, localized, wind):
            continue
        # On a rising flank, active re-inspection admits a riser that carries its
        # own local excess (bump) or sits mid-wall on another source's upwind
        # flank. A rising flank close to the downwind corner is a corner-wrap
        # tail, not a source, and stays deferred as in the baseline guard.
        if rising:
            corner = h.get('edge')
            if corner is None:
                corner = h.get('hi')
            near_corner = corner is not None and 0.0 < corner - u < CORNER_GUARD
            if not (shape['bump'] or (shape['rising'] and not near_corner)):
                continue
        peak = float(np.average(along[region], weights=np.maximum(v[region] - v[region].max() * .75, 0)))
        score = abs(u - peak + drift) + .25 * abs(u - h['u'])
        choices.append((score, dict(u=u, top=float(np.percentile(c[g], 99)),
            wind=wind.tolist(), peak=peak, drift=float(drift), value=float(v.max()))))
    choices.sort(key=lambda x: x[0])
    return [c for _, c in choices]


def select(rows, q, h, yaw, sign, wind, visited, localized=None):
    hits = candidates(rows, q, h, yaw, sign, wind, visited, localized)
    return hits[0] if hits else None


class MultiReview(Review):
    def __init__(self, pos, now):
        super().__init__(pos, now)
        import rospy
        from geometry_msgs.msg import Vector3
        from collections import deque
        self.wind = deque(maxlen=60); self.visited = []; self.localized = []; self.cut = 0
        self.sensor = rospy.Subscriber('/lab/anemometer', Vector3, lambda m: self.wind.append((now(), m.x, m.y)), queue_size=1)

    def inspect(self, folder, h, start, yaw, sign, go, now, event, sleep):
        if not self.rows or now() - self.rows[-1][0] > .55:
            raise RuntimeError('missing tracer')
        obs = np.array(list(self.wind))
        if len(obs) < 10 or now() - obs[-1, 0] > .6:
            raise RuntimeError('missing wind')
        rows = [r for r in self.rows if r[0] > max(start, self.cut, now() - 14)]
        if not rows or max(r[-1] for r in rows) < SIG_FLOOR:
            return False
        q = recent(folder, max(start, now() - 16), yaw)
        hits = candidates(rows, q, h, yaw, sign, np.median(obs[:, 1:], axis=0), self.visited, self.localized)
        if not hits:
            return False
        def tag_event(tag, payload):
            if tag == 'localized' and isinstance(payload, dict) and 'point' in payload:
                self.localized.append(np.asarray(payload['point'], float))
            event(tag, payload)
        reviewed = False
        for hit in hits:
            p = world(yaw, sign, h['x'], hit['u'], h['z'])
            if any(np.linalg.norm(p - r) < VISIT_R for r in self.visited):
                continue
            self.visited.append(p)
            self.scan(hit, h, yaw, sign, go, now, tag_event, sleep)
            reviewed = True
        self.cut = now()
        return reviewed