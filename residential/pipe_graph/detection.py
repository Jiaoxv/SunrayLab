"""Extract circular returns in a local facade frame. All distances in metres."""
from typing import NamedTuple

import numpy as np
from scipy.ndimage import gaussian_filter, maximum_filter
from scipy.spatial.transform import Rotation


class Rejected(ValueError):
    """Frame cannot provide a sufficiently constrained observation."""


class Cylinder(NamedTuple):
    axis: int       # 1 along wall, 2 vertical
    x: float        # signed offset from wall
    cross: float    # z for a horizontal, y for a vertical
    radius: float
    samples: np.ndarray  # along-axis coordinates of the supporting points


def archived_cloud(depth, quaternion):
    """Undo stride-2 sampling of 320x240 depth pixels in fusion.py."""
    depth = np.asarray(depth, float)
    q = np.asarray(quaternion, float)
    if depth.shape != (120, 160):
        raise Rejected("invalid_depth_shape")
    if q.shape != (4,) or not .95 <= np.linalg.norm(q) <= 1.05:
        raise Rejected("invalid_attitude")
    valid = np.isfinite(depth) & (depth > .2) & (depth < 11)
    v, u = np.nonzero(valid)
    rays = np.column_stack([np.ones(len(u)), (159.5-2*u)/160, (119.5-2*v)/160])
    return Rotation.from_quat(q).apply(rays * depth[valid, None] + [.13, 0., .06])


def _finite(points):
    q = np.asarray(points, float)
    if q.ndim != 2 or q.shape[1] != 3:
        raise Rejected("invalid_cloud_shape")
    return q[np.isfinite(q).all(1) & (np.abs(q) < 20).all(1)]


def _plane(points, axis, normal, distance, gates, minimum):
    rest = [j for j in range(3) if j != axis]
    for gate in gates:
        pts = points[np.abs(points @ normal - distance) < gate]
        if len(pts) < minimum or min(np.ptp(pts[:, rest], axis=0)) < .4:
            raise Rejected("poor_plane_support")
        design = np.column_stack([pts[:, rest], np.ones(len(pts))])
        coef, _, rank, _ = np.linalg.lstsq(design, pts[:, axis], rcond=None)
        if rank != 3:
            raise Rejected("degenerate_plane")
        normal = np.eye(3)[axis]
        normal[rest] = -coef[:2]
        normal /= np.linalg.norm(normal)
        distance = coef[2] * normal[axis]
    return normal, distance


def floor_plane(scan):
    """Widen the search at height without relaxing the planar support test."""
    horizontal = np.linalg.norm(scan[:, :2], axis=1)
    for reach in (7., 11.5):
        q = scan[(scan[:, 2] < -.007) & (horizontal < reach)]
        if len(q) < 55:
            continue
        bottom = np.percentile(q[:, 2], 2)
        try:
            z, h = _plane(q, 2, np.array([0., 0., 1.]), bottom, (.2, .065, .035, .015), 45)
        except Rejected:
            continue
        if z[2] >= .992 and h < -.008:
            return z, h
    raise Rejected("missing_floor")


def facade(lidar, optical):
    """Both inputs are relative to the vehicle, with IMU attitude applied once."""
    pts = _finite(optical)
    if len(pts) < 200:
        raise Rejected("missing_depth")
    z, h = floor_plane(_finite(lidar))

    sample = pts[::max(1, len(pts)//1500)]
    rng = np.random.default_rng(131)
    a, b, c = sample[rng.integers(0, len(sample), (3, 128))]
    normals = np.cross(b-a, c-a)
    normals /= np.maximum(1.e-12, np.linalg.norm(normals, axis=1))[:, None]
    good = np.abs(normals[:, 0]) > .85
    if not good.any():
        raise Rejected("missing_facade")
    normals = normals[good] * np.sign(normals[good, :1])
    distances = (a[good]*normals).sum(1)
    votes = (np.abs(sample @ normals.T - distances) < .025).sum(0)
    best = np.argmax(votes)
    x, d = _plane(pts, 0, normals[best], distances[best],
                  (.05, .025, .012), max(150, len(pts)//7))
    if x[0] < .85 or abs(x @ z) > .09 or d < .45:
        raise Rejected("invalid_facade")
    y = np.cross(z, x)
    y /= np.linalg.norm(y)
    origin = np.array([-d, 0., -h])
    cloud = pts @ np.stack([x, y, np.cross(x, y)]).T + origin
    # Generic working envelope measured from the detected surfaces.
    region = (cloud[:, 0] < -.16) & (cloud[:, 0] > -1.6) & (cloud[:, 2] > .15)
    return cloud[region], origin


def _seeds(points, axis):
    # Unique axial bins keep dense, short features from dominating the vote.
    v = points[:, [0, 3-axis, axis]]
    bins = np.unique(np.floor(v/[.02, .02, .055]).astype(int), axis=0)
    origin = bins.min(0)
    density = np.zeros(tuple((np.ptp(bins, axis=0)+1)[:2]))
    np.add.at(density, tuple((bins-origin).T[:2]), 1)
    score = gaussian_filter(density, 1.85, mode="constant")
    peaks = np.argwhere((score >= 1.6) & (score == maximum_filter(score, (9, 11))))
    for peak in peaks:
        pos = (peak + origin[:2] + .5)*.02
        roi = v[(abs(v[:, 0]-pos[0]) < .122) & (abs(v[:, 1]-pos[1]) < .128)]
        if len(roi) >= 27 and np.ptp(roi[:, 2]) >= .46:
            yield roi


def _circle(pts, axis):
    # RANSAC on the projected section, then two radial Gauss-Newton steps.
    q = pts[:, :2]
    rng = np.random.default_rng(273)
    a, b, c = q[rng.integers(0, len(q), (3, 480))]
    v, w = b-a, c-a
    det = v[:, 0]*w[:, 1] - v[:, 1]*w[:, 0]
    num = (v*v).sum(1)[:, None]*w - (w*w).sum(1)[:, None]*v
    delta = num[:, ::-1] * [1, -1] / np.where(abs(det) > .00024, 2*det, np.inf)[:, None]
    centers = a + delta
    radii = np.linalg.norm(delta, axis=1)
    keep = (radii > .03) & (radii < .105) & (centers[:, 0] > np.median(q[:, 0])+.012)
    if not keep.any():
        return None
    centers, radii = centers[keep], radii[keep]
    dist = np.hypot(q[:, 0, None]-centers[:, 0], q[:, 1, None]-centers[:, 1])
    best = np.argmax((abs(dist-radii) < .006).sum(0))
    center, radius = centers[best], radii[best]
    for cut in (.008, .006):
        v = q-center
        dist = np.linalg.norm(v, axis=1)
        ok = abs(dist-radius) < cut
        if ok.sum() < 27 or radius <= cut:
            return None
        design = np.column_stack([v[ok]/dist[ok, None], np.ones(ok.sum())])
        step = np.linalg.lstsq(design, dist[ok]-radius, rcond=None)[0]
        center += step[:2]
        radius += step[2]
    if not .03 < radius < .105:
        return None
    v = q-center
    ok = abs(np.linalg.norm(v, axis=1)-radius) < .006
    if ok.sum() < 27 or ok.mean() <= .45:
        return None
    angle = np.arctan2(v[ok, 1], -v[ok, 0])
    samples = pts[ok, 2]
    if np.ptp(np.percentile(angle, [6, 94])) < np.deg2rad(52):
        return None
    if len(np.unique(np.round(samples/.075))) < 8:
        return None
    return Cylinder(axis, float(center[0]), float(center[1]), float(radius), samples)


def detect(points):
    if len(points) < 27:
        return []
    return [fit for axis in (1, 2) for roi in _seeds(points, axis)
            for fit in [_circle(roi, axis)] if fit is not None]
