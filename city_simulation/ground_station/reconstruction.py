"""Computer-side incremental point-cloud fusion and surface reconstruction.

Two independent, clearly separated pipelines:

* :class:`Reconstructor` – incremental voxel fusion of raw sensor points
  (distance / height clipping, voxel down-sampling, voxel-neighbour outlier
  removal, per-point observation count).  Only *observed* voxels ever exist;
  nothing is filled in.
* :class:`TSDFVolume` – truncated signed distance fusion of RGB-D depth maps
  with camera poses (projective update) and a surface-nets mesh extractor.
  Un-observed voxels keep weight 0 and are never meshed.

All geometry is in the ``frame_id`` of the incoming data (default city local
ENU metres).  Exporters attach origin / axis / unit / time-range metadata.
"""
from __future__ import annotations

import io
import json
import struct
import time
from dataclasses import asdict, dataclass, field
from typing import Optional

import numpy as np

try:  # optional acceleration; the code paths work without it
    from scipy.spatial import cKDTree
except Exception:  # pragma: no cover
    cKDTree = None


@dataclass
class ReconstructConfig:
    voxel_m: float = 0.05
    min_range_m: float = 0.25
    max_range_m: float = 15.0
    z_min_m: float = -1.0
    z_max_m: float = 80.0
    max_points: int = 3_000_000
    outlier_every: int = 150          # integrate calls between outlier passes
    outlier_radius_m: float = 0.18
    outlier_min_neighbors: int = 3
    outlier_grid_cells: int = 64_000_000  # skip dense neighbour grid above this size


@dataclass
class ReconstructStats:
    frames: int = 0
    points_in: int = 0
    points_kept: int = 0
    points_dropped_range: int = 0
    points_dropped_height: int = 0
    points_dropped_outlier: int = 0
    points_dropped_full: int = 0
    pruned: int = 0
    last_outlier_pass: Optional[float] = None
    first_t: Optional[float] = None
    last_t: Optional[float] = None
    updated_at: float = field(default_factory=time.time)
    processing_ms: float = 0.0


def _key(ix, iy, iz):
    # offsets keep every component positive before packing into int64
    return ((ix.astype(np.int64) + (1 << 20)) * (1 << 21) + (iy.astype(np.int64) + (1 << 20))) * (1 << 21) + (iz.astype(np.int64) + (1 << 20))


class Reconstructor:
    """Incremental voxel-fused point cloud with stable vertex indices."""

    def __init__(self, cfg: Optional[ReconstructConfig] = None):
        self.cfg = cfg or ReconstructConfig()
        self.cap = 1 << 16
        self.n = 0
        self.xyz = np.zeros((self.cap, 3), np.float32)
        self.rgb = np.zeros((self.cap, 3), np.uint8)
        self.cnt = np.zeros(self.cap, np.uint32)
        self.first_seq = np.full(self.cap, -1, np.int64)
        self.first_t = np.zeros(self.cap, np.float64)
        self.index: dict[int, int] = {}
        self.stats = ReconstructStats()

    # ------------------------------------------------------------------ growth
    def _grow(self, need: int):
        if need <= self.cap:
            return
        cap = self.cap
        while cap < need:
            cap *= 2
        self._grow_to(cap)

    def _grow_to(self, cap: int):
        if cap <= self.cap:
            return
        def rep(arr, fill=None):
            new = np.empty((cap,) + arr.shape[1:], arr.dtype)
            if fill is not None:
                new.fill(fill)
            new[: self.cap] = arr
            return new
        self.xyz = rep(self.xyz)
        self.rgb = rep(self.rgb)
        self.cnt = rep(self.cnt)
        self.first_seq = rep(self.first_seq, -1)
        self.first_t = rep(self.first_t)
        self.cap = cap

    def alive(self):
        return np.flatnonzero(self.cnt[: self.n] > 0)

    def points(self, idx=None):
        if idx is None:
            idx = self.alive()
        return self.xyz[idx], self.rgb[idx], self.cnt[idx]

    # -------------------------------------------------------------- integration
    def integrate(self, xyz: np.ndarray, rgb: Optional[np.ndarray], seq: int, t: float, sensor_pos=None):
        """Fuse one raw scan; returns (new_indices, reset_required)."""
        t0 = time.perf_counter()
        xyz = np.asarray(xyz, np.float32).reshape(-1, 3)
        st = self.stats
        st.frames += 1
        st.points_in += len(xyz)
        if st.first_t is None:
            st.first_t = t
        st.last_t = t
        if rgb is None:
            rgb = np.zeros((len(xyz), 3), np.uint8)
        rgb = np.asarray(rgb, np.uint8).reshape(-1, 3)
        if len(xyz) != len(rgb):
            raise ValueError("xyz/rgb length mismatch")
        keep = np.isfinite(xyz).all(axis=1)
        st.points_dropped_range += int((~keep).sum())
        if sensor_pos is not None and self.cfg.max_range_m > 0:
            d = np.linalg.norm(xyz - np.asarray(sensor_pos, np.float32), axis=1)
            r = (d >= self.cfg.min_range_m) & (d <= self.cfg.max_range_m)
            st.points_dropped_range += int((keep & ~r).sum())
            keep &= r
        h = (xyz[:, 2] >= self.cfg.z_min_m) & (xyz[:, 2] <= self.cfg.z_max_m)
        st.points_dropped_height += int((keep & ~h).sum())
        keep &= h
        xyz, rgb = xyz[keep], rgb[keep]
        if not len(xyz):
            st.processing_ms = (time.perf_counter() - t0) * 1000
            st.updated_at = time.time()
            return np.zeros(0, np.int64), False
        v = self.cfg.voxel_m
        keys = _key(*np.floor(xyz / v).astype(np.int64).T)
        uniq, inv = np.unique(keys, return_inverse=True)
        # per-voxel sums for this scan
        cnt_scan = np.bincount(inv, minlength=len(uniq)).astype(np.float64)
        sx, sy, sz = (np.bincount(inv, weights=xyz[:, k], minlength=len(uniq)) for k in range(3))
        sr, sg, sb = (np.bincount(inv, weights=rgb[:, k], minlength=len(uniq)) for k in range(3))
        existing = np.fromiter((self.index.get(int(k), -1) for k in uniq.tolist()), np.int64, len(uniq))
        reset = False
        # ---- existing voxels: running mean
        ex = existing >= 0
        if ex.any():
            e = existing[ex]
            c = self.cnt[e].astype(np.float64)[:, None]
            self.xyz[e] = ((self.xyz[e] * c + np.c_[sx[ex], sy[ex], sz[ex]]) / (c + cnt_scan[ex][:, None])).astype(np.float32)
            self.rgb[e] = ((self.rgb[e].astype(np.float64) * c + np.c_[sr[ex], sg[ex], sb[ex]]) / (c + cnt_scan[ex][:, None])).astype(np.uint8)
            self.cnt[e] += cnt_scan[ex].astype(np.uint32)
        # ---- new voxels
        new_keys = uniq[~ex]
        n_new = len(new_keys)
        if n_new:
            if self.n + n_new > self.cfg.max_points:
                st.points_dropped_full += n_new
                new_keys = new_keys[: max(0, self.cfg.max_points - self.n)]
                n_new = len(new_keys)
            if n_new:
                self._grow(self.n + n_new)
                s = slice(self.n, self.n + n_new)
                ne = np.flatnonzero(~ex)[:n_new]
                self.xyz[s, 0] = sx[ne] / cnt_scan[ne]
                self.xyz[s, 1] = sy[ne] / cnt_scan[ne]
                self.xyz[s, 2] = sz[ne] / cnt_scan[ne]
                self.rgb[s, 0] = sr[ne] / cnt_scan[ne]
                self.rgb[s, 1] = sg[ne] / cnt_scan[ne]
                self.rgb[s, 2] = sb[ne] / cnt_scan[ne]
                self.cnt[s] = cnt_scan[ne].astype(np.uint32)
                self.first_seq[s] = seq
                self.first_t[s] = t
                for k, i in zip(new_keys.tolist(), range(self.n, self.n + n_new)):
                    self.index[int(k)] = i
                self.n += n_new
        st.points_kept += int(cnt_scan.sum())
        new_idx = np.arange(self.n - n_new, self.n, dtype=np.int64) if n_new else np.zeros(0, np.int64)
        # ---- periodic outlier removal (only on points that had time to be revisited)
        if self.cfg.outlier_every and st.frames % self.cfg.outlier_every == 0:
            reset = self.remove_outliers()
        st.processing_ms = (time.perf_counter() - t0) * 1000
        st.updated_at = time.time()
        return new_idx, reset

    def remove_outliers(self) -> bool:
        """Drop points with fewer than `outlier_min_neighbors` other points inside `outlier_radius_m`.

        Uses a dense voxel-neighbour count over the cloud bounding box (sparse-safe fall-back: skip).
        """
        idx = self.alive()
        if len(idx) < 50:
            return False
        p = self.xyz[idx]
        r = self.cfg.outlier_radius_m
        lo = np.floor(p.min(axis=0) / r).astype(np.int64) - 1
        hi = np.floor(p.max(axis=0) / r).astype(np.int64) + 1
        dims = tuple((hi - lo + 1).tolist())
        if int(np.prod(dims)) > self.cfg.outlier_grid_cells:
            self.stats.last_outlier_pass = time.time()
            return False
        if np.prod(dims) < 2:
            return False
        acc = np.zeros((int(dims[0]) + 2, int(dims[1]) + 2, int(dims[2]) + 2), np.int32)
        g = np.floor(p / r).astype(np.int64) - lo
        np.add.at(acc, (g[:, 0], g[:, 1], g[:, 2]), 1)
        nb = np.zeros_like(acc)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    nb[1:-1, 1:-1, 1:-1] += acc[1 + dx: acc.shape[0] - 1 + dx, 1 + dy: acc.shape[1] - 1 + dy, 1 + dz: acc.shape[2] - 1 + dz]
        neigh = nb[g[:, 0] + 1, g[:, 1] + 1, g[:, 2] + 1] - 1
        dead = idx[neigh < self.cfg.outlier_min_neighbors]
        self.stats.last_outlier_pass = time.time()
        if not len(dead):
            return False
        self.cnt[dead] = 0
        self.stats.points_dropped_outlier += int(len(dead))
        # compact free slots only when they become significant
        if int((self.cnt[: self.n] == 0).sum()) > max(1024, self.n // 4):
            self._compact()
        return True

    def _compact(self):
        alive = self.alive()
        self.xyz[: len(alive)] = self.xyz[alive]
        self.rgb[: len(alive)] = self.rgb[alive]
        self.cnt[: len(alive)] = self.cnt[alive]
        self.first_seq[: len(alive)] = self.first_seq[alive]
        self.first_t[: len(alive)] = self.first_t[alive]
        self.n = len(alive)
        self.index = {}
        keys = _key(*np.floor(self.xyz[: self.n] / self.cfg.voxel_m).astype(np.int64).T)
        for k, i in zip(keys.tolist(), range(self.n)):
            self.index[int(k)] = i

    # ------------------------------------------------------------------ export
    def to_arrays(self):
        i = self.alive()
        return self.xyz[i].copy(), self.rgb[i].copy(), self.cnt[i].copy(), self.first_t[i].copy()

    def meta(self):
        st = asdict(self.stats)
        st.update(voxel_m=self.cfg.voxel_m, points=self.n, alive=int(len(self.alive())), config=asdict(self.cfg),
                  frame="city local ENU metres (x=East, y=North, z=Up)")
        return st


# --------------------------------------------------------------------------- TSDF
class TSDFVolume:
    """Projective TSDF fusion (curless-levoy style) on a dense grid with surface-nets extraction."""

    def __init__(self, origin, length, voxel=0.05, trunc=4.0, max_weight=60.0):
        self.origin = np.asarray(origin, np.float64)
        self.voxel = float(voxel)
        self.dims = np.maximum(2, np.ceil(np.asarray(length, np.float64) / self.voxel).astype(int) + 1)
        self.tsdf = np.ones(tuple(self.dims), np.float32)
        self.weight = np.zeros(tuple(self.dims), np.float32)
        self.color = np.zeros(tuple(self.dims) + (3,), np.float32)
        self.trunc = float(trunc)
        self.max_w = float(max_weight)
        self.frames = 0
        self.mesh_stats: dict = {}

    def integrate(self, depth, K, pose, color=None, min_depth=0.2, max_depth=9.0):
        """depth: (h,w) metres (<=0 invalid). K: fx,fy,cx,cy. pose: 4x4 cam->world."""
        depth = np.asarray(depth, np.float32)
        fx, fy, cx, cy = K
        R, t = pose[:3, :3], pose[:3, 3]
        gi = np.indices(tuple(self.dims), dtype=np.float32).reshape(3, -1).T  # (N,3)
        Xw = self.origin + gi * self.voxel
        Xc = (Xw - t) @ R  # = R^T (X - t)
        z = Xc[:, 2]
        ok = z > 1e-3
        u = np.zeros_like(z); v = np.zeros_like(z)
        u[ok] = fx * Xc[ok, 0] / z[ok] + cx
        v[ok] = fy * Xc[ok, 1] / z[ok] + cy
        h, w = depth.shape
        ok &= (u >= 0) & (u < w - 1) & (v >= 0) & (v < h - 1)
        ui = np.clip(np.round(u).astype(np.int64), 0, w - 1)
        vi = np.clip(np.round(v).astype(np.int64), 0, h - 1)
        d = depth[vi, ui]
        ok &= (d > min_depth) & (d < max_depth)
        dist = d - z
        ok &= dist >= -self.trunc
        idx = np.flatnonzero(ok)
        if not len(idx):
            return 0
        sdf = np.clip(dist[idx] / self.trunc, -1.0, 1.0).astype(np.float32)
        w_old = self.weight.ravel()[idx]
        self.tsdf.ravel()[idx] = (self.tsdf.ravel()[idx] * w_old + sdf) / (w_old + 1.0)
        self.weight.ravel()[idx] = np.minimum(w_old + 1.0, self.max_w)
        if color is not None:
            c = np.asarray(color, np.float32)[vi[idx], ui[idx]] / 255.0
            self.color.reshape(-1, 3)[idx] = (self.color.reshape(-1, 3)[idx] * w_old[:, None] + c) / (w_old[:, None] + 1.0)
        self.frames += 1
        return int(len(idx))

    def observed(self):
        return self.weight > 0

    def coverage(self):
        return float(self.observed().mean())

    def extract_mesh(self):
        """Surface nets over the zero crossing. Returns (vertices (M,3) world, faces (K,3), confidence (M,))."""
        F = self.tsdf
        W = self.weight
        inside = F < 0
        # edges crossing per axis (edge starts at lattice point (i,j,k))
        cx = (inside[:-1] ^ inside[1:])
        cy = (inside[:, :-1] ^ inside[:, 1:])
        cz = (inside[:, :, :-1] ^ inside[:, :, 1:])
        # keep only crossings between two observed voxels (never the rear of the truncation band)
        cx &= (W[:-1] > 0) & (W[1:] > 0)
        cy &= (W[:, :-1] > 0) & (W[:, 1:] > 0)
        cz &= (W[:, :, :-1] > 0) & (W[:, :, 1:] > 0)
        cell = np.zeros(F.shape, bool)
        for axis, m in ((0, cx), (1, cy), (2, cz)):
            sl = [slice(None)] * 3; sl[axis] = slice(None, -1)
            cell[tuple(sl)] |= m
        cell_idx = np.full(cell.shape, -1, np.int64)
        n_cell = int(cell.sum())
        if n_cell == 0:
            return np.zeros((0, 3)), np.zeros((0, 3), np.int64), np.zeros(0)
        cell_idx[cell] = np.arange(n_cell)
        acc = np.zeros((n_cell, 3))
        cnt = np.zeros(n_cell)

        def edges(mask, axis):
            i, j, k = np.nonzero(mask)
            f0 = F[(i, j, k)]
            f1 = F[(i + (axis == 0), j + (axis == 1), k + (axis == 2))]
            s = f0 / (f0 - f1 + 1e-12)
            pos = np.c_[i + (s if axis == 0 else 0.5), j + (s if axis == 1 else 0.5), k + (s if axis == 2 else 0.5)]
            ci = cell_idx[i, j, k]
            np.add.at(acc, ci, pos)
            np.add.at(cnt, ci, 1)

        for axis, m in ((0, cx), (1, cy), (2, cz)):
            if m.any():
                edges(m, axis)
        verts = self.origin + (acc / np.maximum(cnt, 1)[:, None]) * self.voxel
        cc = np.argwhere(cell_idx >= 0)
        conf = W[cc[:, 0], cc[:, 1], cc[:, 2]].astype(np.float64) / self.max_w
        faces = []
        # x-edges: quad through the 4 cells (i, j-1|j, k-1|k)
        for axis, m in ((0, cx), (1, cy), (2, cz)):
            i, j, k = np.nonzero(m)
            if not len(i):
                continue
            # the two cells along each of the two other axes
            others = [ax for ax in (0, 1, 2) if ax != axis]
            c = np.c_[i, j, k]
            quad = []
            for o1 in (-1, 0):
                for o2 in (-1, 0):
                    q = c.copy()
                    q[:, others[0]] += o1
                    q[:, others[1]] += o2
                    valid = np.all((q >= 0) & (q < np.array(cell.shape)), axis=1)
                    v = np.full(len(q), -1, np.int64)
                    v[valid] = cell_idx[q[valid, 0], q[valid, 0] * 0 + q[valid, 1], q[valid, 2]]
                    quad.append(v)
            okq = np.all(np.stack(quad) >= 0, axis=0)
            # order the 4 cells around the edge: (o1,o2) = (-1,-1),(-1,0),(0,0),(0,-1)
            order = [0, 1, 3, 2]
            q = np.stack([quad[o] for o in order], axis=1)[okq]
            f0 = F[(i, j, k)][okq]
            a, b, c_, d = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
            flip = f0 < 0
            tri = np.where(flip[:, None], np.c_[a, c_, b], np.c_[a, b, c_])
            tri2 = np.where(flip[:, None], np.c_[a, d, c_], np.c_[a, c_, d])
            faces.append(np.vstack([tri, tri2]))
        faces = np.vstack(faces) if faces else np.zeros((0, 3), np.int64)
        self.mesh_stats = dict(vertices=int(len(verts)), triangles=int(len(faces)), method="surface-nets on TSDF", coverage=float(self.coverage()))
        return verts, faces, conf


def occupancy_mesh(xyz, voxel=0.1, min_count=1):
    """Surface-nets mesh over *occupied* voxels of a point cloud (unobserved space stays empty).

    Returns verts (world), faces, count-per-vertex."""
    xyz = np.asarray(xyz, np.float64)
    if not len(xyz):
        return np.zeros((0, 3)), np.zeros((0, 3), np.int64), np.zeros(0)
    keys = np.floor(xyz / voxel).astype(np.int64)
    uniq, inv, cnt = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    lo = uniq.min(axis=0) - 1
    dims = tuple((uniq.max(axis=0) - lo + 3).tolist())
    if np.prod(dims) > 96_000_000:
        raise ValueError("occupancy grid too large; increase voxel")
    occ = np.zeros(dims, np.float32)
    occ[(uniq - lo)[:, 0], (uniq - lo)[:, 1], (uniq - lo)[:, 2]] = np.minimum(cnt, 255)
    F = 1.0 - occ  # observed -> negative (inside), unobserved -> +1
    F = np.pad(F, 1)
    inside = F < 0
    cell = np.zeros(F.shape, bool)
    masks = [inside[:-1] ^ inside[1:], inside[:, :-1] ^ inside[:, 1:], inside[:, :, :-1] ^ inside[:, :, 1:]]
    for axis, m in enumerate(masks):
        sl = [slice(None)] * 3; sl[axis] = slice(None, -1)
        cell[tuple(sl)] |= m
    cell_idx = np.full(cell.shape, -1, np.int64)
    n = int(cell.sum())
    cell_idx[cell] = np.arange(n)
    acc = np.zeros((n, 3)); ccount = np.zeros(n)
    origin = (lo - 1) * voxel
    for axis, m in enumerate(masks):
        i, j, k = np.nonzero(m)
        if not len(i):
            continue
        f0 = F[(i, j, k)]; f1 = F[(i + (axis == 0), j + (axis == 1), k + (axis == 2))]
        s = np.clip(f0 / (f0 - f1 + 1e-12), 0, 1)
        pos = np.c_[i + (s if axis == 0 else 0.5), j + (s if axis == 1 else 0.5), k + (s if axis == 2 else 0.5)]
        ci = cell_idx[i, j, k]
        np.add.at(acc, ci, pos); np.add.at(ccount, ci, 1)
    verts = origin + acc / np.maximum(ccount, 1)[:, None] * voxel
    occv = np.zeros(n)
    cc = np.argwhere(cell_idx >= 0)
    occv = occ[cc[:, 0], cc[:, 1], cc[:, 2]]
    faces = []
    for axis, m in enumerate(masks):
        i, j, k = np.nonzero(m)
        if not len(i):
            continue
        c = np.c_[i, j, k]
        others = [ax for ax in (0, 1, 2) if ax != axis]
        quad = []
        for o1 in (-1, 0):
            for o2 in (-1, 0):
                q = c.copy(); q[:, others[0]] += o1; q[:, others[1]] += o2
                valid = np.all((q >= 0) & (q < np.array(cell.shape)), axis=1)
                v = np.full(len(q), -1, np.int64)
                v[valid] = cell_idx[q[valid, 0], q[valid, 1], q[valid, 2]]
                quad.append(v)
        okq = np.all(np.stack(quad) >= 0, axis=0)
        q = np.stack([quad[o] for o in (0, 1, 3, 2)], axis=1)[okq]
        f0 = F[(i, j, k)][okq]
        a, b, c_, d = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
        flip = f0 < 0
        faces.append(np.vstack([np.where(flip[:, None], np.c_[a, c_, b], np.c_[a, b, c_]), np.where(flip[:, None], np.c_[a, d, c_], np.c_[a, c_, d])]))
    faces = np.vstack(faces) if faces else np.zeros((0, 3), np.int64)
    return verts, faces, occv


# ------------------------------------------------------------------------ export
def write_ply(xyz, rgb=None, extra=None, comments=()):
    xyz = np.asarray(xyz, "<f4"); n = len(xyz)
    fields = [("x", "<f4"), ("y", "<f4"), ("z", "<f4")]
    arrays = [xyz[:, 0], xyz[:, 1], xyz[:, 2]]
    if rgb is not None:
        rgb = np.asarray(rgb, "u1").reshape(-1, 3)
        for k, name in enumerate("rgb"):
            fields.append((name, "u1")); arrays.append(rgb[:, k])
    if extra:
        for name, arr, dt in extra:
            fields.append((name, dt)); arrays.append(np.asarray(arr, dt))
    types = {"<f4": "float", "u1": "uchar", "<u4": "uint", "<f8": "double", "u2": "ushort", "<i4": "int"}
    head = ["ply", "format binary_little_endian 1.0"] + [f"comment {c}" for c in comments] + [f"element vertex {n}"]
    head += [f"property {types[dt]} {nm}" for nm, dt in fields] + ["end_header"]
    rec = np.empty(n, dtype=[(nm, dt) for nm, dt in fields])
    for (nm, _), a in zip(fields, arrays):
        rec[nm] = a
    return ("\n".join(head) + "\n").encode("utf-8") + rec.tobytes()


def write_pcd(xyz, rgb=None, comments=()):
    xyz = np.asarray(xyz, "<f4"); n = len(xyz)
    head = ["# .PCD v0.7 - Point Cloud Data file format", "VERSION 0.7"] + [f"# {c}" for c in comments]
    fields, sizes, types, counts = ["x", "y", "z"], [4, 4, 4], ["F", "F", "F"], [1, 1, 1]
    rec = np.empty(n, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4")])
    rec["x"], rec["y"], rec["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    if rgb is not None:
        rgb = np.asarray(rgb, "u1").reshape(-1, 3).astype(np.uint32)
        packed = rgb[:, 0] | (rgb[:, 1] << 8) | (rgb[:, 2] << 16)
        rec2 = np.empty(n, dtype=rec.dtype.descr + [("rgb", "<f4")])
        for nm in ("x", "y", "z"):
            rec2[nm] = rec[nm]
        rec2["rgb"] = packed.view("<f4")
        rec = rec2
        fields.append("rgb"); sizes.append(4); types.append("F"); counts.append(1)
    head += ["FIELDS " + " ".join(fields), "SIZE " + " ".join(map(str, sizes)), "TYPE " + " ".join(types), "COUNT " + " ".join(map(str, counts)),
             "WIDTH", str(n), "HEIGHT 1", "VIEWPOINT 0 0 0 1 0 0 0", f"POINTS {n}", "DATA binary"]
    return ("\n".join(head) + "\n").encode("utf-8") + rec.tobytes()


def write_obj(xyz, faces=None, rgb=None, comments=()):
    out = io.StringIO()
    out.write("# OBJ export\n")
    for c in comments:
        out.write(f"# {c}\n")
    xyz = np.asarray(xyz, np.float64)
    for i, p in enumerate(xyz):
        if rgb is not None:
            c = np.asarray(rgb, np.uint8)[i] / 255.0
            out.write(f"v {p[0]:.4f} {p[1]:.4f} {p[2]:.4f} {c[0]:.4f} {c[1]:.4f} {c[2]:.4f}\n")
        else:
            out.write(f"v {p[0]:.4f} {p[1]:.4f} {p[2]:.4f}\n")
    if faces is not None:
        for f in np.asarray(faces, np.int64) + 1:
            out.write(f"f {f[0]} {f[1]} {f[2]}\n")
    return out.getvalue().encode("utf-8")


def write_glb(xyz, faces=None, rgb=None, name="LyonCity reconstruction", y_up=True, extras=None):
    """Minimal glTF 2.0 binary writer (POSITION, COLOR_0, indices)."""
    xyz = np.asarray(xyz, "<f4")
    if y_up:  # local ENU (x East, y North, z Up) -> glTF (x, z, -y)
        xyz = np.ascontiguousarray(xyz[:, [0, 2, 1]] * np.array([1, 1, -1], np.float32))
    if rgb is None:
        rgb = np.full((len(xyz), 3), 200, np.uint8)
    rgb = np.asarray(rgb, np.uint8).reshape(-1, 3)
    c = rgb / 255.0
    lin = np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4).astype("<f4")
    pos_b = xyz.tobytes(); col_b = lin.tobytes()
    chunks = [pos_b, col_b]
    views = [dict(buffer=0, byteOffset=0, byteLength=len(pos_b), target=34962), dict(buffer=0, byteOffset=len(pos_b), byteLength=len(col_b), target=34962)]
    accs = [dict(bufferView=0, componentType=5126, type="VEC3", count=len(xyz), min=xyz.min(axis=0).tolist(), max=xyz.max(axis=0).tolist()),
            dict(bufferView=1, componentType=5126, type="VEC3", count=len(xyz))]
    prim = dict(attributes=dict(POSITION=0, COLOR_0=1), material=0)
    off = len(pos_b) + len(col_b)
    if faces is not None and len(faces):
        faces = np.asarray(faces, "<u4").reshape(-1, 3)
        off += -off % 4
        chunks.append(b"\0" * (off - len(pos_b) - len(col_b)) + faces.tobytes())
        views.append(dict(buffer=0, byteOffset=off, byteLength=faces.nbytes, target=34963))
        accs.append(dict(bufferView=len(views) - 1, componentType=5125, type="SCALAR", count=faces.size))
        prim["indices"] = len(accs) - 1
    doc = dict(asset=dict(version="2.0", generator="LyonCity_V2 ground station"), scene=0, scenes=[dict(nodes=[0])], nodes=[dict(mesh=0, name=name)],
               meshes=[dict(primitives=[prim])], materials=[dict(doubleSided=True, pbrMetallicRoughness=dict(metallicFactor=0, roughnessFactor=1))],
               buffers=[dict(byteLength=sum(len(c) for c in chunks))], bufferViews=views, accessors=accs)
    if extras:
        doc["extras"] = extras
    js = json.dumps(doc, separators=(",", ":")).encode("utf-8")
    js += b" " * (-len(js) % 4)
    bin_ = b"".join(chunks)
    return struct.pack("<4sIII4s", b"glTF", 2, 12 + 8 + len(js) + len(bin_), len(js), b"JSON") + js + struct.pack("<I4s", len(bin_), b"BIN\0") + bin_
