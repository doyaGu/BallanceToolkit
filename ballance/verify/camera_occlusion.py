"""Independent 4-way overhead camera occlusion analysis for Ballance levels.

Grounds all camera offsets, elevation angles, and 90-degree rotations in
retail `3D Entities/Camera.nmo` (`InGameCam` + `Cam_Pos` at (+22, +35, 0)
relative to `Cam_Target`, rotated ±90° about Y by `Cam Navigation` in
`Gameplay.nmo`). Uses vectorized Möller–Trumbore ray-triangle intersections
with per-entity AABB broad-phase culling over visible scene geometry.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
import math
from typing import Any, Iterable, Sequence

import numpy as np

from ..core.nmo_native import NativeSceneBvh, has_native_scene_query
from ..game.catalog import CAMERA_DIRECTIONS, CAMERA_RULES
from ..game.measures import BALL_RADIUS
from ..extract.scene import SceneObject

__all__ = [
    'CAMERA_DIRECTION_ORDER',
    'CameraSample',
    'analyze_camera_occlusion',
    'extract_sample_points',
    'hotspot_points',
]

CAMERA_DIRECTION_ORDER: tuple[str, ...] = tuple(CAMERA_DIRECTIONS.keys())

_OCCLUSION_SPEC: dict[str, Any] = dict(CAMERA_RULES['occlusion'])  # type: ignore[arg-type]
_DEFAULT_SAMPLE_STEP = float(_OCCLUSION_SPEC['sample_step'])
_DEFAULT_BALL_RAY_RADIUS_SCALE = float(_OCCLUSION_SPEC['ball_ray_radius_scale'])
_DEFAULT_SELF_CLEARANCE = float(_OCCLUSION_SPEC['self_clearance_radius'])
_DEFAULT_OCCLUDED_FRACTION = float(_OCCLUSION_SPEC['occluded_ray_fraction'])
_DEFAULT_LOOKAHEAD_DIST = float(_OCCLUSION_SPEC.get('lookahead_distance', 5.0))
_DEFAULT_MAX_CHAIN_GAP = float(_OCCLUSION_SPEC.get('max_chain_gap', 6.5))
_STANDALONE_MIN_TRI_AREA = float(_OCCLUSION_SPEC.get('standalone_min_triangle_area', 0.35))
_IGNORED_PREFIXES: tuple[str, ...] = tuple(_OCCLUSION_SPEC['ignored_object_prefixes'])
_IGNORED_OCCLUDER_GROUPS = frozenset(_OCCLUSION_SPEC.get('ignored_occluder_groups', ()))
_DRIVABLE_SURFACE_GROUPS = frozenset(_OCCLUSION_SPEC.get('drivable_surface_groups', ()))
_MARKER_GROUPS = frozenset({'PS_Levelstart', 'PC_Checkpoints', 'PR_Resetpoints', 'PE_Levelende'})
_TRACK_GROUPS = frozenset({'Phys_Floors', 'Phys_FloorRails'})


@dataclass(frozen=True, slots=True)
class CameraSample:
    """One 3D ball-surface sample point evaluated from all four camera directions."""

    position: tuple[float, float, float]
    label: str = ''
    chain_id: str = ''
    heading: tuple[float, float] | None = None
    slope: float = 0.0


@dataclass(slots=True)
class _MeshOccluder:
    name: str
    bmin: np.ndarray  # (3,)
    bmax: np.ndarray  # (3,)
    v0: np.ndarray  # (N, 3)
    e1: np.ndarray  # (N, 3)
    e2: np.ndarray  # (N, 3)
    n_tri: np.ndarray  # (N, 3) = cross(e1, e2)
    dot_v0_n: np.ndarray  # (N,) = dot(v0, n_tri)


class _SceneRayIndex:
    """Native libnmo BVH (or vectorized NumPy fallback) ray-triangle occluder index."""

    def __init__(
        self,
        scene: Sequence[SceneObject],
        *,
        ignored_prefixes: Sequence[str] = _IGNORED_PREFIXES,
    ) -> None:
        self._meshes: list[_MeshOccluder] = []
        self._names: list[str] = []
        self._bounds: list[tuple[np.ndarray, np.ndarray]] = []
        self._bvh: NativeSceneBvh | None = None
        prefixes = tuple(ignored_prefixes)

        use_native = has_native_scene_query()
        native_tri_chunks: list[np.ndarray] = []
        native_id_chunks: list[np.ndarray] = []

        for obj in scene:
            if not obj.visible or obj.triangle_count == 0:
                continue
            if any(obj.name.startswith(p) for p in prefixes):
                continue
            if _IGNORED_OCCLUDER_GROUPS.intersection(obj.groups) and not _TRACK_GROUPS.intersection(
                obj.groups
            ):
                continue

            mesh_idx = len(self._names)
            packed_geom = obj.packed
            if packed_geom is not None:
                arr32 = packed_geom.positions
                bmin = np.asarray(packed_geom.bbox_min, dtype=np.float64)
                bmax = np.asarray(packed_geom.bbox_max, dtype=np.float64)
                self._names.append(obj.name)
                self._bounds.append((bmin, bmax))
                if use_native:
                    native_tri_chunks.append(arr32)
                    native_id_chunks.append(np.full(arr32.shape[0], mesh_idx, dtype=np.uint32))
                else:
                    arr = arr32.astype(np.float64)
                    v0 = arr[:, 0, :]
                    e1 = arr[:, 1, :] - v0
                    e2 = arr[:, 2, :] - v0
                    n_tri = np.cross(e1, e2)
                    dot_v0_n = np.einsum('ij,ij->i', v0, n_tri)
                    self._meshes.append(
                        _MeshOccluder(
                            name=obj.name,
                            bmin=bmin,
                            bmax=bmax,
                            v0=v0,
                            e1=e1,
                            e2=e2,
                            n_tri=n_tri,
                            dot_v0_n=dot_v0_n,
                        )
                    )
                continue

            tris = [t.points for t in obj.triangles if len(t.points) == 3]
            if not tris:
                continue

            if use_native:
                arr32 = np.asarray(tris, dtype=np.float32)  # (N, 3, 3)
                flat32 = arr32.reshape(-1, 3)
                self._names.append(obj.name)
                self._bounds.append(
                    (
                        flat32.min(axis=0).astype(np.float64),
                        flat32.max(axis=0).astype(np.float64),
                    )
                )
                native_tri_chunks.append(arr32)
                native_id_chunks.append(np.full(arr32.shape[0], mesh_idx, dtype=np.uint32))
            else:
                arr = np.asarray(tris, dtype=np.float64)  # (N, 3, 3)
                v0 = arr[:, 0, :]
                e1 = arr[:, 1, :] - v0
                e2 = arr[:, 2, :] - v0
                n_tri = np.cross(e1, e2)
                dot_v0_n = np.einsum('ij,ij->i', v0, n_tri)
                flat = arr.reshape(-1, 3)
                bmin = flat.min(axis=0)
                bmax = flat.max(axis=0)
                self._names.append(obj.name)
                self._bounds.append((bmin, bmax))
                self._meshes.append(
                    _MeshOccluder(
                        name=obj.name,
                        bmin=bmin,
                        bmax=bmax,
                        v0=v0,
                        e1=e1,
                        e2=e2,
                        n_tri=n_tri,
                        dot_v0_n=dot_v0_n,
                    )
                )

        if use_native and native_tri_chunks:
            all_tris = np.ascontiguousarray(np.concatenate(native_tri_chunks, axis=0), dtype=np.float32)
            all_ids = np.ascontiguousarray(np.concatenate(native_id_chunks, axis=0), dtype=np.uint32)
            self._bvh = NativeSceneBvh.create(all_tris, all_ids)
            if self._bvh is None:
                # Defensive fallback if library became unavailable mid-call.
                for idx_i, (arr32, name, (bmin, bmax)) in enumerate(
                    zip(native_tri_chunks, self._names, self._bounds)
                ):
                    arr = arr32.astype(np.float64)
                    v0 = arr[:, 0, :]
                    e1 = arr[:, 1, :] - v0
                    e2 = arr[:, 2, :] - v0
                    n_tri = np.cross(e1, e2)
                    dot_v0_n = np.einsum('ij,ij->i', v0, n_tri)
                    self._meshes.append(
                        _MeshOccluder(
                            name=name,
                            bmin=bmin,
                            bmax=bmax,
                            v0=v0,
                            e1=e1,
                            e2=e2,
                            n_tri=n_tri,
                            dot_v0_n=dot_v0_n,
                        )
                    )

    def close(self) -> None:
        if self._bvh is not None:
            self._bvh.close()
            self._bvh = None

    @property
    def uses_native_bvh(self) -> bool:
        return self._bvh is not None

    @property
    def occluder_count(self) -> int:
        return len(self._names)

    def mesh_name(self, idx: int) -> str:
        return self._names[idx]

    def mesh_bounds(self, name: str) -> tuple[float, float, float, float, float, float] | None:
        lo: np.ndarray | None = None
        hi: np.ndarray | None = None
        for mname, (bmin, bmax) in zip(self._names, self._bounds):
            if mname == name:
                lo = bmin.copy() if lo is None else np.minimum(lo, bmin)
                hi = bmax.copy() if hi is None else np.maximum(hi, bmax)
        if lo is None or hi is None:
            return None
        return (
            float(lo[0]),
            float(hi[0]),
            float(lo[1]),
            float(hi[1]),
            float(lo[2]),
            float(hi[2]),
        )

    def cast_batch(
        self,
        origins: np.ndarray,
        direction: np.ndarray,
        t_min: float,
        t_max: float,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Cast `M` parallel rays sharing one unit `direction` against all visible meshes.

        Delegates to `libnmo`'s C17 binned-SAH BVH when available, otherwise runs
        vectorized BLAS Möller–Trumbore intersection. Returns `(best_t, best_mesh_idx)`
        where misses have `best_mesh_idx[i] == -1`.
        """
        m = int(origins.shape[0])
        if m == 0 or t_max <= t_min or not self._names:
            return (
                np.full(m, float(t_max), dtype=np.float64),
                np.full(m, -1, dtype=np.int32),
            )
        if self._bvh is not None:
            hit_t, hit_obj = self._bvh.cast_parallel_batch(origins, direction, t_min, t_max)
            return hit_t.astype(np.float64), hit_obj

        best_t = np.full(m, float(t_max), dtype=np.float64)
        best_mesh = np.full(m, -1, dtype=np.int32)

        d = np.asarray(direction, dtype=np.float64)
        eps = 1e-9
        zero_axes = np.abs(d) <= 1e-12
        inv_d = np.where(zero_axes, 0.0, 1.0 / np.where(zero_axes, 1.0, d))

        for mesh_idx, mesh in enumerate(self._meshes):
            # Vectorized AABB slab culling over all M rays for this mesh.
            tmin_box = np.full(m, float(t_min), dtype=np.float64)
            tmax_box = best_t.copy()
            axis_ok = np.ones(m, dtype=bool)
            for axis in range(3):
                if zero_axes[axis]:
                    axis_ok &= (origins[:, axis] >= mesh.bmin[axis] - 1e-6) & (
                        origins[:, axis] <= mesh.bmax[axis] + 1e-6
                    )
                else:
                    t1 = (mesh.bmin[axis] - origins[:, axis]) * inv_d[axis]
                    t2 = (mesh.bmax[axis] - origins[:, axis]) * inv_d[axis]
                    tmin_box = np.maximum(tmin_box, np.minimum(t1, t2))
                    tmax_box = np.minimum(tmax_box, np.maximum(t1, t2))
            cand = np.flatnonzero(axis_ok & (tmax_box >= tmin_box))
            if cand.size == 0:
                continue

            # Precompute direction-dependent Möller–Trumbore terms ONCE per mesh.
            h = np.cross(d, mesh.e2)  # (N, 3)
            a = np.einsum('ij,ij->i', mesh.e1, h)
            valid = np.abs(a) > eps
            if not np.any(valid):
                continue

            v0_v = mesh.v0[valid]
            e1_v = mesh.e1[valid]
            h_v = h[valid]
            f_v = 1.0 / a[valid]
            n_v = mesh.n_tri[valid]
            dot_v0_n = mesh.dot_v0_n[valid]

            dot_v0_h = np.einsum('ij,ij->i', v0_v, h_v)
            e1_x_d = np.cross(e1_v, d)
            dot_v0_e1d = np.einsum('ij,ij->i', v0_v, e1_x_d)
            nv = int(v0_v.shape[0])

            # Chunk candidate rays so intermediate (K, Nv) buffers stay <= ~2 MB.
            chunk_size = max(1, min(512, 262144 // max(nv, 1)))
            for start in range(0, int(cand.size), chunk_size):
                c_ids = cand[start : start + chunk_size]
                o_chunk = origins[c_ids]  # (K, 3)

                u = (o_chunk @ h_v.T - dot_v0_h) * f_v  # (K, Nv)
                mask = (u >= -1e-6) & (u <= 1.0 + 1e-6)
                if not np.any(mask):
                    continue
                v = (o_chunk @ e1_x_d.T - dot_v0_e1d) * f_v  # (K, Nv)
                mask &= (v >= -1e-6) & ((u + v) <= 1.0 + 1e-6)
                if not np.any(mask):
                    continue

                hits_r, hits_tri = np.nonzero(mask)
                r_global = c_ids[hits_r]
                t_hit = f_v[hits_tri] * (
                    np.einsum('ij,ij->i', o_chunk[hits_r], n_v[hits_tri]) - dot_v0_n[hits_tri]
                )
                valid_hit = (t_hit >= t_min) & (t_hit <= best_t[r_global])
                if not np.any(valid_hit):
                    continue
                for rg, tv in zip(r_global[valid_hit].tolist(), t_hit[valid_hit].tolist()):
                    if tv < best_t[rg]:
                        best_t[rg] = tv
                        best_mesh[rg] = mesh_idx

        return best_t, best_mesh

    def cast(
        self,
        origin: np.ndarray,
        direction: np.ndarray,
        t_min: float,
        t_max: float,
    ) -> tuple[float, str] | None:
        """Return `(hit_distance, object_name)` for the nearest occluding triangle, or None."""
        best_t, best_mesh = self.cast_batch(
            np.asarray(origin, dtype=np.float64).reshape(1, 3), direction, t_min, t_max
        )
        m_idx = int(best_mesh[0])
        if m_idx < 0:
            return None
        return float(best_t[0]), self._names[m_idx]


def _resample_segment(
    start: Sequence[float],
    end: Sequence[float],
    step: float,
    label: str,
    *,
    chain_id: str = '',
) -> list[CameraSample]:
    ax, ay, az = float(start[0]), float(start[1]), float(start[2])
    bx, by, bz = float(end[0]), float(end[1]), float(end[2])
    dx, dy, dz = bx - ax, by - ay, bz - az
    horiz = math.hypot(dx, dz)
    dist = math.sqrt(dx * dx + dy * dy + dz * dz)
    heading = (dx / horiz, dz / horiz) if horiz > 1e-6 else None
    slope = (dy / horiz) if horiz > 1e-6 else 0.0
    n = max(1, int(math.ceil(dist / max(step, 0.5))))
    out: list[CameraSample] = []
    for i in range(n + 1):
        t = i / n
        out.append(
            CameraSample(
                (ax + dx * t, ay + dy * t, az + dz * t),
                label,
                chain_id=chain_id,
                heading=heading,
                slope=slope,
            )
        )
    return out


def _dedup_samples(samples: Iterable[CameraSample], cell: float = 1.0) -> list[CameraSample]:
    seen: set[tuple[str, int, int, int]] = set()
    out: list[CameraSample] = []
    inv = 1.0 / max(cell, 0.25)
    for sample in samples:
        x, y, z = sample.position
        key = (sample.chain_id, round(x * inv), round(y * inv), round(z * inv))
        if key not in seen:
            seen.add(key)
            out.append(sample)
    return out


def extract_sample_points(
    scene: Sequence[SceneObject],
    layout: Any = None,
    *,
    sample_step: float = _DEFAULT_SAMPLE_STEP,
) -> list[CameraSample]:
    """Extract navigable 3D ball-surface sample points from a `Layout` or standalone scene."""
    raw: list[CameraSample] = []
    if layout is not None:
        for seg in getattr(layout, 'main_segments', ()):
            start = seg.get('start_pos')
            end = seg.get('end_pos')
            if start and end and len(start) >= 3 and len(end) >= 3:
                label = str(seg.get('entity_id') or seg.get('what') or 'main')
                raw.extend(_resample_segment(start, end, sample_step, label, chain_id='main'))
        for br in getattr(layout, 'branch_records', ()):
            bid = str(br.get('branch_id') or 'branch')
            for piece in br.get('pieces', ()):
                start = piece.get('start_pos')
                end = piece.get('end_pos')
                if start and end and len(start) >= 3 and len(end) >= 3:
                    label = str(piece.get('entity_id') or f'{bid}:{piece.get("what", "piece")}')
                    raw.extend(
                        _resample_segment(start, end, sample_step, label, chain_id=f'branch:{bid}')
                    )
        for passage in getattr(layout, 'passages', ()):
            pid = str(passage.get('id') or passage.get('owner') or 'passage')
            for key in ('start', 'end', 'center'):
                pt = passage.get(key)
                if pt and len(pt) >= 3:
                    raw.append(
                        CameraSample(
                            (float(pt[0]), float(pt[1]), float(pt[2])),
                            pid,
                            chain_id=f'passage:{pid}',
                        )
                    )
        if raw:
            return _dedup_samples(raw, cell=max(1.0, sample_step * 0.6))

    # Fallback for standalone `.nmo` files without a builder `Layout`:
    # sample markers + upward-facing drivable floor/rail triangle centroids.
    # Real Ballance levels distinguish drivable surfaces (`Shadow` / `Sound_RollID_*`)
    # from railings (`Sound_HitID_03` only) and scenery towers (`Phys_Floors` only).
    for obj in scene:
        if _MARKER_GROUPS.intersection(obj.groups):
            raw.append(CameraSample(tuple(float(v) for v in obj.at), obj.name))
    has_drivable_tags = any(
        obj.visible
        and _TRACK_GROUPS.intersection(obj.groups)
        and _DRIVABLE_SURFACE_GROUPS.intersection(obj.groups)
        for obj in scene
    )
    min_twice_area = _STANDALONE_MIN_TRI_AREA * 2.0
    for obj in scene:
        if not obj.visible or not _TRACK_GROUPS.intersection(obj.groups):
            continue
        if has_drivable_tags and not _DRIVABLE_SURFACE_GROUPS.intersection(obj.groups):
            continue
        if obj.packed is not None:
            if obj.packed.triangle_count == 0:
                continue
            pts = obj.packed.positions.astype(np.float64)
            u = pts[:, 1, :] - pts[:, 0, :]
            v = pts[:, 2, :] - pts[:, 0, :]
            nrm = np.cross(u, v)
            ln = np.linalg.norm(nrm, axis=1)
            ok = (ln >= min_twice_area) & (nrm[:, 1] > 0.5 * ln)
            if np.any(ok):
                centroids = pts[ok].mean(axis=1)
                for cx, cy, cz in centroids.tolist():
                    raw.append(CameraSample((cx, cy, cz), obj.name))
            continue
        for tri in obj.triangles:
            if len(tri.points) != 3:
                continue
            pa, pb, pc = tri.points
            ux, uy, uz = pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]
            vx, vy, vz = pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]
            nx = uy * vz - uz * vy
            ny = uz * vx - ux * vz
            nz = ux * vy - uy * vx
            ln = math.sqrt(nx * nx + ny * ny + nz * nz)
            if ln >= min_twice_area and ny / ln > 0.5:
                cx = (pa[0] + pb[0] + pc[0]) / 3.0
                cy = (pa[1] + pb[1] + pc[1]) / 3.0
                cz = (pa[2] + pb[2] + pc[2]) / 3.0
                raw.append(CameraSample((cx, cy, cz), obj.name))
    return _dedup_samples(raw, cell=max(2.0, sample_step))


def _bundle_offsets(
    direction_unit: np.ndarray,
    radius: float,
) -> list[np.ndarray]:
    up_hint = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    if abs(float(np.dot(direction_unit, up_hint))) > 0.98:
        up_hint = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    right = np.cross(direction_unit, up_hint)
    right /= np.linalg.norm(right)
    up = np.cross(right, direction_unit)
    up /= np.linalg.norm(up)
    zero = np.zeros(3, dtype=np.float64)
    return [zero, right * radius, -right * radius, up * radius, -up * radius]


def _heading_camera_roles(
    heading: tuple[float, float],
    dir_names: Sequence[str],
) -> tuple[str | None, str | None]:
    """Return `(trailing_dir, head_on_dir)` closest to `-heading` and `+heading`."""
    hx, hz = float(heading[0]), float(heading[1])
    hlen = math.hypot(hx, hz)
    if hlen <= 1e-6 or not dir_names:
        return None, None
    hx, hz = hx / hlen, hz / hlen
    best_trail: tuple[float, str] | None = None
    best_head: tuple[float, str] | None = None
    for dname in dir_names:
        dx, _dy, dz = CAMERA_DIRECTIONS[dname]
        dlen = math.hypot(dx, dz)
        if dlen <= 1e-6:
            continue
        ux, uz = dx / dlen, dz / dlen
        # Camera sits at `ball + (dx, dy, dz)`: behind ball means `(ux, uz) ≈ (-hx, -hz)`.
        dot_head = ux * hx + uz * hz
        if best_head is None or dot_head > best_head[0]:
            best_head = (dot_head, dname)
        dot_trail = -dot_head
        if best_trail is None or dot_trail > best_trail[0]:
            best_trail = (dot_trail, dname)
    return (
        best_trail[1] if best_trail is not None and best_trail[0] > 0.5 else None,
        best_head[1] if best_head is not None and best_head[0] > 0.5 else None,
    )


def _analyze_chains(
    samples: Sequence[CameraSample],
    sample_clear_dirs: Sequence[list[str]],
    sample_details: Sequence[dict[str, dict[str, Any]]],
    dir_names: Sequence[str],
    max_chain_gap: float,
) -> tuple[list[dict[str, Any]], dict[str, dict[str, Any]]]:
    """Evaluate path continuity: zero-overlap forced switches and minimum switches per chain."""
    grouped: dict[str, list[int]] = {}
    for idx, sample in enumerate(samples):
        if sample.chain_id:
            grouped.setdefault(sample.chain_id, []).append(idx)

    forced_findings: list[dict[str, Any]] = []
    chains_summary: dict[str, dict[str, Any]] = {}
    for cid, indices in grouped.items():
        if len(indices) < 2:
            chains_summary[cid] = {'samples': len(indices), 'forced_switches': 0, 'min_switches': 0}
            continue
        chain_forced = 0
        # Exact DP for minimum camera rotations along non-blind samples in this chain.
        dp: dict[str, int] | None = None
        for pos_i, s_idx in enumerate(indices):
            c_cur = sample_clear_dirs[s_idx]
            if pos_i > 0:
                prev_idx = indices[pos_i - 1]
                p0 = samples[prev_idx].position
                p1 = samples[s_idx].position
                step_dist = math.sqrt(
                    (p1[0] - p0[0]) ** 2 + (p1[1] - p0[1]) ** 2 + (p1[2] - p0[2]) ** 2
                )
                c_prev = sample_clear_dirs[prev_idx]
                if step_dist <= max_chain_gap and c_prev and c_cur and set(c_prev).isdisjoint(c_cur):
                    chain_forced += 1
                    blockers = sorted(
                        {
                            sample_details[s_idx][d]['primary_occluder']
                            for d in c_prev
                            if d in sample_details[s_idx]
                        }
                    )
                    forced_findings.append(
                        {
                            'kind': 'forced_switch',
                            'severity': 'error',
                            'chain_id': cid,
                            'from_sample_index': prev_idx,
                            'to_sample_index': s_idx,
                            'label': samples[s_idx].label,
                            'from_position': [round(v, 3) for v in p0],
                            'position': [round(v, 3) for v in p1],
                            'from_clear_directions': list(c_prev),
                            'to_clear_directions': list(c_cur),
                            'blocking_occluders': blockers,
                        }
                    )
            if not c_cur:
                dp = None
                continue
            if dp is None:
                dp = {d: 0 for d in c_cur}
            else:
                best_prev = min(dp.values())
                dp = {
                    d: min(dp.get(d, best_prev + 1), best_prev + 1)
                    for d in c_cur
                }
        chains_summary[cid] = {
            'samples': len(indices),
            'forced_switches': chain_forced,
            'min_switches': min(dp.values()) if dp else 0,
        }
    return forced_findings, chains_summary


def _build_suggestions(
    findings: Sequence[dict[str, Any]],
    index: _SceneRayIndex,
    limit: int = 8,
) -> list[dict[str, Any]]:
    """Aggregate actionable lateral/vertical clearance suggestions per offending occluder."""
    by_occ: dict[str, dict[str, Any]] = {}
    cam_h = float(CAMERA_RULES['height_offset'])  # type: ignore[arg-type]
    cam_d = float(CAMERA_RULES['horizontal_distance'])  # type: ignore[arg-type]

    for f in findings:
        pos = f['position']
        is_blind = f['kind'] == 'blind_spot'
        seen_in_sample: set[str] = set()
        for dname, det in f.get('details', {}).items():
            occ = str(det['primary_occluder'])
            rec = by_occ.setdefault(
                occ,
                {
                    'occluder': occ,
                    'sample_hits': 0,
                    'blind_spots_involved': 0,
                    'directions': Counter(),
                    'positions': [],
                },
            )
            rec['directions'][dname] += 1
            if occ not in seen_in_sample:
                seen_in_sample.add(occ)
                rec['sample_hits'] += 1
                if is_blind:
                    rec['blind_spots_involved'] += 1
                rec['positions'].append(pos)

    ranked = sorted(
        by_occ.values(),
        key=lambda r: (-r['blind_spots_involved'], -r['sample_hits'], r['occluder']),
    )
    suggestions: list[dict[str, Any]] = []
    for rec in ranked[:limit]:
        occ = rec['occluder']
        pts = rec['positions']
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        zs = [p[2] for p in pts]
        span = math.sqrt((max(xs) - min(xs)) ** 2 + (max(ys) - min(ys)) ** 2 + (max(zs) - min(zs)) ** 2)
        bounds = index.mesh_bounds(occ)
        actions: list[str] = []
        shift_x: float | None = None
        shift_z: float | None = None
        raise_y: float | None = None
        if bounds is not None:
            bx0, bx1, by0, by1, bz0, bz1 = bounds
            # Minimum lateral shift needed to pull occluder out of the affected track XZ footprint + margin.
            shift_pos_x = max(0.0, max(xs) + BALL_RADIUS * 2.0 - bx0)
            shift_neg_x = max(0.0, bx1 - (min(xs) - BALL_RADIUS * 2.0))
            shift_x = round(min(shift_pos_x, shift_neg_x), 2)
            shift_pos_z = max(0.0, max(zs) + BALL_RADIUS * 2.0 - bz0)
            shift_neg_z = max(0.0, bz1 - (min(zs) - BALL_RADIUS * 2.0))
            shift_z = round(min(shift_pos_z, shift_neg_z), 2)
            # Raising occluder above camera eye plane (`max(ys) + cam_h + 2`) clears overhead sightlines.
            target_y = max(ys) + cam_h + 2.0
            if by0 < target_y:
                raise_y = round(target_y - by0, 2)
            # Smaller lateral shift direction first.
            if shift_x <= shift_z:
                actions.append(f'Shift {occ} laterally by ~{shift_x:.1f}u along X (or ~{shift_z:.1f}u along Z)')
            else:
                actions.append(f'Shift {occ} laterally by ~{shift_z:.1f}u along Z (or ~{shift_x:.1f}u along X)')
            if raise_y is not None and raise_y <= cam_h + 10.0:
                actions.append(f'Or raise {occ} by ~{raise_y:.1f}u (above InGameCam +{cam_h:.0f}u/+ {cam_d:.0f}u sightline)')
        suggestions.append(
            {
                'occluder': occ,
                'occluded_samples': rec['sample_hits'],
                'blind_spots_involved': rec['blind_spots_involved'],
                'affected_span_u': round(span, 2),
                'blocked_directions': dict(rec['directions']),
                'occluder_bounds': [round(v, 3) for v in bounds] if bounds is not None else None,
                'min_lateral_shift_x': shift_x,
                'min_lateral_shift_z': shift_z,
                'raise_above_camera_dy': raise_y,
                'recommended_actions': actions,
            }
        )
    return suggestions


def hotspot_points(
    report: dict[str, Any],
    *,
    limit: int = 3,
    min_separation: float = 18.0,
) -> list[dict[str, Any]]:
    """Select the top spatially distinct camera-occlusion hotspots for 2x2 POV inspection."""
    candidates: list[tuple[int, int, dict[str, Any]]] = []
    for f in report.get('findings', ()):
        kind = f.get('kind', '')
        priority = 0 if kind == 'blind_spot' else 2
        if f.get('lookahead_blocked') or f.get('head_on_only'):
            priority = min(priority, 1)
        occ_count = len(f.get('occluded_directions', ()))
        candidates.append((priority, -occ_count, f))
    for fs in report.get('forced_switch_findings', ()):
        candidates.append((1, -4, fs))

    candidates.sort(key=lambda item: (item[0], item[1]))
    chosen: list[dict[str, Any]] = []
    min_sep_sq = min_separation * min_separation
    for _, _, item in candidates:
        pos = item['position']
        if any(
            (pos[0] - c['position'][0]) ** 2
            + (pos[1] - c['position'][1]) ** 2
            + (pos[2] - c['position'][2]) ** 2
            < min_sep_sq
            for c in chosen
        ):
            continue
        chosen.append(item)
        if len(chosen) >= limit:
            break
    return chosen


def analyze_camera_occlusion(
    scene: Sequence[SceneObject],
    *,
    layout: Any = None,
    sample_points: Sequence[CameraSample | tuple[float, float, float]] | None = None,
    directions: Sequence[str] = CAMERA_DIRECTION_ORDER,
    sample_step: float = _DEFAULT_SAMPLE_STEP,
    self_clearance: float = _DEFAULT_SELF_CLEARANCE,
    occluded_ray_fraction: float = _DEFAULT_OCCLUDED_FRACTION,
    ball_ray_radius_scale: float = _DEFAULT_BALL_RAY_RADIUS_SCALE,
    lookahead_distance: float = _DEFAULT_LOOKAHEAD_DIST,
    max_chain_gap: float = _DEFAULT_MAX_CHAIN_GAP,
    strict: bool = False,
) -> dict[str, Any]:
    """Evaluate Ballance's 4-way overhead camera visibility, continuity, and lookahead.

    Each sample point is tested from every direction in `directions` (`+X`, `+Z`,
    `-X`, `-Z`) using a 5-ray bundle aimed at the ball sphere centered at
    `(x, y + BALL_RADIUS, z)`. When ordered chains or travel headings are present,
    also detects zero-overlap forced camera switches (`forced_switch`),
    head-on-only driving stretches (`head_on_only`), and lookahead road occlusion
    (`lookahead_blocked`), plus actionable lateral/vertical fix suggestions.
    """
    dir_names = tuple(directions)
    for dname in dir_names:
        if dname not in CAMERA_DIRECTIONS:
            raise ValueError(
                f'unknown camera direction {dname!r}; expected subset of {CAMERA_DIRECTION_ORDER}'
            )

    if sample_points is not None:
        samples = [
            p
            if isinstance(p, CameraSample)
            else CameraSample((float(p[0]), float(p[1]), float(p[2])), f'sample_{i}')
            for i, p in enumerate(sample_points)
        ]
    else:
        samples = extract_sample_points(scene, layout, sample_step=sample_step)

    index = _SceneRayIndex(scene)
    try:
        ray_radius = BALL_RADIUS * ball_ray_radius_scale

        # Precompute camera offset vector and orthogonal 5-ray bundle offsets per direction.
        dir_specs: list[tuple[str, np.ndarray, list[np.ndarray]]] = []
        for dname in dir_names:
            cam_off = np.asarray(CAMERA_DIRECTIONS[dname], dtype=np.float64)
            to_ball = -cam_off
            to_ball_unit = to_ball / np.linalg.norm(to_ball)
            dir_specs.append((dname, cam_off, _bundle_offsets(to_ball_unit, ray_radius)))

        dir_occluded_counts: dict[str, int] = {d: 0 for d in dir_names}
        dir_full_counts: dict[str, int] = {d: 0 for d in dir_names}
        dir_occluders: dict[str, Counter[str]] = {d: Counter() for d in dir_names}

        total = len(samples)
        # Cast all 5 bundle rays across all N samples in 20 batches (4 dirs × 5 rays).
        ball_centers = (
            np.array(
                [[s.position[0], s.position[1] + BALL_RADIUS, s.position[2]] for s in samples],
                dtype=np.float64,
            )
            if total
            else np.empty((0, 3), dtype=np.float64)
        )
        batch_hits: dict[str, tuple[np.ndarray, np.ndarray]] = {}
        for dname, cam_off, bundle in dir_specs:
            n_rays = len(bundle)
            hit_mesh = np.full((total, n_rays), -1, dtype=np.int32)
            hit_dist = np.full((total, n_rays), np.inf, dtype=np.float64)
            if total:
                origins = ball_centers + cam_off  # (N, 3)
                for ray_i, offset in enumerate(bundle):
                    vec = offset - cam_off
                    dist = float(np.linalg.norm(vec))
                    if dist <= self_clearance + 0.1:
                        continue
                    bt, bm = index.cast_batch(origins, vec / dist, 0.05, dist - self_clearance)
                    hit_mesh[:, ray_i] = bm
                    hit_dist[:, ray_i] = bt
            batch_hits[dname] = (hit_mesh, hit_dist)

        # Heading-grouped lookahead raycast (camera at `ball + cam_off` -> road ahead `+L`).
        lookahead_hits: dict[str, np.ndarray] = {
            d: np.full(total, -1, dtype=np.int32) for d in dir_names
        }
        if total and lookahead_distance > 0.5:
            heading_groups: dict[tuple[float, float, float], list[int]] = {}
            for s_idx, sample in enumerate(samples):
                if sample.heading is not None:
                    hx, hz = sample.heading
                    key = (round(float(hx), 3), round(float(sample.slope), 3), round(float(hz), 3))
                    heading_groups.setdefault(key, []).append(s_idx)
            for (hx, slp, hz), s_indices in heading_groups.items():
                idx_arr = np.asarray(s_indices, dtype=np.int64)
                fwd_off = np.array(
                    [hx * lookahead_distance, slp * lookahead_distance, hz * lookahead_distance],
                    dtype=np.float64,
                )
                for dname, cam_off, _bundle in dir_specs:
                    origins = ball_centers[idx_arr] + cam_off
                    vec = fwd_off - cam_off
                    dist = float(np.linalg.norm(vec))
                    if dist <= self_clearance + 0.1:
                        continue
                    _bt, bm = index.cast_batch(origins, vec / dist, 0.05, dist - self_clearance)
                    lookahead_hits[dname][idx_arr] = bm
    finally:
        index.close()

    findings: list[dict[str, Any]] = []
    blind_spots = 0
    occluded_samples = 0
    trailing_blocked_samples = 0
    head_on_only_samples = 0
    lookahead_blocked_samples = 0
    blind_spot_positions: list[list[float]] = []
    partial_positions: list[list[float]] = []
    sample_clear_dirs: list[list[str]] = []
    sample_details: list[dict[str, dict[str, Any]]] = []

    for s_idx, sample in enumerate(samples):
        px, py, pz = sample.position
        occluded_dirs: list[str] = []
        clear_dirs: list[str] = []
        per_dir_hit: dict[str, dict[str, Any]] = {}

        for dname, _cam_off, bundle in dir_specs:
            hit_mesh, hit_dist = batch_hits[dname]
            row_mesh = hit_mesh[s_idx]
            row_dist = hit_dist[s_idx]
            blocked = 0
            center_blocked = False
            hit_names: Counter[str] = Counter()
            nearest_t: float | None = None
            for ray_i in range(len(bundle)):
                m_idx = int(row_mesh[ray_i])
                if m_idx >= 0:
                    blocked += 1
                    if ray_i == 0:
                        center_blocked = True
                    hit_names[index.mesh_name(m_idx)] += 1
                    tv = float(row_dist[ray_i])
                    if nearest_t is None or tv < nearest_t:
                        nearest_t = tv

            frac = blocked / len(bundle)
            is_occluded = frac >= occluded_ray_fraction or (center_blocked and blocked >= 2)
            if is_occluded:
                occluded_dirs.append(dname)
                dir_occluded_counts[dname] += 1
                if blocked == len(bundle):
                    dir_full_counts[dname] += 1
                primary = hit_names.most_common(1)[0][0]
                dir_occluders[dname][primary] += 1
                per_dir_hit[dname] = {
                    'blocked_rays': blocked,
                    'total_rays': len(bundle),
                    'occluded_fraction': round(frac, 3),
                    'center_blocked': center_blocked,
                    'primary_occluder': primary,
                    'occluders': [name for name, _ in hit_names.most_common(3)],
                    'nearest_distance': round(nearest_t, 3) if nearest_t is not None else None,
                }
            else:
                clear_dirs.append(dname)

        sample_clear_dirs.append(clear_dirs)
        sample_details.append(per_dir_hit)

        # Heading-aware driving ergonomics: trailing view, head-on-only, and lookahead road.
        trailing_blocked = False
        head_on_only = False
        lookahead_blocked = False
        lookahead_occluders: dict[str, str] = {}
        if sample.heading is not None:
            trailing_dir, head_on_dir = _heading_camera_roles(sample.heading, dir_names)
            if trailing_dir is not None:
                t_la = int(lookahead_hits[trailing_dir][s_idx])
                if trailing_dir in occluded_dirs or t_la >= 0:
                    trailing_blocked = True
                    trailing_blocked_samples += 1
            if clear_dirs and head_on_dir is not None and all(d == head_on_dir for d in clear_dirs):
                head_on_only = True
                head_on_only_samples += 1
            if clear_dirs:
                for dname in clear_dirs:
                    la_idx = int(lookahead_hits[dname][s_idx])
                    if la_idx >= 0:
                        lookahead_occluders[dname] = index.mesh_name(la_idx)
                if len(lookahead_occluders) == len(clear_dirs):
                    lookahead_blocked = True
                    lookahead_blocked_samples += 1

        if occluded_dirs or lookahead_blocked:
            if occluded_dirs:
                occluded_samples += 1
            is_blind_spot = len(occluded_dirs) == len(dir_names)
            if is_blind_spot:
                blind_spots += 1
                blind_spot_positions.append([round(px, 3), round(py, 3), round(pz, 3)])
            elif occluded_dirs or lookahead_blocked:
                partial_positions.append([round(px, 3), round(py, 3), round(pz, 3)])
            kind = (
                'blind_spot'
                if is_blind_spot
                else ('lookahead_blocked' if lookahead_blocked and not occluded_dirs else 'partial_occlusion')
            )
            finding: dict[str, Any] = {
                'sample_index': s_idx,
                'label': sample.label,
                'position': [round(px, 3), round(py, 3), round(pz, 3)],
                'kind': kind,
                'severity': 'error' if is_blind_spot else 'warning',
                'occluded_directions': occluded_dirs,
                'clear_directions': clear_dirs,
                'details': per_dir_hit,
            }
            if sample.heading is not None:
                finding['heading'] = [round(sample.heading[0], 3), round(sample.heading[1], 3)]
                finding['trailing_blocked'] = trailing_blocked
                finding['head_on_only'] = head_on_only
                finding['lookahead_blocked'] = lookahead_blocked
                if lookahead_occluders:
                    finding['lookahead_occluders'] = lookahead_occluders
            findings.append(finding)

    forced_switch_findings, chains_summary = _analyze_chains(
        samples, sample_clear_dirs, sample_details, dir_names, max_chain_gap
    )
    forced_switches = len(forced_switch_findings)
    suggestions = _build_suggestions(findings, index)

    per_direction: dict[str, dict[str, Any]] = {}
    for dname in dir_names:
        occ = dir_occluded_counts[dname]
        per_direction[dname] = {
            'offset': list(CAMERA_DIRECTIONS[dname]),
            'samples': total,
            'occluded_samples': occ,
            'full_occluded_samples': dir_full_counts[dname],
            'occluded_ratio': round(occ / total, 4) if total else 0.0,
            'clear_ratio': round((total - occ) / total, 4) if total else 1.0,
            'top_occluders': [
                {'object': name, 'count': cnt}
                for name, cnt in dir_occluders[dname].most_common(5)
            ],
        }

    has_playability_warnings = (
        occluded_samples > 0 or head_on_only_samples > 0 or lookahead_blocked_samples > 0
    )
    if blind_spots > 0 or forced_switches > 0 or (strict and has_playability_warnings):
        status = 'failed'
    elif has_playability_warnings:
        status = 'review'
    else:
        status = 'passed'

    return {
        'status': status,
        'directions': list(dir_names),
        'camera_spec': {
            'fov_deg': float(CAMERA_RULES['fov_deg']),  # type: ignore[arg-type]
            'horizontal_distance': float(CAMERA_RULES['horizontal_distance']),  # type: ignore[arg-type]
            'height_offset': float(CAMERA_RULES['height_offset']),  # type: ignore[arg-type]
            'lookahead_distance': lookahead_distance,
        },
        'occluder_objects': index.occluder_count,
        'samples_tested': total,
        'occluded_samples': occluded_samples,
        'blind_spots': blind_spots,
        'forced_switches': forced_switches,
        'trailing_blocked_samples': trailing_blocked_samples,
        'head_on_only_samples': head_on_only_samples,
        'lookahead_blocked_samples': lookahead_blocked_samples,
        'per_direction': per_direction,
        'chains': chains_summary,
        'findings': findings,
        'forced_switch_findings': forced_switch_findings,
        'suggestions': suggestions,
        'blind_spot_positions': blind_spot_positions,
        'partial_occlusion_positions': partial_positions,
        'scope': (
            'Independent 4-way (+X/+Z/-X/-Z) retail InGameCam (+22/+35) 5-ray ball-bundle, '
            'path-continuity forced-switch, heading/lookahead visibility, and actionable clearance '
            'checks against visible scene triangles.'
        ),
    }
