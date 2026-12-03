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

from ..game.catalog import CAMERA_DIRECTIONS, CAMERA_RULES
from ..game.measures import BALL_RADIUS
from ..view.scene import SceneObject

__all__ = [
    'CAMERA_DIRECTION_ORDER',
    'CameraSample',
    'analyze_camera_occlusion',
    'extract_sample_points',
]

CAMERA_DIRECTION_ORDER: tuple[str, ...] = tuple(CAMERA_DIRECTIONS.keys())

_OCCLUSION_SPEC: dict[str, Any] = dict(CAMERA_RULES['occlusion'])  # type: ignore[arg-type]
_DEFAULT_SAMPLE_STEP = float(_OCCLUSION_SPEC['sample_step'])
_DEFAULT_BALL_RAY_RADIUS_SCALE = float(_OCCLUSION_SPEC['ball_ray_radius_scale'])
_DEFAULT_SELF_CLEARANCE = float(_OCCLUSION_SPEC['self_clearance_radius'])
_DEFAULT_OCCLUDED_FRACTION = float(_OCCLUSION_SPEC['occluded_ray_fraction'])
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
    """AABB-accelerated vectorized ray-triangle occluder index over visible scene objects."""

    def __init__(
        self,
        scene: Sequence[SceneObject],
        *,
        ignored_prefixes: Sequence[str] = _IGNORED_PREFIXES,
    ) -> None:
        self._meshes: list[_MeshOccluder] = []
        prefixes = tuple(ignored_prefixes)

        for obj in scene:
            if not obj.visible or not obj.triangles:
                continue
            if any(obj.name.startswith(p) for p in prefixes):
                continue
            if _IGNORED_OCCLUDER_GROUPS.intersection(obj.groups) and not _TRACK_GROUPS.intersection(
                obj.groups
            ):
                continue
            tris = [t.points for t in obj.triangles if len(t.points) == 3]
            if not tris:
                continue
            arr = np.asarray(tris, dtype=np.float64)  # (N, 3, 3)
            v0 = arr[:, 0, :]
            e1 = arr[:, 1, :] - v0
            e2 = arr[:, 2, :] - v0
            n_tri = np.cross(e1, e2)
            dot_v0_n = np.einsum('ij,ij->i', v0, n_tri)
            flat = arr.reshape(-1, 3)
            self._meshes.append(
                _MeshOccluder(
                    name=obj.name,
                    bmin=flat.min(axis=0),
                    bmax=flat.max(axis=0),
                    v0=v0,
                    e1=e1,
                    e2=e2,
                    n_tri=n_tri,
                    dot_v0_n=dot_v0_n,
                )
            )

    @property
    def occluder_count(self) -> int:
        return len(self._meshes)

    def mesh_name(self, idx: int) -> str:
        return self._meshes[idx].name

    def cast_batch(
        self,
        origins: np.ndarray,
        direction: np.ndarray,
        t_min: float,
        t_max: float,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Cast `M` parallel rays sharing one unit `direction` against all visible meshes.

        Uses precomputed mesh-direction linear terms and BLAS matrix multiplies
        for exact Möller–Trumbore intersection. Returns `(best_t, best_mesh_idx)`
        where misses have `best_mesh_idx[i] == -1`.
        """
        m = int(origins.shape[0])
        best_t = np.full(m, float(t_max), dtype=np.float64)
        best_mesh = np.full(m, -1, dtype=np.int32)
        if not self._meshes or m == 0 or t_max <= t_min:
            return best_t, best_mesh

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
        return float(best_t[0]), self._meshes[m_idx].name


def _resample_segment(
    start: Sequence[float],
    end: Sequence[float],
    step: float,
    label: str,
) -> list[CameraSample]:
    ax, ay, az = float(start[0]), float(start[1]), float(start[2])
    bx, by, bz = float(end[0]), float(end[1]), float(end[2])
    dist = math.sqrt((bx - ax) ** 2 + (by - ay) ** 2 + (bz - az) ** 2)
    n = max(1, int(math.ceil(dist / max(step, 0.5))))
    out: list[CameraSample] = []
    for i in range(n + 1):
        t = i / n
        out.append(CameraSample((ax + (bx - ax) * t, ay + (by - ay) * t, az + (bz - az) * t), label))
    return out


def _dedup_samples(samples: Iterable[CameraSample], cell: float = 1.0) -> list[CameraSample]:
    seen: set[tuple[int, int, int]] = set()
    out: list[CameraSample] = []
    inv = 1.0 / max(cell, 0.25)
    for sample in samples:
        x, y, z = sample.position
        key = (round(x * inv), round(y * inv), round(z * inv))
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
                raw.extend(_resample_segment(start, end, sample_step, label))
        for br in getattr(layout, 'branch_records', ()):
            bid = str(br.get('branch_id') or 'branch')
            for piece in br.get('pieces', ()):
                start = piece.get('start_pos')
                end = piece.get('end_pos')
                if start and end and len(start) >= 3 and len(end) >= 3:
                    label = str(piece.get('entity_id') or f'{bid}:{piece.get("what", "piece")}')
                    raw.extend(_resample_segment(start, end, sample_step, label))
        for passage in getattr(layout, 'passages', ()):
            for key in ('start', 'end', 'center'):
                pt = passage.get(key)
                if pt and len(pt) >= 3:
                    raw.append(
                        CameraSample(
                            (float(pt[0]), float(pt[1]), float(pt[2])),
                            str(passage.get('id') or passage.get('owner') or 'passage'),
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
    strict: bool = False,
) -> dict[str, Any]:
    """Evaluate Ballance's 4-way overhead camera visibility independently per direction.

    Each sample point is tested from every direction in `directions` (`+X`, `+Z`,
    `-X`, `-Z`) using a 5-ray bundle aimed at the ball sphere centered at
    `(x, y + BALL_RADIUS, z)`. Returns a JSON-safe report detailing per-direction
    occlusion metrics, 4-way blind spots (`severity='error'`), partial occlusions
    (`severity='warning'`), and offending occluder names.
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
    # Cast all 5 bundle rays across all N samples in 20 vectorized batches (4 dirs × 5 rays).
    # Because `vec = (ball_center + offset) - (ball_center + cam_off) = offset - cam_off`,
    # every sample shares the exact same ray direction and distance for a given (dir, ray_i).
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

    findings: list[dict[str, Any]] = []
    blind_spots = 0
    occluded_samples = 0
    blind_spot_positions: list[list[float]] = []
    partial_positions: list[list[float]] = []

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

        if occluded_dirs:
            occluded_samples += 1
            is_blind_spot = len(occluded_dirs) == len(dir_names)
            if is_blind_spot:
                blind_spots += 1
                blind_spot_positions.append([round(px, 3), round(py, 3), round(pz, 3)])
            else:
                partial_positions.append([round(px, 3), round(py, 3), round(pz, 3)])
            findings.append(
                {
                    'sample_index': s_idx,
                    'label': sample.label,
                    'position': [round(px, 3), round(py, 3), round(pz, 3)],
                    'kind': 'blind_spot' if is_blind_spot else 'partial_occlusion',
                    'severity': 'error' if is_blind_spot else 'warning',
                    'occluded_directions': occluded_dirs,
                    'clear_directions': clear_dirs,
                    'details': per_dir_hit,
                }
            )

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

    if blind_spots > 0 or (strict and occluded_samples > 0):
        status = 'failed'
    elif occluded_samples > 0:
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
        },
        'occluder_objects': index.occluder_count,
        'samples_tested': total,
        'occluded_samples': occluded_samples,
        'blind_spots': blind_spots,
        'per_direction': per_direction,
        'findings': findings,
        'blind_spot_positions': blind_spot_positions,
        'partial_occlusion_positions': partial_positions,
        'scope': (
            'Independent 4-way (+X/+Z/-X/-Z) retail InGameCam (+22/+35) 5-ray ball-bundle '
            'visibility checks against visible scene triangles (excludes invisible stoppers, '
            'death zones, SkyLayer, and markers).'
        ),
    }
