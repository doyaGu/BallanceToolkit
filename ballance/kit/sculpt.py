"""Watertight procedural 3D architectural mesh builder using native Ballance materials.

Wraps ballance.core.obj.Mesh so every face gets oriented outward winding,
explicit unit normals, box-projected UVs, deduplicated corners, and per-triangle
bounding boxes for spatial clearance checks.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Callable

from ..core.obj import Box, Mesh, UV, Vec3

Profile = list[tuple[float, float]]


def _sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _scale(a: Vec3, s: float) -> Vec3:
    return (a[0] * s, a[1] * s, a[2] * s)


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _length(a: Vec3) -> float:
    return math.sqrt(_dot(a, a))


def _norm(a: Vec3, fallback: Vec3 = (0.0, 1.0, 0.0)) -> Vec3:
    length = _length(a)
    if length > 1e-12:
        return (a[0] / length, a[1] / length, a[2] / length)
    return fallback


def _turn_y(point: Vec3, yaw_deg: float) -> Vec3:
    """Rotates point about Y matching Virtools left-handed turn (90 deg: +X -> -Z)."""
    if not (yaw_deg % 360):
        return point
    rad = math.radians(yaw_deg)
    c, s = math.cos(rad), math.sin(rad)
    return (point[0] * c + point[2] * s, point[1], -point[0] * s + point[2] * c)


def beveled_rect(rx: float, ry: float, chamfer: float = 0.35) -> Profile:
    """Eight-point beveled rectangular cross section centred at the origin."""
    if rx <= 0 or ry <= 0:
        raise ValueError('profile half-extents must be positive')
    if not 0.0 <= chamfer < 1.0:
        raise ValueError('chamfer must lie in [0, 1)')
    if chamfer == 0.0:
        return [(-rx, -ry), (rx, -ry), (rx, ry), (-rx, ry)]
    c = 1.0 - chamfer
    return [
        (-rx, -ry * c),
        (-rx * c, -ry),
        (rx * c, -ry),
        (rx, -ry * c),
        (rx, ry * c),
        (rx * c, ry),
        (-rx * c, ry),
        (-rx, ry * c),
    ]


class SculptMesh:
    """Procedural watertight 3D mesh with explicit normals and per-triangle AABBs."""

    def __init__(self, uv_scale: float = 0.2) -> None:
        if uv_scale <= 0:
            raise ValueError('uv_scale must be positive')
        self.uv_scale = float(uv_scale)
        self.mesh = Mesh()
        self.materials: set[str] = set()
        self.boxes: list[Box] = []

    @property
    def vertex_count(self) -> int:
        return self.mesh.count

    @property
    def face_count(self) -> int:
        return self.mesh.face_count

    def _box_uv(self, point: Vec3, normal: Vec3) -> UV:
        ax, ay, az = abs(normal[0]), abs(normal[1]), abs(normal[2])
        s = self.uv_scale
        if ay >= ax and ay >= az:
            return (point[0] * s, point[2] * s)
        if ax >= az:
            return (point[2] * s, point[1] * s)
        return (point[0] * s, point[1] * s)

    def triangle(
        self,
        material: str,
        a: Vec3,
        b: Vec3,
        c: Vec3,
        facing: Vec3,
        uvs: tuple[UV, UV, UV] | None = None,
    ) -> None:
        """Emits a non-degenerate triangle oriented to match facing."""
        raw = _cross(_sub(b, a), _sub(c, a))
        if _length(raw) <= 1e-10:
            return
        oriented = _norm(raw if _dot(raw, facing) >= 0 else _scale(raw, -1.0), _norm(facing))
        if uvs is None:
            uva = self._box_uv(a, oriented)
            uvb = self._box_uv(b, oriented)
            uvc = self._box_uv(c, oriented)
        else:
            uva, uvb, uvc = uvs
        self.mesh.triangle(
            material,
            facing,
            (a, uva, oriented),
            (b, uvb, oriented),
            (c, uvc, oriented),
        )
        self.materials.add(material)
        self.boxes.append(
            (
                min(a[0], b[0], c[0]),
                max(a[0], b[0], c[0]),
                min(a[1], b[1], c[1]),
                max(a[1], b[1], c[1]),
                min(a[2], b[2], c[2]),
                max(a[2], b[2], c[2]),
            )
        )

    def quad(
        self,
        material: str,
        a: Vec3,
        b: Vec3,
        c: Vec3,
        d: Vec3,
        facing: Vec3,
        uvs: tuple[UV, UV, UV, UV] | None = None,
    ) -> None:
        if uvs is None:
            self.triangle(material, a, b, c, facing)
            self.triangle(material, a, c, d, facing)
        else:
            self.triangle(material, a, b, c, facing, (uvs[0], uvs[1], uvs[2]))
            self.triangle(material, a, c, d, facing, (uvs[0], uvs[2], uvs[3]))

    def box(
        self,
        material: str,
        center: Vec3,
        half: Vec3,
        yaw_deg: float = 0.0,
    ) -> None:
        """Axis-aligned or Y-rotated closed rectangular prism."""
        hx, hy, hz = (float(v) for v in half)
        if hx <= 0 or hy <= 0 or hz <= 0:
            raise ValueError('box half-extents must be positive')
        cx, cy, cz = (float(v) for v in center)

        def xf(lx: float, ly: float, lz: float) -> Vec3:
            rx, ry, rz = _turn_y((lx, ly, lz), yaw_deg)
            return (cx + rx, cy + ry, cz + rz)

        pts = [
            xf(-hx, -hy, -hz),
            xf(hx, -hy, -hz),
            xf(hx, -hy, hz),
            xf(-hx, -hy, hz),
            xf(-hx, hy, -hz),
            xf(hx, hy, -hz),
            xf(hx, hy, hz),
            xf(-hx, hy, hz),
        ]
        faces = (
            ((0, 3, 2, 1), (0.0, -1.0, 0.0)),
            ((4, 5, 6, 7), (0.0, 1.0, 0.0)),
            ((0, 1, 5, 4), _turn_y((0.0, 0.0, -1.0), yaw_deg)),
            ((2, 3, 7, 6), _turn_y((0.0, 0.0, 1.0), yaw_deg)),
            ((1, 2, 6, 5), _turn_y((1.0, 0.0, 0.0), yaw_deg)),
            ((3, 0, 4, 7), _turn_y((-1.0, 0.0, 0.0), yaw_deg)),
        )
        for (i0, i1, i2, i3), out in faces:
            self.quad(material, pts[i0], pts[i1], pts[i2], pts[i3], out)

    def cylinder(
        self,
        material: str,
        start: Vec3,
        end: Vec3,
        r0: float,
        r1: float | None = None,
        sides: int = 8,
        cap: bool = True,
    ) -> None:
        """Closed straight or tapered cylinder between start and end."""
        if sides < 3:
            raise ValueError('cylinder sides must be at least 3')
        r0 = float(r0)
        r1 = r0 if r1 is None else float(r1)
        if r0 < 0 or r1 < 0 or (r0 <= 1e-6 and r1 <= 1e-6):
            raise ValueError('cylinder radii must be non-negative and not both zero')
        a = tuple(float(v) for v in start)
        b = tuple(float(v) for v in end)
        axis = _sub(b, a)
        length = _length(axis)
        if length <= 1e-6:
            return
        t = _scale(axis, 1.0 / length)
        ref = (0.0, 1.0, 0.0) if abs(t[1]) < 0.9 else (1.0, 0.0, 0.0)
        u = _norm(_cross(t, ref))
        v = _norm(_cross(t, u))
        ring0, ring1 = [], []
        for k in range(sides):
            ang = 2.0 * math.pi * k / sides
            radial = _add(_scale(u, math.cos(ang)), _scale(v, math.sin(ang)))
            ring0.append(_add(a, _scale(radial, r0)))
            ring1.append(_add(b, _scale(radial, r1)))
        mid = _scale(_add(a, b), 0.5)
        for k in range(sides):
            kn = (k + 1) % sides
            p0, p1, q1, q0 = ring0[k], ring0[kn], ring1[kn], ring1[k]
            fmid = _scale(_add(_add(p0, p1), _add(q1, q0)), 0.25)
            self.quad(material, p0, p1, q1, q0, _sub(fmid, mid))
        if cap:
            if r0 > 1e-5:
                for k in range(sides):
                    self.triangle(material, a, ring0[k], ring0[(k + 1) % sides], _scale(t, -1.0))
            if r1 > 1e-5:
                for k in range(sides):
                    self.triangle(material, b, ring1[k], ring1[(k + 1) % sides], t)

    def ring_prism(
        self,
        material: str,
        y_bottom: float,
        y_top: float,
        r_in: float,
        r_out: float,
        segments: int = 24,
        phase_deg: float = 0.0,
        center: tuple[float, float] = (0.0, 0.0),
    ) -> None:
        """Closed hollow polygonal ring between y_bottom and y_top."""
        if segments < 3:
            raise ValueError('ring_prism segments must be at least 3')
        if r_in <= 0 or r_out <= r_in or y_top <= y_bottom:
            raise ValueError('ring_prism requires 0 < r_in < r_out and y_bottom < y_top')
        cx, cz = float(center[0]), float(center[1])
        phase = math.radians(phase_deg)
        for k in range(segments):
            a0 = phase + 2.0 * math.pi * k / segments
            a1 = phase + 2.0 * math.pi * (k + 1) / segments
            am = 0.5 * (a0 + a1)
            out_dir = (math.cos(am), 0.0, math.sin(am))
            in_dir = (-out_dir[0], 0.0, -out_dir[2])

            def pt(r: float, ang: float, y: float) -> Vec3:
                return (cx + r * math.cos(ang), y, cz + r * math.sin(ang))

            ib0, ib1 = pt(r_in, a0, y_bottom), pt(r_in, a1, y_bottom)
            it0, it1 = pt(r_in, a0, y_top), pt(r_in, a1, y_top)
            ob0, ob1 = pt(r_out, a0, y_bottom), pt(r_out, a1, y_bottom)
            ot0, ot1 = pt(r_out, a0, y_top), pt(r_out, a1, y_top)

            self.quad(material, it0, ot0, ot1, it1, (0.0, 1.0, 0.0))
            self.quad(material, ib0, ib1, ob1, ob0, (0.0, -1.0, 0.0))
            self.quad(material, ob0, ob1, ot1, ot0, out_dir)
            self.quad(material, ib0, it0, it1, ib1, in_dir)

    def bipyramid(
        self,
        material: str,
        center: Vec3,
        radius: float,
        half_height: float,
        sides: int = 8,
    ) -> None:
        """Faceted double-pyramid crystal / beacon centered at center."""
        if sides < 3 or radius <= 0 or half_height <= 0:
            raise ValueError('bipyramid requires sides >= 3 and positive radius/half_height')
        cx, cy, cz = (float(v) for v in center)
        top = (cx, cy + half_height, cz)
        bot = (cx, cy - half_height, cz)
        ring = [
            (
                cx + radius * math.cos(2.0 * math.pi * k / sides),
                cy,
                cz + radius * math.sin(2.0 * math.pi * k / sides),
            )
            for k in range(sides)
        ]
        for k in range(sides):
            kn = (k + 1) % sides
            mid_u = _scale(_add(_add(top, ring[k]), ring[kn]), 1.0 / 3.0)
            self.triangle(material, top, ring[k], ring[kn], _sub(mid_u, (cx, cy, cz)))
            mid_d = _scale(_add(_add(bot, ring[k]), ring[kn]), 1.0 / 3.0)
            self.triangle(material, bot, ring[kn], ring[k], _sub(mid_d, (cx, cy, cz)))

    def sweep(
        self,
        material: str,
        spine: list[Vec3],
        profile: Profile | Callable[[float], Profile],
        cap: bool = True,
        reference: Vec3 | None = None,
    ) -> None:
        """Sweeps a closed 2D cross section (out, side) along a 3D spine."""
        clean: list[Vec3] = []
        for point in spine:
            pt = (float(point[0]), float(point[1]), float(point[2]))
            if not clean or _length(_sub(pt, clean[-1])) > 1e-6:
                clean.append(pt)
        if len(clean) < 2:
            return
        prof_fn = profile if callable(profile) else (lambda _frac: profile)
        rings: list[tuple[Vec3, list[Vec3]]] = []
        n_pts = len(clean)
        for i, pt in enumerate(clean):
            if i == 0:
                t = _norm(_sub(clean[1], clean[0]))
            elif i == n_pts - 1:
                t = _norm(_sub(clean[-1], clean[-2]))
            else:
                t = _norm(_sub(clean[i + 1], clean[i - 1]))
            if reference is not None:
                rad = _norm(reference)
            else:
                rad = (pt[0], 0.0, pt[2])
                if math.hypot(rad[0], rad[2]) < 1e-4:
                    rad = (1.0, 0.0, 0.0)
                rad = _norm(rad)
            side = _cross(t, rad)
            if _length(side) < 1e-5:
                alt = (0.0, 1.0, 0.0) if abs(t[1]) < 0.9 else (0.0, 0.0, 1.0)
                side = _cross(t, alt)
            side = _norm(side)
            out_n = _norm(_cross(side, t))
            frac = i / max(1, n_pts - 1)
            pts_2d = prof_fn(frac)
            if len(pts_2d) < 3:
                raise ValueError('sweep profile needs at least 3 points')
            ring = [_add(pt, _add(_scale(out_n, u), _scale(side, v))) for u, v in pts_2d]
            rings.append((pt, ring))

        for i in range(n_pts - 1):
            c0, r0 = rings[i]
            c1, r1 = rings[i + 1]
            m = len(r0)
            if len(r1) != m:
                raise ValueError('sweep profile vertex count must remain constant')
            mid_c = _scale(_add(c0, c1), 0.5)
            for k in range(m):
                kn = (k + 1) % m
                a, b, c, d = r0[k], r0[kn], r1[kn], r1[k]
                mid_f = _scale(_add(_add(a, b), _add(c, d)), 0.25)
                self.quad(material, a, b, c, d, _sub(mid_f, mid_c))

        if cap:
            c0, r0 = rings[0]
            t0 = _norm(_sub(clean[0], clean[1]))
            for k in range(len(r0)):
                self.triangle(material, c0, r0[k], r0[(k + 1) % len(r0)], t0)
            c1, r1 = rings[-1]
            t1 = _norm(_sub(clean[-1], clean[-2]))
            for k in range(len(r1)):
                self.triangle(material, c1, r1[k], r1[(k + 1) % len(r1)], t1)

    def arch(
        self,
        material: str,
        center: Vec3,
        span_radius: float,
        height: float,
        profile: tuple[float, float] = (1.0, 1.0),
        segments: int = 18,
        yaw_deg: float = 0.0,
        chamfer: float = 0.35,
        cap: bool = True,
    ) -> None:
        """Sweeping semicircular/elliptical arch in the XY plane turned by yaw_deg."""
        if span_radius <= 0 or height <= 0 or segments < 3:
            raise ValueError('arch requires positive span_radius/height and segments >= 3')
        cx, cy, cz = (float(v) for v in center)
        spine = []
        for i in range(segments + 1):
            ang = math.pi * (1.0 - i / segments)
            local = (span_radius * math.cos(ang), height * math.sin(ang), 0.0)
            rot = _turn_y(local, yaw_deg)
            spine.append((cx + rot[0], cy + rot[1], cz + rot[2]))
        ref = _turn_y((0.0, 0.0, 1.0), yaw_deg)
        self.sweep(
            material,
            spine,
            beveled_rect(float(profile[0]), float(profile[1]), chamfer=chamfer),
            cap=cap,
            reference=ref,
        )

    def tunnel_shell(
        self,
        material: str,
        start: Vec3,
        end: Vec3,
        half_width: float,
        wall_height: float,
        arch_height: float,
        thickness: float = 1.0,
        segments: int = 12,
    ) -> None:
        """Extruded vaulted tunnel/canopy shell open along its bottom and ends."""
        if half_width <= 0 or thickness <= 0 or segments < 2:
            raise ValueError(
                'tunnel_shell requires positive half_width/thickness and segments >= 2'
            )
        if wall_height < 0 or arch_height < 0 or (wall_height == 0 and arch_height == 0):
            raise ValueError('tunnel_shell requires positive wall_height or arch_height')
        a = tuple(float(v) for v in start)
        b = tuple(float(v) for v in end)
        axis = _sub(b, a)
        length = _length(axis)
        if length <= 1e-6:
            return
        fwd = _scale(axis, 1.0 / length)
        up = (0.0, 1.0, 0.0)
        raw_right = _cross(up, fwd)
        if _length(raw_right) < 1e-5:
            raise ValueError('tunnel_shell cannot run purely vertically')
        right = _norm(raw_right)
        up = _norm(_cross(fwd, right))

        # Inner and outer U-arch polyline in (right, up), left foot -> crown -> right foot.
        inner: list[tuple[float, float]] = []
        outer: list[tuple[float, float]] = []
        if wall_height > 0:
            inner.append((-half_width, 0.0))
            outer.append((-(half_width + thickness), 0.0))
        for i in range(segments + 1):
            ang = math.pi * (1.0 - i / segments)
            ca, sa = math.cos(ang), math.sin(ang)
            inner.append((half_width * ca, wall_height + arch_height * sa))
            outer.append(
                ((half_width + thickness) * ca, wall_height + (arch_height + thickness) * sa)
            )
        if wall_height > 0:
            inner.append((half_width, 0.0))
            outer.append((half_width + thickness, 0.0))

        def to_world(origin: Vec3, uv: tuple[float, float]) -> Vec3:
            return _add(origin, _add(_scale(right, uv[0]), _scale(up, uv[1])))

        in_a = [to_world(a, p) for p in inner]
        in_b = [to_world(b, p) for p in inner]
        out_a = [to_world(a, p) for p in outer]
        out_b = [to_world(b, p) for p in outer]
        n = len(inner)
        for k in range(n - 1):
            # Outward normal from inner to outer for each strip
            d_mid = _sub(_add(out_a[k], out_a[k + 1]), _add(in_a[k], in_a[k + 1]))
            self.quad(material, out_a[k], out_a[k + 1], out_b[k + 1], out_b[k], d_mid)
            self.quad(material, in_a[k], in_b[k], in_b[k + 1], in_a[k + 1], _scale(d_mid, -1.0))
            # Front and rear end rims
            self.quad(material, in_a[k], in_a[k + 1], out_a[k + 1], out_a[k], _scale(fwd, -1.0))
            self.quad(material, in_b[k], out_b[k], out_b[k + 1], in_b[k + 1], fwd)
        # Bottom foot caps (left and right)
        self.quad(material, in_a[0], out_a[0], out_b[0], in_b[0], _scale(up, -1.0))
        self.quad(material, in_a[-1], in_b[-1], out_b[-1], out_a[-1], _scale(up, -1.0))

    def write(self, path: Path) -> int:
        self.mesh.write(path)
        return self.mesh.face_count


def _vec3(value, label: str) -> Vec3:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f'{label} must be a 3-number list')
    return (float(value[0]), float(value[1]), float(value[2]))


def build_from_spec(parts: list[dict], uv_scale: float = 0.2) -> SculptMesh:
    """Builds a SculptMesh from declarative route.json prop part specs."""
    if not isinstance(parts, list) or not parts:
        raise ValueError('prop parts must be a non-empty list')
    mesh = SculptMesh(uv_scale=uv_scale)
    for index, raw in enumerate(parts):
        if not isinstance(raw, dict) or len(raw) != 1:
            raise ValueError(f'prop part #{index} must be a single-key object')
        kind, cfg = next(iter(raw.items()))
        if not isinstance(cfg, dict) or not isinstance(cfg.get('material'), str):
            raise ValueError(f'prop part #{index} ({kind}) requires a string material')
        mat = cfg['material']
        if kind == 'box':
            mesh.box(
                mat,
                _vec3(cfg['center'], 'box.center'),
                _vec3(cfg['half'], 'box.half'),
                yaw_deg=float(cfg.get('yaw', 0.0)),
            )
        elif kind == 'cylinder':
            r = cfg['radius']
            if isinstance(r, (list, tuple)):
                r0, r1 = float(r[0]), float(r[1])
            else:
                r0, r1 = float(r), None
            mesh.cylinder(
                mat,
                _vec3(cfg['from'], 'cylinder.from'),
                _vec3(cfg['to'], 'cylinder.to'),
                r0,
                r1,
                sides=int(cfg.get('sides', 8)),
                cap=bool(cfg.get('cap', True)),
            )
        elif kind == 'ring':
            center = cfg.get('center', [0.0, 0.0])
            if not isinstance(center, (list, tuple)) or len(center) != 2:
                raise ValueError('ring.center must be [x, z]')
            mesh.ring_prism(
                mat,
                float(cfg['y_bottom']),
                float(cfg['y_top']),
                float(cfg['r_in']),
                float(cfg['r_out']),
                segments=int(cfg.get('segments', 24)),
                phase_deg=float(cfg.get('phase', 0.0)),
                center=(float(center[0]), float(center[1])),
            )
        elif kind == 'bipyramid':
            mesh.bipyramid(
                mat,
                _vec3(cfg['center'], 'bipyramid.center'),
                float(cfg['radius']),
                float(cfg['half_height']),
                sides=int(cfg.get('sides', 8)),
            )
        elif kind == 'arch':
            prof = cfg.get('profile', [1.0, 1.0])
            if not isinstance(prof, (list, tuple)) or len(prof) != 2:
                raise ValueError('arch.profile must be [rx, ry]')
            mesh.arch(
                mat,
                _vec3(cfg['center'], 'arch.center'),
                float(cfg['span_radius']),
                float(cfg['height']),
                profile=(float(prof[0]), float(prof[1])),
                segments=int(cfg.get('segments', 18)),
                yaw_deg=float(cfg.get('yaw', 0.0)),
                chamfer=float(cfg.get('chamfer', 0.35)),
                cap=bool(cfg.get('cap', True)),
            )
        elif kind == 'sweep':
            spine = [_vec3(p, 'sweep.spine[]') for p in cfg['spine']]
            prof = cfg['profile']
            if (
                isinstance(prof, (list, tuple))
                and len(prof) == 2
                and all(isinstance(v, (int, float)) for v in prof)
            ):
                profile_pts = beveled_rect(
                    float(prof[0]), float(prof[1]), chamfer=float(cfg.get('chamfer', 0.35))
                )
            else:
                profile_pts = [(float(p[0]), float(p[1])) for p in prof]
            ref = _vec3(cfg['reference'], 'sweep.reference') if 'reference' in cfg else None
            mesh.sweep(mat, spine, profile_pts, cap=bool(cfg.get('cap', True)), reference=ref)
        elif kind == 'tunnel':
            mesh.tunnel_shell(
                mat,
                _vec3(cfg['from'], 'tunnel.from'),
                _vec3(cfg['to'], 'tunnel.to'),
                float(cfg['half_width']),
                float(cfg.get('wall_height', 4.0)),
                float(cfg.get('arch_height', 6.0)),
                thickness=float(cfg.get('thickness', 1.0)),
                segments=int(cfg.get('segments', 12)),
            )
        else:
            raise ValueError(f'unknown prop part kind: {kind}')
    return mesh
