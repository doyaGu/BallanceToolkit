"""Drawing a scene orthographically from a direction, with a depth buffer
and a fixed light.

Objects are coloured by what they are (colour_of): floors (Phys_Floors) as
stone, their walls darker, rails as steel, stoppers as wood, each mechanism,
element and marker in its catalog colour, the rest grey; with the game's
textures (Textures), the materials' own textures are drawn instead, except
on rails: the game maps their environment texture at run time, so their UVs
follow no rule, and they are drawn as polished steel, shaded smoothly by
their normals with a highlight.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from ..game.catalog import CAMERA_RULES, mechanism_of
from ..game.materials import textures_by_material
from .scene import SceneObject

FLOOR, WALL, RAIL, STOPPER, OTHER = (
    (205, 190, 155),
    (140, 120, 95),
    (175, 185, 210),
    (150, 100, 55),
    (130, 130, 130),
)
BACKGROUND = (24, 26, 32)
LIGHT = np.array([0.35, 0.8, -0.5]) / np.linalg.norm([0.35, 0.8, -0.5])

Bounds = tuple[float, float, float, float, float, float]  # x0, x1, y0, y1, z0, z1


def colour_of(obj: SceneObject, material: str | None) -> tuple[int, int, int]:
    mechanism = mechanism_of(obj.name, obj.groups)
    if mechanism is not None:
        return mechanism.colour
    if 'Phys_FloorRails' in obj.groups:
        return RAIL
    if 'Phys_FloorStopper' in obj.groups:
        return STOPPER
    if 'Phys_Floors' in obj.groups:
        return WALL if material == 'Floor_Side' else FLOOR
    return OTHER


def is_rail(obj: SceneObject, material: str | None) -> bool:
    return 'Phys_FloorRails' in obj.groups or (material or '').startswith('Rail')


class Textures:
    """The materials' textures, from the game's Textures folder (or none)."""

    def __init__(self, folder: Path | None) -> None:
        self.folder = folder
        self.files: dict[str, str | None] = {}
        if folder is not None:
            self.files = textures_by_material()
            self.names = {p.name.lower(): p for p in folder.iterdir()}
        self.cache: dict[str, np.ndarray | None] = {}

    def get(self, material: str | None) -> np.ndarray | None:
        if self.folder is None or material is None:
            return None
        if material not in self.cache:
            name = self.files.get(material)
            path = self.names.get(name.lower()) if name else None
            self.cache[material] = (
                np.asarray(Image.open(path).convert('RGB'), dtype=np.float32) if path else None
            )
        return self.cache[material]


class Camera:
    """An orthographic view along yaw (degrees about Y, 0 looking along +Z)
    and pitch (degrees down), framing bounds at scale pixels a unit."""

    def __init__(self, yaw: float, pitch: float, bounds: Bounds, scale: float) -> None:
        y, p = math.radians(yaw), math.radians(pitch)
        forward = np.array([math.sin(y) * math.cos(p), -math.sin(p), math.cos(y) * math.cos(p)])
        right = np.array([math.cos(y), 0.0, -math.sin(y)])
        up = np.cross(forward, right)
        if up[1] < 0 or (abs(up[1]) < 1e-9 and np.dot(up, [math.sin(y), 0, math.cos(y)]) < 0):
            up = -up
        # rows: screen right, screen up, toward the viewer
        self.rot = np.array([right, up, -forward])
        self.bounds, self.scale = bounds, scale
        x0, x1, y0, y1, z0, z1 = bounds
        corners = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)])
        screen = corners @ self.rot.T
        self.left, right_ = screen[:, 0].min(), screen[:, 0].max()
        bottom, self.top = screen[:, 1].min(), screen[:, 1].max()
        self.width = max(int((right_ - self.left) * scale), 1)
        self.height = max(int((self.top - bottom) * scale), 1)

    def axes(self) -> str:
        """Which axes run right and up, as "right +X, up +Z"."""

        def name(vector) -> str:
            k = int(np.argmax(np.abs(vector)))
            return ('-' if vector[k] < 0 else '+') + 'XYZ'[k]

        return f'right {name(self.rot[0])}, up {name(self.rot[1])}'

    def pixel(self, point) -> tuple[float, float]:
        q = np.array(point, dtype=float) @ self.rot.T
        return (q[0] - self.left) * self.scale, (self.top - q[1]) * self.scale

    def within(self, point) -> bool:
        """Whether a point lies in the bounds, on X and Z."""
        x0, x1, _, _, z0, z1 = self.bounds
        return x0 <= point[0] <= x1 and z0 <= point[2] <= z1


def render(scene: list[SceneObject], textures: Textures, camera: Camera) -> Image.Image:
    """The scene's triangles within the camera's bounds, nearest in front."""
    image = np.full((camera.height, camera.width, 3), BACKGROUND, dtype=np.float32)
    depth = np.full((camera.height, camera.width), -np.inf)
    for obj in scene:
        for triangle in obj.triangles:
            _draw_triangle(image, depth, camera, textures, obj, triangle)
    return Image.fromarray(np.clip(image, 0, 255).astype(np.uint8))


def _culled(p: np.ndarray, bounds: Bounds) -> bool:
    x0, x1, y0, y1, z0, z1 = bounds
    return (
        p[:, 0].max() < x0
        or p[:, 0].min() > x1
        or p[:, 2].max() < z0
        or p[:, 2].min() > z1
        or p[:, 1].max() < y0 - 50
        or p[:, 1].min() > y1 + 50
    )


def _draw_triangle(
    image: np.ndarray,
    depth: np.ndarray,
    camera: Camera,
    textures: Textures,
    obj: SceneObject,
    triangle,
) -> None:
    material, points, uvs, normals = triangle
    p = np.array(points)
    if _culled(p, camera.bounds):
        return
    normal = np.cross(p[1] - p[0], p[2] - p[0])
    length = np.linalg.norm(normal)
    if length < 1e-9:
        return
    shade = 0.55 + 0.45 * abs(float(np.dot(normal / length, LIGHT)))
    # smooth surfaces (rails) shade by their vertex normals, across the face
    smooth = normals is not None and any(
        np.dot(np.array(n), normal) < 0.999 * np.linalg.norm(n) * length for n in normals
    )
    # where on screen, and which pixels it covers
    w, h, scale = camera.width, camera.height, camera.scale
    s = p @ camera.rot.T
    sx = (s[:, 0] - camera.left) * scale
    sy = (camera.top - s[:, 1]) * scale
    lo_x, hi_x = int(max(math.floor(sx.min()), 0)), int(min(math.ceil(sx.max()), w))
    lo_y, hi_y = int(max(math.floor(sy.min()), 0)), int(min(math.ceil(sy.max()), h))
    if lo_x >= hi_x or lo_y >= hi_y:
        return
    gx, gy = np.meshgrid(np.arange(lo_x, hi_x) + 0.5, np.arange(lo_y, hi_y) + 0.5)
    d = (sy[1] - sy[2]) * (sx[0] - sx[2]) + (sx[2] - sx[1]) * (sy[0] - sy[2])
    if abs(d) < 1e-12:
        return
    l1 = ((sy[1] - sy[2]) * (gx - sx[2]) + (sx[2] - sx[1]) * (gy - sy[2])) / d
    l2 = ((sy[2] - sy[0]) * (gx - sx[2]) + (sx[0] - sx[2]) * (gy - sy[2])) / d
    l3 = 1.0 - l1 - l2
    inside = (l1 >= -1e-6) & (l2 >= -1e-6) & (l3 >= -1e-6)
    z = l1 * s[0, 2] + l2 * s[1, 2] + l3 * s[2, 2]
    region = depth[lo_y:hi_y, lo_x:hi_x]
    ok = inside & (z > region)
    if not ok.any():
        return

    def blend(values) -> np.ndarray:
        """Per-corner values across the covered pixels."""
        v = np.array(values, dtype=float)
        return np.stack(
            [l1 * v[0, k] + l2 * v[1, k] + l3 * v[2, k] for k in range(v.shape[1])], axis=-1
        )

    if smooth:
        n = blend(normals)
        nx, ny, nz = n[..., 0], n[..., 1], n[..., 2]
        lit = np.abs(nx * LIGHT[0] + ny * LIGHT[1] + nz * LIGHT[2]) / np.maximum(
            np.sqrt(nx * nx + ny * ny + nz * nz), 1e-9
        )
        shade = (0.55 + 0.45 * lit[ok])[:, None]
    texture = None if is_rail(obj, material) or not uvs else textures.get(material)
    if is_rail(obj, material):
        # polished steel: diffuse plus a highlight toward the viewer
        if smooth:
            n = blend(normals)[ok]
        else:
            n = np.repeat((normal / length)[None, :], int(ok.sum()), axis=0)
        n = n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)
        half = LIGHT + camera.rot[2]
        half = half / np.linalg.norm(half)
        highlight = np.abs(n @ half) ** 24
        colour = (
            np.array(RAIL, dtype=np.float32) * (0.45 + 0.55 * np.abs(n @ LIGHT))[:, None]
            + 220.0 * highlight[:, None]
        )
    elif texture is not None:
        uv = blend(uvs)
        th, tw, _ = texture.shape
        tx = ((uv[..., 0] % 1.0) * tw).astype(int) % tw
        ty = ((uv[..., 1] % 1.0) * th).astype(int) % th
        colour = texture[ty[ok], tx[ok]] * shade
    else:
        colour = np.array(colour_of(obj, material), dtype=np.float32) * shade
    image[lo_y:hi_y, lo_x:hi_x][ok] = colour
    region[ok] = z[ok]


_POV_IGNORED_GROUPS = frozenset({'DepthTestCubes', 'Phys_FloorStopper', 'SkyLayer'})


class PerspectiveCamera:
    """Virtools-compatible horizontal-FOV perspective camera matching retail `InGameCam`."""

    def __init__(
        self,
        eye: tuple[float, float, float],
        target: tuple[float, float, float],
        *,
        width: int = 320,
        height: int = 240,
        fov_rad: float | None = None,
        near: float = 3.0,
        far: float = 1200.0,
    ) -> None:
        self.eye = np.asarray(eye, dtype=np.float64)
        self.target = np.asarray(target, dtype=np.float64)
        self.width = int(width)
        self.height = int(height)
        self.fov_rad = (
            float(CAMERA_RULES['fov_rad']) if fov_rad is None else float(fov_rad)  # type: ignore[arg-type]
        )
        self.near = float(near)
        self.far = float(far)
        self.focal_scale = math.cos(0.5 * self.fov_rad) / math.sin(0.5 * self.fov_rad)
        self.aspect = float(self.width) / float(max(self.height, 1))

        fwd = self.target - self.eye
        fwd_len = float(np.linalg.norm(fwd))
        if fwd_len < 1e-9:
            fwd = np.array([0.0, -1.0, 0.0], dtype=np.float64)
        else:
            fwd = fwd / fwd_len
        up_hint = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        if abs(float(np.dot(fwd, up_hint))) > 0.99:
            up_hint = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        # Left-handed Virtools camera basis: right = up_hint × forward, up = forward × right.
        right = np.cross(up_hint, fwd)
        right = right / np.linalg.norm(right)
        up = np.cross(fwd, right)
        up = up / np.linalg.norm(up)
        self.right = right
        self.up = up
        self.forward = fwd
        self.basis = np.vstack([right, up, fwd])  # (3, 3)

    def to_camera(self, pts: np.ndarray) -> np.ndarray:
        return (pts - self.eye) @ self.basis.T

    def project(self, point: tuple[float, float, float]) -> tuple[float, float, float] | None:
        """Project a world point to `(sx, sy, inv_z)` or `None` if behind `near`."""
        c = self.to_camera(np.asarray(point, dtype=np.float64))
        cz = float(c[2])
        if cz < self.near or cz > self.far:
            return None
        inv_z = 1.0 / cz
        ndc_x = (float(c[0]) * inv_z) * self.focal_scale
        ndc_y = (float(c[1]) * inv_z) * self.focal_scale * self.aspect
        sx = (0.5 + 0.5 * ndc_x) * self.width
        sy = (0.5 - 0.5 * ndc_y) * self.height
        return sx, sy, inv_z


def _clip_near_polygon(verts: np.ndarray, near: float) -> list[np.ndarray]:
    """Clip a 3D triangle in camera space against `cz >= near`, returning 0..2 triangles."""
    inside = verts[:, 2] >= near
    n_in = int(inside.sum())
    if n_in == 0:
        return []
    if n_in == 3:
        return [verts]
    poly: list[np.ndarray] = []
    for i in range(3):
        a = verts[i]
        b = verts[(i + 1) % 3]
        a_in = a[2] >= near
        b_in = b[2] >= near
        if a_in:
            poly.append(a)
        if a_in != b_in:
            t = (near - a[2]) / (b[2] - a[2])
            poly.append(a + t * (b - a))
    if len(poly) == 3:
        return [np.asarray(poly, dtype=np.float64)]
    if len(poly) == 4:
        return [
            np.asarray([poly[0], poly[1], poly[2]], dtype=np.float64),
            np.asarray([poly[0], poly[2], poly[3]], dtype=np.float64),
        ]
    return []


def render_perspective(
    scene: list[SceneObject],
    textures: Textures,
    camera: PerspectiveCamera,
    *,
    target_marker: tuple[float, float, float] | None = None,
    lookahead_marker: tuple[float, float, float] | None = None,
) -> Image.Image:
    """Render visible scene triangles through a retail-FOV perspective camera.

    Overlays a depth-aware target ball marker (green ring when unobstructed,
    red X-ray crosshair when hidden behind an occluding surface) and optional
    cyan lookahead road marker.
    """
    w, h = camera.width, camera.height
    image = np.full((h, w, 3), BACKGROUND, dtype=np.float32)
    inv_depth = np.zeros((h, w), dtype=np.float64)
    scale_x = 0.5 * camera.focal_scale * w
    scale_y = 0.5 * camera.focal_scale * camera.aspect * h
    cx0, cy0 = 0.5 * w, 0.5 * h

    for obj in scene:
        if not obj.visible or not obj.triangles:
            continue
        if _POV_IGNORED_GROUPS.intersection(obj.groups):
            continue
        if obj.name.startswith('SkyLayer'):
            continue

        # Vectorized object-level frustum + per-triangle frustum culling.
        valid_tris = [tri for tri in obj.triangles if len(tri.points) == 3]
        if not valid_tris:
            continue
        p_tris = np.asarray([tri.points for tri in valid_tris], dtype=np.float64)  # (N, 3, 3)
        flat = p_tris.reshape(-1, 3)
        c_min = flat.min(axis=0)
        c_max = flat.max(axis=0)
        center = 0.5 * (c_min + c_max)
        radius = 0.5 * float(np.linalg.norm(c_max - c_min))
        c_cen = camera.to_camera(center)
        if c_cen[2] + radius < camera.near or c_cen[2] - radius > camera.far:
            continue
        # Reject objects completely outside horizontal/vertical FOV cone.
        max_x_cone = (c_cen[2] + radius) / camera.focal_scale + radius * 1.5
        max_y_cone = (c_cen[2] + radius) / (camera.focal_scale * camera.aspect) + radius * 1.5
        if abs(c_cen[0]) > max_x_cone or abs(c_cen[1]) > max_y_cone:
            continue

        c_tris = camera.to_camera(flat).reshape(-1, 3, 3)  # (N, 3, 3)
        cz_all = c_tris[:, :, 2]
        in_z = (cz_all.max(axis=1) >= camera.near) & (cz_all.min(axis=1) <= camera.far)
        cand_indices = np.flatnonzero(in_z)
        if cand_indices.size == 0:
            continue

        for tri_i in cand_indices.tolist():
            triangle = valid_tris[tri_i]
            material = triangle[0]
            p = p_tris[tri_i]
            c_pts = c_tris[tri_i]
            normal = np.cross(p[1] - p[0], p[2] - p[0])
            length = float(np.linalg.norm(normal))
            if length < 1e-9:
                continue
            shade = 0.50 + 0.50 * abs(float(np.dot(normal / length, LIGHT)))
            base_col = np.array(colour_of(obj, material), dtype=np.float32) * shade

            for tri_c in _clip_near_polygon(c_pts, camera.near):
                inv_z = 1.0 / tri_c[:, 2]
                sx = cx0 + (tri_c[:, 0] * inv_z) * scale_x
                sy = cy0 - (tri_c[:, 1] * inv_z) * scale_y
                lo_x = int(max(math.floor(sx.min()), 0))
                hi_x = int(min(math.ceil(sx.max()), w))
                lo_y = int(max(math.floor(sy.min()), 0))
                hi_y = int(min(math.ceil(sy.max()), h))
                if lo_x >= hi_x or lo_y >= hi_y:
                    continue
                d = (sy[1] - sy[2]) * (sx[0] - sx[2]) + (sx[2] - sx[1]) * (sy[0] - sy[2])
                if abs(d) < 1e-9:
                    continue
                gx, gy = np.meshgrid(np.arange(lo_x, hi_x) + 0.5, np.arange(lo_y, hi_y) + 0.5)
                l1 = ((sy[1] - sy[2]) * (gx - sx[2]) + (sx[2] - sx[1]) * (gy - sy[2])) / d
                l2 = ((sy[2] - sy[0]) * (gx - sx[2]) + (sx[0] - sx[2]) * (gy - sy[2])) / d
                l3 = 1.0 - l1 - l2
                inside = (l1 >= -1e-6) & (l2 >= -1e-6) & (l3 >= -1e-6)
                z_pix = l1 * inv_z[0] + l2 * inv_z[1] + l3 * inv_z[2]
                region = inv_depth[lo_y:hi_y, lo_x:hi_x]
                ok = inside & (z_pix > region)
                if ok.any():
                    image[lo_y:hi_y, lo_x:hi_x][ok] = base_col
                    region[ok] = z_pix[ok]

    out_img = Image.fromarray(np.clip(image, 0, 255).astype(np.uint8))
    if target_marker is not None or lookahead_marker is not None:
        draw = ImageDraw.Draw(out_img)
        if lookahead_marker is not None:
            proj_la = camera.project(lookahead_marker)
            if proj_la is not None:
                lx, ly, _ = proj_la
                if 0 <= lx < w and 0 <= ly < h:
                    r = 5
                    draw.polygon(
                        [(lx, ly - r), (lx + r, ly), (lx, ly + r), (lx - r, ly)],
                        outline=(70, 235, 255),
                    )
        if target_marker is not None:
            proj = camera.project(target_marker)
            if proj is not None:
                tx, ty, t_inv_z = proj
                px, py = int(round(tx)), int(round(ty))
                if 0 <= px < w and 0 <= py < h:
                    occluded_pix = inv_depth[py, px] > t_inv_z + 1e-4
                    col = (255, 70, 70) if occluded_pix else (80, 255, 110)
                    r = 10
                    draw.ellipse((tx - r, ty - r, tx + r, ty + r), outline=col, width=2)
                    if occluded_pix:
                        draw.line((tx - r - 4, ty, tx + r + 4, ty), fill=col, width=2)
                        draw.line((tx, ty - r - 4, tx, ty + r + 4), fill=col, width=2)
    return out_img
