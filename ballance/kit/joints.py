"""Road transitions and markings in the same XYZ frame as the supporting mesh."""

from math import dist

from ..core.geometry import number, vector
from ..core.obj import Mesh
from ..core.shadow import tri_y_at, xz_poly_area, xz_tri_intersection
from ..core.surface import cross, sub


def transition(entry, exit, *, depth=5, top='Floor_Top_Border', side='Floor_Side', tile=5):
    """Join two oriented pairs of rim points. Keep the exact edge endpoints at both ports."""
    depth, tile = number(depth, 'depth'), number(tile, 'tile')
    if min(depth, tile) <= 0 or len(entry) != 2 or len(exit) != 2:
        raise ValueError('A transition needs two pairs of points and positive depth and tile size')
    rim = [vector(p) for p in (*entry, *reversed(exit))]
    turns = [cross(sub(rim[i - 1], rim[i - 2]), sub(rim[i], rim[i - 1]))[1] for i in range(4)]
    if max(turns) < 0:
        rim = [rim[1], rim[0], rim[3], rim[2]]
    elif min(turns) <= 0:
        raise ValueError('Ports must bound a convex, non-crossing transition')
    base = [(x, y - depth, z) for x, y, z in rim]
    mesh = Mesh()
    for material, ring, sign in ((top, rim, 1), (side, base, -1)):
        mesh.quad(material, (0, sign, 0), *((p, (p[0] / tile, p[2] / tile)) for p in ring))
    for i, a in enumerate(rim):
        b = rim[i - 1]
        end = dist(a, b) / tile
        mesh.quad(
            side,
            (b[2] - a[2], 0, a[0] - b[0]),
            (b, (0, 0)),
            (a, (end, 0)),
            (base[i], (end, depth / tile)),
            (base[i - 1], (0, depth / tile)),
        )
    return mesh


def project_marking(marking, support, *, lift=0.016, reach=0.2):
    """Clip decal triangles to nearby upward floor faces. Preserve the original UV mapping.

    Supply triangles from read_obj or SceneObject. Reach bounds vertical projection so a
    hole cannot stamp a second copy on an unrelated road far below.
    """
    lift, reach = number(lift, 'lift'), number(reach, 'reach')
    if not 0 < lift < reach:
        raise ValueError('Marking needs 0 < lift < reach')
    mesh = Mesh()
    floors = []
    for face in support:
        a, b, c = face.points
        if cross(sub(b, a), sub(c, a))[1] > 1e-10:
            floors.append(face.points)
    for tri in marking:
        points = tri.points
        if not tri.uvs or not tri.material:
            raise ValueError('Marking needs UVs and a material')
        if xz_poly_area([(x, z) for x, _, z in points]) < 1e-10:
            continue
        coords = [[(p[0], uv[i], p[2]) for p, uv in zip(points, tri.uvs)] for i in (0, 1)]
        for floor in floors:
            poly = xz_tri_intersection(points, floor)
            if not poly or any(
                abs(tri_y_at(floor, x, z) - tri_y_at(points, x, z)) > reach for x, z in poly
            ):
                continue
            corners = [
                ((x, tri_y_at(floor, x, z) + lift, z), tuple(tri_y_at(t, x, z) for t in coords))
                for x, z in poly
            ]
            for i in range(2, len(poly)):
                if xz_poly_area([poly[0], poly[i - 1], poly[i]]) > 1e-10:
                    mesh.triangle(tri.material, (0, 1, 0), corners[0], corners[i - 1], corners[i])
    return mesh
