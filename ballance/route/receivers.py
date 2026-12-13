"""Separate static display surfaces from intact collision meshes, before project hashing."""

from collections import defaultdict
from math import floor

from ..core.obj import Mesh, read_obj
from ..core.shadow import DEFAULT_VERTICAL_GAP
from ..core.surface import cross, sub
from .manifest import level_object
from .shadow_split import split_shadow_mesh


def receiver_flag(item, collision, visible):
    mode = item.get('shadow', 'auto')
    if mode == 'deck':
        if not visible:
            raise ValueError('A shadow deck must be visible')
        return True
    if mode == 'layered':
        if not visible or collision not in ('floor', 'wood', 'none'):
            raise ValueError('Layered shadows require a visible floor or marking')
        return False
    return mode


def _names(value):
    if isinstance(value, str):
        yield value
    elif isinstance(value, dict):
        for key, item in value.items():
            yield key
            yield from _names(item)
    elif isinstance(value, list):
        for item in value:
            yield from _names(item)


def partition_receivers(route, manifest, out, scripts):
    """Keep original origins and triangle winding. Only static objects can use detached views."""
    layers = {p['name']: p for p in route.get('props', []) if p.get('shadow') == 'layered'}
    if not layers:
        return
    objects = manifest['scenes'][0]['objects']
    by_name = {obj['name']: obj for obj in objects}
    targets = set(_names(scripts))
    for name, spec in layers.items():
        if name in targets:
            raise ValueError(f'{name}: scripted props must use shadow="deck" or boolean shadow')
        obj = by_name[name]
        owner = by_name[obj['mesh'].get('of', name)]
        materials = spec.get('shadow_materials')
        meshes = defaultdict(Mesh)
        for tri in read_obj(out / owner['mesh']['obj']):
            a, b, c = tri.points
            up = cross(sub(b, a), sub(c, a))[1] > 1e-10
            receives = up and (materials is None or tri.material in materials)
            band = floor(min(p[1] for p in tri.points) / DEFAULT_VERTICAL_GAP) if receives else None
            corners = [
                (p, tri.uvs[i] if tri.uvs else (0, 0)) + ((tri.normals[i],) if tri.normals else ())
                for i, p in enumerate(tri.points)
            ]
            meshes[band].triangle(tri.material, (0, 0, 0), *corners)
        if not any(k is not None for k in meshes):
            raise ValueError(f'{name}: no upward faces for layered shadows')
        obj['visible'] = False
        index = 0
        transform = obj['transform']
        for band in sorted(meshes, key=lambda b: (b is None, b)):
            mesh = meshes[band]
            chunks = mesh.split() if band is None else split_shadow_mesh(mesh)
            for chunk in chunks:
                label = f'{name}_View{index:03d}'
                file = f'Receiver_{len(objects)}.obj'
                if label in by_name or (out / file).exists():
                    raise ValueError(f'Duplicate receiver name or file: {label}, {file}')
                chunk.write(out / file)
                view = level_object(
                    label, file, transform['position'], ['Shadow'] if band is not None else []
                )
                view['transform'] = dict(transform)
                objects.append(view)
                by_name[label] = view
                index += 1
