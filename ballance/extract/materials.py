"""The materials of Ballance's levels, as project manifest materials.

The 13 original levels share one set of materials: each name has the same
colors, render settings and texture in every level it appears in.  They are
read from the level files with the nmo CLI and written as the root
"materials" of a project manifest (see docs/ballance-level-format.md), so a
generated level can use the game's own materials by name.

Textures are written as external references to the game's texture files,
with the pixel format the original levels give them.  Settings equal to a
new material's defaults are left out.
"""

from __future__ import annotations

import collections
import json
import sys
from pathlib import Path

from ..core.nmo import Nmo

TEXTURE_BLENDS = {
    1: 'decal',
    2: 'modulate',
    3: 'decal_alpha',
    4: 'modulate_alpha',
    7: 'copy',
    8: 'add',
}
BLEND_FACTORS = {
    1: 'zero',
    2: 'one',
    3: 'src_color',
    4: 'inv_src_color',
    5: 'src_alpha',
    6: 'inv_src_alpha',
    7: 'dest_alpha',
    8: 'inv_dest_alpha',
    9: 'dest_color',
    10: 'inv_dest_color',
}
ALPHA_FUNCS = {
    1: 'never',
    2: 'less',
    3: 'equal',
    4: 'less_equal',
    5: 'greater',
    6: 'not_equal',
    7: 'greater_equal',
    8: 'always',
}
TEXTURE_FORMATS = {
    '_32_ARGB8888': 'argb8888',
    '_32_RGB888': 'rgb888',
    '_16_RGB565': 'rgb565',
    '_16_ARGB1555': 'argb1555',
    '_16_ARGB4444': 'argb4444',
}
FILTER_MODES = {
    1: 'nearest',
    2: 'linear',
    3: 'mip_nearest',
    4: 'mip_linear',
    5: 'linear_mip_nearest',
    6: 'linear_mip_linear',
    7: 'anisotropic',
}
WRAP_MODES = {
    1: 'wrap',
    2: 'mirror',
    3: 'clamp',
    4: 'border',
}

# A new CKMaterial's render settings (RCKMaterial's constructor).
DEFAULT_TEXTURE_BLEND = 4
DEFAULT_SOURCE_BLEND = 2
DEFAULT_DEST_BLEND = 1
DEFAULT_MIN_FILTER = 2
DEFAULT_MAG_FILTER = 2
DEFAULT_WRAP = 1


def export(nmo: Nmo, path: Path, class_name: str) -> list[dict]:
    """The objects of a class, with their fields by name."""
    return [
        {'id': o['id'], 'name': o['name'], 'fields': {f['name']: f for f in o['fields']}}
        for o in nmo.objects(path, class_name)
    ]


def color(field: dict) -> list[float]:
    """A color field's r, g, b and a."""
    return [round(float(channel['value']), 6) for channel in field['value']]


def texture_entry(texture: dict) -> dict:
    fields = texture['fields']
    names = fields['slot_filenames'].get('items') or []
    entry = {
        'texture': json.loads(names[0]) if names else texture['name'],
        'texture_save': 'external',
    }
    video = fields.get('desired_video_format', {}).get('value')
    if fields.get('has_desired_video_format', {}).get('value') and video in TEXTURE_FORMATS:
        entry['texture_format'] = TEXTURE_FORMATS[video]
    return entry


def material_entry(material: dict, textures: dict[int, dict]) -> dict:
    fields = material['fields']
    entry: dict = {'name': material['name']}
    for key in ('diffuse', 'ambient', 'specular', 'emissive'):
        entry[key] = color(fields[key])
    entry['specular_power'] = round(float(fields['power']['value']), 4)

    texture_id = fields['texture_0']['value']
    if texture_id in textures:
        entry.update(texture_entry(textures[texture_id]))

    def value(name: str) -> int:
        return fields[name]['value']

    blend = {}
    if value('texture_blend') != DEFAULT_TEXTURE_BLEND:
        blend['texture'] = TEXTURE_BLENDS[value('texture_blend')]
    # The blend factors and the alpha function only count while blending or
    # the alpha test is on; the manifest turns them on by giving them.
    if value('alpha_blend'):
        blend['source'] = BLEND_FACTORS[value('source_blend')]
        blend['destination'] = BLEND_FACTORS[value('dest_blend')]
    elif (value('source_blend'), value('dest_blend')) != (DEFAULT_SOURCE_BLEND, DEFAULT_DEST_BLEND):
        print(
            f'{material["name"]}: blend factors set while blending is off, dropped', file=sys.stderr
        )
    if blend:
        entry['blend'] = blend
    if value('alpha_test'):
        entry['alpha'] = {'func': ALPHA_FUNCS[value('alpha_func')], 'ref': value('alpha_ref')}
    if value('two_sided'):
        entry['two_sided'] = True
    if not value('z_write'):
        entry['z_write'] = False
    return entry


def _decode_slot_filename(raw: str) -> str:
    try:
        decoded = json.loads(raw)
        if isinstance(decoded, str):
            return decoded
    except ValueError:
        pass
    return raw


def texture_file_stem(path: str) -> str:
    """Match libnmo's nmo_project_texture_file_stem for external texture naming."""
    leaf = path.replace('\\', '/').rsplit('/', 1)[-1]
    dot = leaf.rfind('.')
    if dot > 0:
        return leaf[:dot]
    return leaf or path


def is_embedded_texture(texture: dict) -> bool:
    """True when a CKTexture carries an embedded bitmap rather than external slot paths."""
    fields = texture['fields']
    return int(fields.get('bitmap_kind', {}).get('value') or 0) != 0


def unpack_material_entry(
    material: dict,
    textures: dict[int, dict],
    embedded_paths: dict[int, str],
    *,
    name_override: str | None = None,
    warnings: list[str] | None = None,
) -> dict:
    """Convert any CKMaterial (with external or embedded textures and slots 0..3) into a manifest entry."""
    fields = material['fields']
    mat_name = name_override if name_override is not None else str(material['name'])
    entry: dict = {'name': mat_name}
    for key in ('diffuse', 'ambient', 'specular', 'emissive'):
        entry[key] = color(fields[key])
    entry['specular_power'] = round(float(fields['power']['value']), 4)

    slot_specs: list[tuple[int, str, str, bool, str | None]] = []
    for slot in range(4):
        tex_field = fields.get(f'texture_{slot}')
        tex_id = int(tex_field['value'] or 0) if tex_field else 0
        if tex_id not in textures:
            continue
        tex = textures[tex_id]
        tfields = tex['fields']
        tname = str(tex.get('name') or '')
        video = tfields.get('desired_video_format', {}).get('value')
        fmt = (
            TEXTURE_FORMATS[video]
            if tfields.get('has_desired_video_format', {}).get('value') and video in TEXTURE_FORMATS
            else None
        )
        if tex_id in embedded_paths:
            slot_specs.append((slot, embedded_paths[tex_id], tname, False, fmt))
        elif not is_embedded_texture(tex):
            names = tfields.get('slot_filenames', {}).get('items') or []
            path = _decode_slot_filename(names[0]) if names else tname
            if path:
                slot_specs.append((slot, path, tname, True, fmt))
            elif warnings is not None:
                warnings.append(
                    f'material {mat_name!r} slot {slot}: empty external texture {tname!r} skipped'
                )
        elif warnings is not None:
            warnings.append(
                f'material {mat_name!r} slot {slot}: embedded texture {tname!r} was not extracted'
            )

    if slot_specs:
        external_flags = {is_ext for _, _, _, is_ext, _ in slot_specs}
        if len(external_flags) > 1 and warnings is not None:
            warnings.append(
                f'material {mat_name!r} mixes external and embedded texture slots; keeping slot 0 mode'
            )
        is_external = slot_specs[0][3]
        if is_external:
            entry['texture_save'] = 'external'
        chosen_fmt = next((fmt for _, _, _, _, fmt in slot_specs if fmt), None)
        if chosen_fmt:
            entry['texture_format'] = chosen_fmt

        extra_slots: list[dict] = []
        for slot, path, tname, slot_ext, _ in slot_specs:
            if slot_ext != is_external:
                continue
            default_name = (
                texture_file_stem(path)
                if is_external
                else (f'{mat_name}_Texture' if slot == 0 else f'{mat_name}_Texture{slot}')
            )
            needs_name = bool(tname) and (not is_external or tname != default_name)
            if slot == 0:
                entry['texture'] = path
                if needs_name:
                    entry['texture_name'] = tname
            else:
                slot_entry: dict = {'slot': slot, 'path': path}
                if needs_name:
                    slot_entry['name'] = tname
                extra_slots.append(slot_entry)
        if extra_slots:
            entry['textures'] = extra_slots

    def value(name: str) -> int:
        return int(fields[name]['value'])

    blend: dict = {}
    tb = value('texture_blend')
    if tb != DEFAULT_TEXTURE_BLEND and tb in TEXTURE_BLENDS:
        blend['texture'] = TEXTURE_BLENDS[tb]
    if value('alpha_blend'):
        sb, db = value('source_blend'), value('dest_blend')
        if sb in BLEND_FACTORS:
            blend['source'] = BLEND_FACTORS[sb]
        if db in BLEND_FACTORS:
            blend['destination'] = BLEND_FACTORS[db]
    if blend:
        entry['blend'] = blend

    filt: dict = {}
    minf, magf = value('min_filter'), value('mag_filter')
    if minf != DEFAULT_MIN_FILTER and minf in FILTER_MODES:
        filt['min'] = FILTER_MODES[minf]
    if magf != DEFAULT_MAG_FILTER and magf in FILTER_MODES:
        filt['mag'] = FILTER_MODES[magf]
    if filt:
        entry['filter'] = filt

    wrap = value('address_mode')
    if wrap != DEFAULT_WRAP and wrap in WRAP_MODES:
        entry['wrap'] = WRAP_MODES[wrap]

    if value('alpha_test'):
        af = value('alpha_func')
        if af in ALPHA_FUNCS:
            entry['alpha'] = {'func': ALPHA_FUNCS[af], 'ref': value('alpha_ref')}
    if value('two_sided'):
        entry['two_sided'] = True
    if not value('z_write'):
        entry['z_write'] = False
    return entry


def extract_materials(levels: list[Path], nmo: Nmo) -> list[dict]:
    """The materials of the levels, one entry each, sorted by name; a material
    that differs between levels as most levels have it (the others are
    reported on stderr)."""
    variants: dict[str, collections.Counter] = collections.defaultdict(collections.Counter)
    for level in levels:
        textures = {t['id']: t for t in export(nmo, level, 'CKTexture')}
        for material in export(nmo, level, 'CKMaterial'):
            entry = material_entry(material, textures)
            variants[entry['name']][json.dumps(entry, sort_keys=True)] += 1
    materials = []
    for name in sorted(variants):
        counts = variants[name].most_common()
        if len(counts) > 1:
            print(
                f'{name}: {len(counts)} variants across levels, keeping the one '
                f'{counts[0][1]} of {sum(c for _, c in counts)} levels use',
                file=sys.stderr,
            )
        materials.append(json.loads(counts[0][0]))
    return materials
