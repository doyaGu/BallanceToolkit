"""Pure-Python glTF 2.0 (.glb / .gltf) reader, coordinate converter, and GLB layer appender.

Matches libnmo's exact Virtools (left-handed Y-up) <-> glTF 2.0 (right-handed Y-up)
involution (`src/export/export_gltf.c`):
  - position: (x, y, -z)
  - normal / direction: (nx, ny, -nz)
  - triangle winding: (i0, i2, i1)
  - UV0: (u, v) unchanged

Zero third-party dependencies (Python standard library only).
"""

from __future__ import annotations

import base64
import copy
import json
import math
import struct
import urllib.parse
import zlib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

GLB_MAGIC = b'glTF'
GLB_VERSION = 2
CHUNK_JSON = 0x4E4F534A
CHUNK_BIN = 0x004E4942

_COMPONENT_FMT: dict[int, tuple[str, int, float]] = {
    5120: ('b', 1, 127.0),  # BYTE
    5121: ('B', 1, 255.0),  # UNSIGNED_BYTE
    5122: ('h', 2, 32767.0),  # SHORT
    5123: ('H', 2, 65535.0),  # UNSIGNED_SHORT
    5125: ('I', 4, 4294967295.0),  # UNSIGNED_INT
    5126: ('f', 4, 1.0),  # FLOAT
}

_TYPE_COUNTS: dict[str, int] = {
    'SCALAR': 1,
    'VEC2': 2,
    'VEC3': 3,
    'VEC4': 4,
    'MAT2': 4,
    'MAT3': 9,
    'MAT4': 16,
}

Vec2 = tuple[float, float]
Vec3 = tuple[float, float, float]
Vec4 = tuple[float, float, float, float]
Mat4 = tuple[float, ...]  # 16 floats, row-major (r0..r3)

IDENTITY_MAT4: Mat4 = (
    1.0, 0.0, 0.0, 0.0,
    0.0, 1.0, 0.0, 0.0,
    0.0, 0.0, 1.0, 0.0,
    0.0, 0.0, 0.0, 1.0,
)


def encode_png_rgba(width: int, height: int, rgba: bytes) -> bytes:
    """Encode raw RGBA8888 pixel bytes into a deterministic standard PNG byte string."""
    if width <= 0 or height <= 0:
        raise ValueError(f'PNG dimensions must be positive, got {width}x{height}')
    expected = width * height * 4
    if len(rgba) != expected:
        raise ValueError(f'expected {expected} RGBA bytes for {width}x{height}, got {len(rgba)}')

    def _chunk(tag: bytes, payload: bytes) -> bytes:
        crc = zlib.crc32(tag + payload) & 0xFFFFFFFF
        return struct.pack('>I', len(payload)) + tag + payload + struct.pack('>I', crc)

    stride = width * 4
    scanlines = b''.join(
        b'\x00' + rgba[row * stride : (row + 1) * stride] for row in range(height)
    )
    ihdr = struct.pack('>IIBBBBB', width, height, 8, 6, 0, 0, 0)
    return (
        b'\x89PNG\r\n\x1a\n'
        + _chunk(b'IHDR', ihdr)
        + _chunk(b'IDAT', zlib.compress(scanlines, level=6))
        + _chunk(b'IEND', b'')
    )


def flip_z_vec3(v: Vec3) -> Vec3:
    """Self-inverse glTF <-> Virtools position/normal/direction Z-reflection."""
    return (float(v[0]), float(v[1]), -float(v[2]))


def _mat4_mul(a: Mat4, b: Mat4) -> Mat4:
    out = [0.0] * 16
    for r in range(4):
        ra = r * 4
        for c in range(4):
            out[ra + c] = (
                a[ra] * b[c]
                + a[ra + 1] * b[4 + c]
                + a[ra + 2] * b[8 + c]
                + a[ra + 3] * b[12 + c]
            )
    return tuple(out)


def _mat4_from_gltf_col_major(values: list[float]) -> Mat4:
    if len(values) != 16:
        raise ValueError(f'glTF node matrix must have 16 floats, got {len(values)}')
    out = [0.0] * 16
    for r in range(4):
        for c in range(4):
            out[r * 4 + c] = float(values[c * 4 + r])
    return tuple(out)


def _mat4_from_trs(
    translation: tuple[float, float, float] = (0.0, 0.0, 0.0),
    rotation: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0),
    scale: tuple[float, float, float] = (1.0, 1.0, 1.0),
) -> Mat4:
    tx, ty, tz = (float(v) for v in translation)
    qx, qy, qz, qw = (float(v) for v in rotation)
    qlen = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if qlen > 1e-12:
        qx, qy, qz, qw = qx / qlen, qy / qlen, qz / qlen, qw / qlen
    else:
        qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0
    sx, sy, sz = (float(v) for v in scale)

    xx, yy, zz = qx * qx, qy * qy, qz * qz
    xy, xz, yz = qx * qy, qx * qz, qy * qz
    wx, wy, wz = qw * qx, qw * qy, qw * qz

    r00 = (1.0 - 2.0 * (yy + zz)) * sx
    r01 = (2.0 * (xy - wz)) * sy
    r02 = (2.0 * (xz + wy)) * sz

    r10 = (2.0 * (xy + wz)) * sx
    r11 = (1.0 - 2.0 * (xx + zz)) * sy
    r12 = (2.0 * (yz - wx)) * sz

    r20 = (2.0 * (xz - wy)) * sx
    r21 = (2.0 * (yz + wx)) * sy
    r22 = (1.0 - 2.0 * (xx + yy)) * sz

    return (
        r00, r01, r02, tx,
        r10, r11, r12, ty,
        r20, r21, r22, tz,
        0.0, 0.0, 0.0, 1.0,
    )


def _node_local_matrix(node_dict: dict[str, Any]) -> Mat4:
    if 'matrix' in node_dict:
        return _mat4_from_gltf_col_major(node_dict['matrix'])
    t = node_dict.get('translation', (0.0, 0.0, 0.0))
    r = node_dict.get('rotation', (0.0, 0.0, 0.0, 1.0))
    s = node_dict.get('scale', (1.0, 1.0, 1.0))
    return _mat4_from_trs(tuple(t), tuple(r), tuple(s))


def _mat4_det3(m: Mat4) -> float:
    return (
        m[0] * (m[5] * m[10] - m[6] * m[9])
        - m[1] * (m[4] * m[10] - m[6] * m[8])
        + m[2] * (m[4] * m[9] - m[5] * m[8])
    )


def _mat4_transform_point(m: Mat4, p: Vec3) -> Vec3:
    x, y, z = p
    return (
        m[0] * x + m[1] * y + m[2] * z + m[3],
        m[4] * x + m[5] * y + m[6] * z + m[7],
        m[8] * x + m[9] * y + m[10] * z + m[11],
    )


def _mat4_transform_direction(m: Mat4, d: Vec3) -> Vec3:
    x, y, z = d
    ox = m[0] * x + m[1] * y + m[2] * z
    oy = m[4] * x + m[5] * y + m[6] * z
    oz = m[8] * x + m[9] * y + m[10] * z
    length = math.sqrt(ox * ox + oy * oy + oz * oz)
    if length <= 1e-12:
        return (1.0, 0.0, 0.0)
    return (ox / length, oy / length, oz / length)


def _mat4_transform_normal(m: Mat4, n: Vec3) -> Vec3:
    # Cofactor matrix of upper 3x3 (equals det * inv(M)^T).
    c00 = m[5] * m[10] - m[6] * m[9]
    c01 = -(m[4] * m[10] - m[6] * m[8])
    c02 = m[4] * m[9] - m[5] * m[8]

    c10 = -(m[1] * m[10] - m[2] * m[9])
    c11 = m[0] * m[10] - m[2] * m[8]
    c12 = -(m[0] * m[9] - m[1] * m[8])

    c20 = m[1] * m[6] - m[2] * m[5]
    c21 = -(m[0] * m[6] - m[2] * m[4])
    c22 = m[0] * m[5] - m[1] * m[4]

    det = m[0] * c00 + m[1] * c01 + m[2] * c02
    x, y, z = n
    if abs(det) > 1e-12:
        inv_det = 1.0 / det
        ox = (c00 * x + c01 * y + c02 * z) * inv_det
        oy = (c10 * x + c11 * y + c12 * z) * inv_det
        oz = (c20 * x + c21 * y + c22 * z) * inv_det
    else:
        ox = m[0] * x + m[1] * y + m[2] * z
        oy = m[4] * x + m[5] * y + m[6] * z
        oz = m[8] * x + m[9] * y + m[10] * z
    length = math.sqrt(ox * ox + oy * oy + oz * oz)
    if length <= 1e-12:
        return (0.0, 1.0, 0.0)
    return (ox / length, oy / length, oz / length)


def read_glb(path: Path) -> tuple[dict[str, Any], bytes]:
    """Parse a binary glTF 2.0 (.glb) file into `(gltf_json_dict, bin_bytes)`."""
    raw = Path(path).read_bytes()
    if len(raw) < 20:
        raise ValueError(f'{path}: truncated GLB header ({len(raw)} bytes)')
    magic, version, total_length = struct.unpack_from('<4sII', raw, 0)
    if magic != GLB_MAGIC:
        raise ValueError(f'{path}: invalid GLB magic {magic!r}')
    if version != GLB_VERSION:
        raise ValueError(f'{path}: unsupported GLB version {version}')
    if total_length > len(raw):
        raise ValueError(f'{path}: GLB declared length {total_length} exceeds file size {len(raw)}')

    offset = 12
    gltf_json: dict[str, Any] | None = None
    bin_bytes = b''
    while offset + 8 <= total_length:
        chunk_len, chunk_type = struct.unpack_from('<II', raw, offset)
        offset += 8
        if offset + chunk_len > total_length:
            raise ValueError(f'{path}: GLB chunk overflows declared total length')
        chunk_data = raw[offset : offset + chunk_len]
        offset += chunk_len
        if chunk_type == CHUNK_JSON:
            gltf_json = json.loads(chunk_data.decode('utf-8'))
        elif chunk_type == CHUNK_BIN:
            bin_bytes = chunk_data
    if gltf_json is None:
        raise ValueError(f'{path}: missing JSON chunk in GLB')
    return gltf_json, bin_bytes


def build_glb(gltf_json: dict[str, Any], bin_bytes: bytes = b'') -> bytes:
    """Serialize `(gltf_json, bin_bytes)` into a valid 4-byte-aligned GLB 2.0 byte payload."""
    doc = copy.deepcopy(gltf_json)
    if bin_bytes:
        padded_bin = bin_bytes + b'\x00' * ((-len(bin_bytes)) % 4)
        buffers = doc.setdefault('buffers', [])
        if not buffers:
            buffers.append({'byteLength': len(padded_bin)})
        else:
            buffers[0]['byteLength'] = len(padded_bin)
            buffers[0].pop('uri', None)
    else:
        padded_bin = b''

    json_raw = json.dumps(doc, separators=(',', ':'), ensure_ascii=False).encode('utf-8')
    padded_json = json_raw + b' ' * ((-len(json_raw)) % 4)

    total_len = 12 + 8 + len(padded_json) + (8 + len(padded_bin) if padded_bin else 0)
    parts = [
        struct.pack('<4sII', GLB_MAGIC, GLB_VERSION, total_len),
        struct.pack('<II', len(padded_json), CHUNK_JSON),
        padded_json,
    ]
    if padded_bin:
        parts.extend([struct.pack('<II', len(padded_bin), CHUNK_BIN), padded_bin])
    return b''.join(parts)


def write_glb(path: Path, gltf_json: dict[str, Any], bin_bytes: bytes = b'') -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(build_glb(gltf_json, bin_bytes))


def _decode_data_uri(uri: str) -> tuple[str | None, bytes]:
    header, sep, payload = uri.partition(',')
    if not sep or not header.startswith('data:'):
        raise ValueError(f'invalid data URI: {uri[:40]!r}')
    meta = header[5:]
    is_b64 = meta.endswith(';base64')
    mime = meta[:-7] if is_b64 else meta
    if is_b64:
        return (mime or None, base64.b64decode(payload))
    return (mime or None, urllib.parse.unquote_to_bytes(payload))


def _resolve_buffer_bytes(
    buf_spec: dict[str, Any], index: int, base_dir: Path, glb_bin: bytes
) -> bytes:
    uri = buf_spec.get('uri')
    if uri is None:
        if index == 0:
            return glb_bin
        raise ValueError(f'glTF buffer[{index}] omits uri outside GLB buffer 0')
    if uri.startswith('data:'):
        _, raw = _decode_data_uri(uri)
        return raw
    rel = urllib.parse.unquote(uri)
    target = (base_dir / rel).resolve()
    if not target.is_file():
        raise ValueError(f'glTF external buffer not found: {rel}')
    return target.read_bytes()


def _read_accessor(
    doc: dict[str, Any], buffers: list[bytes], accessor_index: int
) -> list[Any]:
    accessors = doc.get('accessors', [])
    if not 0 <= accessor_index < len(accessors):
        raise ValueError(f'glTF accessor index out of range: {accessor_index}')
    acc = accessors[accessor_index]
    comp_type = int(acc['componentType'])
    if comp_type not in _COMPONENT_FMT:
        raise ValueError(f'unsupported glTF componentType: {comp_type}')
    fmt_char, comp_size, norm_scale = _COMPONENT_FMT[comp_type]
    acc_type = acc['type']
    if acc_type not in _TYPE_COUNTS:
        raise ValueError(f'unsupported glTF accessor type: {acc_type!r}')
    elem_count = _TYPE_COUNTS[acc_type]
    count = int(acc['count'])
    normalized = bool(acc.get('normalized', False))
    packed_elem_size = comp_size * elem_count

    def _unpack_item(buf: bytes, pos: int) -> Any:
        vals = struct.unpack_from(f'<{elem_count}{fmt_char}', buf, pos)
        if normalized and comp_type != 5126:
            vals = tuple(max(-1.0, float(v) / norm_scale) for v in vals)
        return vals[0] if elem_count == 1 else tuple(vals)

    if 'bufferView' in acc:
        bv_idx = int(acc['bufferView'])
        bv = doc['bufferViews'][bv_idx]
        buf = buffers[int(bv['buffer'])]
        base_off = int(bv.get('byteOffset', 0)) + int(acc.get('byteOffset', 0))
        stride = int(bv.get('byteStride', packed_elem_size))
        if stride < packed_elem_size:
            raise ValueError(f'invalid bufferView byteStride {stride} < {packed_elem_size}')
        out = [_unpack_item(buf, base_off + i * stride) for i in range(count)]
    else:
        zero: Any = 0.0 if comp_type == 5126 or normalized else 0
        out = [zero if elem_count == 1 else (zero,) * elem_count for _ in range(count)]

    sparse = acc.get('sparse')
    if sparse:
        sp_count = int(sparse['count'])
        idx_spec = sparse['indices']
        idx_bv = doc['bufferViews'][int(idx_spec['bufferView'])]
        idx_buf = buffers[int(idx_bv['buffer'])]
        idx_off = int(idx_bv.get('byteOffset', 0)) + int(idx_spec.get('byteOffset', 0))
        idx_char, idx_size, _ = _COMPONENT_FMT[int(idx_spec['componentType'])]
        val_spec = sparse['values']
        val_bv = doc['bufferViews'][int(val_spec['bufferView'])]
        val_buf = buffers[int(val_bv['buffer'])]
        val_off = int(val_bv.get('byteOffset', 0)) + int(val_spec.get('byteOffset', 0))
        for k in range(sp_count):
            target_idx = struct.unpack_from(f'<{idx_char}', idx_buf, idx_off + k * idx_size)[0]
            out[target_idx] = _unpack_item(val_buf, val_off + k * packed_elem_size)
    return out


def _triangulate_indices(indices: list[int], mode: int) -> list[int]:
    if mode == 4:  # TRIANGLES
        n = (len(indices) // 3) * 3
        return indices[:n]
    if mode == 5:  # TRIANGLE_STRIP
        tris: list[int] = []
        for i in range(len(indices) - 2):
            a, b, c = indices[i], indices[i + 1], indices[i + 2]
            if i % 2 == 0:
                tris.extend((a, b, c))
            else:
                tris.extend((b, a, c))
        return tris
    if mode == 6:  # TRIANGLE_FAN
        tris = []
        if len(indices) >= 3:
            root = indices[0]
            for i in range(1, len(indices) - 1):
                tris.extend((root, indices[i], indices[i + 1]))
        return tris
    return []


@dataclass(frozen=True)
class GltfImage:
    index: int
    name: str
    mime_type: str | None
    data: bytes
    uri: str | None = None


@dataclass(frozen=True)
class GltfMaterial:
    index: int
    name: str
    base_color: Vec4
    emissive: Vec3
    alpha_mode: str
    alpha_cutoff: float
    double_sided: bool
    base_color_image: int | None
    extras: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class GltfPrimitive:
    """Mesh primitive already transformed into Virtools left-handed Y-up world coordinates."""

    positions: list[Vec3]
    normals: list[Vec3] | None
    uvs: list[Vec2] | None
    indices: list[int]
    material_index: int | None


@dataclass(frozen=True)
class GltfNode:
    index: int
    name: str
    parent_index: int | None
    world_matrix_gltf: Mat4
    world_pos_vt: Vec3
    forward_vt: Vec3
    yaw_deg_vt: float
    det_sign: float
    primitives: list[GltfPrimitive]
    extras: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class GltfScene:
    source: Path
    nodes: list[GltfNode]
    materials: list[GltfMaterial]
    images: list[GltfImage]
    asset: dict[str, Any] = field(default_factory=dict)


def _load_images(
    doc: dict[str, Any], buffers: list[bytes], base_dir: Path
) -> list[GltfImage]:
    images: list[GltfImage] = []
    for idx, img in enumerate(doc.get('images', [])):
        name = str(img.get('name') or f'Image_{idx:02d}')
        mime = img.get('mimeType')
        uri = img.get('uri')
        if 'bufferView' in img:
            bv = doc['bufferViews'][int(img['bufferView'])]
            buf = buffers[int(bv['buffer'])]
            off = int(bv.get('byteOffset', 0))
            length = int(bv['byteLength'])
            data = buf[off : off + length]
        elif isinstance(uri, str) and uri.startswith('data:'):
            data_mime, data = _decode_data_uri(uri)
            mime = mime or data_mime
            uri = None
        elif isinstance(uri, str):
            rel = urllib.parse.unquote(uri)
            target = (base_dir / rel).resolve()
            if target.is_file():
                data = target.read_bytes()
                if not name or name.startswith('Image_'):
                    name = target.stem
            else:
                # Preserve unresolved external image URIs (e.g. retail Ballance textures
                # exported by `nmo scene export`); importers requiring pixel payloads validate `data`.
                data = b''
        else:
            data = b''
        images.append(GltfImage(index=idx, name=name, mime_type=mime, data=data, uri=uri))
    return images


def _load_materials(doc: dict[str, Any]) -> list[GltfMaterial]:
    textures = doc.get('textures', [])
    materials: list[GltfMaterial] = []
    for idx, mat in enumerate(doc.get('materials', [])):
        pbr = mat.get('pbrMetallicRoughness') or {}
        raw_base = pbr.get('baseColorFactor', (1.0, 1.0, 1.0, 1.0))
        base_color: Vec4 = (
            float(raw_base[0]),
            float(raw_base[1]),
            float(raw_base[2]),
            float(raw_base[3]) if len(raw_base) > 3 else 1.0,
        )
        raw_em = mat.get('emissiveFactor', (0.0, 0.0, 0.0))
        emissive: Vec3 = (float(raw_em[0]), float(raw_em[1]), float(raw_em[2]))
        img_index: int | None = None
        tex_info = pbr.get('baseColorTexture')
        if isinstance(tex_info, dict) and 'index' in tex_info:
            tex_idx = int(tex_info['index'])
            if 0 <= tex_idx < len(textures) and 'source' in textures[tex_idx]:
                img_index = int(textures[tex_idx]['source'])
        extras = mat.get('extras') if isinstance(mat.get('extras'), dict) else {}
        materials.append(
            GltfMaterial(
                index=idx,
                name=str(mat.get('name') or f'Material_{idx:02d}'),
                base_color=base_color,
                emissive=emissive,
                alpha_mode=str(mat.get('alphaMode', 'OPAQUE')).upper(),
                alpha_cutoff=float(mat.get('alphaCutoff', 0.5)),
                double_sided=bool(mat.get('doubleSided', False)),
                base_color_image=img_index,
                extras=dict(extras),
            )
        )
    return materials


def load_gltf(path: Path) -> GltfScene:
    """Load a `.glb` or `.gltf` asset and convert node poses & geometry to Virtools space."""
    path = Path(path).resolve()
    suffix = path.suffix.lower()
    if suffix == '.glb':
        doc, glb_bin = read_glb(path)
    elif suffix == '.gltf':
        doc = json.loads(path.read_text(encoding='utf-8'))
        glb_bin = b''
    else:
        raise ValueError(f'unsupported glTF extension {path.suffix!r} (expected .glb or .gltf)')

    base_dir = path.parent
    buffers = [
        _resolve_buffer_bytes(buf_spec, idx, base_dir, glb_bin)
        for idx, buf_spec in enumerate(doc.get('buffers', []))
    ]
    images = _load_images(doc, buffers, base_dir)
    materials = _load_materials(doc)
    raw_nodes = doc.get('nodes', [])
    raw_meshes = doc.get('meshes', [])

    # Determine scene roots and parent links.
    scenes = doc.get('scenes', [])
    scene_idx = int(doc.get('scene', 0))
    if scenes and 0 <= scene_idx < len(scenes):
        roots = [int(i) for i in scenes[scene_idx].get('nodes', [])]
    else:
        referenced = {int(c) for n in raw_nodes for c in n.get('children', [])}
        roots = [i for i in range(len(raw_nodes)) if i not in referenced]

    # Decode raw mesh primitives once (in local glTF space) before node instancing.
    decoded_meshes: dict[int, list[tuple[list[Vec3], list[Vec3] | None, list[Vec2] | None, list[int], int | None]]] = {}
    for m_idx, mesh_dict in enumerate(raw_meshes):
        prims = []
        for prim in mesh_dict.get('primitives', []):
            mode = int(prim.get('mode', 4))
            if mode not in (4, 5, 6):
                continue
            attrs = prim.get('attributes') or {}
            if 'POSITION' not in attrs:
                continue
            pos = [tuple(float(v) for v in p) for p in _read_accessor(doc, buffers, int(attrs['POSITION']))]
            nrm = (
                [tuple(float(v) for v in n) for n in _read_accessor(doc, buffers, int(attrs['NORMAL']))]
                if 'NORMAL' in attrs
                else None
            )
            uv = (
                [(float(u[0]), float(u[1])) for u in _read_accessor(doc, buffers, int(attrs['TEXCOORD_0']))]
                if 'TEXCOORD_0' in attrs
                else None
            )
            if 'indices' in prim:
                raw_idx = [int(v) for v in _read_accessor(doc, buffers, int(prim['indices']))]
            else:
                raw_idx = list(range(len(pos)))
            tri_idx = _triangulate_indices(raw_idx, mode)
            if not tri_idx:
                continue
            mat_idx = int(prim['material']) if 'material' in prim else None
            prims.append((pos, nrm, uv, tri_idx, mat_idx))
        decoded_meshes[m_idx] = prims

    out_nodes: list[GltfNode] = []

    def _visit(node_idx: int, parent_idx: int | None, parent_mat: Mat4) -> None:
        if not 0 <= node_idx < len(raw_nodes):
            return
        nd = raw_nodes[node_idx]
        world_m = _mat4_mul(parent_mat, _node_local_matrix(nd))
        det = _mat4_det3(world_m)
        det_sign = -1.0 if det < 0.0 else 1.0

        pos_gltf = _mat4_transform_point(world_m, (0.0, 0.0, 0.0))
        pos_vt = flip_z_vec3(pos_gltf)
        # Node local +X axis in glTF -> Virtools forward direction & yaw.
        fwd_gltf = _mat4_transform_direction(world_m, (1.0, 0.0, 0.0))
        fwd_vt = flip_z_vec3(fwd_gltf)
        # Virtools turn_of((dx, dz)): turn = atan2(-dz, dx) in degrees (90 turns +X to -Z).
        yaw_deg = math.degrees(math.atan2(-fwd_vt[2], fwd_vt[0])) if (fwd_vt[0] ** 2 + fwd_vt[2] ** 2) > 1e-12 else 0.0

        vt_prims: list[GltfPrimitive] = []
        if 'mesh' in nd:
            m_idx = int(nd['mesh'])
            for local_pos, local_nrm, local_uv, tri_idx, mat_idx in decoded_meshes.get(m_idx, ()):
                vt_pos = [flip_z_vec3(_mat4_transform_point(world_m, p)) for p in local_pos]
                vt_nrm = (
                    [flip_z_vec3(_mat4_transform_normal(world_m, n)) for n in local_nrm]
                    if local_nrm is not None
                    else None
                )
                # Z-reflection reverses winding; negative-scale determinant flips again.
                flip_winding = det_sign > 0.0
                if flip_winding:
                    vt_idx: list[int] = []
                    for k in range(0, len(tri_idx), 3):
                        vt_idx.extend((tri_idx[k], tri_idx[k + 2], tri_idx[k + 1]))
                else:
                    vt_idx = list(tri_idx)
                vt_prims.append(
                    GltfPrimitive(
                        positions=vt_pos,
                        normals=vt_nrm,
                        uvs=list(local_uv) if local_uv is not None else None,
                        indices=vt_idx,
                        material_index=mat_idx,
                    )
                )

        extras = nd.get('extras') if isinstance(nd.get('extras'), dict) else {}
        out_nodes.append(
            GltfNode(
                index=node_idx,
                name=str(nd.get('name') or f'Node_{node_idx:02d}'),
                parent_index=parent_idx,
                world_matrix_gltf=world_m,
                world_pos_vt=pos_vt,
                forward_vt=fwd_vt,
                yaw_deg_vt=yaw_deg,
                det_sign=det_sign,
                primitives=vt_prims,
                extras=dict(extras),
            )
        )
        for child in nd.get('children', []):
            _visit(int(child), node_idx, world_m)

    for r_idx in roots:
        _visit(r_idx, None, IDENTITY_MAT4)

    return GltfScene(
        source=path,
        nodes=out_nodes,
        materials=materials,
        images=images,
        asset=dict(doc.get('asset') or {}),
    )


@dataclass(frozen=True)
class DiagnosticMeshSpec:
    """One diagnostic overlay mesh/layer to append onto an exported GLB scene."""

    node_name: str
    material_name: str
    color: Vec4
    positions: list[Vec3]
    normals: list[Vec3]
    indices: list[int]
    double_sided: bool = True
    virtools_coords: bool = True
    extras: dict[str, Any] = field(default_factory=dict)


def append_meshes_to_glb(
    base_glb: Path,
    specs: list[DiagnosticMeshSpec],
    output_glb: Path,
) -> dict[str, Any]:
    """Append diagnostic overlay meshes onto an existing GLB produced by `nmo scene export`."""
    doc, raw_bin = read_glb(base_glb)
    bin_buf = bytearray(raw_bin)
    if len(bin_buf) % 4:
        bin_buf.extend(b'\x00' * (4 - (len(bin_buf) % 4)))

    buffer_views = doc.setdefault('bufferViews', [])
    accessors = doc.setdefault('accessors', [])
    materials = doc.setdefault('materials', [])
    meshes = doc.setdefault('meshes', [])
    nodes = doc.setdefault('nodes', [])
    scenes = doc.setdefault('scenes', [])
    if not scenes:
        scenes.append({'nodes': []})
        doc['scene'] = 0
    scene_idx = int(doc.get('scene', 0))
    scene_nodes = scenes[scene_idx].setdefault('nodes', [])

    def _append_bytes(payload: bytes, target: int) -> int:
        if len(bin_buf) % 4:
            bin_buf.extend(b'\x00' * (4 - (len(bin_buf) % 4)))
        offset = len(bin_buf)
        bin_buf.extend(payload)
        bv_idx = len(buffer_views)
        buffer_views.append(
            {
                'buffer': 0,
                'byteOffset': offset,
                'byteLength': len(payload),
                'target': target,
            }
        )
        return bv_idx

    appended_nodes: list[str] = []
    for spec in specs:
        if not spec.positions or not spec.indices:
            continue
        if len(spec.normals) != len(spec.positions):
            raise ValueError(
                f'diagnostic layer {spec.node_name!r}: normals count {len(spec.normals)} '
                f'!= positions count {len(spec.positions)}'
            )
        if spec.virtools_coords:
            pos_gltf = [flip_z_vec3(p) for p in spec.positions]
            nrm_gltf = [flip_z_vec3(n) for n in spec.normals]
            idx_gltf: list[int] = []
            for k in range(0, len(spec.indices) - 2, 3):
                idx_gltf.extend((spec.indices[k], spec.indices[k + 2], spec.indices[k + 1]))
        else:
            pos_gltf = list(spec.positions)
            nrm_gltf = list(spec.normals)
            idx_gltf = list(spec.indices)

        xs = [p[0] for p in pos_gltf]
        ys = [p[1] for p in pos_gltf]
        zs = [p[2] for p in pos_gltf]
        pos_bytes = b''.join(struct.pack('<3f', p[0], p[1], p[2]) for p in pos_gltf)
        nrm_bytes = b''.join(struct.pack('<3f', n[0], n[1], n[2]) for n in nrm_gltf)
        idx_bytes = b''.join(struct.pack('<I', i) for i in idx_gltf)

        pos_bv = _append_bytes(pos_bytes, 34962)  # ARRAY_BUFFER
        nrm_bv = _append_bytes(nrm_bytes, 34962)
        idx_bv = _append_bytes(idx_bytes, 34963)  # ELEMENT_ARRAY_BUFFER

        pos_acc = len(accessors)
        accessors.append(
            {
                'bufferView': pos_bv,
                'componentType': 5126,
                'count': len(pos_gltf),
                'type': 'VEC3',
                'min': [min(xs), min(ys), min(zs)],
                'max': [max(xs), max(ys), max(zs)],
            }
        )
        nrm_acc = len(accessors)
        accessors.append(
            {
                'bufferView': nrm_bv,
                'componentType': 5126,
                'count': len(nrm_gltf),
                'type': 'VEC3',
            }
        )
        idx_acc = len(accessors)
        accessors.append(
            {
                'bufferView': idx_bv,
                'componentType': 5125,
                'count': len(idx_gltf),
                'type': 'SCALAR',
            }
        )

        alpha = float(spec.color[3])
        mat_entry: dict[str, Any] = {
            'name': spec.material_name,
            'pbrMetallicRoughness': {
                'baseColorFactor': [float(c) for c in spec.color],
                'metallicFactor': 0.0,
                'roughnessFactor': 0.9,
            },
            'doubleSided': bool(spec.double_sided),
        }
        if alpha < 0.999:
            mat_entry['alphaMode'] = 'BLEND'
        mat_idx = len(materials)
        materials.append(mat_entry)

        mesh_idx = len(meshes)
        meshes.append(
            {
                'name': f'{spec.node_name}_Mesh',
                'primitives': [
                    {
                        'attributes': {'POSITION': pos_acc, 'NORMAL': nrm_acc},
                        'indices': idx_acc,
                        'material': mat_idx,
                        'mode': 4,
                    }
                ],
            }
        )

        node_entry: dict[str, Any] = {'name': spec.node_name, 'mesh': mesh_idx}
        if spec.extras:
            node_entry['extras'] = dict(spec.extras)
        node_idx = len(nodes)
        nodes.append(node_entry)
        scene_nodes.append(node_idx)
        appended_nodes.append(spec.node_name)

    write_glb(output_glb, doc, bytes(bin_buf))
    return {
        'output': str(Path(output_glb).resolve()),
        'size_bytes': Path(output_glb).stat().st_size,
        'appended_nodes': appended_nodes,
        'total_nodes': len(nodes),
        'total_meshes': len(meshes),
        'total_materials': len(materials),
    }


__all__ = [
    'CHUNK_BIN',
    'CHUNK_JSON',
    'DiagnosticMeshSpec',
    'GLB_MAGIC',
    'GLB_VERSION',
    'GltfImage',
    'GltfMaterial',
    'GltfNode',
    'GltfPrimitive',
    'GltfScene',
    'IDENTITY_MAT4',
    'append_meshes_to_glb',
    'build_glb',
    'encode_png_rgba',
    'flip_z_vec3',
    'load_gltf',
    'read_glb',
    'write_glb',
]
