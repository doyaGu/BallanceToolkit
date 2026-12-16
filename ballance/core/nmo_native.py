"""In-process libnmo C API bridge for high-throughput document read, edit, and export.

Wraps libnmo's stable consumer C API via ctypes (matching libnmo's `bindings/python/nmo`)
so `ballance.core.nmo.Nmo` can inspect, validate, compare, export glTF, and
apply script edit plans in-process without repeated CLI subprocess startup,
data-table reloads, or redundant `.nmo` decompression.

All handles are strictly owned and released on cache eviction, `invalidate()`,
`close()`, or interpreter exit. Callers transparently fall back to the `nmo`
CLI when no matching shared `libnmo` library is present.
"""

from __future__ import annotations

from array import array
import atexit
from collections import OrderedDict
import ctypes
import ctypes.util
from dataclasses import dataclass
import json
import os
from pathlib import Path
import struct
import sys
from typing import Any, Iterator, Sequence
import weakref

from . import libnmo

__all__ = [
    'EXPECTED_ABI_VERSION',
    'NativeMeshView',
    'NativeNmo',
    'NativeNmoError',
    'NativeSceneBvh',
    'NativeSceneEntity',
    'NativeSceneGeometry',
    'RASTER_TRI_HAS_TEXTURE',
    'RASTER_TRI_SMOOTH_NORMALS',
    'RASTER_TRI_SPECULAR',
    'SCENE_EXTRACT_ALL_3D_ENTITIES',
    'SCENE_EXTRACT_DERIVE_NORMALS',
    'SCENE_EXTRACT_INCLUDE_HIDDEN',
    'VXMESH_PRELITMODE',
    'discover_data_dir',
    'discover_library',
    'has_native_scene_query',
    'has_native_scene_raster',
    'native_raster_ortho',
    'native_raster_perspective',
]

EXPECTED_ABI_VERSION = (0, 3)
VXMESH_PRELITMODE = 0x00000080
NMO_CKOBJECT_VISIBLE = 0x01
RASTER_TRI_SMOOTH_NORMALS = 1 << 0
RASTER_TRI_SPECULAR = 1 << 1
RASTER_TRI_HAS_TEXTURE = 1 << 2
SCENE_EXTRACT_INCLUDE_HIDDEN = 1 << 0
SCENE_EXTRACT_DERIVE_NORMALS = 1 << 1
SCENE_EXTRACT_ALL_3D_ENTITIES = 1 << 2

c_bool = ctypes.c_bool
c_char_p = ctypes.c_char_p
c_float = ctypes.c_float
c_int = ctypes.c_int
c_int32 = ctypes.c_int32
c_size_t = ctypes.c_size_t
c_uint8 = ctypes.c_uint8
c_uint32 = ctypes.c_uint32
c_uint64 = ctypes.c_uint64
c_void_p = ctypes.c_void_p
POINTER = ctypes.POINTER


def parse_bool_field(value: Any) -> bool:
    """Parse a reflected libnmo CKPGUID_BOOL field value (bool, int, or string)."""
    if isinstance(value, bool):
        return value
    if isinstance(value, int):
        return value != 0
    if isinstance(value, str):
        return value.strip().lower() in ('true', '1')
    return False


@dataclass(frozen=True, slots=True)
class NativeMeshView:
    """Owned binary snapshot of one CKMesh copied directly from libnmo memory.

    `vertices_bytes` packs `vertex_count * 8` little-endian float32 values
    `(px, py, pz, nx, ny, nz, u, v)`; `indices_bytes` packs `face_count * 3`
    little-endian uint16 vertex indices.
    """

    id: int
    name: str
    flags: int
    vertex_count: int
    face_count: int
    material_group_count: int
    vertices_bytes: bytes
    indices_bytes: bytes
    face_materials: tuple[int, ...] | None = None
    material_ids: tuple[int, ...] | None = None
    zero_normals_stored: bool = False

    @property
    def prelit(self) -> bool:
        return bool(self.flags & VXMESH_PRELITMODE)

    def iter_vertices(self) -> Iterator[tuple[float, float, float, float, float, float, float, float]]:
        """Yield `(px, py, pz, nx, ny, nz, u, v)` tuples directly from the C vertex buffer."""
        if not self.vertices_bytes:
            return iter(())
        return struct.iter_unpack('<8f', self.vertices_bytes)

    def unpack_indices(self) -> array:
        """Return an `array('H')` of `face_count * 3` vertex indices."""
        indices = array('H')
        if self.indices_bytes:
            indices.frombytes(self.indices_bytes)
            if sys.byteorder != 'little':
                indices.byteswap()
        return indices


@dataclass(frozen=True, slots=True)
class NativeSceneEntity:
    """One extracted 3D entity span referencing slices of a `NativeSceneGeometry`."""

    entity_id: int
    name: str
    mesh_id: int
    first_triangle: int
    triangle_count: int
    visible: bool
    visibility_flags: int
    world_matrix: tuple[float, ...]
    bbox_min: tuple[float, float, float]
    bbox_max: tuple[float, float, float]
    groups: tuple[str, ...]


@dataclass(frozen=True, slots=True)
class NativeSceneGeometry:
    """Owned flat world-space triangle buffers extracted directly from a libnmo document."""

    entities: tuple[NativeSceneEntity, ...]
    positions_xyz: Any  # np.ndarray (T, 3, 3) float32
    normals_xyz: Any  # np.ndarray (T, 3, 3) float32
    uvs_uv: Any  # np.ndarray (T, 3, 2) float32
    tri_entity_index: Any  # np.ndarray (T,) uint32
    tri_material_id: Any  # np.ndarray (T,) uint32
    tri_material_slot: Any  # np.ndarray (T,) uint32
    material_names_by_id: dict[int, str]


class _ContextDesc(ctypes.Structure):
    _fields_ = [
        ('allocator', c_void_p),
        ('logger', c_void_p),
        ('thread_pool_size', c_int),
        ('data_dir', c_char_p),
    ]


class _LoadOptions(ctypes.Structure):
    _fields_ = [
        ('flags', c_int),
        ('profile', c_int),
        ('max_included_name_len', c_uint32),
        ('max_included_file_size', c_uint32),
        ('max_unpacked_size', c_uint64),
        ('max_object_count', c_uint32),
        ('collect_perf_stats', c_bool),
        ('perf_stats', c_void_p),
        ('diagnostics', c_void_p),
    ]


class _FileInfo(ctypes.Structure):
    _fields_ = [
        ('file_version', c_uint32),
        ('file_version2', c_uint32),
        ('ck_version', c_uint32),
        ('product_version', c_uint32),
        ('product_build', c_uint32),
        ('file_size', c_size_t),
        ('object_count', c_uint32),
        ('manager_count', c_uint32),
        ('write_mode', c_uint32),
        ('crc_status', c_int),
        ('crc_stored', c_uint32),
        ('crc_computed', c_uint32),
    ]


class _GltfExportOptions(ctypes.Structure):
    _fields_ = [('embed_textures', c_bool), ('apply_color_key', c_bool)]


_GLTF_STATS_FIELDS = (
    'nodes',
    'meshes',
    'primitives',
    'materials',
    'textures',
    'images_embedded',
    'images_external',
    'images_missing',
    'vertices',
    'triangles',
)


class _GltfExportStats(ctypes.Structure):
    _fields_ = [(name, c_size_t) for name in _GLTF_STATS_FIELDS]


class _Guid(ctypes.Structure):
    _fields_ = [('d1', c_uint32), ('d2', c_uint32)]


class _ObjectCreateDesc(ctypes.Structure):
    _fields_ = [('class_id', c_uint32), ('name', c_char_p), ('type_guid', _Guid)]


class _ObjectFieldEdit(ctypes.Structure):
    _fields_ = [('field_name', c_char_p), ('value_str', c_char_p)]


class _ObjectFieldEditResult(ctypes.Structure):
    _fields_ = [('applied', c_size_t), ('failed', c_size_t)]


class _EditPlanManifest(ctypes.Structure):
    _fields_ = [('input_path', c_char_p), ('output_path', c_char_p), ('plan', c_void_p)]


class _MeshView(ctypes.Structure):
    _fields_ = [
        ('flags', c_uint32),
        ('vertex_count', c_uint32),
        ('face_count', c_uint32),
        ('material_group_count', c_uint32),
        ('vertices', c_void_p),
        ('face_indices', c_void_p),
    ]


class _Entity3dView(ctypes.Structure):
    _fields_ = [
        ('world_matrix', c_float * 16),
        ('visibility_flags', c_uint32),
        ('entity_flags', c_uint32),
        ('moveable_flags', c_uint32),
        ('current_mesh_id', c_uint32),
        ('parent_id', c_uint32),
    ]


class _SceneEntitySpan(ctypes.Structure):
    _fields_ = [
        ('entity_id', c_uint32),
        ('mesh_id', c_uint32),
        ('first_triangle', c_uint32),
        ('triangle_count', c_uint32),
        ('visibility_flags', c_uint32),
        ('world_matrix', c_float * 16),
        ('bbox_min', c_float * 3),
        ('bbox_max', c_float * 3),
    ]


class _SceneGeometryView(ctypes.Structure):
    _fields_ = [
        ('entity_count', c_uint32),
        ('triangle_count', c_uint32),
        ('entities', POINTER(_SceneEntitySpan)),
        ('positions_xyz', c_void_p),
        ('normals_xyz', c_void_p),
        ('uvs_uv', c_void_p),
        ('tri_entity_index', c_void_p),
        ('tri_material_id', c_void_p),
        ('tri_material_slot', c_void_p),
    ]


class _RasterTexture(ctypes.Structure):
    _fields_ = [
        ('rgb', c_void_p),
        ('width', c_uint32),
        ('height', c_uint32),
    ]


class _RasterOrthoCamera(ctypes.Structure):
    _fields_ = [
        ('rot', c_float * 9),
        ('bounds', c_float * 6),
        ('left', c_float),
        ('top', c_float),
        ('scale', c_float),
        ('light', c_float * 3),
        ('ambient', c_float),
        ('diffuse', c_float),
        ('specular_ambient', c_float),
        ('specular_diffuse', c_float),
        ('specular_strength', c_float),
        ('specular_power', c_float),
        ('background', c_uint8 * 3),
        ('clear_buffers', c_uint8),
        ('width', c_uint32),
        ('height', c_uint32),
    ]


class _RasterPerspCamera(ctypes.Structure):
    _fields_ = [
        ('eye', c_float * 3),
        ('basis', c_float * 9),
        ('focal_scale', c_float),
        ('aspect', c_float),
        ('near_plane', c_float),
        ('far_plane', c_float),
        ('light', c_float * 3),
        ('ambient', c_float),
        ('diffuse', c_float),
        ('background', c_uint8 * 3),
        ('clear_buffers', c_uint8),
        ('width', c_uint32),
        ('height', c_uint32),
    ]


_BEHAVIOR_ACTION_FN = ctypes.CFUNCTYPE(c_int32, c_void_p, c_void_p)

_CORE_PROTOTYPES: dict[str, tuple[Any, list[Any]]] = {
    'nmo_version': (c_char_p, []),
    'nmo_version_int': (c_uint32, []),
    'nmo_error_string': (c_char_p, [c_int32]),
    'nmo_last_error_code': (c_int, []),
    'nmo_last_error_message': (c_char_p, []),
    'nmo_last_error_clear': (None, []),
    'nmo_context_create': (c_void_p, [POINTER(_ContextDesc)]),
    'nmo_context_release': (None, [c_void_p]),
    'nmo_load_options_default': (_LoadOptions, []),
    'nmo_document_load_file': (
        c_int32,
        [c_void_p, c_char_p, POINTER(_LoadOptions), POINTER(c_void_p)],
    ),
    'nmo_document_release': (None, [c_void_p]),
    'nmo_document_save_file': (c_int32, [c_void_p, c_char_p, c_void_p]),
    'nmo_document_get_file_info': (_FileInfo, [c_void_p]),
    'nmo_document_object_count': (c_size_t, [c_void_p]),
    'nmo_document_object_at': (c_uint32, [c_void_p, c_size_t]),
    'nmo_document_object_name': (c_char_p, [c_void_p, c_uint32]),
    'nmo_document_object_class': (c_uint32, [c_void_p, c_uint32]),
    'nmo_document_class_name': (c_char_p, [c_void_p, c_uint32]),
    'nmo_document_class_id': (c_uint32, [c_void_p, c_char_p]),
    'nmo_document_class_is_derived': (c_bool, [c_void_p, c_uint32, c_uint32]),
    'nmo_document_object_json': (
        c_int32,
        [c_void_p, c_uint32, POINTER(c_void_p), POINTER(c_size_t)],
    ),
    'nmo_document_import_json': (c_int32, [c_void_p, c_char_p, c_size_t, POINTER(c_size_t)]),
    'nmo_document_free_json': (None, [c_void_p]),
    'nmo_gltf_export_options_default': (_GltfExportOptions, []),
    'nmo_document_export_gltf': (
        c_int32,
        [c_void_p, c_char_p, POINTER(_GltfExportOptions), POINTER(_GltfExportStats)],
    ),
}

_EDIT_PROTOTYPES: dict[str, tuple[Any, list[Any]]] = {
    'nmo_document_edit_begin': (c_int32, [c_void_p, c_char_p, POINTER(c_void_p)]),
    'nmo_document_edit_commit': (c_int32, [c_void_p]),
    'nmo_document_edit_rollback': (None, [c_void_p]),
    'nmo_object_edit_create': (
        c_int32,
        [c_void_p, POINTER(_ObjectCreateDesc), POINTER(c_uint32)],
    ),
    'nmo_object_edit_set_fields': (
        c_int32,
        [
            c_void_p,
            c_uint32,
            POINTER(_ObjectFieldEdit),
            c_size_t,
            POINTER(_ObjectFieldEditResult),
        ],
    ),
    'nmo_edit_plan_manifest_json_read': (
        c_int32,
        [c_char_p, c_size_t, POINTER(_EditPlanManifest)],
    ),
    'nmo_edit_plan_manifest_dispose': (None, [POINTER(_EditPlanManifest)]),
    'nmo_behavior_execute': (
        c_int32,
        [
            c_void_p,
            c_char_p,
            c_char_p,
            c_void_p,
            _BEHAVIOR_ACTION_FN,
            c_void_p,
            c_void_p,
        ],
    ),
    'nmo_behavior_execution_execute_plan': (c_int32, [c_void_p, c_void_p, c_void_p]),
}

_MESH_VIEW_PROTOTYPES: dict[str, tuple[Any, list[Any]]] = {
    'nmo_document_mesh_view': (c_int32, [c_void_p, c_uint32, POINTER(_MeshView)]),
    'nmo_document_mesh_face_materials': (
        c_int32,
        [c_void_p, c_uint32, POINTER(c_uint32), c_size_t],
    ),
    'nmo_document_mesh_materials': (
        c_int32,
        [c_void_p, c_uint32, POINTER(c_uint32), c_size_t],
    ),
}

_ENTITY_GROUP_PROTOTYPES: dict[str, tuple[Any, list[Any]]] = {
    'nmo_document_entity3d_view': (c_int32, [c_void_p, c_uint32, POINTER(_Entity3dView)]),
    'nmo_document_group_members': (
        c_int32,
        [c_void_p, c_uint32, POINTER(c_uint32), c_size_t, POINTER(c_size_t)],
    ),
}

_SCENE_EXTRACT_PROTOTYPES: dict[str, tuple[Any, list[Any]]] = {
    'nmo_document_extract_scene_geometry': (
        c_int32,
        [c_void_p, c_uint32, POINTER(c_void_p)],
    ),
    'nmo_scene_geometry_destroy': (None, [c_void_p]),
    'nmo_scene_geometry_view': (c_int32, [c_void_p, POINTER(_SceneGeometryView)]),
}

_SCENE_QUERY_PROTOTYPES: dict[str, tuple[Any, list[Any]]] = {
    'nmo_scene_bvh_create': (
        c_int32,
        [c_void_p, c_void_p, c_uint32, POINTER(c_void_p)],
    ),
    'nmo_scene_bvh_destroy': (None, [c_void_p]),
    'nmo_scene_bvh_triangle_count': (c_uint32, [c_void_p]),
    'nmo_scene_bvh_node_count': (c_uint32, [c_void_p]),
    'nmo_scene_bvh_cast_parallel_batch': (
        c_int32,
        [c_void_p, c_void_p, c_uint32, c_float * 3, c_float, c_float, c_void_p, c_void_p],
    ),
    'nmo_scene_bvh_cast_rays': (
        c_int32,
        [c_void_p, c_void_p, c_void_p, c_uint32, c_float, c_float, c_void_p, c_void_p],
    ),
}

_SCENE_RASTER_PROTOTYPES: dict[str, tuple[Any, list[Any]]] = {
    'nmo_scene_raster_ortho': (
        c_int32,
        [
            c_void_p,
            c_void_p,
            c_void_p,
            c_void_p,
            c_void_p,
            c_void_p,
            c_uint32,
            c_void_p,
            c_uint32,
            POINTER(_RasterOrthoCamera),
            c_void_p,
            c_void_p,
        ],
    ),
    'nmo_scene_raster_perspective': (
        c_int32,
        [
            c_void_p,
            c_void_p,
            c_uint32,
            POINTER(_RasterPerspCamera),
            c_void_p,
            c_void_p,
        ],
    ),
}


@dataclass(frozen=True, slots=True)
class _LoadedLibrary:
    cdll: ctypes.CDLL
    has_edit_api: bool
    has_mesh_view_api: bool
    has_entity_group_api: bool
    has_scene_extract_api: bool
    has_scene_query_api: bool
    has_scene_raster_api: bool


_LOADED_LIBS: dict[str, _LoadedLibrary] = {}


def _is_native_disabled() -> bool:
    return os.environ.get('NMO_DISABLE_NATIVE', '').strip().lower() in ('1', 'true', 'yes')


class NativeNmoError(RuntimeError):
    """Raised when an in-process libnmo C API call fails."""

    def __init__(self, status: int, message: str) -> None:
        super().__init__(message)
        self.status = status


def _decode_text(raw: bytes | None) -> str:
    if not raw:
        return ''
    try:
        return raw.decode('utf-8')
    except UnicodeDecodeError:
        return raw.decode('latin-1')


def _library_names() -> list[str]:
    if sys.platform == 'win32':
        return ['nmo.dll', 'libnmo.dll']
    if sys.platform == 'darwin':
        return ['libnmo.dylib', 'libnmo.3.dylib']
    return ['libnmo.so', 'libnmo.so.3']


def discover_data_dir(executable: str | None = None) -> Path | None:
    """Locate libnmo's Virtools metadata catalog directory (`data/`)."""
    return libnmo.data_dir(executable)


def discover_library(executable: str | None = None) -> Path | None:
    """Discover a shared libnmo library matching the configured CLI executable."""
    if _is_native_disabled():
        return None
    env_lib = os.environ.get('NMO_LIBRARY')
    if env_lib:
        p = Path(env_lib)
        return p if p.is_file() else None

    names = _library_names()
    if executable:
        exe_path = Path(executable)
        if exe_path.is_file():
            resolved = exe_path.resolve()
            for base in (resolved.parent, resolved.parent.parent, resolved.parent.parent / 'lib'):
                for name in names:
                    cand = base / name
                    if cand.is_file():
                        return cand
        else:
            # Do not attach an unrelated system library to a synthetic/mock CLI path.
            return None

    found = ctypes.util.find_library('nmo')
    if found and Path(found).is_file():
        return Path(found)
    return None


def _bind_optional_prototypes(
    cdll: ctypes.CDLL,
    prototypes: dict[str, tuple[Any, list[Any]]],
) -> bool:
    for fn_name, (restype, argtypes) in prototypes.items():
        fn = getattr(cdll, fn_name, None)
        if fn is None:
            return False
        fn.restype = restype
        fn.argtypes = argtypes
    return True


def _load_cdll(library_path: Path) -> _LoadedLibrary:
    key = str(library_path.resolve())
    cached = _LOADED_LIBS.get(key)
    if cached is not None:
        return cached
    cdll = ctypes.CDLL(key)
    for fn_name, (restype, argtypes) in _CORE_PROTOTYPES.items():
        fn = getattr(cdll, fn_name)
        fn.restype = restype
        fn.argtypes = argtypes
    version_int = int(cdll.nmo_version_int())
    abi = ((version_int >> 16) & 0xFF, (version_int >> 8) & 0xFF)
    if abi != EXPECTED_ABI_VERSION:
        raise ImportError(
            f'libnmo ABI {abi[0]}.{abi[1]} at {key} does not match expected '
            f'{EXPECTED_ABI_VERSION[0]}.{EXPECTED_ABI_VERSION[1]}'
        )
    loaded = _LoadedLibrary(
        cdll=cdll,
        has_edit_api=_bind_optional_prototypes(cdll, _EDIT_PROTOTYPES),
        has_mesh_view_api=_bind_optional_prototypes(cdll, _MESH_VIEW_PROTOTYPES),
        has_entity_group_api=_bind_optional_prototypes(cdll, _ENTITY_GROUP_PROTOTYPES),
        has_scene_extract_api=_bind_optional_prototypes(cdll, _SCENE_EXTRACT_PROTOTYPES),
        has_scene_query_api=_bind_optional_prototypes(cdll, _SCENE_QUERY_PROTOTYPES),
        has_scene_raster_api=_bind_optional_prototypes(cdll, _SCENE_RASTER_PROTOTYPES),
    )
    _LOADED_LIBS[key] = loaded
    return loaded


def _check_lib_status(lib: ctypes.CDLL, status: int, what: str) -> None:
    if status == 0:
        return
    msg_ptr = lib.nmo_last_error_message() if lib.nmo_last_error_code() == status else None
    detail = _decode_text(msg_ptr) or _decode_text(lib.nmo_error_string(status)) or 'error'
    raise NativeNmoError(status, f'{what}: {detail}')


def _resolve_compute_library(executable: str | None = None) -> _LoadedLibrary | None:
    """Resolve a shared libnmo handle for stateless scene compute kernels."""
    if _is_native_disabled():
        return None
    if executable:
        lib_path = discover_library(executable)
        if lib_path is None:
            return None
        try:
            return _load_cdll(lib_path)
        except (OSError, ImportError):
            return None

    env_lib = os.environ.get('NMO_LIBRARY')
    if env_lib:
        p = Path(env_lib)
        if not p.is_file():
            return None
        try:
            return _load_cdll(p)
        except (OSError, ImportError):
            return None

    # Reuse the active in-process library if Nmo already loaded one (e.g. from `--nmo`).
    for loaded in reversed(tuple(_LOADED_LIBS.values())):
        if loaded.has_scene_query_api or loaded.has_scene_raster_api:
            return loaded

    # every nmo the toolchain would run ($NMO, saved settings, PATH), then the library's own search
    candidates: list[str | None] = [*libnmo.cli_candidates(), None]
    for cand in candidates:
        lib_path = discover_library(cand) if cand else discover_library(None)
        if lib_path is None:
            continue
        try:
            return _load_cdll(lib_path)
        except (OSError, ImportError):
            continue
    return None


class _CachedDocument:
    """In-memory handle + lazy per-class JSON cache for one read-only `.nmo` file."""

    __slots__ = (
        'handle',
        'key',
        'version_info',
        'objects_list',
        'by_id',
        'json_by_id',
        'exported_by_class',
        'group_dicts',
        'mesh_list_cache',
        'mesh_views_basic',
        'mesh_views_full',
    )

    def __init__(self, handle: int, key: tuple[str, int, int]) -> None:
        self.handle = handle
        self.key = key
        self.version_info: dict[str, Any] | None = None
        self.objects_list: list[dict[str, Any]] | None = None
        self.by_id: dict[int, tuple[int, str, str]] | None = None
        self.json_by_id: dict[int, dict[str, Any]] = {}
        self.exported_by_class: dict[tuple[str, bool], list[dict[str, Any]]] = {}
        self.group_dicts: list[dict[str, Any]] | None = None
        self.mesh_list_cache: list[dict[str, Any]] | None = None
        self.mesh_views_basic: dict[int, NativeMeshView] | None = None
        self.mesh_views_full: dict[int, NativeMeshView] | None = None


class NativeNmo:
    """In-process libnmo session with stat-validated read-only Document LRU cache."""

    def __init__(
        self,
        library_path: Path,
        data_dir: Path | None = None,
        *,
        max_open: int = 4,
    ) -> None:
        self.library_path = Path(library_path).resolve()
        self.data_dir = data_dir if data_dir is not None else discover_data_dir()
        loaded = _load_cdll(self.library_path)
        self._lib = loaded.cdll
        self.has_edit_api = loaded.has_edit_api
        self.has_mesh_view_api = loaded.has_mesh_view_api
        self.has_entity_group_api = loaded.has_entity_group_api
        self.has_scene_extract_api = loaded.has_scene_extract_api
        self.has_scene_query_api = loaded.has_scene_query_api
        self.has_scene_raster_api = loaded.has_scene_raster_api
        self._max_open = max(1, int(max_open))
        self._cache: OrderedDict[tuple[str, int, int], _CachedDocument] = OrderedDict()

        desc = _ContextDesc()
        if self.data_dir is not None:
            desc.data_dir = os.fsencode(str(self.data_dir))
        ctx = self._lib.nmo_context_create(ctypes.byref(desc))
        if not ctx:
            raise NativeNmoError(1, f'Cannot create libnmo context using {self.library_path}')
        self._ctx: int | None = int(ctx)
        self._finalizer = weakref.finalize(self, self._cleanup_handles, self._lib, self._ctx, self._cache)
        atexit.register(self._finalizer)

    @staticmethod
    def _cleanup_handles(
        lib: ctypes.CDLL,
        ctx: int | None,
        cache: OrderedDict[tuple[str, int, int], _CachedDocument],
    ) -> None:
        while cache:
            _, entry = cache.popitem(last=False)
            if entry.handle:
                lib.nmo_document_release(entry.handle)
                entry.handle = 0
        if ctx:
            lib.nmo_context_release(ctx)

    def close(self) -> None:
        """Release all cached documents and the underlying libnmo context."""
        atexit.unregister(self._finalizer)
        self._finalizer()
        self._ctx = None

    def _live_ctx(self) -> int:
        if not self._ctx:
            raise NativeNmoError(1, 'NativeNmo context is closed')
        return self._ctx

    def _check(self, status: int, what: str) -> None:
        _check_lib_status(self._lib, status, what)

    def invalidate(self, path: Path | str | None = None) -> None:
        """Evict cached document(s) for `path` (or all cached documents if None)."""
        if path is None:
            while self._cache:
                _, entry = self._cache.popitem(last=False)
                if entry.handle:
                    self._lib.nmo_document_release(entry.handle)
                    entry.handle = 0
            return
        resolved = str(Path(path).resolve())
        stale_keys = [k for k in self._cache if k[0] == resolved]
        for key in stale_keys:
            entry = self._cache.pop(key)
            if entry.handle:
                self._lib.nmo_document_release(entry.handle)
                entry.handle = 0

    def _load_document(self, resolved: Path) -> int:
        opts = self._lib.nmo_load_options_default()
        opts.profile = 0  # full
        doc_handle = c_void_p()
        self._check(
            self._lib.nmo_document_load_file(
                self._live_ctx(),
                os.fsencode(str(resolved)),
                ctypes.byref(opts),
                ctypes.byref(doc_handle),
            ),
            f'Cannot load {resolved}',
        )
        return int(doc_handle.value)

    def _read_object_json_raw(self, doc_handle: int, object_id: int, what: str) -> dict[str, Any]:
        text = c_void_p()
        size = c_size_t()
        self._check(
            self._lib.nmo_document_object_json(
                doc_handle, object_id, ctypes.byref(text), ctypes.byref(size)
            ),
            what,
        )
        try:
            return json.loads(ctypes.string_at(text.value, size.value).decode('utf-8'))
        finally:
            self._lib.nmo_document_free_json(text)

    def _open_cached(self, path: Path | str) -> _CachedDocument:
        resolved = Path(path).resolve()
        st = resolved.stat()
        key = (str(resolved), st.st_mtime_ns, st.st_size)
        entry = self._cache.get(key)
        if entry is not None:
            self._cache.move_to_end(key)
            return entry

        # Drop any older version of the same path before loading the fresh bytes.
        self.invalidate(resolved)
        while len(self._cache) >= self._max_open:
            _, evicted = self._cache.popitem(last=False)
            if evicted.handle:
                self._lib.nmo_document_release(evicted.handle)
                evicted.handle = 0

        entry = _CachedDocument(self._load_document(resolved), key)
        self._cache[key] = entry
        return entry

    def _ensure_index(self, entry: _CachedDocument) -> None:
        if entry.objects_list is not None and entry.by_id is not None:
            return
        lib = self._lib
        doc = entry.handle
        count = int(lib.nmo_document_object_count(doc))
        class_names: dict[int, str] = {}
        objs: list[dict[str, Any]] = []
        by_id: dict[int, tuple[int, str, str]] = {}
        for idx in range(count):
            oid = int(lib.nmo_document_object_at(doc, idx))
            cid = int(lib.nmo_document_object_class(doc, oid))
            cname = class_names.get(cid)
            if cname is None:
                cname = _decode_text(lib.nmo_document_class_name(doc, cid))
                class_names[cid] = cname
            raw_name = lib.nmo_document_object_name(doc, oid)
            name = _decode_text(raw_name)
            row: dict[str, Any] = {'id': oid, 'class_id': cid, 'class_name': cname}
            if name:
                row['name'] = name
            objs.append(row)
            by_id[oid] = (cid, cname, name)
        entry.objects_list = objs
        entry.by_id = by_id

    def _object_json(self, entry: _CachedDocument, object_id: int) -> dict[str, Any]:
        cached = entry.json_by_id.get(object_id)
        if cached is not None:
            return cached
        parsed = self._read_object_json_raw(entry.handle, object_id, f'Cannot export object {object_id}')
        entry.json_by_id[object_id] = parsed
        return parsed

    def _matching_objects(
        self, entry: _CachedDocument, class_name: str, *, derived: bool = True
    ) -> list[dict[str, Any]]:
        self._ensure_index(entry)
        assert entry.objects_list is not None
        base = int(self._lib.nmo_document_class_id(entry.handle, class_name.encode('ascii')))
        if not base:
            raise NativeNmoError(1, f'Unknown class {class_name!r}')
        matched_cids: dict[int, bool] = {}
        out: list[dict[str, Any]] = []
        for obj in entry.objects_list:
            cid = obj['class_id']
            ok = matched_cids.get(cid)
            if ok is None:
                ok = cid == base or (
                    derived
                    and bool(self._lib.nmo_document_class_is_derived(entry.handle, cid, base))
                )
                matched_cids[cid] = ok
            if ok:
                out.append(obj)
        return out

    def version_info(self, path: Path | str) -> dict[str, Any]:
        entry = self._open_cached(path)
        if entry.version_info is None:
            raw = self._lib.nmo_document_get_file_info(entry.handle)
            entry.version_info = {
                'file_version': int(raw.file_version),
                'file_version2': int(raw.file_version2),
                'ck_version': int(raw.ck_version),
                'product_version': int(raw.product_version),
                'product_build': int(raw.product_build),
                'object_count': int(raw.object_count),
                'manager_count': int(raw.manager_count),
            }
        return dict(entry.version_info)

    def object_list(self, path: Path | str) -> list[dict[str, Any]]:
        entry = self._open_cached(path)
        self._ensure_index(entry)
        assert entry.objects_list is not None
        return [dict(item) for item in entry.objects_list]

    def export_object(self, path: Path | str, object_id: int) -> dict[str, Any]:
        entry = self._open_cached(path)
        if not self._lib.nmo_document_object_class(entry.handle, int(object_id)):
            raise NativeNmoError(1, f'Object {object_id} not found in {path}')
        return self._object_json(entry, int(object_id))

    def export_class(
        self, path: Path | str, class_name: str, *, derived: bool = True
    ) -> list[dict[str, Any]]:
        entry = self._open_cached(path)
        cache_key = (class_name, derived)
        cached = entry.exported_by_class.get(cache_key)
        if cached is not None:
            return list(cached)
        out = [
            self._object_json(entry, obj['id'])
            for obj in self._matching_objects(entry, class_name, derived=derived)
        ]
        entry.exported_by_class[cache_key] = out
        return list(out)

    def _group_records(self, entry: _CachedDocument) -> list[dict[str, Any]]:
        if entry.group_dicts is not None:
            return entry.group_dicts
        self._ensure_index(entry)
        assert entry.by_id is not None
        records: list[dict[str, Any]] = []
        if self.has_entity_group_api:
            try:
                grp_objs = self._matching_objects(entry, 'CKGroup', derived=True)
            except NativeNmoError:
                grp_objs = []
            for grp in grp_objs:
                gid = int(grp['id'])
                total = c_size_t(0)
                self._check(
                    self._lib.nmo_document_group_members(
                        entry.handle, gid, None, 0, ctypes.byref(total)
                    ),
                    f'Cannot read group {gid} member count',
                )
                n_mem = int(total.value)
                member_ids: list[int] = []
                if n_mem > 0:
                    buf = (c_uint32 * n_mem)()
                    self._check(
                        self._lib.nmo_document_group_members(
                            entry.handle, gid, buf, n_mem, ctypes.byref(total)
                        ),
                        f'Cannot read group {gid} members',
                    )
                    member_ids = [int(mid) for mid in buf]
                members: list[dict[str, Any]] = []
                for mid in member_ids:
                    info = entry.by_id.get(mid)
                    if info is not None:
                        _, mcls, mname = info
                        members.append({'id': mid, 'class': mcls or '-', 'name': mname})
                    else:
                        members.append({'id': mid, 'class': '-', 'name': ''})
                records.append(
                    {
                        'id': gid,
                        'name': str(grp.get('name') or ''),
                        'member_count': len(members),
                        'members': members,
                    }
                )
            entry.group_dicts = records
            return records

        groups = self.export_class(entry.key[0], 'CKGroup', derived=True)
        for grp in groups:
            member_ids = []
            for field in grp.get('fields', []):
                if field.get('name') == 'object_ids':
                    member_ids = [int(mid) for mid in (field.get('items') or ())]
                    break
            members = []
            for mid in member_ids:
                info = entry.by_id.get(mid)
                if info is not None:
                    _, mcls, mname = info
                    members.append({'id': mid, 'class': mcls or '-', 'name': mname})
                else:
                    members.append({'id': mid, 'class': '-', 'name': ''})
            records.append(
                {
                    'id': int(grp['id']),
                    'name': str(grp.get('name') or ''),
                    'member_count': len(members),
                    'members': members,
                }
            )
        entry.group_dicts = records
        return records

    def group_list(self, path: Path | str) -> list[dict[str, Any]]:
        entry = self._open_cached(path)
        return [
            {'id': g['id'], 'name': g['name'], 'member_count': g['member_count']}
            for g in self._group_records(entry)
        ]

    def group_show(self, path: Path | str, group_id: int) -> dict[str, Any]:
        entry = self._open_cached(path)
        gid = int(group_id)
        for g in self._group_records(entry):
            if g['id'] == gid:
                return {
                    'id': g['id'],
                    'name': g['name'],
                    'member_count': g['member_count'],
                    'members': [dict(m) for m in g['members']],
                }
        raise NativeNmoError(1, f'Group id {group_id} not found in {path}')

    def groups(self, path: Path | str) -> dict[str, list[dict[str, Any]]]:
        entry = self._open_cached(path)
        return {g['name']: [dict(m) for m in g['members']] for g in self._group_records(entry)}

    def _mesh_ids(self, entry: _CachedDocument) -> list[tuple[int, str]]:
        try:
            objs = self._matching_objects(entry, 'CKMesh', derived=True)
        except NativeNmoError:
            return []
        return [(int(obj['id']), str(obj.get('name') or '')) for obj in objs]

    def _read_mesh_view(
        self,
        entry: _CachedDocument,
        mesh_id: int,
        name: str,
        *,
        include_materials: bool,
    ) -> NativeMeshView:
        raw = _MeshView()
        self._check(
            self._lib.nmo_document_mesh_view(entry.handle, mesh_id, ctypes.byref(raw)),
            f'Cannot read binary mesh view {mesh_id}',
        )
        vcount = int(raw.vertex_count)
        fcount = int(raw.face_count)
        mcount = int(raw.material_group_count)
        vertices_bytes = (
            ctypes.string_at(raw.vertices, vcount * 32) if vcount > 0 and raw.vertices else b''
        )
        indices_bytes = (
            ctypes.string_at(raw.face_indices, fcount * 6)
            if fcount > 0 and raw.face_indices
            else b''
        )
        face_materials: tuple[int, ...] | None = None
        material_ids: tuple[int, ...] | None = None
        if include_materials:
            if fcount > 0:
                fm_buf = (c_uint32 * fcount)()
                self._check(
                    self._lib.nmo_document_mesh_face_materials(entry.handle, mesh_id, fm_buf, fcount),
                    f'Cannot read face materials for mesh {mesh_id}',
                )
                face_materials = tuple(fm_buf)
            else:
                face_materials = ()
            if mcount > 0:
                mat_buf = (c_uint32 * mcount)()
                self._check(
                    self._lib.nmo_document_mesh_materials(entry.handle, mesh_id, mat_buf, mcount),
                    f'Cannot read material groups for mesh {mesh_id}',
                )
                material_ids = tuple(mat_buf)
            else:
                material_ids = ()
        zero_normals_stored = False
        if (
            vcount > 0
            and vertices_bytes
            and all(
                nx == 0.0 and ny == 0.0 and nz == 0.0
                for _, _, _, nx, ny, nz, _, _ in struct.iter_unpack('<8f', vertices_bytes)
            )
        ):
            obj_doc = self._object_json(entry, mesh_id)
            for fld in obj_doc.get('fields', ()):
                if fld.get('name') == 'zero_normals_stored':
                    zero_normals_stored = parse_bool_field(fld.get('value'))
                    break
        return NativeMeshView(
            id=mesh_id,
            name=name,
            flags=int(raw.flags),
            vertex_count=vcount,
            face_count=fcount,
            material_group_count=mcount,
            vertices_bytes=vertices_bytes,
            indices_bytes=indices_bytes,
            face_materials=face_materials,
            material_ids=material_ids,
            zero_normals_stored=zero_normals_stored,
        )

    def mesh_view(
        self,
        path: Path | str,
        mesh_id: int,
        *,
        include_materials: bool = False,
    ) -> NativeMeshView:
        """Read one CKMesh's binary geometry (and optionally material tables) in-process."""
        if not self.has_mesh_view_api:
            raise NativeNmoError(1, 'libnmo binary mesh view API unavailable')
        entry = self._open_cached(path)
        mid = int(mesh_id)
        if entry.mesh_views_full is not None and mid in entry.mesh_views_full:
            return entry.mesh_views_full[mid]
        if not include_materials and entry.mesh_views_basic is not None and mid in entry.mesh_views_basic:
            return entry.mesh_views_basic[mid]
        self._ensure_index(entry)
        assert entry.by_id is not None
        info = entry.by_id.get(mid)
        name = info[2] if info is not None else ''
        return self._read_mesh_view(entry, mid, name, include_materials=include_materials)

    def mesh_views(
        self,
        path: Path | str,
        *,
        include_materials: bool = False,
    ) -> dict[int, NativeMeshView]:
        """Read all CKMesh objects in `path` directly from libnmo memory."""
        if not self.has_mesh_view_api:
            raise NativeNmoError(1, 'libnmo binary mesh view API unavailable')
        entry = self._open_cached(path)
        if entry.mesh_views_full is not None:
            return dict(entry.mesh_views_full)
        if not include_materials and entry.mesh_views_basic is not None:
            return dict(entry.mesh_views_basic)
        views: dict[int, NativeMeshView] = {}
        for mid, name in self._mesh_ids(entry):
            views[mid] = self._read_mesh_view(
                entry, mid, name, include_materials=include_materials
            )
        if include_materials:
            entry.mesh_views_full = views
            entry.mesh_views_basic = views
        else:
            entry.mesh_views_basic = views
        return dict(views)

    def mesh_list(self, path: Path | str) -> list[dict[str, Any]]:
        entry = self._open_cached(path)
        if entry.mesh_list_cache is not None:
            return [dict(m) for m in entry.mesh_list_cache]
        if self.has_mesh_view_api:
            out: list[dict[str, Any]] = []
            raw = _MeshView()
            for mid, name in self._mesh_ids(entry):
                if self._lib.nmo_document_mesh_view(entry.handle, mid, ctypes.byref(raw)) == 0:
                    out.append(
                        {
                            'id': mid,
                            'name': name,
                            'vertices': int(raw.vertex_count),
                            'faces': int(raw.face_count),
                            'materials': int(raw.material_group_count),
                        }
                    )
                else:
                    out.append(
                        {'id': mid, 'name': name, 'vertices': 0, 'faces': 0, 'materials': 0}
                    )
            entry.mesh_list_cache = out
            return [dict(m) for m in out]
        meshes = self.export_class(path, 'CKMesh', derived=True)
        out = []
        for mesh in meshes:
            fmap = {f['name']: f.get('value') for f in mesh.get('fields', [])}
            out.append(
                {
                    'id': int(mesh['id']),
                    'name': str(mesh.get('name') or ''),
                    'vertices': int(fmap.get('vertex_count') or 0),
                    'faces': int(fmap.get('face_count') or 0),
                    'materials': int(fmap.get('material_group_count') or 0),
                }
            )
        entry.mesh_list_cache = out
        return [dict(m) for m in out]

    def extract_scene_geometry(
        self,
        path: Path | str,
        *,
        include_hidden: bool = False,
        derive_normals: bool = True,
        all_3d_entities: bool = False,
    ) -> NativeSceneGeometry:
        """Extract flat world-space scene triangle arrays directly in C without JSON."""
        if not self.has_scene_extract_api:
            raise NativeNmoError(1, 'libnmo scene geometry extraction API unavailable')
        import numpy as np

        entry = self._open_cached(path)
        self._ensure_index(entry)
        assert entry.by_id is not None

        flags = 0
        if include_hidden:
            flags |= SCENE_EXTRACT_INCLUDE_HIDDEN
        if derive_normals:
            flags |= SCENE_EXTRACT_DERIVE_NORMALS
        if all_3d_entities:
            flags |= SCENE_EXTRACT_ALL_3D_ENTITIES

        geom_ptr = c_void_p()
        self._check(
            self._lib.nmo_document_extract_scene_geometry(
                entry.handle, flags, ctypes.byref(geom_ptr)
            ),
            f'Cannot extract scene geometry from {path}',
        )
        try:
            view = _SceneGeometryView()
            self._check(
                self._lib.nmo_scene_geometry_view(geom_ptr.value, ctypes.byref(view)),
                f'Cannot view scene geometry for {path}',
            )

            groups_by_id: dict[int, list[str]] = {}
            for grp in self._group_records(entry):
                gname = grp['name']
                for mem in grp['members']:
                    groups_by_id.setdefault(int(mem['id']), []).append(gname)

            mat_names_by_id = {
                oid: name
                for oid, (_cid, cname, name) in entry.by_id.items()
                if cname == 'CKMaterial'
            }

            ent_count = int(view.entity_count)
            tri_count = int(view.triangle_count)

            entities: list[NativeSceneEntity] = []
            for i in range(ent_count):
                span = view.entities[i]
                eid = int(span.entity_id)
                info = entry.by_id.get(eid)
                ename = info[2] if info is not None else ''
                vis_flags = int(span.visibility_flags)
                entities.append(
                    NativeSceneEntity(
                        entity_id=eid,
                        name=ename,
                        mesh_id=int(span.mesh_id),
                        first_triangle=int(span.first_triangle),
                        triangle_count=int(span.triangle_count),
                        visible=bool(vis_flags & NMO_CKOBJECT_VISIBLE),
                        visibility_flags=vis_flags,
                        world_matrix=tuple(float(span.world_matrix[k]) for k in range(16)),
                        bbox_min=(
                            float(span.bbox_min[0]),
                            float(span.bbox_min[1]),
                            float(span.bbox_min[2]),
                        ),
                        bbox_max=(
                            float(span.bbox_max[0]),
                            float(span.bbox_max[1]),
                            float(span.bbox_max[2]),
                        ),
                        groups=tuple(groups_by_id.get(eid, ())),
                    )
                )

            if tri_count > 0:
                positions = np.empty((tri_count, 3, 3), dtype=np.float32)
                normals = np.empty((tri_count, 3, 3), dtype=np.float32)
                uvs = np.empty((tri_count, 3, 2), dtype=np.float32)
                tri_ent = np.empty(tri_count, dtype=np.uint32)
                tri_mat = np.empty(tri_count, dtype=np.uint32)
                tri_slot = np.empty(tri_count, dtype=np.uint32)
                ctypes.memmove(positions.ctypes.data, view.positions_xyz, positions.nbytes)
                ctypes.memmove(normals.ctypes.data, view.normals_xyz, normals.nbytes)
                ctypes.memmove(uvs.ctypes.data, view.uvs_uv, uvs.nbytes)
                ctypes.memmove(tri_ent.ctypes.data, view.tri_entity_index, tri_ent.nbytes)
                ctypes.memmove(tri_mat.ctypes.data, view.tri_material_id, tri_mat.nbytes)
                ctypes.memmove(tri_slot.ctypes.data, view.tri_material_slot, tri_slot.nbytes)
            else:
                positions = np.empty((0, 3, 3), dtype=np.float32)
                normals = np.empty((0, 3, 3), dtype=np.float32)
                uvs = np.empty((0, 3, 2), dtype=np.float32)
                tri_ent = np.empty(0, dtype=np.uint32)
                tri_mat = np.empty(0, dtype=np.uint32)
                tri_slot = np.empty(0, dtype=np.uint32)

            return NativeSceneGeometry(
                entities=tuple(entities),
                positions_xyz=positions,
                normals_xyz=normals,
                uvs_uv=uvs,
                tri_entity_index=tri_ent,
                tri_material_id=tri_mat,
                tri_material_slot=tri_slot,
                material_names_by_id=mat_names_by_id,
            )
        finally:
            self._lib.nmo_scene_geometry_destroy(geom_ptr.value)

    def export_gltf(
        self,
        path: Path | str,
        output_glb: Path | str,
        *,
        embed_textures: bool = True,
        color_key: bool = True,
    ) -> dict[str, int]:
        """Export a loaded `.nmo` document directly to binary glTF 2.0 (`.glb`)."""
        entry = self._open_cached(path)
        opts = self._lib.nmo_gltf_export_options_default()
        opts.embed_textures = bool(embed_textures)
        opts.apply_color_key = bool(color_key)
        stats = _GltfExportStats()
        self._check(
            self._lib.nmo_document_export_gltf(
                entry.handle,
                os.fsencode(str(Path(output_glb))),
                ctypes.byref(opts),
                ctypes.byref(stats),
            ),
            f'Cannot export glTF to {output_glb}',
        )
        return {name: int(getattr(stats, name)) for name in _GLTF_STATS_FIELDS}

    def create_object_with_fields(
        self,
        nmo_in: Path | str,
        nmo_out: Path | str,
        class_name: str,
        name: str,
        fields: list[tuple[str, str]],
        *,
        mesh_targets: set[str] | None = None,
    ) -> tuple[int, dict[str, int], dict[str, int]]:
        """Create one object, set scalar fields, save `nmo_out`, and return ID/mesh maps.

        Returns `(created_id, objects_by_name, meshes_by_object)` for `CK3dObject`s
        without spawning subprocesses or re-reading the saved file.
        """
        if not self.has_edit_api:
            raise NativeNmoError(1, 'libnmo edit API symbols unavailable')

        doc = self._load_document(Path(nmo_in).resolve())
        try:
            cid = int(self._lib.nmo_document_class_id(doc, class_name.encode('ascii')))
            if not cid:
                raise NativeNmoError(1, f'Unknown class {class_name!r}')
            edit_ptr = c_void_p()
            self._check(
                self._lib.nmo_document_edit_begin(doc, b'create-object', ctypes.byref(edit_ptr)),
                'Cannot begin document edit',
            )
            edit = int(edit_ptr.value)
            committed = False
            try:
                desc = _ObjectCreateDesc(
                    class_id=cid,
                    name=name.encode('utf-8'),
                    type_guid=_Guid(0, 0),
                )
                created_id = c_uint32(0)
                self._check(
                    self._lib.nmo_object_edit_create(
                        edit, ctypes.byref(desc), ctypes.byref(created_id)
                    ),
                    f'Cannot create {class_name} {name!r}',
                )
                if fields:
                    encoded = [
                        (fname.encode('utf-8'), str(fval).encode('utf-8'))
                        for fname, fval in fields
                    ]
                    arr = (_ObjectFieldEdit * len(encoded))(
                        *(_ObjectFieldEdit(k, v) for k, v in encoded)
                    )
                    res = _ObjectFieldEditResult()
                    self._check(
                        self._lib.nmo_object_edit_set_fields(
                            edit, created_id.value, arr, len(encoded), ctypes.byref(res)
                        ),
                        f'Cannot set fields on {name!r}',
                    )
                    if res.failed:
                        raise NativeNmoError(1, f'Failed setting {res.failed} field(s) on {name!r}')
                self._check(self._lib.nmo_document_edit_commit(edit), 'Cannot commit object edit')
                committed = True
            finally:
                if not committed:
                    self._lib.nmo_document_edit_rollback(edit)

            # Inspect CK3dObject IDs and requested current_mesh IDs in memory before saving.
            ck3d_cid = int(self._lib.nmo_document_class_id(doc, b'CK3dObject'))
            by_name: dict[str, int] = {}
            meshes_by_object: dict[str, int] = {}
            count = int(self._lib.nmo_document_object_count(doc))
            for idx in range(count):
                oid = int(self._lib.nmo_document_object_at(doc, idx))
                if int(self._lib.nmo_document_object_class(doc, oid)) == ck3d_cid:
                    oname = _decode_text(self._lib.nmo_document_object_name(doc, oid))
                    if oname:
                        by_name[oname] = oid
                        if mesh_targets and oname in mesh_targets:
                            obj_json = self._read_object_json_raw(doc, oid, f'Cannot export {oname}')
                            for field in obj_json.get('fields', []):
                                if field.get('name') == 'current_mesh' and field.get('value'):
                                    meshes_by_object[oname] = int(field['value'])
                                    break

            out_resolved = Path(nmo_out).resolve()
            self._check(
                self._lib.nmo_document_save_file(doc, os.fsencode(str(out_resolved)), None),
                f'Cannot save {out_resolved}',
            )
            self.invalidate(out_resolved)
            return int(created_id.value), by_name, meshes_by_object
        finally:
            self._lib.nmo_document_release(doc)

    def apply_edit_plan(
        self,
        input_path: Path | str,
        output_path: Path | str,
        plan_payload: dict[str, Any],
    ) -> None:
        """Apply a v2 behavior edit plan JSON payload in-process via `nmo_behavior_execute`."""
        if not self.has_edit_api:
            raise NativeNmoError(1, 'libnmo edit API symbols unavailable')

        raw = json.dumps(plan_payload).encode('utf-8')
        manifest = _EditPlanManifest()
        self._check(
            self._lib.nmo_edit_plan_manifest_json_read(raw, len(raw), ctypes.byref(manifest)),
            'Cannot parse edit plan JSON',
        )
        try:
            plan_ptr = manifest.plan

            @_BEHAVIOR_ACTION_FN
            def _run_plan(execution: int, _user_data: int) -> int:
                return int(self._lib.nmo_behavior_execution_execute_plan(execution, plan_ptr, None))

            in_resolved = Path(input_path).resolve()
            out_resolved = Path(output_path).resolve()
            self._check(
                self._lib.nmo_behavior_execute(
                    self._live_ctx(),
                    os.fsencode(str(in_resolved)),
                    os.fsencode(str(out_resolved)),
                    None,
                    _run_plan,
                    None,
                    None,
                ),
                f'Cannot execute behavior edit plan onto {out_resolved}',
            )
            self.invalidate(out_resolved)
        finally:
            self._lib.nmo_edit_plan_manifest_dispose(ctypes.byref(manifest))


def has_native_scene_query(executable: str | None = None) -> bool:
    """Return True when the active shared libnmo exposes `nmo_scene_bvh_*`."""
    loaded = _resolve_compute_library(executable)
    return bool(loaded is not None and loaded.has_scene_query_api)


def has_native_scene_raster(executable: str | None = None) -> bool:
    """Return True when the active shared libnmo exposes `nmo_scene_raster_*`."""
    loaded = _resolve_compute_library(executable)
    return bool(loaded is not None and loaded.has_scene_raster_api)


class NativeSceneBvh:
    """Owned handle to a libnmo binned-SAH flat BVH for fast batch raycasting."""

    def __init__(self, lib: ctypes.CDLL, handle: int) -> None:
        self._lib = lib
        self._handle: int | None = int(handle)
        self._finalizer = weakref.finalize(self, lib.nmo_scene_bvh_destroy, self._handle)

    @classmethod
    def create(
        cls,
        triangles_xyz: Any,
        object_ids: Any = None,
        *,
        executable: str | None = None,
    ) -> NativeSceneBvh | None:
        """Build a native BVH over `(N, 3, 3)` or `(N, 9)` float32 triangles, or return None."""
        loaded = _resolve_compute_library(executable)
        if loaded is None or not loaded.has_scene_query_api:
            return None
        import numpy as np

        tris = np.ascontiguousarray(triangles_xyz, dtype=np.float32)
        if tris.size == 0:
            tri_count = 0
            tris_ptr = None
            ids_arr = None
            ids_ptr = None
        else:
            if tris.ndim == 3 and tris.shape[1:] == (3, 3):
                tri_count = int(tris.shape[0])
            elif tris.ndim == 2 and tris.shape[1] == 9:
                tri_count = int(tris.shape[0])
            else:
                raise ValueError(f'Expected triangles shaped (N, 3, 3) or (N, 9), got {tris.shape}')
            tris_ptr = c_void_p(tris.ctypes.data)
            if object_ids is not None:
                ids_arr = np.ascontiguousarray(object_ids, dtype=np.uint32).reshape(-1)
                if int(ids_arr.shape[0]) != tri_count:
                    raise ValueError(
                        f'object_ids length {ids_arr.shape[0]} != triangle count {tri_count}'
                    )
                ids_ptr = c_void_p(ids_arr.ctypes.data)
            else:
                ids_arr = None
                ids_ptr = None

        handle = c_void_p()
        _check_lib_status(
            loaded.cdll,
            int(loaded.cdll.nmo_scene_bvh_create(tris_ptr, ids_ptr, tri_count, ctypes.byref(handle))),
            'Cannot create native scene BVH',
        )
        # Keep local buffers alive until C call finishes (reference held above).
        _ = (tris, ids_arr)
        return cls(loaded.cdll, int(handle.value))

    def close(self) -> None:
        """Release the underlying native BVH immediately."""
        self._finalizer()
        self._handle = None

    def __enter__(self) -> NativeSceneBvh:
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

    def _live_handle(self) -> int:
        if not self._handle:
            raise NativeNmoError(1, 'NativeSceneBvh handle is closed')
        return self._handle

    @property
    def triangle_count(self) -> int:
        if not self._handle:
            return 0
        return int(self._lib.nmo_scene_bvh_triangle_count(self._handle))

    @property
    def node_count(self) -> int:
        if not self._handle:
            return 0
        return int(self._lib.nmo_scene_bvh_node_count(self._handle))

    def cast_parallel_batch(
        self,
        origins_xyz: Any,
        direction: Sequence[float] | Any,
        t_min: float,
        t_max: float,
    ) -> tuple[Any, Any]:
        """Cast `M` parallel rays sharing `direction`; return `(hit_t_f32, hit_obj_i32)`."""
        import numpy as np

        origins = np.ascontiguousarray(origins_xyz, dtype=np.float32)
        if origins.size == 0:
            return np.empty(0, dtype=np.float32), np.empty(0, dtype=np.int32)
        origins = origins.reshape(-1, 3)
        ray_count = int(origins.shape[0])
        out_t = np.empty(ray_count, dtype=np.float32)
        out_id = np.empty(ray_count, dtype=np.int32)
        if t_max <= t_min:
            out_t.fill(float(t_max))
            out_id.fill(-1)
            return out_t, out_id

        dir_arr = (c_float * 3)(float(direction[0]), float(direction[1]), float(direction[2]))
        _check_lib_status(
            self._lib,
            int(
                self._lib.nmo_scene_bvh_cast_parallel_batch(
                    self._live_handle(),
                    c_void_p(origins.ctypes.data),
                    ray_count,
                    dir_arr,
                    float(t_min),
                    float(t_max),
                    c_void_p(out_t.ctypes.data),
                    c_void_p(out_id.ctypes.data),
                )
            ),
            'Native BVH parallel raycast failed',
        )
        return out_t, out_id

    def cast_rays(
        self,
        origins_xyz: Any,
        dirs_xyz: Any,
        t_min: float,
        t_max: float,
    ) -> tuple[Any, Any]:
        """Cast `M` general rays with per-ray origins and unit directions."""
        import numpy as np

        origins = np.ascontiguousarray(origins_xyz, dtype=np.float32)
        dirs = np.ascontiguousarray(dirs_xyz, dtype=np.float32)
        if origins.size == 0:
            return np.empty(0, dtype=np.float32), np.empty(0, dtype=np.int32)
        origins = origins.reshape(-1, 3)
        dirs = dirs.reshape(-1, 3)
        ray_count = int(origins.shape[0])
        if int(dirs.shape[0]) != ray_count:
            raise ValueError(f'dirs count {dirs.shape[0]} != origins count {ray_count}')
        out_t = np.empty(ray_count, dtype=np.float32)
        out_id = np.empty(ray_count, dtype=np.int32)
        if t_max <= t_min:
            out_t.fill(float(t_max))
            out_id.fill(-1)
            return out_t, out_id

        _check_lib_status(
            self._lib,
            int(
                self._lib.nmo_scene_bvh_cast_rays(
                    self._live_handle(),
                    c_void_p(origins.ctypes.data),
                    c_void_p(dirs.ctypes.data),
                    ray_count,
                    float(t_min),
                    float(t_max),
                    c_void_p(out_t.ctypes.data),
                    c_void_p(out_id.ctypes.data),
                )
            ),
            'Native BVH raycast failed',
        )
        return out_t, out_id


def native_raster_ortho(
    triangles_xyz: Any,
    tri_rgb: Any,
    *,
    rot: Any,
    bounds: Sequence[float],
    left: float,
    top: float,
    scale: float,
    light: Sequence[float],
    background: Sequence[int],
    width: int,
    height: int,
    normals_xyz: Any = None,
    uvs_uv: Any = None,
    tri_flags: Any = None,
    tri_tex_ids: Any = None,
    textures: Sequence[Any] = (),
    ambient: float = 0.0,
    diffuse: float = 0.0,
    specular_ambient: float = 0.0,
    specular_diffuse: float = 0.0,
    specular_strength: float = 0.0,
    specular_power: float = 0.0,
    clear_buffers: bool = True,
    out_rgb: Any = None,
    out_depth: Any = None,
    executable: str | None = None,
) -> tuple[Any, Any] | None:
    """Rasterize orthographic triangles in C via `nmo_scene_raster_ortho`, or return None."""
    loaded = _resolve_compute_library(executable)
    if loaded is None or not loaded.has_scene_raster_api:
        return None
    import numpy as np

    w, h = int(width), int(height)
    if out_rgb is None:
        rgb_buf = np.empty((h, w, 3), dtype=np.uint8)
    else:
        rgb_buf = np.ascontiguousarray(out_rgb, dtype=np.uint8)
    if out_depth is None:
        depth_buf = np.empty((h, w), dtype=np.float32)
    else:
        depth_buf = np.ascontiguousarray(out_depth, dtype=np.float32)

    tris = np.ascontiguousarray(triangles_xyz, dtype=np.float32)
    tri_count = 0 if tris.size == 0 else int(tris.shape[0])
    rgb_in = np.ascontiguousarray(tri_rgb, dtype=np.uint8) if tri_count > 0 else None
    normals_in = (
        np.ascontiguousarray(normals_xyz, dtype=np.float32)
        if (tri_count > 0 and normals_xyz is not None)
        else None
    )
    uvs_in = (
        np.ascontiguousarray(uvs_uv, dtype=np.float32)
        if (tri_count > 0 and uvs_uv is not None)
        else None
    )
    flags_in = (
        np.ascontiguousarray(tri_flags, dtype=np.uint8)
        if (tri_count > 0 and tri_flags is not None)
        else None
    )
    tex_ids_in = (
        np.ascontiguousarray(tri_tex_ids, dtype=np.int32)
        if (tri_count > 0 and tri_tex_ids is not None)
        else None
    )

    tex_keepalive: list[Any] = []
    if textures:
        tex_arr = (_RasterTexture * len(textures))()
        for i, tex in enumerate(textures):
            arr = np.ascontiguousarray(tex, dtype=np.uint8)
            tex_keepalive.append(arr)
            tex_arr[i] = _RasterTexture(
                rgb=c_void_p(arr.ctypes.data),
                width=int(arr.shape[1]),
                height=int(arr.shape[0]),
            )
        tex_ptr = ctypes.cast(tex_arr, c_void_p)
        tex_count = len(textures)
    else:
        tex_arr = None
        tex_ptr = None
        tex_count = 0

    rot_flat = np.asarray(rot, dtype=np.float32).reshape(9)
    cam = _RasterOrthoCamera(
        rot=(c_float * 9)(*[float(v) for v in rot_flat]),
        bounds=(c_float * 6)(*[float(v) for v in bounds[:6]]),
        left=float(left),
        top=float(top),
        scale=float(scale),
        light=(c_float * 3)(float(light[0]), float(light[1]), float(light[2])),
        ambient=float(ambient),
        diffuse=float(diffuse),
        specular_ambient=float(specular_ambient),
        specular_diffuse=float(specular_diffuse),
        specular_strength=float(specular_strength),
        specular_power=float(specular_power),
        background=(c_uint8 * 3)(int(background[0]), int(background[1]), int(background[2])),
        clear_buffers=1 if clear_buffers else 0,
        width=w,
        height=h,
    )

    _check_lib_status(
        loaded.cdll,
        int(
            loaded.cdll.nmo_scene_raster_ortho(
                c_void_p(tris.ctypes.data) if tri_count > 0 else None,
                c_void_p(normals_in.ctypes.data) if normals_in is not None else None,
                c_void_p(uvs_in.ctypes.data) if uvs_in is not None else None,
                c_void_p(rgb_in.ctypes.data) if rgb_in is not None else None,
                c_void_p(flags_in.ctypes.data) if flags_in is not None else None,
                c_void_p(tex_ids_in.ctypes.data) if tex_ids_in is not None else None,
                tri_count,
                tex_ptr,
                tex_count,
                ctypes.byref(cam),
                c_void_p(rgb_buf.ctypes.data),
                c_void_p(depth_buf.ctypes.data),
            )
        ),
        'Native orthographic rasterizer failed',
    )
    _ = (tris, rgb_in, normals_in, uvs_in, flags_in, tex_ids_in, tex_arr, tex_keepalive)
    return rgb_buf, depth_buf


def native_raster_perspective(
    triangles_xyz: Any,
    tri_rgb: Any,
    *,
    eye: Sequence[float],
    basis: Any,
    focal_scale: float,
    aspect: float,
    near_plane: float,
    far_plane: float,
    light: Sequence[float],
    background: Sequence[int],
    width: int,
    height: int,
    ambient: float = 0.0,
    diffuse: float = 0.0,
    clear_buffers: bool = True,
    out_rgb: Any = None,
    out_inv_depth: Any = None,
    executable: str | None = None,
) -> tuple[Any, Any] | None:
    """Rasterize perspective triangles in C via `nmo_scene_raster_perspective`, or return None."""
    loaded = _resolve_compute_library(executable)
    if loaded is None or not loaded.has_scene_raster_api:
        return None
    import numpy as np

    w, h = int(width), int(height)
    if out_rgb is None:
        rgb_buf = np.empty((h, w, 3), dtype=np.uint8)
    else:
        rgb_buf = np.ascontiguousarray(out_rgb, dtype=np.uint8)
    if out_inv_depth is None:
        inv_depth_buf = np.empty((h, w), dtype=np.float32)
    else:
        inv_depth_buf = np.ascontiguousarray(out_inv_depth, dtype=np.float32)

    tris = np.ascontiguousarray(triangles_xyz, dtype=np.float32)
    tri_count = 0 if tris.size == 0 else int(tris.shape[0])
    rgb_in = np.ascontiguousarray(tri_rgb, dtype=np.uint8) if tri_count > 0 else None

    basis_flat = np.asarray(basis, dtype=np.float32).reshape(9)
    cam = _RasterPerspCamera(
        eye=(c_float * 3)(float(eye[0]), float(eye[1]), float(eye[2])),
        basis=(c_float * 9)(*[float(v) for v in basis_flat]),
        focal_scale=float(focal_scale),
        aspect=float(aspect),
        near_plane=float(near_plane),
        far_plane=float(far_plane),
        light=(c_float * 3)(float(light[0]), float(light[1]), float(light[2])),
        ambient=float(ambient),
        diffuse=float(diffuse),
        background=(c_uint8 * 3)(int(background[0]), int(background[1]), int(background[2])),
        clear_buffers=1 if clear_buffers else 0,
        width=w,
        height=h,
    )

    _check_lib_status(
        loaded.cdll,
        int(
            loaded.cdll.nmo_scene_raster_perspective(
                c_void_p(tris.ctypes.data) if tri_count > 0 else None,
                c_void_p(rgb_in.ctypes.data) if rgb_in is not None else None,
                tri_count,
                ctypes.byref(cam),
                c_void_p(rgb_buf.ctypes.data),
                c_void_p(inv_depth_buf.ctypes.data),
            )
        ),
        'Native perspective rasterizer failed',
    )
    _ = (tris, rgb_in)
    return rgb_buf, inv_depth_buf
