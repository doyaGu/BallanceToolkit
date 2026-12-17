#include "btk/core/libnmo_bridge.hpp"

#include <cstring>
#include <mutex>
#include <sstream>

#if defined(_WIN32)
#include <windows.h>
#else
#include <dlfcn.h>
#endif

namespace btk::core {
namespace {

// Exact C ABI structs matching libnmo 0.3 (and ballance/core/nmo_native.py).
struct CContextDesc {
    void* allocator;
    void* logger;
    int thread_pool_size;
    const char* data_dir;
};

struct CLoadOptions {
    int flags;
    int profile;
    uint32_t max_included_name_len;
    uint32_t max_included_file_size;
    uint64_t max_unpacked_size;
    uint32_t max_object_count;
    bool collect_perf_stats;
    void* perf_stats;
    void* diagnostics;
};

struct CFileInfo {
    uint32_t file_version;
    uint32_t file_version2;
    uint32_t ck_version;
    uint32_t product_version;
    uint32_t product_build;
    std::size_t file_size;
    uint32_t object_count;
    uint32_t manager_count;
    uint32_t write_mode;
    int crc_status;
    uint32_t crc_stored;
    uint32_t crc_computed;
};

struct CMeshView {
    uint32_t flags;
    uint32_t vertex_count;
    uint32_t face_count;
    uint32_t material_group_count;
    const void* vertices;
    const void* face_indices;
};

struct CSceneEntitySpan {
    uint32_t entity_id;
    uint32_t mesh_id;
    uint32_t first_triangle;
    uint32_t triangle_count;
    uint32_t visibility_flags;
    float world_matrix[16];
    float bbox_min[3];
    float bbox_max[3];
};

struct CSceneGeometryView {
    uint32_t entity_count;
    uint32_t triangle_count;
    const CSceneEntitySpan* entities;
    const float* positions_xyz;
    const float* normals_xyz;
    const float* uvs_uv;
    const uint32_t* tri_entity_index;
    const uint32_t* tri_material_id;
    const uint32_t* tri_material_slot;
};

extern "C" {
using FnNmoVersion = const char* (*)();
using FnNmoVersionInt = uint32_t (*)();
using FnNmoErrorString = const char* (*)(int32_t);
using FnNmoLastErrorCode = int (*)();
using FnNmoLastErrorMessage = const char* (*)();
using FnNmoLastErrorClear = void (*)();
using FnNmoContextCreate = void* (*)(const CContextDesc*);
using FnNmoContextRelease = void (*)(void*);
using FnNmoLoadOptionsDefault = CLoadOptions (*)();
using FnNmoDocumentLoadFile = int32_t (*)(void*, const char*, const CLoadOptions*, void**);
using FnNmoDocumentRelease = void (*)(void*);
using FnNmoDocumentGetFileInfo = CFileInfo (*)(void*);
using FnNmoDocumentObjectCount = std::size_t (*)(void*);
using FnNmoDocumentObjectAt = uint32_t (*)(void*, std::size_t);
using FnNmoDocumentObjectName = const char* (*)(void*, uint32_t);
using FnNmoDocumentObjectClass = uint32_t (*)(void*, uint32_t);
using FnNmoDocumentClassName = const char* (*)(void*, uint32_t);
using FnNmoDocumentClassId = uint32_t (*)(void*, const char*);
using FnNmoDocumentClassIsDerived = bool (*)(void*, uint32_t, uint32_t);
using FnNmoDocumentObjectJson = int32_t (*)(void*, uint32_t, void**, std::size_t*);
using FnNmoDocumentFreeJson = void (*)(void*);
using FnNmoDocumentGroupMembers = int32_t (*)(void*, uint32_t, uint32_t*, std::size_t, std::size_t*);
using FnNmoDocumentMeshView = int32_t (*)(void*, uint32_t, CMeshView*);
using FnNmoDocumentMeshFaceMaterials = int32_t (*)(void*, uint32_t, uint32_t*, std::size_t);
using FnNmoDocumentMeshMaterials = int32_t (*)(void*, uint32_t, uint32_t*, std::size_t);
using FnNmoDocumentExtractSceneGeometry = int32_t (*)(void*, uint32_t, void**);
using FnNmoSceneGeometryDestroy = void (*)(void*);
using FnNmoSceneGeometryView = int32_t (*)(void*, CSceneGeometryView*);
}

struct CFunctions {
    FnNmoVersion nmo_version = nullptr;
    FnNmoVersionInt nmo_version_int = nullptr;
    FnNmoErrorString nmo_error_string = nullptr;
    FnNmoLastErrorCode nmo_last_error_code = nullptr;
    FnNmoLastErrorMessage nmo_last_error_message = nullptr;
    FnNmoLastErrorClear nmo_last_error_clear = nullptr;

    FnNmoContextCreate nmo_context_create = nullptr;
    FnNmoContextRelease nmo_context_release = nullptr;
    FnNmoLoadOptionsDefault nmo_load_options_default = nullptr;
    FnNmoDocumentLoadFile nmo_document_load_file = nullptr;
    FnNmoDocumentRelease nmo_document_release = nullptr;
    FnNmoDocumentGetFileInfo nmo_document_get_file_info = nullptr;
    FnNmoDocumentObjectCount nmo_document_object_count = nullptr;
    FnNmoDocumentObjectAt nmo_document_object_at = nullptr;
    FnNmoDocumentObjectName nmo_document_object_name = nullptr;
    FnNmoDocumentObjectClass nmo_document_object_class = nullptr;
    FnNmoDocumentClassName nmo_document_class_name = nullptr;
    FnNmoDocumentClassId nmo_document_class_id = nullptr;
    FnNmoDocumentClassIsDerived nmo_document_class_is_derived = nullptr;
    FnNmoDocumentObjectJson nmo_document_object_json = nullptr;
    FnNmoDocumentFreeJson nmo_document_free_json = nullptr;

    // Optional extensions
    FnNmoDocumentGroupMembers nmo_document_group_members = nullptr;
    FnNmoDocumentMeshView nmo_document_mesh_view = nullptr;
    FnNmoDocumentMeshFaceMaterials nmo_document_mesh_face_materials = nullptr;
    FnNmoDocumentMeshMaterials nmo_document_mesh_materials = nullptr;
    FnNmoDocumentExtractSceneGeometry nmo_document_extract_scene_geometry = nullptr;
    FnNmoSceneGeometryDestroy nmo_scene_geometry_destroy = nullptr;
    FnNmoSceneGeometryView nmo_scene_geometry_view = nullptr;

    void* nmo_scene_bvh_create_sym = nullptr;
    void* nmo_scene_raster_ortho_sym = nullptr;
    void* nmo_sim_pool_create_sym = nullptr;
};

void* dyn_open(const std::filesystem::path& path) {
#if defined(_WIN32)
    HMODULE h = ::LoadLibraryW(path.c_str());
    if (!h) {
        throw std::runtime_error("LoadLibrary failed for " + path.string());
    }
    return reinterpret_cast<void*>(h);
#else
    void* h = ::dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!h) {
        const char* err = ::dlerror();
        throw std::runtime_error(
            "dlopen failed for " + path.string() + ": " + (err ? err : "unknown error"));
    }
    return h;
#endif
}

void dyn_close(void* handle) noexcept {
    if (!handle) return;
#if defined(_WIN32)
    ::FreeLibrary(reinterpret_cast<HMODULE>(handle));
#else
    ::dlclose(handle);
#endif
}

void* dyn_sym(void* handle, const char* name) noexcept {
#if defined(_WIN32)
    return reinterpret_cast<void*>(::GetProcAddress(reinterpret_cast<HMODULE>(handle), name));
#else
    return ::dlsym(handle, name);
#endif
}

template <typename Fn>
void bind_required(void* handle, const char* name, Fn& out) {
    void* sym = dyn_sym(handle, name);
    if (!sym) {
        throw std::runtime_error(std::string("Missing required libnmo symbol: ") + name);
    }
    out = reinterpret_cast<Fn>(sym);
}

template <typename Fn>
bool bind_optional(void* handle, const char* name, Fn& out) noexcept {
    void* sym = dyn_sym(handle, name);
    out = reinterpret_cast<Fn>(sym);
    return sym != nullptr;
}

std::string safe_cstr(const char* s) {
    return s ? std::string(s) : std::string{};
}

struct CachedDoc {
    std::string key;
    void* handle = nullptr;
    std::filesystem::file_time_type mtime{};
    uintmax_t file_size = 0;
};

} // namespace

struct LibNmoBridge::Impl {
    void* lib_handle = nullptr;
    CFunctions fn{};
    void* ctx = nullptr;
    std::string data_dir_storage;
    std::size_t max_cached_docs = 8;
    bool has_group_members = false;
    bool has_mesh_view = false;
    bool has_scene_extract = false;
    bool has_scene_query = false;
    bool has_scene_raster = false;
    bool has_sim_pool = false;

    std::mutex mu;
    std::list<CachedDoc> lru;
    std::unordered_map<std::string, std::list<CachedDoc>::iterator> index;

    ~Impl() {
        clear_cache_locked();
        if (ctx && fn.nmo_context_release) {
            fn.nmo_context_release(ctx);
            ctx = nullptr;
        }
        dyn_close(lib_handle);
        lib_handle = nullptr;
    }

    void check(int32_t status, std::string_view context) const {
        if (status == 0) return;
        std::string detail;
        if (fn.nmo_last_error_code && fn.nmo_last_error_code() == status && fn.nmo_last_error_message) {
            detail = safe_cstr(fn.nmo_last_error_message());
        }
        if (detail.empty() && fn.nmo_error_string) {
            detail = safe_cstr(fn.nmo_error_string(status));
        }
        if (detail.empty()) detail = "status " + std::to_string(status);
        throw NativeNmoError(status, std::string(context) + ": " + detail);
    }

    void clear_cache_locked() noexcept {
        for (auto& entry : lru) {
            if (entry.handle && fn.nmo_document_release) {
                fn.nmo_document_release(entry.handle);
            }
        }
        lru.clear();
        index.clear();
    }

    void* load_doc_locked(const std::filesystem::path& path) {
        std::error_code ec_canon, ec_mtime, ec_size;
        auto resolved = std::filesystem::weakly_canonical(path, ec_canon);
        const auto& eff_path = ec_canon ? path : resolved;
        const auto u8_key = eff_path.u8string();
        const std::string key(reinterpret_cast<const char*>(u8_key.data()), u8_key.size());
        auto mtime = std::filesystem::last_write_time(path, ec_mtime);
        auto fsize = std::filesystem::file_size(path, ec_size);
        if (ec_mtime || ec_size) {
            throw NativeNmoError(-1, "Cannot stat .nmo file: " + key);
        }

        if (auto it = index.find(key); it != index.end()) {
            auto& entry = *it->second;
            if (entry.mtime == mtime && entry.file_size == fsize) {
                lru.splice(lru.begin(), lru, it->second);
                return entry.handle;
            }
            if (entry.handle) fn.nmo_document_release(entry.handle);
            lru.erase(it->second);
            index.erase(it);
        }

        CLoadOptions opts = fn.nmo_load_options_default();
        void* doc = nullptr;
        int32_t st = fn.nmo_document_load_file(ctx, key.c_str(), &opts, &doc);
        check(st, "Cannot load " + key);

        while (lru.size() >= max_cached_docs && !lru.empty()) {
            auto& victim = lru.back();
            if (victim.handle) fn.nmo_document_release(victim.handle);
            index.erase(victim.key);
            lru.pop_back();
        }
        lru.push_front(CachedDoc{key, doc, mtime, fsize});
        index[key] = lru.begin();
        return doc;
    }

    std::vector<NmoObjectSummary> object_list_for_doc_locked(void* doc) const {
        const std::size_t count = fn.nmo_document_object_count(doc);
        std::vector<NmoObjectSummary> out;
        out.reserve(count);
        std::unordered_map<uint32_t, std::string> class_names;
        for (std::size_t i = 0; i < count; ++i) {
            const uint32_t oid = fn.nmo_document_object_at(doc, i);
            const uint32_t cid = fn.nmo_document_object_class(doc, oid);
            auto it = class_names.find(cid);
            if (it == class_names.end()) {
                it = class_names.emplace(cid, safe_cstr(fn.nmo_document_class_name(doc, cid))).first;
            }
            out.push_back(NmoObjectSummary{
                oid,
                cid,
                it->second,
                safe_cstr(fn.nmo_document_object_name(doc, oid)),
            });
        }
        return out;
    }
};

LibNmoBridge::LibNmoBridge(
    const std::filesystem::path& library_path,
    const std::optional<std::filesystem::path>& data_dir,
    std::size_t max_cached_docs)
    : impl_(std::make_unique<Impl>()) {
    impl_->max_cached_docs = std::max<std::size_t>(1, max_cached_docs);
    impl_->lib_handle = dyn_open(library_path);
    auto* h = impl_->lib_handle;
    auto& fn = impl_->fn;

    bind_required(h, "nmo_version", fn.nmo_version);
    bind_required(h, "nmo_version_int", fn.nmo_version_int);
    bind_required(h, "nmo_error_string", fn.nmo_error_string);
    bind_required(h, "nmo_last_error_code", fn.nmo_last_error_code);
    bind_required(h, "nmo_last_error_message", fn.nmo_last_error_message);
    bind_required(h, "nmo_last_error_clear", fn.nmo_last_error_clear);
    bind_required(h, "nmo_context_create", fn.nmo_context_create);
    bind_required(h, "nmo_context_release", fn.nmo_context_release);
    bind_required(h, "nmo_load_options_default", fn.nmo_load_options_default);
    bind_required(h, "nmo_document_load_file", fn.nmo_document_load_file);
    bind_required(h, "nmo_document_release", fn.nmo_document_release);
    bind_required(h, "nmo_document_get_file_info", fn.nmo_document_get_file_info);
    bind_required(h, "nmo_document_object_count", fn.nmo_document_object_count);
    bind_required(h, "nmo_document_object_at", fn.nmo_document_object_at);
    bind_required(h, "nmo_document_object_name", fn.nmo_document_object_name);
    bind_required(h, "nmo_document_object_class", fn.nmo_document_object_class);
    bind_required(h, "nmo_document_class_name", fn.nmo_document_class_name);
    bind_required(h, "nmo_document_class_id", fn.nmo_document_class_id);
    bind_required(h, "nmo_document_class_is_derived", fn.nmo_document_class_is_derived);
    bind_required(h, "nmo_document_object_json", fn.nmo_document_object_json);
    bind_required(h, "nmo_document_free_json", fn.nmo_document_free_json);

    const uint32_t ver = fn.nmo_version_int();
    const uint32_t major = (ver >> 16) & 0xFFu;
    const uint32_t minor = (ver >> 8) & 0xFFu;
    if (major != kNmoExpectedAbiMajor || minor != kNmoExpectedAbiMinor) {
        throw std::runtime_error(
            "Unsupported libnmo ABI version " + std::to_string(major) + "." + std::to_string(minor));
    }

    impl_->has_group_members = bind_optional(h, "nmo_document_group_members", fn.nmo_document_group_members);
    impl_->has_mesh_view =
        bind_optional(h, "nmo_document_mesh_view", fn.nmo_document_mesh_view) &&
        bind_optional(h, "nmo_document_mesh_face_materials", fn.nmo_document_mesh_face_materials) &&
        bind_optional(h, "nmo_document_mesh_materials", fn.nmo_document_mesh_materials);
    impl_->has_scene_extract =
        bind_optional(h, "nmo_document_extract_scene_geometry", fn.nmo_document_extract_scene_geometry) &&
        bind_optional(h, "nmo_scene_geometry_destroy", fn.nmo_scene_geometry_destroy) &&
        bind_optional(h, "nmo_scene_geometry_view", fn.nmo_scene_geometry_view);

    fn.nmo_scene_bvh_create_sym = dyn_sym(h, "nmo_scene_bvh_create");
    impl_->has_scene_query = (fn.nmo_scene_bvh_create_sym != nullptr);
    fn.nmo_scene_raster_ortho_sym = dyn_sym(h, "nmo_scene_raster_ortho");
    impl_->has_scene_raster = (fn.nmo_scene_raster_ortho_sym != nullptr);
    fn.nmo_sim_pool_create_sym = dyn_sym(h, "nmo_sim_pool_create");
    impl_->has_sim_pool = (fn.nmo_sim_pool_create_sym != nullptr);

    CContextDesc desc{};
    if (data_dir.has_value() && !data_dir->empty()) {
        impl_->data_dir_storage = data_dir->string();
        desc.data_dir = impl_->data_dir_storage.c_str();
    }
    impl_->ctx = fn.nmo_context_create(&desc);
    if (!impl_->ctx) {
        throw std::runtime_error("nmo_context_create returned NULL");
    }
}

LibNmoBridge::~LibNmoBridge() = default;

std::string LibNmoBridge::version_string() const {
    return safe_cstr(impl_->fn.nmo_version());
}

uint32_t LibNmoBridge::version_int() const noexcept {
    return impl_->fn.nmo_version_int();
}

bool LibNmoBridge::has_scene_extract() const noexcept { return impl_->has_scene_extract; }
bool LibNmoBridge::has_scene_query() const noexcept { return impl_->has_scene_query; }
bool LibNmoBridge::has_scene_raster() const noexcept { return impl_->has_scene_raster; }
bool LibNmoBridge::has_sim_pool() const noexcept { return impl_->has_sim_pool; }

void LibNmoBridge::invalidate(const std::optional<std::filesystem::path>& path) {
    std::lock_guard lock(impl_->mu);
    if (!path.has_value()) {
        impl_->clear_cache_locked();
        return;
    }
    std::error_code ec;
    auto resolved = std::filesystem::weakly_canonical(*path, ec);
    const auto u8_key = (ec ? *path : resolved).u8string();
    const std::string key(reinterpret_cast<const char*>(u8_key.data()), u8_key.size());
    if (auto it = impl_->index.find(key); it != impl_->index.end()) {
        if (it->second->handle) impl_->fn.nmo_document_release(it->second->handle);
        impl_->lru.erase(it->second);
        impl_->index.erase(it);
    }
}

NmoFileInfo LibNmoBridge::file_info(const std::filesystem::path& path) {
    std::lock_guard lock(impl_->mu);
    void* doc = impl_->load_doc_locked(path);
    const CFileInfo raw = impl_->fn.nmo_document_get_file_info(doc);
    return NmoFileInfo{
        raw.file_version, raw.file_version2, raw.ck_version,
        raw.product_version, raw.product_build, raw.file_size,
        raw.object_count, raw.manager_count, raw.write_mode,
        raw.crc_status, raw.crc_stored, raw.crc_computed,
    };
}

std::vector<NmoObjectSummary> LibNmoBridge::object_list(const std::filesystem::path& path) {
    std::lock_guard lock(impl_->mu);
    void* doc = impl_->load_doc_locked(path);
    return impl_->object_list_for_doc_locked(doc);
}

JsonDoc LibNmoBridge::export_object_json(const std::filesystem::path& path, uint32_t object_id) {
    std::lock_guard lock(impl_->mu);
    void* doc = impl_->load_doc_locked(path);
    void* raw_ptr = nullptr;
    std::size_t raw_len = 0;
    int32_t st = impl_->fn.nmo_document_object_json(doc, object_id, &raw_ptr, &raw_len);
    impl_->check(st, "Cannot export object #" + std::to_string(object_id));
    auto free_raw = [&](void* p) {
        if (p) impl_->fn.nmo_document_free_json(p);
    };
    std::unique_ptr<void, decltype(free_raw)> raw_guard(raw_ptr, free_raw);
    std::string text;
    if (raw_ptr != nullptr && raw_len > 0) {
        text.assign(static_cast<const char*>(raw_ptr), raw_len);
    }
    raw_guard.reset();
    return JsonDoc::parse(text);
}

std::vector<JsonDoc> LibNmoBridge::export_class_json(
    const std::filesystem::path& path, std::string_view class_name, bool derived) {
    std::lock_guard lock(impl_->mu);
    void* doc = impl_->load_doc_locked(path);
    std::string cname(class_name);
    const uint32_t base = impl_->fn.nmo_document_class_id(doc, cname.c_str());
    if (base == 0) {
        return {};
    }
    const auto objs = impl_->object_list_for_doc_locked(doc);
    std::vector<JsonDoc> out;
    for (const auto& o : objs) {
        const bool match = (o.class_id == base) ||
            (derived && impl_->fn.nmo_document_class_is_derived(doc, o.class_id, base));
        if (!match) continue;
        void* raw_ptr = nullptr;
        std::size_t raw_len = 0;
        int32_t st = impl_->fn.nmo_document_object_json(doc, o.id, &raw_ptr, &raw_len);
        impl_->check(st, "Cannot export object #" + std::to_string(o.id));
        auto free_raw = [&](void* p) {
            if (p) impl_->fn.nmo_document_free_json(p);
        };
        std::unique_ptr<void, decltype(free_raw)> raw_guard(raw_ptr, free_raw);
        std::string text;
        if (raw_ptr != nullptr && raw_len > 0) {
            text.assign(static_cast<const char*>(raw_ptr), raw_len);
        }
        raw_guard.reset();
        out.push_back(JsonDoc::parse(text));
    }
    return out;
}

std::vector<NmoObjectSummary> LibNmoBridge::group_list(const std::filesystem::path& path) {
    std::lock_guard lock(impl_->mu);
    void* doc = impl_->load_doc_locked(path);
    const uint32_t gcid = impl_->fn.nmo_document_class_id(doc, "CKGroup");
    std::vector<NmoObjectSummary> out;
    for (const auto& o : impl_->object_list_for_doc_locked(doc)) {
        if (o.class_id == gcid || impl_->fn.nmo_document_class_is_derived(doc, o.class_id, gcid)) {
            out.push_back(o);
        }
    }
    return out;
}

std::vector<NmoObjectSummary> LibNmoBridge::group_members(
    const std::filesystem::path& path, uint32_t group_id) {
    std::lock_guard lock(impl_->mu);
    if (!impl_->has_group_members) {
        throw NativeNmoError(-1, "nmo_document_group_members not exported by libnmo");
    }
    void* doc = impl_->load_doc_locked(path);
    std::size_t total = 0;
    int32_t st = impl_->fn.nmo_document_group_members(doc, group_id, nullptr, 0, &total);
    impl_->check(st, "Cannot query group members for #" + std::to_string(group_id));
    std::vector<uint32_t> ids(total);
    if (total > 0) {
        std::size_t got = 0;
        st = impl_->fn.nmo_document_group_members(doc, group_id, ids.data(), ids.size(), &got);
        impl_->check(st, "Cannot read group members for #" + std::to_string(group_id));
        ids.resize(got);
    }
    std::vector<NmoObjectSummary> out;
    out.reserve(ids.size());
    for (uint32_t mid : ids) {
        const uint32_t cid = impl_->fn.nmo_document_object_class(doc, mid);
        out.push_back(NmoObjectSummary{
            mid,
            cid,
            safe_cstr(impl_->fn.nmo_document_class_name(doc, cid)),
            safe_cstr(impl_->fn.nmo_document_object_name(doc, mid)),
        });
    }
    return out;
}

std::map<std::string, std::vector<NmoObjectSummary>> LibNmoBridge::groups(
    const std::filesystem::path& path) {
    std::map<std::string, std::vector<NmoObjectSummary>> out;
    for (const auto& g : group_list(path)) {
        out[g.name] = group_members(path, g.id);
    }
    return out;
}

std::optional<NativeMeshView> LibNmoBridge::mesh_view(
    const std::filesystem::path& path, uint32_t mesh_id) {
    std::lock_guard lock(impl_->mu);
    if (!impl_->has_mesh_view) return std::nullopt;
    void* doc = impl_->load_doc_locked(path);
    CMeshView raw{};
    if (impl_->fn.nmo_document_mesh_view(doc, mesh_id, &raw) != 0) {
        return std::nullopt;
    }
    NativeMeshView out;
    out.id = mesh_id;
    out.name = safe_cstr(impl_->fn.nmo_document_object_name(doc, mesh_id));
    out.flags = raw.flags;
    out.vertex_count = raw.vertex_count;
    out.face_count = raw.face_count;
    out.material_group_count = raw.material_group_count;
    if (raw.vertex_count > 0 && raw.vertices) {
        out.vertices.resize(static_cast<std::size_t>(raw.vertex_count) * 8);
        std::memcpy(out.vertices.data(), raw.vertices, out.vertices.size() * sizeof(float));
    }
    if (raw.face_count > 0 && raw.face_indices) {
        out.indices.resize(static_cast<std::size_t>(raw.face_count) * 3);
        std::memcpy(out.indices.data(), raw.face_indices, out.indices.size() * sizeof(uint16_t));
        out.face_materials.resize(raw.face_count, 0);
        impl_->fn.nmo_document_mesh_face_materials(doc, mesh_id, out.face_materials.data(), raw.face_count);
    }
    if (raw.material_group_count > 0) {
        out.material_ids.resize(raw.material_group_count, 0);
        impl_->fn.nmo_document_mesh_materials(doc, mesh_id, out.material_ids.data(), raw.material_group_count);
    }
    return out;
}

NativeSceneGeometry LibNmoBridge::extract_scene_geometry(
    const std::filesystem::path& path, uint32_t flags) {
    std::lock_guard lock(impl_->mu);
    if (!impl_->has_scene_extract) {
        throw NativeNmoError(-1, "nmo_document_extract_scene_geometry not exported by libnmo");
    }
    void* doc = impl_->load_doc_locked(path);

    // Precompute entity_id -> group names map and document material names
    std::unordered_map<uint32_t, std::vector<std::string>> entity_groups;
    std::map<uint32_t, std::string> doc_materials;
    const uint32_t gcid = impl_->has_group_members ? impl_->fn.nmo_document_class_id(doc, "CKGroup") : 0;
    const uint32_t mcid = impl_->fn.nmo_document_class_id(doc, "CKMaterial");
    for (const auto& o : impl_->object_list_for_doc_locked(doc)) {
        if (mcid != 0 &&
            (o.class_id == mcid || impl_->fn.nmo_document_class_is_derived(doc, o.class_id, mcid))) {
            doc_materials.emplace(o.id, o.name);
        }
        if (impl_->has_group_members && gcid != 0 &&
            (o.class_id == gcid || impl_->fn.nmo_document_class_is_derived(doc, o.class_id, gcid))) {
            std::size_t total = 0;
            if (impl_->fn.nmo_document_group_members(doc, o.id, nullptr, 0, &total) == 0 && total > 0) {
                std::vector<uint32_t> mids(total);
                std::size_t got = 0;
                if (impl_->fn.nmo_document_group_members(doc, o.id, mids.data(), mids.size(), &got) == 0) {
                    for (std::size_t k = 0; k < got; ++k) {
                        entity_groups[mids[k]].push_back(o.name);
                    }
                }
            }
        }
    }

    void* geom_ptr = nullptr;
    int32_t st = impl_->fn.nmo_document_extract_scene_geometry(doc, flags, &geom_ptr);
    impl_->check(st, "Cannot extract scene geometry from " + path.string());

    NativeSceneGeometry out;
    out.material_names_by_id = std::move(doc_materials);
    try {
        CSceneGeometryView view{};
        st = impl_->fn.nmo_scene_geometry_view(geom_ptr, &view);
        impl_->check(st, "Cannot read scene geometry view");

        out.entities.reserve(view.entity_count);
        for (uint32_t i = 0; i < view.entity_count; ++i) {
            const auto& sp = view.entities[i];
            NativeSceneEntity ent;
            ent.entity_id = sp.entity_id;
            ent.name = safe_cstr(impl_->fn.nmo_document_object_name(doc, sp.entity_id));
            ent.mesh_id = sp.mesh_id;
            ent.first_triangle = sp.first_triangle;
            ent.triangle_count = sp.triangle_count;
            ent.visibility_flags = sp.visibility_flags;
            ent.visible = (sp.visibility_flags & kNmoCkObjectVisible) != 0;
            std::memcpy(ent.world_matrix.data(), sp.world_matrix, sizeof(sp.world_matrix));
            ent.bbox_min = {sp.bbox_min[0], sp.bbox_min[1], sp.bbox_min[2]};
            ent.bbox_max = {sp.bbox_max[0], sp.bbox_max[1], sp.bbox_max[2]};
            if (auto it = entity_groups.find(sp.entity_id); it != entity_groups.end()) {
                ent.groups = it->second;
            }
            out.entities.push_back(std::move(ent));
        }

        const std::size_t tcount = view.triangle_count;
        if (tcount > 0) {
            if (view.positions_xyz) {
                out.positions_xyz.assign(view.positions_xyz, view.positions_xyz + tcount * 9);
            }
            if (view.normals_xyz) {
                out.normals_xyz.assign(view.normals_xyz, view.normals_xyz + tcount * 9);
            }
            if (view.uvs_uv) {
                out.uvs_uv.assign(view.uvs_uv, view.uvs_uv + tcount * 6);
            }
            if (view.tri_entity_index) {
                out.tri_entity_index.assign(view.tri_entity_index, view.tri_entity_index + tcount);
            }
            if (view.tri_material_id) {
                out.tri_material_id.assign(view.tri_material_id, view.tri_material_id + tcount);
                for (uint32_t mid : out.tri_material_id) {
                    if (mid != 0 && out.material_names_by_id.find(mid) == out.material_names_by_id.end()) {
                        out.material_names_by_id.emplace(
                            mid, safe_cstr(impl_->fn.nmo_document_object_name(doc, mid)));
                    }
                }
            }
            if (view.tri_material_slot) {
                out.tri_material_slot.assign(view.tri_material_slot, view.tri_material_slot + tcount);
            }
        }
    } catch (...) {
        impl_->fn.nmo_scene_geometry_destroy(geom_ptr);
        throw;
    }
    impl_->fn.nmo_scene_geometry_destroy(geom_ptr);
    return out;
}

std::shared_ptr<LibNmoBridge> get_shared_libnmo(
    const std::filesystem::path& library_path,
    const std::optional<std::filesystem::path>& data_dir) {
    // Intentionally immortal cache so dlclose/nmo_context_release never runs during atexit teardown.
    static auto* g_mu = new std::mutex();
    static auto* g_cache =
        new std::map<std::pair<std::string, std::string>, std::shared_ptr<LibNmoBridge>>();

    std::error_code ec;
    auto lp = std::filesystem::weakly_canonical(library_path, ec);
    const std::string lkey = (ec ? library_path : lp).string();
    std::string dkey;
    if (data_dir.has_value() && !data_dir->empty()) {
        std::error_code ec_d;
        auto dp = std::filesystem::weakly_canonical(*data_dir, ec_d);
        dkey = (ec_d ? *data_dir : dp).string();
    }

    std::lock_guard lock(*g_mu);
    auto key = std::make_pair(lkey, dkey);
    auto it = g_cache->find(key);
    if (it != g_cache->end()) {
        return it->second;
    }
    auto inst = std::make_shared<LibNmoBridge>(library_path, data_dir);
    g_cache->emplace(std::move(key), inst);
    return inst;
}

} // namespace btk::core
