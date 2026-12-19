#include "scene_transaction.hpp"
#include "btk/core/version.hpp"

#include <chrono>
#include <system_error>
#if defined(__APPLE__)
#include <stdio.h>
#elif defined(__linux__)
#include <fcntl.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif

namespace btk::route::detail {
namespace fs = std::filesystem;
namespace {
fs::path scratch(const fs::path& parent) {
    auto path =
        parent / (".scene-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    if (!fs::create_directories(path)) throw std::runtime_error("cannot create staging directory");
    return path;
}
void exchange(const fs::path& a, const fs::path& b) {
#if defined(__APPLE__)
    if (::renamex_np(a.c_str(), b.c_str(), RENAME_SWAP) != 0)
        throw std::system_error(errno, std::generic_category(), "swap scene directories");
#elif defined(__linux__) && defined(SYS_renameat2)
    if (::syscall(SYS_renameat2, AT_FDCWD, a.c_str(), AT_FDCWD, b.c_str(), RENAME_EXCHANGE) != 0)
        throw std::system_error(errno, std::generic_category(), "swap scene directories");
#else
    // No directory exchange primitive. Keep the previous tree until the replacement succeeds.
    auto backup = scratch(a.parent_path());
    try {
        fs::rename(b, backup / "old");
    } catch (...) {
        fs::remove(backup);
        throw;
    }
    try {
        fs::rename(a, b);
    } catch (...) {
        fs::rename(backup / "old", b);
        fs::remove(backup);
        throw;
    }
    try {
        fs::rename(backup / "old", a);
    } catch (...) {
        fs::rename(b, a);
        fs::rename(backup / "old", b);
        fs::remove(backup);
        throw;
    }
    std::error_code ec;
    fs::remove(backup, ec);
#endif
}
bool intact(yyjson_val* record) {
    core::JsonMutDoc copy;
    auto root = yyjson_val_mut_copy(copy.get(), record);
    yyjson_mut_doc_set_root(copy.get(), root);
    yyjson_mut_obj_remove_key(root, "build_id");
    auto doc = core::JsonDoc::parse(copy.dump());
    return core::json_str(record, "build_id") == core::canonical_json_sha256(doc.root());
}
} // namespace

SceneTransaction::SceneTransaction(const BuildRouteOptions& options, BuildRouteResult& r,
                                   const fs::path& dir, const fs::path& file)
    : opts(options), result(r), out(fs::absolute(dir).lexically_normal()), source(file.lexically_normal()) {
    if (out.filename().empty()) out = out.parent_path();
    if (out == out.root_path() || fs::is_symlink(out)) throw std::invalid_argument("invalid scene output");
    if (opts.scene_package) {
        if (!opts.pack_scene) throw std::invalid_argument("scene package writer required");
        package = fs::absolute(*opts.scene_package).lexically_normal();
        if (fs::is_symlink(package) || (fs::exists(package) && !fs::is_regular_file(package)))
            throw std::invalid_argument("invalid scene package output");
        auto rel = fs::weakly_canonical(package).lexically_relative(fs::weakly_canonical(out));
        inside = !rel.empty() && *rel.begin() != "..";
        if (inside && (rel.has_parent_path() || (rel.extension() != ".nmo" && rel.extension() != ".NMO")))
            throw std::invalid_argument("in-project package must be a top-level NMO file");
    }
    prior = verify_previous();
    if (opts.scene_reuse_from) {
        seed = core::JsonDoc::parse_file(*opts.scene_reuse_from / core::kBuildRecordFile);
        if (!intact(seed.root())) throw std::invalid_argument("invalid editor reuse record");
    }
    stage = scratch(out.parent_path());
}

core::JsonDoc SceneTransaction::verify_previous() const {
    if (fs::is_symlink(out)) throw std::invalid_argument("refusing symlink scene output");
    if (!fs::exists(out)) return {};
    if (!fs::is_directory(out)) throw std::invalid_argument("expected scene output directory");
    if (fs::is_empty(out)) return {};
    auto record = out / core::kBuildRecordFile;
    if (fs::is_symlink(record) || !fs::is_regular_file(record))
        throw std::invalid_argument("refusing to replace an unrecorded directory");
    auto previous = core::JsonDoc::parse_file(record);
    auto root = previous.root(), scene = yyjson_obj_get(root, "scene"),
         files = yyjson_obj_get(root, "files");
    auto origin = core::json_str(scene, "source");
    if (!origin || fs::weakly_canonical(*origin) != fs::weakly_canonical(source) || !intact(root) ||
        !yyjson_is_obj(files) || !yyjson_obj_get(files, "manifest.json"))
        throw std::invalid_argument("invalid build record or different scene source");
    auto old_package = core::json_str(scene, "package");
    if (old_package && (!inside || package.filename().string() != *old_package))
        throw std::invalid_argument(
            "previous project contains a package; specify the same --pack destination");
    for (const auto& entry : fs::directory_iterator(out)) {
        auto name = entry.path().filename().string();
        if (entry.is_symlink() || !entry.is_regular_file())
            throw std::invalid_argument("unexpected scene entry: " + name);
        if (name == core::kBuildRecordFile) continue;
        auto hash = old_package == name ? core::json_str(scene, "package_sha256")
                                        : core::json_str(files, name.c_str());
        if (!hash || *hash != core::sha256_file(entry.path()))
            throw std::invalid_argument("untracked or edited scene output: " + name);
    }
    return previous;
}
SceneTransaction::~SceneTransaction() {
    std::error_code ec;
    if (!stage.empty()) fs::remove_all(stage, ec);
    if (!pack_dir.empty()) fs::remove_all(pack_dir, ec);
}
bool SceneTransaction::reuse(const std::string& name, const std::string& key) {
    auto root = opts.scene_reuse_from ? seed.root() : prior.root();
    auto keys = yyjson_obj_get(yyjson_obj_get(root, "scene"), "mesh_keys");
    auto expected = core::json_str(yyjson_obj_get(root, "files"), name.c_str());
    const auto& base = opts.scene_reuse_from ? *opts.scene_reuse_from : out;
    if (opts.incremental && expected && core::json_str(root, "toolkit_version") == core::kToolkitVersion &&
        core::json_str(keys, name.c_str()) == key && fs::is_regular_file(base / name)) {
        fs::copy_file(base / name, stage / name);
        if (core::sha256_file(stage / name) != expected)
            throw std::runtime_error("mesh changed during reuse: " + name);
        ++result.reused_meshes;
        return true;
    }
    ++result.rebuilt_meshes;
    return false;
}

void SceneTransaction::publish(SceneEvidence& evidence) {
    evidence.save(stage);
    fs::path candidate;
    if (opts.scene_package) {
        if (evidence.is_input(package)) throw std::invalid_argument("package would overwrite a scene dependency");
        if (!inside) pack_dir = scratch(package.parent_path());
        candidate = (inside ? stage : pack_dir) / package.filename();
        opts.pack_scene(stage, candidate);
        if (!fs::is_regular_file(candidate) || fs::is_symlink(candidate))
            throw std::runtime_error("missing staged package");
        // Verify against the pre-pack record, not a new hash of possibly edited outputs.
        evidence.verify(stage);
        if (inside) {
            evidence.package(candidate);
            evidence.save(stage);
        }
    }
    auto current = verify_previous();
    if (core::json_str(current.root(), "build_id") != core::json_str(prior.root(), "build_id"))
        throw std::runtime_error("scene changed during build");
    const bool replacing = fs::exists(out);
    if (replacing)
        exchange(stage, out);
    else
        fs::rename(stage, out);
    if (!candidate.empty() && !inside) {
        try {
            fs::rename(candidate, package);
        } catch (...) {
            try {
                if (replacing)
                    exchange(stage, out);
                else
                    fs::rename(out, stage);
            } catch (...) {
                auto old = stage.string();
                stage.clear();
                throw std::runtime_error("package publish and rollback failed; retained previous tree at " +
                                         old);
            }
            throw;
        }
    }
}
} // namespace btk::route::detail
