#include "btk/core/nmo.hpp"
#include "btk/core/libnmo_locator.hpp"
#include "btk/core/process.hpp"

#include <cstdlib>
#include <stdexcept>

namespace btk::core {

Nmo::Nmo(
    const std::optional<std::string>& executable,
    std::optional<bool> use_native,
    const std::optional<std::filesystem::path>& library_path)
    : use_native_(use_native), explicit_library_(library_path) {
    std::string raw;
    if (executable.has_value() && !executable->empty()) {
        raw = *executable;
    } else {
        for (const auto& cand : cli_candidates()) {
            if (auto found = find_executable_on_path(cand)) {
                raw = found->string();
                break;
            }
        }
        if (raw.empty()) {
            auto cands = cli_candidates();
            raw = cands.empty() ? std::string("nmo") : cands.front();
        }
    }
    if (auto found = find_executable_on_path(raw)) {
        executable_ = found->string();
    } else {
        executable_ = raw;
    }
    pin_data_dir(std::filesystem::path(executable_));
}

std::shared_ptr<LibNmoBridge> Nmo::native_bridge() const {
    if (use_native_.has_value() && !*use_native_) {
        return nullptr;
    }
    if (native_checked_) {
        return native_;
    }
    native_checked_ = true;
    auto lib_path = explicit_library_.has_value()
        ? explicit_library_
        : discover_library(std::filesystem::path(executable_));
    if (!lib_path.has_value()) {
        return nullptr;
    }
    std::error_code ec;
    if (!std::filesystem::is_regular_file(*lib_path, ec)) {
        return nullptr;
    }
    try {
        native_ = get_shared_libnmo(*lib_path, data_dir(std::filesystem::path(executable_)));
    } catch (...) {
        native_.reset();
    }
    return native_;
}

bool Nmo::native_available() const {
    return native_bridge() != nullptr;
}

void Nmo::invalidate(const std::optional<std::filesystem::path>& path) {
    if (native_checked_ && native_) {
        native_->invalidate(path);
    }
}

std::string Nmo::run(const std::vector<std::string>& args) const {
    std::vector<std::string> argv;
    argv.reserve(args.size() + 1);
    argv.push_back(executable_);
    argv.insert(argv.end(), args.begin(), args.end());

    auto res = run_process(argv);
    if (res.exit_code != 0) {
        std::string cmd = args.empty() ? "" : (args[0] + (args.size() > 1 ? (" " + args[1]) : ""));
        throw std::runtime_error("nmo " + cmd + " failed: " + res.stderr_text);
    }
    if (native_) {
        for (std::size_t i = 0; i + 1 < args.size(); ++i) {
            if (args[i] == "-o" || args[i] == "--output") {
                native_->invalidate(std::filesystem::path(args[i + 1]));
            }
        }
    }
    return res.stdout_text;
}

JsonDoc Nmo::run_json(const std::vector<std::string>& args) const {
    std::vector<std::string> full;
    full.reserve(args.size() + 2);
    full.push_back("-f");
    full.push_back("json");
    full.insert(full.end(), args.begin(), args.end());
    return JsonDoc::parse(run(full));
}

JsonDoc Nmo::script_view(const std::filesystem::path& path) const {
    return run_json({"script", "view", "--all", path.string()});
}

JsonDoc Nmo::script_graph(const std::filesystem::path& path, int64_t id) const {
    return run_json({"script", "graph", "--id", std::to_string(id), path.string()});
}

std::vector<NmoObjectSummary> Nmo::object_list(const std::filesystem::path& path) const {
    if (auto bridge = native_bridge()) {
        try {
            return bridge->object_list(path);
        } catch (const NativeNmoError&) {
        }
    }
    auto doc = run_json({"object", "list", path.string()});
    std::vector<NmoObjectSummary> out;
    yyjson_val* data = yyjson_obj_get(doc.root(), "data");
    yyjson_val* objs = data ? yyjson_obj_get(data, "objects") : nullptr;
    if (objs && yyjson_is_arr(objs)) {
        std::size_t idx, max;
        yyjson_val* item;
        yyjson_arr_foreach(objs, idx, max, item) {
            NmoObjectSummary s;
            s.id = static_cast<uint32_t>(json_int(item, "id").value_or(0));
            s.class_id = static_cast<uint32_t>(json_int(item, "class_id").value_or(0));
            s.class_name = std::string(json_str(item, "class_name").value_or(json_str(item, "class").value_or("")));
            s.name = std::string(json_str(item, "name").value_or(""));
            out.push_back(std::move(s));
        }
    }
    return out;
}

std::vector<JsonDoc> Nmo::objects(const std::filesystem::path& path, std::string_view class_name) const {
    if (auto bridge = native_bridge()) {
        try {
            return bridge->export_class_json(path, class_name, true);
        } catch (const NativeNmoError&) {
        }
    }
    auto doc = run_json({"object", "export", "--class", std::string(class_name), path.string()});
    std::vector<JsonDoc> out;
    yyjson_val* data = yyjson_obj_get(doc.root(), "data");
    yyjson_val* objs = data ? yyjson_obj_get(data, "objects") : nullptr;
    if (objs && yyjson_is_arr(objs)) {
        std::size_t idx, max;
        yyjson_val* item;
        yyjson_arr_foreach(objs, idx, max, item) {
            std::size_t len = 0;
            char* raw = yyjson_val_write(item, 0, &len);
            if (raw) {
                std::string s(raw, len);
                std::free(raw);
                out.push_back(JsonDoc::parse(s));
            }
        }
    }
    return out;
}

std::map<std::string, std::vector<NmoObjectSummary>> Nmo::groups(const std::filesystem::path& path) const {
    if (auto bridge = native_bridge()) {
        try {
            return bridge->groups(path);
        } catch (const NativeNmoError&) {
        }
    }
    std::map<std::string, std::vector<NmoObjectSummary>> out;
    auto doc = run_json({"group", "list", path.string()});
    yyjson_val* data = yyjson_obj_get(doc.root(), "data");
    yyjson_val* gs = data ? yyjson_obj_get(data, "groups") : nullptr;
    if (gs && yyjson_is_arr(gs)) {
        std::size_t idx, max;
        yyjson_val* item;
        yyjson_arr_foreach(gs, idx, max, item) {
            const auto gname = std::string(json_str(item, "name").value_or(""));
            const auto gid = json_int(item, "id").value_or(0);
            auto mdoc = run_json({"group", "show", "--id", std::to_string(gid), path.string()});
            yyjson_val* mdata = yyjson_obj_get(mdoc.root(), "data");
            yyjson_val* members = mdata ? yyjson_obj_get(mdata, "members") : nullptr;
            std::vector<NmoObjectSummary> mlist;
            if (members && yyjson_is_arr(members)) {
                std::size_t mi, mmax;
                yyjson_val* m;
                yyjson_arr_foreach(members, mi, mmax, m) {
                    mlist.push_back(NmoObjectSummary{
                        static_cast<uint32_t>(json_int(m, "id").value_or(0)),
                        static_cast<uint32_t>(json_int(m, "class_id").value_or(0)),
                        std::string(json_str(m, "class").value_or("")),
                        std::string(json_str(m, "name").value_or("")),
                    });
                }
            }
            out[gname] = std::move(mlist);
        }
    }
    return out;
}

std::optional<NativeSceneGeometry> Nmo::extract_scene_geometry(
    const std::filesystem::path& path, uint32_t flags) const {
    auto bridge = native_bridge();
    if (!bridge || !bridge->has_scene_extract()) {
        return std::nullopt;
    }
    try {
        return bridge->extract_scene_geometry(path, flags);
    } catch (const NativeNmoError&) {
        return std::nullopt;
    }
}

} // namespace btk::core
