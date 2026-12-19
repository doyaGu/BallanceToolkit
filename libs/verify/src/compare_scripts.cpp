#include "btk/verify/compare.hpp"
#include "btk/core/json_util.hpp"
#include <algorithm>
#include <stdexcept>

namespace btk::verify {
namespace {
using V = yyjson_val*;
using Id = int64_t;
Id number(V v, const char* key) {
    auto n = core::json_int(v, key);
    if (!n) throw std::runtime_error(std::string("missing script integer: ") + key);
    return *n;
}
std::string str(V v, const char* key) {
    auto s = core::json_str(v, key);
    if (!s) throw std::runtime_error(std::string("missing script string: ") + key);
    return std::string(*s);
}
template <class F> void each(V v, const char* key, F fn) {
    auto a = yyjson_obj_get(v, key);
    if (!yyjson_is_arr(a)) throw std::runtime_error(std::string("missing script array: ") + key);
    size_t i, n;
    V item;
    yyjson_arr_foreach(a, i, n, item) fn(item, i);
}
// script view annotates decoded names with #file_id. Keep quoted strings verbatim.
std::string decoded(const std::string& s) {
    std::string out;
    bool quote = false;
    for (size_t i = 0; i < s.size(); ++i) {
        if (quote && s[i] == '\\' && i + 1 < s.size()) {
            out += s[i];
            out += s[++i];
            continue;
        }
        if (s[i] == '"') quote = !quote;
        if (!quote && s[i] == '#' && i + 1 < s.size() && s[i + 1] >= '0' && s[i + 1] <= '9') {
            while (i + 1 < s.size() && s[i + 1] >= '0' && s[i + 1] <= '9')
                ++i;
        } else
            out += s[i];
    }
    return out;
}
ScriptSnapshot read_scripts(const core::Nmo& nmo, const std::filesystem::path& path) {
    auto view = nmo.script_view(path);
    auto data = yyjson_obj_get(view.root(), "data");
    ScriptSnapshot result;
    each(data, "graphs", [&](V g, size_t) {
        if (number(g, "parent_id") != 0) return;
        auto graph = nmo.script_graph(path, number(g, "id"));
        auto d = yyjson_obj_get(graph.root(), "data");
        auto fields = script_fields(d, data);
        auto name = fields.at("root");
        if (!result.emplace(name, std::move(fields)).second)
            throw std::runtime_error("ambiguous script root: " + name);
    });
    return result;
}
} // namespace

ScriptFields script_fields(V graph, V views) {
    ScriptFields out;
    auto root = number(graph, "root_behavior_id");
    if (number(yyjson_obj_get(graph, "reference_validation"), "broken_count") != 0)
        throw std::runtime_error("broken script references");
    std::map<Id, V> nodes;
    std::map<Id, std::string> paths;
    std::map<std::string, int> occurrences;
    each(graph, "nodes", [&](V node, size_t) {
        auto id = number(node, "object_id");
        if (!nodes.emplace(id, node).second) throw std::runtime_error("duplicate graph node");
        auto path = str(node, "kind") + "[" + std::to_string(number(node, "owner_slot_kind")) + "," +
                    std::to_string(number(node, "owner_slot_index")) + "]";
        auto key = std::to_string(number(node, "owner_behavior_id")) + "/" + path;
        auto n = occurrences[key]++;
        if (n) path += "." + std::to_string(n);
        paths[id] = path;
    });
    out["root"] = str(nodes.at(root), "name");
    auto path = [&](Id id) {
        std::string p;
        for (size_t depth = 0; id != root; ++depth) {
            if (depth > 256 || !nodes.contains(id))
                throw std::runtime_error("unresolved script owner or edge");
            p = "/" + paths.at(id) + p;
            id = number(nodes.at(id), "owner_behavior_id");
        }
        return "root" + p;
    };
    for (auto [id, node] : nodes) {
        if (id == root) continue;
        out[path(id)] = std::string(core::json_str(node, "name").value_or(""));
    }
    each(graph, "control_edges", [&](V e, size_t) {
        auto p = path(number(e, "link_id"));
        for (auto k : {"source", "target"})
            out[p + "/" + k] = path(number(yyjson_obj_get(e, k), "object_id"));
        for (auto k : {"activation_delay", "initial_activation_delay"})
            out[p + "/" + k] = std::to_string(number(e, k));
    });
    std::map<std::string, std::vector<std::string>> sources;
    each(graph, "data_edges", [&](V e, size_t) {
        auto target = path(number(e, "target_parameter_id"));
        sources[target].push_back(path(number(e, "source_parameter_id")) + " " + str(e, "type_guid") +
                                  (core::json_bool(e, "shared").value_or(false) ? " shared" : ""));
    });
    for (auto& [key, entries] : sources) {
        std::sort(entries.begin(), entries.end());
        for (size_t i = 0; i < entries.size(); ++i)
            out[key + "/source/" + std::to_string(i)] = entries[i];
    }
    auto inputs = [&](V node, const std::string& prefix) {
        each(node, "inputs", [&](V in, size_t i) {
            auto p = prefix + "/input[" + std::to_string(i) + "]/" + str(in, "name");
            out[p] = str(in, "type") + " " + decoded(str(in, "source"));
        });
    };
    bool seen = false;
    each(views, "graphs", [&](V view, size_t) {
        auto gid = number(view, "id");
        if (!nodes.contains(gid)) return;
        if (gid == root) seen = true;
        inputs(view, path(gid));
        each(view, "nodes", [&](V node, size_t) {
            auto p = path(number(node, "id"));
            out[p + "/prototype"] = str(node, "prototype");
            inputs(node, p);
            each(node, "uses", [&](V use, size_t i) {
                out[p + "/use[" + std::to_string(i) + "]/" + str(use, "kind")] =
                    decoded(str(use, "summary"));
            });
        });
    });
    if (!seen) throw std::runtime_error("missing decoded script root");
    return out;
}
namespace {
ScriptSnapshot read_arrays(const core::Nmo& nmo, const std::filesystem::path& path) {
    ScriptSnapshot arrays;
    auto list = nmo.run_json({"data", "list", path.string()});
    each(yyjson_obj_get(list.root(), "data"), "arrays", [&](V item, size_t) {
        auto name = str(item, "name");
        if (arrays.contains(name)) throw std::runtime_error("duplicate array: " + name);
        auto& fields = arrays[name];
        auto id = std::to_string(number(item, "id"));
        auto show = nmo.run_json({"data", "show", "--id", id, path.string()});
        size_t width = 0;
        each(yyjson_obj_get(show.root(), "data"), "columns", [&](V col, size_t index) {
            auto type = str(col, "type");
            if (type == "parameter" || type == "object")
                throw std::runtime_error("reference column in " + name + ": " + str(col, "name"));
            fields["column/" + std::to_string(index)] = type + " " + str(col, "name");
            ++width;
        });
        auto dump = nmo.run_json({"data", "dump", "--id", id, path.string()});
        each(yyjson_obj_get(dump.root(), "data"), "rows", [&](V row, size_t index) {
            if (!yyjson_is_arr(row) || yyjson_arr_size(row) != width)
                throw std::runtime_error("invalid row in " + name);
            size_t j, n;
            V cell;
            yyjson_arr_foreach(row, j, n, cell) {
                auto text = yyjson_val_write(cell, 0, nullptr);
                if (!text) throw std::runtime_error("invalid cell in " + name);
                fields["row/" + std::to_string(index) + "/" + std::to_string(j)] = text;
                std::free(text);
            }
        });
    });
    return arrays;
}
void compare_fields(CompareReport& r, const ScriptSnapshot& a, const ScriptSnapshot& b,
                    const std::string& scope) {
    const char* kind = scope == "scripts" ? "script" : "array";
    auto change = [&](const std::string& name, const std::string& key, const std::string& before,
                      const std::string& after) {
        r.identical = false;
        r.semantic_changes.push_back({scope, name, key, before, after});
    };
    for (auto& [name, x] : a) {
        if (!b.contains(name)) {
            change(name, kind, "present", "absent");
            continue;
        }
        auto& y = b.at(name);
        for (auto& [k, v] : x) {
            if (!y.contains(k))
                change(name, k, v, "<absent>");
            else if (y.at(k) != v)
                change(name, k, v, y.at(k));
        }
        for (auto& [k, v] : y)
            if (!x.contains(k)) change(name, k, "<absent>", v);
    }
    for (auto& [name, y] : b)
        if (!a.contains(name)) change(name, kind, "absent", "present");
}
} // namespace
void compare_scripts(CompareReport& r, const ScriptSnapshot& a, const ScriptSnapshot& b) {
    r.scripts_unchecked.clear();
    compare_fields(r, a, b, "scripts");
}
void compare_script_files(CompareReport& r, const core::Nmo& nmo, const std::filesystem::path& a,
                          const std::filesystem::path& b) {
    if (!std::filesystem::is_regular_file(a) || !std::filesystem::is_regular_file(b)) return;
    try {
        auto left = read_scripts(nmo, a);
        auto right = read_scripts(nmo, b);
        compare_scripts(r, left, right);
    } catch (const std::exception& ex) {
        r.scripts_unchecked = ex.what();
        r.identical = false;
    }
    try {
        auto left = read_arrays(nmo, a);
        auto right = read_arrays(nmo, b);
        compare_fields(r, left, right, "data_arrays");
        r.arrays_unchecked.clear();
    } catch (const std::exception& ex) {
        r.arrays_unchecked = ex.what();
        r.identical = false;
    }
}
} // namespace btk::verify
