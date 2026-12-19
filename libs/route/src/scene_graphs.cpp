#include "scene_graphs.hpp"

#include <cmath>
#include <cstdint>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>

namespace btk::route::detail {
namespace {

using Names = std::set<std::string>;

std::string text(yyjson_val* v) {
    if (!yyjson_is_str(v)) throw std::invalid_argument("expected a string");
    return {yyjson_get_str(v), yyjson_get_len(v)};
}

bool identifier(std::string_view s) {
    return !s.empty() &&
           s.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") ==
               std::string_view::npos;
}

void collect(yyjson_val* v, Names& symbols) {
    std::size_t i, n;
    yyjson_val *k, *item;
    if (yyjson_is_arr(v)) {
        yyjson_arr_foreach(v, i, n, item) collect(item, symbols);
    } else if (yyjson_is_obj(v)) {
        if (auto* sym = yyjson_obj_get(v, "sym")) {
            auto id = text(sym);
            if (!identifier(id) || !symbols.insert(id).second)
                throw std::invalid_argument("invalid or duplicate symbol: " + id);
        }
        yyjson_obj_foreach(v, i, n, k, item) collect(item, symbols);
    }
}

void add_ports(Names& ports, yyjson_val* owner, const char* kind) {
    std::size_t i, n;
    yyjson_val* port;
    yyjson_arr_foreach(yyjson_obj_get(owner, kind), i, n, port) ports.insert(text(yyjson_obj_get(port, "sym")));
}

// In a graph, flow starts at its own inputs or a child's outputs.
void check_flow(yyjson_val* graph) {
    Names starts, ends;
    add_ports(starts, graph, "inputs");
    add_ports(ends, graph, "outputs");
    std::size_t i, n;
    yyjson_val* child;
    yyjson_arr_foreach(yyjson_obj_get(graph, "sub_behaviors"), i, n, child) {
        add_ports(starts, child, "outputs");
        add_ports(ends, child, "inputs");
        if (core::json_str(child, "kind") == "graph") check_flow(child);
    }
    yyjson_val* link;
    yyjson_arr_foreach(yyjson_obj_get(graph, "links"), i, n, link) {
        auto from = text(yyjson_obj_get(link, "from")), to = text(yyjson_obj_get(link, "to"));
        if (!starts.contains(from) || !ends.contains(to))
            throw std::invalid_argument("invalid flow link: " + from + " -> " + to);
    }
}

struct Instance {
    yyjson_mut_doc* doc;
    std::string id;
    Names symbols, used;
    std::map<std::string, yyjson_val*> params;
    std::map<std::string, int> targets;

    yyjson_val* lookup(const std::string& key) {
        if (!params.contains(key)) throw std::invalid_argument("missing binding: " + key);
        used.insert(key);
        return params.at(key);
    }

    std::string expand(std::string value) {
        std::size_t pos = 0;
        while ((pos = value.find("${", pos)) != std::string::npos) {
            const auto end = value.find('}', pos + 2);
            if (end == std::string::npos) throw std::invalid_argument("unfinished binding");
            auto part = text(lookup(value.substr(pos + 2, end - pos - 2)));
            value.replace(pos, end - pos + 1, part);
            pos += part.size();
        }
        if (value.find('\0') != std::string::npos) throw std::invalid_argument("embedded NUL in graph text");
        return value;
    }

    yyjson_mut_val* copy(yyjson_val* v, std::string_view field = {}, bool component = false) {
        std::size_t i, n;
        yyjson_val *key, *item;
        if (yyjson_is_obj(v) && yyjson_obj_get(v, "$bind")) {
            if (yyjson_obj_size(v) != 1) throw std::invalid_argument("binding must occupy the entire value");
            auto name = text(yyjson_obj_get(v, "$bind"));
            v = lookup(name);
            bool valid = false;
            if (field == "float" || (field == "vec3" && component))
                valid = yyjson_is_num(v) && std::isfinite(yyjson_get_num(v));
            if (field == "vec3" && !component && yyjson_is_arr(v) && yyjson_arr_size(v) == 3) {
                valid = true;
                yyjson_arr_foreach(v, i, n, item) valid &=
                    yyjson_is_num(item) && std::isfinite(yyjson_get_num(item));
            }
            if (field == "bool") valid = yyjson_is_bool(v);
            if (field == "int")
                valid = yyjson_is_int(v) && yyjson_get_num(v) >= INT32_MIN && yyjson_get_num(v) <= INT32_MAX;
            if (field == "delay") valid = yyjson_is_uint(v) && yyjson_get_uint(v) <= UINT32_MAX;
            if (!valid) throw std::invalid_argument("invalid " + std::string(field) + " binding: " + name);
            return yyjson_val_mut_copy(doc, v);
        }
        if (field == "delay" && (!yyjson_is_uint(v) || yyjson_get_uint(v) > UINT32_MAX))
            throw std::invalid_argument("invalid link delay");
        if (field == "vec3" && (component ? !yyjson_is_num(v) : yyjson_arr_size(v) != 3))
            throw std::invalid_argument("expected 3 numeric coordinates");
        if (yyjson_is_arr(v)) {
            auto* arr = yyjson_mut_arr(doc);
            yyjson_arr_foreach(v, i, n, item) yyjson_mut_arr_append(arr, copy(item, field, true));
            return arr;
        }
        if (yyjson_is_obj(v)) {
            auto* obj = yyjson_mut_obj(doc);
            yyjson_obj_foreach(v, i, n, key, item) {
                auto k = text(key);
                yyjson_mut_obj_add(obj, yyjson_val_mut_copy(doc, key), copy(item, k));
            }
            if (core::json_str(v, "class") == "CK3dObject") {
                auto* name = yyjson_mut_get_str(yyjson_mut_obj_get(obj, "name"));
                if (!name || targets[name] != 1)
                    throw std::invalid_argument("missing or ambiguous scene target: " +
                                                std::string(name ? name : ""));
            }
            return obj;
        }
        if (field == "sym" || field == "source" || field == "destinations" || field == "from" ||
            field == "to") {
            auto ref = text(v);
            if (!symbols.contains(ref)) throw std::invalid_argument("unresolved symbol: " + ref);
            return yyjson_mut_strcpy(doc, (id + "_" + ref).c_str());
        }
        if (field == "name" || field == "message" || field == "string")
            return yyjson_mut_strcpy(doc, expand(text(v)).c_str());
        return yyjson_val_mut_copy(doc, v);
    }
};

} // namespace

yyjson_mut_val* instantiate_graph(yyjson_mut_doc* doc, yyjson_val* graph, yyjson_val* instance,
                                  yyjson_val* scenes) {
    Instance state{doc, text(yyjson_obj_get(instance, "id")), {}, {}, {}, {}};
    if (!identifier(state.id) || core::json_str(graph, "kind") != "graph")
        throw std::invalid_argument("expected a graph template and an alphanumeric instance id");
    auto* params = yyjson_obj_get(instance, "bindings");
    if (params && !yyjson_is_obj(params)) throw std::invalid_argument("expected bindings object");
    std::size_t i, n, j, m;
    yyjson_val *key, *value, *scene, *obj;
    Names fields{"id", "template", "bindings"};
    yyjson_obj_foreach(instance, i, n, key, value) {
        if (!fields.erase(text(key)))
            throw std::invalid_argument("unknown or repeated instance field: " + text(key));
    }
    yyjson_obj_foreach(params, i, n, key, value) {
        auto k = text(key);
        if (!identifier(k) || !state.params.emplace(k, value).second)
            throw std::invalid_argument("invalid or duplicate binding: " + k);
    }
    yyjson_arr_foreach(scenes, i, n, scene) {
        yyjson_arr_foreach(yyjson_obj_get(scene, "objects"), j, m,
                           obj) if (auto name =
                                        core::json_str(obj, "name"))++ state.targets[std::string(*name)];
    }
    if (!core::json_str(graph, "sym")) throw std::invalid_argument("missing graph symbol");
    collect(graph, state.symbols);
    check_flow(graph);
    auto* result = state.copy(graph);
    for (const auto& [name, _] : state.params)
        if (!state.used.contains(name)) throw std::invalid_argument("unused binding: " + name);
    return result;
}

} // namespace btk::route::detail
