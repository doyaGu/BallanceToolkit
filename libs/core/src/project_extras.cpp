#include "btk/core/embedded_assets.hpp"
#include "btk/core/bridge.hpp"
#include "btk/core/machine.hpp"
#include "btk/core/puzzle.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/nmo.hpp"
#include "btk/core/project.hpp"
#include "btk/core/types.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace btk::core::detail {

namespace {

constexpr int kStartActivateReset = 0x0001 | 0x0040;
constexpr int kScriptTopmostFlags = 0x0002 | 0x4000;
constexpr const char* kGuidNull = "{00000000-00000000}";

std::string normalize_guid(std::string_view raw) {
    std::string s(raw);
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) s.erase(s.begin());
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) s.pop_back();
    if (s.empty()) return kGuidNull;
    for (char& ch : s) ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    if (s.front() != '{') s.insert(s.begin(), '{');
    if (s.back() != '}') s.push_back('}');
    return s;
}

bool is_null_guid(std::string_view raw) {
    return normalize_guid(raw) == kGuidNull;
}

std::string format_vec3(const Vec3d& v) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "%.4f,%.4f,%.4f", v.x, v.y, v.z);
    return buf;
}

std::string format_f1(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.1f", v);
    return buf;
}

std::string format_f4(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.4f", v);
    return buf;
}

std::string format_num_clean(double v) {
    std::ostringstream oss;
    oss << v;
    return oss.str();
}

std::string bytes_to_hex(const uint8_t* data, std::size_t len) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out;
    out.reserve(len * 2);
    for (std::size_t i = 0; i < len; ++i) {
        out.push_back(kHex[(data[i] >> 4) & 0xfu]);
        out.push_back(kHex[data[i] & 0xfu]);
    }
    return out;
}

std::string pack_le_u32(uint32_t v) {
    uint8_t b[4] = {
        static_cast<uint8_t>(v & 0xffu),
        static_cast<uint8_t>((v >> 8) & 0xffu),
        static_cast<uint8_t>((v >> 16) & 0xffu),
        static_cast<uint8_t>((v >> 24) & 0xffu),
    };
    return bytes_to_hex(b, 4);
}

std::string pack_le_i32(int32_t v) {
    return pack_le_u32(static_cast<uint32_t>(v));
}

std::string pack_le_f32_one(double d, const char* field_name) {
    if (!std::isfinite(d)) {
        throw std::invalid_argument(std::string("parameter '") + field_name + "' must be finite");
    }
    const float f = static_cast<float>(d);
    uint32_t bits = 0;
    std::memcpy(&bits, &f, 4);
    return pack_le_u32(bits);
}

std::string pack_le_f32_seq(yyjson_val* arr, std::size_t count, const char* field_name) {
    if (!arr || !yyjson_is_arr(arr) || yyjson_arr_size(arr) != count) {
        throw std::invalid_argument(
            std::string("parameter '") + field_name + "' expects a list of " +
            std::to_string(count) + " finite numbers");
    }
    std::string out;
    out.reserve(count * 8);
    for (std::size_t i = 0; i < count; ++i) {
        yyjson_val* el = yyjson_arr_get(arr, i);
        if (!el || !yyjson_is_num(el)) {
            throw std::invalid_argument(
                std::string("parameter '") + field_name + "' expects finite numbers");
        }
        out += pack_le_f32_one(yyjson_get_num(el), field_name);
    }
    return out;
}

std::string trim_ws(std::string_view sv) {
    while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.front()))) sv.remove_prefix(1);
    while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.back()))) sv.remove_suffix(1);
    return std::string(sv);
}

Vec3d parse_vec3(yyjson_val* arr, const char* label) {
    if (!arr || !yyjson_is_arr(arr) || yyjson_arr_size(arr) != 3) {
        throw std::invalid_argument(std::string(label) + " must be a 3-element vector");
    }
    auto get_d = [&](std::size_t i) {
        yyjson_val* el = yyjson_arr_get(arr, i);
        if (!el || !yyjson_is_num(el)) {
            throw std::invalid_argument(std::string(label) + " must be a 3-element vector");
        }
        return yyjson_get_num(el);
    };
    return {get_d(0), get_d(1), get_d(2)};
}

std::string read_file_str(const std::filesystem::path& p) {
    std::ifstream in(p, std::ios::binary);
    if (!in) throw std::runtime_error("Cannot open file: " + p.string());
    std::ostringstream oss;
    oss << in.rdbuf();
    return oss.str();
}

struct AnchorIndex {
    std::map<std::pair<std::string, std::string>, std::vector<uint32_t>> by_cls_name;
    std::map<uint32_t, uint32_t> mesh_by_entity;

    static AnchorIndex build(const std::filesystem::path& nmo_path, const Nmo& nmo, bool need_meshes) {
        AnchorIndex idx;
        for (const auto& obj : nmo.object_list(nmo_path)) {
            idx.by_cls_name[{obj.class_name, obj.name}].push_back(obj.id);
        }
        if (need_meshes) {
            for (const auto& doc : nmo.objects(nmo_path, "CK3dEntity")) {
                yyjson_val* root = doc.root();
                const auto eid = static_cast<uint32_t>(json_int(root, "id").value_or(0));
                if (yyjson_val* fields = yyjson_obj_get(root, "fields"); fields && yyjson_is_arr(fields)) {
                    std::size_t fi = 0, fm = 0;
                    yyjson_val* fv = nullptr;
                    yyjson_arr_foreach(fields, fi, fm, fv) {
                        if (json_str(fv, "name").value_or("") == "current_mesh") {
                            if (yyjson_val* val = yyjson_obj_get(fv, "value")) {
                                const auto mid = static_cast<uint32_t>(
                                    yyjson_is_int(val) ? yyjson_get_sint(val)
                                    : yyjson_is_uint(val) ? static_cast<int64_t>(yyjson_get_uint(val))
                                    : yyjson_is_str(val) ? std::stoll(yyjson_get_str(val))
                                    : 0);
                                if (mid != 0) idx.mesh_by_entity[eid] = mid;
                            }
                            break;
                        }
                    }
                }
            }
        }
        return idx;
    }

    uint32_t resolve(yyjson_val* anchor) const {
        if (!anchor || yyjson_is_null(anchor)) return 0;
        if (!yyjson_is_obj(anchor)) throw std::invalid_argument("object anchor must be an object or null");
        if (yyjson_val* of_ent = yyjson_obj_get(anchor, "of_entity")) {
            const uint32_t eid = resolve(of_ent);
            auto it = mesh_by_entity.find(eid);
            if (it == mesh_by_entity.end() || it->second == 0) {
                throw std::runtime_error("entity #" + std::to_string(eid) + " has no current_mesh");
            }
            return it->second;
        }
        const std::string cls(json_str(anchor, "class").value_or(""));
        const std::string name(json_str(anchor, "name").value_or(""));
        const int64_t occ = json_int(anchor, "occurrence").value_or(0);
        auto it = by_cls_name.find({cls, name});
        if (it == by_cls_name.end() || occ < 0 || static_cast<std::size_t>(occ) >= it->second.size()) {
            throw std::runtime_error("cannot rebind anchor (" + cls + ", " + name + ") occurrence " + std::to_string(occ));
        }
        return it->second[static_cast<std::size_t>(occ)];
    }
};

struct HandleRef {
    int op_idx = -1; // 0-based index into ops array; < 0 means numeric object id
    std::string handle;
    uint32_t numeric_id = 0;
};

void add_ref_fields(yyjson_mut_doc* doc, yyjson_mut_val* obj, const char* key, const HandleRef& ref) {
    if (ref.op_idx < 0) {
        std::string k = std::string(key) + "_id";
        yyjson_mut_obj_add(obj, yyjson_mut_strcpy(doc, k.c_str()), yyjson_mut_uint(doc, ref.numeric_id));
    } else {
        std::string ko = std::string(key) + "_operation";
        std::string kh = std::string(key) + "_handle";
        yyjson_mut_obj_add(obj, yyjson_mut_strcpy(doc, ko.c_str()), yyjson_mut_int(doc, ref.op_idx + 1));
        yyjson_mut_obj_add(obj, yyjson_mut_strcpy(doc, kh.c_str()), yyjson_mut_strcpy(doc, ref.handle.c_str()));
    }
}

std::string json_scalar_value_string(yyjson_val* v) {
    if (!v || yyjson_is_null(v)) return "";
    if (yyjson_is_bool(v)) return yyjson_get_bool(v) ? "true" : "false";
    if (yyjson_is_str(v)) return std::string(yyjson_get_str(v), yyjson_get_len(v));
    if (yyjson_is_int(v)) return std::to_string(yyjson_get_sint(v));
    if (yyjson_is_uint(v)) return std::to_string(yyjson_get_uint(v));
    if (yyjson_is_real(v)) {
        std::ostringstream oss;
        oss << yyjson_get_real(v);
        return oss.str();
    }
    if (yyjson_is_arr(v)) {
        std::ostringstream oss;
        std::size_t i = 0, m = 0;
        yyjson_val* item = nullptr;
        yyjson_arr_foreach(v, i, m, item) {
            if (i > 0) oss << ",";
            oss << json_scalar_value_string(item);
        }
        return oss.str();
    }
    return "";
}

// ---------------------------------------------------------------------------
// 1. Declarative scripts.json attachment (shuttle, waypoints, bob, rotate)
// ---------------------------------------------------------------------------

struct ScriptLeg {
    Vec3d start{};
    Vec3d end{};
    double ms = 0.0;
    double dwell_ms = 0.0;
};

std::string lookup_bb_guid(yyjson_val* rules_root, const char* bb_name) {
    yyjson_val* bbs = yyjson_obj_get(rules_root, "building_blocks");
    yyjson_val* entry = bbs ? yyjson_obj_get(bbs, bb_name) : nullptr;
    auto g = json_str(entry, "guid");
    if (!g.has_value()) throw std::runtime_error(std::string("Missing BB GUID in script_rules: ") + bb_name);
    return normalize_guid(*g);
}

std::string lookup_op_guid(yyjson_val* rules_root, const char* op_name) {
    yyjson_val* ops = yyjson_obj_get(rules_root, "parameter_operations");
    auto g = json_str(ops, op_name);
    if (!g.has_value()) throw std::runtime_error(std::string("Missing op GUID in script_rules: ") + op_name);
    return normalize_guid(*g);
}

std::string lookup_type_guid(yyjson_val* rules_root, const char* type_name) {
    yyjson_val* types = yyjson_obj_get(rules_root, "parameter_types");
    auto g = json_str(types, type_name);
    if (!g.has_value()) throw std::runtime_error(std::string("Missing type GUID in script_rules: ") + type_name);
    return normalize_guid(*g);
}

std::string default_script_name(yyjson_val* spec) {
    const std::string kind(json_str(spec, "kind").value_or(""));
    if (auto sn = json_str(spec, "script_name"); sn.has_value() && !sn->empty()) {
        return std::string(*sn);
    }
    if (kind == "physics_elevator") {
        if (auto p = json_str(spec, "platform"); p && !p->empty()) return std::string(*p);
        if (auto p = json_str(spec, "platform_name"); p && !p->empty()) return std::string(*p);
        if (auto p = json_str(spec, "id"); p && !p->empty()) return std::string(*p);
        return "Elevator";
    }
    const std::string target(json_str(spec, "target").value_or(""));
    if (kind == "shuttle") return target + " Shuttle";
    if (kind == "waypoints") return target + " Waypoints";
    if (kind == "bob") return target + " Bob";
    if (kind == "rotate") return target + " Rotate";
    if (auto id = json_str(spec, "id"); id && !id->empty()) return std::string(*id);
    return !target.empty() ? target : kind;
}

uint32_t resolve_script_target(
    const std::map<std::string, uint32_t>& by_name,
    const std::string& name,
    const char* label = "target") {
    auto it = by_name.find(name);
    if (it == by_name.end()) {
        throw std::runtime_error(std::string(label) + " object '" + name + "' not found in packed level");
    }
    return it->second;
}

std::vector<ScriptLeg> build_shuttle_legs(yyjson_val* spec) {
    if (yyjson_val* legs = yyjson_obj_get(spec, "legs"); legs && yyjson_is_arr(legs) && yyjson_arr_size(legs) > 0) {
        std::vector<ScriptLeg> out;
        std::size_t i = 0, m = 0;
        yyjson_val* item = nullptr;
        yyjson_arr_foreach(legs, i, m, item) {
            const double ms = json_num(item, "ms").value_or(0.0);
            if (ms <= 0.0) throw std::invalid_argument("shuttle leg ms must be positive");
            out.push_back({
                parse_vec3(yyjson_obj_get(item, "start"), "leg.start"),
                parse_vec3(yyjson_obj_get(item, "end"), "leg.end"),
                ms,
                json_num(item, "dwell_ms").value_or(0.0),
            });
        }
        return out;
    }
    const Vec3d a0 = parse_vec3(yyjson_obj_get(spec, "start"), "start");
    const Vec3d st = parse_vec3(yyjson_obj_get(spec, "station"), "station");
    const Vec3d b0 = parse_vec3(yyjson_obj_get(spec, "end"), "end");
    const double cruise = json_num(spec, "cruise_speed").value_or(28.0);
    const double accel = json_num(spec, "accel_dist").value_or(18.0);
    const double st_dwell = json_num(spec, "station_dwell_ms").value_or(3200.0);
    const double end_dwell = json_num(spec, "end_dwell_ms").value_or(1600.0);
    if (cruise <= 0.0) throw std::invalid_argument("shuttle cruise_speed must be positive");
    if (accel < 0.0) throw std::invalid_argument("shuttle accel_dist must be non-negative");

    std::vector<ScriptLeg> out;
    auto seg = [&](Vec3d a, Vec3d b, double dwell) {
        const double d = v_len(v_sub(b, a));
        if (d < 1e-3) return;
        const double ramp = std::min(accel, d * 0.30);
        const Vec3d p_acc = v_lerp(a, b, ramp / d);
        const Vec3d p_brk = v_lerp(a, b, (d - ramp) / d);
        const double mid_d = std::max(0.0, d - 2.0 * ramp);
        const double ramp_ms = std::max(400.0, (ramp / (cruise * 0.45)) * 1000.0);
        const double cruise_ms = std::max(300.0, (mid_d / cruise) * 1000.0);
        out.push_back({a, p_acc, ramp_ms, 0.0});
        if (mid_d > 1.0) {
            out.push_back({p_acc, p_brk, cruise_ms, 0.0});
            out.push_back({p_brk, b, ramp_ms, dwell});
        } else {
            out.push_back({p_acc, b, ramp_ms, dwell});
        }
    };
    seg(a0, st, st_dwell);
    seg(st, b0, end_dwell);
    seg(b0, st, st_dwell);
    seg(st, a0, end_dwell);
    return out;
}

std::vector<ScriptLeg> build_bob_legs(yyjson_val* spec) {
    yyjson_val* cv = yyjson_obj_get(spec, "center");
    if (!cv) cv = yyjson_obj_get(spec, "origin");
    const Vec3d center = parse_vec3(cv, "center");
    Vec3d axis{0.0, 1.0, 0.0};
    if (yyjson_val* av = yyjson_obj_get(spec, "axis")) axis = parse_vec3(av, "axis");
    const double alen = v_len(axis);
    if (alen < 1e-6) throw std::invalid_argument("bob axis must be non-zero");
    axis = {axis.x / alen, axis.y / alen, axis.z / alen};
    const double amp = json_num(spec, "amplitude").value_or(1.5);
    const double period = json_num(spec, "period_ms").value_or(4000.0);
    if (period <= 0.0) throw std::invalid_argument("bob period_ms must be positive");
    int segs = std::max(4, static_cast<int>(json_int(spec, "segments").value_or(8)));
    if (segs % 2 != 0) ++segs;
    const int half = segs / 2;
    const double dwell = json_num(spec, "dwell_ms").value_or(0.0);
    constexpr double kTwoPi = 6.28318530717958647692;
    std::vector<ScriptLeg> out;
    const double step_ms = period / static_cast<double>(segs);
    for (int i = 0; i < segs; ++i) {
        const double s0 = std::sin(kTwoPi * static_cast<double>(i) / static_cast<double>(segs)) * amp;
        const double s1 = std::sin(kTwoPi * static_cast<double>(i + 1) / static_cast<double>(segs)) * amp;
        Vec3d p0{center.x + axis.x * s0, center.y + axis.y * s0, center.z + axis.z * s0};
        Vec3d p1{center.x + axis.x * s1, center.y + axis.y * s1, center.z + axis.z * s1};
        const double leg_dwell =
            (dwell > 0.0 && ((i + 1) == half / 2 || (i + 1) == half + half / 2)) ? dwell : 0.0;
        out.push_back({p0, p1, step_ms, leg_dwell});
    }
    return out;
}

std::vector<ScriptLeg> build_waypoint_legs(yyjson_val* spec) {
    std::vector<ScriptLeg> out;
    if (yyjson_val* legs = yyjson_obj_get(spec, "legs"); legs && !yyjson_is_null(legs)) {
        if (!yyjson_is_arr(legs) || yyjson_arr_size(legs) == 0) {
            throw std::invalid_argument("waypoints legs must be a non-empty list");
        }
        std::size_t i = 0, m = 0;
        yyjson_val* item = nullptr;
        yyjson_arr_foreach(legs, i, m, item) {
            if (!yyjson_is_obj(item)) {
                throw std::invalid_argument("waypoints leg must be an object");
            }
            const double ms = json_num(item, "ms").value_or(0.0);
            if (ms <= 0.0) throw std::invalid_argument("waypoints leg ms must be positive");
            out.push_back({
                parse_vec3(yyjson_obj_get(item, "start"), "leg.start"),
                parse_vec3(yyjson_obj_get(item, "end"), "leg.end"),
                ms,
                json_num(item, "dwell_ms").value_or(0.0),
            });
        }
        return out;
    }
    yyjson_val* pts = yyjson_obj_get(spec, "points");
    if (!pts || !yyjson_is_arr(pts) || yyjson_arr_size(pts) < 2) {
        throw std::invalid_argument("waypoints requires either legs or at least 2 points");
    }
    const double speed = json_num(spec, "speed").value_or(15.0);
    if (speed <= 0.0) throw std::invalid_argument("waypoints speed must be positive");
    const std::optional<double> leg_ms_override = json_num(spec, "leg_ms");
    if (leg_ms_override.has_value() && *leg_ms_override <= 0.0) {
        throw std::invalid_argument("waypoints leg_ms must be positive");
    }
    const double dwell = json_num(spec, "dwell_ms").value_or(0.0);
    const bool closed = json_bool(spec, "closed").value_or(true);
    const bool ping_pong = json_bool(spec, "ping_pong").value_or(false);

    std::vector<Vec3d> sequence;
    std::size_t i = 0, m = 0;
    yyjson_val* pv = nullptr;
    yyjson_arr_foreach(pts, i, m, pv) sequence.push_back(parse_vec3(pv, "points[]"));

    if (ping_pong && sequence.size() >= 2) {
        for (std::size_t k = sequence.size() - 1; k-- > 0;) {
            sequence.push_back(sequence[k]);
        }
    } else if (closed && v_len(v_sub(sequence.back(), sequence.front())) > 1e-3) {
        sequence.push_back(sequence.front());
    }

    for (std::size_t k = 0; k + 1 < sequence.size(); ++k) {
        const Vec3d a = sequence[k];
        const Vec3d b = sequence[k + 1];
        const double d = v_len(v_sub(b, a));
        if (d <= 1e-6) continue;
        const double ms = leg_ms_override.has_value()
            ? *leg_ms_override
            : std::max(100.0, (d / speed) * 1000.0);
        out.push_back({a, b, ms, dwell > 0.0 ? dwell : 0.0});
    }
    if (out.empty()) {
        throw std::invalid_argument("waypoints points produced no non-zero movement legs");
    }
    return out;
}

struct LatchSensor {
    std::string body;
    std::string socket;
    double radius = 0.0;
};

struct LatchMove {
    std::string target;
    Vec3d from{};
    Vec3d to{};
    std::string solid = "never";
};

struct LatchSchedule {
    std::string id;
    std::string script_name;
    int sector = 1;
    std::string mode = "all";
    std::vector<LatchSensor> sensors;
    std::vector<LatchMove> moves;
    double duration_ms = 1000.0;
};

LatchSchedule parse_latch_schedule(yyjson_val* spec) {
    static constexpr const char* kAllowed[] = {
        "kind", "id", "script_name", "mode", "sensors", "moves", "duration_ms", "sector",
    };
    std::size_t ki = 0, km = 0;
    yyjson_val* k = nullptr;
    yyjson_val* v = nullptr;
    yyjson_obj_foreach(spec, ki, km, k, v) {
        std::string_view ks(yyjson_get_str(k), yyjson_get_len(k));
        bool ok = false;
        for (const char* a : kAllowed) {
            if (ks == a) { ok = true; break; }
        }
        if (!ok) throw std::invalid_argument("latch unknown field: " + std::string(ks));
    }
    auto id_opt = json_str(spec, "id");
    if (!id_opt || trim_ws(*id_opt).empty()) {
        throw std::invalid_argument("latch needs a non-empty id");
    }
    LatchSchedule out;
    out.id = std::string(*id_opt);
    out.script_name = default_script_name(spec);
    out.mode = std::string(json_str(spec, "mode").value_or("all"));
    if (out.mode != "any" && out.mode != "all" && out.mode != "sequence" && out.mode != "collect") {
        throw std::invalid_argument("latch mode must be any, all, sequence or collect");
    }
    const std::size_t limit = (out.mode == "collect") ? 5 : 32;
    yyjson_val* sensors_v = yyjson_obj_get(spec, "sensors");
    if (!sensors_v || !yyjson_is_arr(sensors_v) ||
        yyjson_arr_size(sensors_v) < 1 || yyjson_arr_size(sensors_v) > limit) {
        throw std::invalid_argument("latch " + out.mode + " requires 1.." + std::to_string(limit) + " sensors");
    }
    const int64_t sec = json_int(spec, "sector").value_or(1);
    if (sec < 1) throw std::invalid_argument("Invalid latch sector");
    out.sector = static_cast<int>(sec);

    std::size_t si = 0, sm = 0;
    yyjson_val* sv = nullptr;
    yyjson_arr_foreach(sensors_v, si, sm, sv) {
        if (!yyjson_is_obj(sv) || yyjson_obj_size(sv) != 3) {
            throw std::invalid_argument("Each latch sensor requires body, socket and radius");
        }
        auto body = json_str(sv, "body");
        auto socket = json_str(sv, "socket");
        auto rad = json_num(sv, "radius");
        if (!body || body->empty() || !socket || socket->empty() || !rad || !std::isfinite(*rad) ||
            *body == *socket || *rad <= 0.0) {
            throw std::invalid_argument("Sensor needs distinct entities and a positive radius");
        }
        out.sensors.push_back({std::string(*body), std::string(*socket), *rad});
    }

    yyjson_val* moves_v = yyjson_obj_get(spec, "moves");
    if (!moves_v || !yyjson_is_arr(moves_v) || yyjson_arr_size(moves_v) == 0) {
        throw std::invalid_argument("A latch needs at least one move");
    }
    std::set<std::string> seen;
    std::size_t mi = 0, mm = 0;
    yyjson_val* mv = nullptr;
    yyjson_arr_foreach(moves_v, mi, mm, mv) {
        if (!yyjson_is_obj(mv)) throw std::invalid_argument("latch move must be an object");
        std::size_t mki = 0, mkm = 0;
        yyjson_val* mk = nullptr;
        yyjson_val* mval = nullptr;
        yyjson_obj_foreach(mv, mki, mkm, mk, mval) {
            std::string_view ks(yyjson_get_str(mk), yyjson_get_len(mk));
            if (ks != "target" && ks != "from" && ks != "to" && ks != "solid") {
                throw std::invalid_argument("Moves accept target, from, to, solid");
            }
        }
        auto tgt = json_str(mv, "target");
        if (!tgt || tgt->empty() || seen.count(std::string(*tgt)) > 0) {
            throw std::invalid_argument("Latch targets must be unique non-empty names");
        }
        seen.insert(std::string(*tgt));
        std::string solid(json_str(mv, "solid").value_or("never"));
        if (solid != "never" && solid != "before" && solid != "after") {
            throw std::invalid_argument("solid must be before, after or never");
        }
        out.moves.push_back({
            std::string(*tgt),
            parse_vec3(yyjson_obj_get(mv, "from"), "from"),
            parse_vec3(yyjson_obj_get(mv, "to"), "to"),
            std::move(solid),
        });
    }

    out.duration_ms = json_num(spec, "duration_ms").value_or(1000.0);
    if (!std::isfinite(out.duration_ms) || out.duration_ms <= 0.0) {
        throw std::invalid_argument("duration_ms must be positive");
    }
    return out;
}

struct ElevatorParams {
    double rise = 10.0;
    double mass = 100.0;
    double friction = 0.8;
    double elasticity = 0.0;
    double linear_damping = 8.0;
    double rot_damping = 8.0;
    double up_force = 60.0;
    double bottom_dwell_ms = 2000.0;
    double ascent_ms = 0.0;
    double top_dwell_ms = 2500.0;
    double up_hold_ms = 0.0;
    double descent_ms = 0.0;
    double initial_delay_ms = 0.0;
};

ElevatorParams compute_elevator_params(yyjson_val* spec, yyjson_val* defaults) {
    ElevatorParams p;
    p.rise = json_num(spec, "rise").value_or(0.0);
    if (!std::isfinite(p.rise) || p.rise <= 0.0) {
        throw std::invalid_argument("physics_elevator rise must be positive");
    }
    const double def_mass = json_num(defaults, "platform_mass").value_or(100.0);
    p.mass = json_num(spec, "mass").value_or(def_mass);
    if (!std::isfinite(p.mass) || p.mass <= 0.0) {
        throw std::invalid_argument("physics_elevator mass must be positive");
    }
    const double def_up_force = json_num(defaults, "up_force").value_or(60.0);
    p.up_force = json_num(spec, "up_force").value_or(def_up_force * (p.mass / def_mass));
    p.friction = json_num(spec, "friction").value_or(json_num(defaults, "platform_friction").value_or(0.8));
    p.elasticity = json_num(spec, "elasticity").value_or(json_num(defaults, "platform_elasticity").value_or(0.0));
    p.linear_damping = json_num(spec, "linear_damping").value_or(json_num(defaults, "linear_damping").value_or(8.0));
    p.rot_damping = json_num(spec, "rot_damping").value_or(json_num(defaults, "rot_damping").value_or(8.0));
    p.bottom_dwell_ms = json_num(spec, "bottom_dwell_ms").value_or(json_num(defaults, "bottom_dwell_ms").value_or(2000.0));
    p.top_dwell_ms = json_num(spec, "top_dwell_ms").value_or(json_num(defaults, "top_dwell_ms").value_or(2500.0));
    const double nom_asc = json_num(defaults, "nominal_ascent_speed").value_or(4.4);
    const double nom_dsc = json_num(defaults, "nominal_descent_speed").value_or(4.8);
    p.ascent_ms = json_num(spec, "ascent_ms").value_or(std::max(600.0, (p.rise / nom_asc) * 1000.0 + 400.0));
    p.descent_ms = json_num(spec, "descent_ms").value_or(std::max(600.0, (p.rise / nom_dsc) * 1000.0 + 400.0));
    p.up_hold_ms = p.ascent_ms + p.top_dwell_ms;
    p.initial_delay_ms = json_num(spec, "initial_delay_ms").value_or(json_num(defaults, "initial_delay_ms").value_or(0.0));
    return p;
}

void attach_scripts_file(
    const std::filesystem::path& nmo_in,
    const std::filesystem::path& nmo_out,
    yyjson_val* scripts_root,
    const std::filesystem::path& stage_dir,
    const Nmo& nmo) {
    yyjson_val* entries = yyjson_obj_get(scripts_root, "scripts");
    if (!entries || !yyjson_is_arr(entries) || yyjson_arr_size(entries) == 0) {
        if (nmo_in != nmo_out) std::filesystem::copy_file(nmo_in, nmo_out, std::filesystem::copy_options::overwrite_existing);
        return;
    }

    auto rules_text = load_asset_text("specs/script_rules.json");
    if (!rules_text) throw std::runtime_error("Embedded specs/script_rules.json unavailable");
    auto rules_doc = JsonDoc::parse(*rules_text);

    std::set<std::string> seen_script_names, puzzles, required_puzzles;
    std::set<std::string> mesh_targets;
    {
        std::size_t si = 0, sm = 0;
        yyjson_val* entry = nullptr;
        yyjson_arr_foreach(entries, si, sm, entry) {
            if (!yyjson_is_obj(entry)) continue;
            const std::string sname = default_script_name(entry);
            if (!seen_script_names.insert(sname).second) {
                throw std::invalid_argument("duplicate script_name '" + sname + "' in scripts.json");
            }
            const std::string kind(json_str(entry, "kind").value_or(""));
            if (kind == "machine") {
                auto machine = Machine::parse(entry);
                if (!machine.unlock.empty()) required_puzzles.insert(machine.unlock);
                for (auto& part : machine.bodies) mesh_targets.insert(part.name);
            } else if (kind == "puzzle") {
                puzzles.insert(sname);
            } else if (kind == "borrow_bridge") {
                auto p = BridgeProgram::parse(entry);
                mesh_targets.insert({p.deck,p.gate,p.weight});
            } else if (kind == "latch") {
                const auto sched = parse_latch_schedule(entry);
                for (const auto& mv : sched.moves) {
                    if (mv.solid == "before" || mv.solid == "after") {
                        mesh_targets.insert(mv.target);
                    }
                }
            } else if (kind == "physics_elevator") {
                if (auto p = json_str(entry, "platform"); p && !p->empty()) mesh_targets.insert(std::string(*p));
                else if (auto p2 = json_str(entry, "platform_name"); p2 && !p2->empty()) mesh_targets.insert(std::string(*p2));
                if (auto a = json_str(entry, "anchor"); a && !a->empty()) mesh_targets.insert(std::string(*a));
            }
        }
    }

    for (const auto& id : required_puzzles)
        if (!puzzles.contains(id)) throw std::invalid_argument("unknown puzzle " + id);
    const std::string dispatcher(json_str(scripts_root, "dispatcher_name").value_or("Script_Dispatcher"));
    const auto step0 = stage_dir / "scripts_step0.nmo";
    const auto step1 = stage_dir / "scripts_step1.nmo";
    const auto step2 = stage_dir / "scripts_step2.nmo";
    (void)nmo.run({"object", "create", "--class", "CKBeObject", "--name", dispatcher, nmo_in.string(), "-o", step0.string()});
    (void)nmo.run({"object", "set-field", "--name", dispatcher, "has_single_activity", "true", step0.string(), "-o", step1.string()});
    (void)nmo.run({"object", "set-field", "--name", dispatcher, "single_activity_flags", std::to_string(kStartActivateReset), step1.string(), "-o", step2.string()});

    uint32_t dispatcher_id = 0;
    std::map<std::string, uint32_t> by_name;
    for (const auto& o : nmo.object_list(step2)) {
        if (o.class_name == "CKBeObject" && o.name == dispatcher) dispatcher_id = o.id;
        if (o.class_name == "CK3dObject" && !o.name.empty()) by_name[o.name] = o.id;
    }
    if (dispatcher_id == 0) throw std::runtime_error("Failed to create script dispatcher " + dispatcher);

    std::map<std::string, uint32_t> meshes_by_obj;
    if (!mesh_targets.empty()) {
        for (const auto& doc : nmo.objects(step2, "CK3dObject")) {
            yyjson_val* root = doc.root();
            const auto name_opt = json_str(root, "name");
            if (!name_opt || name_opt->empty()) continue;
            if (yyjson_val* fields = yyjson_obj_get(root, "fields"); fields && yyjson_is_arr(fields)) {
                std::size_t fi = 0, fm = 0;
                yyjson_val* fv = nullptr;
                yyjson_arr_foreach(fields, fi, fm, fv) {
                    if (json_str(fv, "name").value_or("") == "current_mesh") {
                        if (yyjson_val* val = yyjson_obj_get(fv, "value")) {
                            const auto mid = static_cast<uint32_t>(
                                yyjson_is_int(val) ? yyjson_get_sint(val)
                                : yyjson_is_uint(val) ? static_cast<int64_t>(yyjson_get_uint(val))
                                : yyjson_is_str(val) ? std::stoll(yyjson_get_str(val))
                                : 0);
                            if (mid != 0) meshes_by_obj[std::string(*name_opt)] = mid;
                        }
                        break;
                    }
                }
            }
        }
    }

    JsonMutDoc pdoc;
    yyjson_mut_val* proot = yyjson_mut_obj(pdoc.get());
    yyjson_mut_doc_set_root(pdoc.get(), proot);
    yyjson_mut_obj_add_int(pdoc.get(), proot, "version", 2);
    auto s2s = step2.string();
    auto nos = nmo_out.string();
    yyjson_mut_obj_add_strcpy(pdoc.get(), proot, "input", s2s.c_str());
    yyjson_mut_obj_add_strcpy(pdoc.get(), proot, "output", nos.c_str());
    yyjson_mut_val* ops = yyjson_mut_arr(pdoc.get());

    int op_count = 0;
    auto push_op = [&](yyjson_mut_val* op) -> int {
        yyjson_mut_arr_append(ops, op);
        return op_count++;
    };
    auto add_graph = [&](uint32_t owner_id, const std::string& name) -> HandleRef {
        yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), op, "op", "add_graph");
        yyjson_mut_obj_add_uint(pdoc.get(), op, "behavior_id", owner_id);
        yyjson_mut_obj_add_strcpy(pdoc.get(), op, "name", name.c_str());
        return HandleRef{push_op(op), "node", 0};
    };
    auto set_script_activity = [&](const HandleRef& beh, int activity_flags = kStartActivateReset) {
        yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), op, "op", "set_attributes");
        add_ref_fields(pdoc.get(), op, "target", beh);
        yyjson_mut_obj_add_str(pdoc.get(), op, "kind", "behavior");
        yyjson_mut_obj_add_int(pdoc.get(), op, "flags", kScriptTopmostFlags);
        yyjson_mut_obj_add_bool(pdoc.get(), op, "has_activity", true);
        yyjson_mut_obj_add_int(pdoc.get(), op, "activity_flags", activity_flags);
        push_op(op);
    };
    auto add_io = [&](const HandleRef& beh, const char* kind, const char* name, bool active) -> HandleRef {
        yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), op, "op", "add_io");
        add_ref_fields(pdoc.get(), op, "behavior", beh);
        yyjson_mut_obj_add_str(pdoc.get(), op, "kind", kind);
        yyjson_mut_obj_add_str(pdoc.get(), op, "name", name);
        HandleRef io{push_op(op), "io", 0};
        if (active) {
            yyjson_mut_val* sa = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), sa, "op", "set_attributes");
            add_ref_fields(pdoc.get(), sa, "target", io);
            yyjson_mut_obj_add_str(pdoc.get(), sa, "kind", "io");
            yyjson_mut_obj_add_bool(pdoc.get(), sa, "active", true);
            push_op(sa);
        }
        return io;
    };
    auto set_val = [&](const HandleRef& param, const std::string& val, bool is_message = false) {
        yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), op, "op", "set_parameter_value");
        add_ref_fields(pdoc.get(), op, "parameter", param);
        yyjson_mut_obj_add_strcpy(pdoc.get(), op, "value", val.c_str());
        if (is_message) {
            yyjson_mut_val* me = yyjson_mut_obj_add_obj(pdoc.get(), op, "manager_entry");
            yyjson_mut_obj_add_str(pdoc.get(), me, "policy", "create_missing");
            yyjson_mut_obj_add_str(pdoc.get(), me, "schema", "message");
        }
        push_op(op);
    };
    auto set_bool_val = [&](const HandleRef& param, bool v) {
        yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), op, "op", "set_parameter_value");
        add_ref_fields(pdoc.get(), op, "parameter", param);
        yyjson_mut_obj_add_str(pdoc.get(), op, "value", v ? "TRUE" : "FALSE");
        push_op(op);
    };
    const std::string g_send_msg = lookup_bb_guid(rules_doc.root(), "Send Message");
    const std::string g_wait_msg = lookup_bb_guid(rules_doc.root(), "Wait Message");
    auto add_node = [&](const HandleRef& parent, const std::string& guid, const std::string& name,
                        const std::vector<std::pair<std::string, std::string>>& vals = {}) -> int {
        yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), op, "op", "add_node");
        add_ref_fields(pdoc.get(), op, "behavior", parent);
        yyjson_mut_obj_add_strcpy(pdoc.get(), op, "guid", guid.c_str());
        yyjson_mut_obj_add_strcpy(pdoc.get(), op, "name", name.c_str());
        if (guid == g_send_msg || guid == g_wait_msg) {
            yyjson_mut_val* me = yyjson_mut_obj_add_obj(pdoc.get(), op, "manager_entry");
            yyjson_mut_obj_add_str(pdoc.get(), me, "policy", "create_missing");
            yyjson_mut_obj_add_str(pdoc.get(), me, "schema", "message");
        }
        const int idx = push_op(op);
        for (const auto& [pin, v] : vals) {
            set_val(HandleRef{idx, "input_param:" + pin, 0}, v);
        }
        return idx;
    };
    auto wire = [&](const HandleRef& src, const HandleRef& dst) {
        yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), op, "op", "connect_parameter");
        add_ref_fields(pdoc.get(), op, "source", src);
        add_ref_fields(pdoc.get(), op, "target", dst);
        push_op(op);
    };
    auto link = [&](const HandleRef& parent, const HandleRef& from, const HandleRef& to, int delay = 0) {
        yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), op, "op", "add_behavior_link");
        add_ref_fields(pdoc.get(), op, "parent", parent);
        add_ref_fields(pdoc.get(), op, "from", from);
        add_ref_fields(pdoc.get(), op, "to", to);
        if (delay > 0) yyjson_mut_obj_add_int(pdoc.get(), op, "activation_delay", delay);
        push_op(op);
    };
    auto add_local = [&](const HandleRef& parent, const std::string& type_guid, const std::string& name,
                         const std::optional<std::string>& val_opt = std::nullopt) -> HandleRef {
        yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), op, "op", "add_parameter");
        add_ref_fields(pdoc.get(), op, "owner", parent);
        yyjson_mut_obj_add_str(pdoc.get(), op, "kind", "local");
        yyjson_mut_obj_add_strcpy(pdoc.get(), op, "type_guid", type_guid.c_str());
        yyjson_mut_obj_add_strcpy(pdoc.get(), op, "name", name.c_str());
        HandleRef ref{push_op(op), "parameter", 0};
        if (val_opt.has_value()) set_val(ref, *val_opt);
        return ref;
    };
    auto add_op = [&](const HandleRef& parent, const std::string& op_guid, const std::string& result_type,
                      const std::string& name, const HandleRef& in1,
                      const std::optional<HandleRef>& in2 = std::nullopt) -> HandleRef {
        HandleRef res = add_local(parent, result_type, name);
        yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), op, "op", "add_operation");
        add_ref_fields(pdoc.get(), op, "parent", parent);
        yyjson_mut_obj_add_strcpy(pdoc.get(), op, "operation_guid", op_guid.c_str());
        add_ref_fields(pdoc.get(), op, "in1", in1);
        if (in2.has_value()) add_ref_fields(pdoc.get(), op, "in2", *in2);
        add_ref_fields(pdoc.get(), op, "out", res);
        return HandleRef{push_op(op), "out", 0};
    };
    const std::string t_string = lookup_type_guid(rules_doc.root(), "String");
    const std::string t_int = lookup_type_guid(rules_doc.root(), "Integer");
    const std::string t_float = lookup_type_guid(rules_doc.root(), "Float");
    const std::string t_bool = lookup_type_guid(rules_doc.root(), "Boolean");
    const std::string t_script = lookup_type_guid(rules_doc.root(), "Script");
    const std::string t_beobj = lookup_type_guid(rules_doc.root(), "BeObject");
    const std::string t_array = lookup_type_guid(rules_doc.root(), "Array");
    const std::string t_entity = lookup_type_guid(rules_doc.root(), "3D Entity");
    const std::string op_get_by_name = lookup_op_guid(rules_doc.root(), "Get Object By Name");
    const std::string op_equal = lookup_op_guid(rules_doc.root(), "Equal");
    const std::string op_convert = lookup_op_guid(rules_doc.root(), "Convert");
    auto by_name_op = [&](const HandleRef& parent, const std::string& name, const std::string& target_type) -> HandleRef {
        HandleRef text = add_local(parent, t_string, name + " Name", name);
        return add_op(parent, op_get_by_name, target_type, name, text);
    };

    const std::string g_lin_prog = lookup_bb_guid(rules_doc.root(), "Linear Progression");
    const std::string g_interp_vec = lookup_bb_guid(rules_doc.root(), "Interpolator Vector");
    const std::string g_set_pos = lookup_bb_guid(rules_doc.root(), "Set Position");
    const std::string g_set_ori = lookup_bb_guid(rules_doc.root(), "Set Orientation");
    const std::string g_delayer = lookup_bb_guid(rules_doc.root(), "Delayer");
    const std::string g_rotate = lookup_bb_guid(rules_doc.root(), "Rotate");
    const std::string g_physicalize = lookup_bb_guid(rules_doc.root(), "Physicalize");
    const std::string g_slider = lookup_bb_guid(rules_doc.root(), "Set Physics Slider");
    const std::string g_force = lookup_bb_guid(rules_doc.root(), "SetPhysicsForce");
    const std::string g_wake = lookup_bb_guid(rules_doc.root(), "Physics WakeUp");
    const std::string g_act_script = lookup_bb_guid(rules_doc.root(), "Activate Script");
    const std::string g_deact_script = lookup_bb_guid(rules_doc.root(), "Deactivate Script");
    const std::string g_get_cell = lookup_bb_guid(rules_doc.root(), "Get Cell");
    const std::string g_bin_switch = lookup_bb_guid(rules_doc.root(), "Binary Switch");
    const std::string g_param_switch = lookup_bb_guid(rules_doc.root(), "Switch On Parameter");
    const std::string g_identity = lookup_bb_guid(rules_doc.root(), "Identity");
    const std::string g_proximity = lookup_bb_guid(rules_doc.root(), "Proximity");

    struct Probe {
        HandleRef entry;
        std::vector<HandleRef> hit, miss;
    };
    auto sense_pad = [&](const HandleRef& graph, const MachineSensor& s, bool clear) -> Probe {
        auto object = [&](const std::string& name) {
            return "object:" + std::to_string(resolve_script_target(by_name, name, "sensor"));
        };
        auto sense = add_node(graph, g_proximity, "Sense " + s.name,
                              {{"Object B", object(s.name)},
                               {"Distance", format_num_clean(s.radius)},
                               {"Barycenter", "FALSE"}});
        HandleRef entry{sense, "input:In", 0}, player;
        if (s.player()) {
            int read = add_node(graph, g_get_cell, "Current player for " + s.name,
                                {{"Row Index", "0"}, {"Column Index", "1"}});
            player = {read, "output_param:Cell Value", 0};
            auto type = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), type, "op", "set_parameter_type");
            add_ref_fields(pdoc.get(), type, "parameter", player);
            yyjson_mut_obj_add_strcpy(pdoc.get(), type, "type_guid", t_entity.c_str());
            push_op(type);
            wire(by_name_op(graph, "CurrentLevel", t_array), {read, "target", 0});
            wire(player, {sense, "input_param:Object A", 0});
            link(graph, {read, "output:Found", 0}, entry);
            entry = {read, "input:In", 0};
            link(graph, {read, "output:Not Found", 0}, entry, 1);
        } else {
            set_val({sense, "input_param:Object A", 0}, object(s.body));
        }
        std::vector<HandleRef> hit{{sense, "output:In Range", 0}, {sense, "output:Enter Range", 0}};
        std::vector<HandleRef> miss{{sense, "output:Out Range", 0}, {sense, "output:Exit Range", 0}};
        if (clear) hit.swap(miss);
        if (!clear && !s.balls.empty()) {
            auto name =
                add_op(graph, lookup_op_guid(rules_doc.root(), "Get Name"), t_string, "Active ball", player);
            auto pending = hit;
            hit.clear();
            for (auto& ball : s.balls) {
                auto test = add_op(graph, op_equal, t_bool, "Is " + ball, name,
                                   add_local(graph, t_string, "Allowed ball", "Ball_" + ball));
                int pass = add_node(graph, g_bin_switch, "Allow " + ball);
                wire(test, {pass, "input_param:Condition", 0});
                for (auto& p : pending) link(graph, p, {pass, "input:In", 0});
                hit.push_back({pass, "output:True", 0});
                pending = {{pass, "output:False", 0}};
            }
            miss.push_back(pending.front());
        }

        return {entry, hit, miss};
    };
    auto notify = [&](const HandleRef& graph, const std::string& event) {
        auto dest = "object:" + std::to_string(dispatcher_id);
        int send = add_node(graph, g_send_msg, event, {{"Dest", dest}});
        set_val({send, "target", 0}, dest);
        set_val({send, "input_param:Message", 0}, event, true);

        return send;
    };

    std::size_t ei = 0, em = 0;
    yyjson_val* spec = nullptr;
    yyjson_arr_foreach(entries, ei, em, spec) {
        if (!yyjson_is_obj(spec)) continue;
        const std::string kind(json_str(spec, "kind").value_or(""));
        const std::string sname = default_script_name(spec);

        if (kind == "puzzle") {
            auto p = Puzzle::parse(spec);
            if (!p.analyze().valid()) throw std::invalid_argument("unsafe puzzle " + p.id);
            auto graph = add_graph(dispatcher_id, p.id);
            set_script_activity(graph);
            auto start = add_io(graph, "input", "Start", true);
            int ready = add_node(graph, g_wait_msg, "Arm " + p.id);
            set_val({ready, "input_param:Message", 0}, "Counter active", true);
            wire(by_name_op(graph, "All_Gameplay", t_beobj), {ready, "target", 0});
            link(graph, start, {ready, "input:In", 0});
            int armed = notify(graph, p.id + ".armed");
            link(graph, {ready, "output:Out", 0}, {armed, "input:In", 0});
            // Exactly one active scan chain. A hit commits a transition, then waits for
            // physical release before another input can be accepted, even on self-loops.
            std::map<std::string, HandleRef> first;
            std::vector<std::pair<HandleRef, std::string>> pending{{{armed, "output:Out", 0}, "start"}};
            int solved = notify(graph, p.id + ".solved");
            for (const auto& [state, row] : p.states) {
                std::vector<HandleRef> misses;
                for (const auto& t : row) {
                    const auto& s = p.pads[t.pad].sensor;
                    auto probe = sense_pad(graph, s, false);
                    first.try_emplace(state, probe.entry);
                    for (auto& pin : misses) link(graph, pin, probe.entry);
                    misses = std::move(probe.miss);
                    // All contacts must hold in this same scan, without delayed links
                    // or latched partial hits from earlier frames.
                    for (const auto& hold : p.pads[t.pad].holds) {
                        auto pressure = sense_pad(graph, hold, false);
                        for (auto& pin : probe.hit) link(graph, pin, pressure.entry);
                        misses.insert(misses.end(), pressure.miss.begin(), pressure.miss.end());
                        probe.hit = std::move(pressure.hit);
                    }
                    int press = notify(graph, p.event(state, t));
                    for (auto& pin : probe.hit) link(graph, pin, {press, "input:In", 0});
                    HandleRef next{press, "output:Out", 0};
                    if (t.to == "solved") {
                        link(graph, next, {solved, "input:In", 0});
                    } else {
                        auto release = sense_pad(graph, s, true);
                        link(graph, next, release.entry, 1);
                        for (auto& pin : release.miss) link(graph, pin, release.entry, 1);
                        for (auto& pin : release.hit) pending.emplace_back(pin, t.to);
                    }
                }
                for (auto& pin : misses) link(graph, pin, first.at(state), 1);
            }
            for (auto& [pin, state] : pending) link(graph, pin, first.at(state), 1);
            continue;
        }
        if (kind == "machine") {
            const auto machine = Machine::parse(spec);
            auto graph = add_graph(dispatcher_id, machine.id);
            set_script_activity(graph);
            auto start = add_io(graph, "input", "Start", true);
            auto cursor = start;
            std::vector<int> bindings, constraints;
            auto object = [&](const std::string& name) {
                return "object:" + std::to_string(resolve_script_target(by_name, name, "machine"));
            };
            auto bind = [&](int node, const std::string& name) { set_val({node, "target", 0}, object(name)); };
            for (const auto& body : machine.bodies) {
                const auto& name = body.name;
                if (!meshes_by_obj.contains(name)) throw std::invalid_argument("missing rigid mesh " + name);
                std::vector<std::pair<std::string, std::string>> phys_params{
                    {"Fixed ?", body.fixed ? "TRUE" : "FALSE"},
                    {"Friction", format_num_clean(body.friction)},
                    {"Elasticity", format_num_clean(body.elasticity)},
                    {"Mass", format_num_clean(body.mass)},
                    {"Start Frozen", "FALSE"},
                    {"Enable Collision", body.collide ? "TRUE" : "FALSE"},
                    {"Automatic Calculate Mass Center", "TRUE"},
                    {"Linear Speed Dampening", format_num_clean(body.linear_damping)},
                    {"Rot Speed Dampening", format_num_clean(body.angular_damping)},
                    {"Collision Surface", name + "_Surf"},
                    {"Convex", "object:" + std::to_string(meshes_by_obj.at(name))}};
                if (!body.collision_group.empty()) {
                    phys_params.emplace_back("Collision Group", body.collision_group);
                }
                int node = add_node(graph, g_physicalize, "Bind " + name, phys_params);
                bind(node, name);
                bindings.push_back(node);
                link(graph, cursor, {node, "input:Physicalize", 0});
                cursor = {node, "output:Out1", 0};
            }
            // Physicalize both endpoints before handing the pair to IVP.
            for (const auto& j : machine.joints) {
                const bool hinge = j.kind == "hinge";
                std::vector<std::pair<std::string, std::string>> values{{"Object2", object(j.other)}};
                std::string guid = g_slider;
                if (j.kind == "ball") {
                    guid = lookup_bb_guid(rules_doc.root(), "Set Physics Ball Joint");
                    values.emplace_back("Position 1", format_vec3(j.pivot));
                } else {
                    auto pivot = j.name + "_Pivot";
                    if (hinge) {
                        guid = lookup_bb_guid(rules_doc.root(), "Set Physics Hinge");
                        Vec3d up = std::abs(j.axis.y) < .9 ? Vec3d{0, 1, 0} : Vec3d{1, 0, 0};
                        up = v_unit(v_sub(up, v_scale(j.axis, v_dot(up, j.axis))));
                        int orient = add_node(graph, g_set_ori, "Axis " + j.name,
                                              {{"Dir", format_vec3(j.axis)}, {"Up", format_vec3(up)}});
                        bind(orient, pivot);
                        link(graph, cursor, {orient, "input:In", 0});
                        cursor = {orient, "output:Out", 0};
                        values.emplace_back("Joint Referential", object(pivot));
                    } else {
                        values.emplace_back("Axis first Point", object(pivot));
                        values.emplace_back("Axis second Point", object(j.name + "_End"));
                    }
                    values.emplace_back(hinge ? "Limitations (-180 to 180 degree)" : "Limitations (meter)",
                                        j.limited ? "TRUE" : "FALSE");
                    if (j.limited) {
                        // The constraint limits describe object 2 relative to the driven body.
                        values.emplace_back("Lower Limit", format_num_clean(-j.upper));
                        values.emplace_back("Upper Limit", format_num_clean(-j.lower));
                    }
                }
                int joint = add_node(graph, guid, j.name, values);
                bind(joint, j.body);
                constraints.push_back(joint);
                link(graph, cursor, {joint, "input:Create", 0});
                cursor = {joint, "output:Out1", 0};
            }
            for (const auto& spring : machine.springs) {
                int node = add_node(graph, lookup_bb_guid(rules_doc.root(), "Set Physics Spring"), spring.name,
                                    {{"Object2", object(spring.other)},
                                     {"Position 1", format_vec3(spring.offset)},
                                     {"Referential 1", object(spring.body)},
                                     {"Position 2", format_vec3(spring.other_offset)},
                                     {"Referential 2", object(spring.other)},
                                     {"Length", format_num_clean(spring.length)},
                                     {"Constant", format_num_clean(spring.stiffness)},
                                     {"Linear Dampening", format_num_clean(spring.damping)},
                                     {"Global Dampening", format_num_clean(spring.global_damping)}});
                bind(node, spring.body);
                constraints.push_back(node);
                link(graph, cursor, {node, "input:Create", 0});
                cursor = {node, "output:Out1", 0};
            }
            // A sensor is polled once per frame until the first valid hit.
            // Inactive player meshes retain their last positions after a transformation.
            HandleRef arm;
            auto sensor = [&](const MachineSensor& s, HandleRef source, const std::string& event,
                              bool clear = false) {
                auto [entry, hit, miss] = sense_pad(graph, s, clear);
                link(graph, source, entry, 1);
                if (arm.op_idx < 0) arm = entry;
                for (auto& pin : miss) link(graph, pin, entry, 1);
                int send = notify(graph, event);
                for (auto& pin : hit) link(graph, pin, {send, "input:In", 0});
                return HandleRef{send, "output:Out", 0};
            };
            // Arm independently of the binding chain, which is reused on reset.
            // Player sensors and Ball Off listeners wait for "Counter active";
            // body-only sensors arm immediately at script Start.
            auto player_armed = start;
            if ((machine.trigger && machine.trigger->player()) || (machine.reset && machine.reset->player()) ||
                machine.reset_on_death) {
                int ready = add_node(graph, g_wait_msg, "Wait for active player");
                set_val({ready, "input_param:Message", 0}, "Counter active", true);
                wire(by_name_op(graph, "All_Gameplay", t_beobj), {ready, "target", 0});
                link(graph, start, {ready, "input:In", 0});
                player_armed = {ready, "output:Out", 0};
            }
            if (!machine.unlock.empty()) {
                auto event = machine.unlock + ".solved";
                int wait = add_node(graph, g_wait_msg, "Wait " + event);
                set_val({wait, "input_param:Message", 0}, event, true);
                set_val({wait, "target", 0}, "object:" + std::to_string(dispatcher_id));
                int locked = notify(graph, machine.unlock + ".locked." + machine.id);
                link(graph, cursor, {locked, "input:In", 0});
                link(graph, {locked, "output:Out", 0}, {wait, "input:In", 0});
                int fired = notify(graph, machine.id + "_Fired");
                link(graph, {wait, "output:Out", 0}, {fired, "input:In", 0});
                cursor = {fired, "output:Out", 0};
            }
            if (machine.trigger) {
                cursor = sensor(*machine.trigger, machine.trigger->player() ? player_armed : start,
                                machine.id + "_Fired");
            }
            for (const auto& drive : machine.drives) {
                const bool force = drive.kind == "force";
                auto guid = force ? g_force : lookup_bb_guid(rules_doc.root(), "Physics Impulse");
                int wake = add_node(graph, g_wake, "Wake " + drive.name);
                bind(wake, drive.body);
                link(graph, cursor, {wake, "input:In", 0});
                int node = add_node(graph, guid, drive.name,
                                    {{"Position", format_vec3(drive.offset)},
                                     {force ? "Pos Referential" : "Referential", object(drive.body)},
                                     {"Direction", format_vec3(drive.direction)},
                                     {force ? "Force Value" : "Impulse", format_num_clean(drive.magnitude)}});
                bind(node, drive.body);
                if (force) constraints.push_back(node);
                link(graph, {wake, "output:Out", 0}, {node, force ? "input:Create" : "input:In", 0});
                cursor = {node, force ? "output:Out1" : "output:Out", 0};
            }
            if (machine.reset || machine.reset_on_death) {
                int reset_entry = add_node(graph, g_identity, "Reset Entry " + machine.id);
                HandleRef reset_cursor{reset_entry, "output:Out", 0};

                if (machine.reset) {
                    const HandleRef reset_src =
                        machine.trigger ? cursor : (machine.reset->player() ? player_armed : start);
                    auto pad_out = sensor(*machine.reset, reset_src, machine.id + "_Reset");
                    link(graph, pad_out, {reset_entry, "input:In", 0});
                }
                if (machine.reset_on_death) {
                    int wait_death = add_node(graph, g_wait_msg, "Wait Ball Off " + machine.id);
                    set_val({wait_death, "input_param:Message", 0}, "Ball Off", true);
                    wire(by_name_op(graph, "All_Gameplay", t_beobj), {wait_death, "target", 0});
                    link(graph, player_armed, {wait_death, "input:In", 0});
                    int death_evt = notify(graph, machine.id + "_DeathReset");
                    link(graph, {wait_death, "output:Out", 0}, {death_evt, "input:In", 0});
                    link(graph, {death_evt, "output:Out", 0}, {reset_entry, "input:In", 0});
                    // Re-arm Ball Off listener on next frame after reset finishes.
                    link(graph, {death_evt, "output:Out", 0}, {wait_death, "input:In", 0}, 2);
                }

                // Stop controllers on the very nodes that created them. Drop
                // the old IVP bodies before writing either part of the pose.
                for (auto it = constraints.rbegin(); it != constraints.rend(); ++it) {
                    link(graph, reset_cursor, {*it, "input:Shutdown", 0});
                    reset_cursor = {*it, "output:Out2", 0};
                }
                for (int node : bindings) {
                    link(graph, reset_cursor, {node, "input:Unphysicalize", 0});
                    reset_cursor = {node, "output:Out2", 0};
                }
                for (const auto& part : machine.bodies) {
                    int pos = add_node(graph, g_set_pos, "Restore " + part.name, {{"Position", format_vec3(part.center)}});
                    int ori = add_node(graph, g_set_ori, "Upright " + part.name, {{"Dir", "0,0,1"}, {"Up", "0,1,0"}});
                    bind(pos, part.name);
                    bind(ori, part.name);
                    link(graph, reset_cursor, {pos, "input:In", 0});
                    link(graph, {pos, "output:Out", 0}, {ori, "input:In", 0});
                    reset_cursor = {ori, "output:Out", 0};
                }
                link(graph, reset_cursor, {bindings.front(), "input:Physicalize", 0});
                if (machine.reset) {
                    auto cleared = sensor(*machine.reset, reset_cursor, machine.id + "_Rearmed", true);
                    if (arm.op_idx >= 0) link(graph, cleared, arm, 1);
                } else if (machine.trigger && arm.op_idx >= 0) {
                    link(graph, reset_cursor, arm, 1);
                }
            }
            continue;
        }
        if (kind == "borrow_bridge") {
            auto p = BridgeProgram::parse(spec);
            using S = BridgeState;
            using T = BridgeTest;
            using Pin = HandleRef;
            using Pins = std::vector<Pin>;
            auto graph = add_graph(dispatcher_id, p.id);
            set_script_activity(graph);
            auto initial = add_io(graph, "input", "Start", true);
            auto input = [](int n, std::string key = "In") -> Pin { return {n, "input:" + key, 0}; };
            auto output = [](int n, std::string key = "Out") -> Pin { return {n, "output:" + key, 0}; };
            auto bind = [&](int n, const std::string& target) {
                set_val({n, "target", 0},
                        "object:" + std::to_string(resolve_script_target(by_name, target, "bridge")));
            };
            auto join = [&](const Pins& src, Pin dest, int delay = 0) {
                for (auto& pin : src)
                    link(graph, pin, dest, delay);
            };
            auto event = [&](Pins src, const std::string& key) {
                std::string obj = "object:" + std::to_string(dispatcher_id);
                int send = add_node(graph, g_send_msg, p.event(key), {{"Dest", obj}});
                set_val({send, "target", 0}, obj);
                set_val({send, "input_param:Message", 0}, p.event(key), true);
                join(src, input(send));
                return output(send);
            };
            auto place = [&](Pin src, const std::string& target, Vec3d pos) {
                int n = add_node(graph, g_set_pos, "Seat " + target, {{"Position", format_vec3(pos)}});
                bind(n, target);
                link(graph, src, input(n));
                if (target != p.weight) return output(n);
                // A rolled polyhedron has no stable contact at its original
                // seat until its resting orientation is restored as well.
                int orient = add_node(graph, g_set_ori, "Reseat counterweight",
                                      {{"Dir", "0,0,1"}, {"Up", "0,1,0"}});
                bind(orient, target);
                link(graph, output(n), input(orient));
                return output(orient);
            };
            auto physics = [&](Pin src, const std::string& target, bool on) {
                bool dynamic = target == p.weight;
                int node = add_node(graph, g_physicalize, (on ? "Bind " : "Release ") + target,
                                    {{"Fixed ?", dynamic ? "FALSE" : "TRUE"},
                                     {"Friction", "0.65"},
                                     {"Elasticity", "0.0"},
                                     {"Mass", dynamic ? format_f4(p.mass) : "150"},
                                     {"Start Frozen", "FALSE"},
                                     {"Enable Collision", "TRUE"},
                                     {"Automatic Calculate Mass Center", "TRUE"},
                                     {"Linear Speed Dampening", "0.1"},
                                     {"Rot Speed Dampening", "0.15"},
                                     {"Collision Surface", target + "_Surface"},
                                     {"Convex", "object:" + std::to_string(meshes_by_obj.at(target))}});
                bind(node, target);
                link(graph, src, input(node, on ? "Physicalize" : "Unphysicalize"));
                return output(node, on ? "Out1" : "Out2");
            };
            auto reset_weight = [&](Pin src) {
                auto free = physics(src, p.weight, false);
                return physics(place(free, p.weight, p.spawn), p.weight, true);
            };
            auto travel = [&](Pin src, bool returning) {
                auto release = physics(physics(src, p.deck, false), p.gate, false);
                int timer = add_node(graph, g_lin_prog, "Travel time",
                                     {{"Time", format_f4(p.duration_ms)}, {"A", "0"}, {"B", "1"}});
                set_bool_val({timer, "local_param:Time Based", 0}, true);
                link(graph, release, input(timer));
                auto tick = output(timer, "Loop Out"), done = output(timer);
                auto move = [&](const std::string& name, Vec3d a, Vec3d b) {
                    if (returning) std::swap(a, b);
                    int tween = add_node(graph, g_interp_vec, "Travel " + name,
                                         {{"A", format_vec3(a)}, {"B", format_vec3(b)}});
                    wire({timer, "output_param:Progression", 0}, {tween, "input_param:Value", 0});
                    link(graph, tick, input(tween));
                    int set = add_node(graph, g_set_pos, "Move " + name);
                    bind(set, name);
                    wire({tween, "output_param:C", 0}, {set, "input_param:Position", 0});
                    link(graph, output(tween), input(set));
                    tick = output(set);
                    done = place(done, name, b);
                };
                move(p.deck, p.home, p.away);
                move(p.gate, p.closed, p.open);
                link(graph, tick, input(timer, "Loop In"), 1);
                done = physics(physics(done, p.deck, true), p.gate, true);
                if (returning) done = reset_weight(done);
                return event({done}, returning ? "Home" : "Docked");
            };

            // Each polling state reads the current player. Inactive balls keep
            // stale positions in a level and must never press a switch.
            auto current = by_name_op(graph, "CurrentLevel", t_array);
            std::map<S, int> entries;
            const auto& rules = bridge_rules();
            for (size_t i = 0; i < rules.size(); ++i) {
                int read = add_node(graph, g_get_cell, "ActiveBall " + std::to_string(i),
                                    {{"Row Index", "0"}, {"Column Index", "1"}});
                // Get Cell defaults to an integer. CurrentLevel[0,1] stores a CK3dEntity.
                auto type = yyjson_mut_obj(pdoc.get());
                yyjson_mut_obj_add_str(pdoc.get(), type, "op", "set_parameter_type");
                add_ref_fields(pdoc.get(), type, "parameter", {read, "output_param:Cell Value", 0});
                yyjson_mut_obj_add_strcpy(pdoc.get(), type, "type_guid", t_entity.c_str());
                push_op(type);
                wire(current, {read, "target", 0});
                entries[static_cast<S>(i)] = read;
            }
            auto first = initial;
            for (auto& [target, at] : std::array<std::pair<std::string, Vec3d>, 3>{
                     {{p.deck, p.home}, {p.gate, p.closed}, {p.weight, p.spawn}}}) {
                first = physics(place(physics(first, target, false), target, at), target, true);
            }
            // Before BallNav starts the active ball may still be parked at the
            // world origin. Settle the bodies now, but arm sensors on gameplay.
            int ready = add_node(graph, g_wait_msg, "Wait for active player");
            set_val({ready, "input_param:Message", 0}, "Counter active", true);
            wire(by_name_op(graph, "All_Gameplay", t_beobj), {ready, "target", 0});
            link(graph, first, input(ready));
            link(graph, output(ready), input(entries.at(S::home)), 1);
            for (auto [state, read] : entries) {
                Pin player{read, "output_param:Cell Value", 0};
                Pins pending{output(read, "Found")};
                auto sense = [&](Pins src, Pin actor, const std::string& target, double radius) {
                    int test = add_node(graph, g_proximity, "Sense " + target,
                                        {{"Object B", "object:" + std::to_string(resolve_script_target(
                                                                      by_name, target, "sensor"))},
                                         {"Distance", format_num_clean(radius)},
                                         {"Barycenter", "FALSE"}});
                    if (actor.op_idx < 0)
                        set_val({test, "input_param:Object A", 0},
                                "object:" + std::to_string(actor.numeric_id));
                    else
                        wire(actor, {test, "input_param:Object A", 0});
                    join(src, input(test));
                    return std::pair{Pins{output(test, "In Range"), output(test, "Enter Range")},
                                     Pins{output(test, "Out Range"), output(test, "Exit Range")}};
                };
                for (auto rule : rules.at(static_cast<size_t>(state))) {
                    std::string target = rule.test == T::key      ? p.key
                                         : rule.test == T::recall ? p.recall
                                         : rule.test == T::reset  ? p.reset
                                         : rule.test == T::load   ? p.socket
                                                                  : p.deck;
                    auto [hit, miss] = sense(pending, player, target,
                                             rule.test == T::clear  ? p.keep_out
                                             : rule.test == T::load ? p.reach + 2.5
                                                                    : p.reach);
                    if (rule.test == T::clear) std::swap(hit, miss);
                    if (rule.test == T::load) {
                        auto [seat, absent] =
                            sense(hit, Pin{-1, "", by_name.at(p.weight)}, p.socket, p.seat_radius);
                        miss.insert(miss.end(), absent.begin(), absent.end());
                        hit.clear();
                        auto active = add_op(graph, lookup_op_guid(rules_doc.root(), "Get Name"),
                                             t_string, "Active ball name", player);
                        for (auto& ball : p.balls) {
                            auto match = add_op(graph, op_equal, t_bool, "Is " + ball, active,
                                                add_local(graph, t_string, "Required ball", "Ball_" + ball));
                            int sw = add_node(graph, g_bin_switch, "Allow " + ball);
                            wire(match, {sw, "input_param:Condition", 0});
                            join(seat, input(sw));
                            hit.push_back(output(sw, "True"));
                            seat = {output(sw, "False")};
                        }
                        miss.push_back(seat.front());
                    }
                    auto next = event(hit, rule.event);
                    if (rule.test == T::clear) next = travel(next, state == S::returning);
                    if (rule.test == T::reset && rule.next == S::home) next = reset_weight(next);
                    link(graph, next, input(entries.at(rule.next)), rule.test == T::reset ? 15 : 1);
                    pending = miss;
                }
                join(pending, input(read), 1);
            }

            // A separate owner cancels any running timer before restarting the
            // graph. Merely moving the deck home would leave the old loop live.
            auto ctrl = add_graph(dispatcher_id, p.id + "_Lifecycle");
            set_script_activity(ctrl);
            auto start = add_io(ctrl, "input", "Start", true);
            auto gp = by_name_op(ctrl, "All_Gameplay", t_beobj);
            auto ref = by_name_op(ctrl, p.id, t_script);
            int death = add_node(ctrl, g_wait_msg, "Wait Ball Off");
            set_val({death, "input_param:Message", 0}, "Ball Off", true);
            wire(gp, {death, "target", 0});
            int stop = add_node(ctrl, g_deact_script, "Cancel motion");
            int restart = add_node(ctrl, g_act_script, "Reset relay", {{"Reset ?", "TRUE"}});
            wire(ref, {stop, "input_param:Script", 0});
            wire(ref, {restart, "input_param:Script", 0});
            link(ctrl, start, input(death));
            link(ctrl, output(death), input(stop));
            link(ctrl, output(stop), input(restart), 1);
            link(ctrl, output(restart), input(death), 1);
            continue;
        }
        if (kind == "physics_elevator") {
            yyjson_val* defaults = yyjson_obj_get(rules_doc.root(), "physics_elevator_defaults");
            yyjson_val* lifecycle = yyjson_obj_get(defaults, "lifecycle");
            const std::string plat_name(
                json_str(spec, "platform").value_or(json_str(spec, "platform_name").value_or("")));
            const std::string anc_name(json_str(spec, "anchor").value_or(""));
            const std::string ax0_name(json_str(spec, "axis_start").value_or(""));
            const std::string ax1_name(json_str(spec, "axis_end").value_or(""));
            const uint32_t plat_id = resolve_script_target(by_name, plat_name, "platform");
            const uint32_t anc_id = resolve_script_target(by_name, anc_name, "anchor");
            const uint32_t ax0_id = resolve_script_target(by_name, ax0_name, "axis_start");
            const uint32_t ax1_id = resolve_script_target(by_name, ax1_name, "axis_end");
            auto pm_it = meshes_by_obj.find(plat_name);
            auto am_it = meshes_by_obj.find(anc_name);
            if (pm_it == meshes_by_obj.end() || am_it == meshes_by_obj.end()) {
                throw std::invalid_argument(
                    "physics_elevator '" + plat_name + "' and '" + anc_name +
                    "' must have valid CKMesh references");
            }
            const uint32_t plat_mesh_id = pm_it->second;
            const uint32_t anc_mesh_id = am_it->second;

            const ElevatorParams params = compute_elevator_params(spec, defaults);
            yyjson_val* rp_val = yyjson_obj_get(spec, "rest_position");
            if (!rp_val) rp_val = yyjson_obj_get(spec, "position");
            const Vec3d rest_pos = parse_vec3(rp_val, "rest_position");
            const double yaw_rad = json_num(spec, "yaw").value_or(0.0) * 3.14159265358979323846 / 180.0;
            const Vec3d rest_dir{std::sin(yaw_rad), 0.0, std::cos(yaw_rad)};
            const Vec3d rest_up{0.0, 1.0, 0.0};

            std::optional<int> sector;
            if (yyjson_val* sv = yyjson_obj_get(spec, "sector"); sv && !yyjson_is_null(sv)) {
                if (!yyjson_is_int(sv)) throw std::invalid_argument("physics_elevator sector must be integer or null");
                const int64_t s = yyjson_get_sint(sv);
                if (s < 0) throw std::invalid_argument("physics_elevator sector must be >= 0 or null");
                if (s > 0) sector = static_cast<int>(s);
            }

            const std::string cycle_name = sname + " Cycle";
            const std::string ctrl_name = sname + " Controller";
            const std::string msg_up = "Elev_Up_" + std::to_string(ei);
            const std::string msg_dn = "Elev_Down_" + std::to_string(ei);

            // Script 1: Pure timing Cycle (NOT auto-active)
            HandleRef cycle = add_graph(dispatcher_id, cycle_name);
            set_script_activity(cycle, 0);
            HandleRef c_prev = add_io(cycle, "input", "Start", true);
            if (params.initial_delay_ms > 0.0) {
                int d_init = add_node(cycle, g_delayer, "Initial Delay",
                                      {{"Time to Wait", format_f1(params.initial_delay_ms)}});
                link(cycle, c_prev, HandleRef{d_init, "input:In", 0});
                c_prev = HandleRef{d_init, "output:Out", 0};
            }
            int d_bot = add_node(cycle, g_delayer, "Bottom Dwell",
                                 {{"Time to Wait", format_f1(std::max(100.0, params.bottom_dwell_ms))}});
            int send_up = add_node(cycle, g_send_msg, "Cmd Up",
                                   {{"Dest", "object:" + std::to_string(dispatcher_id)}});
            set_val(HandleRef{send_up, "input_param:Message", 0}, msg_up, true);
            set_val(HandleRef{send_up, "target", 0}, "object:" + std::to_string(dispatcher_id));

            int d_up_top = add_node(cycle, g_delayer, "Ascend And Top Dwell",
                                    {{"Time to Wait", format_f1(params.up_hold_ms)}});
            int send_dn = add_node(cycle, g_send_msg, "Cmd Down",
                                   {{"Dest", "object:" + std::to_string(dispatcher_id)}});
            set_val(HandleRef{send_dn, "input_param:Message", 0}, msg_dn, true);
            set_val(HandleRef{send_dn, "target", 0}, "object:" + std::to_string(dispatcher_id));

            int d_dn = add_node(cycle, g_delayer, "Descend",
                                {{"Time to Wait", format_f1(params.descent_ms)}});

            link(cycle, c_prev, HandleRef{d_bot, "input:In", 0});
            link(cycle, HandleRef{d_bot, "output:Out", 0}, HandleRef{send_up, "input:In", 0});
            link(cycle, HandleRef{send_up, "output:Out", 0}, HandleRef{d_up_top, "input:In", 0});
            link(cycle, HandleRef{d_up_top, "output:Out", 0}, HandleRef{send_dn, "input:In", 0});
            link(cycle, HandleRef{send_dn, "output:Out", 0}, HandleRef{d_dn, "input:In", 0});
            link(cycle, HandleRef{d_dn, "output:Out", 0}, HandleRef{d_bot, "input:In", 0}, 1);

            // Script 2: Auto-active Controller
            HandleRef ctrl = add_graph(dispatcher_id, ctrl_name);
            set_script_activity(ctrl, kStartActivateReset);
            HandleRef entry = add_io(ctrl, "input", "Start", true);

            const std::string gp_name(json_str(lifecycle, "gameplay_group").value_or("All_Gameplay"));
            HandleRef all_gp = by_name_op(ctrl, gp_name, t_beobj);
            HandleRef cycle_ref = by_name_op(ctrl, cycle_name, t_script);

            int phys_anc = add_node(ctrl, g_physicalize, "Phys Anchor", {
                {"Fixed ?", "TRUE"},
                {"Friction", "0.5"},
                {"Elasticity", "0.0"},
                {"Mass", "1.0"},
                {"Start Frozen", "FALSE"},
                {"Enable Collision", "FALSE"},
                {"Automatic Calculate Mass Center", "TRUE"},
                {"Linear Speed Dampening", "0.1"},
                {"Rot Speed Dampening", "0.1"},
                {"Collision Surface", anc_name + "_Surf"},
                {"Convex", "object:" + std::to_string(anc_mesh_id)},
            });
            set_val(HandleRef{phys_anc, "target", 0}, "object:" + std::to_string(anc_id));

            int phys_plat = add_node(ctrl, g_physicalize, "Phys Platform", {
                {"Fixed ?", "FALSE"},
                {"Friction", format_f4(params.friction)},
                {"Elasticity", format_f4(params.elasticity)},
                {"Mass", format_f4(params.mass)},
                {"Start Frozen", "FALSE"},
                {"Enable Collision", "TRUE"},
                {"Automatic Calculate Mass Center", "TRUE"},
                {"Linear Speed Dampening", format_f4(params.linear_damping)},
                {"Rot Speed Dampening", format_f4(params.rot_damping)},
                {"Collision Surface", plat_name + "_Surf"},
                {"Convex", "object:" + std::to_string(plat_mesh_id)},
            });
            set_val(HandleRef{phys_plat, "target", 0}, "object:" + std::to_string(plat_id));

            int slider = add_node(ctrl, g_slider, "Elev Slider", {
                {"Object2", "object:" + std::to_string(anc_id)},
                {"Axis first Point", "object:" + std::to_string(ax0_id)},
                {"Axis second Point", "object:" + std::to_string(ax1_id)},
                {"Limitations (meter)", "TRUE"},
                {"Lower Limit", format_f4(-params.rise)},
                {"Upper Limit", "0.0"},
            });
            set_val(HandleRef{slider, "target", 0}, "object:" + std::to_string(plat_id));

            int up_force = add_node(ctrl, g_force, "Elev Up Force", {
                {"Position", "0,0,0"},
                {"Pos Referential", "object:" + std::to_string(plat_id)},
                {"Direction", "0,1,0"},
                {"Force Value", format_f4(params.up_force)},
            });
            set_val(HandleRef{up_force, "target", 0}, "object:" + std::to_string(plat_id));

            int wake = add_node(ctrl, g_wake, "Wake Platform");
            set_val(HandleRef{wake, "target", 0}, "object:" + std::to_string(plat_id));

            int stop_cycle = add_node(ctrl, g_deact_script, "Stop Cycle");
            wire(cycle_ref, HandleRef{stop_cycle, "input_param:Script", 0});

            int start_cycle = add_node(ctrl, g_act_script, "Start Cycle", {{"Reset ?", "TRUE"}});
            wire(cycle_ref, HandleRef{start_cycle, "input_param:Script", 0});

            int reset_pos = add_node(ctrl, g_set_pos, "Reset Pos", {{"Position", format_vec3(rest_pos)}});
            set_val(HandleRef{reset_pos, "target", 0}, "object:" + std::to_string(plat_id));

            int reset_ori = add_node(ctrl, g_set_ori, "Reset Ori",
                                     {{"Dir", format_vec3(rest_dir)}, {"Up", format_vec3(rest_up)}});
            set_val(HandleRef{reset_ori, "target", 0}, "object:" + std::to_string(plat_id));

            HandleRef mode_var = add_local(ctrl, t_float, "Sync Mode", std::string("0.0"));
            int set_sync = add_node(ctrl, g_identity, "Set Mode Sync", {{"pIn 0", "1.0"}});
            wire(HandleRef{set_sync, "output_param:pOut 0", 0}, mode_var);
            int set_park = add_node(ctrl, g_identity, "Set Mode Park", {{"pIn 0", "0.0"}});
            wire(HandleRef{set_park, "output_param:pOut 0", 0}, mode_var);

            int mode_sw = add_node(ctrl, g_param_switch, "Check Sync Mode", {{"Pin 1", "1.0"}});
            wire(mode_var, HandleRef{mode_sw, "input_param:Test", 0});

            const std::string boot_msg(json_str(lifecycle, "boot_message").value_or("Counter active"));
            const std::string death_msg(json_str(lifecycle, "death_message").value_or("Ball Off"));
            const std::string cp_msg(json_str(lifecycle, "sector_change_message").value_or("Checkpoint reached"));

            int w_boot = add_node(ctrl, g_wait_msg, "Wait Boot Or Respawn");
            set_val(HandleRef{w_boot, "input_param:Message", 0}, boot_msg, true);
            wire(all_gp, HandleRef{w_boot, "target", 0});

            int w_death = add_node(ctrl, g_wait_msg, "Wait Ball Off");
            set_val(HandleRef{w_death, "input_param:Message", 0}, death_msg, true);
            wire(all_gp, HandleRef{w_death, "target", 0});

            int w_cp = add_node(ctrl, g_wait_msg, "Wait Checkpoint");
            set_val(HandleRef{w_cp, "input_param:Message", 0}, cp_msg, true);
            wire(all_gp, HandleRef{w_cp, "target", 0});

            std::vector<int> stop_waiters;
            if (yyjson_val* stops = yyjson_obj_get(lifecycle, "stop_messages"); stops && yyjson_is_arr(stops)) {
                std::size_t sti = 0, stm = 0;
                yyjson_val* stv = nullptr;
                yyjson_arr_foreach(stops, sti, stm, stv) {
                    if (!yyjson_is_str(stv)) continue;
                    const std::string smsg(yyjson_get_str(stv), yyjson_get_len(stv));
                    int w_stop = add_node(ctrl, g_wait_msg, "Wait " + smsg);
                    set_val(HandleRef{w_stop, "input_param:Message", 0}, smsg, true);
                    wire(all_gp, HandleRef{w_stop, "target", 0});
                    stop_waiters.push_back(w_stop);
                }
            }

            int w_up = add_node(ctrl, g_wait_msg, "Wait Up");
            set_val(HandleRef{w_up, "input_param:Message", 0}, msg_up, true);
            set_val(HandleRef{w_up, "target", 0}, "object:" + std::to_string(dispatcher_id));

            int w_dn = add_node(ctrl, g_wait_msg, "Wait Down");
            set_val(HandleRef{w_dn, "input_param:Message", 0}, msg_dn, true);
            set_val(HandleRef{w_dn, "target", 0}, "object:" + std::to_string(dispatcher_id));

            link(ctrl, entry, HandleRef{w_boot, "input:In", 0});
            link(ctrl, entry, HandleRef{w_death, "input:In", 0});
            link(ctrl, entry, HandleRef{w_cp, "input:In", 0});
            for (int w_stop : stop_waiters) {
                link(ctrl, entry, HandleRef{w_stop, "input:In", 0});
            }

            link(ctrl, HandleRef{w_up, "output:Out", 0}, HandleRef{up_force, "input:Create", 0});
            link(ctrl, HandleRef{w_up, "output:Out", 0}, HandleRef{w_up, "input:In", 0}, 1);
            link(ctrl, HandleRef{up_force, "output:Out1", 0}, HandleRef{wake, "input:In", 0});

            link(ctrl, HandleRef{w_dn, "output:Out", 0}, HandleRef{up_force, "input:Shutdown", 0});
            link(ctrl, HandleRef{w_dn, "output:Out", 0}, HandleRef{wake, "input:In", 0});
            link(ctrl, HandleRef{w_dn, "output:Out", 0}, HandleRef{w_dn, "input:In", 0}, 1);

            link(ctrl, HandleRef{w_boot, "output:Out", 0}, HandleRef{set_sync, "input:In", 0});
            link(ctrl, HandleRef{w_cp, "output:Out", 0}, HandleRef{set_sync, "input:In", 0}, 1);
            link(ctrl, HandleRef{w_cp, "output:Out", 0}, HandleRef{w_cp, "input:In", 0}, 1);
            link(ctrl, HandleRef{w_death, "output:Out", 0}, HandleRef{set_park, "input:In", 0});
            link(ctrl, HandleRef{w_death, "output:Out", 0}, HandleRef{w_boot, "input:In", 0}, 2);
            link(ctrl, HandleRef{w_death, "output:Out", 0}, HandleRef{w_death, "input:In", 0}, 1);
            for (int w_stop : stop_waiters) {
                link(ctrl, HandleRef{w_stop, "output:Out", 0}, HandleRef{set_park, "input:In", 0});
            }

            link(ctrl, HandleRef{set_sync, "output:Out", 0}, HandleRef{stop_cycle, "input:In", 0});
            link(ctrl, HandleRef{set_park, "output:Out", 0}, HandleRef{stop_cycle, "input:In", 0});
            link(ctrl, HandleRef{stop_cycle, "output:Out", 0}, HandleRef{w_up, "input:Stop", 0});
            link(ctrl, HandleRef{stop_cycle, "output:Out", 0}, HandleRef{w_dn, "input:Stop", 0});
            link(ctrl, HandleRef{stop_cycle, "output:Out", 0}, HandleRef{up_force, "input:Shutdown", 0});
            link(ctrl, HandleRef{stop_cycle, "output:Out", 0}, HandleRef{slider, "input:Shutdown", 0});
            link(ctrl, HandleRef{slider, "output:Out2", 0}, HandleRef{phys_plat, "input:Unphysicalize", 0});
            link(ctrl, HandleRef{phys_plat, "output:Out2", 0}, HandleRef{phys_anc, "input:Unphysicalize", 0});
            link(ctrl, HandleRef{phys_anc, "output:Out2", 0}, HandleRef{reset_pos, "input:In", 0});
            link(ctrl, HandleRef{reset_pos, "output:Out", 0}, HandleRef{reset_ori, "input:In", 0});
            link(ctrl, HandleRef{reset_ori, "output:Out", 0}, HandleRef{mode_sw, "input:In", 0});

            HandleRef start_trigger{mode_sw, "output:Out 1", 0};
            if (sector.has_value()) {
                const std::string sec_arr(json_str(lifecycle, "sector_array").value_or("IngameParameter"));
                const int64_t sec_row = json_int(lifecycle, "sector_row").value_or(0);
                const int64_t sec_col = json_int(lifecycle, "sector_column").value_or(1);
                HandleRef ingame_arr = by_name_op(ctrl, sec_arr, t_array);
                int get_sec = add_node(ctrl, g_get_cell, "Read Active Sector", {
                    {"Row Index", std::to_string(sec_row)},
                    {"Column Index", std::to_string(sec_col)},
                });
                wire(ingame_arr, HandleRef{get_sec, "target", 0});
                HandleRef sec_const = add_local(ctrl, t_int, "Target Sector", std::to_string(*sector));
                HandleRef is_sec = add_op(
                    ctrl, op_equal, t_bool, "Is Sector " + std::to_string(*sector),
                    HandleRef{get_sec, "output_param:Cell Value", 0}, sec_const);
                int sec_sw = add_node(ctrl, g_bin_switch, "Sector Match");
                wire(is_sec, HandleRef{sec_sw, "input_param:Condition", 0});
                link(ctrl, HandleRef{mode_sw, "output:Out 1", 0}, HandleRef{get_sec, "input:In", 0});
                link(ctrl, HandleRef{get_sec, "output:Found", 0}, HandleRef{sec_sw, "input:In", 0});
                start_trigger = HandleRef{sec_sw, "output:True", 0};
            }

            link(ctrl, start_trigger, HandleRef{phys_anc, "input:Physicalize", 0});
            link(ctrl, HandleRef{phys_anc, "output:Out1", 0}, HandleRef{phys_plat, "input:Physicalize", 0});
            link(ctrl, HandleRef{phys_plat, "output:Out1", 0}, HandleRef{slider, "input:Create", 0});
            link(ctrl, HandleRef{slider, "output:Out1", 0}, HandleRef{start_cycle, "input:In", 0});
            link(ctrl, HandleRef{slider, "output:Out1", 0}, HandleRef{w_up, "input:In", 0}, 1);
            link(ctrl, HandleRef{slider, "output:Out1", 0}, HandleRef{w_dn, "input:In", 0}, 1);
            continue;
        }

        if (kind == "latch") {
            const LatchSchedule sched = parse_latch_schedule(spec);
            HandleRef graph = add_graph(dispatcher_id, sched.script_name);
            set_script_activity(graph, kStartActivateReset);
            HandleRef start = add_io(graph, "input", "Start", true);

            auto obj_ref = [&](const std::string& name) -> std::string {
                return "object:" + std::to_string(resolve_script_target(by_name, name, "latch"));
            };
            auto emit_event = [&](const std::string& label) -> int {
                const std::string msg_name = sched.id + "_" + label;
                int send = add_node(graph, g_send_msg, msg_name,
                                    {{"Dest", "object:" + std::to_string(dispatcher_id)}});
                set_val(HandleRef{send, "target", 0}, "object:" + std::to_string(dispatcher_id));
                set_val(HandleRef{send, "input_param:Message", 0}, msg_name, true);
                return send;
            };
            auto emit_collider = [&](const std::string& name) -> int {
                auto mit = meshes_by_obj.find(name);
                if (mit == meshes_by_obj.end()) {
                    throw std::invalid_argument("collider mesh '" + name + "' not found in packed level");
                }
                int bb = add_node(graph, g_physicalize, "Lock " + name, {
                    {"Fixed ?", "TRUE"},
                    {"Friction", "0.8"},
                    {"Elasticity", "0.0"},
                    {"Mass", "150"},
                    {"Start Frozen", "FALSE"},
                    {"Enable Collision", "TRUE"},
                    {"Automatic Calculate Mass Center", "TRUE"},
                    {"Linear Speed Dampening", "0.1"},
                    {"Rot Speed Dampening", "0.1"},
                    {"Collision Surface", name + "_Surface"},
                    {"Convex", "object:" + std::to_string(mit->second)},
                });
                set_val(HandleRef{bb, "target", 0}, obj_ref(name));
                return bb;
            };

            int engaged = emit_event("Engaged");
            HandleRef final_out{engaged, "output:Out", 0};
            for (const auto& mv : sched.moves) {
                if (mv.solid == "before") {
                    int gate = emit_collider(mv.target);
                    link(graph, start, HandleRef{gate, "input:Physicalize", 0});
                    start = HandleRef{gate, "output:Out1", 0};
                    link(graph, final_out, HandleRef{gate, "input:Unphysicalize", 0});
                    final_out = HandleRef{gate, "output:Out2", 0};
                }
            }

            int cell = add_node(graph, g_get_cell, "Read sector", {{"Row Index", "0"}, {"Column Index", "1"}});
            wire(by_name_op(graph, "IngameParameter", t_array), HandleRef{cell, "target", 0});
            int sw = add_node(graph, g_bin_switch, "Sector active");
            HandleRef active = add_op(
                graph, op_equal, t_bool, "Current",
                HandleRef{cell, "output_param:Cell Value", 0},
                add_local(graph, t_int, "Sector", std::to_string(sched.sector)));
            wire(active, HandleRef{sw, "input_param:Condition", 0});
            link(graph, start, HandleRef{cell, "input:In", 0}, 75);
            link(graph, HandleRef{cell, "output:Found", 0}, HandleRef{sw, "input:In", 0});
            link(graph, HandleRef{sw, "output:False", 0}, HandleRef{cell, "input:In", 0}, 10);

            const std::size_t n_sens = sched.sensors.size();
            const uint32_t full = (1u << n_sens) - 1u;
            std::vector<uint32_t> masks;
            if (sched.mode == "collect") {
                for (uint32_t m = 0; m < full; ++m) masks.push_back(m);
            } else {
                for (std::size_t i = 0; i < n_sens; ++i) masks.push_back((1u << i) - 1u);
            }

            std::map<std::pair<uint32_t, std::size_t>, int> tests;
            for (uint32_t mask : masks) {
                std::vector<std::size_t> remaining;
                for (std::size_t i = 0; i < n_sens; ++i) {
                    if ((mask & (1u << i)) == 0) remaining.push_back(i);
                }
                const std::size_t limit_cnt = (sched.mode == "collect") ? remaining.size() : std::min<std::size_t>(1, remaining.size());
                for (std::size_t ri = 0; ri < limit_cnt; ++ri) {
                    const std::size_t i = remaining[ri];
                    const auto& sensor = sched.sensors[i];
                    int check = add_node(graph, g_proximity,
                        "Sense " + std::to_string(mask) + ":" + std::to_string(i), {
                            {"Object B", obj_ref(sensor.socket)},
                            {"Distance", format_num_clean(sensor.radius)},
                            {"Barycenter", "FALSE"},
                        });
                    if (sensor.body == "Ball_Wood" || sensor.body == "Ball_Paper" || sensor.body == "Ball_Stone") {
                        HandleRef player = add_op(
                            graph, op_convert, t_entity, "Player",
                            add_local(graph, t_string, "Ball", sensor.body));
                        wire(player, HandleRef{check, "input_param:Object A", 0});
                    } else {
                        set_val(HandleRef{check, "input_param:Object A", 0}, obj_ref(sensor.body));
                    }
                    tests[{mask, i}] = check;
                }
            }

            auto first_in_mask = [&](uint32_t mask) -> int {
                for (std::size_t i = 0; i < n_sens; ++i) {
                    auto it = tests.find({mask, i});
                    if (it != tests.end()) return it->second;
                }
                throw std::runtime_error("latch state machine missing sensor node");
            };

            link(graph, HandleRef{sw, "output:True", 0}, HandleRef{first_in_mask(0), "input:In", 0});
            for (const auto& [key, check] : tests) {
                const uint32_t mask = key.first;
                const std::size_t i = key.second;
                const uint32_t advanced = mask | (1u << i);
                const int hit = (sched.mode == "any" || advanced == full) ? engaged : first_in_mask(advanced);
                int miss = check;
                if (sched.mode == "all") {
                    miss = first_in_mask(0);
                } else if (sched.mode == "any") {
                    miss = (advanced != full) ? first_in_mask(advanced) : first_in_mask(0);
                } else if (sched.mode == "collect") {
                    int next_j = -1;
                    for (std::size_t j = i + 1; j < n_sens; ++j) {
                        auto it = tests.find({mask, j});
                        if (it != tests.end()) { next_j = it->second; break; }
                    }
                    miss = (next_j >= 0) ? next_j : first_in_mask(mask);
                }
                for (const char* pin : {"Out Range", "Exit Range"}) {
                    link(graph, HandleRef{check, std::string("output:") + pin, 0}, HandleRef{miss, "input:In", 0}, 1);
                }
                for (const char* pin : {"In Range", "Enter Range"}) {
                    link(graph, HandleRef{check, std::string("output:") + pin, 0}, HandleRef{hit, "input:In", 0});
                }
            }

            int timer = add_node(graph, g_lin_prog, "Move",
                                 {{"Time", format_num_clean(sched.duration_ms)}, {"A", "0.0"}, {"B", "1.0"}});
            set_bool_val(HandleRef{timer, "local_param:Time Based", 0}, true);
            link(graph, final_out, HandleRef{timer, "input:In", 0});
            HandleRef tick{timer, "output:Loop Out", 0};
            final_out = HandleRef{timer, "output:Out", 0};

            for (const auto& mv : sched.moves) {
                const std::string end_str = format_vec3(mv.to);
                int tween = add_node(graph, g_interp_vec, "Travel " + mv.target,
                                     {{"A", format_vec3(mv.from)}, {"B", end_str}});
                wire(HandleRef{timer, "output_param:Progression", 0}, HandleRef{tween, "input_param:Value", 0});
                link(graph, tick, HandleRef{tween, "input:In", 0});
                int pos = add_node(graph, g_set_pos, "Translate " + mv.target);
                wire(HandleRef{tween, "output_param:C", 0}, HandleRef{pos, "input_param:Position", 0});
                set_val(HandleRef{pos, "target", 0}, obj_ref(mv.target));
                link(graph, HandleRef{tween, "output:Out", 0}, HandleRef{pos, "input:In", 0});
                tick = HandleRef{pos, "output:Out", 0};

                int seat = add_node(graph, g_set_pos, "Dock " + mv.target, {{"Position", end_str}});
                set_val(HandleRef{seat, "target", 0}, obj_ref(mv.target));
                link(graph, final_out, HandleRef{seat, "input:In", 0});
                final_out = HandleRef{seat, "output:Out", 0};
            }
            link(graph, tick, HandleRef{timer, "input:Loop In", 0}, 1);

            for (const auto& mv : sched.moves) {
                if (mv.solid == "after") {
                    int deck = emit_collider(mv.target);
                    link(graph, final_out, HandleRef{deck, "input:Physicalize", 0});
                    final_out = HandleRef{deck, "output:Out1", 0};
                }
            }
            int locked = emit_event("Locked");
            link(graph, final_out, HandleRef{locked, "input:In", 0});
            continue;
        }

        const std::string target_name(json_str(spec, "target").value_or(""));
        const uint32_t target_id = resolve_script_target(by_name, target_name, "target");
        const double init_delay = json_num(spec, "initial_delay_ms").value_or(0.0);
        const bool loop = json_bool(spec, "loop").value_or(true);

        if (kind == "rotate") {
            Vec3d axis{0.0, 1.0, 0.0};
            if (yyjson_val* av = yyjson_obj_get(spec, "axis")) axis = parse_vec3(av, "axis");
            const double alen = v_len(axis);
            if (alen < 1e-6) throw std::invalid_argument("rotate axis must be non-zero");
            axis = {axis.x / alen, axis.y / alen, axis.z / alen};
            double angle_deg = 360.0;
            double period_ms = 6000.0;
            if (yyjson_val* dps_v = yyjson_obj_get(spec, "deg_per_sec"); dps_v && !yyjson_is_null(dps_v)) {
                const double dps = yyjson_get_num(dps_v);
                if (!std::isfinite(dps) || std::abs(dps) <= 1e-6) {
                    throw std::invalid_argument("rotate deg_per_sec must be non-zero");
                }
                angle_deg = (dps > 0.0) ? 360.0 : -360.0;
                period_ms = (360.0 / std::abs(dps)) * 1000.0;
            } else {
                angle_deg = json_num(spec, "angle_deg").value_or(360.0);
                period_ms = json_num(spec, "period_ms").value_or(6000.0);
            }
            if (!std::isfinite(period_ms) || period_ms <= 0.0) {
                throw std::invalid_argument("rotate period_ms must be positive");
            }
            const double angle_rad = angle_deg * 3.14159265358979323846 / 180.0;

            HandleRef script = add_graph(dispatcher_id, sname);
            set_script_activity(script);
            HandleRef prev_out = add_io(script, "input", "Start", true);
            if (init_delay > 0.0) {
                int w = add_node(script, g_delayer, "Phase Offset", {{"Time to Wait", format_f1(init_delay)}});
                link(script, prev_out, HandleRef{w, "input:In", 0});
                prev_out = HandleRef{w, "output:Out", 0};
            }
            int prog = add_node(script, g_lin_prog, "Rotate Prog",
                                {{"Time", format_f1(period_ms)}, {"A", "0.0"}, {"B", format_f4(angle_rad)}});
            set_bool_val(HandleRef{prog, "local_param:Time Based", 0}, true);
            int rot_step = add_node(script, g_rotate, "Rotate Step", {{"Axis Of Rotation", format_vec3(axis)}});
            set_bool_val(HandleRef{rot_step, "input_param:Hierarchy", 0}, true);
            set_val(HandleRef{rot_step, "target", 0}, "object:" + std::to_string(target_id));
            wire(HandleRef{prog, "output_param:Delta", 0}, HandleRef{rot_step, "input_param:Angle Of Rotation", 0});
            int rot_fin = add_node(script, g_rotate, "Rotate Finish", {{"Axis Of Rotation", format_vec3(axis)}});
            set_bool_val(HandleRef{rot_fin, "input_param:Hierarchy", 0}, true);
            set_val(HandleRef{rot_fin, "target", 0}, "object:" + std::to_string(target_id));
            wire(HandleRef{prog, "output_param:Delta", 0}, HandleRef{rot_fin, "input_param:Angle Of Rotation", 0});
            link(script, prev_out, HandleRef{prog, "input:In", 0});
            link(script, HandleRef{prog, "output:Loop Out", 0}, HandleRef{rot_step, "input:In", 0});
            link(script, HandleRef{rot_step, "output:Out", 0}, HandleRef{prog, "input:Loop In", 0}, 1);
            link(script, HandleRef{prog, "output:Out", 0}, HandleRef{rot_fin, "input:In", 0});
            if (loop) link(script, HandleRef{rot_fin, "output:Out", 0}, HandleRef{prog, "input:In", 0}, 1);
            continue;
        }

        std::vector<ScriptLeg> legs;
        if (kind == "shuttle") {
            legs = build_shuttle_legs(spec);
        } else if (kind == "bob") {
            legs = build_bob_legs(spec);
        } else if (kind == "waypoints") {
            legs = build_waypoint_legs(spec);
        } else {
            throw std::invalid_argument("unknown script kind: " + kind);
        }
        if (legs.empty()) continue;

        HandleRef script = add_graph(dispatcher_id, sname);
        set_script_activity(script);
        HandleRef prev_out = add_io(script, "input", "Start", true);
        if (init_delay > 0.0) {
            int init_pos = add_node(script, g_set_pos, "Init Pos", {{"Position", format_vec3(legs[0].start)}});
            set_val(HandleRef{init_pos, "target", 0}, "object:" + std::to_string(target_id));
            int init_wait = add_node(script, g_delayer, "Phase Offset", {{"Time to Wait", format_f1(init_delay)}});
            link(script, prev_out, HandleRef{init_pos, "input:In", 0});
            link(script, HandleRef{init_pos, "output:Out", 0}, HandleRef{init_wait, "input:In", 0});
            prev_out = HandleRef{init_wait, "output:Out", 0};
        }

        HandleRef first_leg_in{};
        bool have_first = false;
        for (std::size_t li = 0; li < legs.size(); ++li) {
            const auto& lg = legs[li];
            const std::string p0 = format_vec3(lg.start);
            const std::string p1 = format_vec3(lg.end);
            int prog = add_node(script, g_lin_prog, "Leg " + std::to_string(li) + " Prog",
                                {{"Time", format_f1(lg.ms)}, {"A", "0.0"}, {"B", "1.0"}});
            set_bool_val(HandleRef{prog, "local_param:Time Based", 0}, true);
            int interp = add_node(script, g_interp_vec, "Leg " + std::to_string(li) + " Interp",
                                  {{"A", p0}, {"B", p1}});
            wire(HandleRef{prog, "output_param:Progression", 0}, HandleRef{interp, "input_param:Value", 0});
            int setpos = add_node(script, g_set_pos, "Leg " + std::to_string(li) + " Move");
            set_val(HandleRef{setpos, "target", 0}, "object:" + std::to_string(target_id));
            wire(HandleRef{interp, "output_param:C", 0}, HandleRef{setpos, "input_param:Position", 0});
            link(script, HandleRef{prog, "output:Loop Out", 0}, HandleRef{interp, "input:In", 0});
            link(script, HandleRef{interp, "output:Out", 0}, HandleRef{setpos, "input:In", 0});
            link(script, HandleRef{setpos, "output:Out", 0}, HandleRef{prog, "input:Loop In", 0}, 1);
            if (!have_first) {
                first_leg_in = HandleRef{prog, "input:In", 0};
                have_first = true;
            }
            link(script, prev_out, HandleRef{prog, "input:In", 0});
            HandleRef leg_out{prog, "output:Out", 0};
            if (lg.dwell_ms > 0.0) {
                int snap = add_node(script, g_set_pos, "Leg " + std::to_string(li) + " Snap", {{"Position", p1}});
                set_val(HandleRef{snap, "target", 0}, "object:" + std::to_string(target_id));
                int wait = add_node(script, g_delayer, "Leg " + std::to_string(li) + " Dwell",
                                    {{"Time to Wait", format_f1(lg.dwell_ms)}});
                link(script, leg_out, HandleRef{snap, "input:In", 0});
                link(script, HandleRef{snap, "output:Out", 0}, HandleRef{wait, "input:In", 0});
                leg_out = HandleRef{wait, "output:Out", 0};
            } else if (!loop && li + 1 == legs.size()) {
                int snap = add_node(script, g_set_pos, "Leg " + std::to_string(li) + " Snap", {{"Position", p1}});
                set_val(HandleRef{snap, "target", 0}, "object:" + std::to_string(target_id));
                link(script, leg_out, HandleRef{snap, "input:In", 0});
                leg_out = HandleRef{snap, "output:Out", 0};
            }
            prev_out = leg_out;
        }
        if (loop && have_first) {
            link(script, prev_out, first_leg_in, 1);
        }
    }

    yyjson_mut_obj_add_val(pdoc.get(), proot, "operations", ops);
    const auto plan_path = stage_dir / "scripts_plan.json";
    write_text_atomic(plan_path, pdoc.dump(true));
    (void)nmo.run({"patch", "apply", plan_path.string()});
}

// ---------------------------------------------------------------------------
// 2. data_arrays.json application via `nmo data fill`
// ---------------------------------------------------------------------------

void apply_data_arrays_file(
    const std::filesystem::path& nmo_in,
    const std::filesystem::path& nmo_out,
    yyjson_val* arrays_root,
    const std::filesystem::path& stage_dir,
    const Nmo& nmo) {
    yyjson_val* arrs = yyjson_obj_get(arrays_root, "arrays");
    std::vector<yyjson_val*> active;
    bool need_meshes = false;
    if (arrs && yyjson_is_arr(arrs)) {
        std::size_t ai = 0, am = 0;
        yyjson_val* arr = nullptr;
        yyjson_arr_foreach(arrs, ai, am, arr) {
            yyjson_val* cols = yyjson_obj_get(arr, "columns");
            if (!cols || !yyjson_is_arr(cols) || yyjson_arr_size(cols) == 0) continue;
            active.push_back(arr);
            if (yyjson_val* rows = yyjson_obj_get(arr, "rows"); rows && yyjson_is_arr(rows)) {
                std::size_t ri = 0, rm = 0;
                yyjson_val* row = nullptr;
                yyjson_arr_foreach(rows, ri, rm, row) {
                    if (!yyjson_is_arr(row)) continue;
                    std::size_t ci = 0, cm = 0;
                    yyjson_val* cell = nullptr;
                    yyjson_arr_foreach(row, ci, cm, cell) {
                        if (yyjson_is_obj(cell) && (yyjson_obj_get(cell, "of_entity") ||
                            (yyjson_obj_get(cell, "object") && yyjson_is_obj(yyjson_obj_get(cell, "object")) &&
                             yyjson_obj_get(yyjson_obj_get(cell, "object"), "of_entity")))) {
                            need_meshes = true;
                        }
                    }
                }
            }
        }
    }
    if (active.empty()) {
        if (nmo_in != nmo_out) std::filesystem::copy_file(nmo_in, nmo_out, std::filesystem::copy_options::overwrite_existing);
        return;
    }

    auto anchors = AnchorIndex::build(nmo_in, nmo, need_meshes);
    std::filesystem::path current = nmo_in;
    for (std::size_t idx = 0; idx < active.size(); ++idx) {
        yyjson_val* arr = active[idx];
        const uint32_t array_id = anchors.resolve(yyjson_obj_get(arr, "target"));
        yyjson_val* cols = yyjson_obj_get(arr, "columns");

        JsonMutDoc tdoc;
        yyjson_mut_val* troot = yyjson_mut_obj(tdoc.get());
        yyjson_mut_doc_set_root(tdoc.get(), troot);
        yyjson_mut_val* fcols = yyjson_mut_arr(tdoc.get());
        std::vector<std::string> col_types;
        {
            std::size_t ci = 0, cm = 0;
            yyjson_val* c = nullptr;
            yyjson_arr_foreach(cols, ci, cm, c) {
                const std::string cname(json_str(c, "name").value_or(""));
                const std::string ctype(json_str(c, "type").value_or(""));
                col_types.push_back(ctype);
                yyjson_mut_val* co = yyjson_mut_obj(tdoc.get());
                yyjson_mut_obj_add_strcpy(tdoc.get(), co, "name", cname.c_str());
                yyjson_mut_obj_add_strcpy(tdoc.get(), co, "type", ctype.c_str());
                if (ctype == "parameter") {
                    if (auto ps = json_str(c, "parameter"); ps && !ps->empty()) {
                        yyjson_mut_obj_add_strn(tdoc.get(), co, "parameter", ps->data(), ps->size());
                    }
                }
                yyjson_mut_arr_append(fcols, co);
            }
        }
        yyjson_mut_val* frows = yyjson_mut_arr(tdoc.get());
        if (yyjson_val* rows = yyjson_obj_get(arr, "rows"); rows && yyjson_is_arr(rows)) {
            std::size_t ri = 0, rm = 0;
            yyjson_val* row = nullptr;
            yyjson_arr_foreach(rows, ri, rm, row) {
                if (!yyjson_is_arr(row)) continue;
                yyjson_mut_val* orow = yyjson_mut_arr(tdoc.get());
                std::size_t ci = 0, cm = 0;
                yyjson_val* val = nullptr;
                yyjson_arr_foreach(row, ci, cm, val) {
                    const std::string ct = ci < col_types.size() ? col_types[ci] : "";
                    if (ct == "object") {
                        if (yyjson_is_null(val)) {
                            yyjson_mut_arr_add_str(tdoc.get(), orow, "object:0");
                        } else if (yyjson_is_obj(val)) {
                            std::string s = "object:" + std::to_string(anchors.resolve(val));
                            yyjson_mut_arr_add_strcpy(tdoc.get(), orow, s.c_str());
                        } else {
                            std::string s = json_scalar_value_string(val);
                            yyjson_mut_arr_add_strcpy(tdoc.get(), orow, s.c_str());
                        }
                    } else if (ct == "parameter") {
                        if (yyjson_is_obj(val) && yyjson_obj_get(val, "object")) {
                            yyjson_val* ao = yyjson_obj_get(val, "object");
                            std::string s = yyjson_is_null(ao) ? "0" : std::to_string(anchors.resolve(ao));
                            yyjson_mut_arr_add_strcpy(tdoc.get(), orow, s.c_str());
                        } else {
                            std::string s = json_scalar_value_string(val);
                            yyjson_mut_arr_add_strcpy(tdoc.get(), orow, s.c_str());
                        }
                    } else if (ct == "string") {
                        std::string s = json_scalar_value_string(val);
                        yyjson_mut_arr_add_strcpy(tdoc.get(), orow, s.c_str());
                    } else if (yyjson_is_null(val)) {
                        yyjson_mut_arr_add_int(tdoc.get(), orow, 0);
                    } else {
                        yyjson_mut_arr_append(orow, yyjson_val_mut_copy(tdoc.get(), val));
                    }
                }
                yyjson_mut_arr_append(frows, orow);
            }
        }
        yyjson_mut_obj_add_val(tdoc.get(), troot, "columns", fcols);
        yyjson_mut_obj_add_val(tdoc.get(), troot, "rows", frows);
        const auto table_path = stage_dir / ("data_table_" + std::to_string(idx) + ".json");
        write_text_atomic(table_path, tdoc.dump(false));
        const auto nxt = (idx + 1 == active.size())
                             ? nmo_out
                             : (stage_dir / ("data_step_" + std::to_string(idx) + ".nmo"));
        (void)nmo.run({"data", "fill", "--id", std::to_string(array_id), "--table", table_path.string(),
                       current.string(), "-o", nxt.string()});
        current = nxt;
    }
}

// ---------------------------------------------------------------------------
// 3. script_graphs.json two-pass v2 patch plan application
// ---------------------------------------------------------------------------

void apply_script_graphs_file(
    const std::filesystem::path& nmo_in,
    const std::filesystem::path& nmo_out,
    yyjson_val* graphs_root,
    const std::filesystem::path& stage_dir,
    const Nmo& nmo) {
    yyjson_val* scripts = yyjson_obj_get(graphs_root, "scripts");
    if (!scripts || !yyjson_is_arr(scripts) || yyjson_arr_size(scripts) == 0) {
        if (nmo_in != nmo_out) std::filesystem::copy_file(nmo_in, nmo_out, std::filesystem::copy_options::overwrite_existing);
        return;
    }

    auto anchors = AnchorIndex::build(nmo_in, nmo, true);
    JsonMutDoc pdoc;
    yyjson_mut_val* proot = yyjson_mut_obj(pdoc.get());
    yyjson_mut_doc_set_root(pdoc.get(), proot);
    yyjson_mut_obj_add_int(pdoc.get(), proot, "version", 2);
    auto ins = nmo_in.string();
    auto outs = nmo_out.string();
    yyjson_mut_obj_add_strcpy(pdoc.get(), proot, "input", ins.c_str());
    yyjson_mut_obj_add_strcpy(pdoc.get(), proot, "output", outs.c_str());
    yyjson_mut_val* ops = yyjson_mut_arr(pdoc.get());

    int op_count = 0;
    auto append_op = [&](yyjson_mut_val* op) -> int {
        yyjson_mut_arr_append(ops, op);
        return op_count++;
    };

    std::map<std::string, HandleRef> sym_handles;
    std::vector<std::pair<yyjson_val*, HandleRef>> all_nodes;
    struct CreatedOp {
        yyjson_val* spec;
        int op_idx;
        HandleRef graph_ref;
    };
    std::vector<CreatedOp> created_ops;

    auto emit_bytes_op = [&](const HandleRef& pref, const std::string& raw_hex) {
        yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), op, "op", "set_parameter_bytes");
        add_ref_fields(pdoc.get(), op, "parameter", pref);
        yyjson_mut_obj_add_strcpy(pdoc.get(), op, "hex", raw_hex.c_str());
        yyjson_mut_obj_add_bool(pdoc.get(), op, "resize", true);
        append_op(op);
    };

    auto emit_param_val = [&](const HandleRef& pref, yyjson_val* spec) {
        if (!spec || !yyjson_is_obj(spec)) return;
        if (yyjson_val* bv = yyjson_obj_get(spec, "bool")) {
            const bool flag = yyjson_is_bool(bv) ? yyjson_get_bool(bv)
                            : yyjson_is_int(bv) ? (yyjson_get_sint(bv) != 0)
                            : yyjson_is_uint(bv) ? (yyjson_get_uint(bv) != 0)
                            : false;
            emit_bytes_op(pref, pack_le_u32(flag ? 1u : 0u));
            return;
        }
        if (yyjson_val* iv = yyjson_obj_get(spec, "int")) {
            if (!yyjson_is_int(iv) && !yyjson_is_uint(iv)) {
                throw std::invalid_argument("parameter 'int' expects an integer");
            }
            const int64_t ival = yyjson_is_int(iv) ? yyjson_get_sint(iv)
                                                   : static_cast<int64_t>(yyjson_get_uint(iv));
            emit_bytes_op(pref, pack_le_i32(static_cast<int32_t>(ival)));
            return;
        }
        if (yyjson_val* fv = yyjson_obj_get(spec, "float")) {
            if (!yyjson_is_num(fv)) throw std::invalid_argument("parameter 'float' expects a number");
            emit_bytes_op(pref, pack_le_f32_one(yyjson_get_num(fv), "float"));
            return;
        }
        for (const auto& [fk, fcnt] : std::array<std::pair<const char*, std::size_t>, 4>{
                 {{"vec2", 2}, {"vec3", 3}, {"vec4", 4}, {"matrix", 16}}}) {
            if (yyjson_val* seq = yyjson_obj_get(spec, fk)) {
                emit_bytes_op(pref, pack_le_f32_seq(seq, fcnt, fk));
                return;
            }
        }
        if (yyjson_val* sv = yyjson_obj_get(spec, "string")) {
            std::string s = yyjson_is_str(sv)
                ? std::string(yyjson_get_str(sv), yyjson_get_len(sv))
                : json_scalar_value_string(sv);
            s.push_back('\0');
            emit_bytes_op(pref, bytes_to_hex(reinterpret_cast<const uint8_t*>(s.data()), s.size()));
            return;
        }
        if (yyjson_val* hv = yyjson_obj_get(spec, "hex")) {
            if (yyjson_is_str(hv)) {
                std::string raw_hex = trim_ws({yyjson_get_str(hv), yyjson_get_len(hv)});
                if (!raw_hex.empty()) emit_bytes_op(pref, raw_hex);
            }
            return;
        }
        if (yyjson_val* g = yyjson_obj_get(spec, "graph_ref"); g && yyjson_is_str(g)) {
            const std::string key(yyjson_get_str(g), yyjson_get_len(g));
            auto it = sym_handles.find(key);
            if (it == sym_handles.end()) throw std::runtime_error("unknown graph_ref: " + key);
            yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), op, "op", "set_parameter_object");
            add_ref_fields(pdoc.get(), op, "parameter", pref);
            add_ref_fields(pdoc.get(), op, "object", it->second);
            append_op(op);
            return;
        }
        if (yyjson_val* obj_v = yyjson_obj_get(spec, "object")) {
            if (!yyjson_is_null(obj_v)) {
                const uint32_t oid = anchors.resolve(obj_v);
                if (oid != 0) {
                    yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
                    yyjson_mut_obj_add_str(pdoc.get(), op, "op", "set_parameter_object");
                    add_ref_fields(pdoc.get(), op, "parameter", pref);
                    yyjson_mut_obj_add_uint(pdoc.get(), op, "object_id", oid);
                    append_op(op);
                }
            }
            return;
        }
        if (yyjson_val* msg = yyjson_obj_get(spec, "message"); msg && yyjson_is_str(msg)) {
            if (yyjson_get_len(msg) == 0) return;
            yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), op, "op", "set_parameter_value");
            add_ref_fields(pdoc.get(), op, "parameter", pref);
            yyjson_mut_obj_add_strn(pdoc.get(), op, "value", yyjson_get_str(msg), yyjson_get_len(msg));
            yyjson_mut_val* me = yyjson_mut_obj_add_obj(pdoc.get(), op, "manager_entry");
            yyjson_mut_obj_add_str(pdoc.get(), me, "policy", "create_missing");
            yyjson_mut_obj_add_str(pdoc.get(), me, "schema", "message");
            append_op(op);
            return;
        }
        if (yyjson_val* mgr = yyjson_obj_get(spec, "manager"); mgr && yyjson_is_obj(mgr)) {
            const std::string mguid = normalize_guid(json_str(mgr, "guid").value_or(""));
            const int64_t mval = json_int(mgr, "value").value_or(0);
            yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), op, "op", "set_parameter_value");
            add_ref_fields(pdoc.get(), op, "parameter", pref);
            std::string v = "manager" + mguid + " = " + std::to_string(mval);
            yyjson_mut_obj_add_strcpy(pdoc.get(), op, "value", v.c_str());
            append_op(op);
            return;
        }
        if (yyjson_val* oa = yyjson_obj_get(spec, "object_array"); oa && yyjson_is_arr(oa)) {
            if (yyjson_arr_size(oa) == 0) return;
            std::ostringstream oss;
            std::size_t i = 0, m = 0;
            yyjson_val* item = nullptr;
            yyjson_arr_foreach(oa, i, m, item) {
                if (yyjson_is_obj(item) && yyjson_obj_get(item, "graph_ref")) {
                    throw std::invalid_argument(
                        "object_array element with internal graph_ref cannot be encoded as a static numeric object ID");
                }
                if (i > 0) oss << ",";
                oss << (yyjson_is_null(item) ? 0u : anchors.resolve(item));
            }
            yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), op, "op", "set_parameter_value");
            add_ref_fields(pdoc.get(), op, "parameter", pref);
            std::string v = oss.str();
            yyjson_mut_obj_add_strcpy(pdoc.get(), op, "value", v.c_str());
            append_op(op);
            return;
        }
        if (auto sh = json_str(spec, "subchunk_hex"); sh && !sh->empty()) {
            yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), op, "op", "set_parameter_subchunk");
            add_ref_fields(pdoc.get(), op, "parameter", pref);
            yyjson_mut_obj_add_strn(pdoc.get(), op, "hex", sh->data(), sh->size());
            append_op(op);
            return;
        }
        if (auto bh = json_str(spec, "buffer_hex"); bh && !bh->empty()) {
            emit_bytes_op(pref, trim_ws(*bh));
            return;
        }
        if (yyjson_val* val = yyjson_obj_get(spec, "value")) {
            yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), op, "op", "set_parameter_value");
            add_ref_fields(pdoc.get(), op, "parameter", pref);
            if (yyjson_is_bool(val)) {
                yyjson_mut_obj_add_str(pdoc.get(), op, "value", yyjson_get_bool(val) ? "TRUE" : "FALSE");
            } else {
                std::string s = json_scalar_value_string(val);
                if (s.empty()) return;
                yyjson_mut_obj_add_strcpy(pdoc.get(), op, "value", s.c_str());
            }
            append_op(op);
        }
    };

    auto emit_param = [&](const HandleRef& node_ref, yyjson_val* param, const char* def_kind) {
        if (auto ref_s = json_str(param, "ref"); ref_s.has_value()) {
            auto it = sym_handles.find(std::string(*ref_s));
            if (it == sym_handles.end()) throw std::runtime_error("listed parameter ref not found: " + std::string(*ref_s));
            yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), op, "op", "list_parameter");
            add_ref_fields(pdoc.get(), op, "behavior", node_ref);
            add_ref_fields(pdoc.get(), op, "parameter", it->second);
            append_op(op);
            return;
        }
        const std::string kind(json_str(param, "kind").value_or(def_kind));
        std::string name(json_str(param, "name").value_or(""));
        if (name.empty()) {
            if (auto sym = json_str(param, "sym"); sym && !sym->empty()) {
                name = std::string(*sym);
            } else if (kind == "local") {
                name = "Local";
            } else if (kind == "in") {
                name = "In";
            } else if (kind == "out") {
                name = "Out";
            } else if (kind == "shared") {
                name = "Shared";
            } else if (kind == "target") {
                name = "Target";
            } else {
                name = "Parameter";
            }
        }
        yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), op, "op", "add_parameter");
        add_ref_fields(pdoc.get(), op, "owner", node_ref);
        yyjson_mut_obj_add_strcpy(pdoc.get(), op, "kind", kind.c_str());
        yyjson_mut_obj_add_strcpy(pdoc.get(), op, "name", name.c_str());
        if (kind != "this") {
            std::string tg = normalize_guid(json_str(param, "type_guid").value_or(""));
            yyjson_mut_obj_add_strcpy(pdoc.get(), op, "type_guid", tg.c_str());
        }
        HandleRef ph{append_op(op), "parameter", 0};
        if (auto sym = json_str(param, "sym"); sym && !sym->empty()) sym_handles[std::string(*sym)] = ph;
        if ((kind == "in" || kind == "shared" || kind == "target") && json_bool(param, "disabled").value_or(false)) {
            yyjson_mut_val* da = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), da, "op", "set_attributes");
            add_ref_fields(pdoc.get(), da, "target", ph);
            yyjson_mut_obj_add_str(pdoc.get(), da, "kind", "input");
            yyjson_mut_obj_add_bool(pdoc.get(), da, "disabled", true);
            append_op(da);
        }
    };

    std::function<void(yyjson_val*, const std::optional<HandleRef>&)> build_node;
    build_node = [&](yyjson_val* node, const std::optional<HandleRef>& parent_ref) {
        const std::string kind(json_str(node, "kind").value_or("graph"));
        const std::string name(json_str(node, "name").value_or(""));
        yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
        if (kind == "bb") {
            yyjson_mut_obj_add_str(pdoc.get(), op, "op", "add_node");
            add_ref_fields(pdoc.get(), op, "behavior", *parent_ref);
            std::string bg = normalize_guid(json_str(node, "block_guid").value_or(""));
            yyjson_mut_obj_add_strcpy(pdoc.get(), op, "guid", bg.c_str());
            yyjson_mut_obj_add_bool(pdoc.get(), op, "exact_structure", true);
            if (!name.empty()) yyjson_mut_obj_add_strcpy(pdoc.get(), op, "name", name.c_str());
        } else {
            yyjson_mut_obj_add_str(pdoc.get(), op, "op", "add_graph");
            if (parent_ref.has_value() && (parent_ref->op_idx >= 0 || parent_ref->numeric_id != 0)) {
                add_ref_fields(pdoc.get(), op, "behavior", *parent_ref);
            }
            if (!name.empty()) yyjson_mut_obj_add_strcpy(pdoc.get(), op, "name", name.c_str());
        }
        HandleRef nref{append_op(op), "node", 0};
        HandleRef enc = (kind == "bb" && parent_ref.has_value() && parent_ref->op_idx >= 0) ? *parent_ref : nref;
        all_nodes.emplace_back(node, enc);
        if (auto sym = json_str(node, "sym"); sym && !sym->empty()) sym_handles[std::string(*sym)] = nref;

        {
            yyjson_mut_val* sa = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), sa, "op", "set_attributes");
            add_ref_fields(pdoc.get(), sa, "target", nref);
            yyjson_mut_obj_add_str(pdoc.get(), sa, "kind", "behavior");
            yyjson_mut_obj_add_int(pdoc.get(), sa, "flags", json_int(node, "flags").value_or(0));
            yyjson_mut_obj_add_int(pdoc.get(), sa, "priority", json_int(node, "priority").value_or(0));
            yyjson_mut_obj_add_int(pdoc.get(), sa, "compatible_class", json_int(node, "compatible_class").value_or(0));
            yyjson_mut_obj_add_int(pdoc.get(), sa, "block_version", json_int(node, "block_version").value_or(0));
            yyjson_mut_obj_add_int(pdoc.get(), sa, "runtime_flags", json_int(node, "runtime_flags").value_or(0));
            yyjson_mut_obj_add_int(pdoc.get(), sa, "activity_flags", json_int(node, "activity_flags").value_or(0));
            yyjson_mut_obj_add_bool(pdoc.get(), sa, "has_activity", json_bool(node, "has_activity").value_or(false));
            append_op(sa);
        }

        for (const auto& [io_kind, key] : std::vector<std::pair<const char*, const char*>>{{"input", "inputs"}, {"output", "outputs"}}) {
            if (yyjson_val* arr = yyjson_obj_get(node, key); arr && yyjson_is_arr(arr)) {
                std::size_t ii = 0, im = 0;
                yyjson_val* io_item = nullptr;
                yyjson_arr_foreach(arr, ii, im, io_item) {
                    std::string ioname(json_str(io_item, "name").value_or(""));
                    if (ioname.empty()) ioname = (std::strcmp(io_kind, "input") == 0) ? "In" : "Out";
                    yyjson_mut_val* iop = yyjson_mut_obj(pdoc.get());
                    yyjson_mut_obj_add_str(pdoc.get(), iop, "op", "add_io");
                    add_ref_fields(pdoc.get(), iop, "behavior", nref);
                    yyjson_mut_obj_add_str(pdoc.get(), iop, "kind", io_kind);
                    yyjson_mut_obj_add_strcpy(pdoc.get(), iop, "name", ioname.c_str());
                    HandleRef ioh{append_op(iop), "io", 0};
                    if (auto sym = json_str(io_item, "sym"); sym && !sym->empty()) sym_handles[std::string(*sym)] = ioh;
                    if (json_bool(io_item, "active").value_or(false)) {
                        yyjson_mut_val* ia = yyjson_mut_obj(pdoc.get());
                        yyjson_mut_obj_add_str(pdoc.get(), ia, "op", "set_attributes");
                        add_ref_fields(pdoc.get(), ia, "target", ioh);
                        yyjson_mut_obj_add_str(pdoc.get(), ia, "kind", "io");
                        yyjson_mut_obj_add_bool(pdoc.get(), ia, "active", true);
                        append_op(ia);
                    }
                }
            }
        }

        if (yyjson_val* tp = yyjson_obj_get(node, "target_parameter"); tp && yyjson_is_obj(tp)) {
            emit_param(nref, tp, "target");
        }
        auto emit_list = [&](const char* key, const char* defk) {
            if (yyjson_val* arr = yyjson_obj_get(node, key); arr && yyjson_is_arr(arr)) {
                std::size_t pi = 0, pm = 0;
                yyjson_val* p = nullptr;
                yyjson_arr_foreach(arr, pi, pm, p) {
                    const char* k = (std::strcmp(defk, "in") == 0 && json_bool(p, "shared").value_or(false)) ? "shared" : defk;
                    emit_param(nref, p, k);
                }
            }
        };
        if (kind == "bb") {
            emit_list("in_parameters", "in");
            emit_list("out_parameters", "out");
            emit_list("local_parameters", "local");
        } else {
            emit_list("local_parameters", "local");
            if (yyjson_val* subs = yyjson_obj_get(node, "sub_behaviors"); subs && yyjson_is_arr(subs)) {
                std::size_t si = 0, sm = 0;
                yyjson_val* sub = nullptr;
                yyjson_arr_foreach(subs, si, sm, sub) build_node(sub, nref);
            }
            emit_list("in_parameters", "in");
            emit_list("out_parameters", "out");
        }
    };

    // Pass 1a
    {
        std::size_t si = 0, sm = 0;
        yyjson_val* sc = nullptr;
        yyjson_arr_foreach(scripts, si, sm, sc) {
            std::optional<HandleRef> oref;
            if (yyjson_val* oa = yyjson_obj_get(sc, "owner"); oa && !yyjson_is_null(oa)) {
                const uint32_t oid = anchors.resolve(oa);
                if (oid != 0) oref = HandleRef{-1, "", oid};
            }
            build_node(sc, oref);
        }
    }

    // Pass 1b: operations
    for (const auto& [node, _] : all_nodes) {
        yyjson_val* nops = yyjson_obj_get(node, "operations");
        if (!nops || !yyjson_is_arr(nops) || yyjson_arr_size(nops) == 0) continue;
        const HandleRef pref = sym_handles.at(std::string(json_str(node, "sym").value_or("")));
        std::size_t oi = 0, om = 0;
        yyjson_val* ospec = nullptr;
        yyjson_arr_foreach(nops, oi, om, ospec) {
            yyjson_mut_val* aop = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), aop, "op", "add_operation");
            add_ref_fields(pdoc.get(), aop, "parent", pref);
            std::string og = normalize_guid(json_str(ospec, "operation_guid").value_or(""));
            yyjson_mut_obj_add_strcpy(pdoc.get(), aop, "operation_guid", og.c_str());
            yyjson_val* out_s = yyjson_obj_get(ospec, "out");
            yyjson_val* in1_s = yyjson_obj_get(ospec, "in1");
            yyjson_val* in2_s = yyjson_obj_get(ospec, "in2");
            auto add_tg = [&](yyjson_val* s, const char* fk) {
                if (auto g = json_str(s, "type_guid"); g && !is_null_guid(*g)) {
                    std::string ng = normalize_guid(*g);
                    yyjson_mut_obj_add_strcpy(pdoc.get(), aop, fk, ng.c_str());
                }
            };
            add_tg(out_s, "result_type_guid");
            add_tg(in1_s, "in1_type_guid");
            add_tg(in2_s, "in2_type_guid");
            const int oidx = append_op(aop);
            if (auto sym = json_str(ospec, "sym"); sym && !sym->empty()) sym_handles[std::string(*sym)] = HandleRef{oidx, "operation", 0};
            if (auto sym = json_str(in1_s, "sym"); sym && !sym->empty()) sym_handles[std::string(*sym)] = HandleRef{oidx, "in1", 0};
            if (auto sym = json_str(in2_s, "sym"); sym && !sym->empty()) sym_handles[std::string(*sym)] = HandleRef{oidx, "in2", 0};
            if (auto sym = json_str(out_s, "sym"); sym && !sym->empty()) sym_handles[std::string(*sym)] = HandleRef{oidx, "out", 0};
            created_ops.push_back({ospec, oidx, pref});
        }
    }

    auto wire_slot = [&](const HandleRef& gref, const HandleRef& dst, yyjson_val* slot_spec) {
        if (!slot_spec || !yyjson_is_obj(slot_spec)) return;
        if (auto src = json_str(slot_spec, "source"); src && !src->empty()) {
            auto it = sym_handles.find(std::string(*src));
            if (it == sym_handles.end()) throw std::runtime_error("unknown parameter source: " + std::string(*src));
            yyjson_mut_val* cp = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), cp, "op", "connect_parameter");
            add_ref_fields(pdoc.get(), cp, "source", it->second);
            add_ref_fields(pdoc.get(), cp, "target", dst);
            append_op(cp);
            return;
        }
        if (yyjson_val* inl = yyjson_obj_get(slot_spec, "inline_value"); inl && yyjson_is_obj(inl)) {
            std::string tg = normalize_guid(json_str(inl, "type_guid").value_or(json_str(slot_spec, "type_guid").value_or("")));
            std::string nm(json_str(inl, "name").value_or(json_str(slot_spec, "name").value_or("")));
            if (nm.empty()) {
                if (auto sym = json_str(inl, "sym"); sym && !sym->empty()) {
                    nm = std::string(*sym);
                } else {
                    nm = "Local";
                }
            }
            yyjson_mut_val* ap = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), ap, "op", "add_parameter");
            add_ref_fields(pdoc.get(), ap, "owner", gref);
            yyjson_mut_obj_add_str(pdoc.get(), ap, "kind", "local");
            yyjson_mut_obj_add_strcpy(pdoc.get(), ap, "name", nm.c_str());
            yyjson_mut_obj_add_strcpy(pdoc.get(), ap, "type_guid", tg.c_str());
            HandleRef sh{append_op(ap), "parameter", 0};
            emit_param_val(sh, inl);
            yyjson_mut_val* cp = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), cp, "op", "connect_parameter");
            add_ref_fields(pdoc.get(), cp, "source", sh);
            add_ref_fields(pdoc.get(), cp, "target", dst);
            append_op(cp);
        }
    };

    // Pass 2a
    for (const auto& co : created_ops) {
        wire_slot(co.graph_ref, HandleRef{co.op_idx, "in1", 0}, yyjson_obj_get(co.spec, "in1"));
        wire_slot(co.graph_ref, HandleRef{co.op_idx, "in2", 0}, yyjson_obj_get(co.spec, "in2"));
    }
    for (const auto& [node, gref] : all_nodes) {
        if (yyjson_val* tp = yyjson_obj_get(node, "target_parameter"); tp && yyjson_is_obj(tp)) {
            if (auto sym = json_str(tp, "sym"); sym && !sym->empty()) wire_slot(gref, sym_handles.at(std::string(*sym)), tp);
        }
        if (yyjson_val* ins_arr = yyjson_obj_get(node, "in_parameters"); ins_arr && yyjson_is_arr(ins_arr)) {
            std::size_t pi = 0, pm = 0;
            yyjson_val* pin = nullptr;
            yyjson_arr_foreach(ins_arr, pi, pm, pin) {
                if (yyjson_obj_get(pin, "ref")) continue;
                if (auto sym = json_str(pin, "sym"); sym && !sym->empty()) wire_slot(gref, sym_handles.at(std::string(*sym)), pin);
            }
        }
    }

    // Pass 2b
    for (const auto& [node, _] : all_nodes) {
        for (const char* key : {"local_parameters", "out_parameters"}) {
            if (yyjson_val* arr = yyjson_obj_get(node, key); arr && yyjson_is_arr(arr)) {
                std::size_t pi = 0, pm = 0;
                yyjson_val* p = nullptr;
                yyjson_arr_foreach(arr, pi, pm, p) {
                    if (yyjson_obj_get(p, "ref") || json_str(p, "kind").value_or("") == "this") continue;
                    if (auto sym = json_str(p, "sym"); sym && !sym->empty()) emit_param_val(sym_handles.at(std::string(*sym)), p);
                }
            }
        }
    }
    for (const auto& co : created_ops) {
        if (yyjson_val* out_s = yyjson_obj_get(co.spec, "out"); out_s && yyjson_is_obj(out_s)) {
            emit_param_val(HandleRef{co.op_idx, "out", 0}, out_s);
        }
    }

    // Pass 2c: destinations
    auto wire_dests = [&](const HandleRef& src, yyjson_val* dests) {
        if (!dests || !yyjson_is_arr(dests)) return;
        std::size_t di = 0, dm = 0;
        yyjson_val* dv = nullptr;
        yyjson_arr_foreach(dests, di, dm, dv) {
            if (!yyjson_is_str(dv)) continue;
            auto it = sym_handles.find(std::string(yyjson_get_str(dv), yyjson_get_len(dv)));
            if (it == sym_handles.end()) continue;
            yyjson_mut_val* cp = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), cp, "op", "connect_parameter");
            add_ref_fields(pdoc.get(), cp, "source", src);
            add_ref_fields(pdoc.get(), cp, "target", it->second);
            append_op(cp);
        }
    };
    for (const auto& [node, _] : all_nodes) {
        if (yyjson_val* arr = yyjson_obj_get(node, "out_parameters"); arr && yyjson_is_arr(arr)) {
            std::size_t pi = 0, pm = 0;
            yyjson_val* p = nullptr;
            yyjson_arr_foreach(arr, pi, pm, p) {
                if (yyjson_obj_get(p, "ref")) continue;
                if (auto sym = json_str(p, "sym"); sym && !sym->empty()) {
                    wire_dests(sym_handles.at(std::string(*sym)), yyjson_obj_get(p, "destinations"));
                }
            }
        }
    }
    for (const auto& co : created_ops) {
        if (yyjson_val* out_s = yyjson_obj_get(co.spec, "out"); out_s && yyjson_is_obj(out_s)) {
            wire_dests(HandleRef{co.op_idx, "out", 0}, yyjson_obj_get(out_s, "destinations"));
        }
    }

    // Pass 2d: behavior links
    for (const auto& [node, _] : all_nodes) {
        yyjson_val* links = yyjson_obj_get(node, "links");
        if (!links || !yyjson_is_arr(links) || yyjson_arr_size(links) == 0) continue;
        const HandleRef pref = sym_handles.at(std::string(json_str(node, "sym").value_or("")));
        std::size_t li = 0, lm = 0;
        yyjson_val* lk = nullptr;
        yyjson_arr_foreach(links, li, lm, lk) {
            const std::string fs(json_str(lk, "from").value_or(""));
            const std::string ts(json_str(lk, "to").value_or(""));
            auto fit = sym_handles.find(fs);
            auto tit = sym_handles.find(ts);
            if (fit == sym_handles.end() || tit == sym_handles.end()) {
                throw std::runtime_error("behavior link references unknown IO (" + fs + " -> " + ts + ")");
            }
            yyjson_mut_val* lop = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), lop, "op", "add_behavior_link");
            add_ref_fields(pdoc.get(), lop, "parent", pref);
            add_ref_fields(pdoc.get(), lop, "from", fit->second);
            add_ref_fields(pdoc.get(), lop, "to", tit->second);
            const int64_t delay = json_int(lk, "delay").value_or(0);
            if (delay != 0) yyjson_mut_obj_add_int(pdoc.get(), lop, "activation_delay", delay);
            const int lidx = append_op(lop);
            if (auto sym = json_str(lk, "sym"); sym && !sym->empty()) sym_handles[std::string(*sym)] = HandleRef{lidx, "link", 0};
        }
    }

    // Pass 2e: interface layouts
    // libnmo's set_interface only sees preceding set_interface ops in the plan
    // as `others` for cross-script label lookup. When multiple script trees
    // (or disjoint child layouts) exist, re-emit earlier entries once all
    // scripts have registered so every layout resolves cross-script object IDs.
    std::vector<yyjson_val*> top_scripts;
    {
        std::size_t si = 0, sm = 0;
        yyjson_val* sc = nullptr;
        yyjson_arr_foreach(scripts, si, sm, sc) top_scripts.push_back(sc);
    }
    struct IfaceEntry {
        yyjson_val* node;
        yyjson_val* iface;
        std::string_view layouts;
        std::size_t tree_idx;
    };
    std::vector<IfaceEntry> iface_entries;
    std::size_t current_tree = 0;
    std::size_t next_script_check = 0;
    for (const auto& [node, _] : all_nodes) {
        if (next_script_check < top_scripts.size() && node == top_scripts[next_script_check]) {
            current_tree = next_script_check;
            ++next_script_check;
        }
        yyjson_val* iface = yyjson_obj_get(node, "interface");
        if (!iface || !yyjson_is_obj(iface)) continue;
        auto lhex = json_str(iface, "layouts_hex");
        if (!lhex || lhex->empty()) continue;
        iface_entries.push_back(IfaceEntry{node, iface, *lhex, current_tree});
    }
    auto emit_iface = [&](const IfaceEntry& e) {
        yyjson_mut_val* si = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), si, "op", "set_interface");
        add_ref_fields(pdoc.get(), si, "node", sym_handles.at(std::string(json_str(e.node, "sym").value_or(""))));
        yyjson_mut_obj_add_strn(pdoc.get(), si, "layouts", e.layouts.data(), e.layouts.size());
        yyjson_mut_val* lbls = yyjson_mut_arr(pdoc.get());
        if (yyjson_val* la = yyjson_obj_get(e.iface, "labels"); la && yyjson_is_arr(la)) {
            std::size_t i = 0, m = 0;
            yyjson_val* lv = nullptr;
            yyjson_arr_foreach(la, i, m, lv) yyjson_mut_arr_add_int(pdoc.get(), lbls, yyjson_get_sint(lv));
        }
        yyjson_mut_obj_add_val(pdoc.get(), si, "labels", lbls);
        append_op(si);
    };
    for (const auto& e : iface_entries) emit_iface(e);
    if (iface_entries.size() > 1) {
        const std::size_t last_tree = iface_entries.back().tree_idx;
        const bool first_tree_has_root =
            iface_entries.front().tree_idx == last_tree &&
            last_tree < top_scripts.size() &&
            iface_entries.front().node == top_scripts[last_tree];
        if (iface_entries.front().tree_idx < last_tree) {
            for (const auto& e : iface_entries) {
                if (e.tree_idx >= last_tree) break;
                emit_iface(e);
            }
        } else if (!first_tree_has_root) {
            for (std::size_t i = 0; i + 1 < iface_entries.size(); ++i) {
                emit_iface(iface_entries[i]);
            }
        }
    }

    yyjson_mut_obj_add_val(pdoc.get(), proot, "operations", ops);
    const auto plan_path = stage_dir / "script_graphs_plan.json";
    write_text_atomic(plan_path, pdoc.dump(true));
    (void)nmo.run({"patch", "apply", plan_path.string()});
}

} // namespace

bool has_project_extras(const std::filesystem::path& folder) {
    return std::filesystem::is_regular_file(folder / "scripts.json") ||
           std::filesystem::is_regular_file(folder / "data_arrays.json") ||
           std::filesystem::is_regular_file(folder / "script_graphs.json");
}

std::filesystem::path apply_project_extras(
    const std::filesystem::path& folder,
    const std::filesystem::path& raw_nmo,
    const std::filesystem::path& stage_dir,
    const Nmo& nmo) {
    std::filesystem::path current = raw_nmo;
    if (const auto sp = folder / "scripts.json"; std::filesystem::is_regular_file(sp)) {
        auto doc = JsonDoc::parse(read_file_str(sp));
        if (yyjson_val* s = yyjson_obj_get(doc.root(), "scripts"); s && yyjson_is_arr(s) && yyjson_arr_size(s) > 0) {
            const auto nxt = stage_dir / "scripted.nmo";
            attach_scripts_file(current, nxt, doc.root(), stage_dir, nmo);
            current = nxt;
        }
    }
    if (const auto ap = folder / "data_arrays.json"; std::filesystem::is_regular_file(ap)) {
        auto doc = JsonDoc::parse(read_file_str(ap));
        const auto nxt = stage_dir / "data_arrays.nmo";
        apply_data_arrays_file(current, nxt, doc.root(), stage_dir, nmo);
        current = nxt;
    }
    if (const auto gp = folder / "script_graphs.json"; std::filesystem::is_regular_file(gp)) {
        auto doc = JsonDoc::parse(read_file_str(gp));
        if (yyjson_val* s = yyjson_obj_get(doc.root(), "scripts"); s && yyjson_is_arr(s) && yyjson_arr_size(s) > 0) {
            const auto nxt = stage_dir / "script_graphs.nmo";
            apply_script_graphs_file(current, nxt, doc.root(), stage_dir, nmo);
            current = nxt;
        }
    }
    return current;
}

} // namespace btk::core::detail
