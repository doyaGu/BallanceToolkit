#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/nmo.hpp"
#include "btk/core/project.hpp"
#include "btk/core/types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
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

Vec3d parse_vec3(yyjson_val* arr, const char* label) {
    if (!arr || !yyjson_is_arr(arr) || yyjson_arr_size(arr) < 3) {
        throw std::invalid_argument(std::string(label) + " must be a 3-element vector");
    }
    return {
        yyjson_get_num(yyjson_arr_get(arr, 0)),
        yyjson_get_num(yyjson_arr_get(arr, 1)),
        yyjson_get_num(yyjson_arr_get(arr, 2)),
    };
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

std::vector<ScriptLeg> build_shuttle_legs(yyjson_val* spec) {
    const Vec3d a0 = parse_vec3(yyjson_obj_get(spec, "start"), "start");
    const Vec3d st = parse_vec3(yyjson_obj_get(spec, "station"), "station");
    const Vec3d b0 = parse_vec3(yyjson_obj_get(spec, "end"), "end");
    const double cruise = json_num(spec, "cruise_speed").value_or(28.0);
    const double accel = json_num(spec, "accel_dist").value_or(18.0);
    const double st_dwell = json_num(spec, "station_dwell_ms").value_or(3200.0);
    const double end_dwell = json_num(spec, "end_dwell_ms").value_or(1600.0);
    if (cruise <= 0.0) throw std::invalid_argument("shuttle cruise_speed must be positive");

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
    const Vec3d center = parse_vec3(yyjson_obj_get(spec, "center"), "center");
    Vec3d axis{0.0, 1.0, 0.0};
    if (yyjson_val* av = yyjson_obj_get(spec, "axis")) axis = parse_vec3(av, "axis");
    const double alen = v_len(axis);
    if (alen < 1e-9) throw std::invalid_argument("bob axis must be non-zero");
    axis = {axis.x / alen, axis.y / alen, axis.z / alen};
    const double amp = json_num(spec, "amplitude").value_or(1.5);
    const double period = json_num(spec, "period_ms").value_or(4000.0);
    const int segs = std::max(2, static_cast<int>(json_int(spec, "segments").value_or(8)));
    const double dwell = json_num(spec, "dwell_ms").value_or(0.0);
    constexpr double kTwoPi = 6.28318530717958647692;
    std::vector<ScriptLeg> out;
    const double step_ms = period / static_cast<double>(segs);
    for (int i = 0; i < segs; ++i) {
        const double s0 = std::sin(kTwoPi * static_cast<double>(i) / static_cast<double>(segs)) * amp;
        const double s1 = std::sin(kTwoPi * static_cast<double>(i + 1) / static_cast<double>(segs)) * amp;
        Vec3d p0{center.x + axis.x * s0, center.y + axis.y * s0, center.z + axis.z * s0};
        Vec3d p1{center.x + axis.x * s1, center.y + axis.y * s1, center.z + axis.z * s1};
        out.push_back({p0, p1, step_ms, dwell});
    }
    return out;
}

std::vector<ScriptLeg> build_waypoint_legs(yyjson_val* spec) {
    std::vector<ScriptLeg> out;
    if (yyjson_val* legs = yyjson_obj_get(spec, "legs"); legs && yyjson_is_arr(legs)) {
        std::size_t i = 0, m = 0;
        yyjson_val* item = nullptr;
        yyjson_arr_foreach(legs, i, m, item) {
            out.push_back({
                parse_vec3(yyjson_obj_get(item, "start"), "leg.start"),
                parse_vec3(yyjson_obj_get(item, "end"), "leg.end"),
                json_num(item, "ms").value_or(1000.0),
                json_num(item, "dwell_ms").value_or(0.0),
            });
        }
        return out;
    }
    if (yyjson_val* pts = yyjson_obj_get(spec, "points"); pts && yyjson_is_arr(pts) && yyjson_arr_size(pts) >= 2) {
        const double speed = json_num(spec, "speed").value_or(10.0);
        const double dwell = json_num(spec, "dwell_ms").value_or(0.0);
        const bool closed = json_bool(spec, "closed").value_or(true);
        std::vector<Vec3d> vpts;
        std::size_t i = 0, m = 0;
        yyjson_val* pv = nullptr;
        yyjson_arr_foreach(pts, i, m, pv) vpts.push_back(parse_vec3(pv, "points[]"));
        const std::size_t count = closed ? vpts.size() : vpts.size() - 1;
        for (std::size_t k = 0; k < count; ++k) {
            const Vec3d a = vpts[k];
            const Vec3d b = vpts[(k + 1) % vpts.size()];
            const double d = v_len(v_sub(b, a));
            out.push_back({a, b, std::max(100.0, (d / std::max(1e-3, speed)) * 1000.0), dwell});
        }
    }
    return out;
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
    auto set_script_activity = [&](const HandleRef& beh) {
        yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), op, "op", "set_attributes");
        add_ref_fields(pdoc.get(), op, "target", beh);
        yyjson_mut_obj_add_str(pdoc.get(), op, "kind", "behavior");
        yyjson_mut_obj_add_int(pdoc.get(), op, "flags", kScriptTopmostFlags);
        yyjson_mut_obj_add_bool(pdoc.get(), op, "has_activity", true);
        yyjson_mut_obj_add_int(pdoc.get(), op, "activity_flags", kStartActivateReset);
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
    auto set_val = [&](const HandleRef& param, const std::string& val) {
        yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), op, "op", "set_parameter_value");
        add_ref_fields(pdoc.get(), op, "parameter", param);
        yyjson_mut_obj_add_strcpy(pdoc.get(), op, "value", val.c_str());
        push_op(op);
    };
    auto set_bool_val = [&](const HandleRef& param, bool v) {
        yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), op, "op", "set_parameter_value");
        add_ref_fields(pdoc.get(), op, "parameter", param);
        yyjson_mut_obj_add_str(pdoc.get(), op, "value", v ? "TRUE" : "FALSE");
        push_op(op);
    };
    auto add_node = [&](const HandleRef& parent, const std::string& guid, const std::string& name,
                        const std::vector<std::pair<std::string, std::string>>& vals = {}) -> int {
        yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), op, "op", "add_node");
        add_ref_fields(pdoc.get(), op, "behavior", parent);
        yyjson_mut_obj_add_strcpy(pdoc.get(), op, "guid", guid.c_str());
        yyjson_mut_obj_add_strcpy(pdoc.get(), op, "name", name.c_str());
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

    const std::string g_lin_prog = lookup_bb_guid(rules_doc.root(), "Linear Progression");
    const std::string g_interp_vec = lookup_bb_guid(rules_doc.root(), "Interpolator Vector");
    const std::string g_set_pos = lookup_bb_guid(rules_doc.root(), "Set Position");
    const std::string g_delayer = lookup_bb_guid(rules_doc.root(), "Delayer");
    const std::string g_rotate = lookup_bb_guid(rules_doc.root(), "Rotate");

    std::size_t ei = 0, em = 0;
    yyjson_val* spec = nullptr;
    yyjson_arr_foreach(entries, ei, em, spec) {
        if (!yyjson_is_obj(spec)) continue;
        const std::string kind(json_str(spec, "kind").value_or(""));
        const std::string target_name(
            json_str(spec, "target")
                .value_or(json_str(spec, "platform_name").value_or(json_str(spec, "platform").value_or(""))));
        auto tit = by_name.find(target_name);
        if (tit == by_name.end()) {
            throw std::runtime_error("script target object '" + target_name + "' not found in packed level");
        }
        const uint32_t target_id = tit->second;
        const std::string sname(json_str(spec, "script_name").value_or(target_name + " " + kind));
        const double init_delay = json_num(spec, "initial_delay_ms").value_or(0.0);
        const bool loop = json_bool(spec, "loop").value_or(true);

        if (kind == "rotate") {
            Vec3d axis{0.0, 1.0, 0.0};
            if (yyjson_val* av = yyjson_obj_get(spec, "axis")) axis = parse_vec3(av, "axis");
            const double alen = v_len(axis);
            if (alen < 1e-9) throw std::invalid_argument("rotate axis must be non-zero");
            axis = {axis.x / alen, axis.y / alen, axis.z / alen};
            const double angle_deg = json_num(spec, "angle_deg").value_or(360.0);
            const double period_ms = json_num(spec, "period_ms").value_or(6000.0);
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
        } else if (kind == "physics_elevator") {
            Vec3d p0{};
            if (yyjson_val* pv = yyjson_obj_get(spec, "position")) p0 = parse_vec3(pv, "position");
            const double rise = json_num(spec, "rise").value_or(10.0);
            const double speed = json_num(spec, "speed").value_or(4.0);
            const double travel_ms = std::max(500.0, (rise / std::max(0.5, speed)) * 1000.0);
            const double bot_dwell = json_num(spec, "bottom_dwell_ms").value_or(2000.0);
            const double top_dwell = json_num(spec, "top_dwell_ms").value_or(2500.0);
            Vec3d p1{p0.x, p0.y + rise, p0.z};
            legs.push_back({p0, p1, travel_ms, top_dwell});
            legs.push_back({p1, p0, travel_ms, bot_dwell});
        } else {
            continue;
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

    auto emit_param_val = [&](const HandleRef& pref, yyjson_val* spec) {
        if (!spec || !yyjson_is_obj(spec)) return;
        if (yyjson_val* g = yyjson_obj_get(spec, "graph_ref"); g && yyjson_is_str(g)) {
            const std::string key(yyjson_get_str(g), yyjson_get_len(g));
            auto it = sym_handles.find(key);
            if (it == sym_handles.end()) throw std::runtime_error("unknown graph_ref: " + key);
            yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), op, "op", "set_parameter_value");
            add_ref_fields(pdoc.get(), op, "parameter", pref);
            add_ref_fields(pdoc.get(), op, "object", it->second);
            append_op(op);
            return;
        }
        if (yyjson_val* obj_v = yyjson_obj_get(spec, "object")) {
            const uint32_t oid = yyjson_is_null(obj_v) ? 0u : anchors.resolve(obj_v);
            yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), op, "op", "set_parameter_value");
            add_ref_fields(pdoc.get(), op, "parameter", pref);
            std::string v = "object:" + std::to_string(oid);
            yyjson_mut_obj_add_strcpy(pdoc.get(), op, "value", v.c_str());
            append_op(op);
            return;
        }
        if (yyjson_val* msg = yyjson_obj_get(spec, "message"); msg && yyjson_is_str(msg)) {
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
            std::ostringstream oss;
            std::size_t i = 0, m = 0;
            yyjson_val* item = nullptr;
            yyjson_arr_foreach(oa, i, m, item) {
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
            yyjson_mut_val* op = yyjson_mut_obj(pdoc.get());
            yyjson_mut_obj_add_str(pdoc.get(), op, "op", "set_parameter_value");
            add_ref_fields(pdoc.get(), op, "parameter", pref);
            std::string v = "hex:" + std::string(*bh);
            yyjson_mut_obj_add_strcpy(pdoc.get(), op, "value", v.c_str());
            append_op(op);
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
        const std::string name(json_str(param, "name").value_or(""));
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
    for (const auto& [node, _] : all_nodes) {
        yyjson_val* iface = yyjson_obj_get(node, "interface");
        if (!iface || !yyjson_is_obj(iface)) continue;
        auto lhex = json_str(iface, "layouts_hex");
        if (!lhex || lhex->empty()) continue;
        yyjson_mut_val* si = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), si, "op", "set_interface");
        add_ref_fields(pdoc.get(), si, "node", sym_handles.at(std::string(json_str(node, "sym").value_or(""))));
        yyjson_mut_obj_add_strn(pdoc.get(), si, "layouts", lhex->data(), lhex->size());
        yyjson_mut_val* lbls = yyjson_mut_arr(pdoc.get());
        if (yyjson_val* la = yyjson_obj_get(iface, "labels"); la && yyjson_is_arr(la)) {
            std::size_t i = 0, m = 0;
            yyjson_val* lv = nullptr;
            yyjson_arr_foreach(la, i, m, lv) yyjson_mut_arr_add_int(pdoc.get(), lbls, yyjson_get_sint(lv));
        }
        yyjson_mut_obj_add_val(pdoc.get(), si, "labels", lbls);
        append_op(si);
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
