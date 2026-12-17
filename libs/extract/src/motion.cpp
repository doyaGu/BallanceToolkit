#include "btk/extract/motion.hpp"

#include "btk/core/geometry.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/materials.hpp"
#include "btk/extract/scene.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tuple>
#include <vector>

namespace btk::extract {

namespace {

const std::vector<std::string> kOrder = {
    "P_Modul_17", "P_Modul_25", "P_Modul_37", "P_Modul_41",
    "P_Modul_26", "P_Modul_18",
    "P_Modul_01", "P_Modul_03", "P_Modul_08", "P_Modul_19",
    "P_Modul_29", "P_Modul_30", "P_Modul_34",
};

const std::set<std::string> kAssemblies = {
    "P_Modul_01", "P_Modul_03", "P_Modul_08", "P_Modul_19",
    "P_Modul_29", "P_Modul_30", "P_Modul_34",
};

const std::map<std::string, std::pair<std::string, std::string>> kHinges = {
    {"P_Modul_17", {"Modul17_Dreharme", "P_Modul_17_HingeFrame"}},
    {"P_Modul_25", {"P_Modul_25_Bridge", "P_Modul_25_HingeFrame"}},
    {"P_Modul_37", {"P_Modul_37_Bridge", "P_Modul_37_HingeFrame"}},
    {"P_Modul_41", {"P_Modul_41", "P_Modul_41_HingeFrame"}},
};

yyjson_mut_val* make_vec3(yyjson_mut_doc* doc, btk::core::Vec3d v) {
    yyjson_mut_val* a = yyjson_mut_arr(doc);
    yyjson_mut_arr_add_real(doc, a, v.x);
    yyjson_mut_arr_add_real(doc, a, v.y);
    yyjson_mut_arr_add_real(doc, a, v.z);
    return a;
}

yyjson_mut_val* make_mat4(yyjson_mut_doc* doc, const btk::core::Mat4d& m) {
    yyjson_mut_val* a = yyjson_mut_arr(doc);
    for (double v : m) yyjson_mut_arr_add_real(doc, a, v);
    return a;
}

uint32_t eo_field_u32(const ExportedObject& obj, const char* name, uint32_t fallback = 0) {
    auto it = obj.fields.find(name);
    if (it == obj.fields.end() || !it->second) return fallback;
    yyjson_val* v = yyjson_obj_get(it->second, "value");
    if (!v || yyjson_is_null(v)) return fallback;
    if (yyjson_is_uint(v)) return static_cast<uint32_t>(yyjson_get_uint(v));
    if (yyjson_is_int(v)) return static_cast<uint32_t>(yyjson_get_sint(v));
    if (yyjson_is_str(v)) {
        try { return static_cast<uint32_t>(std::stoul(std::string(yyjson_get_str(v), yyjson_get_len(v)))); } catch (...) {}
    }
    return fallback;
}

std::string eo_field_str(const ExportedObject& obj, const char* name) {
    auto it = obj.fields.find(name);
    if (it == obj.fields.end() || !it->second) return {};
    yyjson_val* v = yyjson_obj_get(it->second, "value");
    if (v && yyjson_is_str(v)) return std::string(yyjson_get_str(v), yyjson_get_len(v));
    return {};
}

std::array<double, 6> box_of_points(const std::vector<btk::core::Vec3d>& pts) {
    if (pts.empty()) return {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double x0 = pts[0].x, x1 = pts[0].x;
    double y0 = pts[0].y, y1 = pts[0].y;
    double z0 = pts[0].z, z1 = pts[0].z;
    for (const auto& p : pts) {
        x0 = std::min(x0, p.x); x1 = std::max(x1, p.x);
        y0 = std::min(y0, p.y); y1 = std::max(y1, p.y);
        z0 = std::min(z0, p.z); z1 = std::max(z1, p.z);
    }
    return {x0, x1, y0, y1, z0, z1};
}

std::array<btk::core::Vec3d, 8> box_corners(const std::array<double, 6>& b) {
    return {{
        {b[0], b[2], b[4]},
        {b[0], b[2], b[5]},
        {b[0], b[3], b[4]},
        {b[0], b[3], b[5]},
        {b[1], b[2], b[4]},
        {b[1], b[2], b[5]},
        {b[1], b[3], b[4]},
        {b[1], b[3], b[5]},
    }};
}

std::vector<btk::core::Vec3d> read_obj_vertices_only(const std::filesystem::path& obj_path) {
    std::ifstream in(obj_path, std::ios::binary);
    if (!in) throw std::runtime_error("Cannot open exported OBJ: " + obj_path.string());
    std::vector<btk::core::Vec3d> verts;
    std::string line;
    while (std::getline(in, line)) {
        if (line.size() >= 2 && line[0] == 'v' && (line[1] == ' ' || line[1] == '\t')) {
            std::istringstream iss(line.substr(2));
            double x = 0.0, y = 0.0, z = 0.0;
            if (iss >> x >> y >> z) verts.push_back({x, y, z});
        }
    }
    return verts;
}

std::map<uint32_t, std::vector<btk::core::Vec3d>> load_local_mesh_vertices(
    const std::filesystem::path& nmo_path,
    const btk::core::Nmo& nmo,
    const std::set<uint32_t>& wanted_ids) {
    std::map<uint32_t, std::vector<btk::core::Vec3d>> out;
    if (wanted_ids.empty()) return out;

    if (auto bridge = nmo.native_bridge()) {
        for (uint32_t mid : wanted_ids) {
            try {
                if (auto mv = bridge->mesh_view(nmo_path, mid); mv.has_value() && mv->vertex_count > 0) {
                    std::vector<btk::core::Vec3d> pts;
                    pts.reserve(mv->vertex_count);
                    for (uint32_t vi = 0; vi < mv->vertex_count; ++vi) {
                        const float* v = mv->vertices.data() + static_cast<std::size_t>(vi) * 8;
                        pts.push_back({v[0], v[1], v[2]});
                    }
                    out.emplace(mid, std::move(pts));
                }
            } catch (...) {
            }
        }
        if (out.size() == wanted_ids.size()) return out;
    }

    static std::atomic<uint64_t> s_seq{0};
    const auto tmp = std::filesystem::temp_directory_path() /
        ("btk_motion_meshes_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
         "_" + std::to_string(++s_seq));
    std::filesystem::create_directories(tmp);
    struct Cleanup {
        std::filesystem::path p;
        ~Cleanup() { std::error_code ec; std::filesystem::remove_all(p, ec); }
    } cleanup{tmp};

    (void)nmo.run({"mesh", "export", "--all", "--out-dir", tmp.string(), nmo_path.string()});
    for (const auto& entry : std::filesystem::directory_iterator(tmp)) {
        if (!entry.is_regular_file() || entry.path().extension() != ".obj") continue;
        const std::string stem = entry.path().stem().string();
        auto pos = stem.rfind('_');
        if (pos == std::string::npos) continue;
        try {
            const uint32_t mid = static_cast<uint32_t>(std::stoul(stem.substr(pos + 1)));
            if (wanted_ids.count(mid) > 0 && out.find(mid) == out.end()) {
                out.emplace(mid, read_obj_vertices_only(entry.path()));
            }
        } catch (...) {
        }
    }
    return out;
}

struct BodyMeasure {
    std::array<double, 6> mesh_box{};
    btk::core::Mat4d matrix = btk::core::kIdentityMat4d;
    std::array<btk::core::Vec3d, 8> points{};
    std::vector<std::pair<uint32_t, std::vector<btk::core::Vec3d>>> collision_hulls;
};

struct JointInfo {
    uint32_t id = 0;
    std::string body;
    std::string other;
    std::string type; // "hinge" | "slider"
    btk::core::Vec3d pivot{};
    btk::core::Vec3d axis{};
    bool breaks_in_play = false;
};

struct ContractInfo {
    std::string type = "fixed"; // "fixed" | "free" | "hinge" | "slider" | "reach"
    bool physical = false;
    std::optional<uint32_t> physicalize;
    std::optional<bool> start_frozen;
    std::optional<btk::core::Vec3d> pivot;
    std::optional<btk::core::Vec3d> axis;
    std::optional<double> radius;
    std::vector<uint32_t> joint_path;
};

void populate_assembly_recipe(
    yyjson_mut_doc* doc,
    yyjson_mut_val* rec,
    const std::string& kind,
    const std::filesystem::path& ph_path,
    const btk::core::Nmo& nmo,
    const std::map<std::string, BodyMeasure>& bodies,
    const std::map<std::string, btk::core::Mat4d>& entity_matrices) {
    auto all_objs = export_objects_with_fields(nmo, ph_path, "CKObject");
    std::map<uint32_t, const ExportedObject*> objs_by_id;
    for (const auto& eo : all_objs) objs_by_id[eo.id] = &eo;

    struct BlockData {
        uint32_t id = 0;
        std::string name;
        uint32_t target_parameter_id = 0;
        std::map<std::string, uint32_t> pins;
        std::vector<std::pair<std::string, uint32_t>> input_parameters;
        struct Link {
            uint32_t src_owner = 0;
            uint32_t in_io = 0;
            uint32_t dst_owner = 0;
            uint32_t out_io = 0;
        };
        std::vector<Link> links;
    };

    std::vector<BlockData> blocks;
    auto find_doc = nmo.run_json({"behavior", "find", ph_path.string()});
    yyjson_val* fdata = yyjson_obj_get(find_doc.root(), "data");
    yyjson_val* results = fdata ? yyjson_obj_get(fdata, "results") : nullptr;
    if (results && yyjson_is_arr(results)) {
        std::size_t ri = 0, rm = 0;
        yyjson_val* item = nullptr;
        yyjson_arr_foreach(results, ri, rm, item) {
            const uint32_t bid = static_cast<uint32_t>(btk::core::json_int(item, "id").value_or(0));
            if (bid == 0) continue;
            auto bdoc = nmo.run_json({"behavior", "show", std::to_string(bid), ph_path.string()});
            yyjson_val* bd = yyjson_obj_get(bdoc.root(), "data");
            if (!bd || !yyjson_is_obj(bd)) continue;
            BlockData b;
            b.id = static_cast<uint32_t>(btk::core::json_int(bd, "id").value_or(bid));
            b.name = std::string(btk::core::json_str(bd, "name").value_or(""));
            b.target_parameter_id = static_cast<uint32_t>(
                btk::core::json_int(bd, "target_parameter_id").value_or(0));
            if (yyjson_val* ips = yyjson_obj_get(bd, "input_parameters"); ips && yyjson_is_arr(ips)) {
                std::size_t pi = 0, pm = 0;
                yyjson_val* pv = nullptr;
                yyjson_arr_foreach(ips, pi, pm, pv) {
                    const std::string pn(btk::core::json_str(pv, "name").value_or(""));
                    const uint32_t sid = static_cast<uint32_t>(btk::core::json_int(pv, "source_id").value_or(0));
                    b.pins[pn] = sid;
                    b.input_parameters.emplace_back(pn, sid);
                }
            }
            if (yyjson_val* lks = yyjson_obj_get(bd, "behavior_links"); lks && yyjson_is_arr(lks)) {
                std::size_t li = 0, lm = 0;
                yyjson_val* lv = nullptr;
                yyjson_arr_foreach(lks, li, lm, lv) {
                    b.links.push_back(BlockData::Link{
                        static_cast<uint32_t>(btk::core::json_int(lv, "source_owner_id").value_or(0)),
                        static_cast<uint32_t>(btk::core::json_int(lv, "in_io_id").value_or(0)),
                        static_cast<uint32_t>(btk::core::json_int(lv, "target_owner_id").value_or(0)),
                        static_cast<uint32_t>(btk::core::json_int(lv, "out_io_id").value_or(0)),
                    });
                }
            }
            blocks.push_back(std::move(b));
        }
    }

    auto resolve_param = [&](uint32_t identifier) -> const ExportedObject* {
        std::set<uint32_t> seen;
        while (seen.insert(identifier).second) {
            auto it = objs_by_id.find(identifier);
            if (it == objs_by_id.end()) {
                throw std::runtime_error("missing native parameter #" + std::to_string(identifier));
            }
            const ExportedObject* obj = it->second;
            const uint32_t src = eo_field_u32(*obj, "source", 0);
            if (src != 0) {
                identifier = src;
            } else {
                return obj;
            }
        }
        throw std::runtime_error("cyclic native parameter reference");
    };

    auto resolve_ref = [&](uint32_t identifier) -> std::string {
        const ExportedObject* obj = resolve_param(identifier);
        const uint32_t oref = eo_field_u32(*obj, "object_ref", 0);
        if (oref != 0) {
            auto oit = objs_by_id.find(oref);
            if (oit == objs_by_id.end()) {
                throw std::runtime_error("missing referenced object #" + std::to_string(oref));
            }
            return oit->second->name;
        }
        if (obj->name == "FixCube Object") return "FixCube";
        throw std::runtime_error("unresolved native object parameter " + std::to_string(identifier));
    };

    auto resolve_flag = [&](uint32_t identifier) -> bool {
        const ExportedObject* obj = resolve_param(identifier);
        auto pdoc = nmo.run_json({"parameter", "show", std::to_string(obj->id), ph_path.string()});
        yyjson_val* pd = yyjson_obj_get(pdoc.root(), "data");
        auto val = pd ? btk::core::json_str(pd, "value") : std::nullopt;
        if (!val.has_value() || (*val != "true" && *val != "false")) {
            throw std::runtime_error("expected native boolean on parameter #" + std::to_string(obj->id));
        }
        return *val == "true";
    };

    std::map<std::string, ContractInfo> contracts;
    for (const auto& [bname, _] : bodies) {
        contracts[bname] = ContractInfo{};
    }
    std::vector<JointInfo> joints;

    for (const auto& block : blocks) {
        if (block.name != "Physicalize" &&
            block.name != "Set Physics Hinge" &&
            block.name != "Set Physics Slider") {
            continue;
        }
        const std::string body = resolve_ref(block.target_parameter_id);
        if (block.name == "Physicalize") {
            auto fit = block.pins.find("Fixed ?");
            auto sit = block.pins.find("Start Frozen");
            if (fit == block.pins.end() || sit == block.pins.end()) {
                throw std::runtime_error(kind + ": Physicalize missing expected input pins");
            }
            const bool fixed = resolve_flag(fit->second);
            const bool frozen = resolve_flag(sit->second);
            ContractInfo c;
            c.type = fixed ? "fixed" : "free";
            c.physical = true;
            c.physicalize = block.id;
            c.start_frozen = frozen;
            contracts[body] = std::move(c);
            continue;
        }

        std::optional<uint32_t> lim_src;
        for (const auto& [pn, sid] : block.input_parameters) {
            if (pn.rfind("Limitations", 0) == 0) {
                lim_src = sid;
                break;
            }
        }
        if (!lim_src.has_value()) {
            throw std::runtime_error(kind + ": joint missing Limitations pin");
        }
        if (resolve_flag(*lim_src)) {
            throw std::runtime_error(kind + ": expected native unlimited joint");
        }

        auto o2it = block.pins.find("Object2");
        if (o2it == block.pins.end()) {
            throw std::runtime_error(kind + ": joint missing Object2 pin");
        }
        JointInfo j;
        j.id = block.id;
        j.body = body;
        j.other = resolve_ref(o2it->second);
        j.type = block.name.ends_with("Hinge") ? "hinge" : "slider";
        if (j.type == "hinge") {
            auto jrit = block.pins.find("Joint Referential");
            if (jrit == block.pins.end()) {
                throw std::runtime_error(kind + ": hinge missing Joint Referential");
            }
            const std::string rname = resolve_ref(jrit->second);
            const auto& m = entity_matrices.at(rname);
            j.pivot = {m[12], m[13], m[14]};
            j.axis = btk::core::v_unit({m[8], m[9], m[10]});
        } else {
            auto p0it = block.pins.find("Axis first Point");
            auto p1it = block.pins.find("Axis second Point");
            if (p0it == block.pins.end() || p1it == block.pins.end()) {
                throw std::runtime_error(kind + ": slider missing axis point pins");
            }
            const auto& m0 = entity_matrices.at(resolve_ref(p0it->second));
            const auto& m1 = entity_matrices.at(resolve_ref(p1it->second));
            const btk::core::Vec3d e0{m0[12], m0[13], m0[14]};
            const btk::core::Vec3d e1{m1[12], m1[13], m1[14]};
            j.pivot = e0;
            j.axis = btk::core::v_unit(btk::core::v_sub(e1, e0));
        }
        joints.push_back(std::move(j));
    }

    std::vector<std::string> states = {"inactive", "ready", "moving"};
    struct Transition {
        std::string from;
        std::string to;
        std::string when;
    };
    std::vector<Transition> transitions;
    std::set<uint32_t> broken;

    if (kind == "P_Modul_29") {
        std::map<uint32_t, const BlockData*> by_id;
        std::set<std::tuple<uint32_t, uint32_t, uint32_t, uint32_t>> actual_links;
        for (const auto& b : blocks) {
            by_id[b.id] = &b;
            for (const auto& lk : b.links) {
                actual_links.emplace(lk.src_owner, lk.in_io, lk.dst_owner, lk.out_io);
            }
        }
        auto b700 = by_id.find(700);
        if (actual_links.count({700, 692, 306, 303}) == 0 ||
            actual_links.count({306, 303, 188, 172}) == 0 ||
            b700 == by_id.end() || b700->second->name != "Test") {
            throw std::runtime_error("plate bridge break graph changed");
        }
        bool found_stone = false;
        for (const auto& [pn, sid] : b700->second->input_parameters) {
            if (pn != "B") continue;
            auto pdoc = nmo.run_json({"parameter", "show", std::to_string(sid), ph_path.string()});
            yyjson_val* pd = yyjson_obj_get(pdoc.root(), "data");
            auto val = pd ? btk::core::json_str(pd, "value") : std::nullopt;
            if (val.has_value() && val->find("Ball_Stone") != std::string_view::npos) {
                found_stone = true;
                break;
            }
        }
        if (!found_stone) {
            throw std::runtime_error("plate bridge break trigger changed");
        }
        broken.insert(188);
        states.emplace_back("split");
        transitions = {
            {"moving", "split", "native stone-ball proximity test destroys hinge 188"},
            {"split", "ready", "sector reset restores bodies and recreates hinges"},
            {"split", "inactive", "sector deactivated"},
        };
    }

    for (auto& j : joints) {
        if (broken.count(j.id) > 0) {
            j.breaks_in_play = true;
        } else if (j.other == "FixCube" && kind != "P_Modul_29") {
            auto& c = contracts[j.body];
            c.type = j.type;
            c.axis = j.axis;
            c.pivot = j.pivot;
        }
    }

    if (kind == "P_Modul_29") {
        std::vector<const JointInfo*> remaining;
        for (const auto& j : joints) {
            if (!broken.count(j.id)) remaining.push_back(&j);
        }
        auto walk = [&](auto& self,
                        const std::string& body,
                        uint32_t previous,
                        btk::core::Vec3d pivot,
                        btk::core::Vec3d anchor,
                        double length,
                        std::vector<uint32_t> path_ids) -> void {
            auto& c = contracts[body];
            if (c.type == "reach") {
                throw std::runtime_error("expected an acyclic anchored plate chain");
            }
            double max_d = 0.0;
            for (const auto& p : bodies.at(body).points) {
                max_d = std::max(max_d, btk::core::v_dist(p, pivot));
            }
            c.type = "reach";
            c.pivot = anchor;
            c.radius = length + max_d;
            c.joint_path = path_ids;
            for (const JointInfo* j : remaining) {
                if (j->id == previous || (body != j->body && body != j->other)) continue;
                const std::string other = (body == j->body) ? j->other : j->body;
                if (other == "FixCube") continue;
                auto next_path = path_ids;
                next_path.push_back(j->id);
                self(self, other, j->id, j->pivot, anchor,
                     length + btk::core::v_dist(pivot, j->pivot), std::move(next_path));
            }
        };
        for (const JointInfo* j : remaining) {
            if (j->other == "FixCube") {
                walk(walk, j->body, j->id, j->pivot, j->pivot, 0.0, {j->id});
            }
        }
        for (const auto& [_, c] : contracts) {
            if (c.physical && c.type != "reach") {
                throw std::runtime_error("unanchored plate body");
            }
        }
    }

    yyjson_mut_obj_add_str(doc, rec, "type", "assembly");

    yyjson_mut_val* c_obj = yyjson_mut_obj(doc);
    for (const auto& [bname, c] : contracts) {
        yyjson_mut_val* co = yyjson_mut_obj(doc);
        yyjson_mut_obj_add_strcpy(doc, co, "type", c.type.c_str());
        yyjson_mut_obj_add_bool(doc, co, "physical", c.physical);
        if (c.physicalize.has_value()) yyjson_mut_obj_add_uint(doc, co, "physicalize", *c.physicalize);
        if (c.start_frozen.has_value()) yyjson_mut_obj_add_bool(doc, co, "start_frozen", *c.start_frozen);
        if (c.pivot.has_value()) yyjson_mut_obj_add_val(doc, co, "pivot", make_vec3(doc, *c.pivot));
        if (c.axis.has_value()) yyjson_mut_obj_add_val(doc, co, "axis", make_vec3(doc, *c.axis));
        if (c.radius.has_value()) yyjson_mut_obj_add_real(doc, co, "radius", *c.radius);
        if (!c.joint_path.empty()) {
            yyjson_mut_val* jpa = yyjson_mut_arr(doc);
            for (uint32_t jid : c.joint_path) yyjson_mut_arr_add_uint(doc, jpa, jid);
            yyjson_mut_obj_add_val(doc, co, "joint_path", jpa);
        }
        yyjson_mut_obj_add(c_obj, yyjson_mut_strcpy(doc, bname.c_str()), co);
    }
    yyjson_mut_obj_add_val(doc, rec, "contracts", c_obj);

    yyjson_mut_val* j_arr = yyjson_mut_arr(doc);
    for (const auto& j : joints) {
        yyjson_mut_val* jo = yyjson_mut_obj(doc);
        yyjson_mut_obj_add_uint(doc, jo, "id", j.id);
        yyjson_mut_obj_add_strcpy(doc, jo, "body", j.body.c_str());
        yyjson_mut_obj_add_strcpy(doc, jo, "other", j.other.c_str());
        yyjson_mut_obj_add_strcpy(doc, jo, "type", j.type.c_str());
        yyjson_mut_obj_add_bool(doc, jo, "limits_enabled", false);
        yyjson_mut_obj_add_val(doc, jo, "pivot", make_vec3(doc, j.pivot));
        yyjson_mut_obj_add_val(doc, jo, "axis", make_vec3(doc, j.axis));
        if (j.breaks_in_play) yyjson_mut_obj_add_bool(doc, jo, "breaks_in_play", true);
        yyjson_mut_arr_append(j_arr, jo);
    }
    yyjson_mut_obj_add_val(doc, rec, "joints", j_arr);

    yyjson_mut_val* s_arr = yyjson_mut_arr(doc);
    for (const auto& s : states) yyjson_mut_arr_add_strcpy(doc, s_arr, s.c_str());
    yyjson_mut_obj_add_val(doc, rec, "states", s_arr);

    yyjson_mut_val* t_arr = yyjson_mut_arr(doc);
    for (const auto& tr : transitions) {
        yyjson_mut_val* to = yyjson_mut_obj(doc);
        yyjson_mut_obj_add_strcpy(doc, to, "from", tr.from.c_str());
        yyjson_mut_obj_add_strcpy(doc, to, "to", tr.to.c_str());
        yyjson_mut_obj_add_strcpy(doc, to, "when", tr.when.c_str());
        yyjson_mut_arr_append(t_arr, to);
    }
    yyjson_mut_obj_add_val(doc, rec, "extra_transitions", t_arr);

    yyjson_mut_obj_add_real(doc, rec, "solver_tolerance", 0.5);
    yyjson_mut_obj_add_str(
        doc, rec, "solver_tolerance_basis",
        "Per-joint numerical allowance in metres, separate from ideal reach; not a native hard limit.");
    yyjson_mut_obj_add_str(
        doc, rec, "basis",
        "Native per-body physicalization and unlimited joints; plate reach includes split state. "
        "Free bodies and unlimited sliders explicitly have no finite global envelope.");
}

} // namespace

std::string measure_motions_json(
    const std::filesystem::path& game,
    const btk::core::Nmo& nmo,
    bool pretty) {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_int(doc.get(), root, "schema_version", 1);
    yyjson_mut_val* recipes = yyjson_mut_obj(doc.get());

    for (const auto& kind : kOrder) {
        const std::string rel = "3D Entities/PH/" + kind + ".nmo";
        const auto ph_path = game / rel;
        if (!std::filesystem::is_regular_file(ph_path)) continue;

        auto entity_objs = export_objects_with_fields(nmo, ph_path, "CK3dEntity");
        std::map<std::string, btk::core::Mat4d> matrices;
        std::map<std::string, uint32_t> mesh_id_by_entity;
        std::set<uint32_t> needed_mesh_ids;
        for (const auto& eo : entity_objs) {
            const std::string wm = eo_field_str(eo, "world_matrix");
            if (!wm.empty()) {
                matrices[eo.name] = parse_matrix_text(wm);
            }
            const uint32_t mid = eo_field_u32(eo, "current_mesh", 0);
            if (mid != 0) {
                mesh_id_by_entity[eo.name] = mid;
                needed_mesh_ids.insert(mid);
            }
        }

        // Collect P_Modul_37 convex hull mesh IDs before loading meshes so one export pass suffices.
        std::vector<uint32_t> p37_hull_ids;
        if (kind == "P_Modul_37") {
            auto fdoc = nmo.run_json({"behavior", "find", "--name", "Physicalize", ph_path.string()});
            yyjson_val* fd = yyjson_obj_get(fdoc.root(), "data");
            yyjson_val* res = fd ? yyjson_obj_get(fd, "results") : nullptr;
            if (!res || !yyjson_is_arr(res) || yyjson_arr_size(res) != 1) {
                throw std::runtime_error("switch recipe requires one physicalized body");
            }
            const uint32_t bid = static_cast<uint32_t>(
                btk::core::json_int(yyjson_arr_get(res, 0), "id").value_or(0));
            auto bdoc = nmo.run_json({"behavior", "show", std::to_string(bid), ph_path.string()});
            yyjson_val* bd = yyjson_obj_get(bdoc.root(), "data");
            std::map<uint32_t, uint32_t> local_param_obj_ref;
            for (const auto& po : export_objects_with_fields(nmo, ph_path, "CKParameterLocal")) {
                local_param_obj_ref[po.id] = eo_field_u32(po, "object_ref", 0);
            }
            if (yyjson_val* ips = bd ? yyjson_obj_get(bd, "input_parameters") : nullptr;
                ips && yyjson_is_arr(ips)) {
                std::size_t pi = 0, pm = 0;
                yyjson_val* pv = nullptr;
                yyjson_arr_foreach(ips, pi, pm, pv) {
                    const auto pname = btk::core::json_str(pv, "name").value_or("");
                    if (!pname.starts_with("convex ")) continue;
                    const uint32_t sid = static_cast<uint32_t>(
                        btk::core::json_int(pv, "source_id").value_or(0));
                    auto lit = local_param_obj_ref.find(sid);
                    const uint32_t hmid = (lit != local_param_obj_ref.end()) ? lit->second : 0;
                    if (hmid != 0) {
                        p37_hull_ids.push_back(hmid);
                        needed_mesh_ids.insert(hmid);
                    }
                }
            }
            if (p37_hull_ids.size() != 3) {
                throw std::runtime_error("switch recipe requires its three native convex collision shapes");
            }
        }

        const auto local_meshes = load_local_mesh_vertices(ph_path, nmo, needed_mesh_ids);

        std::map<std::string, BodyMeasure> bodies;
        for (const auto& [ename, mid] : mesh_id_by_entity) {
            auto mit = local_meshes.find(mid);
            if (mit == local_meshes.end() || mit->second.empty()) continue;
            BodyMeasure bm;
            bm.mesh_box = box_of_points(mit->second);
            auto mat_it = matrices.find(ename);
            bm.matrix = (mat_it != matrices.end()) ? mat_it->second : btk::core::kIdentityMat4d;
            const auto corners = box_corners(bm.mesh_box);
            for (std::size_t i = 0; i < 8; ++i) {
                bm.points[i] = btk::core::place_point(bm.matrix, corners[i]);
            }
            bodies.emplace(ename, std::move(bm));
        }

        if (kind == "P_Modul_37") {
            auto bit = bodies.find("P_Modul_37_Bridge");
            if (bit == bodies.end()) {
                throw std::runtime_error("P_Modul_37 missing P_Modul_37_Bridge body");
            }
            for (uint32_t hmid : p37_hull_ids) {
                auto mit = local_meshes.find(hmid);
                if (mit == local_meshes.end()) {
                    throw std::runtime_error("P_Modul_37 missing convex hull mesh #" + std::to_string(hmid));
                }
                std::vector<std::array<double, 3>> uniq;
                uniq.reserve(mit->second.size());
                for (const auto& p : mit->second) uniq.push_back({p.x, p.y, p.z});
                std::sort(uniq.begin(), uniq.end());
                uniq.erase(std::unique(uniq.begin(), uniq.end()), uniq.end());
                std::vector<btk::core::Vec3d> pts;
                pts.reserve(uniq.size());
                for (const auto& u : uniq) pts.push_back({u[0], u[1], u[2]});
                bit->second.collision_hulls.emplace_back(hmid, std::move(pts));
            }
        }

        yyjson_mut_val* rec = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), rec, "template", rel.c_str());
        const std::string sha = btk::core::sha256_file(ph_path);
        yyjson_mut_obj_add_strcpy(doc.get(), rec, "sha256", sha.c_str());

        yyjson_mut_val* bodies_obj = yyjson_mut_obj(doc.get());
        for (const auto& [bname, bm] : bodies) {
            yyjson_mut_val* bo = yyjson_mut_obj(doc.get());
            yyjson_mut_val* mb = yyjson_mut_arr(doc.get());
            for (double v : bm.mesh_box) yyjson_mut_arr_add_real(doc.get(), mb, v);
            yyjson_mut_obj_add_val(doc.get(), bo, "mesh_box", mb);
            yyjson_mut_obj_add_val(doc.get(), bo, "matrix", make_mat4(doc.get(), bm.matrix));
            yyjson_mut_val* pts_arr = yyjson_mut_arr(doc.get());
            for (const auto& pt : bm.points) yyjson_mut_arr_append(pts_arr, make_vec3(doc.get(), pt));
            yyjson_mut_obj_add_val(doc.get(), bo, "points", pts_arr);
            if (!bm.collision_hulls.empty()) {
                yyjson_mut_val* harr = yyjson_mut_arr(doc.get());
                for (const auto& [hmid, hpts] : bm.collision_hulls) {
                    yyjson_mut_val* ho = yyjson_mut_obj(doc.get());
                    yyjson_mut_obj_add_uint(doc.get(), ho, "mesh_id", hmid);
                    yyjson_mut_val* hpa = yyjson_mut_arr(doc.get());
                    for (const auto& hp : hpts) yyjson_mut_arr_append(hpa, make_vec3(doc.get(), hp));
                    yyjson_mut_obj_add_val(doc.get(), ho, "points", hpa);
                    yyjson_mut_arr_append(harr, ho);
                }
                yyjson_mut_obj_add_val(doc.get(), bo, "collision_hulls", harr);
            }
            yyjson_mut_obj_add(bodies_obj, yyjson_mut_strcpy(doc.get(), bname.c_str()), bo);
        }
        yyjson_mut_obj_add_val(doc.get(), rec, "bodies", bodies_obj);

        if (kind == "P_Modul_37") {
            const auto levelinit = game / "3D Entities/Levelinit.nmo";
            yyjson_mut_val* sr = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_str(doc.get(), sr, "template", "3D Entities/Levelinit.nmo");
            const std::string lsha = btk::core::sha256_file(levelinit);
            yyjson_mut_obj_add_strcpy(doc.get(), sr, "sha256", lsha.c_str());
            yyjson_mut_obj_add_str(
                doc.get(), sr, "basis",
                "Native floors and stoppers physicalization; stoppers use no-collision group ball.");
            yyjson_mut_obj_add_val(doc.get(), rec, "stop_runtime", sr);
        }

        if (kAssemblies.count(kind) > 0) {
            populate_assembly_recipe(doc.get(), rec, kind, ph_path, nmo, bodies, matrices);
        } else if (auto hit = kHinges.find(kind); hit != kHinges.end()) {
            std::vector<uint32_t> limit_ids;
            for (const auto& po : export_objects_with_fields(nmo, ph_path, "CKParameterLocal")) {
                if (po.name == "Limitations (-180 to 180 degree)") {
                    limit_ids.push_back(po.id);
                }
            }
            if (limit_ids.size() != 1) {
                throw std::runtime_error(kind + ": recipe requires the original unlimited hinge");
            }
            auto pdoc = nmo.run_json({"parameter", "show", std::to_string(limit_ids[0]), ph_path.string()});
            yyjson_val* pd = yyjson_obj_get(pdoc.root(), "data");
            if (!pd || btk::core::json_str(pd, "value").value_or("") != "false") {
                throw std::runtime_error(kind + ": recipe requires the original unlimited hinge");
            }

            yyjson_mut_obj_add_str(doc.get(), rec, "type", "hinge");
            yyjson_mut_obj_add_strcpy(doc.get(), rec, "body", hit->second.first.c_str());
            auto mit = matrices.find(hit->second.second);
            if (mit != matrices.end()) {
                const auto& m = mit->second;
                btk::core::Vec3d pivot{m[12], m[13], m[14]};
                btk::core::Vec3d axis = btk::core::obj_unit({m[8], m[9], m[10]});
                yyjson_mut_obj_add_val(doc.get(), rec, "pivot", make_vec3(doc.get(), pivot));
                yyjson_mut_obj_add_val(doc.get(), rec, "axis", make_vec3(doc.get(), axis));
            }
            yyjson_mut_val* ang = yyjson_mut_arr(doc.get());
            yyjson_mut_arr_add_real(doc.get(), ang, -180.0);
            yyjson_mut_arr_add_real(doc.get(), ang, 180.0);
            yyjson_mut_obj_add_val(doc.get(), rec, "angles", ang);
            yyjson_mut_obj_add_str(doc.get(), rec, "basis", "Native hinge with angular limitations disabled");
        } else if (kind == "P_Modul_26") {
            yyjson_mut_obj_add_str(doc.get(), rec, "type", "ball_joint");
            auto t_it = matrices.find("P_Modul_26_Balljoint_oben");
            auto b_it = matrices.find("P_Modul_26_Balljoint_unten");
            if (t_it != matrices.end() && b_it != matrices.end()) {
                btk::core::Vec3d top{t_it->second[12], t_it->second[13], t_it->second[14]};
                btk::core::Vec3d bot{b_it->second[12], b_it->second[13], b_it->second[14]};
                double max_sack = 0.0;
                if (auto sit = bodies.find("P_Modul_26_Sack"); sit != bodies.end()) {
                    for (const auto& pt : sit->second.points) {
                        max_sack = std::max(max_sack, btk::core::v_dist(pt, bot));
                    }
                }
                yyjson_mut_obj_add_val(doc.get(), rec, "pivot", make_vec3(doc.get(), top));
                yyjson_mut_obj_add_real(doc.get(), rec, "radius", btk::core::v_dist(top, bot) + max_sack);
                yyjson_mut_obj_add_str(
                    doc.get(), rec, "basis",
                    "Two free ball joints: full reach of rope plus sack, independent of drive phase");
            }
        } else if (kind == "P_Modul_18") {
            yyjson_mut_obj_add_str(doc.get(), rec, "type", "fan");
            yyjson_mut_obj_add_str(doc.get(), rec, "body", "P_Modul_18_Rotor");
            yyjson_mut_obj_add_val(doc.get(), rec, "pivot", make_vec3(doc.get(), {0.0, -0.55, 0.0}));
            yyjson_mut_obj_add_val(doc.get(), rec, "axis", make_vec3(doc.get(), {0.0, 1.0, 0.0}));
            yyjson_mut_val* ang = yyjson_mut_arr(doc.get());
            yyjson_mut_arr_add_real(doc.get(), ang, -180.0);
            yyjson_mut_arr_add_real(doc.get(), ang, 180.0);
            yyjson_mut_obj_add_val(doc.get(), rec, "angles", ang);
            yyjson_mut_obj_add_str(doc.get(), rec, "effect_body", "P_Modul_18_Kollisionsquader");
            yyjson_mut_obj_add_str(
                doc.get(), rec, "basis",
                "Rotor rotation and native force-field collision mesh; effect is not a solid");
        }

        yyjson_mut_obj_add(recipes, yyjson_mut_strcpy(doc.get(), kind.c_str()), rec);
    }

    yyjson_mut_obj_add_val(doc.get(), root, "recipes", recipes);
    return doc.dump(pretty);
}

} // namespace btk::extract
