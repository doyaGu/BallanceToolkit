#include "btk/extract/check.hpp"

#include "btk/core/embedded_assets.hpp"
#include "btk/core/geometry.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/libnmo_locator.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/shadow.hpp"
#include "btk/extract/materials.hpp"
#include "btk/extract/scene.hpp"
#include "btk/game/catalog.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <unordered_map>

namespace btk::extract {

namespace {

constexpr int kPlaceholderVertices = 24;
constexpr double kCheckpointTolerance = 1.0;
constexpr int kFileVersionMin = 2;
constexpr int kFileVersionMax = 8;

const std::vector<std::string> kSoundGroups = {
    "Sound_RollID_01", "Sound_HitID_01",
    "Sound_RollID_02", "Sound_HitID_02",
    "Sound_RollID_03", "Sound_HitID_03",
};

std::string to_lower(std::string_view s) {
    std::string out(s);
    for (char& c : out) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return out;
}

std::string to_upper(std::string_view s) {
    std::string out(s);
    for (char& c : out) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return out;
}

std::string join_sample(std::vector<std::string> items, std::size_t limit = 10) {
    std::sort(items.begin(), items.end());
    std::ostringstream oss;
    const std::size_t n = std::min(limit, items.size());
    for (std::size_t i = 0; i < n; ++i) {
        if (i > 0) oss << ", ";
        oss << items[i];
    }
    if (items.size() > limit) oss << " ...";
    return oss.str();
}

bool is_identity_matrix(const btk::core::Mat4d& m) noexcept {
    for (std::size_t i = 0; i < 16; ++i) {
        if (std::abs(m[i] - btk::core::kIdentityMat4d[i]) > 1e-5) return false;
    }
    return true;
}

bool has_author_path_leak(std::string_view fn) noexcept {
    if (fn.find('/') != std::string_view::npos || fn.find('\\') != std::string_view::npos) return true;
    if (fn.size() >= 2 && std::isalpha(static_cast<unsigned char>(fn[0])) && fn[1] == ':') return true;
    return false;
}

std::string normalize_guid(std::string_view raw) {
    std::string s(raw);
    s.erase(std::remove_if(s.begin(), s.end(), [](unsigned char c) {
        return c == '{' || c == '}' || std::isspace(c);
    }), s.end());
    if (s.empty()) return {};
    s = to_upper(s);
    auto dash = s.find('-');
    if (dash == std::string::npos) return s;
    auto pad8 = [](std::string part) {
        if (part.starts_with("0X")) part = part.substr(2);
        if (part.size() < 8) part.insert(0, 8 - part.size(), '0');
        return part;
    };
    return pad8(s.substr(0, dash)) + "-" + pad8(s.substr(dash + 1));
}

std::string fmt_two(const char* prefix, int n) {
    std::ostringstream oss;
    oss << prefix << "_" << std::setw(2) << std::setfill('0') << n;
    return oss.str();
}

std::optional<btk::core::Vec3d> parse_vec3_text(std::string_view text) {
    std::array<double, 3> vals{};
    std::size_t count = 0;
    std::size_t i = 0;
    const std::size_t n = text.size();
    auto is_delim = [](char c) {
        return c == ' ' || c == '\t' || c == '\r' || c == '\n' ||
               c == '(' || c == ')' || c == '[' || c == ']' || c == ',' || c == ';';
    };
    while (i < n) {
        while (i < n && is_delim(text[i])) ++i;
        std::size_t start = i;
        while (i < n && !is_delim(text[i])) ++i;
        if (i > start) {
            if (count >= 3) return std::nullopt;
            std::string tok(text.substr(start, i - start));
            char* endptr = nullptr;
            double v = std::strtod(tok.c_str(), &endptr);
            if (!endptr || *endptr != '\0' || !std::isfinite(v)) return std::nullopt;
            vals[count++] = v;
        }
    }
    if (count != 3) return std::nullopt;
    return btk::core::Vec3d{vals[0], vals[1], vals[2]};
}

std::optional<std::vector<int>> numbered_names(
    const std::vector<std::string>& names, std::string_view prefix) {
    std::vector<int> nums;
    nums.reserve(names.size());
    const std::string full = std::string(prefix) + "_";
    for (const auto& n : names) {
        if (n.size() != full.size() + 2 || !n.starts_with(full)) return std::nullopt;
        if (!std::isdigit(static_cast<unsigned char>(n[full.size()])) ||
            !std::isdigit(static_cast<unsigned char>(n[full.size() + 1]))) {
            return std::nullopt;
        }
        nums.push_back((n[full.size()] - '0') * 10 + (n[full.size() + 1] - '0'));
    }
    std::sort(nums.begin(), nums.end());
    return nums;
}

std::optional<std::pair<std::string, int>> parse_sector_group(std::string_view name) {
    if (!name.starts_with("Sector_") || name.size() <= 7) return std::nullopt;
    std::string_view num = name.substr(7);
    for (char c : num) if (!std::isdigit(static_cast<unsigned char>(c))) return std::nullopt;
    try { return std::make_pair(std::string(num), std::stoi(std::string(num))); } catch (...) {
        return std::nullopt;
    }
}

struct EntityRecord {
    int64_t id = 0;
    std::string name;
    bool visible = true;
    uint32_t current_mesh = 0;
    std::string moveable_flags;
    std::string world_matrix_str;
    btk::core::Mat4d matrix = btk::core::kIdentityMat4d;
    bool has_valid_matrix = false;
    btk::core::Vec3d pos{};
};

struct CheckContext {
    std::filesystem::path level;
    const btk::core::Nmo& nmo;
    LevelCheckReport& report;
    int file_version = 0;
    std::map<std::string, std::vector<std::string>> names_by_class;
    std::map<std::string, std::vector<btk::core::NmoObjectSummary>> groups;
    std::map<int64_t, EntityRecord> entities_by_id;
    std::map<std::string, std::vector<int64_t>> name_to_ids;
    std::map<uint32_t, int> mesh_vertices;
    std::vector<std::pair<std::string, int>> mesh_list;
    int sectors = 0;
    std::set<int64_t> shadow_ids;

    std::vector<std::string> members(const std::string& g) const {
        std::vector<std::string> out;
        auto it = groups.find(g);
        if (it == groups.end()) return out;
        out.reserve(it->second.size());
        for (const auto& m : it->second) out.push_back(m.name);
        return out;
    }

    const EntityRecord* resolve_member(const btk::core::NmoObjectSummary& m) const {
        if (m.id != 0) {
            auto it = entities_by_id.find(static_cast<int64_t>(m.id));
            if (it != entities_by_id.end()) return &it->second;
        }
        auto nit = name_to_ids.find(m.name);
        if (nit != name_to_ids.end() && nit->second.size() == 1) {
            auto eit = entities_by_id.find(nit->second[0]);
            if (eit != entities_by_id.end()) return &eit->second;
        }
        return nullptr;
    }

    std::set<int64_t> member_ids(const std::string& g) const {
        std::set<int64_t> out;
        auto it = groups.find(g);
        if (it == groups.end()) return out;
        for (const auto& m : it->second) {
            if (const auto* e = resolve_member(m)) out.insert(e->id);
        }
        return out;
    }

    const EntityRecord* group_member(const std::string& g, std::string_view target) const {
        auto it = groups.find(g);
        if (it == groups.end()) return nullptr;
        for (const auto& m : it->second) {
            if (m.name == target) {
                if (const auto* e = resolve_member(m)) return e;
            }
        }
        return nullptr;
    }
};

std::string field_str_val(const ExportedObject& obj, const char* name) {
    auto it = obj.fields.find(name);
    if (it == obj.fields.end() || !it->second) return {};
    yyjson_val* v = yyjson_obj_get(it->second, "value");
    if (!v) return {};
    if (yyjson_is_str(v)) return std::string(yyjson_get_str(v), yyjson_get_len(v));
    if (yyjson_is_int(v)) return std::to_string(yyjson_get_sint(v));
    if (yyjson_is_bool(v)) return yyjson_get_bool(v) ? "true" : "false";
    return {};
}

bool field_truthy(const ExportedObject& obj, const char* name) {
    auto it = obj.fields.find(name);
    if (it == obj.fields.end() || !it->second) return false;
    yyjson_val* v = yyjson_obj_get(it->second, "value");
    if (!v || yyjson_is_null(v)) return false;
    if (yyjson_is_bool(v)) return yyjson_get_bool(v);
    if (yyjson_is_int(v)) return yyjson_get_sint(v) != 0;
    if (yyjson_is_str(v)) {
        std::string_view sv(yyjson_get_str(v), yyjson_get_len(v));
        return !sv.empty() && sv != "false" && sv != "0";
    }
    return false;
}

int field_int_val(const ExportedObject& obj, const char* name, int fallback = 0) {
    auto it = obj.fields.find(name);
    if (it == obj.fields.end() || !it->second) return fallback;
    yyjson_val* v = yyjson_obj_get(it->second, "value");
    if (!v) return fallback;
    if (yyjson_is_int(v)) return static_cast<int>(yyjson_get_sint(v));
    if (yyjson_is_str(v)) {
        try { return std::stoi(std::string(yyjson_get_str(v), yyjson_get_len(v))); } catch (...) {}
    }
    return fallback;
}

void rule_file_version(CheckContext& ctx) {
    if (ctx.file_version < kFileVersionMin || ctx.file_version > kFileVersionMax) {
        ctx.report.add(
            "error", "unsupported_file_version",
            "file version " + std::to_string(ctx.file_version) + " outside supported range 2..8");
    }
}

void rule_mesh_vertex_limit(CheckContext& ctx) {
    for (const auto& [mname, vcount] : ctx.mesh_list) {
        if (vcount > static_cast<int>(btk::core::kMaxMeshVertices)) {
            ctx.report.add(
                "error", "mesh_vertex_limit",
                "mesh " + mname + " has " + std::to_string(vcount) + " vertices (limit 65535)");
        }
    }
}

void rule_object_classes(CheckContext& ctx) {
    const auto& level_classes = btk::game::catalog().level_classes;
    std::vector<std::string> wrappers, extras;
    for (const auto& [cls, _] : ctx.names_by_class) {
        if (cls == "CKLevel" || cls == "CKScene") wrappers.push_back(cls);
        else if (level_classes.find(cls) == level_classes.end()) extras.push_back(cls);
    }
    if (!wrappers.empty()) {
        ctx.report.add("warning", "level_wrapper_classes", "contains wrapper classes: " + join_sample(wrappers));
    }
    if (!extras.empty()) {
        ctx.report.add("info", "extra_classes", "contains additional classes: " + join_sample(extras));
    }
}

void rule_worldaligned_flags(CheckContext& ctx) {
    std::vector<std::string> moved, ident;
    for (const auto& [_, ent] : ctx.entities_by_id) {
        if (ent.moveable_flags.find("VX_MOVEABLE_WORLDALIGNED") != std::string::npos) {
            if (ent.has_valid_matrix && is_identity_matrix(ent.matrix)) ident.push_back(ent.name);
            else moved.push_back(ent.name);
        }
    }
    if (!moved.empty()) {
        ctx.report.add(
            "error", "worldaligned_transformed",
            std::to_string(moved.size()) + " transformed entities carry VX_MOVEABLE_WORLDALIGNED: " + join_sample(moved));
    }
    if (!ident.empty()) {
        ctx.report.add(
            "warning", "worldaligned_entity",
            std::to_string(ident.size()) + " identity entities carry VX_MOVEABLE_WORLDALIGNED: " + join_sample(ident));
    }
}

void rule_texture_layout(CheckContext& ctx) {
    if (ctx.names_by_class.find("CKTexture") == ctx.names_by_class.end()) return;
    const auto& retail = btk::game::catalog().retail_textures_lower;
    auto texs = export_objects_with_fields(ctx.nmo, ctx.level, "CKTexture");
    std::vector<std::string> bad_tex, texonly, path_leaks, non_retail, empty_emb, missing_fn;

    for (const auto& t : texs) {
        if (field_truthy(t, "has_desired_video_format") && !field_truthy(t, "has_transparent_color")) {
            bad_tex.push_back(t.name);
        }
        if (field_truthy(t, "uses_texonly_identifier")) {
            texonly.push_back(t.name);
        }

        std::vector<std::string> non_empty_slots;
        bool has_slots_field = false;
        if (auto it = t.fields.find("slot_filenames"); it != t.fields.end() && it->second) {
            yyjson_val* items = yyjson_obj_get(it->second, "items");
            if (!items || !yyjson_is_arr(items)) items = yyjson_obj_get(it->second, "value");
            if (items && yyjson_is_arr(items)) {
                has_slots_field = true;
                std::size_t i = 0, m = 0;
                yyjson_val* iv = nullptr;
                yyjson_arr_foreach(items, i, m, iv) {
                    if (yyjson_is_str(iv)) {
                        std::string s = decode_slot_filename({yyjson_get_str(iv), yyjson_get_len(iv)});
                        if (!s.empty()) non_empty_slots.push_back(std::move(s));
                    }
                }
            }
        }

        bool leaked = false;
        for (const auto& slot : non_empty_slots) {
            if (has_author_path_leak(slot)) {
                path_leaks.push_back(t.name + " (" + slot + ")");
                leaked = true;
            }
        }
        if (field_truthy(t, "has_movie_filename")) {
            std::string mv = decode_slot_filename(field_str_val(t, "movie_filename"));
            if (!mv.empty() && has_author_path_leak(mv)) {
                path_leaks.push_back(t.name + " (" + mv + ")");
                leaked = true;
            }
        }

        const std::string save_opts = to_upper(field_str_val(t, "save_options"));
        const int bkind = field_int_val(t, "bitmap_kind", 0);
        const bool is_embedded = save_opts.find("RAWDATA") != std::string::npos ||
                                 save_opts.find("IMAGEFORMAT") != std::string::npos ||
                                 save_opts.find("INCLUDEORIGINALFILE") != std::string::npos;
        if (is_embedded) {
            const int rw = field_int_val(t, "reader_width", 0);
            const int rh = field_int_val(t, "reader_height", 0);
            if (bkind == 0 || (bkind == 1 && (rw <= 0 || rh <= 0))) {
                empty_emb.push_back(t.name);
            }
        }
        const bool is_external = (save_opts.find("EXTERNAL") != std::string::npos) ||
                                 (bkind == 0 && !is_embedded);
        if (is_external) {
            if (save_opts.find("EXTERNAL") != std::string::npos && has_slots_field && non_empty_slots.empty()) {
                missing_fn.push_back(t.name);
            }
            if (!leaked) {
                for (const auto& slot : non_empty_slots) {
                    if (retail.find(to_lower(slot)) == retail.end()) {
                        non_retail.push_back(t.name + " (" + slot + ")");
                    }
                }
            }
        }
    }

    if (!bad_tex.empty())
        ctx.report.add("error", "texture_missing_transparent_color", "textures missing transparent color: " + join_sample(bad_tex));
    if (!texonly.empty())
        ctx.report.add("error", "texture_uses_texonly", "textures use texonly identifier: " + join_sample(texonly));
    if (!path_leaks.empty())
        ctx.report.add("error", "texture_author_path_leak", "textures contain author path leak: " + join_sample(path_leaks));
    if (!non_retail.empty())
        ctx.report.add("error", "texture_non_retail_external", "external textures not in retail set: " + join_sample(non_retail));
    if (!empty_emb.empty())
        ctx.report.add("error", "texture_empty_embedded", "embedded textures have empty bitmap data: " + join_sample(empty_emb));
    if (!missing_fn.empty())
        ctx.report.add("warning", "texture_missing_filename", "external textures missing slot filename: " + join_sample(missing_fn));
}

void rule_markers_and_checkpoints(CheckContext& ctx) {
    for (const auto& [grp, pfx] : {std::make_pair("PS_Levelstart", "PS_FourFlames"),
                                   std::make_pair("PE_Levelende", "PE_Balloon")}) {
        if (ctx.groups.find(grp) == ctx.groups.end()) {
            ctx.report.add("error", "missing_marker_group", std::string("missing required group ") + grp);
        } else {
            auto held = ctx.members(grp);
            if (held.size() != 1) {
                ctx.report.add("error", "marker_count", std::string(grp) + " must hold 1 member, got " + std::to_string(held.size()));
            } else if (!held[0].starts_with(std::string(pfx) + "_")) {
                ctx.report.add("warning", "marker_name", held[0] + " does not start with " + pfx + "_");
            }
        }
    }

    const auto resets = ctx.members("PR_Resetpoints");
    const auto checkpoints = ctx.members("PC_Checkpoints");
    ctx.sectors = static_cast<int>(resets.size());

    std::vector<int> expected_resets;
    for (int i = 1; i <= ctx.sectors; ++i) expected_resets.push_back(i);
    if (resets.empty()) {
        ctx.report.add("error", "no_resetpoints", "PR_Resetpoints has no members");
    } else if (numbered_names(resets, "PR_Resetpoint") != expected_resets) {
        ctx.report.add("error", "resetpoint_numbers", "PR_Resetpoints must be numbered PR_Resetpoint_01..NN");
    }

    const int want_cp = std::max(ctx.sectors - 1, 0);
    if (static_cast<int>(checkpoints.size()) != want_cp) {
        ctx.report.add("error", "checkpoint_count", "expected " + std::to_string(want_cp) + " checkpoints, got " + std::to_string(checkpoints.size()));
    } else if (!checkpoints.empty()) {
        std::vector<int> exp_cp;
        for (int i = 1; i <= static_cast<int>(checkpoints.size()); ++i) exp_cp.push_back(i);
        if (numbered_names(checkpoints, "PC_TwoFlames") != exp_cp) {
            ctx.report.add("error", "checkpoint_numbers", "PC_Checkpoints must be numbered PC_TwoFlames_01..NN");
        }
    }
    if (checkpoints.empty()) {
        ctx.report.add("warning", "no_checkpoints", "level has no checkpoints");
    }

    // Start vs PR_Resetpoint_01
    const EntityRecord* ps = nullptr;
    if (auto it = ctx.groups.find("PS_Levelstart"); it != ctx.groups.end() && it->second.size() == 1) {
        ps = ctx.resolve_member(it->second[0]);
    }
    if (!ps) ps = ctx.group_member("PS_Levelstart", "PS_FourFlames_01");
    const EntityRecord* pr1 = ctx.group_member("PR_Resetpoints", "PR_Resetpoint_01");
    if (ps && pr1 && ps->has_valid_matrix && pr1->has_valid_matrix) {
        if (std::abs(ps->pos.x - pr1->pos.x) > kCheckpointTolerance ||
            std::abs(ps->pos.z - pr1->pos.z) > kCheckpointTolerance) {
            ctx.report.add("warning", "resetpoint_off_start", "PR_Resetpoint_01 XZ offset exceeds 1.0 from start");
        } else if (pr1->pos.y <= ps->pos.y) {
            ctx.report.add("warning", "resetpoint_below_start", "PR_Resetpoint_01 is not above start marker");
        }
    }

    // Checkpoints vs PR_Resetpoint_{n+1}
    for (int n = 1; n <= static_cast<int>(checkpoints.size()); ++n) {
        const EntityRecord* cp = ctx.group_member("PC_Checkpoints", fmt_two("PC_TwoFlames", n));
        const EntityRecord* rp = ctx.group_member("PR_Resetpoints", fmt_two("PR_Resetpoint", n + 1));
        if (cp && rp && cp->has_valid_matrix && rp->has_valid_matrix) {
            if (std::abs(cp->pos.x - rp->pos.x) > kCheckpointTolerance ||
                std::abs(cp->pos.z - rp->pos.z) > kCheckpointTolerance) {
                ctx.report.add("warning", "resetpoint_off_checkpoint",
                               fmt_two("PR_Resetpoint", n + 1) + " XZ offset exceeds 1.0 from checkpoint");
            } else if (rp->pos.y <= cp->pos.y) {
                ctx.report.add("warning", "resetpoint_below_checkpoint",
                               fmt_two("PR_Resetpoint", n + 1) + " is not above checkpoint");
            }
        }
    }

    // Marker geometry check
    for (const char* grp : {"PS_Levelstart", "PC_Checkpoints"}) {
        auto it = ctx.groups.find(grp);
        if (it == ctx.groups.end()) continue;
        for (const auto& m : it->second) {
            const EntityRecord* e = ctx.resolve_member(m);
            if (!e) continue;
            auto vit = ctx.mesh_vertices.find(e->current_mesh);
            const int vc = (vit == ctx.mesh_vertices.end()) ? 0 : vit->second;
            if (vc <= kPlaceholderVertices) {
                ctx.report.add("warning", "marker_without_geometry", e->name + " has only " + std::to_string(vc) + " vertices");
            }
        }
    }
}

void rule_sectors_and_elements(CheckContext& ctx) {
    if (ctx.sectors >= 1 && ctx.groups.find("Sector_01") == ctx.groups.end()) {
        ctx.report.add("error", "missing_sector_01", "Sector_01 group is missing");
    }

    std::map<std::string, std::vector<std::string>> sector_of;
    for (const auto& [gname, held] : ctx.groups) {
        auto parsed = parse_sector_group(gname);
        if (!parsed.has_value()) continue;
        const auto& [raw_num, num] = *parsed;
        if (num < 1 || raw_num.size() != 2 || (ctx.sectors > 0 && num > ctx.sectors)) {
            ctx.report.add("warning", "sector_out_of_range", gname + " is out of range 01.." + std::to_string(ctx.sectors));
        }
        for (const auto& m : held) {
            if (!btk::game::element_kind(m.name).has_value()) {
                ctx.report.add("warning", "sector_non_element", gname + " contains non-element " + m.name);
            }
            sector_of[m.name].push_back(gname);
        }
    }

    const auto& element_kinds = btk::game::catalog().element_kinds;
    std::map<std::string, std::vector<std::string>> variant_groups;
    for (const auto& [gname, _] : ctx.groups) {
        for (const auto& k : element_kinds) {
            const std::string vpfx = k + "_Edit_";
            if (gname.starts_with(vpfx) && gname.size() > vpfx.size()) {
                variant_groups[k].push_back(gname);
            }
        }
    }

    auto obj_it = ctx.names_by_class.find("CK3dObject");
    if (obj_it != ctx.names_by_class.end()) {
        for (const auto& name : obj_it->second) {
            if (!name.starts_with("P_")) continue;
            auto kind = btk::game::element_kind(name);
            if (!kind.has_value()) {
                ctx.report.add("warning", "unknown_element", "unrecognized P_ element: " + name);
                continue;
            }
            auto kmems = ctx.members(*kind);
            if (std::find(kmems.begin(), kmems.end(), name) == kmems.end()) {
                bool in_var = false;
                for (const auto& vg : variant_groups[*kind]) {
                    auto vm = ctx.members(vg);
                    if (std::find(vm.begin(), vm.end(), name) != vm.end()) { in_var = true; break; }
                }
                if (in_var) ctx.report.add("info", "element_runtime_variant", name + " uses runtime dynamics variant group");
                else ctx.report.add("warning", "element_not_in_kind", name + " is not in group " + *kind);
            }
            if (sector_of[name].size() != 1) {
                ctx.report.add("warning", "element_sector", name + " belongs to " + std::to_string(sector_of[name].size()) + " sector groups");
            }
        }
    }

    std::vector<std::string> missing_kinds;
    for (const auto& kind : element_kinds) {
        if (ctx.groups.find(kind) == ctx.groups.end()) missing_kinds.push_back(kind);
        std::vector<std::string> check_grps = {kind};
        for (const auto& vg : variant_groups[kind]) check_grps.push_back(vg);
        for (const auto& g : check_grps) {
            for (const auto& m : ctx.members(g)) {
                if (btk::game::element_kind(m).value_or("") != kind) {
                    ctx.report.add("warning", "element_group_member", g + " contains mismatched member " + m);
                }
            }
        }
    }
    if (!missing_kinds.empty()) {
        ctx.report.add("info", "missing_element_groups", std::to_string(missing_kinds.size()) + " element groups absent");
    }
}

void rule_finish_balloon_ball(CheckContext& ctx) {
    if (ctx.groups.find("PE_Levelende") == ctx.groups.end() || ctx.sectors < 1) return;
    const auto& gc = btk::game::catalog();
    std::set<std::string> allowed(gc.finish_allowed_balls.begin(), gc.finish_allowed_balls.end());
    std::set<std::string> forbidden(gc.finish_forbidden_balls.begin(), gc.finish_forbidden_balls.end());

    std::map<int, std::set<std::string>> trafo_by_sec;
    for (const auto& [gname, held] : ctx.groups) {
        auto parsed = parse_sector_group(gname);
        if (!parsed.has_value() || parsed->first.size() != 2) continue;
        const int snum = parsed->second;
        if (snum < 1 || snum > ctx.sectors) continue;
        for (const auto& m : held) {
            auto k = btk::game::element_kind(m.name);
            if (!k.has_value() || !k->starts_with("P_Trafo_")) continue;
            if (auto bk = btk::core::normalize_ball_kind(k->substr(8)); bk.has_value()) {
                trafo_by_sec[snum].insert(std::string(btk::core::ball_kind_name(*bk)));
            }
        }
    }
    int last_forbidden = 0;
    for (const auto& [sec, balls] : trafo_by_sec) {
        for (const auto& b : balls) {
            if (forbidden.count(b)) last_forbidden = std::max(last_forbidden, sec);
        }
    }
    if (last_forbidden == 0) return;
    bool has_lighter = false;
    for (int sec = last_forbidden; sec <= ctx.sectors; ++sec) {
        for (const auto& b : trafo_by_sec[sec]) {
            if (allowed.count(b)) { has_lighter = true; break; }
        }
        if (has_lighter) break;
    }
    if (!has_lighter) {
        ctx.report.add(
            "warning", "finish_balloon_stone_risk",
            "Stone transformer in sector " + std::to_string(last_forbidden) +
            " without lighter recovery before PE_Balloon: " + gc.finish_overweight_reason);
    }
}

void rule_floors_sounds_and_shadow(CheckContext& ctx) {
    if (ctx.members("Phys_Floors").empty()) {
        ctx.report.add("error", "no_floors", "Phys_Floors group is empty");
    }
    std::set<int64_t> sounding;
    for (const auto& sg : kSoundGroups) {
        auto ids = ctx.member_ids(sg);
        sounding.insert(ids.begin(), ids.end());
    }
    std::vector<std::string> silent;
    for (const char* grp : {"Phys_Floors", "Phys_FloorRails"}) {
        auto it = ctx.groups.find(grp);
        if (it == ctx.groups.end()) continue;
        for (const auto& m : it->second) {
            if (const auto* e = ctx.resolve_member(m)) {
                if (e->visible && !sounding.count(e->id)) silent.push_back(e->name);
            }
        }
    }
    if (!silent.empty()) {
        ctx.report.add("info", "silent_floors", std::to_string(silent.size()) + " visible floors/rails without sound groups");
    }

    std::vector<std::string> missing_named;
    for (const char* g : {"Phys_FloorRails", "Phys_FloorStopper", "Shadow"}) {
        if (ctx.groups.find(g) == ctx.groups.end()) missing_named.emplace_back(g);
    }
    for (const auto& sg : kSoundGroups) {
        if (ctx.groups.find(sg) == ctx.groups.end()) missing_named.push_back(sg);
    }
    if (!missing_named.empty()) {
        ctx.report.add("info", "missing_groups", "missing named groups: " + join_sample(missing_named));
    }

    ctx.shadow_ids = ctx.member_ids("Shadow");
    if (!ctx.shadow_ids.empty()) {
        std::map<uint32_t, std::vector<const EntityRecord*>> by_mesh;
        for (const auto& [_, ent] : ctx.entities_by_id) {
            if (ent.current_mesh != 0) by_mesh[ent.current_mesh].push_back(&ent);
        }
        std::vector<std::string> shared;
        for (const auto& [mid, ents] : by_mesh) {
            if (ents.size() <= 1) continue;
            bool any_sh = false;
            for (const auto* e : ents) if (ctx.shadow_ids.count(e->id)) any_sh = true;
            if (any_sh) {
                std::vector<std::string> ns;
                for (const auto* e : ents) ns.push_back(e->name);
                shared.push_back("[" + join_sample(ns, 4) + "]");
            }
        }
        if (!shared.empty()) {
            ctx.report.add("warning", "shared_shadow_mesh", "shared meshes in Shadow group: " + join_sample(shared, 5));
        }
    }
}

void rule_depth_test_cubes(CheckContext& ctx) {
    auto it = ctx.groups.find("DepthTestCubes");
    if (it == ctx.groups.end()) {
        ctx.report.add("error", "no_depth_test_cubes", "DepthTestCubes group is missing");
        return;
    }
    if (it->second.empty()) {
        ctx.report.add("warning", "empty_depth_test_cubes", "DepthTestCubes group has no members");
        return;
    }
    for (const auto& m : it->second) {
        const auto* e = ctx.resolve_member(m);
        if (!e) continue;
        if (e->visible) {
            ctx.report.add("warning", "visible_depth_test_cube", e->name + " is visible");
        }
        auto vit = ctx.mesh_vertices.find(e->current_mesh);
        if (e->current_mesh == 0 || vit == ctx.mesh_vertices.end() || vit->second < 3) {
            ctx.report.add("warning", "empty_depth_test_cube_mesh", e->name + " has empty mesh");
        }
    }
}

void rule_meshes_and_shadow_geometry(CheckContext& ctx) {
    if (ctx.names_by_class.find("CKMesh") == ctx.names_by_class.end()) return;

    // 1. Check visible mesh vertex normals and welded sharp edges on floor/rail meshes
    // (matches ballance/extract/check.py:_check_meshes).
    {
        std::set<uint32_t> visible_meshes;
        std::set<uint32_t> floor_meshes;
        auto floor_ids = ctx.member_ids("Phys_Floors");
        auto rail_ids = ctx.member_ids("Phys_FloorRails");
        for (const auto& [id, ent] : ctx.entities_by_id) {
            if (!ent.visible || ent.current_mesh == 0) continue;
            visible_meshes.insert(static_cast<uint32_t>(ent.current_mesh));
            if (floor_ids.count(id) || rail_ids.count(id)) {
                floor_meshes.insert(static_cast<uint32_t>(ent.current_mesh));
            }
        }
        std::vector<std::string> non_unit;
        std::vector<std::string> welded_hard;

        auto analyze_mesh = [&](uint32_t mid,
                                const std::string& mname,
                                const std::vector<btk::core::Vec3d>& positions,
                                const std::vector<btk::core::Vec3d>& normals,
                                bool has_bad_unit,
                                bool has_zero_normal,
                                bool has_nonzero_normal,
                                const std::vector<uint32_t>& indices) {
            const bool is_floor = floor_meshes.count(mid) > 0;
            if (has_zero_normal && has_nonzero_normal && is_floor) {
                has_bad_unit = true;
            }
            const std::string label = mname.empty() ? ("#" + std::to_string(mid)) : mname;
            if (has_bad_unit) {
                non_unit.push_back(label);
            }
            if (has_zero_normal && is_floor && indices.size() >= 3) {
                std::map<uint32_t, std::vector<btk::core::Vec3d>> vfaces;
                for (std::size_t k = 0; k + 2 < indices.size(); k += 3) {
                    const uint32_t a = indices[k], b = indices[k + 1], c = indices[k + 2];
                    if (a >= positions.size() || b >= positions.size() || c >= positions.size()) continue;
                    const auto& pa = positions[a];
                    const auto& pb = positions[b];
                    const auto& pc = positions[c];
                    const double ux = pb.x - pa.x, uy = pb.y - pa.y, uz = pb.z - pa.z;
                    const double vx = pc.x - pa.x, vy = pc.y - pa.y, vz = pc.z - pa.z;
                    const double fnx = uy * vz - uz * vy;
                    const double fny = uz * vx - ux * vz;
                    const double fnz = ux * vy - uy * vx;
                    const double ln = std::sqrt(fnx * fnx + fny * fny + fnz * fnz);
                    if (ln > 1e-9) {
                        const btk::core::Vec3d fn{fnx / ln, fny / ln, fnz / ln};
                        vfaces[a].push_back(fn);
                        vfaces[b].push_back(fn);
                        vfaces[c].push_back(fn);
                    }
                }
                bool sharp = false;
                for (const auto& [vi, fns] : vfaces) {
                    const auto& n = normals[vi];
                    const double n2 = n.x * n.x + n.y * n.y + n.z * n.z;
                    if (n2 <= 1e-12 && fns.size() > 1) {
                        for (std::size_t i = 0; i < fns.size() && !sharp; ++i) {
                            for (std::size_t j = i + 1; j < fns.size(); ++j) {
                                if (fns[i].x * fns[j].x + fns[i].y * fns[j].y + fns[i].z * fns[j].z < 0.2) {
                                    sharp = true;
                                    break;
                                }
                            }
                        }
                    }
                    if (sharp) break;
                }
                if (sharp) {
                    welded_hard.push_back(label);
                }
            }
        };

        if (auto bridge = ctx.nmo.native_bridge()) {
            for (uint32_t mid : visible_meshes) {
                std::optional<btk::core::NativeMeshView> mv;
                try {
                    mv = bridge->mesh_view(ctx.level, mid);
                } catch (...) {
                    continue;
                }
                if (!mv.has_value() || mv->prelit() || mv->vertex_count == 0 ||
                    mv->vertices.size() < static_cast<std::size_t>(mv->vertex_count) * 8) {
                    continue;
                }
                std::vector<btk::core::Vec3d> positions(mv->vertex_count);
                std::vector<btk::core::Vec3d> normals(mv->vertex_count);
                bool has_bad_unit = false;
                bool has_zero_normal = false;
                bool has_nonzero_normal = false;
                for (uint32_t vi = 0; vi < mv->vertex_count; ++vi) {
                    const float* v = mv->vertices.data() + static_cast<std::size_t>(vi) * 8;
                    const double px = v[0], py = v[1], pz = v[2];
                    positions[vi] = (std::isfinite(px) && std::isfinite(py) && std::isfinite(pz))
                        ? btk::core::Vec3d{px, py, pz}
                        : btk::core::Vec3d{0.0, 0.0, 0.0};
                    const double nx = v[3], ny = v[4], nz = v[5];
                    if (!std::isfinite(nx) || !std::isfinite(ny) || !std::isfinite(nz)) {
                        normals[vi] = {0.0, 0.0, 0.0};
                        has_bad_unit = true;
                        continue;
                    }
                    normals[vi] = {nx, ny, nz};
                    const double length = std::sqrt(nx * nx + ny * ny + nz * nz);
                    if (length <= 1e-6) {
                        has_zero_normal = true;
                    } else {
                        has_nonzero_normal = true;
                        if (std::abs(length - 1.0) > 0.05) {
                            has_bad_unit = true;
                        }
                    }
                }
                std::vector<uint32_t> indices;
                if (has_zero_normal && floor_meshes.count(mid) > 0) {
                    indices.assign(mv->indices.begin(), mv->indices.end());
                }
                analyze_mesh(mid, mv->name, positions, normals, has_bad_unit, has_zero_normal, has_nonzero_normal, indices);
            }
        } else if (!visible_meshes.empty()) {
            for (const auto& m : export_objects_with_fields(ctx.nmo, ctx.level, "CKMesh")) {
                if (!visible_meshes.count(m.id)) continue;
                const std::string flags_str = field_str_val(m, "flags");
                if (flags_str.find("VXMESH_PRELITMODE") != std::string::npos ||
                    (static_cast<uint32_t>(field_int_val(m, "flags", 0)) & btk::core::kVxMeshPrelitMode) != 0) {
                    continue;
                }
                auto vit = m.fields.find("vertices");
                yyjson_val* vitems = (vit != m.fields.end() && vit->second) ? yyjson_obj_get(vit->second, "items") : nullptr;
                if (!vitems || !yyjson_is_arr(vitems) || yyjson_arr_size(vitems) == 0) continue;

                const std::size_t n_verts = yyjson_arr_size(vitems);
                std::vector<btk::core::Vec3d> positions;
                std::vector<btk::core::Vec3d> normals;
                positions.reserve(n_verts);
                normals.reserve(n_verts);
                bool has_bad_unit = false;
                bool has_zero_normal = false;
                bool has_nonzero_normal = false;

                std::size_t vi = 0, vm = 0;
                yyjson_val* vobj = nullptr;
                yyjson_arr_foreach(vitems, vi, vm, vobj) {
                    std::string pos_s, nrm_s;
                    if (yyjson_val* vflds = yyjson_obj_get(vobj, "fields"); vflds && yyjson_is_arr(vflds)) {
                        std::size_t fi = 0, fm = 0;
                        yyjson_val* f = nullptr;
                        yyjson_arr_foreach(vflds, fi, fm, f) {
                            auto fn = btk::core::json_str(f, "name").value_or("");
                            auto fv = btk::core::json_str(f, "value");
                            if (!fv.has_value()) continue;
                            if (fn == "position") pos_s = std::string(*fv);
                            else if (fn == "normal") nrm_s = std::string(*fv);
                        }
                    }
                    positions.push_back(parse_vec3_text(pos_s).value_or(btk::core::Vec3d{0.0, 0.0, 0.0}));
                    auto n_opt = parse_vec3_text(nrm_s);
                    if (!n_opt.has_value()) {
                        normals.push_back({0.0, 0.0, 0.0});
                        has_bad_unit = true;
                        continue;
                    }
                    normals.push_back(*n_opt);
                    const double length = std::sqrt(n_opt->x * n_opt->x + n_opt->y * n_opt->y + n_opt->z * n_opt->z);
                    if (length <= 1e-6) {
                        has_zero_normal = true;
                    } else {
                        has_nonzero_normal = true;
                        if (std::abs(length - 1.0) > 0.05) {
                            has_bad_unit = true;
                        }
                    }
                }

                std::vector<uint32_t> indices;
                if (has_zero_normal && floor_meshes.count(m.id) > 0) {
                    auto iit = m.fields.find("face_vertex_indices");
                    yyjson_val* iitems = (iit != m.fields.end() && iit->second) ? yyjson_obj_get(iit->second, "items") : nullptr;
                    if (iitems && yyjson_is_arr(iitems)) {
                        indices.reserve(yyjson_arr_size(iitems));
                        std::size_t ii = 0, im = 0;
                        yyjson_val* iv = nullptr;
                        yyjson_arr_foreach(iitems, ii, im, iv) {
                            if (yyjson_is_int(iv) || yyjson_is_uint(iv)) {
                                indices.push_back(static_cast<uint32_t>(yyjson_get_uint(iv)));
                            }
                        }
                    }
                }
                analyze_mesh(m.id, m.name, positions, normals, has_bad_unit, has_zero_normal, has_nonzero_normal, indices);
            }
        }

        if (!non_unit.empty()) {
            std::sort(non_unit.begin(), non_unit.end());
            ctx.report.add("warning", "mesh_non_unit_normals",
                           std::to_string(non_unit.size()) + " visible mesh(es) have non-unit or non-finite vertex normals: " + join_sample(non_unit, 10));
        }
        if (!welded_hard.empty()) {
            std::sort(welded_hard.begin(), welded_hard.end());
            ctx.report.add("warning", "mesh_welded_hard_edges",
                           std::to_string(welded_hard.size()) + " visible floor mesh(es) have zero-normal vertices shared across sharp edges: " + join_sample(welded_hard, 10));
        }
    }

    if (ctx.shadow_ids.empty()) return;

    std::vector<std::string> bad_matrices;
    for (const auto& [id, ent] : ctx.entities_by_id) {
        if (ent.visible && ctx.shadow_ids.count(id) && !ent.has_valid_matrix) {
            bad_matrices.push_back(ent.name);
        }
    }
    if (!bad_matrices.empty()) {
        ctx.report.add("warning", "invalid_entity_matrix", "invalid world matrix on: " + join_sample(bad_matrices));
    }

    // Match the six significant digits of nmo object export used by published
    // geometry exemptions. Never attach a digest to an ambiguous object name.
    std::map<std::string, LevelCheckReport::ShadowObject> proofs;
    auto proof = [&](const std::string& name) {
        auto [it, inserted] = proofs.try_emplace(name, LevelCheckReport::ShadowObject{name, {}, {}});
        auto& result = it->second;
        auto ids = ctx.name_to_ids.find(name);
        if (!inserted || ids == ctx.name_to_ids.end() || ids->second.size() != 1) return result;
        const auto& obj = ctx.entities_by_id.at(ids->second.front());
        auto bridge = ctx.nmo.native_bridge();
        if (!bridge || !obj.current_mesh || !obj.has_valid_matrix) return result;
        auto mesh = bridge->mesh_view(ctx.level, obj.current_mesh);
        if (!mesh || mesh->indices.empty() || mesh->vertices.size() / 8 < mesh->vertex_count) return result;
        auto quantize = [](float v) {
            // Both conversions use the same numeric locale. Floating-point
            // charconv is unavailable on the macOS 11 deployment target.
            char buf[48];
            const int n = std::snprintf(buf, sizeof(buf), "%.6g", static_cast<double>(v));
            if (n <= 0 || static_cast<std::size_t>(n) >= sizeof(buf))
                throw std::runtime_error("invalid shadow vertex");
            char* end = nullptr;
            const double value = std::strtod(buf, &end);
            if (end != buf + n)
                throw std::runtime_error("invalid shadow vertex");
            return value;
        };
        const auto& m = obj.matrix;
        std::vector<btk::core::Vec3d> local, world;
        for (std::size_t i = 0; i < mesh->vertex_count; ++i) {
            const float* v = mesh->vertices.data() + i * 8;
            const double x = quantize(v[0]), y = quantize(v[1]), z = quantize(v[2]);
            local.push_back({x, y, z});
            world.push_back({x*m[0] + y*m[4] + z*m[8] + m[12],
                             x*m[1] + y*m[5] + z*m[9] + m[13],
                             x*m[2] + y*m[6] + z*m[10] + m[14]});
        }
        const std::vector<uint32_t> indices(mesh->indices.begin(), mesh->indices.end());
        result.mesh_sha256 = btk::core::geometry_digest(local, indices);
        result.world_sha256 = btk::core::geometry_digest(world, indices);
        return result;
    };
    auto scene = load_scene(ctx.level, ctx.nmo, true);
    struct ShEnt {
        const SceneObject* obj = nullptr;
        btk::core::UpwardTriIndex idx;
        double ymin = 0.0;
        double ymax = 0.0;
    };
    std::vector<ShEnt> sh_ents;
    std::vector<std::string> intra_overlaps;
    std::vector<std::string> bad_verts;

    for (const auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        if (std::find(obj.groups.begin(), obj.groups.end(), "Shadow") == obj.groups.end()) continue;
        bool finite = true;
        for (float v : obj.packed.positions) if (!std::isfinite(v)) { finite = false; break; }
        if (!finite) { bad_verts.push_back(obj.name); continue; }
        const std::size_t nt = obj.packed.positions.size() / 9;
        std::vector<btk::core::ShadowTri3> tris;
        tris.reserve(nt);
        for (std::size_t t = 0; t < nt; ++t) {
            const float* p = obj.packed.positions.data() + t * 9;
            tris.push_back({{{p[0], p[1], p[2]}, {p[3], p[4], p[5]}, {p[6], p[7], p[8]}}});
        }
        auto idx = btk::core::index_upward_triangles(tris);
        if (idx.up_tris.empty()) continue;
        if (btk::core::has_intra_vertical_overlap(idx)) {
            intra_overlaps.push_back(obj.name);
            ctx.report.overlaps.push_back(proof(obj.name));
        }
        sh_ents.push_back(ShEnt{&obj, std::move(idx), obj.packed.bbox_min.y, obj.packed.bbox_max.y});
    }
    if (!bad_verts.empty()) {
        ctx.report.add("warning", "invalid_mesh_vertex", "non-finite vertices on: " + join_sample(bad_verts));
    }
    if (!intra_overlaps.empty()) {
        ctx.report.add("warning", "shadow_vertical_overlap", "intra-mesh vertical shadow overlap: " + join_sample(intra_overlaps));
    }

    std::vector<std::string> bleed_pairs;
    for (std::size_t i = 0; i < sh_ents.size(); ++i) {
        for (std::size_t j = 0; j < sh_ents.size(); ++j) {
            if (i == j) continue;
            const auto& hi = sh_ents[i];
            const auto& lo = sh_ents[j];
            if (hi.ymax <= lo.ymin + btk::core::kShadowDefaultVerticalGap) continue;
            if (hi.ymin > lo.ymax + btk::core::kShadowDefaultBallHeight) continue;
            if (std::min(hi.obj->packed.bbox_max.x, lo.obj->packed.bbox_max.x) -
                std::max(hi.obj->packed.bbox_min.x, lo.obj->packed.bbox_min.x) <= 1e-4 ||
                std::min(hi.obj->packed.bbox_max.z, lo.obj->packed.bbox_max.z) -
                std::max(hi.obj->packed.bbox_min.z, lo.obj->packed.bbox_min.z) <= 1e-4) {
                continue;
            }
            bool bleeds = false;
            auto check_pair = [&](const btk::core::ShadowTriEntry& ut, const btk::core::ShadowTriEntry& lt) {
                if (ut.bbox[3] <= lt.bbox[2] + btk::core::kShadowDefaultVerticalGap) return false;
                if (std::min(ut.bbox[1], lt.bbox[1]) - std::max(ut.bbox[0], lt.bbox[0]) <= 1e-3 ||
                    std::min(ut.bbox[5], lt.bbox[5]) - std::max(ut.bbox[4], lt.bbox[4]) <= 1e-3) {
                    return false;
                }
                auto poly = btk::core::xz_tri_intersection(ut.tri, lt.tri, 1e-3);
                return !poly.empty() && btk::core::tris_bleed_upward(poly, ut.tri, lt.tri, hi.ymin);
            };
            for (const auto& [cell, hlist] : hi.idx.tri_grid) {
                auto lit = lo.idx.tri_grid.find(cell);
                if (lit == lo.idx.tri_grid.end()) continue;
                for (std::size_t ui : hlist) {
                    for (std::size_t li : lit->second) {
                        if (check_pair(hi.idx.up_tris[ui], lo.idx.up_tris[li])) { bleeds = true; break; }
                    }
                    if (bleeds) break;
                }
                if (bleeds) break;
            }
            if (!bleeds && !hi.idx.oversized.empty()) {
                for (std::size_t ui : hi.idx.oversized) {
                    for (const auto& lt : lo.idx.up_tris) {
                        if (check_pair(hi.idx.up_tris[ui], lt)) { bleeds = true; break; }
                    }
                    if (bleeds) break;
                }
            }
            if (!bleeds && !lo.idx.oversized.empty()) {
                for (std::size_t li : lo.idx.oversized) {
                    for (const auto& ut : hi.idx.up_tris) {
                        if (check_pair(ut, lo.idx.up_tris[li])) { bleeds = true; break; }
                    }
                    if (bleeds) break;
                }
            }
            if (bleeds) {
                ctx.report.bleeds.push_back({proof(hi.obj->name), proof(lo.obj->name)});
                bleed_pairs.push_back(hi.obj->name + " over " + lo.obj->name);
            }
        }
    }
    if (!bleed_pairs.empty()) {
        ctx.report.add("warning", "shadow_aabb_bleed", "cross-mesh upward shadow bleed: " + join_sample(bleed_pairs, 5));
    }

    // Check that every walkable Phys_Floors surface (Floor_Top_*, Floor_Wood, Modul_11_Wood*)
    // is either directly in visible Shadow or covered by a visible Shadow receiver at matching height.
    // Excludes obstacle/wall meshes (*_Block_*, *_Wall_*), steep >45 deg faces, and narrow bumper/curb caps (<1.5 u).
    auto is_walking_material = [](std::string_view mat) {
        return mat.starts_with("Floor_Top") || mat == "Floor_Wood" ||
               mat == "Wood_Floor" || mat.starts_with("Modul_11_Wood");
    };
    auto is_obstacle_mesh_name = [](std::string_view name) {
        return name.find("_Block_") != std::string_view::npos ||
               name.find("_Wall_") != std::string_view::npos;
    };
    auto point_in_tri_xz = [](double px, double pz, const btk::core::ShadowTri3& tri) {
        const double v0x = tri[2].x - tri[0].x, v0z = tri[2].z - tri[0].z;
        const double v1x = tri[1].x - tri[0].x, v1z = tri[1].z - tri[0].z;
        const double v2x = px - tri[0].x, v2z = pz - tri[0].z;
        const double d00 = v0x * v0x + v0z * v0z;
        const double d01 = v0x * v1x + v0z * v1z;
        const double d02 = v0x * v2x + v0z * v2z;
        const double d11 = v1x * v1x + v1z * v1z;
        const double d12 = v1x * v2x + v1z * v2z;
        const double denom = d00 * d11 - d01 * d01;
        if (std::abs(denom) <= 1e-12) return false;
        const double u = (d11 * d02 - d01 * d12) / denom;
        const double v = (d00 * d12 - d01 * d02) / denom;
        return u >= -0.02 && v >= -0.02 && (u + v) <= 1.02;
    };
    std::set<std::string> direct_shadow;
    for (const auto& obj : scene) {
        if (obj.visible && !obj.packed.empty() &&
            std::find(obj.groups.begin(), obj.groups.end(), "Shadow") != obj.groups.end()) {
            direct_shadow.insert(obj.name);
        }
    }
    auto covered_by_shadow = [&](double cx, double cy, double cz) {
        const int gx = static_cast<int>(std::floor(cx / btk::core::kShadowDefaultCellSize));
        const int gz = static_cast<int>(std::floor(cz / btk::core::kShadowDefaultCellSize));
        for (const auto& sh : sh_ents) {
            if (cx < sh.obj->packed.bbox_min.x - 0.1 || cx > sh.obj->packed.bbox_max.x + 0.1 ||
                cz < sh.obj->packed.bbox_min.z - 0.1 || cz > sh.obj->packed.bbox_max.z + 0.1 ||
                cy < sh.ymin - 1.2 || cy > sh.ymax + 1.2) {
                continue;
            }
            if (auto it = sh.idx.tri_grid.find({gx, gz}); it != sh.idx.tri_grid.end()) {
                for (std::size_t ui : it->second) {
                    const auto& ut = sh.idx.up_tris[ui];
                    if (cy >= ut.bbox[2] - 1.2 && cy <= ut.bbox[3] + 1.2 &&
                        point_in_tri_xz(cx, cz, ut.tri)) {
                        return true;
                    }
                }
            }
            for (std::size_t ui : sh.idx.oversized) {
                const auto& ut = sh.idx.up_tris[ui];
                if (cy >= ut.bbox[2] - 1.2 && cy <= ut.bbox[3] + 1.2 &&
                    point_in_tri_xz(cx, cz, ut.tri)) {
                    return true;
                }
            }
        }
        return false;
    };

    struct UncoveredTri {
        std::array<double, 9> pts{};
        double area = 0.0;
    };
    std::vector<std::string> missing_receivers;
    for (const auto& obj : scene) {
        if (obj.packed.empty() || direct_shadow.count(obj.name) > 0) continue;
        if (is_obstacle_mesh_name(obj.name)) continue;
        if (std::find(obj.groups.begin(), obj.groups.end(), "Phys_Floors") == obj.groups.end()) continue;
        const std::size_t nt = obj.packed.triangle_count();
        std::vector<UncoveredTri> uncov;
        for (std::size_t t = 0; t < nt; ++t) {
            const uint32_t mid = (t < obj.packed.tri_material_id.size()) ? obj.packed.tri_material_id[t] : 0;
            const auto mit = obj.packed.material_names_by_id.find(mid);
            const std::string_view mname = (mit != obj.packed.material_names_by_id.end())
                ? std::string_view(mit->second)
                : std::string_view{};
            if (!is_walking_material(mname)) continue;
            const float* p = obj.packed.positions.data() + t * 9;
            const double ux = p[3] - p[0], uy = p[4] - p[1], uz = p[5] - p[2];
            const double vx = p[6] - p[0], vy = p[7] - p[1], vz = p[8] - p[2];
            const double nx = uy * vz - uz * vy;
            const double ny = uz * vx - ux * vz;
            const double nz = ux * vy - uy * vx;
            const double len = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (len <= 1e-6 || (ny / len) < 0.70) continue;
            const double cx = (static_cast<double>(p[0]) + p[3] + p[6]) / 3.0;
            const double cy = (static_cast<double>(p[1]) + p[4] + p[7]) / 3.0;
            const double cz = (static_cast<double>(p[2]) + p[5] + p[8]) / 3.0;
            if (!covered_by_shadow(cx, cy, cz)) {
                UncoveredTri ut;
                for (int k = 0; k < 9; ++k) ut.pts[k] = static_cast<double>(p[k]);
                ut.area = 0.5 * len;
                uncov.push_back(ut);
            }
        }
        if (uncov.empty()) continue;

        // Group uncovered triangles by shared quantized vertices so narrow bumper/curb caps (<1.5 u)
        // are distinguished from genuine rollable road patches.
        std::vector<std::size_t> parent(uncov.size());
        for (std::size_t i = 0; i < uncov.size(); ++i) parent[i] = i;
        auto find_root = [&](std::size_t x) {
            while (parent[x] != x) {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            return x;
        };
        auto unite = [&](std::size_t a, std::size_t b) {
            a = find_root(a);
            b = find_root(b);
            if (a != b) parent[b] = a;
        };
        using VKey = std::tuple<int64_t, int64_t, int64_t>;
        std::map<VKey, std::size_t> vert_owner;
        for (std::size_t i = 0; i < uncov.size(); ++i) {
            for (int c = 0; c < 3; ++c) {
                VKey vk{
                    static_cast<int64_t>(std::llround(uncov[i].pts[c * 3 + 0] * 100.0)),
                    static_cast<int64_t>(std::llround(uncov[i].pts[c * 3 + 1] * 100.0)),
                    static_cast<int64_t>(std::llround(uncov[i].pts[c * 3 + 2] * 100.0)),
                };
                auto [it, inserted] = vert_owner.emplace(vk, i);
                if (!inserted) unite(it->second, i);
            }
        }
        std::map<std::size_t, std::vector<std::size_t>> comps;
        for (std::size_t i = 0; i < uncov.size(); ++i) {
            comps[find_root(i)].push_back(i);
        }
        bool has_walkable_gap = false;
        for (const auto& [_, idxs] : comps) {
            double comp_area = 0.0;
            std::set<std::pair<int64_t, int64_t>> seen_xz;
            std::vector<btk::core::Vec2d> uniq_xz;
            for (std::size_t i : idxs) {
                comp_area += uncov[i].area;
                for (int c = 0; c < 3; ++c) {
                    const double px = uncov[i].pts[c * 3 + 0];
                    const double pz = uncov[i].pts[c * 3 + 2];
                    if (seen_xz.insert({static_cast<int64_t>(std::llround(px * 100.0)),
                                        static_cast<int64_t>(std::llround(pz * 100.0))}).second) {
                        uniq_xz.push_back({px, pz});
                    }
                }
            }
            if (comp_area < 2.0 || uniq_xz.size() < 3) continue;
            double mx = 0.0, mz = 0.0;
            double xlo = 1e18, xhi = -1e18, zlo = 1e18, zhi = -1e18;
            for (const auto& q : uniq_xz) {
                mx += q.x;
                mz += q.y;
                xlo = std::min(xlo, q.x); xhi = std::max(xhi, q.x);
                zlo = std::min(zlo, q.y); zhi = std::max(zhi, q.y);
            }
            mx /= static_cast<double>(uniq_xz.size());
            mz /= static_cast<double>(uniq_xz.size());
            double cxx = 0.0, czz = 0.0, cxz = 0.0;
            for (const auto& q : uniq_xz) {
                const double dx = q.x - mx;
                const double dz = q.y - mz;
                cxx += dx * dx;
                czz += dz * dz;
                cxz += dx * dz;
            }
            const double theta = 0.5 * std::atan2(2.0 * cxz, cxx - czz);
            const double ct = std::cos(theta), st = std::sin(theta);
            double lo1 = 1e18, hi1 = -1e18, lo2 = 1e18, hi2 = -1e18;
            for (const auto& q : uniq_xz) {
                const double dx = q.x - mx;
                const double dz = q.y - mz;
                const double p1 = dx * ct + dz * st;
                const double p2 = -dx * st + dz * ct;
                lo1 = std::min(lo1, p1); hi1 = std::max(hi1, p1);
                lo2 = std::min(lo2, p2); hi2 = std::max(hi2, p2);
            }
            const double minor_width = std::min({xhi - xlo, zhi - zlo, hi1 - lo1, hi2 - lo2});
            if (minor_width >= 1.5) {
                has_walkable_gap = true;
                break;
            }
        }
        if (has_walkable_gap) {
            missing_receivers.push_back(obj.name);
        }
    }
    if (!missing_receivers.empty()) {
        std::sort(missing_receivers.begin(), missing_receivers.end());
        ctx.report.add("warning", "missing_shadow_receiver",
                       "walking floor surface(s) missing visible Shadow receiver: " + join_sample(missing_receivers, 8));
    }
}

void rule_sky_layer(CheckContext& ctx) {
    auto it = ctx.names_by_class.find("CK3dObject");
    bool has_sky = false;
    if (it != ctx.names_by_class.end()) {
        has_sky = std::find(it->second.begin(), it->second.end(), "SkyLayer") != it->second.end();
    }
    if (!has_sky) {
        ctx.report.add("warning", "no_sky_layer", "SkyLayer object is missing");
        return;
    }
    for (const auto& [_, ent] : ctx.entities_by_id) {
        if (ent.name == "SkyLayer" && ent.visible) {
            ctx.report.add("warning", "visible_sky_layer", "SkyLayer is visible (should be hidden)");
            return;
        }
    }
}

void rule_script_behaviors(CheckContext& ctx) {
    const bool has_bhv = ctx.names_by_class.find("CKBehavior") != ctx.names_by_class.end();
    const bool has_op = ctx.names_by_class.find("CKParameterOperation") != ctx.names_by_class.end();
    if (!has_bhv && !has_op) return;

    // Load stock whitelists from specs/script_rules.json + libnmo data_dir tables
    std::set<std::string> bb_whitelist, op_whitelist;
    std::set<std::string> stock_dlls;
    if (auto txt = btk::core::load_asset_text("specs/script_rules.json"); txt.has_value()) {
        auto sdoc = btk::core::JsonDoc::parse(*txt);
        yyjson_val* root = sdoc.root();
        if (yyjson_val* dlls = yyjson_obj_get(root, "retail_stock_dlls"); dlls && yyjson_is_arr(dlls)) {
            std::size_t i = 0, m = 0; yyjson_val* v = nullptr;
            yyjson_arr_foreach(dlls, i, m, v) {
                if (yyjson_is_str(v)) stock_dlls.insert(to_lower({yyjson_get_str(v), yyjson_get_len(v)}));
            }
        }
        auto collect_map_guids = [](yyjson_val* obj, std::set<std::string>& dst) {
            if (!obj || !yyjson_is_obj(obj)) return;
            std::size_t i = 0, m = 0; yyjson_val* k = nullptr; yyjson_val* v = nullptr;
            yyjson_obj_foreach(obj, i, m, k, v) {
                if (yyjson_is_str(v)) dst.insert(normalize_guid({yyjson_get_str(v), yyjson_get_len(v)}));
                else if (yyjson_is_obj(v)) {
                    if (auto g = btk::core::json_str(v, "guid"); g.has_value()) dst.insert(normalize_guid(*g));
                }
            }
        };
        collect_map_guids(yyjson_obj_get(root, "building_blocks"), bb_whitelist);
        collect_map_guids(yyjson_obj_get(root, "parameter_operations"), op_whitelist);
    }

    if (auto dd = btk::core::data_dir(std::filesystem::path(ctx.nmo.executable())); dd.has_value()) {
        auto read_file = [](const std::filesystem::path& p) -> std::optional<std::string> {
            std::ifstream in(p, std::ios::binary);
            if (!in) return std::nullopt;
            std::ostringstream oss; oss << in.rdbuf();
            return oss.str();
        };
        if (auto txt = read_file(*dd / "virtools_building_blocks.json"); txt.has_value()) {
            try {
                auto d = btk::core::JsonDoc::parse(*txt);
                yyjson_val* arr = yyjson_is_arr(d.root()) ? d.root() : yyjson_obj_get(d.root(), "building_blocks");
                if (arr && yyjson_is_arr(arr)) {
                    std::size_t i = 0, m = 0; yyjson_val* item = nullptr;
                    yyjson_arr_foreach(arr, i, m, item) {
                        auto dll = to_lower(btk::core::json_str(item, "dll").value_or(""));
                        if (!stock_dlls.empty() && !stock_dlls.count(dll)) continue;
                        auto g = btk::core::json_str(item, "guid_hex");
                        if (!g.has_value()) g = btk::core::json_str(item, "guid");
                        if (g.has_value()) {
                            bb_whitelist.insert(normalize_guid(*g));
                        }
                    }
                }
            } catch (...) {}
        }
        if (auto txt = read_file(*dd / "virtools_operation_types.json"); txt.has_value()) {
            try {
                auto d = btk::core::JsonDoc::parse(*txt);
                yyjson_val* arr = yyjson_is_arr(d.root()) ? d.root() : yyjson_obj_get(d.root(), "operations");
                if (arr && yyjson_is_arr(arr)) {
                    std::size_t i = 0, m = 0; yyjson_val* item = nullptr;
                    yyjson_arr_foreach(arr, i, m, item) {
                        auto g = btk::core::json_str(item, "guid_hex");
                        if (!g.has_value()) g = btk::core::json_str(item, "guid");
                        if (g.has_value()) {
                            op_whitelist.insert(normalize_guid(*g));
                        }
                    }
                }
            } catch (...) {}
        }
    }

    if (has_bhv && !bb_whitelist.empty()) {
        for (const auto& b : export_objects_with_fields(ctx.nmo, ctx.level, "CKBehavior")) {
            const std::string g = normalize_guid(field_str_val(b, "block_guid"));
            if (!g.empty() && g != "00000000-00000000" && !bb_whitelist.count(g)) {
                ctx.report.add("error", "disallowed_behavior_bb",
                               "CKBehavior " + b.name + " uses non-stock GUID " + g);
            }
        }
    }
    if (has_op && !op_whitelist.empty()) {
        for (const auto& op : export_objects_with_fields(ctx.nmo, ctx.level, "CKParameterOperation")) {
            const std::string g = normalize_guid(field_str_val(op, "operation_guid"));
            if (!g.empty() && g != "00000000-00000000" && !op_whitelist.count(g)) {
                ctx.report.add("error", "disallowed_parameter_operation",
                               "CKParameterOperation " + op.name + " uses non-stock GUID " + g);
            }
        }
    }
}

} // namespace

std::vector<std::string> level_check_rule_names() {
    return {
        "file_version",
        "mesh_vertex_limit",
        "object_classes",
        "worldaligned_flags",
        "texture_layout",
        "markers_and_checkpoints",
        "sectors_and_elements",
        "finish_balloon_ball",
        "floors_sounds_and_shadow",
        "depth_test_cubes",
        "meshes_and_shadow_geometry",
        "sky_layer",
        "script_behaviors",
    };
}

LevelCheckReport check_level(const std::filesystem::path& level, const btk::core::Nmo& nmo) {
    LevelCheckReport report;
    CheckContext ctx{level, nmo, report, 0, {}, {}, {}, {}, {}, {}, 0, {}};

    auto bridge = nmo.native_bridge();

    // 1. File version
    if (bridge) {
        try {
            ctx.file_version = static_cast<int>(bridge->file_info(level).file_version);
        } catch (...) {
            ctx.file_version = 0;
        }
    } else {
        try {
            auto vdoc = nmo.run_json({"convert", "version", level.string()});
            yyjson_val* data = yyjson_obj_get(vdoc.root(), "data");
            ctx.file_version = static_cast<int>(btk::core::json_int(data, "file_version").value_or(0));
        } catch (...) {
            ctx.file_version = 0;
        }
    }

    // 2. Object list
    const auto all_objs = nmo.object_list(level);
    for (const auto& o : all_objs) {
        ctx.names_by_class[o.class_name].push_back(o.name);
    }

    // 3. Groups (detect duplicate group names)
    if (bridge) {
        try {
            std::set<std::string> seen;
            for (const auto& g : bridge->group_list(level)) {
                if (!seen.insert(g.name).second) {
                    report.add("error", "duplicate_group", "two groups are named " + g.name);
                }
            }
        } catch (...) {
        }
    } else {
        try {
            auto gdoc = nmo.run_json({"group", "list", level.string()});
            yyjson_val* data = yyjson_obj_get(gdoc.root(), "data");
            yyjson_val* gs = data ? yyjson_obj_get(data, "groups") : nullptr;
            if (gs && yyjson_is_arr(gs)) {
                std::set<std::string> seen;
                std::size_t i = 0, m = 0; yyjson_val* item = nullptr;
                yyjson_arr_foreach(gs, i, m, item) {
                    std::string gname(btk::core::json_str(item, "name").value_or(""));
                    if (!seen.insert(gname).second) {
                        report.add("error", "duplicate_group", "two groups are named " + gname);
                    }
                }
            }
        } catch (...) {
        }
    }
    ctx.groups = nmo.groups(level);

    // 4. Export CK3dObject entities
    auto objs = export_objects_with_fields(nmo, level, "CK3dObject");
    for (std::size_t idx = 0; idx < objs.size(); ++idx) {
        const auto& eo = objs[idx];
        EntityRecord rec;
        rec.id = (eo.id != 0) ? static_cast<int64_t>(eo.id) : -static_cast<int64_t>(idx + 1);
        rec.name = eo.name;
        rec.current_mesh = static_cast<uint32_t>(field_int_val(eo, "current_mesh", 0));
        rec.moveable_flags = field_str_val(eo, "moveable_flags");
        rec.visible = true;
        if (auto vit = eo.fields.find("visibility_flags"); vit != eo.fields.end() && vit->second) {
            if (yyjson_val* fv = yyjson_obj_get(vit->second, "value"); fv && !yyjson_is_null(fv)) {
                if (yyjson_is_str(fv)) {
                    std::string_view sv(yyjson_get_str(fv), yyjson_get_len(fv));
                    rec.visible = (sv.find("CK_OBJECT_INTERFACEOBJ") != std::string_view::npos);
                } else if (yyjson_is_int(fv)) {
                    rec.visible = (yyjson_get_uint(fv) & btk::core::kNmoCkObjectVisible) != 0;
                }
            }
        }
        rec.world_matrix_str = field_str_val(eo, "world_matrix");
        if (!rec.world_matrix_str.empty()) {
            rec.matrix = parse_matrix_text(rec.world_matrix_str);
            rec.has_valid_matrix = true;
            for (double v : rec.matrix) if (!std::isfinite(v)) rec.has_valid_matrix = false;
            rec.pos = {rec.matrix[12], rec.matrix[13], rec.matrix[14]};
        }
        ctx.name_to_ids[rec.name].push_back(rec.id);
        ctx.entities_by_id[rec.id] = std::move(rec);
    }

    // 5. Mesh vertex counts
    if (bridge) {
        for (const auto& o : all_objs) {
            if (o.class_name != "CKMesh" && o.class_name != "CKPatchMesh") continue;
            try {
                if (auto mv = bridge->mesh_view(level, o.id); mv.has_value()) {
                    const int vc = static_cast<int>(mv->vertex_count);
                    ctx.mesh_vertices[o.id] = vc;
                    ctx.mesh_list.emplace_back(o.name, vc);
                }
            } catch (...) {
            }
        }
    } else {
        try {
            auto mdoc = nmo.run_json({"mesh", "list", level.string()});
            yyjson_val* data = yyjson_obj_get(mdoc.root(), "data");
            yyjson_val* ms = data ? yyjson_obj_get(data, "meshes") : nullptr;
            if (ms && yyjson_is_arr(ms)) {
                std::size_t i = 0, m = 0; yyjson_val* item = nullptr;
                yyjson_arr_foreach(ms, i, m, item) {
                    uint32_t mid = static_cast<uint32_t>(btk::core::json_int(item, "id").value_or(0));
                    int vc = static_cast<int>(btk::core::json_int(item, "vertices").value_or(0));
                    std::string mname(btk::core::json_str(item, "name").value_or(""));
                    ctx.mesh_vertices[mid] = vc;
                    ctx.mesh_list.emplace_back(std::move(mname), vc);
                }
            }
        } catch (...) {
        }
    }

    // 6. Execute all 13 rules in exact registration order
    rule_file_version(ctx);
    rule_mesh_vertex_limit(ctx);
    rule_object_classes(ctx);
    rule_worldaligned_flags(ctx);
    rule_texture_layout(ctx);
    rule_markers_and_checkpoints(ctx);
    rule_sectors_and_elements(ctx);
    rule_finish_balloon_ball(ctx);
    rule_floors_sounds_and_shadow(ctx);
    rule_depth_test_cubes(ctx);
    rule_meshes_and_shadow_geometry(ctx);
    rule_sky_layer(ctx);
    rule_script_behaviors(ctx);

    return report;
}

std::string LevelCheckReport::to_json(const std::filesystem::path& level, bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    auto ls = level.string();
    yyjson_mut_obj_add_strcpy(doc.get(), root, "level", ls.c_str());
    yyjson_mut_obj_add_int(doc.get(), root, "errors", count("error"));
    yyjson_mut_obj_add_int(doc.get(), root, "warnings", count("warning"));
    yyjson_mut_obj_add_int(doc.get(), root, "notes", count("info"));
    yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
    for (const auto& f : items) {
        yyjson_mut_val* fo = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), fo, "severity", f.severity.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), fo, "code", f.code.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), fo, "message", f.message.c_str());
        if (f.code == "shadow_vertical_overlap" && !overlaps.empty()) {
            auto* details = yyjson_mut_obj_add_arr(doc.get(), fo, "object_details");
            for (const auto& obj : overlaps) {
                auto* item = yyjson_mut_arr_add_obj(doc.get(), details);
                yyjson_mut_obj_add_strcpy(doc.get(), item, "name", obj.name.c_str());
                yyjson_mut_obj_add_strcpy(doc.get(), item, "mesh_sha256", obj.mesh_sha256.c_str());
                yyjson_mut_obj_add_strcpy(doc.get(), item, "world_sha256", obj.world_sha256.c_str());
            }
        }
        if (f.code == "shadow_aabb_bleed" && !bleeds.empty()) {
            auto* details = yyjson_mut_obj_add_arr(doc.get(), fo, "pair_details");
            for (const auto& [upper, lower] : bleeds) {
                auto* item = yyjson_mut_arr_add_obj(doc.get(), details);
                yyjson_mut_obj_add_strcpy(doc.get(), item, "upper", upper.name.c_str());
                yyjson_mut_obj_add_strcpy(doc.get(), item, "lower", lower.name.c_str());
                yyjson_mut_obj_add_strcpy(doc.get(), item, "upper_mesh_sha256", upper.mesh_sha256.c_str());
                yyjson_mut_obj_add_strcpy(doc.get(), item, "lower_mesh_sha256", lower.mesh_sha256.c_str());
                yyjson_mut_obj_add_strcpy(doc.get(), item, "upper_world_sha256", upper.world_sha256.c_str());
                yyjson_mut_obj_add_strcpy(doc.get(), item, "lower_world_sha256", lower.world_sha256.c_str());
            }
        }
        yyjson_mut_arr_append(arr, fo);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "findings", arr);
    return doc.dump(pretty);
}

} // namespace btk::extract
