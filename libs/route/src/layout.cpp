#include "btk/route/layout.hpp"
#include "layout_internal.hpp"

#include "btk/core/embedded_assets.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/project.hpp"
#include "btk/core/registry.hpp"
#include "btk/game/catalog.hpp"
#include "btk/kit/architecture.hpp"
#include "btk/kit/pieces.hpp"
#include "btk/kit/railings.hpp"
#include "btk/kit/sculpt.hpp"
#include "btk/kit/shapes.hpp"
#include "btk/route/analysis.hpp"
#include "btk/route/progression.hpp"
#include "btk/route/shadow_split.hpp"
#include "btk/route/specs.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <numbers>
#include <set>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace btk::route {

bool PortSection::is_standard_floor() const noexcept {
    return kind == "floor" &&
           std::abs(bank) <= 1e-4 &&
           std::abs(width - btk::kit::kFloorNarrow) <= 1e-4 &&
           profile == btk::kit::v_section();
}

bool PortSection::is_standard_rail() const noexcept {
    return kind == "rail" &&
           std::abs(bank) <= 1e-4 &&
           std::abs(gauge - btk::kit::kRailGauge) <= 1e-4 &&
           std::abs(radius - btk::kit::kRailTube) <= 1e-4;
}

namespace detail {

// Defined in attachments.cpp
std::string part_id(const PartRecord& part);
void bind_scenery_objects(RouteLayout& layout, yyjson_val* manifest_root);

// Defined in scenery.cpp
void prepare_and_fit_scenery(
    RouteLayout& layout,
    yyjson_val* route_obj,
    const std::filesystem::path& out_dir,
    bool has_native_elements,
    const std::vector<std::vector<Box6>>& part_solids,
    const std::vector<std::vector<Box6>>& part_rooms,
    const std::vector<std::vector<Box6>>& part_floor_solids,
    const std::vector<std::vector<btk::core::Triangle>>& part_surface_tris,
    const std::vector<std::vector<std::array<btk::kit::Ring, 2>>>& part_rail_segments,
    const std::vector<std::uint8_t>& part_has_floors,
    std::vector<btk::core::Vec3d>& out_towers,
    std::vector<btk::core::Vec3d>& out_sticks,
    bool& out_has_braces,
    std::string& out_scenery_placement_json);

void check_exported_scenery(
    const RouteLayout& layout,
    const std::filesystem::path& out_dir,
    yyjson_val* manifest_root,
    const std::vector<std::vector<Box6>>& part_floor_solids,
    const std::vector<std::vector<std::array<btk::kit::Ring, 2>>>& part_rail_segments);

namespace {

struct NamedAreaExtra {
    bool is_switch = false;
    std::size_t grid_idx = 0;
    double h = 0.0;
    std::size_t step = 0;
    std::size_t first_point = 0;
    std::vector<std::pair<std::pair<double, double>, btk::core::Heading2>> free_sides;
};

struct WaitingBranch {
    int sec_idx = 1;
    std::string target;
    std::size_t from_step = 0;
    std::size_t from_piece_index = 0;
    TrackCursor entry_tr;
    std::size_t leave_idx = 0;
    std::string br_json;
};

struct PartGeomBundle {
    std::vector<std::vector<Box6>> part_solids;
    std::vector<std::vector<Box6>> part_rooms;
    std::vector<std::vector<Box6>> part_floor_solids;
    std::vector<std::vector<btk::core::Triangle>> part_surface_tris;
    std::vector<std::vector<std::array<btk::kit::Ring, 2>>> part_rail_segments;
    std::vector<std::uint8_t> part_has_floors;
    std::map<std::size_t, std::size_t> part_elem_begin;
    std::map<std::size_t, std::size_t> part_mod_begin;
    std::map<std::size_t, std::size_t> part_mf_begin;
    std::map<std::size_t, std::size_t> part_pillar_begin;
    std::vector<std::size_t> extras_face_count;
    std::vector<std::vector<std::size_t>> grid_piece_count;
    std::vector<std::size_t> rail_run_count;
    std::vector<std::size_t> railing_count;
    std::size_t elem_count = 0;
    std::size_t mod_count = 0;
    std::size_t mf_count = 0;
    std::size_t pillar_count = 0;
};

struct LayoutBuildCtx {
    RouteLayout* layout = nullptr;
    yyjson_val* defs = nullptr;
    PartGeomBundle* geom = nullptr;
    std::map<std::string, NamedAreaExtra> named_extra;
    std::map<std::string, int> node_sectors;
    std::map<std::string, std::vector<WaitingBranch>> waiting;
    std::set<std::string> switches_satisfied;
    std::size_t pending_first_point = 0;
    std::size_t pending_grid_idx = 0;
    std::size_t current_piece_number = 0;
    std::size_t current_from_step = 0;
};

thread_local LayoutBuildCtx* g_build_ctx = nullptr;

struct BuildCtxGuard {
    LayoutBuildCtx* prev = nullptr;
    explicit BuildCtxGuard(LayoutBuildCtx* next) noexcept : prev(g_build_ctx) {
        g_build_ctx = next;
    }
    ~BuildCtxGuard() {
        g_build_ctx = prev;
    }
};

std::string serialize_val(yyjson_val* v) {
    if (!v) return {};
    char* s = yyjson_val_write(v, 0, nullptr);
    if (!s) return {};
    std::string out(s);
    std::free(s);
    return out;
}

Box6 room_box(const Box6& b) noexcept {
    return {b[0], b[1], b[2], b[3] + 4.5, b[4], b[5]};
}

std::vector<btk::core::Triangle> extract_mesh_tris_range(
    const btk::core::MeshBuilder& mb,
    std::size_t face_begin,
    std::size_t face_end) {
    if (face_end <= face_begin) return {};
    if (face_begin == 0 && face_end >= mb.face_count()) {
        return btk::core::read_obj_text(mb.to_obj_text());
    }
    const auto all_faces = btk::core::extract_faces(mb);
    const std::size_t hi = std::min(face_end, all_faces.size());
    if (face_begin >= hi) return {};
    std::vector<btk::core::FaceRecord> slice(
        all_faces.begin() + static_cast<std::ptrdiff_t>(face_begin),
        all_faces.begin() + static_cast<std::ptrdiff_t>(hi));
    btk::core::MeshBuilder sub;
    btk::core::append_faces(sub, slice);
    if (sub.face_count() == 0) return {};
    return btk::core::read_obj_text(sub.to_obj_text());
}

std::size_t claim_part(
    RouteLayout& layout,
    PartGeomBundle* geom,
    int sec_idx,
    const std::string& what,
    SectorData& sec,
    TrackCursor& tr,
    std::optional<std::size_t> after_step = std::nullopt) {
    PartRecord pr;
    pr.step = layout.parts.size();
    pr.sector = sec_idx;
    pr.what = what;
    pr.after = after_step;
    pr.deck = tr.deck;
    pr.end_pos = btk::core::Vec3d{tr.x, tr.h, tr.z};
    pr.end_heading = tr.d;

    std::vector<Box6> solids;
    std::vector<Box6> rooms;
    std::vector<Box6> floor_solids;
    std::vector<btk::core::Triangle> surf_tris;
    std::vector<std::array<btk::kit::Ring, 2>> rail_segs;
    bool has_floor_surfaces = false;

    if (geom) {
        const std::size_t si = static_cast<std::size_t>(sec_idx - 1);
        while (geom->extras_face_count.size() <= si) {
            geom->extras_face_count.push_back(0);
            geom->grid_piece_count.emplace_back();
            geom->rail_run_count.push_back(0);
            geom->railing_count.push_back(0);
        }

        // 1. Elements, modules, module_floors, pillars
        for (std::size_t i = geom->elem_count; i < layout.elements.size(); ++i) {
            pr.elements.push_back(layout.elements[i]);
        }
        geom->elem_count = layout.elements.size();

        for (std::size_t i = geom->mod_count; i < layout.modules.size(); ++i) {
            pr.modules.push_back(layout.modules[i]);
        }
        geom->mod_count = layout.modules.size();

        for (std::size_t i = geom->mf_count; i < layout.module_floors.size(); ++i) {
            pr.module_floors.push_back(layout.module_floors[i]);
        }
        geom->mf_count = layout.module_floors.size();

        for (std::size_t i = geom->pillar_count; i < layout.pillars.size(); ++i) {
            pr.pillars.push_back(layout.pillars[i]);
        }
        geom->pillar_count = layout.pillars.size();

        // 2. Grid pieces delta -> exact world boxes + surface tris
        while (geom->grid_piece_count[si].size() < sec.grids.size()) {
            geom->grid_piece_count[si].push_back(0);
        }
        for (std::size_t gi = 0; gi < sec.grids.size(); ++gi) {
            const auto& grid = sec.grids[gi];
            const std::size_t p_begin = geom->grid_piece_count[si][gi];
            const std::size_t p_end = grid.pieces().size();
            if (p_end > p_begin) {
                pr.grid_indices.push_back(gi);
                has_floor_surfaces = true;
                for (std::size_t pidx = p_begin; pidx < p_end; ++pidx) {
                    const auto& piece = grid.pieces()[pidx];
                    std::set<std::size_t> only_p{pidx};
                    btk::core::MeshBuilder probe;
                    grid.build(probe, &only_p);
                    if (probe.face_count() > 0) {
                        auto tris = btk::core::read_obj_text(probe.to_obj_text());
                        if (!tris.empty()) {
                            double min_x = 1e30, min_z = 1e30;
                            for (const auto& t : tris) {
                                for (const auto& pt : t.points) {
                                    min_x = std::min(min_x, pt.x);
                                    min_z = std::min(min_z, pt.z);
                                }
                            }
                            const double ox = min_x - piece.rect[0] * btk::kit::kFloorCell;
                            const double oz = min_z - piece.rect[1] * btk::kit::kFloorCell;
                            const int i0 = piece.rect[0], j0 = piece.rect[1], i1 = piece.rect[2], j1 = piece.rect[3];
                            std::vector<std::array<int, 4>> strips;
                            if (piece.y0 == piece.y1) {
                                strips.push_back({i0, j0, i1, j1});
                            } else if (piece.axis == 0) {
                                for (int i = i0; i < i1; ++i) strips.push_back({i, j0, i + 1, j1});
                            } else {
                                for (int j = j0; j < j1; ++j) strips.push_back({i0, j, i1, j + 1});
                            }
                            for (const auto& st : strips) {
                                double low = 1e30, high = -1e30;
                                for (int ii : {st[0], st[2]}) {
                                    for (int jj : {st[1], st[3]}) {
                                        const double h = piece.height(ii, jj);
                                        low = std::min(low, h);
                                        high = std::max(high, h);
                                    }
                                }
                                Box6 sb{
                                    ox + st[0] * btk::kit::kFloorCell,
                                    ox + st[2] * btk::kit::kFloorCell,
                                    low - btk::kit::kFloorWall,
                                    high + btk::kit::kFloorRise,
                                    oz + st[1] * btk::kit::kFloorCell,
                                    oz + st[3] * btk::kit::kFloorCell,
                                };
                                solids.push_back(sb);
                                floor_solids.push_back(sb);
                                rooms.push_back(room_box({sb[0], sb[1], low, high + btk::kit::kFloorRise, sb[4], sb[5]}));
                            }
                            surf_tris.insert(surf_tris.end(), tris.begin(), tris.end());
                        }
                    }
                }
            }
            geom->grid_piece_count[si][gi] = p_end;
        }

        // 3. Extras mesh delta
        const std::size_t ef0 = geom->extras_face_count[si];
        const std::size_t ef1 = sec.extras_mesh.face_count();
        if (ef1 > ef0) {
            has_floor_surfaces = true;
            auto etris = extract_mesh_tris_range(sec.extras_mesh, ef0, ef1);
            if (!etris.empty()) {
                Box6 eb{1e30, -1e30, 1e30, -1e30, 1e30, -1e30};
                for (const auto& t : etris) {
                    Box6 tb{1e30, -1e30, 1e30, -1e30, 1e30, -1e30};
                    for (const auto& pt : t.points) {
                        tb[0] = std::min(tb[0], pt.x); tb[1] = std::max(tb[1], pt.x);
                        tb[2] = std::min(tb[2], pt.y); tb[3] = std::max(tb[3], pt.y);
                        tb[4] = std::min(tb[4], pt.z); tb[5] = std::max(tb[5], pt.z);
                    }
                    eb[0] = std::min(eb[0], tb[0]); eb[1] = std::max(eb[1], tb[1]);
                    eb[2] = std::min(eb[2], tb[2]); eb[3] = std::max(eb[3], tb[3]);
                    eb[4] = std::min(eb[4], tb[4]); eb[5] = std::max(eb[5], tb[5]);
                    floor_solids.push_back(tb);
                }
                solids.push_back(eb);
                rooms.push_back(room_box(eb));
                surf_tris.insert(surf_tris.end(), etris.begin(), etris.end());
            }
        }
        geom->extras_face_count[si] = ef1;

        // 4. Railings delta
        const std::size_t rl0 = geom->railing_count[si];
        const std::size_t rl1 = sec.railings.size();
        for (std::size_t ri = rl0; ri < rl1; ++ri) {
            const auto& path = sec.railings[ri];
            for (std::size_t k = 1; k < path.size(); ++k) {
                const auto& a = path[k - 1];
                const auto& b = path[k];
                const double rad = 0.08;
                solids.push_back({
                    std::min(a.x, b.x) - rad, std::max(a.x, b.x) + rad,
                    std::min(a.y, b.y) - rad, std::max(a.y, b.y) + rad,
                    std::min(a.z, b.z) - rad, std::max(a.z, b.z) + rad,
                });
            }
        }
        geom->railing_count[si] = rl1;

        // 5. Rail segments delta
        const std::size_t rr0 = geom->rail_run_count[si];
        const std::size_t rr1 = sec.rails.runs.size();
        for (std::size_t ri = rr0; ri < rr1; ++ri) {
            const auto& rings = sec.rails.runs[ri].rings;
            for (std::size_t k = 1; k < rings.size(); ++k) {
                rail_segs.push_back({rings[k - 1], rings[k]});
            }
        }
        geom->rail_run_count[si] = rr1;
        if (tr.active_run.has_value() && tr.active_run->size() >= 2) {
            const auto& rings = *tr.active_run;
            for (std::size_t k = 1; k < rings.size(); ++k) {
                rail_segs.push_back({rings[k - 1], rings[k]});
            }
        }

        geom->part_solids.push_back(std::move(solids));
        geom->part_rooms.push_back(std::move(rooms));
        geom->part_floor_solids.push_back(std::move(floor_solids));
        geom->part_surface_tris.push_back(std::move(surf_tris));
        geom->part_rail_segments.push_back(std::move(rail_segs));
        geom->part_has_floors.push_back(has_floor_surfaces ? 1 : 0);
    }

    const std::size_t step = pr.step;
    layout.parts.push_back(std::move(pr));
    return step;
}

void index_part_mechanisms(RouteLayout& layout, std::size_t part_idx) {
    const auto& pr = layout.parts[part_idx];
    const std::string pid = part_id(pr);
    std::map<std::string, int> counts;
    // Register mechanism_ids matching mechanism_placement.py: modules first, then elements
    for (std::size_t mi = layout.modules.size() - pr.modules.size(); mi < layout.modules.size(); ++mi) {
        const auto& kind = layout.modules[mi].kind;
        if (kind.rfind("P_Modul_", 0) != 0) continue;
        const std::string key = pid + "/mechanism/" + kind + "/" + std::to_string(counts[kind]++);
        if (!layout.mechanism_ids.emplace(key, mi).second) {
            throw std::invalid_argument("duplicate mechanism: " + key);
        }
    }
}

void register_waiting_target_from_layout(LayoutBuildCtx* ctx, const std::string& name, int sec_idx, std::size_t step) {
    if (!ctx) return;
    if (ctx->layout->named.contains(name)) {
        auto it = ctx->named_extra.find(name);
        if (it != ctx->named_extra.end()) {
            it->second.step = step;
        } else {
            NamedAreaExtra ex;
            ex.is_switch = false;
            ex.h = ctx->layout->named[name].position.y;
            ex.step = step;
            ex.first_point = ctx->pending_first_point;
            ctx->named_extra.emplace(name, std::move(ex));
        }
        ctx->node_sectors[name] = sec_idx;
    }
    if (ctx->layout->switches.contains(name)) {
        NamedAreaExtra ex;
        ex.is_switch = true;
        ex.h = ctx->layout->switches[name].position.y;
        ex.step = step;
        ctx->named_extra[name] = std::move(ex);
        ctx->node_sectors[name] = sec_idx;
    }
}

void join_branch_target(
    LayoutBuildCtx* ctx,
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    const std::string& target,
    TrackCursor& btr,
    const std::string& to_port) {
    if (auto sw_it = layout.switches.find(target); sw_it != layout.switches.end()) {
        flush_active_run(sec, btr);
        if (ctx) ctx->switches_satisfied.insert(target);
        return;
    }
    auto nit = layout.named.find(target);
    if (nit == layout.named.end()) {
        throw std::invalid_argument("unknown branch target: " + target);
    }
    if (!to_port.empty() && nit->second.ports.contains(to_port)) {
        flush_active_run(sec, btr);
        return;
    }
    if (ctx && ctx->named_extra.contains(target)) {
        auto& ex = ctx->named_extra[target];
        const int tsec = ctx->node_sectors.contains(target) ? ctx->node_sectors[target] : sec_idx;
        if (tsec >= 1 && static_cast<std::size_t>(tsec) <= layout.sectors.size()) {
            auto& target_sec = layout.sectors[static_cast<std::size_t>(tsec - 1)];
            if (!ex.is_switch && ex.grid_idx < target_sec.grids.size()) {
                flush_active_run(sec, btr);
                const auto d_in = snap_cardinal(btr.d);
                auto side_it = ex.free_sides.begin();
                for (auto it = ex.free_sides.begin(); it != ex.free_sides.end(); ++it) {
                    const auto back = btk::core::back_of(it->second);
                    if (std::abs(back.x - d_in.x) < 1e-6 && std::abs(back.y - d_in.y) < 1e-6) {
                        side_it = it;
                        break;
                    }
                }
                if (side_it != ex.free_sides.end()) {
                    open_grid_edge(target_sec.grids[ex.grid_idx], side_it->first.first, side_it->first.second,
                                   side_it->second, btk::kit::kFloorNarrow);
                    if (tsec == sec_idx && !btr.free_port.has_value() &&
                        btr.grid_idx < sec.grids.size() && btr.grid_idx != ex.grid_idx) {
                        dock_grid_edge(sec.grids[btr.grid_idx], btr.x, btr.z, d_in);
                    }
                    ex.free_sides.erase(side_it);
                }
            }
        }
        return;
    }
    flush_active_run(sec, btr);
    (void)sec_idx;
}

void execute_branch_item(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* br,
    TrackCursor btr,
    std::size_t from_step,
    std::size_t from_piece_index,
    std::size_t leave_idx,
    bool is_waiting_call,
    yyjson_val* defs);

void flush_waiting_branches(LayoutBuildCtx* ctx, SectorData& sec, yyjson_val* defs) {
    if (!ctx || ctx->waiting.empty()) return;
    bool progress = true;
    while (progress) {
        progress = false;
        std::vector<std::string> ready;
        for (const auto& [target, _] : ctx->waiting) {
            if (ctx->layout->named.contains(target) || ctx->layout->switches.contains(target)) {
                ready.push_back(target);
            }
        }
        for (const auto& target : ready) {
            progress = true;
            auto list = std::move(ctx->waiting[target]);
            ctx->waiting.erase(target);
            for (auto& wb : list) {
                auto doc = btk::core::JsonDoc::parse(wb.br_json);
                execute_branch_item(
                    *ctx->layout, wb.sec_idx, sec, doc.root(), wb.entry_tr,
                    wb.from_step, wb.from_piece_index, wb.leave_idx, true, defs);
            }
        }
    }
}

void execute_branch_item(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* br,
    TrackCursor btr,
    std::size_t from_step,
    std::size_t from_piece_index,
    std::size_t leave_idx,
    bool /*is_waiting_call*/,
    yyjson_val* defs) {
    const std::string target(btk::core::json_str(br, "to").value_or(""));
    const std::string to_port(btk::core::json_str(br, "to_port").value_or(""));
    const bool visit = btk::core::json_bool(br, "visit").value_or(false);
    const bool take = btk::core::json_bool(br, "take").value_or(false);
    const bool crossing = btk::core::json_bool(br, "cross_sector").value_or(false);
    const std::string role(btk::core::json_str(br, "role").value_or(""));
    std::string end_mode(btk::core::json_str(br, "end_mode").value_or(""));
    const std::string branch_id(
        btk::core::json_str(br, "id").value_or(
            "s" + std::to_string(sec_idx) + "_p" + std::to_string(from_piece_index) +
            "_b" + std::to_string(layout.branch_records.size() + 1)));

    if (!role.empty() && role != "alt_main" && role != "optional" &&
        role != "decoy_deadend" && role != "decoy_trap" &&
        role != "decoy_loopback" && role != "decoy_gate") {
        throw std::invalid_argument("branch '" + branch_id + "': unknown role '" + role + "'");
    }
    if (!end_mode.empty() && end_mode != "rejoin" && end_mode != "return" &&
        end_mode != "deadend" && end_mode != "trap" &&
        end_mode != "loopback" && end_mode != "gate") {
        throw std::invalid_argument("branch '" + branch_id + "': unknown end_mode '" + end_mode + "'");
    }
    if (visit && !target.empty()) {
        throw std::invalid_argument("branch cannot specify both 'visit' and 'to'");
    }
    if (take && target.empty()) {
        throw std::invalid_argument("branch with 'take' must specify 'to'");
    }

    yyjson_val* bpieces = yyjson_obj_get(br, "route");
    if (!bpieces) bpieces = yyjson_obj_get(br, "pieces");
    if (!bpieces || !yyjson_is_arr(bpieces) || yyjson_arr_size(bpieces) == 0) {
        throw std::invalid_argument("a branch must have a non-empty route of pieces");
    }

    if (crossing) {
        layout.has_branch_roles = true;
        if (role != "optional" || end_mode != "rejoin" || target.empty() || visit || take ||
            !to_port.empty() || btk::core::json_bool(br, "push").value_or(false)) {
            throw std::invalid_argument("cross_sector requires an optional static rejoin to an earlier area");
        }
        if (!g_build_ctx) throw std::invalid_argument("cross_sector requires active layout context");
        auto nsec_it = g_build_ctx->node_sectors.find(target);
        if (nsec_it == g_build_ctx->node_sectors.end() || nsec_it->second >= sec_idx) {
            throw std::invalid_argument("cross_sector target must be an area in an earlier sector");
        }
        btr.floor = FloorKind::Road;
    }
    if (!role.empty() || !end_mode.empty()) {
        layout.has_branch_roles = true;
        if (end_mode.empty()) {
            if (role == "alt_main") end_mode = "rejoin";
            else if (role == "decoy_deadend") end_mode = "deadend";
            else if (role == "decoy_trap") end_mode = "trap";
            else if (role == "decoy_loopback") end_mode = "loopback";
            else if (role == "decoy_gate") end_mode = target.empty() ? "gate" : "rejoin";
            else end_mode = target.empty() ? (visit ? "return" : "deadend") : "rejoin";
        }
    }

    if (auto dv = btk::core::json_int(br, "deck")) {
        btr.deck = static_cast<int>(*dv);
    }

    const std::string saved_ball = layout.last_ball;
    sync_point_entries(layout);
    const std::size_t mark = layout.points.size();
    record_point(layout, btr.x, btr.h, btr.z);

    const btk::core::Vec3d entry_pos_3d{btr.x, btr.h + btk::kit::kFloorRise, btr.z};
    const btk::core::Heading2 entry_d = btr.d;
    std::vector<btk::core::Vec3d> waypoints_3d{entry_pos_3d};

    std::size_t pi = 0, pm = 0;
    yyjson_val* bp = nullptr;
    yyjson_arr_foreach(bpieces, pi, pm, bp) {
        if (g_build_ctx) g_build_ctx->pending_first_point = layout.points.size();
        lay_piece_dispatch(layout, sec_idx, sec, bp, btr, defs);
        // Track trafos added during branch elements
        for (const auto& el : layout.elements) {
            if (el.kind == "P_Trafo_Paper") layout.trafos.insert("Paper");
            else if (el.kind == "P_Trafo_Stone") layout.trafos.insert("Stone");
            else if (el.kind == "P_Trafo_Wood") layout.trafos.insert("Wood");
        }
        if (g_build_ctx) {
            const std::string what = "branch";
            const std::size_t pstep = claim_part(
                layout, g_build_ctx->geom, sec_idx, what, sec, btr,
                from_step);
            layout.parts[pstep].index = from_piece_index;
            layout.parts[pstep].branch = pi + 1;
            if (auto id = btk::core::json_str(bp, "id")) {
                layout.parts[pstep].entity_id = "route/id/" + std::string(*id);
            }
            index_part_mechanisms(layout, pstep);
            for (const auto& [nm, _] : layout.named) {
                if (g_build_ctx && !g_build_ctx->node_sectors.contains(nm)) {
                    register_waiting_target_from_layout(g_build_ctx, nm, sec_idx, pstep);
                }
            }
            for (const auto& [sw, _] : layout.switches) {
                if (g_build_ctx && !g_build_ctx->node_sectors.contains(sw)) {
                    register_waiting_target_from_layout(g_build_ctx, sw, sec_idx, pstep);
                }
            }
        }
        waypoints_3d.push_back({btr.x, btr.h + btk::kit::kFloorRise, btr.z});
        if (g_build_ctx) flush_waiting_branches(g_build_ctx, sec, defs);
    }

    const std::string branch_exit_ball = layout.last_ball;
    if (!target.empty()) {
        join_branch_target(g_build_ctx, layout, sec_idx, sec, target, btr, to_port);
    } else if (end_mode == "trap" || end_mode == "loopback") {
        flush_active_run(sec, btr);
    } else {
        flush_active_run(sec, btr);
    }

    BranchRecord rec;
    rec.id = branch_id;
    rec.role = role.empty() ? (visit ? "legacy_visit" : (take ? "legacy_take" : "legacy")) : role;
    rec.end_mode = end_mode.empty() ? (target.empty() ? (visit ? "return" : "deadend") : "rejoin") : end_mode;
    rec.sector = sec_idx;
    rec.from_step = from_step;
    rec.from_piece_index = from_piece_index;
    rec.to_node = target;
    rec.to_port = to_port;
    if (!target.empty() && g_build_ctx) {
        if (auto nsec = g_build_ctx->node_sectors.find(target); nsec != g_build_ctx->node_sectors.end()) {
            rec.to_sector = nsec->second;
        }
    }
    rec.visit = visit;
    rec.take = take;
    rec.cross_sector = crossing;
    if (auto dv = btk::core::json_int(br, "deck")) rec.deck = static_cast<int>(*dv);
    if (auto rv = btk::core::json_num(br, "rise")) rec.rise = *rv;
    rec.entry_pos = entry_pos_3d;
    rec.entry_heading = entry_d;
    rec.exit_pos = {btr.x, btr.h + btk::kit::kFloorRise, btr.z};
    rec.exit_heading = btr.d;
    rec.entry_ball = saved_ball;
    rec.exit_ball = branch_exit_ball;
    rec.waypoints_3d = std::move(waypoints_3d);
    layout.branch_records.push_back(std::move(rec));

    sync_point_entries(layout);
    if (visit) {
        if (btr.floor == FloorKind::Area && layout.points.size() > mark + 1) {
            layout.points.pop_back();
            if (!layout.points3d.empty()) layout.points3d.pop_back();
            if (!layout.point_entries.empty()) layout.point_entries.pop_back();
        }
        const std::size_t end_sz = layout.points.size();
        if (end_sz >= mark + 2) {
            for (std::size_t k = end_sz - 1; k > mark; --k) {
                const std::size_t idx = k - 1;
                layout.points.push_back(layout.points[idx]);
                layout.points3d.push_back(layout.points3d[idx]);
                layout.point_entries.push_back(layout.point_entries[idx]);
            }
        }
    } else if (take) {
        std::vector<std::array<double, 2>> taken_pts(
            layout.points.begin() + static_cast<std::ptrdiff_t>(mark), layout.points.end());
        std::vector<btk::core::Vec3d> taken_pts3d(
            layout.points3d.begin() + static_cast<std::ptrdiff_t>(mark), layout.points3d.end());
        std::vector<RoutePointEntry> taken_entries(
            layout.point_entries.begin() + static_cast<std::ptrdiff_t>(mark), layout.point_entries.end());
        layout.points.erase(layout.points.begin() + static_cast<std::ptrdiff_t>(mark), layout.points.end());
        layout.points3d.erase(layout.points3d.begin() + static_cast<std::ptrdiff_t>(mark), layout.points3d.end());
        layout.point_entries.erase(layout.point_entries.begin() + static_cast<std::ptrdiff_t>(mark), layout.point_entries.end());

        std::size_t target_fp = layout.points.size();
        if (g_build_ctx && g_build_ctx->named_extra.contains(target)) {
            target_fp = g_build_ctx->named_extra[target].first_point;
        }
        const std::size_t lo = std::min(leave_idx, layout.points.size());
        const std::size_t hi = std::max(lo, std::min(target_fp, layout.points.size()));
        layout.points.erase(layout.points.begin() + static_cast<std::ptrdiff_t>(lo),
                            layout.points.begin() + static_cast<std::ptrdiff_t>(hi));
        layout.points.insert(layout.points.begin() + static_cast<std::ptrdiff_t>(lo),
                             taken_pts.begin(), taken_pts.end());
        layout.points3d.erase(layout.points3d.begin() + static_cast<std::ptrdiff_t>(lo),
                              layout.points3d.begin() + static_cast<std::ptrdiff_t>(hi));
        layout.points3d.insert(layout.points3d.begin() + static_cast<std::ptrdiff_t>(lo),
                               taken_pts3d.begin(), taken_pts3d.end());
        layout.point_entries.erase(layout.point_entries.begin() + static_cast<std::ptrdiff_t>(lo),
                                   layout.point_entries.begin() + static_cast<std::ptrdiff_t>(hi));
        layout.point_entries.insert(layout.point_entries.begin() + static_cast<std::ptrdiff_t>(lo),
                                    taken_entries.begin(), taken_entries.end());
    } else {
        // !visit && !take: exclude branch waypoints and restore last_ball
        layout.points.erase(layout.points.begin() + static_cast<std::ptrdiff_t>(mark), layout.points.end());
        layout.points3d.erase(layout.points3d.begin() + static_cast<std::ptrdiff_t>(mark), layout.points3d.end());
        layout.point_entries.erase(layout.point_entries.begin() + static_cast<std::ptrdiff_t>(mark), layout.point_entries.end());
        layout.last_ball = saved_ball;
    }
}

void apply_entry_placement(
    RouteLayout& layout,
    SectorData& sec,
    yyjson_val* piece,
    const std::string& kind,
    const std::string& pose_name,
    TrackCursor& tr) {
    auto pit = layout.placements.find(pose_name);
    if (pit == layout.placements.end()) return;
    const auto& val = pit->second;
    const bool changed =
        std::hypot(tr.x - val.position.x, tr.z - val.position.z) > 1e-6 ||
        std::abs(tr.h - val.position.y) > 1e-6 ||
        std::hypot(tr.d.x - val.heading.x, tr.d.y - val.heading.y) > 1e-6;
    if (!changed) return;

    const bool arbitrary = (kind == "floor_path" || kind == "rail_path" ||
                            kind == "connector" || kind == "floor_polygon" || kind == "spiral");
    const auto is_cardinal = [](btk::core::Heading2 h) {
        return (std::abs(std::abs(h.x) - 1.0) < 1e-6 && std::abs(h.y) < 1e-6) ||
               (std::abs(std::abs(h.y) - 1.0) < 1e-6 && std::abs(h.x) < 1e-6);
    };
    if (!arbitrary && !is_cardinal(val.heading)) {
        throw std::invalid_argument("native grid pieces rotate in 90 degree steps; use a free path for arbitrary headings");
    }
    const double x = val.position.x;
    const double y = val.position.y;
    const double z = val.position.z;
    const double dx = val.heading.x;
    const double dz = val.heading.y;
    if (tr.active_run.has_value() && !tr.active_run->empty()) {
        const auto last = tr.active_run->back();
        const bool was_beam = tr.active_beam;
        flush_active_run(sec, tr);
        tr.active_run = std::vector<btk::kit::Ring>{
            btk::kit::Ring{x, y + btk::kit::kRailAboveV, z, dx, dz, last.bank, last.gauge, last.radius},
        };
        tr.active_beam = was_beam;
    }
    tr.x = x;
    tr.h = y;
    tr.z = z;
    tr.d = {dx, dz};
    if (tr.free_port.has_value() || arbitrary) {
        if (!tr.free_port.has_value()) tr.free_port.emplace();
        tr.free_port->position = {x, y, z};
        tr.free_port->heading = {dx, dz};
    }
    sec.add_grid(tr.x, tr.z);
    tr.grid_idx = sec.grids.size() - 1;
    (void)piece;
}

btk::core::Vec3d place_local_offset(btk::core::Vec3d offset, btk::core::Vec3d origin, double yaw_deg) noexcept {
    const double rad = yaw_deg * (std::numbers::pi / 180.0);
    const double cs = std::cos(rad);
    const double sn = std::sin(rad);
    return {
        origin.x + offset.x * cs + offset.z * sn,
        origin.y + offset.y,
        origin.z - offset.x * sn + offset.z * cs,
    };
}

} // namespace

btk::core::Heading2 parse_heading_str(std::string_view s) {
    if (s == "+x") return {1.0, 0.0};
    if (s == "-x") return {-1.0, 0.0};
    if (s == "+z") return {0.0, 1.0};
    if (s == "-z") return {0.0, -1.0};
    throw std::invalid_argument("unknown heading: " + std::string(s));
}

double element_lift(std::string_view kind) {
    if (kind == "P_Modul_18") return -kFanBelow;
    if (kind == "P_Extra_Life") return 2.56;
    if (kind == "P_Extra_Point") return 2.5;
    if (kind == "P_Box") return 2.5;
    if (kind == "P_Dome") return 0.0;
    if (kind == "P_Ball_Paper" || kind == "P_Ball_Stone" || kind == "P_Ball_Wood") return kBallRadius;
    if (kind.rfind("P_Trafo_", 0) == 0) return 0.1;
    return 0.0;
}

void record_point(RouteLayout& layout, double x, double y, double z) {
    layout.points.push_back({x, z});
    layout.points3d.push_back({x, y, z});
}

void open_grid_edge(
    btk::kit::Floors& grid, double x, double z, btk::core::Heading2 d, double width) {
    const auto seg = across_of(x, z, d, width);
    grid.open_edge(seg[0], seg[1], seg[2], seg[3]);
}

void dock_grid_edge(btk::kit::Floors& grid, double x, double z, btk::core::Heading2 d) {
    const auto seg = across_of(x, z, d, btk::kit::kFloorNarrow);
    grid.dock(seg[0], seg[1], seg[2], seg[3]);
}

void flush_active_run(SectorData& sec, TrackCursor& tr) {
    if (tr.active_run.has_value()) {
        if (tr.active_run->size() >= 2) {
            sec.rails.runs.push_back(btk::kit::RailRun{std::move(*tr.active_run), tr.active_beam});
        }
        tr.active_run.reset();
        tr.active_beam = false;
    }
}

void prepare_grid(
    RouteLayout&, int, SectorData& sec, TrackCursor& tr, std::string_view incoming_kind) {
    if (!tr.free_port.has_value()) return;
    const auto d = snap_cardinal(tr.d);
    const auto& sec_info = tr.free_port->section;
    if (sec_info.kind == "floor") {
        if (!sec_info.is_standard_floor()) {
            throw std::invalid_argument("cannot transition from non-standard freeform floor section back to grid");
        }
        if (incoming_kind == "area") {
            throw std::invalid_argument("area cannot directly follow a freeform floor piece");
        }
        sec.add_grid(tr.x, tr.z);
        tr.grid_idx = sec.grids.size() - 1;
        open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, d, btk::kit::kFloorNarrow);
        tr.width = btk::kit::kFloorNarrow;
    } else if (sec_info.kind == "rail") {
        if (!sec_info.is_standard_rail()) {
            throw std::invalid_argument("cannot transition from non-standard freeform rail section back to grid");
        }
        sec.add_grid(tr.x, tr.z);
        tr.grid_idx = sec.grids.size() - 1;
    }
    tr.d = d;
    tr.free_port.reset();
}

void dock_wide_enter(RouteLayout& layout, int sec_idx, SectorData& sec, TrackCursor& tr) {
    open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, tr.d, kFloorWide);
    layout.module_floors.push_back(PlacedModuleFloor{
        "RailDock", sec_idx, {tr.x, tr.h, tr.z}, btk::core::turn_of(btk::core::left_of(tr.d))});
    const auto [nx, nz] = at_local(tr.x, tr.z, tr.d, 5.0);
    tr.x = nx;
    tr.z = nz;
    tr.h -= (0.58 + btk::kit::kRailAboveV);
    tr.active_run = std::vector<btk::kit::Ring>{
        btk::kit::Ring{tr.x, tr.h + btk::kit::kRailAboveV, tr.z,
                       tr.d.x, tr.d.y, 0.0, btk::kit::kRailGauge, btk::kit::kRailTube},
    };
    tr.active_beam = false;
}

void dock_wide_exit(RouteLayout& layout, int sec_idx, SectorData& sec, TrackCursor& tr) {
    const auto end = tr.active_run->back();
    flush_active_run(sec, tr);
    const auto [nx, nz] = at_local(end.x, end.z, tr.d, 5.0);
    tr.x = nx;
    tr.z = nz;
    tr.h = end.y + 0.58;
    layout.module_floors.push_back(PlacedModuleFloor{
        "RailDock", sec_idx, {tr.x, tr.h, tr.z}, btk::core::turn_of(btk::core::right_of(tr.d))});
    sec.add_grid(tr.x, tr.z);
    tr.grid_idx = sec.grids.size() - 1;
    open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, tr.d, kFloorWide);
    tr.width = kFloorWide;
    tr.floor = FloorKind::Wide;
}

void lay_railing(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    const std::vector<std::pair<double, double>>& posts,
    const std::vector<double>& rims,
    btk::core::Heading2 in0,
    btk::core::Heading2 in1) {
    if (posts.size() < 2 || posts.size() != rims.size()) return;
    std::vector<btk::core::Vec3d> path;
    path.reserve(posts.size());
    for (std::size_t i = 0; i < posts.size(); ++i) {
        path.push_back({posts[i].first, rims[i], posts[i].second});
    }
    sec.railings.push_back(std::move(path));
    layout.module_floors.push_back(PlacedModuleFloor{
        "Clamp", sec_idx, {posts.front().first, rims.front(), posts.front().second},
        btk::core::turn_of(btk::core::right_of(in0))});
    layout.module_floors.push_back(PlacedModuleFloor{
        "Clamp", sec_idx, {posts.back().first, rims.back(), posts.back().second},
        btk::core::turn_of(btk::core::right_of(in1))});
}

void lay_corner_railing(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    std::pair<double, double> corner,
    btk::core::Heading2 u,
    btk::core::Heading2 v,
    double rim) {
    const std::pair<double, double> p0{
        corner.first + kRailingArm * u.x - kRailingInset * v.x,
        corner.second + kRailingArm * u.y - kRailingInset * v.y};
    const std::pair<double, double> p1{
        corner.first - kRailingInset * u.x - kRailingInset * v.x,
        corner.second - kRailingInset * u.y - kRailingInset * v.y};
    const std::pair<double, double> p2{
        corner.first - kRailingInset * u.x + kRailingArm * v.x,
        corner.second - kRailingInset * u.y + kRailingArm * v.y};
    lay_railing(layout, sec_idx, sec, {p0, p1, p2}, {rim, rim, rim}, v, u);
}

void lay_side_railings(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    std::pair<double, double> start,
    btk::core::Heading2 d,
    double len,
    double width,
    double rim0,
    double rim1,
    std::string_view sides,
    double inset) {
    auto emit_one = [&](double sign) {
        const double aside = sign * (width * 0.5 + kRailingInset);
        const auto p0 = at_local(start.first, start.second, d, inset, aside);
        const auto p1 = at_local(start.first, start.second, d, len - inset, aside);
        const auto inward = (sign > 0.0) ? btk::core::left_of(d) : btk::core::right_of(d);
        lay_railing(layout, sec_idx, sec, {p0, p1}, {rim0, rim1}, inward, inward);
    };
    if (sides == "right" || sides == "both") emit_one(1.0);
    if (sides == "left" || sides == "both") emit_one(-1.0);
}

void place_elements(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* elems,
    std::pair<double, double> start_p,
    btk::core::Heading2 start_d,
    const RampSpec& ramp,
    std::optional<std::size_t> area_grid_idx) {
    if (!elems || !yyjson_is_arr(elems)) return;
    std::size_t i = 0, m = 0;
    yyjson_val* ev = nullptr;
    yyjson_arr_foreach(elems, i, m, ev) {
        if (!yyjson_is_obj(ev)) continue;
        const std::string kind(btk::core::json_str(ev, "kind").value_or(""));
        if (kind.empty()) continue;
        double a = 0.0, c = 0.0;
        if (yyjson_val* atv = yyjson_obj_get(ev, "at"); atv && yyjson_is_arr(atv) && yyjson_arr_size(atv) >= 2) {
            a = yyjson_get_num(yyjson_arr_get(atv, 0));
            c = yyjson_get_num(yyjson_arr_get(atv, 1));
        }
        const double up = btk::core::json_num(ev, "up").value_or(0.0);
        const int pile = static_cast<int>(btk::core::json_int(ev, "pile").value_or(1));
        if (pile > 1 && kind != "P_Box") {
            throw std::invalid_argument("element pile > 1 is only allowed for P_Box");
        }
        const double frac = (ramp.len > 1e-9) ? std::clamp(a / ramp.len, 0.0, 1.0) : 0.0;
        const double floor_y = ramp.y0 + (ramp.y1 - ramp.y0) * frac;
        const auto [ex, ez] = at_local(start_p.first, start_p.second, start_d, a, c);
        if (kind == "P_Modul_18") {
            if (!area_grid_idx.has_value()) {
                throw std::invalid_argument("P_Modul_18 element is only allowed on an area piece");
            }
            sec.grids[*area_grid_idx].hole(ex - 2.5, ez - 2.5, ex + 2.5, ez + 2.5);
            layout.housings.push_back(HousingPlacement{sec_idx, {ex, floor_y - kFanBelow, ez}});
        }
        if (kind == "P_Trafo_Paper") layout.trafos.insert("Paper");
        else if (kind == "P_Trafo_Stone") layout.trafos.insert("Stone");
        else if (kind == "P_Trafo_Wood") layout.trafos.insert("Wood");
        const double lift = element_lift(kind);
        for (int p = 0; p < pile; ++p) {
            layout.elements.push_back(PlacedElement{
                kind, sec_idx, {ex, floor_y + lift + up + p * kBoxPile, ez}, btk::core::turn_of(start_d)});
        }
    }
}

void lay_branches(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* branches,
    const std::map<std::string, std::pair<std::pair<double, double>, btk::core::Heading2>>& sides,
    double base_h,
    yyjson_val* defs) {
    std::size_t bi = 0, bm = 0;
    yyjson_val* br = nullptr;
    const std::size_t from_step = g_build_ctx ? g_build_ctx->current_from_step : layout.parts.size();
    const std::size_t from_piece_index = g_build_ctx ? g_build_ctx->current_piece_number : 0;

    yyjson_arr_foreach(branches, bi, bm, br) {
        if (!yyjson_is_obj(br)) continue;
        const std::string side(btk::core::json_str(br, "side").value_or(""));
        auto sit = sides.find(side);
        if (sit == sides.end()) {
            throw std::invalid_argument("unknown branch side: " + side);
        }
        const double br_rise = btk::core::json_num(br, "rise").value_or(0.0);
        const auto [sp, sd] = sit->second;
        const std::string target(btk::core::json_str(br, "to").value_or(""));
        const bool push = btk::core::json_bool(br, "push").value_or(false);
        const bool visit = btk::core::json_bool(br, "visit").value_or(false);
        const bool take = btk::core::json_bool(br, "take").value_or(false);
        if (push && (visit || take || target.empty())) {
            throw std::invalid_argument("a stone ball push branch must specify 'to' and neither 'visit' nor 'take'");
        }
        if (push) {
            const auto [bx, bz] = at_local(sp.first, sp.second, sd, -5.0);
            layout.elements.push_back(PlacedElement{"P_Ball_Stone", sec_idx, {bx, base_h + kBallRadius, bz}, 0.0});
        }
        TrackCursor btr;
        btr.x = sp.first;
        btr.z = sp.second;
        btr.h = base_h + br_rise;
        btr.d = sd;
        btr.width = btk::kit::kFloorNarrow;
        btr.floor = FloorKind::Area;
        if (br_rise > 0.0 || sec.grids.empty()) {
            sec.add_grid(btr.x, btr.z);
            btr.grid_idx = sec.grids.size() - 1;
        } else {
            btr.grid_idx = sec.grids.size() - 1;
        }

        const bool waiting_target = !target.empty() && !layout.named.contains(target) && !layout.switches.contains(target);
        if (waiting_target && g_build_ctx) {
            // Note: leave_idx = layout.points.size() captured before lay_area records its own exit point
            WaitingBranch wb;
            wb.sec_idx = sec_idx;
            wb.target = target;
            wb.from_step = from_step;
            wb.from_piece_index = from_piece_index;
            wb.entry_tr = btr;
            wb.leave_idx = layout.points.size();
            wb.br_json = serialize_val(br);
            g_build_ctx->waiting[target].push_back(std::move(wb));
            continue;
        }
        if (waiting_target) {
            throw std::invalid_argument("branch target not laid: " + target);
        }

        execute_branch_item(
            layout, sec_idx, sec, br, btr, from_step, from_piece_index,
            layout.points.size(), false, defs);
    }
}

std::string detect_piece_kind(yyjson_val* piece) {
    static constexpr std::array<const char*, 31> kAllKinds = {
        "road", "area", "turn", "rail", "beam", "rail_turn", "beam_turn",
        "trafo", "node", "fall", "fan", "tower", "cradle", "log", "trough",
        "walkway", "plank", "twist", "jump", "spiral", "connector",
        "rail_path", "beam_path", "floor_path", "floor_polygon",
        "fan_shaft", "helix", "switchback", "drop_shaft", "room", "module",
    };
    const bool suppress_turn =
        yyjson_obj_get(piece, "log") != nullptr ||
        yyjson_obj_get(piece, "trough") != nullptr ||
        yyjson_obj_get(piece, "area") != nullptr;

    std::string matched;
    for (const char* k : kAllKinds) {
        if (suppress_turn && std::string_view(k) == "turn") continue;
        if (yyjson_obj_get(piece, k) != nullptr) {
            if (!matched.empty()) {
                throw std::invalid_argument(
                    "route piece cannot specify multiple kinds: '" + matched + "' and '" + k + "'");
            }
            matched = k;
        }
    }
    if (matched.empty()) {
        if (yyjson_obj_get(piece, "gap")) return "gap";
        if (yyjson_obj_get(piece, "strip")) return "strip";
        if (yyjson_obj_get(piece, "use")) return "use";
    }
    return matched;
}

void lay_piece_dispatch(
    RouteLayout& layout,
    int sec_idx,
    SectorData& sec,
    yyjson_val* piece,
    TrackCursor& tr,
    yyjson_val* defs) {
    if (!piece || !yyjson_is_obj(piece)) {
        throw std::invalid_argument("route piece must be a JSON object");
    }

    if (yyjson_obj_get(piece, "use") && defs && yyjson_is_obj(defs)) {
        const auto def_name = btk::core::json_str(piece, "use").value_or("");
        const int rep = static_cast<int>(btk::core::json_int(piece, "repeat").value_or(1));
        yyjson_val* def_entry = yyjson_obj_get(defs, std::string(def_name).c_str());
        yyjson_val* def_pieces = (def_entry && yyjson_is_obj(def_entry))
            ? yyjson_obj_get(def_entry, "pieces")
            : def_entry;
        if (def_pieces && yyjson_is_arr(def_pieces)) {
            for (int r = 0; r < rep; ++r) {
                std::size_t di = 0, dm = 0;
                yyjson_val* dp = nullptr;
                yyjson_arr_foreach(def_pieces, di, dm, dp) {
                    lay_piece_dispatch(layout, sec_idx, sec, dp, tr, defs);
                }
            }
            return;
        }
    }

    const std::string kind = detect_piece_kind(piece);
    if (kind.empty()) {
        throw std::invalid_argument("route piece has no recognized piece kind");
    }

    if (auto deck_v = btk::core::json_int(piece, "deck"); deck_v.has_value()) {
        const int new_deck = static_cast<int>(*deck_v);
        if (tr.deck.has_value() && *tr.deck != new_deck &&
            !tr.active_run.has_value() && !tr.free_port.has_value() &&
            (tr.floor == FloorKind::Road || tr.floor == FloorKind::Wide ||
             tr.floor == FloorKind::Area || tr.floor == FloorKind::Turn)) {
            open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, tr.d, tr.width);
            sec.add_grid(tr.x, tr.z);
            tr.grid_idx = sec.grids.size() - 1;
            open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, tr.d, tr.width);
        }
        tr.deck = new_deck;
    }

    if (kind == "floor_path" || kind == "rail_path" || kind == "beam_path" ||
        kind == "connector" || kind == "floor_polygon") {
        lay_freeform(layout, sec_idx, sec, kind, piece, tr, defs);
        return;
    }

    if (kind == "room") {
        lay_room(layout, sec_idx, sec, piece, tr);
        return;
    }

    if (kind == "fan_shaft" || kind == "helix" || kind == "switchback" || kind == "drop_shaft") {
        const std::pair<double, double> start_p{tr.x, tr.z};
        const auto start_d = tr.d;
        tr.element_grid_idx.reset();
        const auto ramp = lay_vertical(layout, sec_idx, sec, kind, piece, tr, defs);
        if (kind != "helix" && ramp.has_value()) {
            place_elements(layout, sec_idx, sec, yyjson_obj_get(piece, "elements"),
                           start_p, start_d, *ramp, tr.element_grid_idx);
        }
        return;
    }

    if (kind == "gap") {
        flush_active_run(sec, tr);
        const double len = btk::core::json_num(piece, "gap").value_or(0.0);
        const double drop = btk::core::json_num(piece, "drop").value_or(0.0);
        const auto [nx, nz] = at_local(tr.x, tr.z, tr.d, len);
        tr.x = nx; tr.z = nz; tr.h -= drop;
        sec.add_grid(tr.x, tr.z);
        tr.grid_idx = sec.grids.size() - 1;
        record_point(layout, tr.x, tr.h, tr.z);
        return;
    }
    if (kind == "strip") {
        flush_active_run(sec, tr);
        const double len = btk::core::json_num(piece, "strip").value_or(0.0);
        const double edge = tr.h + btk::kit::kFloorRise;
        btk::kit::add_strip(sec.extras_mesh, tr.x, tr.z, heading_i(tr.d), len, edge);
        const auto [nx, nz] = at_local(tr.x, tr.z, tr.d, len);
        tr.x = nx; tr.z = nz;
        sec.add_grid(tr.x, tr.z);
        tr.grid_idx = sec.grids.size() - 1;
        record_point(layout, tr.x, tr.h, tr.z);
        return;
    }

    prepare_grid(layout, sec_idx, sec, tr, kind);

    const bool is_rail_family = (kind == "rail" || kind == "rail_turn" ||
                                 kind == "beam" || kind == "beam_turn");
    const bool stays_on_run = is_rail_family || kind == "fall" ||
                              kind == "cradle" || kind == "fan" || kind == "tower";

    if (tr.active_beam && kind != "beam" && kind != "beam_turn" && kind != "rail" && kind != "fall") {
        throw std::invalid_argument("active beam can only transition to beam, beam_turn, rail, or fall");
    }

    if ((kind == "rail" || kind == "rail_turn") && !tr.active_run.has_value()) {
        if (tr.floor == FloorKind::Wide) {
            dock_wide_enter(layout, sec_idx, sec, tr);
        } else {
            dock_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, tr.d);
            tr.active_run = std::vector<btk::kit::Ring>{
                btk::kit::Ring{tr.x, tr.h + btk::kit::kRailAboveV, tr.z,
                               tr.d.x, tr.d.y, 0.0, btk::kit::kRailGauge, btk::kit::kRailTube},
            };
            tr.active_beam = false;
        }
    }

    if (!stays_on_run && tr.active_run.has_value()) {
        const bool wide_road = (kind == "road") &&
            (btk::core::json_str(piece, "width").value_or("") == "wide" ||
             std::abs(btk::core::json_num(piece, "width").value_or(0.0) - kFloorWide) < 1e-6);
        if (wide_road) {
            dock_wide_exit(layout, sec_idx, sec, tr);
        } else {
            flush_active_run(sec, tr);
            sec.add_grid(tr.x, tr.z);
            tr.grid_idx = sec.grids.size() - 1;
            dock_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, tr.d);
        }
    }

    const std::pair<double, double> start_p{tr.x, tr.z};
    const auto start_d = tr.d;
    const double start_h = tr.h;
    const std::size_t area_grid_before = tr.grid_idx;
    tr.element_grid_idx.reset();

    std::optional<RampSpec> ramp;
    if (kind == "road") ramp = lay_road(layout, sec_idx, sec, piece, tr);
    else if (kind == "turn") ramp = lay_turn(layout, sec_idx, sec, piece, tr);
    else if (kind == "area") {
        // Compute area metadata for named areas (for rejoin open_grid_edge + take first_point)
        std::optional<std::string> area_name;
        if (auto nm = btk::core::json_str(piece, "name"); nm && !nm->empty()) {
            area_name = std::string(*nm);
        }
        const std::size_t first_pt = g_build_ctx ? g_build_ctx->pending_first_point : layout.points.size();
        ramp = lay_area(layout, sec_idx, sec, piece, tr, defs);
        if (area_name.has_value() && g_build_ctx) {
            yyjson_val* av = yyjson_obj_get(piece, "area");
            double along = kFloorWide, across = kFloorWide;
            if (av && yyjson_is_arr(av) && yyjson_arr_size(av) >= 2) {
                along = yyjson_get_num(yyjson_arr_get(av, 0));
                across = yyjson_get_num(yyjson_arr_get(av, 1));
            }
            const auto d0 = snap_cardinal(start_d);
            const auto mid = at_local(start_p.first, start_p.second, d0, along * 0.5);
            std::map<std::string, std::pair<std::pair<double, double>, btk::core::Heading2>> all_sides;
            all_sides["straight"] = {at_local(start_p.first, start_p.second, d0, along), d0};
            all_sides["left"] = {at_local(mid.first, mid.second, btk::core::left_of(d0), across * 0.5), btk::core::left_of(d0)};
            all_sides["right"] = {at_local(mid.first, mid.second, btk::core::right_of(d0), across * 0.5), btk::core::right_of(d0)};

            std::string exit_side(btk::core::json_str(piece, "exit").value_or(""));
            if (exit_side.empty()) exit_side = std::string(btk::core::json_str(piece, "turn").value_or("straight"));
            std::set<std::string> used_sides{exit_side};
            if (yyjson_val* brs = yyjson_obj_get(piece, "branches"); brs && yyjson_is_arr(brs)) {
                std::size_t bi = 0, bm = 0;
                yyjson_val* bv = nullptr;
                yyjson_arr_foreach(brs, bi, bm, bv) {
                    if (auto bs = btk::core::json_str(bv, "side")) used_sides.emplace(*bs);
                }
            }
            NamedAreaExtra ex;
            ex.is_switch = false;
            ex.grid_idx = area_grid_before;
            ex.h = start_h;
            ex.first_point = first_pt;
            for (const char* sn : {"straight", "left", "right"}) {
                if (!used_sides.contains(sn)) ex.free_sides.push_back(all_sides[sn]);
            }
            g_build_ctx->named_extra[*area_name] = std::move(ex);
        }
    }
    else if (kind == "trafo") ramp = lay_trafo(layout, sec_idx, sec, piece, tr);
    else if (kind == "node") ramp = lay_node(layout, sec_idx, sec, piece, tr, defs);
    else if (kind == "fall") ramp = lay_fall(layout, sec_idx, sec, piece, tr);
    else if (kind == "rail") ramp = lay_rail(layout, sec_idx, sec, piece, tr);
    else if (kind == "rail_turn") ramp = lay_rail_turn(layout, sec_idx, sec, piece, tr);
    else if (kind == "beam") ramp = lay_beam(layout, sec_idx, sec, piece, tr);
    else if (kind == "beam_turn") ramp = lay_beam_turn(layout, sec_idx, sec, piece, tr);
    else if (kind == "module") ramp = lay_module(layout, sec_idx, sec, piece, tr);
    else if (kind == "fan") ramp = lay_fan(layout, sec_idx, sec, piece, tr);
    else if (kind == "tower") ramp = lay_tower(layout, sec_idx, sec, piece, tr);
    else if (kind == "cradle") ramp = lay_cradle(layout, sec_idx, sec, piece, tr);
    else if (kind == "log") ramp = lay_log(layout, sec_idx, sec, piece, tr);
    else if (kind == "trough") ramp = lay_trough(layout, sec_idx, sec, piece, tr);
    else if (kind == "walkway") ramp = lay_walkway(layout, sec_idx, sec, piece, tr);
    else if (kind == "plank") ramp = lay_plank(layout, sec_idx, sec, piece, tr);
    else if (kind == "twist") ramp = lay_twist(layout, sec_idx, sec, piece, tr);
    else if (kind == "jump") ramp = lay_jump(layout, sec_idx, sec, piece, tr);
    else if (kind == "spiral") ramp = lay_spiral(layout, sec_idx, sec, piece, tr);

    if (ramp.has_value()) {
        place_elements(layout, sec_idx, sec, yyjson_obj_get(piece, "elements"),
                       start_p, start_d, *ramp, tr.element_grid_idx);
    }
}

} // namespace detail

namespace {

std::string fmt_sec(const char* prefix, int n) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%s_%02d", prefix, n);
    return std::string(buf);
}

std::string fmt_a_sec(int sec, const char* kind, int chunk) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "A%02d_%s_%02d", sec, kind, chunk);
    return std::string(buf);
}

void parse_placements_object(RouteLayout& layout, yyjson_val* pl) {
    std::size_t i = 0, m = 0;
    yyjson_val *kv = nullptr, *vv = nullptr;
    yyjson_obj_foreach(pl, i, m, kv, vv) {
        if (!yyjson_is_str(kv) || !yyjson_is_obj(vv)) {
            throw std::invalid_argument("placements must map entity IDs to entry poses");
        }
        const std::string key(yyjson_get_str(kv), yyjson_get_len(kv));
        yyjson_val* pos_v = yyjson_obj_get(vv, "position");
        yyjson_val* hd_v = yyjson_obj_get(vv, "heading");
        if (!pos_v || !yyjson_is_arr(pos_v) || yyjson_arr_size(pos_v) != 3 ||
            !hd_v || !yyjson_is_arr(hd_v) || yyjson_arr_size(hd_v) != 2) {
            throw std::invalid_argument("a placement needs position[3] and heading[2]");
        }
        const btk::core::Vec3d pos{
            yyjson_get_num(yyjson_arr_get(pos_v, 0)),
            yyjson_get_num(yyjson_arr_get(pos_v, 1)),
            yyjson_get_num(yyjson_arr_get(pos_v, 2)),
        };
        const double hx = yyjson_get_num(yyjson_arr_get(hd_v, 0));
        const double hz = yyjson_get_num(yyjson_arr_get(hd_v, 1));
        if (!std::isfinite(pos.x) || !std::isfinite(pos.y) || !std::isfinite(pos.z) ||
            !std::isfinite(hx) || !std::isfinite(hz) || std::abs(std::hypot(hx, hz) - 1.0) > 1e-6) {
            throw std::invalid_argument("placement heading must be a finite unit direction");
        }
        layout.placements[key] = PlacementPose{pos, {hx, hz}};
    }
}

void prepare_mechanisms_object(
    RouteLayout& layout,
    yyjson_val* mechs,
    const std::map<std::string, std::vector<std::string>>& mod_floor_parts) {
    using namespace detail;
    std::size_t ki = 0, km = 0;
    yyjson_val *kv = nullptr, *vv = nullptr;
    yyjson_obj_foreach(mechs, ki, km, kv, vv) {
        const std::string_view k(yyjson_get_str(kv), yyjson_get_len(kv));
        if (k != "interactions" && k != "instances" && k != "detached") {
            throw std::invalid_argument("mechanisms accepts interactions, instances and detached only");
        }
    }

    // 1. Detached standalone stock mechanisms
    if (yyjson_val* det = yyjson_obj_get(mechs, "detached")) {
        if (!yyjson_is_arr(det)) throw std::invalid_argument("mechanisms.detached must be a list");
        const auto& cat = btk::game::catalog();
        std::set<std::string> known_kinds(cat.element_kinds.begin(), cat.element_kinds.end());
        std::unordered_map<std::string, std::size_t> host_steps;
        for (const auto& p : layout.parts) host_steps[part_id(p)] = p.step;
        std::set<std::string> seen_ids;

        std::size_t di = 0, dm = 0;
        yyjson_val* item = nullptr;
        yyjson_arr_foreach(det, di, dm, item) {
            if (!yyjson_is_obj(item)) throw std::invalid_argument("mechanisms.detached item must be an object");
            const std::string kind(btk::core::json_str(item, "kind").value_or(""));
            if (!known_kinds.contains(kind)) {
                throw std::invalid_argument("mechanisms.detached.kind must be a known stock element, got '" + kind + "'");
            }
            const int sector = static_cast<int>(btk::core::json_int(item, "sector").value_or(1));
            if (sector < 1 || sector > static_cast<int>(layout.sectors.size())) {
                throw std::invalid_argument("mechanisms.detached.sector out of range");
            }
            yyjson_val* pv = yyjson_obj_get(item, "position");
            if (!pv || !yyjson_is_arr(pv) || yyjson_arr_size(pv) != 3) {
                throw std::invalid_argument("mechanisms.detached requires 3-element position");
            }
            const btk::core::Vec3d pos{
                yyjson_get_num(yyjson_arr_get(pv, 0)),
                yyjson_get_num(yyjson_arr_get(pv, 1)),
                yyjson_get_num(yyjson_arr_get(pv, 2)),
            };
            double yaw = std::fmod(btk::core::json_num(item, "yaw").value_or(0.0), 360.0);
            if (yaw < 0.0) yaw += 360.0;
            const bool include_housing = btk::core::json_bool(item, "include_housing").value_or(false);
            const std::string raw_host(btk::core::json_str(item, "host").value_or(""));
            std::optional<std::size_t> host_step;
            if (!raw_host.empty()) {
                auto hit = host_steps.find(raw_host);
                if (hit == host_steps.end()) {
                    throw std::invalid_argument("mechanisms.detached host does not match any route piece ID: " + raw_host);
                }
                host_step = hit->second;
            }
            std::string owner_id(btk::core::json_str(item, "id").value_or(""));
            if (owner_id.empty()) owner_id = "detached/" + kind + "/" + std::to_string(di);
            if (!seen_ids.insert(owner_id).second) {
                throw std::invalid_argument("duplicate detached mechanism id: " + owner_id);
            }

            PartRecord part;
            part.step = layout.parts.size();
            part.sector = sector;
            part.what = "detached_mechanism";
            part.index = di;
            part.after = host_step;
            part.entity_id = owner_id;
            part.pointer = "/mechanisms/detached/" + std::to_string(di);
            part.end_pos = pos;
            part.end_heading = btk::core::Heading2{1.0, 0.0};

            PlacedElement pe{kind, sector, pos, yaw};
            if (kind.rfind("P_Modul_", 0) == 0) {
                const std::size_t mod_idx = layout.modules.size();
                layout.modules.push_back(pe);
                part.modules.push_back(pe);
                layout.mechanism_ids[owner_id + "/mechanism/" + kind + "/0"] = mod_idx;
                if (include_housing && mod_floor_parts.contains(kind)) {
                    PlacedModuleFloor mf{kind, sector, pos, yaw};
                    layout.module_floors.push_back(mf);
                    part.module_floors.push_back(mf);
                }
                if (include_housing && kind == "P_Modul_18") {
                    layout.housings.push_back(HousingPlacement{sector, pos});
                }
            } else {
                layout.elements.push_back(pe);
                part.elements.push_back(pe);
            }
            layout.parts.push_back(std::move(part));
            layout.detached_mechanisms.push_back(DetachedMechanism{
                owner_id, kind, sector, pos, yaw, include_housing, raw_host});
        }
    }

    // 2. Per-instance overrides (`offset`, `yaw`, `sector`, `physics`)
    if (yyjson_val* inst = yyjson_obj_get(mechs, "instances")) {
        if (!yyjson_is_obj(inst)) throw std::invalid_argument("mechanisms.instances must be an object");
        std::size_t ii = 0, im = 0;
        yyjson_val *ik = nullptr, *iv = nullptr;
        yyjson_obj_foreach(inst, ii, im, ik, iv) {
            const std::string key(yyjson_get_str(ik), yyjson_get_len(ik));
            auto mit = layout.mechanism_ids.find(key);
            if (mit == layout.mechanism_ids.end()) {
                throw std::invalid_argument("Unknown mechanism instance: " + key);
            }
            if (!yyjson_is_obj(iv)) {
                throw std::invalid_argument(key + ": mechanism override must be an object");
            }
            auto& mod = layout.modules[mit->second];
            if (yyjson_val* ov = yyjson_obj_get(iv, "offset"); ov && yyjson_is_arr(ov) && yyjson_arr_size(ov) == 3) {
                btk::core::Vec3d off{
                    yyjson_get_num(yyjson_arr_get(ov, 0)),
                    yyjson_get_num(yyjson_arr_get(ov, 1)),
                    yyjson_get_num(yyjson_arr_get(ov, 2)),
                };
                mod.position = place_local_offset(off, mod.position, mod.turn);
            }
            if (auto yv = btk::core::json_num(iv, "yaw")) {
                double ny = std::fmod(mod.turn + *yv, 360.0);
                if (ny < 0.0) ny += 360.0;
                mod.turn = ny;
            }
            if (auto sv = btk::core::json_int(iv, "sector")) {
                const int s = static_cast<int>(*sv);
                if (s < 1 || s > static_cast<int>(layout.sectors.size())) {
                    throw std::invalid_argument(key + ": activation sector out of range");
                }
                mod.sector = s;
            }
            if (yyjson_val* ph = yyjson_obj_get(iv, "physics"); ph && yyjson_is_obj(ph)) {
                auto& meta = layout.module_meta[mit->second];
                meta.entity_id = key;
                meta.runtime_variant = mod.kind + "_" + btk::core::sha256_text(key).substr(0, 8);
            }
        }
    }
}

void write_checked(const std::filesystem::path& p, const std::string& body) {
    std::ofstream f(p, std::ios::binary | std::ios::trunc);
    if (!f || !(f << body)) {
        throw std::runtime_error("failed to write output file: " + p.string());
    }
}

struct SupportPartSpec {
    std::string name;
    bool support = false;
    bool visible = true;
    std::vector<std::string> groups;
    std::vector<Box6> fallback_boxes;
};

std::map<std::string, std::vector<SupportPartSpec>> load_module_floor_specs() {
    std::map<std::string, std::vector<SupportPartSpec>> out;
    auto txt = btk::core::load_asset_text("data/resource_catalog.json");
    if (!txt) return out;
    auto doc = btk::core::JsonDoc::parse(*txt);
    yyjson_val* res = yyjson_obj_get(doc.root(), "resources");
    if (!res || !yyjson_is_obj(res)) return out;
    std::size_t ri = 0, rn = 0;
    yyjson_val *key = nullptr, *resource = nullptr;
    yyjson_obj_foreach(res, ri, rn, key, resource) {
        yyjson_val* pl = yyjson_obj_get(resource, "placement");
        auto kind = btk::core::json_str(pl, "module_floor");
        if (!kind) kind = btk::core::json_str(pl, "module");
        if (!kind) continue;
        yyjson_val* parts = yyjson_obj_get(resource, "parts");
        if (!parts || !yyjson_is_arr(parts)) continue;
        std::vector<SupportPartSpec> specs;
        std::size_t pi = 0, pn = 0;
        yyjson_val* part = nullptr;
        yyjson_arr_foreach(parts, pi, pn, part) {
            if (btk::core::json_str(part, "role") == "placement_marker") continue;
            SupportPartSpec sp;
            sp.name = std::string(btk::core::json_str(part, "name").value_or(""));
            if (sp.name.empty()) continue;
            sp.support = btk::core::json_bool(part, "support").value_or(false);
            sp.visible = btk::core::json_bool(part, "visible").value_or(true);
            if (yyjson_val* ga = yyjson_obj_get(part, "groups"); ga && yyjson_is_arr(ga)) {
                std::size_t gi = 0, gn = 0;
                yyjson_val* gv = nullptr;
                yyjson_arr_foreach(ga, gi, gn, gv) {
                    if (yyjson_is_str(gv)) sp.groups.emplace_back(yyjson_get_str(gv), yyjson_get_len(gv));
                }
            }
            if (yyjson_val* fb = yyjson_obj_get(part, "fallback_boxes"); fb && yyjson_is_arr(fb)) {
                std::size_t bi = 0, bn = 0;
                yyjson_val* bv = nullptr;
                yyjson_arr_foreach(fb, bi, bn, bv) {
                    if (yyjson_is_arr(bv) && yyjson_arr_size(bv) == 6) {
                        sp.fallback_boxes.push_back(Box6{
                            yyjson_get_num(yyjson_arr_get(bv, 0)),
                            yyjson_get_num(yyjson_arr_get(bv, 1)),
                            yyjson_get_num(yyjson_arr_get(bv, 2)),
                            yyjson_get_num(yyjson_arr_get(bv, 3)),
                            yyjson_get_num(yyjson_arr_get(bv, 4)),
                            yyjson_get_num(yyjson_arr_get(bv, 5)),
                        });
                    }
                }
            }
            specs.push_back(std::move(sp));
        }
        if (!specs.empty()) out[std::string(*kind)] = std::move(specs);
    }
    return out;
}

std::vector<std::string> scan_obj_materials(const std::filesystem::path& obj_path) {
    std::vector<std::string> out;
    std::ifstream in(obj_path, std::ios::binary);
    if (!in) return out;
    std::set<std::string> seen;
    std::string line;
    while (std::getline(in, line)) {
        if (line.rfind("usemtl ", 0) == 0) {
            std::string m = line.substr(7);
            while (!m.empty() && (m.back() == '\r' || m.back() == '\n' || m.back() == ' ')) m.pop_back();
            if (!m.empty() && seen.insert(m).second) out.push_back(std::move(m));
        }
    }
    return out;
}

void prune_unused_floor_materials_doc(
    yyjson_mut_val* root,
    const std::filesystem::path& out_dir,
    const std::set<std::string>& floor_materials) {
    std::set<std::string> used;
    std::set<std::string> scanned;
    yyjson_mut_val* scenes = yyjson_mut_obj_get(root, "scenes");
    if (!scenes || !yyjson_mut_is_arr(scenes)) return;
    std::size_t si = 0, sm = 0;
    yyjson_mut_val* scene = nullptr;
    yyjson_mut_arr_foreach(scenes, si, sm, scene) {
        yyjson_mut_val* objects = yyjson_mut_obj_get(scene, "objects");
        if (!objects || !yyjson_mut_is_arr(objects)) continue;
        std::size_t oi = 0, om = 0;
        yyjson_mut_val* obj = nullptr;
        yyjson_mut_arr_foreach(objects, oi, om, obj) {
            if (yyjson_mut_val* mr = yyjson_mut_obj_get(obj, "material"); mr && yyjson_mut_is_str(mr)) {
                used.emplace(yyjson_mut_get_str(mr), yyjson_mut_get_len(mr));
            }
            if (yyjson_mut_val* ms = yyjson_mut_obj_get(obj, "materials")) {
                if (yyjson_mut_is_obj(ms)) {
                    std::size_t mi = 0, mm = 0;
                    yyjson_mut_val *mk = nullptr, *mv = nullptr;
                    yyjson_mut_obj_foreach(ms, mi, mm, mk, mv) {
                        if (yyjson_mut_is_str(mk)) used.emplace(yyjson_mut_get_str(mk), yyjson_mut_get_len(mk));
                        if (yyjson_mut_is_str(mv)) used.emplace(yyjson_mut_get_str(mv), yyjson_mut_get_len(mv));
                    }
                } else if (yyjson_mut_is_arr(ms)) {
                    std::size_t mi = 0, mm = 0;
                    yyjson_mut_val* mv = nullptr;
                    yyjson_mut_arr_foreach(ms, mi, mm, mv) {
                        if (yyjson_mut_is_str(mv)) used.emplace(yyjson_mut_get_str(mv), yyjson_mut_get_len(mv));
                    }
                }
            }
            yyjson_mut_val* mesh = yyjson_mut_obj_get(obj, "mesh");
            if (!mesh || !yyjson_mut_is_obj(mesh)) continue;
            if (yyjson_mut_val* mmat = yyjson_mut_obj_get(mesh, "material"); mmat && yyjson_mut_is_str(mmat)) {
                used.emplace(yyjson_mut_get_str(mmat), yyjson_mut_get_len(mmat));
            }
            yyjson_mut_val* mobj = yyjson_mut_obj_get(mesh, "obj");
            if (!mobj || !yyjson_mut_is_str(mobj)) continue;
            const std::string rel(yyjson_mut_get_str(mobj), yyjson_mut_get_len(mobj));
            if (rel.empty() || !scanned.insert(rel).second) continue;
            std::filesystem::path p(rel);
            if (!p.is_absolute()) p = out_dir / p;
            std::ifstream in(p, std::ios::binary);
            if (!in) return;
            std::string cur_mat;
            std::string line;
            while (std::getline(in, line)) {
                if (line.rfind("usemtl ", 0) == 0) {
                    cur_mat = line.substr(7);
                    while (!cur_mat.empty() &&
                           (cur_mat.back() == '\r' || cur_mat.back() == '\n' || cur_mat.back() == ' ')) {
                        cur_mat.pop_back();
                    }
                } else if (line.rfind("f ", 0) == 0 && !cur_mat.empty()) {
                    used.insert(cur_mat);
                }
            }
        }
    }

    yyjson_mut_val* mats = yyjson_mut_obj_get(root, "materials");
    if (!mats || !yyjson_mut_is_arr(mats)) return;
    std::vector<yyjson_mut_val*> kept;
    std::size_t mi = 0, mm = 0;
    yyjson_mut_val* mv = nullptr;
    yyjson_mut_arr_foreach(mats, mi, mm, mv) {
        yyjson_mut_val* nm = yyjson_mut_obj_get(mv, "name");
        const std::string mname = (nm && yyjson_mut_is_str(nm))
            ? std::string(yyjson_mut_get_str(nm), yyjson_mut_get_len(nm))
            : std::string{};
        if (!floor_materials.contains(mname) || used.contains(mname)) {
            kept.push_back(mv);
        }
    }
    yyjson_mut_arr_clear(mats);
    for (auto* k : kept) yyjson_mut_arr_append(mats, k);
}

void augment_part_geometry_from_meshes(
    const RouteLayout& layout,
    const std::filesystem::path& out_dir,
    const std::map<std::string, std::vector<SupportPartSpec>>& mf_specs,
    detail::PartGeomBundle& geom) {
    std::map<std::string, std::vector<btk::core::Triangle>> tri_cache;
    auto load_tris = [&](const std::string& obj_file) -> const std::vector<btk::core::Triangle>& {
        auto it = tri_cache.find(obj_file);
        if (it == tri_cache.end()) {
            const auto p = out_dir / obj_file;
            std::vector<btk::core::Triangle> loaded;
            if (std::filesystem::is_regular_file(p)) loaded = btk::core::read_obj(p);
            it = tri_cache.emplace(obj_file, std::move(loaded)).first;
        }
        return it->second;
    };
    auto placed_tris_and_box = [&](const std::string& kind_or_file,
                                   btk::core::Vec3d pos,
                                   double turn_deg,
                                   std::vector<btk::core::Triangle>* out_tris) -> std::optional<Box6> {
        std::string obj_file = kind_or_file;
        if (obj_file.size() < 4 || obj_file.substr(obj_file.size() - 4) != ".obj") {
            obj_file += ".obj";
        }
        if (!std::filesystem::is_regular_file(out_dir / obj_file)) {
            if (kind_or_file == "Floor_Start" && std::filesystem::is_regular_file(out_dir / "start_pad.obj")) {
                obj_file = "start_pad.obj";
            } else if (kind_or_file == "Floor_Checkpoint" && std::filesystem::is_regular_file(out_dir / "checkpoint_pad.obj")) {
                obj_file = "checkpoint_pad.obj";
            } else if (kind_or_file == "Floor_Modul_18" && std::filesystem::is_regular_file(out_dir / "fan_pad.obj")) {
                obj_file = "fan_pad.obj";
            } else if (std::filesystem::is_regular_file(out_dir / "marker.obj")) {
                obj_file = "marker.obj";
            } else {
                return std::nullopt;
            }
        }
        const auto& tris = load_tris(obj_file);
        if (tris.empty()) return std::nullopt;
        const double rad = turn_deg * (std::numbers::pi / 180.0);
        const double cs = std::cos(rad), sn = std::sin(rad);
        const bool rot = std::abs(std::fmod(turn_deg, 360.0)) > 1e-6;
        Box6 bb{1e30, -1e30, 1e30, -1e30, 1e30, -1e30};
        for (const auto& t : tris) {
            btk::core::Triangle wt = t;
            for (int k = 0; k < 3; ++k) {
                const auto& p = t.points[k];
                const double rx = rot ? (p.x * cs + p.z * sn) : p.x;
                const double rz = rot ? (-p.x * sn + p.z * cs) : p.z;
                wt.points[k] = {rx + pos.x, p.y + pos.y, rz + pos.z};
                bb[0] = std::min(bb[0], wt.points[k].x); bb[1] = std::max(bb[1], wt.points[k].x);
                bb[2] = std::min(bb[2], wt.points[k].y); bb[3] = std::max(bb[3], wt.points[k].y);
                bb[4] = std::min(bb[4], wt.points[k].z); bb[5] = std::max(bb[5], wt.points[k].z);
            }
            if (out_tris) out_tris->push_back(std::move(wt));
        }
        return bb;
    };

    for (std::size_t pi = 0; pi < layout.parts.size() && pi < geom.part_solids.size(); ++pi) {
        const auto& pr = layout.parts[pi];
        double floor_top = -1e30;
        bool has_floor_top = false;
        for (const auto& b : geom.part_solids[pi]) {
            floor_top = has_floor_top ? std::max(floor_top, b[3]) : b[3];
            has_floor_top = true;
        }
        for (const auto& mf : pr.module_floors) {
            auto sit = mf_specs.find(mf.kind);
            if (sit == mf_specs.end()) continue;
            for (const auto& sp : sit->second) {
                if (sp.support) continue;
                std::vector<btk::core::Triangle> mtris;
                auto bb = placed_tris_and_box(sp.name, mf.position, mf.turn, &mtris);
                if (!bb.has_value()) continue;
                bool is_phys = false;
                for (const auto& g : sp.groups) {
                    if (g.rfind("Phys_", 0) == 0) { is_phys = true; break; }
                }
                if (is_phys) {
                    geom.part_solids[pi].push_back(*bb);
                    geom.part_rooms[pi].push_back({(*bb)[0], (*bb)[1], (*bb)[2], (*bb)[3] + 4.5, (*bb)[4], (*bb)[5]});
                } else if (!has_floor_top || (*bb)[3] > floor_top + 0.05) {
                    geom.part_solids[pi].push_back(*bb);
                }
                geom.part_surface_tris[pi].insert(
                    geom.part_surface_tris[pi].end(), mtris.begin(), mtris.end());
            }
        }
        auto add_placed = [&](const PlacedElement& pe) {
            if (pe.kind == "P_Extra_Point" || pe.kind == "P_Extra_Life" ||
                pe.kind.rfind("P_Trafo_", 0) == 0 || pe.kind == "P_Modul_26") {
                return;
            }
            if (auto bb = placed_tris_and_box(pe.kind, pe.position, pe.turn, nullptr)) {
                geom.part_solids[pi].push_back(*bb);
                geom.part_rooms[pi].push_back(*bb);
            }
        };
        for (const auto& el : pr.elements) add_placed(el);
        for (const auto& mod : pr.modules) add_placed(mod);
        for (std::size_t mi = 0; mi < pr.marks.size() && mi < pr.mark_kinds.size(); ++mi) {
            std::vector<btk::core::Triangle> mtris;
            if (auto bb = placed_tris_and_box(
                    pr.mark_kinds[mi], pr.marks[mi].position,
                    btk::core::turn_of(pr.marks[mi].heading), &mtris)) {
                geom.part_solids[pi].push_back(*bb);
                geom.part_rooms[pi].push_back({(*bb)[0], (*bb)[1], (*bb)[2], (*bb)[3] + 4.5, (*bb)[4], (*bb)[5]});
                geom.part_surface_tris[pi].insert(
                    geom.part_surface_tris[pi].end(), mtris.begin(), mtris.end());
            }
        }
    }
}

RouteLayout layout_route_impl(yyjson_val* route_obj, detail::PartGeomBundle* geom_out) {
    using namespace detail;
    if (!route_obj || !yyjson_is_obj(route_obj)) {
        throw std::invalid_argument("route must be a JSON object");
    }
    RouteLayout layout;
    layout.name = std::string(btk::core::json_str(route_obj, "name").value_or("Level"));

    // Parse object placements early so pieces can relocate at entry
    yyjson_val* placements_val = yyjson_obj_get(route_obj, "placements");
    const bool has_placements_obj = (placements_val && yyjson_is_obj(placements_val));
    if (placements_val && !yyjson_is_obj(placements_val) && !yyjson_is_arr(placements_val)) {
        throw std::invalid_argument("placements must map entity IDs to entry poses");
    }
    if (has_placements_obj) {
        parse_placements_object(layout, placements_val);
    }

    if (yyjson_val* st = yyjson_obj_get(route_obj, "start"); st && yyjson_is_obj(st)) {
        layout.start = {
            btk::core::json_num(st, "x").value_or(0.0),
            btk::core::json_num(st, "z").value_or(0.0),
        };
        if (auto h = btk::core::json_str(st, "heading"); h.has_value()) {
            layout.heading = parse_heading_str(*h);
        }
        if (auto y = btk::core::json_num(st, "y"); y.has_value()) {
            layout.marker_y = *y - kRoadAboveMarker;
        }
    }
    record_point(layout, layout.start.first, layout.marker_y, layout.start.second);

    yyjson_val* sectors_val = yyjson_obj_get(route_obj, "sectors");
    if (!sectors_val || !yyjson_is_arr(sectors_val) || yyjson_arr_size(sectors_val) == 0) {
        throw std::invalid_argument("route must contain at least one sector");
    }
    yyjson_val* defs = yyjson_obj_get(route_obj, "definitions");

    LayoutBuildCtx ctx;
    ctx.layout = &layout;
    ctx.defs = defs;
    ctx.geom = geom_out;
    BuildCtxGuard ctx_guard(&ctx);

    btk::core::Heading2 d = layout.heading;
    std::pair<double, double> marker = layout.start;
    double edge = layout.marker_y + kRoadAboveMarker;
    const std::size_t n_sectors = yyjson_arr_size(sectors_val);

    for (std::size_t s = 0; s < n_sectors; ++s) {
        const int sec_idx = static_cast<int>(s + 1);
        yyjson_val* pieces = yyjson_arr_get(sectors_val, s);
        if (!pieces || !yyjson_is_arr(pieces)) {
            throw std::invalid_argument("sector " + std::to_string(sec_idx) + " must be a list of pieces");
        }
        const double opening = (sec_idx == 1) ? kStartOpening : kCheckpointOpening;
        const double gap = (sec_idx == 1) ? kStartGap : kCheckpointGap;
        const auto [px, pz] = at_local(marker.first, marker.second, d, opening + kFunnelLength);

        layout.sectors.emplace_back();
        auto& sec = layout.sectors.back();
        layout.sector_starts.push_back(SectorStartInfo{layout.last_ball, layout.points.size() - 1});

        auto& grid = sec.add_grid(px, pz);
        const auto [fx, fz] = at_local(marker.first, marker.second, d, opening);
        btk::kit::add_funnel(sec.extras_mesh, fx, fz, heading_i(d), edge, gap, false);
        open_grid_edge(grid, px, pz, d, btk::kit::kFloorNarrow);
        record_point(layout, px, edge - btk::kit::kFloorRise, pz);

        TrackCursor tr;
        tr.x = px;
        tr.z = pz;
        tr.h = edge - btk::kit::kFloorRise;
        tr.d = d;
        tr.width = btk::kit::kFloorNarrow;
        tr.grid_idx = 0;

        const std::size_t start_step = claim_part(layout, geom_out, sec_idx, "start", sec, tr);
        if (sec_idx == 1) {
            layout.parts[start_step].marks.push_back({{marker.first, layout.marker_y, marker.second}, d});
            layout.parts[start_step].mark_kinds.push_back("Floor_Start");
        }

        std::size_t pi = 0, pm = 0;
        yyjson_val* piece = nullptr;
        yyjson_arr_foreach(pieces, pi, pm, piece) {
            std::string pose_name = "route/sectors/" + std::to_string(sec_idx - 1) + "/" + std::to_string(pi);
            if (auto id = btk::core::json_str(piece, "id")) pose_name = "route/id/" + std::string(*id);
            const std::string pkind = detect_piece_kind(piece);

            if (has_placements_obj) {
                apply_entry_placement(layout, sec, piece, pkind, pose_name, tr);
            }

            NamedLocation pose;
            pose.name = pose_name;
            pose.position = {tr.x, tr.h, tr.z};
            pose.heading = tr.d;
            pose.sector = sec_idx;
            pose.width = tr.width;
            layout.entry_poses.emplace(pose.name, pose);

            const auto pts_before = layout.points3d.size();
            const btk::core::Vec3d entry_pt{tr.x, tr.h, tr.z};

            ctx.pending_first_point = layout.points.size();
            ctx.current_piece_number = pi + 1;
            ctx.current_from_step = layout.parts.size();

            lay_piece_dispatch(layout, sec_idx, sec, piece, tr, defs);

            const btk::core::Vec3d exit_pt{tr.x, tr.h, tr.z};
            bool is_vert_piece = false;
            for (const char* vk : {"fan_shaft", "helix", "switchback", "drop_shaft"}) {
                if (yyjson_obj_get(piece, vk)) { is_vert_piece = true; break; }
            }
            if (is_vert_piece) {
                layout.has_vertical_pieces = true;
                double x0 = std::min(entry_pt.x, exit_pt.x), x1 = std::max(entry_pt.x, exit_pt.x);
                double y0 = std::min(entry_pt.y, exit_pt.y), y1 = std::max(entry_pt.y, exit_pt.y);
                double z0 = std::min(entry_pt.z, exit_pt.z), z1 = std::max(entry_pt.z, exit_pt.z);
                for (std::size_t k = pts_before; k < layout.points3d.size(); ++k) {
                    const auto& pt = layout.points3d[k];
                    x0 = std::min(x0, pt.x); x1 = std::max(x1, pt.x);
                    y0 = std::min(y0, pt.y); y1 = std::max(y1, pt.y);
                    z0 = std::min(z0, pt.z); z1 = std::max(z1, pt.z);
                }
                const double pad = 0.75 * std::sqrt(2.0 * std::max(1.0, y1 - y0) / 0.018) + 16.0;
                layout.vertical_corridors.push_back(Box6{x0 - pad, x1 + pad, y0 - 8.0, y1 + 12.0, z0 - pad, z1 + pad});
            }

            pose.position = {tr.x, tr.h, tr.z};
            pose.heading = tr.d;
            layout.exit_poses.emplace(pose.name, pose);

            const std::size_t pstep = claim_part(
                layout, geom_out, sec_idx, pkind, sec, tr,
                layout.parts.empty() ? std::nullopt : std::optional<std::size_t>(layout.parts.size() - 1));
            layout.parts[pstep].index = pi + 1;
            layout.parts[pstep].entity_id = pose_name;
            layout.parts[pstep].pointer = "/sectors/" + std::to_string(sec_idx - 1) + "/" + std::to_string(pi);

            index_part_mechanisms(layout, pstep);

            for (const auto& [nm, _] : layout.named) {
                if (!ctx.node_sectors.contains(nm)) {
                    register_waiting_target_from_layout(&ctx, nm, sec_idx, pstep);
                }
            }
            for (const auto& [sw, _] : layout.switches) {
                if (!ctx.node_sectors.contains(sw)) {
                    register_waiting_target_from_layout(&ctx, sw, sec_idx, pstep);
                }
            }
            flush_waiting_branches(&ctx, sec, defs);
        }

        if (!ctx.waiting.empty()) {
            std::string missing;
            for (const auto& [k, _] : ctx.waiting) {
                if (!missing.empty()) missing += ", ";
                missing += k;
            }
            throw std::invalid_argument(
                "sector " + std::to_string(sec_idx) + " has branches to missing areas: " + missing);
        }

        flush_active_run(sec, tr);
        const auto d_end = snap_cardinal(tr.d);
        d = d_end;
        edge = tr.h + btk::kit::kFloorRise;
        if (!tr.free_port.has_value()) {
            open_grid_edge(sec.grids[tr.grid_idx], tr.x, tr.z, d, btk::kit::kFloorNarrow);
        }

        const bool is_last = (s + 1 == n_sectors);
        const auto [efx, efz] = at_local(tr.x, tr.z, d, kFunnelLength);
        btk::kit::add_funnel(
            sec.extras_mesh, efx, efz, heading_i(btk::core::back_of(d)), edge,
            is_last ? std::nullopt : std::optional<double>(kCheckpointGap),
            is_last);

        const std::size_t end_step = claim_part(
            layout, geom_out, sec_idx, "end", sec, tr,
            layout.parts.empty() ? std::nullopt : std::optional<std::size_t>(layout.parts.size() - 1));
        if (is_last) {
            const auto [bx, bz] = at_local(tr.x, tr.z, d, kFunnelLength + kBalloonReach);
            layout.balloon = MarkerPlacement{{bx, edge - kBalloonBelowRoad, bz}, d};
            record_point(layout, bx, edge - kBalloonBelowRoad, bz);
            layout.parts[end_step].marks.push_back(*layout.balloon);
            layout.parts[end_step].mark_kinds.push_back("PE_Balloon");
        } else {
            const auto [cx, cz] = at_local(tr.x, tr.z, d, kFunnelLength + kCheckpointOpening);
            marker = {cx, cz};
            layout.checkpoints.push_back(MarkerPlacement{{cx, edge - kRoadAboveMarker, cz}, d});
            record_point(layout, cx, edge - kRoadAboveMarker, cz);
            layout.parts[end_step].marks.push_back(layout.checkpoints.back());
            layout.parts[end_step].mark_kinds.push_back("Floor_Checkpoint");
        }
    }

    if (has_placements_obj) {
        std::vector<std::string> missing;
        for (const auto& [k, _] : layout.placements) {
            if (!layout.entry_poses.contains(k)) missing.push_back(k);
        }
        if (!missing.empty()) {
            throw std::invalid_argument("placements reference missing route elements: " + missing[0]);
        }
    }

    // Legacy freeform array placements fallback
    if (placements_val && yyjson_is_arr(placements_val)) {
        std::size_t pi = 0, pm = 0;
        yyjson_val* item = nullptr;
        yyjson_arr_foreach(placements_val, pi, pm, item) {
            if (!yyjson_is_obj(item)) continue;
            const std::string kind(btk::core::json_str(item, "kind").value_or(""));
            if (kind.empty()) throw std::invalid_argument("placement requires 'kind'");
            const int sec_num = static_cast<int>(btk::core::json_int(item, "sector").value_or(1));
            if (sec_num < 1 || sec_num > static_cast<int>(layout.sectors.size())) {
                throw std::invalid_argument("placement sector out of range: " + std::to_string(sec_num));
            }
            yyjson_val* posv = yyjson_obj_get(item, "position");
            if (!posv) posv = yyjson_obj_get(item, "at");
            if (!posv || !yyjson_is_arr(posv) || yyjson_arr_size(posv) < 3) {
                throw std::invalid_argument("placement '" + kind + "' requires 3-element position");
            }
            const btk::core::Vec3d pos{
                yyjson_get_num(yyjson_arr_get(posv, 0)),
                yyjson_get_num(yyjson_arr_get(posv, 1)),
                yyjson_get_num(yyjson_arr_get(posv, 2)),
            };
            double turn_deg = 0.0;
            yyjson_val* hv = yyjson_obj_get(item, "heading");
            if (kind == "beam" || kind == "rail" || kind == "road" || kind == "ramp") {
                if (!hv || yyjson_is_null(hv)) {
                    throw std::invalid_argument("freeform placement '" + kind + "' requires explicit 'heading'");
                }
            }
            if (hv && yyjson_is_str(hv)) {
                turn_deg = btk::core::turn_of(parse_heading_str({yyjson_get_str(hv), yyjson_get_len(hv)}));
            } else if (hv && yyjson_is_num(hv)) {
                turn_deg = yyjson_get_num(hv);
            } else if (auto yv = btk::core::json_num(item, "yaw")) {
                turn_deg = *yv;
            } else if (auto tv = btk::core::json_num(item, "turn")) {
                turn_deg = *tv;
            }
            if (kind.rfind("P_Modul_", 0) == 0) {
                layout.modules.push_back(PlacedElement{kind, sec_num, pos, turn_deg});
            } else if (kind.rfind("P_", 0) == 0) {
                layout.elements.push_back(PlacedElement{kind, sec_num, pos, turn_deg});
            }
        }
    }

    // Build module_floor -> part names map for supports & detached mechanisms
    const auto mf_specs = load_module_floor_specs();
    std::map<std::string, std::vector<std::string>> mod_floor_parts;
    for (const auto& [k, specs] : mf_specs) {
        for (const auto& sp : specs) mod_floor_parts[k].push_back(sp.name);
    }

    if (yyjson_val* mechs = yyjson_obj_get(route_obj, "mechanisms")) {
        if (yyjson_is_obj(mechs)) {
            prepare_mechanisms_object(layout, mechs, mod_floor_parts);
        } else if (!yyjson_is_arr(mechs)) {
            throw std::invalid_argument("mechanisms must be an object or list");
        }
    }

    // Collect supports from layout.module_floors where catalog marks part.support == true
    for (const auto& mf : layout.module_floors) {
        auto it = mf_specs.find(mf.kind);
        if (it == mf_specs.end()) continue;
        for (const auto& sp : it->second) {
            if (!sp.support) continue;
            layout.supports.push_back(PlacedModuleFloor{sp.name, mf.sector, mf.position, mf.turn});
        }
    }

    if (layout.sectors.size() < 2) {
        layout.warnings.push_back(
            "level has 0 checkpoints (only 1 sector); original Ballance needs at least one checkpoint for the ESC pause menu to work");
    }
    if (auto err = btk::game::finish_balloon_ball_error(layout.last_ball); err.has_value()) {
        throw std::invalid_argument(*err);
    }
    if (yyjson_val* prog = yyjson_obj_get(route_obj, "progression"); prog && yyjson_is_obj(prog)) {
        const auto rep = analyze_progression(prog, static_cast<int>(layout.sectors.size()));
        if (rep.status != "passed") {
            throw std::invalid_argument("Puzzle progression failed: " + rep.to_json(false));
        }
    }
    return layout;
}

} // namespace

std::array<double, 4> RouteLayout::bounds_xz() const noexcept {
    if (points.empty()) return {0.0, 0.0, 0.0, 0.0};
    double x0 = points[0][0], x1 = points[0][0];
    double z0 = points[0][1], z1 = points[0][1];
    for (const auto& p : points) {
        x0 = std::min(x0, p[0]); x1 = std::max(x1, p[0]);
        z0 = std::min(z0, p[1]); z1 = std::max(z1, p[1]);
    }
    return {x0, x1, z0, z1};
}

double RouteLayout::min_y() const noexcept {
    double my = marker_y;
    for (const auto& cp : checkpoints) my = std::min(my, cp.position.y);
    if (balloon.has_value()) my = std::min(my, balloon->position.y);
    for (const auto& e : elements) my = std::min(my, e.position.y);
    for (const auto& m : modules) my = std::min(my, m.position.y);
    for (const auto& p : points3d) my = std::min(my, p.y);
    return my;
}

std::string RouteLayout::plan_summary() const {
    std::ostringstream os;
    os << "Route: " << (name.empty() ? "Level" : name) << "\n";
    os << "Sectors: " << sectors.size() << "\n";
    os << "Start: (" << start.first << ", " << start.second << ") heading=(" << heading.x << "," << heading.y << ")\n";
    os << "Checkpoints: " << checkpoints.size() << ", Elements: " << elements.size()
       << ", Modules: " << modules.size() << ", ModuleFloors: " << module_floors.size() << "\n";
    if (balloon.has_value()) {
        os << "Balloon: (" << balloon->position.x << ", " << balloon->position.y << ", " << balloon->position.z << ")\n";
    }
    return os.str();
}

RouteLayout layout_route(yyjson_val* route_obj) {
    return layout_route_impl(route_obj, nullptr);
}

BuildRouteResult build_route_doc(
    yyjson_val* route_obj,
    const std::filesystem::path& out_dir,
    const BuildRouteOptions& opts) {
    std::filesystem::create_directories(out_dir);

    if (std::filesystem::is_regular_file(out_dir / "manifest.json")) {
        std::error_code hec;
        const auto ts = std::chrono::duration_cast<std::chrono::seconds>(
                            std::chrono::system_clock::now().time_since_epoch())
                            .count();
        const auto hdir = out_dir / ".history" / ("build_" + std::to_string(ts));
        if (!std::filesystem::exists(hdir, hec)) {
            std::filesystem::create_directories(hdir, hec);
            for (const char* snap : {"manifest.json", "route.json", "build_info.json"}) {
                const auto src = out_dir / snap;
                if (std::filesystem::is_regular_file(src, hec)) {
                    std::filesystem::copy_file(src, hdir / snap, std::filesystem::copy_options::overwrite_existing, hec);
                }
            }
        }
    }

    // 1. Expand templates and run route layout
    const std::string expanded_json = expand_route_templates(route_obj);
    auto expanded_doc = btk::core::JsonDoc::parse(expanded_json);
    yyjson_val* eff_route = expanded_doc.root();

    detail::PartGeomBundle geom;
    auto layout = layout_route_impl(eff_route, &geom);
    if (!opts.name.empty()) layout.name = opts.name;

    for (const auto& cw : detect_clashes(layout)) {
        layout.warnings.push_back(cw.message);
    }

    // 2. Materialize native or stand-in meshes into out_dir
    const auto mf_specs = load_module_floor_specs();
    const bool has_native_elements = opts.elements_dir.has_value();
    std::set<std::string> copied_native_files;
    std::set<std::string> native_present;

    if (has_native_elements) {
        const auto idx_path = *opts.elements_dir / "resource_index.json";
        if (std::filesystem::is_regular_file(idx_path)) {
            std::ifstream in(idx_path, std::ios::binary);
            std::ostringstream ss;
            ss << in.rdbuf();
            auto idoc = btk::core::JsonDoc::parse(ss.str());
            if (auto sv = btk::core::json_int(idoc.root(), "schema_version"); sv && *sv != 1) {
                throw std::invalid_argument("unsupported native resource extraction record");
            }
        }
    }

    auto copy_native_kind = [&](const std::string& kind) -> bool {
        if (!opts.elements_dir) return false;
        const std::string obj_file = kind + ".obj";
        const auto src_obj = *opts.elements_dir / obj_file;
        if (!std::filesystem::is_regular_file(src_obj)) return false;
        for (const char* ext : {".obj", ".mtl"}) {
            const auto src = *opts.elements_dir / (kind + ext);
            const auto dst = out_dir / src.filename();
            if (std::filesystem::is_regular_file(src)) {
                std::error_code ec;
                if (std::filesystem::weakly_canonical(src, ec) != std::filesystem::weakly_canonical(dst, ec)) {
                    std::filesystem::copy_file(src, dst, std::filesystem::copy_options::overwrite_existing);
                }
            }
        }
        copied_native_files.insert(obj_file);
        native_present.insert(kind);
        return true;
    };

    bool marker_box_written = false;
    std::set<std::string> fallback_written;
    auto resolve_mesh = [&](const std::string& kind) -> std::string {
        if (copy_native_kind(kind)) return kind + ".obj";
        if (kind == "Floor_Start") {
            const std::string fname = "start_pad.obj";
            if (!fallback_written.contains(fname)) {
                write_box_obj(out_dir / fname, {
                    -kStartOpening, kStartOpening,
                    -btk::kit::kFloorWall, kRoadAboveMarker,
                    -kStartOpening, kStartOpening});
                fallback_written.insert(fname);
            }
            return fname;
        }
        if (kind == "Floor_Checkpoint") {
            const std::string fname = "checkpoint_pad.obj";
            if (!fallback_written.contains(fname)) {
                write_box_obj(out_dir / fname, {
                    -kCheckpointOpening, kCheckpointOpening,
                    -btk::kit::kFloorWall, kRoadAboveMarker,
                    -kCheckpointOpening, kCheckpointOpening});
                fallback_written.insert(fname);
            }
            return fname;
        }
        if (kind == "Floor_Modul_18") {
            const std::string fname = "fan_pad.obj";
            if (!fallback_written.contains(fname)) {
                write_box_obj(out_dir / fname, {
                    -btk::kit::kFloorNarrow * 0.5, btk::kit::kFloorNarrow * 0.5,
                    kFanBelow - 3.4, kFanBelow,
                    -btk::kit::kFloorNarrow * 0.5, btk::kit::kFloorNarrow * 0.5});
                fallback_written.insert(fname);
            }
            return fname;
        }
        // Check catalog fallback_boxes for module_floors / supports
        for (const auto& [_, specs] : mf_specs) {
            for (const auto& sp : specs) {
                if (sp.name == kind && !sp.fallback_boxes.empty()) {
                    const std::string fname = kind + ".obj";
                    if (!fallback_written.contains(fname)) {
                        std::vector<btk::core::Box> bbs = sp.fallback_boxes;
                        btk::core::write_boxes(out_dir / fname, bbs);
                        fallback_written.insert(fname);
                    }
                    return fname;
                }
            }
        }
        if (kind == "SkyLayer" || kind == "Pillar" || kind == "Tower" || kind == "Stick") {
            return {};
        }
        if (!marker_box_written) {
            btk::core::write_box(out_dir / "marker.obj", btk::core::Box{-0.5, 0.5, 0.0, 1.0, -0.5, 0.5});
            marker_box_written = true;
        }
        return "marker.obj";
    };

    // Pre-materialize meshes needed for scenery & part collision boxes
    for (const char* req : {"Floor_Start", "Floor_Checkpoint", "PR_Resetpoint", "PS_FourFlames",
                            "PC_TwoFlames", "PE_Balloon", "Pillar", "Tower", "Stick",
                            "Floor_Modul_18", "SkyLayer"}) {
        resolve_mesh(req);
    }
    for (const auto& el : layout.elements) resolve_mesh(el.kind);
    for (const auto& mod : layout.modules) resolve_mesh(mod.kind);
    for (const auto& mf : layout.module_floors) {
        if (auto it = mf_specs.find(mf.kind); it != mf_specs.end()) {
            for (const auto& sp : it->second) resolve_mesh(sp.name);
        }
    }
    for (const auto& sp : layout.supports) resolve_mesh(sp.kind);

    augment_part_geometry_from_meshes(layout, out_dir, mf_specs, geom);

    // 3. Scenery & attachment fitting
    std::vector<btk::core::Vec3d> fitted_towers;
    std::vector<btk::core::Vec3d> fitted_sticks;
    bool has_scenery_braces = false;
    std::string scenery_placement_json = "[]";
    const bool use_native_scenery = has_native_elements && native_present.contains("Pillar");
    detail::prepare_and_fit_scenery(
        layout, eff_route, out_dir, use_native_scenery,
        geom.part_solids, geom.part_rooms, geom.part_floor_solids,
        geom.part_surface_tris, geom.part_rail_segments, geom.part_has_floors,
        fitted_towers, fitted_sticks, has_scenery_braces, scenery_placement_json);

    // 4. Collect external shadow receivers
    const auto shadow_receivers = collect_level_shadow_receivers(layout, out_dir, opts.elements_dir, {});

    // 5. Incremental cache keys & sector mesh generation
    struct PrevSecCache {
        std::string key;
        std::string input_key;
        std::map<std::string, std::string> file_digests;
        std::vector<std::string> floor_files;
        std::vector<std::string> block_files;
        std::vector<std::string> stopper_files;
        std::map<std::string, std::vector<std::string>> stopper_owners;
        std::vector<std::string> rail_files;
        std::vector<std::string> rib_files;
        std::vector<std::string> railing_files;
    };
    std::map<int, PrevSecCache> prev_cache;
    if (opts.incremental && std::filesystem::is_regular_file(out_dir / "sector_cache.json")) {
        try {
            std::ifstream cf(out_dir / "sector_cache.json", std::ios::binary);
            std::ostringstream cbuf;
            cbuf << cf.rdbuf();
            auto pcdoc = btk::core::JsonDoc::parse(cbuf.str());
            if (yyjson_val* pr = pcdoc.root(); pr && yyjson_is_obj(pr)) {
                std::size_t ci = 0, cm = 0;
                yyjson_val *ck = nullptr, *cv = nullptr;
                yyjson_obj_foreach(pr, ci, cm, ck, cv) {
                    const int snum = std::stoi(std::string(yyjson_get_str(ck), yyjson_get_len(ck)));
                    PrevSecCache entry;
                    entry.key = std::string(btk::core::json_str(cv, "key").value_or(""));
                    entry.input_key = std::string(btk::core::json_str(cv, "input_key").value_or(""));
                    if (yyjson_val* files = yyjson_obj_get(cv, "files"); files && yyjson_is_obj(files)) {
                        std::size_t fi = 0, fm = 0;
                        yyjson_val *fk = nullptr, *fv = nullptr;
                        yyjson_obj_foreach(files, fi, fm, fk, fv) {
                            const std::string fn(yyjson_get_str(fk), yyjson_get_len(fk));
                            if (yyjson_is_str(fv)) {
                                entry.file_digests[fn] = std::string(yyjson_get_str(fv), yyjson_get_len(fv));
                            }
                            if (fn.rfind("sector", 0) == 0) entry.floor_files.push_back(fn);
                            else if (fn.rfind("blocks", 0) == 0) entry.block_files.push_back(fn);
                            else if (fn.rfind("stoppers", 0) == 0) entry.stopper_files.push_back(fn);
                            else if (fn.rfind("rails", 0) == 0) entry.rail_files.push_back(fn);
                            else if (fn.rfind("ribs", 0) == 0) entry.rib_files.push_back(fn);
                            else if (fn.rfind("railings", 0) == 0) entry.railing_files.push_back(fn);
                        }
                    }
                    if (yyjson_val* so = yyjson_obj_get(cv, "stopper_owners"); so && yyjson_is_obj(so)) {
                        std::size_t si = 0, sm = 0;
                        yyjson_val *sk = nullptr, *sv = nullptr;
                        yyjson_obj_foreach(so, si, sm, sk, sv) {
                            std::string sfn(yyjson_get_str(sk), yyjson_get_len(sk));
                            std::vector<std::string> owners;
                            if (yyjson_is_arr(sv)) {
                                std::size_t oi = 0, om = 0;
                                yyjson_val* ov = nullptr;
                                yyjson_arr_foreach(sv, oi, om, ov) {
                                    if (yyjson_is_str(ov)) owners.emplace_back(yyjson_get_str(ov), yyjson_get_len(ov));
                                }
                            }
                            entry.stopper_owners[std::move(sfn)] = std::move(owners);
                        }
                    }
                    prev_cache.emplace(snum, std::move(entry));
                }
            }
        } catch (...) {
        }
    }

    // Build shared route settings hash (excluding non-mesh keys per incremental.py)
    std::string common_settings_json;
    {
        static const std::set<std::string> kNonMeshKeys{
            "materials", "fall_boxes", "death_zones", "props", "prop_defs",
            "gameplay", "surface_checks", "progression", "routes_witness",
            "scripts", "elevators", "script_dispatcher", "sectors",
        };
        btk::core::JsonMutDoc sdoc;
        yyjson_mut_val* sroot = yyjson_mut_obj(sdoc.get());
        yyjson_mut_doc_set_root(sdoc.get(), sroot);
        std::size_t ri = 0, rm = 0;
        yyjson_val *rk = nullptr, *rv = nullptr;
        yyjson_obj_foreach(eff_route, ri, rm, rk, rv) {
            std::string k(yyjson_get_str(rk), yyjson_get_len(rk));
            if (!kNonMeshKeys.contains(k)) {
                yyjson_mut_obj_add(sroot, yyjson_mut_strcpy(sdoc.get(), k.c_str()),
                                   yyjson_val_mut_copy(sdoc.get(), rv));
            }
        }
        yyjson_mut_obj_add_uint(sdoc.get(), sroot, "sector_count", layout.sectors.size());
        std::string assets_id = "none";
        if (opts.elements_dir) {
            const auto ip = *opts.elements_dir / "resource_index.json";
            assets_id = std::filesystem::is_regular_file(ip) ? btk::core::sha256_file(ip) : "unrecorded";
        }
        yyjson_mut_obj_add_strcpy(sdoc.get(), sroot, "assets", assets_id.c_str());
        yyjson_mut_obj_add_str(sdoc.get(), sroot, "generator", "btk_route_tmp");
        common_settings_json = sdoc.dump(false);
    }

    yyjson_val* raw_sectors = yyjson_obj_get(eff_route, "sectors");
    std::string prefix_sectors_acc;
    std::vector<int> reused_sectors;
    std::vector<int> rebuilt_sectors;
    std::vector<std::string> sector_input_keys(layout.sectors.size());

    for (std::size_t i = 0; i < layout.sectors.size(); ++i) {
        const int sec_idx = static_cast<int>(i + 1);
        auto& sec = layout.sectors[i];

        if (raw_sectors && yyjson_is_arr(raw_sectors) && i < yyjson_arr_size(raw_sectors)) {
            prefix_sectors_acc += detail::serialize_val(yyjson_arr_get(raw_sectors, i));
            prefix_sectors_acc.push_back('\n');
        }
        std::string ext_recv_sig;
        if (i < shadow_receivers.external_per_sector.size()) {
            for (const auto& b : shadow_receivers.external_per_sector[i]) {
                char buf[128];
                std::snprintf(buf, sizeof(buf), "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f;",
                              b[0], b[1], b[2], b[3], b[4], b[5]);
                ext_recv_sig += buf;
            }
        }
        const std::string sec_input_key = btk::core::sha256_text(
            common_settings_json + "|" + prefix_sectors_acc + "|" + ext_recv_sig);

        bool can_reuse = false;
        if (opts.incremental && !sec_input_key.empty()) {
            if (auto pit = prev_cache.find(sec_idx);
                pit != prev_cache.end() && pit->second.input_key == sec_input_key &&
                !pit->second.floor_files.empty()) {
                auto files_intact = [&](const std::vector<std::string>& fs) {
                    for (const auto& f : fs) {
                        const auto fp = out_dir / f;
                        if (!std::filesystem::is_regular_file(fp)) return false;
                        auto dit = pit->second.file_digests.find(f);
                        if (dit != pit->second.file_digests.end() &&
                            btk::core::sha256_file(fp) != dit->second) {
                            return false;
                        }
                    }
                    return true;
                };
                bool stopper_owners_ok = (pit->second.stopper_owners.size() == pit->second.stopper_files.size());
                for (const auto& sf : pit->second.stopper_files) {
                    if (!pit->second.stopper_owners.contains(sf)) { stopper_owners_ok = false; break; }
                }
                if (stopper_owners_ok &&
                    files_intact(pit->second.floor_files) && files_intact(pit->second.block_files) &&
                    files_intact(pit->second.stopper_files) && files_intact(pit->second.rail_files) &&
                    files_intact(pit->second.rib_files) && files_intact(pit->second.railing_files)) {
                    can_reuse = true;
                    sec.floor_files = pit->second.floor_files;
                    sec.block_files = pit->second.block_files;
                    sec.stopper_files = pit->second.stopper_files;
                    sec.stopper_chunk_owners = pit->second.stopper_owners;
                    sec.rail_files = pit->second.rail_files;
                    sec.rib_files = pit->second.rib_files;
                    sec.railing_files = pit->second.railing_files;
                    reused_sectors.push_back(sec_idx);
                }
            }
        }

        if (!can_reuse) {
            rebuilt_sectors.push_back(sec_idx);
            std::vector<std::vector<btk::core::Triangle>> raw_fragments;
            for (const auto& grid : sec.grids) {
                btk::core::MeshBuilder gm;
                grid.build(gm);
                if (gm.face_count() > 0) {
                    auto tris = btk::core::read_obj_text(gm.to_obj_text());
                    if (!tris.empty()) raw_fragments.push_back(std::move(tris));
                }
            }
            if (sec.extras_mesh.face_count() > 0) {
                auto tris = btk::core::read_obj_text(sec.extras_mesh.to_obj_text());
                if (!tris.empty()) raw_fragments.push_back(std::move(tris));
            }
            const std::vector<Box6> empty_ext;
            const auto& ext_recv = (i < shadow_receivers.external_per_sector.size())
                ? shadow_receivers.external_per_sector[i]
                : empty_ext;
            auto split_meshes = split_shadow_fragments(raw_fragments, ext_recv, btk::core::kMaxMeshVertices);
            sec.floor_files = write_chunked_meshes(split_meshes, "sector", sec_idx, out_dir);

            sec.block_files.clear();
            if (sec.blocks_mesh.face_count() > 0) {
                sec.block_files = write_chunked_meshes({sec.blocks_mesh}, "blocks", sec_idx, out_dir);
            }
            sec.stopper_files.clear();
            sec.stopper_chunk_owners.clear();
            if (!sec.tagged_stopper_meshes.empty()) {
                std::vector<btk::core::TaggedMesh> items;
                items.reserve(sec.tagged_stopper_meshes.size());
                for (const auto& [tags, sm] : sec.tagged_stopper_meshes) {
                    if (sm.face_count() > 0) items.push_back({tags, sm});
                }
                if (!items.empty()) {
                    const auto packed = btk::core::pack_tagged_meshes(items, btk::core::kMaxMeshVertices);
                    std::vector<btk::core::MeshBuilder> smeshes;
                    smeshes.reserve(packed.size());
                    for (const auto& pm : packed) smeshes.push_back(pm.mesh);
                    sec.stopper_files = write_chunked_meshes(smeshes, "stoppers", sec_idx, out_dir);
                    for (std::size_t si = 0; si < sec.stopper_files.size() && si < packed.size(); ++si) {
                        sec.stopper_chunk_owners[sec.stopper_files[si]] = packed[si].owner_ids;
                    }
                }
            } else if (sec.stopper_mesh.face_count() > 0) {
                std::vector<std::string> sec_mod_ids;
                for (const auto& [k, mid] : layout.mechanism_ids) {
                    if (mid < layout.modules.size() && layout.modules[mid].sector == sec_idx) {
                        sec_mod_ids.push_back(k);
                    }
                }
                std::vector<btk::core::TaggedMesh> items;
                items.push_back({sec_mod_ids, sec.stopper_mesh});
                const auto packed = btk::core::pack_tagged_meshes(items, btk::core::kMaxMeshVertices);
                std::vector<btk::core::MeshBuilder> smeshes;
                smeshes.reserve(packed.size());
                for (const auto& pm : packed) smeshes.push_back(pm.mesh);
                sec.stopper_files = write_chunked_meshes(smeshes, "stoppers", sec_idx, out_dir);
                for (std::size_t si = 0; si < sec.stopper_files.size() && si < packed.size(); ++si) {
                    sec.stopper_chunk_owners[sec.stopper_files[si]] = packed[si].owner_ids;
                }
            }
            sec.rail_files.clear();
            if (!sec.rails.runs.empty()) {
                sec.rail_files = write_chunked_meshes({sec.rails.build_mesh()}, "rails", sec_idx, out_dir);
            }
            sec.rib_files.clear();
            if (sec.decoration_mesh.face_count() > 0) {
                sec.rib_files = write_chunked_meshes({sec.decoration_mesh}, "ribs", sec_idx, out_dir);
            }
            sec.railing_files.clear();
            if (!sec.railings.empty()) {
                btk::core::MeshBuilder rlm;
                for (const auto& path : sec.railings) btk::kit::add_railing(rlm, path);
                sec.railing_files = write_chunked_meshes({rlm}, "railings", sec_idx, out_dir);
            }
            // Drop derivable normals on rebuilt sector OBJs immediately so cache hashes stay exact
            for (const auto* flist : {&sec.floor_files, &sec.block_files, &sec.stopper_files,
                                      &sec.rail_files, &sec.rib_files, &sec.railing_files}) {
                for (const auto& fn : *flist) {
                    btk::core::drop_derivable_normals(out_dir / fn, 5e-4);
                }
            }
        }
        sector_input_keys[i] = sec_input_key;
    }

    // 6. Props, glTF imports, scripts & physics elevators
    const std::filesystem::path rdir = opts.route_dir.value_or(out_dir);
    const auto props_res = import_props_and_gltf(eff_route, rdir, out_dir);
    const auto scripts_res = compile_scripts_and_elevators(eff_route, out_dir);
    for (const auto& ep : scripts_res.elevators) layout.elevators.push_back(ep);
    for (const auto& vc : scripts_res.vertical_corridors) layout.vertical_corridors.push_back(vc);

    // 7. Layered support collection + fall boxes (including Floor_01, module_floors, props, elevators + balloon keepout)
    std::vector<GeneratedPropObject> all_extra_objs = props_res.objects;
    all_extra_objs.insert(all_extra_objs.end(),
                          scripts_res.generated_objects.begin(),
                          scripts_res.generated_objects.end());
    const auto support_layers = collect_support_layers(layout, out_dir, opts.elements_dir, all_extra_objs);

    const bool has_vertical_pieces = layout.has_vertical_pieces || !layout.elevators.empty();
    std::vector<Box6> legal_corridors = layout.vertical_corridors;
    for (std::size_t pi = 1; pi < layout.points3d.size(); ++pi) {
        const auto& a = layout.points3d[pi - 1];
        const auto& b = layout.points3d[pi];
        if (std::abs(a.y - b.y) >= 1.0) {
            legal_corridors.push_back(Box6{
                std::min(a.x, b.x) - 10.0, std::max(a.x, b.x) + 10.0,
                std::min(a.y, b.y) - 2.0, std::max(a.y, b.y) + 8.0,
                std::min(a.z, b.z) - 10.0, std::max(a.z, b.z) + 10.0,
            });
        }
    }
    const auto fall_policy = parse_fall_policy(eff_route, has_vertical_pieces, layout.balloon);
    const auto fall_res = compute_layered_fall_boxes(support_layers, legal_corridors, fall_policy);
    std::vector<std::string> fall_files;
    for (std::size_t fi = 0; fi < fall_res.boxes.size(); ++fi) {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "fall_%02zu.obj", fi + 1);
        write_box_obj(out_dir / buf, fall_res.boxes[fi]);
        fall_files.emplace_back(buf);
    }

    // 8. Proximity hazard scan
    const auto prox = scan_proximity_hazards(layout, opts.fail_on_proximity_hazard);

    // 9. Build manifest.json with mesh sharing, exact naming, material selection + pruning
    const auto& cat = btk::game::catalog();
    const auto stone_floor_groups = cat.group_presets.contains("stone_floor")
        ? cat.group_presets.at("stone_floor")
        : std::vector<std::string>{"Phys_Floors", "Sound_RollID_01", "Sound_HitID_01", "Shadow"};
    const auto stone_block_groups = cat.group_presets.contains("stone_block")
        ? cat.group_presets.at("stone_block")
        : std::vector<std::string>{"Phys_Floors", "Sound_RollID_01", "Sound_HitID_01"};
    const auto rail_groups = cat.group_presets.contains("rail")
        ? cat.group_presets.at("rail")
        : std::vector<std::string>{"Phys_FloorRails", "Sound_RollID_03", "Sound_HitID_03"};
    const auto railing_groups = cat.group_presets.contains("railing")
        ? cat.group_presets.at("railing")
        : std::vector<std::string>{"Phys_FloorRails", "Sound_HitID_03"};
    const auto stopper_groups = cat.group_presets.contains("stopper")
        ? cat.group_presets.at("stopper")
        : std::vector<std::string>{"Phys_FloorStopper"};

    // Load element group presets & FanHousing groups from data/resource_catalog.json
    std::map<std::string, std::vector<std::string>> resource_element_groups;
    std::vector<std::string> fan_housing_groups{"Phys_Floors", "Shadow"};
    std::vector<std::string> tower_groups{"Phys_Floors"};
    std::vector<std::string> pillar_groups;
    std::vector<std::string> stick_groups;
    if (auto ctxt = btk::core::load_asset_text("data/resource_catalog.json")) {
        auto cdoc = btk::core::JsonDoc::parse(*ctxt);
        yyjson_val* res = yyjson_obj_get(cdoc.root(), "resources");
        auto extract_first_groups = [](yyjson_val* entry) -> std::vector<std::string> {
            std::vector<std::string> gs;
            yyjson_val* parts = yyjson_obj_get(entry, "parts");
            if (parts && yyjson_is_arr(parts) && yyjson_arr_size(parts) > 0) {
                yyjson_val* ga = yyjson_obj_get(yyjson_arr_get(parts, 0), "groups");
                if (ga && yyjson_is_arr(ga)) {
                    std::size_t gi = 0, gm = 0;
                    yyjson_val* gv = nullptr;
                    yyjson_arr_foreach(ga, gi, gm, gv) {
                        if (yyjson_is_str(gv)) gs.emplace_back(yyjson_get_str(gv), yyjson_get_len(gv));
                    }
                }
            }
            return gs;
        };
        if (res && yyjson_is_obj(res)) {
            if (yyjson_val* fh = yyjson_obj_get(res, "FanHousing")) fan_housing_groups = extract_first_groups(fh);
            std::size_t ri = 0, rm = 0;
            yyjson_val *rk = nullptr, *rv = nullptr;
            yyjson_obj_foreach(res, ri, rm, rk, rv) {
                yyjson_val* pl = yyjson_obj_get(rv, "placement");
                if (auto ek = btk::core::json_str(pl, "element")) {
                    resource_element_groups[std::string(*ek)] = extract_first_groups(rv);
                } else if (auto mk = btk::core::json_str(pl, "module")) {
                    resource_element_groups[std::string(*mk)] = extract_first_groups(rv);
                }
            }
        }
    }

    std::set<std::string> needed_materials(cat.floor_materials.begin(), cat.floor_materials.end());
    auto collect_mesh_mats = [&](const std::string& obj_file) {
        if (obj_file.empty()) return;
        const auto p = out_dir / obj_file;
        if (!std::filesystem::is_regular_file(p)) return;
        for (const auto& m : scan_obj_materials(p)) needed_materials.insert(m);
    };

    btk::core::JsonMutDoc mdoc;
    yyjson_mut_val* root = yyjson_mut_obj(mdoc.get());
    yyjson_mut_doc_set_root(mdoc.get(), root);
    yyjson_mut_obj_add_int(mdoc.get(), root, "version", 1);

    yyjson_mut_val* doc_info = yyjson_mut_obj(mdoc.get());
    yyjson_mut_obj_add_strcpy(mdoc.get(), doc_info, "name", layout.name.c_str());
    yyjson_mut_obj_add_str(mdoc.get(), doc_info, "kind", "objects");
    yyjson_mut_obj_add_val(mdoc.get(), root, "document", doc_info);

    yyjson_mut_val* objs_arr = yyjson_mut_arr(mdoc.get());
    std::map<std::string, std::string> mesh_owners;
    std::set<std::string> emitted_names;
    std::size_t obj_count = 0;

    auto add_obj = [&](const std::string& obj_name, const std::string& mesh_file,
                       btk::core::Vec3d pos, const std::vector<std::string>& groups,
                       bool visible = true, double turn = 0.0) {
        emitted_names.insert(obj_name);
        yyjson_mut_val* o = yyjson_mut_obj(mdoc.get());
        yyjson_mut_obj_add_strcpy(mdoc.get(), o, "name", obj_name.c_str());
        yyjson_mut_obj_add_str(mdoc.get(), o, "class", "CK3dObject");
        if (!mesh_file.empty()) {
            const bool has_shadow = std::find(groups.begin(), groups.end(), "Shadow") != groups.end();
            yyjson_mut_val* mo = yyjson_mut_obj(mdoc.get());
            if (!has_shadow) {
                auto oit = mesh_owners.find(mesh_file);
                if (oit != mesh_owners.end()) {
                    yyjson_mut_obj_add_strcpy(mdoc.get(), mo, "of", oit->second.c_str());
                } else {
                    mesh_owners.emplace(mesh_file, obj_name);
                    yyjson_mut_obj_add_strcpy(mdoc.get(), mo, "obj", mesh_file.c_str());
                }
            } else {
                yyjson_mut_obj_add_strcpy(mdoc.get(), mo, "obj", mesh_file.c_str());
            }
            yyjson_mut_obj_add_val(mdoc.get(), o, "mesh", mo);
        }
        yyjson_mut_val* tr_o = yyjson_mut_obj(mdoc.get());
        yyjson_mut_val* pa = yyjson_mut_arr(mdoc.get());
        yyjson_mut_arr_add_real(mdoc.get(), pa, pos.x);
        yyjson_mut_arr_add_real(mdoc.get(), pa, pos.y);
        yyjson_mut_arr_add_real(mdoc.get(), pa, pos.z);
        yyjson_mut_obj_add_val(mdoc.get(), tr_o, "position", pa);
        double tmod = std::fmod(turn, 360.0);
        if (tmod < 0.0) tmod += 360.0;
        if (tmod > 1e-6 && std::abs(tmod - 360.0) > 1e-6) {
            yyjson_mut_val* ra = yyjson_mut_arr(mdoc.get());
            yyjson_mut_arr_add_real(mdoc.get(), ra, 0.0);
            yyjson_mut_arr_add_real(mdoc.get(), ra, tmod);
            yyjson_mut_arr_add_real(mdoc.get(), ra, 0.0);
            yyjson_mut_obj_add_val(mdoc.get(), tr_o, "rotation_euler_deg", ra);
        }
        yyjson_mut_obj_add_val(mdoc.get(), o, "transform", tr_o);
        yyjson_mut_val* ga = yyjson_mut_arr(mdoc.get());
        for (const auto& g : groups) yyjson_mut_arr_add_strcpy(mdoc.get(), ga, g.c_str());
        yyjson_mut_obj_add_val(mdoc.get(), o, "groups", ga);
        if (!visible) yyjson_mut_obj_add_bool(mdoc.get(), o, "visible", false);
        yyjson_mut_arr_append(objs_arr, o);
        ++obj_count;
        collect_mesh_mats(mesh_file);
    };

    // Underside builder (shared with Floor_Start, Floor_Checkpoint, and stone module_floors)
    std::set<std::string> bottoms;
    auto underside = [&](const std::string& name, const std::string& file, btk::core::Vec3d pos, double yaw) {
        if (file.empty() || file == "Floor_Modul_18.obj") return;
        const auto under = std::filesystem::path(file).stem().string() + "_Under.obj";
        if (!bottoms.contains(file)) {
            auto bottom = detail::floor_underside(out_dir / file);
            if (!bottom.face_count()) return;
            bottom.write_obj(out_dir / under);
            bottoms.insert(file);
        }
        add_obj(name + "_Under", under, pos, {}, true, yaw);
        needed_materials.insert("Floor_Side");
    };

    // Markers & start/checkpoint pads (_markers, _pads parity)
    const btk::core::Vec3d start_pos{layout.start.first, layout.marker_y, layout.start.second};
    const double start_yaw = btk::core::turn_of(layout.heading);
    add_obj("PS_FourFlames_01", resolve_mesh("PS_FourFlames"), start_pos, {"PS_Levelstart"}, true, start_yaw - 90.0);
    add_obj("PR_Resetpoint_01", resolve_mesh("PR_Resetpoint"),
            {start_pos.x, start_pos.y + kFirstResetAbove, start_pos.z},
            {"PR_Resetpoints"}, true, start_yaw + 180.0);
    for (std::size_t ci = 0; ci < layout.checkpoints.size(); ++ci) {
        const auto& cp = layout.checkpoints[ci];
        const double yaw = btk::core::turn_of(cp.heading);
        add_obj(fmt_sec("PC_TwoFlames", static_cast<int>(ci + 1)), resolve_mesh("PC_TwoFlames"),
                cp.position, {"PC_Checkpoints"}, true, yaw);
        add_obj(fmt_sec("PR_Resetpoint", static_cast<int>(ci + 2)), resolve_mesh("PR_Resetpoint"),
                {cp.position.x, cp.position.y + kResetAbove, cp.position.z},
                {"PR_Resetpoints"}, true, yaw + 180.0);
    }
    if (layout.balloon) {
        const auto& b = *layout.balloon;
        add_obj("PE_Balloon_01", resolve_mesh("PE_Balloon"), b.position,
                {"PE_Levelende"}, true, btk::core::turn_of(b.heading) + 180.0);
    }

    // Sector chunks with exact A{sec:02d}_ naming
    for (std::size_t i = 0; i < layout.sectors.size(); ++i) {
        const int sec_idx = static_cast<int>(i + 1);
        const auto& sec = layout.sectors[i];
        for (std::size_t k = 0; k < sec.rib_files.size(); ++k) {
            const std::string rname = (k == 0)
                ? fmt_sec("Support_Ribs", sec_idx)
                : (fmt_sec("Support_Ribs", sec_idx) + "_" + (k + 1 < 10 ? "0" : "") + std::to_string(k + 1));
            add_obj(rname, sec.rib_files[k], {0, 0, 0}, {});
            needed_materials.insert("Rail");
        }
        for (std::size_t k = 0; k < sec.floor_files.size(); ++k) {
            add_obj(fmt_a_sec(sec_idx, "Floor", static_cast<int>(k + 2)),
                    sec.floor_files[k], {0, 0, 0}, stone_floor_groups);
        }
        for (std::size_t k = 0; k < sec.block_files.size(); ++k) {
            add_obj(fmt_a_sec(sec_idx, "Block", static_cast<int>(k + 1)),
                    sec.block_files[k], {0, 0, 0}, stone_block_groups);
        }
        for (std::size_t k = 0; k < sec.stopper_files.size(); ++k) {
            const std::string sname = fmt_a_sec(sec_idx, "Stopper", static_cast<int>(k + 1));
            layout.native_stopper_names[{sec_idx, sec.stopper_files[k]}] = sname;
            add_obj(sname, sec.stopper_files[k], {0, 0, 0}, stopper_groups, false);
            needed_materials.insert("Floor_Stopper_Wood");
        }
        for (std::size_t k = 0; k < sec.rail_files.size(); ++k) {
            add_obj(fmt_a_sec(sec_idx, "Rail", static_cast<int>(k + 1)),
                    sec.rail_files[k], {0, 0, 0}, rail_groups);
            needed_materials.insert("Rail");
        }
        for (std::size_t k = 0; k < sec.railing_files.size(); ++k) {
            add_obj(fmt_a_sec(sec_idx, "Railing", static_cast<int>(k + 1)),
                    sec.railing_files[k], {0, 0, 0}, railing_groups);
            needed_materials.insert("Rail");
        }
    }

    // Fan housings (Floor_Modul_18, no underside)
    for (std::size_t hi = 0; hi < layout.housings.size(); ++hi) {
        const auto& h = layout.housings[hi];
        const auto fmesh = resolve_mesh("Floor_Modul_18");
        add_obj(fmt_a_sec(h.sector, "Floor_Modul_18", static_cast<int>(hi + 1)),
                fmesh, h.position, fan_housing_groups);
    }
    if (!layout.housings.empty() && native_present.contains("Floor_Modul_18")) {
        needed_materials.insert("Modul18_Top");
        needed_materials.insert("Modul18_Gitter");
    }

    // Elements & modules
    std::map<std::string, int> elem_counts;
    auto emit_placed = [&](const std::vector<PlacedElement>& list, bool is_modules) {
        for (std::size_t idx = 0; idx < list.size(); ++idx) {
            const auto& el = list[idx];
            const int num = ++elem_counts[el.kind];
            const auto mesh_file = resolve_mesh(el.kind);
            std::vector<std::string> groups;
            if (auto rgit = resource_element_groups.find(el.kind); rgit != resource_element_groups.end() && !rgit->second.empty()) {
                groups = rgit->second;
            } else {
                groups = {el.kind};
            }
            if (is_modules) {
                if (auto mit = layout.module_meta.find(idx); mit != layout.module_meta.end() && !mit->second.runtime_variant.empty()) {
                    for (auto& g : groups) {
                        if (g == el.kind) g = mit->second.runtime_variant;
                    }
                }
            }
            groups.push_back(fmt_sec("Sector", el.sector));
            const std::string obj_name = fmt_sec(el.kind.c_str(), num);
            add_obj(obj_name, mesh_file, el.position, groups, true, el.turn);
            if (el.kind.rfind("P_Trafo_", 0) == 0) {
                needed_materials.insert("Floor_Trafo_" + el.kind.substr(8));
            }
        }
    };
    emit_placed(layout.elements, false);
    emit_placed(layout.modules, true);
    for (const auto& t : layout.trafos) needed_materials.insert("Floor_Trafo_" + t);
    if (!layout.modules.empty()) needed_materials.insert("Floor_Stopper_Wood");

    // Module floors & supports
    auto emit_layered_module_floor = [&](
        const std::string& label,
        const std::string& file,
        const btk::core::Vec3d& pos,
        double yaw,
        const std::string& part_name,
        const std::vector<std::string>& groups) -> bool {
        if (part_name != "Floor_FanTower" && part_name != "Modul11") return false;
        if (std::find(groups.begin(), groups.end(), "Phys_Floors") == groups.end()) return false;
        if (std::find(groups.begin(), groups.end(), "Shadow") != groups.end()) return false;
        const auto src_path = out_dir / file;
        if (!std::filesystem::is_regular_file(src_path)) return false;
        const auto tris = btk::core::read_obj(src_path);
        if (tris.empty()) return false;

        const bool is_ft = (part_name == "Floor_FanTower");
        auto tri_ny = [](const btk::core::Triangle& t) {
            const auto cr = btk::core::v_cross(
                btk::core::v_sub(t.points[1], t.points[0]),
                btk::core::v_sub(t.points[2], t.points[0]));
            const double ln = btk::core::v_len(cr);
            return (ln > 1e-6) ? (cr.y / ln) : 0.0;
        };
        auto band_of = [](const btk::core::Triangle& t) {
            const double lo = std::min({t.points[0].y, t.points[1].y, t.points[2].y});
            return static_cast<int>(std::floor(lo / 1.25));
        };

        std::vector<std::optional<int>> tri_band(tris.size(), std::nullopt);
        std::vector<std::size_t> cand_idx;
        for (std::size_t i = 0; i < tris.size(); ++i) {
            const auto& mat = tris[i].material.value_or("");
            const double ny = tri_ny(tris[i]);
            const bool is_walk = is_ft
                ? (mat.rfind("Floor_Top", 0) == 0 && ny >= 0.70)
                : (mat.rfind("Modul_11_Wood", 0) == 0 && ny > 0.15);
            if (is_walk) {
                tri_band[i] = band_of(tris[i]);
                cand_idx.push_back(i);
            }
        }
        if (cand_idx.empty()) return false;

        // Exclude any upper candidate face whose XZ projection would bleed over a lower band.
        if (!is_ft) {
            for (std::size_t ui : cand_idx) {
                const int ub = *tri_band[ui];
                for (std::size_t li : cand_idx) {
                    if (*tri_band[li] >= ub) continue;
                    auto poly = btk::core::xz_tri_intersection(tris[ui].points, tris[li].points, 1e-3);
                    if (!poly.empty() && btk::core::tris_bleed_upward(
                            poly, tris[ui].points, tris[li].points, static_cast<double>(ub) * 1.25)) {
                        tri_band[ui] = std::nullopt;
                        break;
                    }
                }
            }
        }

        std::map<int, btk::core::MeshBuilder> shadow_bands;
        btk::core::MeshBuilder wall_mesh;
        auto append_tri_mb = [](btk::core::MeshBuilder& mb, const btk::core::Triangle& t) {
            const auto cr = btk::core::v_cross(
                btk::core::v_sub(t.points[1], t.points[0]),
                btk::core::v_sub(t.points[2], t.points[0]));
            const auto facing = btk::core::obj_unit(cr);
            auto mk = [&](std::size_t k) -> btk::core::MeshCorner {
                return {
                    t.points[k],
                    t.uvs ? (*t.uvs)[k] : btk::core::Vec2d{0.0, 0.0},
                    t.normals ? std::optional<btk::core::Vec3d>((*t.normals)[k]) : std::nullopt,
                };
            };
            mb.add_triangle(t.material.value_or("Floor_Side"), facing, mk(0), mk(1), mk(2));
        };
        for (std::size_t i = 0; i < tris.size(); ++i) {
            if (tri_band[i].has_value()) {
                append_tri_mb(shadow_bands[*tri_band[i]], tris[i]);
            } else {
                append_tri_mb(wall_mesh, tris[i]);
            }
        }
        if (shadow_bands.empty()) return false;

        // Hidden collider preserves exact collision mesh, sound groups, and underside.
        add_obj(label, file, pos, groups, false, yaw);
        underside(label, file, pos, yaw);

        int view_idx = 0;
        const std::vector<std::string> sh_groups = {"Shadow"};
        for (const auto& [_, mb] : shadow_bands) {
            char vbuf[96];
            std::snprintf(vbuf, sizeof(vbuf), "%s_View%02d", label.c_str(), ++view_idx);
            const std::string vname(vbuf);
            const std::string vfile = vname + ".obj";
            mb.write_obj(out_dir / vfile);
            add_obj(vname, vfile, pos, sh_groups, true, yaw);
        }
        if (wall_mesh.face_count() > 0) {
            char vbuf[96];
            std::snprintf(vbuf, sizeof(vbuf), "%s_View%02d", label.c_str(), ++view_idx);
            const std::string vname(vbuf);
            const std::string vfile = vname + ".obj";
            wall_mesh.write_obj(out_dir / vfile);
            add_obj(vname, vfile, pos, {}, true, yaw);
        }
        return true;
    };

    for (const auto& mf : layout.module_floors) {
        auto it = mf_specs.find(mf.kind);
        if (it == mf_specs.end()) continue;
        for (const auto& sp : it->second) {
            if (sp.support) continue;
            const auto file = resolve_mesh(sp.name);
            if (file.empty()) continue;
            const std::string label = fmt_a_sec(mf.sector, sp.name.c_str(), ++elem_counts[sp.name]);
            if (sp.visible && emit_layered_module_floor(label, file, mf.position, mf.turn, sp.name, sp.groups)) {
                continue;
            }
            add_obj(label, file, mf.position, sp.groups, sp.visible, mf.turn);
            if (sp.visible && std::find(sp.groups.begin(), sp.groups.end(), "Phys_Floors") != sp.groups.end()) {
                underside(label, file, mf.position, mf.turn);
            }
        }
    }
    for (const auto& sup : layout.supports) {
        const auto file = resolve_mesh(sup.kind);
        if (file.empty()) continue;
        add_obj(fmt_a_sec(sup.sector, sup.kind.c_str(), ++elem_counts[sup.kind]),
                file, sup.position, {}, true, sup.turn);
    }

    // Start & checkpoint pads
    {
        auto emit_pad = [&](int index, btk::core::Vec3d pos, double yaw, const std::string& kind) {
            const auto pad = resolve_mesh(kind);
            const bool native = native_present.contains(kind);
            const std::string pad_name = fmt_a_sec(index, "Floor", 1);
            add_obj(pad_name, pad, pos, stone_floor_groups, true, native ? yaw : 0.0);
            if (native) underside(pad_name, pad, pos, yaw);
        };
        emit_pad(1, start_pos, start_yaw, "Floor_Start");
        for (std::size_t ci = 0; ci < layout.checkpoints.size(); ++ci) {
            emit_pad(static_cast<int>(ci + 2), layout.checkpoints[ci].position,
                     btk::core::turn_of(layout.checkpoints[ci].heading), "Floor_Checkpoint");
        }
        if (native_present.contains("Floor_Start")) needed_materials.insert("Floor_Top_Checkpoint");
    }

    // Scenery objects (Tower_NN, Floor_Columns_NN, Stick_NN, Support_Scenery) when native Pillar exists
    if (use_native_scenery) {
        std::map<std::string, double> binding_turns;
        for (const auto& sb : layout.scenery_bindings) {
            if (sb.role != "lamp" && sb.role != "pillar") continue;
            if (std::abs(std::fmod(sb.turn, 360.0)) <= 1e-6) continue;
            try {
                auto bdoc = btk::core::JsonDoc::parse(sb.rule_json);
                if (yyjson_val* oa = yyjson_obj_get(bdoc.root(), "objects"); oa && yyjson_is_arr(oa)) {
                    std::size_t i = 0, m = 0;
                    yyjson_val* v = nullptr;
                    yyjson_arr_foreach(oa, i, m, v) {
                        if (yyjson_is_str(v)) {
                            binding_turns[std::string(yyjson_get_str(v), yyjson_get_len(v))] = sb.turn;
                        }
                    }
                }
            } catch (...) {
            }
        }
        const auto tmesh = resolve_mesh("Tower");
        const auto pmesh = resolve_mesh("Pillar");
        const auto smesh = resolve_mesh("Stick");
        for (std::size_t ti = 0; ti < fitted_towers.size(); ++ti) {
            const std::string tname = fmt_sec("Tower", static_cast<int>(ti + 1));
            add_obj(tname, tmesh, fitted_towers[ti], tower_groups, true, binding_turns[tname]);
        }
        std::vector<btk::core::Vec3d> all_cols = fitted_towers;
        for (const auto& p : layout.pillars) all_cols.push_back(p.position);
        for (std::size_t pi = 0; pi < all_cols.size(); ++pi) {
            const std::string cname = fmt_sec("Floor_Columns", static_cast<int>(pi + 1));
            add_obj(cname, pmesh, all_cols[pi], pillar_groups, true, binding_turns[cname]);
        }
        for (std::size_t si = 0; si < fitted_sticks.size(); ++si) {
            const std::string sname = fmt_sec("Stick", static_cast<int>(si + 1));
            add_obj(sname, smesh, fitted_sticks[si], stick_groups, true, binding_turns[sname]);
        }
        if (has_scenery_braces) {
            add_obj("Support_Scenery", "scenery_braces.obj", {0, 0, 0}, {});
            needed_materials.insert("Rail");
        }
        for (const auto& sm : cat.scenery_materials) needed_materials.insert(sm);
    }

    // Props, scripts, dynamic elevators
    for (const auto& go : props_res.objects) {
        add_obj(go.name, go.mesh_file, go.position, go.groups, go.visible, go.turn);
    }
    for (const auto& go : scripts_res.generated_objects) {
        add_obj(go.name, go.mesh_file, go.position, go.groups, go.visible, go.turn);
    }
    for (const auto& ep : layout.elevators) {
        if (!emitted_names.contains(ep.platform_name)) {
            add_obj(ep.platform_name, ep.mesh_file, ep.rest_position, ep.groups, true, ep.yaw);
        }
    }

    // SkyLayer (hidden cloud plane, native only)
    if (native_present.contains("SkyLayer")) {
        const auto [x0, x1, z0, z1] = layout.bounds_xz();
        add_obj("SkyLayer", "SkyLayer.obj", {0.5 * (x0 + x1), layout.min_y() - kSkyBelow, 0.5 * (z0 + z1)}, {}, false);
        needed_materials.insert("SkyLayer");
    }

    // Fall cubes (Quader01..NN, no underscore, DepthTestCubes, visible: false)
    for (std::size_t fi = 0; fi < fall_files.size(); ++fi) {
        char qbuf[32];
        std::snprintf(qbuf, sizeof(qbuf), "Quader%02zu", fi + 1);
        add_obj(qbuf, fall_files[fi], {0, 0, 0}, {"DepthTestCubes"}, false);
    }

    // Materials: select needed presets + custom route materials, copy custom textures relative to route_dir,
    // apply FLAMES_TEXTURE omission rule, and prune unused FLOOR_MATERIALS presets.
    yyjson_mut_val* mats_arr = yyjson_mut_arr(mdoc.get());
    {
        std::map<std::string, yyjson_mut_val*> mats_by_name;
        std::vector<std::string> mat_order;
        auto add_mat_list = [&](yyjson_val* list, bool is_custom) {
            if (!list || !yyjson_is_arr(list)) return;
            std::size_t mi = 0, mm = 0;
            yyjson_val* mv = nullptr;
            yyjson_arr_foreach(list, mi, mm, mv) {
                if (!yyjson_is_obj(mv)) continue;
                auto mname = btk::core::json_str(mv, "name");
                if (!mname || mname->empty()) continue;
                const std::string key(*mname);
                if (!is_custom && !needed_materials.contains(key)) continue;
                yyjson_mut_val* mut_mv = yyjson_val_mut_copy(mdoc.get(), mv);
                if (is_custom) {
                    auto stage_tex = [&](const std::string& raw_tex) -> std::string {
                        if (raw_tex.empty()) return raw_tex;
                        std::string lower(raw_tex);
                        std::transform(lower.begin(), lower.end(), lower.begin(),
                                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                        if (cat.retail_textures_lower.contains(lower)) return raw_tex;
                        const std::filesystem::path rel_tex(raw_tex);
                        std::filesystem::path src_tex = rel_tex.is_absolute() ? rel_tex : (rdir / rel_tex);
                        if (!std::filesystem::is_regular_file(src_tex)) {
                            src_tex = rdir / rel_tex.filename();
                        }
                        if (std::filesystem::is_regular_file(src_tex)) {
                            const auto dst_tex = out_dir / rel_tex.filename();
                            std::error_code ec;
                            if (std::filesystem::weakly_canonical(src_tex, ec) !=
                                std::filesystem::weakly_canonical(dst_tex, ec)) {
                                std::filesystem::copy_file(src_tex, dst_tex,
                                                           std::filesystem::copy_options::overwrite_existing);
                            }
                            return rel_tex.filename().string();
                        }
                        return raw_tex;
                    };
                    if (auto tex = btk::core::json_str(mv, "texture"); tex && !tex->empty()) {
                        const std::string norm = stage_tex(std::string(*tex));
                        yyjson_mut_obj_remove_key(mut_mv, "texture");
                        yyjson_mut_obj_add_strcpy(mdoc.get(), mut_mv, "texture", norm.c_str());
                    }
                    if (yyjson_mut_val* texs = yyjson_mut_obj_get(mut_mv, "textures"); texs && yyjson_mut_is_arr(texs)) {
                        std::vector<std::string> norm_list;
                        std::size_t ti = 0, tm = 0;
                        yyjson_mut_val* tv = nullptr;
                        yyjson_mut_arr_foreach(texs, ti, tm, tv) {
                            if (yyjson_mut_is_str(tv)) {
                                norm_list.push_back(stage_tex(std::string(yyjson_mut_get_str(tv), yyjson_mut_get_len(tv))));
                            }
                        }
                        yyjson_mut_arr_clear(texs);
                        for (const auto& nt : norm_list) {
                            yyjson_mut_arr_add_strcpy(mdoc.get(), texs, nt.c_str());
                        }
                    }
                }
                if (!mats_by_name.contains(key)) mat_order.push_back(key);
                mats_by_name[key] = mut_mv;
            }
        };
        if (auto txt = btk::core::load_asset_text("data/level_materials.json"); txt.has_value()) {
            try {
                auto pdoc = btk::core::JsonDoc::parse(*txt);
                yyjson_val* proot = pdoc.root();
                yyjson_val* preset_arr = (proot && yyjson_is_arr(proot))
                    ? proot
                    : (proot ? yyjson_obj_get(proot, "materials") : nullptr);
                add_mat_list(preset_arr, false);
            } catch (...) {
            }
        }
        add_mat_list(yyjson_obj_get(eff_route, "materials"), true);
        for (const auto& k : mat_order) {
            yyjson_mut_arr_append(mats_arr, mats_by_name[k]);
        }
        if (layout.checkpoints.empty()) {
            auto rdoc = btk::core::load_spec("game_rules");
            if (yyjson_val* mr = yyjson_obj_get(rdoc.root(), "material_roles")) {
                if (yyjson_val* ft = yyjson_obj_get(mr, "flames_texture"); ft && yyjson_is_obj(ft)) {
                    yyjson_mut_arr_append(mats_arr, yyjson_val_mut_copy(mdoc.get(), ft));
                }
            }
        }
    }
    yyjson_mut_obj_add_val(mdoc.get(), root, "materials", mats_arr);

    // Groups: LEVEL_GROUPS + Sector_01..NN
    yyjson_mut_val* groups_arr = yyjson_mut_arr(mdoc.get());
    for (const char* g : {"PS_Levelstart", "PE_Levelende", "PC_Checkpoints", "PR_Resetpoints",
                          "Phys_Floors", "Phys_FloorRails", "Phys_FloorStopper",
                          "Shadow", "DepthTestCubes",
                          "Sound_RollID_01", "Sound_HitID_01",
                          "Sound_RollID_02", "Sound_HitID_02",
                          "Sound_RollID_03", "Sound_HitID_03"}) {
        yyjson_mut_val* go = yyjson_mut_obj(mdoc.get());
        yyjson_mut_obj_add_str(mdoc.get(), go, "name", g);
        yyjson_mut_arr_append(groups_arr, go);
    }
    for (std::size_t i = 0; i < layout.sectors.size(); ++i) {
        yyjson_mut_val* go = yyjson_mut_obj(mdoc.get());
        const auto sname = fmt_sec("Sector", static_cast<int>(i + 1));
        yyjson_mut_obj_add_strcpy(mdoc.get(), go, "name", sname.c_str());
        yyjson_mut_arr_append(groups_arr, go);
    }
    yyjson_mut_obj_add_val(mdoc.get(), root, "groups", groups_arr);

    yyjson_mut_val* scenes_arr = yyjson_mut_arr(mdoc.get());
    yyjson_mut_val* scene0 = yyjson_mut_obj(mdoc.get());
    yyjson_mut_obj_add_strcpy(mdoc.get(), scene0, "name", layout.name.c_str());
    yyjson_mut_obj_add_val(mdoc.get(), scene0, "objects", objs_arr);
    yyjson_mut_arr_append(scenes_arr, scene0);
    yyjson_mut_obj_add_val(mdoc.get(), root, "scenes", scenes_arr);

    // Prune unused FLOOR_MATERIALS presets
    prune_unused_floor_materials_doc(root, out_dir, cat.floor_materials);

    // Write scripts early so derive_normals & bind_scenery_objects inspect the final documents
    if (scripts_res.has_scripts) {
        write_checked(out_dir / "scripts.json", scripts_res.scripts_json + "\n");
        write_checked(out_dir / "script_keyframes.json", scripts_res.keyframes_json + "\n");
    }

    // Parse immutable manifest snapshot for bind_scenery_objects & scenery_check
    const std::string manifest_text = mdoc.dump(true) + "\n";
    auto manifest_doc = btk::core::JsonDoc::parse(manifest_text);
    detail::bind_scenery_objects(layout, manifest_doc.root());

    // Drop derivable normals on generated OBJs not in copied_native_files and not named by scripts
    {
        std::set<std::string> script_targets;
        std::function<void(yyjson_val*)> scan_script_names = [&](yyjson_val* node) {
            if (!node) return;
            if (yyjson_is_str(node)) {
                const std::string s(yyjson_get_str(node), yyjson_get_len(node));
                if (emitted_names.contains(s)) script_targets.insert(s);
            } else if (yyjson_is_arr(node)) {
                std::size_t i = 0, m = 0;
                yyjson_val* v = nullptr;
                yyjson_arr_foreach(node, i, m, v) scan_script_names(v);
            } else if (yyjson_is_obj(node)) {
                std::size_t i = 0, m = 0;
                yyjson_val *k = nullptr, *v = nullptr;
                yyjson_obj_foreach(node, i, m, k, v) scan_script_names(v);
            }
        };
        if (scripts_res.has_scripts) {
            try {
                auto sdoc = btk::core::JsonDoc::parse(scripts_res.scripts_json);
                scan_script_names(sdoc.root());
            } catch (...) {
            }
        }
        std::set<std::string> skip = copied_native_files;
        std::size_t oi = 0, om = 0;
        yyjson_mut_val* ov = nullptr;
        yyjson_mut_arr_foreach(objs_arr, oi, om, ov) {
            yyjson_mut_val* nm = yyjson_mut_obj_get(ov, "name");
            yyjson_mut_val* mv = yyjson_mut_obj_get(ov, "mesh");
            yyjson_mut_val* mobj = mv ? yyjson_mut_obj_get(mv, "obj") : nullptr;
            if (nm && yyjson_mut_is_str(nm) && mobj && yyjson_mut_is_str(mobj)) {
                if (script_targets.contains(std::string(yyjson_mut_get_str(nm), yyjson_mut_get_len(nm)))) {
                    skip.emplace(yyjson_mut_get_str(mobj), yyjson_mut_get_len(mobj));
                }
            }
        }
        std::set<std::string> done;
        oi = 0;
        yyjson_mut_arr_foreach(objs_arr, oi, om, ov) {
            yyjson_mut_val* mv = yyjson_mut_obj_get(ov, "mesh");
            yyjson_mut_val* mobj = mv ? yyjson_mut_obj_get(mv, "obj") : nullptr;
            if (!mobj || !yyjson_mut_is_str(mobj)) continue;
            const std::string mesh_rel(yyjson_mut_get_str(mobj), yyjson_mut_get_len(mobj));
            if (skip.contains(mesh_rel) || !done.insert(mesh_rel).second) continue;
            const auto mp = out_dir / mesh_rel;
            if (std::filesystem::is_regular_file(mp)) {
                btk::core::drop_derivable_normals(mp, 5e-4);
            }
        }
    }

    // Build final sector_cache.json with post-derive_normals hashes
    btk::core::JsonMutDoc cache_doc;
    yyjson_mut_val* cache_root = yyjson_mut_obj(cache_doc.get());
    yyjson_mut_doc_set_root(cache_doc.get(), cache_root);
    for (std::size_t i = 0; i < layout.sectors.size(); ++i) {
        const int sec_idx = static_cast<int>(i + 1);
        const auto& sec = layout.sectors[i];
        yyjson_mut_val* centry = yyjson_mut_obj(cache_doc.get());
        yyjson_mut_val* cfiles = yyjson_mut_obj(cache_doc.get());
        auto add_cached = [&](const std::vector<std::string>& files) {
            for (const auto& f : files) {
                const auto h = btk::core::sha256_file(out_dir / f);
                yyjson_mut_obj_add(cfiles, yyjson_mut_strcpy(cache_doc.get(), f.c_str()),
                                   yyjson_mut_strcpy(cache_doc.get(), h.c_str()));
            }
        };
        add_cached(sec.floor_files);
        add_cached(sec.block_files);
        add_cached(sec.stopper_files);
        add_cached(sec.rail_files);
        add_cached(sec.rib_files);
        add_cached(sec.railing_files);
        yyjson_mut_obj_add_strcpy(cache_doc.get(), centry, "key", sector_input_keys[i].c_str());
        yyjson_mut_obj_add_strcpy(cache_doc.get(), centry, "input_key", sector_input_keys[i].c_str());
        yyjson_mut_obj_add_val(cache_doc.get(), centry, "files", cfiles);

        yyjson_mut_val* cso = yyjson_mut_obj(cache_doc.get());
        for (const auto& [sf, tags] : sec.stopper_chunk_owners) {
            yyjson_mut_val* ta = yyjson_mut_arr(cache_doc.get());
            for (const auto& t : tags) yyjson_mut_arr_add_strcpy(cache_doc.get(), ta, t.c_str());
            yyjson_mut_obj_add(cso, yyjson_mut_strcpy(cache_doc.get(), sf.c_str()), ta);
        }
        yyjson_mut_obj_add_val(cache_doc.get(), centry, "stopper_owners", cso);
        const std::string sk = std::to_string(sec_idx);
        yyjson_mut_obj_add(cache_root, yyjson_mut_strcpy(cache_doc.get(), sk.c_str()), centry);
    }

    const auto manifest_path = out_dir / "manifest.json";
    write_checked(manifest_path, manifest_text);

    if (!layout.room_semantics.empty()) {
        std::string rooms = "{\"schema_version\":1,\"rooms\":[";
        for (const auto& room : layout.room_semantics) {
            if (rooms.back() != '[') rooms += ',';
            rooms += room;
        }
        write_checked(out_dir / "gameplay_semantics.json", rooms + "]}\n");
    }

    // 4-column route_points.json from synced layout.point_entries
    {
        detail::sync_point_entries(layout);
        btk::core::JsonMutDoc pdoc;
        yyjson_mut_val* parr = yyjson_mut_arr(pdoc.get());
        yyjson_mut_doc_set_root(pdoc.get(), parr);
        for (const auto& pe : layout.point_entries) {
            yyjson_mut_val* p = yyjson_mut_arr(pdoc.get());
            yyjson_mut_arr_add_real(pdoc.get(), p, pe.x);
            yyjson_mut_arr_add_real(pdoc.get(), p, pe.z);
            const bool has_col4 = pe.hold_frames.has_value() || pe.hint.has_value() || pe.hint_json.has_value();
            if (pe.lift_y.has_value() || has_col4) {
                if (pe.lift_y.has_value()) yyjson_mut_arr_add_real(pdoc.get(), p, *pe.lift_y);
                else yyjson_mut_arr_add_null(pdoc.get(), p);
            }
            if (has_col4) {
                if (pe.hint_json.has_value()) {
                    try {
                        auto hdoc = btk::core::JsonDoc::parse(*pe.hint_json);
                        yyjson_mut_arr_append(p, yyjson_val_mut_copy(pdoc.get(), hdoc.root()));
                    } catch (...) {
                        yyjson_mut_arr_add_strcpy(pdoc.get(), p, pe.hint_json->c_str());
                    }
                } else if (pe.hint.has_value()) {
                    yyjson_mut_arr_add_strcpy(pdoc.get(), p, pe.hint->c_str());
                } else if (pe.hold_frames.has_value()) {
                    yyjson_mut_arr_add_int(pdoc.get(), p, *pe.hold_frames);
                }
            }
            yyjson_mut_arr_append(parr, p);
        }
        write_checked(out_dir / "route_points.json", pdoc.dump(false) + "\n");
    }

    {
        btk::core::JsonMutDoc sdoc;
        yyjson_mut_val* sarr = yyjson_mut_arr(sdoc.get());
        yyjson_mut_doc_set_root(sdoc.get(), sarr);
        for (const auto& ss : layout.sector_starts) {
            yyjson_mut_val* so = yyjson_mut_obj(sdoc.get());
            yyjson_mut_obj_add_strcpy(sdoc.get(), so, "ball", ss.ball.c_str());
            yyjson_mut_obj_add_uint(sdoc.get(), so, "point", ss.point_index);
            yyjson_mut_arr_append(sarr, so);
        }
        write_checked(out_dir / "route_sectors.json", sdoc.dump(false) + "\n");
    }
    write_checked(out_dir / "route_plan.txt", layout.plan_summary());
    {
        btk::core::JsonMutDoc wdoc;
        yyjson_mut_val* warr = yyjson_mut_arr(wdoc.get());
        yyjson_mut_doc_set_root(wdoc.get(), warr);
        for (const auto& msg : layout.warnings) {
            yyjson_mut_val* wo = yyjson_mut_obj(wdoc.get());
            yyjson_mut_obj_add_strcpy(wdoc.get(), wo, "message", msg.c_str());
            yyjson_mut_obj_add_null(wdoc.get(), wo, "pointer");
            yyjson_mut_arr_append(warr, wo);
        }
        write_checked(out_dir / "build_warnings.json", wdoc.dump(true) + "\n");
    }

    write_checked(out_dir / "death_zones.json", fall_res.death_zones_json + "\n");
    write_checked(out_dir / "source_map.json", compile_source_map_json(layout) + "\n");
    write_checked(out_dir / "connections.json", compile_connections_json(layout) + "\n");
    write_checked(out_dir / "gameplay_contracts.json", compile_gameplay_contracts_json(eff_route, layout) + "\n");
    write_checked(out_dir / "scenery_placement.json", scenery_placement_json + "\n");
    write_checked(out_dir / "spatial_constraints.json", compile_spatial_constraints_json(eff_route, layout) + "\n");
    write_checked(out_dir / "resources.json", compile_resources_json(layout, has_native_elements) + "\n");
    write_checked(out_dir / "sector_cache.json", cache_doc.dump(true) + "\n");
    {
        btk::core::JsonMutDoc rdoc;
        yyjson_mut_val* rroot = yyjson_mut_obj(rdoc.get());
        yyjson_mut_doc_set_root(rdoc.get(), rroot);
        yyjson_mut_val* uarr = yyjson_mut_arr(rdoc.get());
        for (int s : reused_sectors) yyjson_mut_arr_add_int(rdoc.get(), uarr, s);
        yyjson_mut_obj_add_val(rdoc.get(), rroot, "reused_sectors", uarr);
        yyjson_mut_val* rarr = yyjson_mut_arr(rdoc.get());
        for (int s : rebuilt_sectors) yyjson_mut_arr_add_int(rdoc.get(), rarr, s);
        yyjson_mut_obj_add_val(rdoc.get(), rroot, "rebuilt_sectors", rarr);
        const char* reason = reused_sectors.empty() ? "full" : (rebuilt_sectors.empty() ? "cached" : "incremental");
        yyjson_mut_obj_add_str(rdoc.get(), rroot, "reason", reason);
        write_checked(out_dir / "rebuild.json", rdoc.dump(true) + "\n");
    }
    if (yyjson_val* mechs = yyjson_obj_get(eff_route, "mechanisms")) {
        if ((yyjson_is_arr(mechs) && yyjson_arr_size(mechs) > 0) ||
            (yyjson_is_obj(mechs) && !layout.module_meta.empty())) {
            btk::core::JsonMutDoc ndoc;
            yyjson_mut_val* nroot = yyjson_mut_obj(ndoc.get());
            yyjson_mut_doc_set_root(ndoc.get(), nroot);
            yyjson_mut_obj_add_int(ndoc.get(), nroot, "schema_version", 1);
            yyjson_mut_obj_add_val(ndoc.get(), nroot, "mechanisms", yyjson_val_mut_copy(ndoc.get(), mechs));
            write_checked(out_dir / "native_dynamics.json", ndoc.dump(true) + "\n");
        }
    }
    if (!props_res.props_json.empty()) {
        write_checked(out_dir / "props.json", props_res.props_json + "\n");
    }
    if (!props_res.gltf_anchors_json.empty()) {
        write_checked(out_dir / "gltf_anchors.json", props_res.gltf_anchors_json + "\n");
    }
    if (layout.has_branch_roles ||
        btk::core::json_bool(eff_route, "routes_witness").value_or(false) ||
        !prox.hazards.empty()) {
        write_checked(out_dir / "routes_witness.json", compile_routes_witness_json(layout, prox) + "\n");
    }
    if (use_native_scenery) {
        detail::check_exported_scenery(
            layout, out_dir, manifest_doc.root(),
            geom.part_floor_solids, geom.part_rail_segments);
    }
    write_checked(out_dir / "route.json", expanded_json + "\n");
    btk::core::record_project_build(out_dir, expanded_json, layout.warnings, has_native_elements);

    return BuildRouteResult{0, manifest_path, std::move(layout.warnings), layout.sectors.size(), obj_count};
}

BuildRouteResult build_route_file(
    const std::filesystem::path& route_json_path,
    const std::filesystem::path& out_dir,
    const BuildRouteOptions& opts) {
    std::ifstream in(route_json_path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot open route file: " + route_json_path.string());
    std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    auto doc = btk::core::JsonDoc::parse(text);
    BuildRouteOptions eff_opts = opts;
    if (!eff_opts.route_dir.has_value() && route_json_path.has_parent_path()) {
        eff_opts.route_dir = route_json_path.parent_path();
    }
    if (btk::core::json_str(doc.root(), "format") == "btk.scene.v1") {
        return detail::build_scene(doc.root(), std::filesystem::absolute(route_json_path),
                                   btk::core::sha256_text(text), out_dir, eff_opts);
    }
    return build_route_doc(doc.root(), out_dir, eff_opts);
}

} // namespace btk::route
