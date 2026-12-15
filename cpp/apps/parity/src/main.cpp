#include "btk/autoplay/ballistics.hpp"
#include "btk/autoplay/guide.hpp"
#include "btk/autoplay/modules.hpp"
#include "btk/autoplay/pool.hpp"
#include "btk/autoplay/regions.hpp"
#include "btk/autoplay/solve.hpp"
#include "btk/autoplay/space.hpp"
#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/nmo.hpp"
#include "btk/core/version.hpp"
#include "btk/extract/scene.hpp"
#include "btk/game/catalog.hpp"
#include "btk/game/death_zone_timing.hpp"
#include "btk/runtime/control.hpp"

#include <chrono>

#include <cstdlib>
#include <iostream>
#include <string_view>

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "usage: btk-parity <list-assets | dump-asset <path> | "
                     "death-zone <boxes> <thick> <drop> | penalty <act> <part> <ball> | "
                     "nmo-inspect <nmo_exe> <level_nmo>>\n";
        return 2;
    }
    const std::string_view cmd = argv[1];
    try {
        if (cmd == "list-assets") {
            for (const auto& asset : btk::core::embedded_assets()) {
                std::cout << asset.logical_path << "\t" << asset.size << "\n";
            }
            return 0;
        }
        if (cmd == "dump-asset" && argc >= 3) {
            auto bytes = btk::core::load_asset_bytes(argv[2]);
            if (!bytes.has_value()) {
                std::cerr << "asset not found: " << argv[2] << "\n";
                return 1;
            }
            std::cout.write(
                reinterpret_cast<const char*>(bytes->data()),
                static_cast<std::streamsize>(bytes->size()));
            return 0;
        }
        if (cmd == "death-zone" && argc >= 5) {
            btk::game::DeathSlabEvalParams p;
            p.box_count = std::stoi(argv[2]);
            p.slab_thickness = std::stod(argv[3]);
            p.drop_height = std::stod(argv[4]);
            auto b = btk::game::evaluate_death_slab_timing(p);
            btk::core::JsonMutDoc doc;
            yyjson_mut_val* root = yyjson_mut_obj(doc.get());
            yyjson_mut_doc_set_root(doc.get(), root);
            yyjson_mut_obj_add_int(doc.get(), root, "revisit_frames", b.revisit_frames);
            yyjson_mut_obj_add_real(doc.get(), root, "entry_vy", b.entry_vy);
            yyjson_mut_obj_add_real(doc.get(), root, "exit_vy", b.exit_vy);
            yyjson_mut_obj_add_real(doc.get(), root, "dwell_frames", b.dwell_frames);
            yyjson_mut_obj_add_real(doc.get(), root, "min_required_thickness", b.min_required_thickness);
            yyjson_mut_obj_add_bool(doc.get(), root, "passes", b.passes);
            std::cout << doc.dump() << "\n";
            return 0;
        }
        if (cmd == "penalty" && argc >= 5) {
            double c = btk::game::mechanism_step_penalty(argv[2], argv[3], argv[4]);
            std::cout << c << "\n";
            return 0;
        }
        if (cmd == "nmo-inspect" && argc >= 4) {
            btk::core::Nmo nmo{std::string(argv[2])};
            const std::filesystem::path level_path(argv[3]);
            auto objs = nmo.object_list(level_path);
            auto grps = nmo.groups(level_path);
            auto geom = nmo.extract_scene_geometry(level_path);

            btk::core::JsonMutDoc doc;
            yyjson_mut_val* root = yyjson_mut_obj(doc.get());
            yyjson_mut_doc_set_root(doc.get(), root);
            yyjson_mut_obj_add_bool(doc.get(), root, "native", nmo.native_available());
            yyjson_mut_obj_add_uint(doc.get(), root, "object_count", objs.size());
            yyjson_mut_obj_add_uint(doc.get(), root, "group_count", grps.size());
            yyjson_mut_obj_add_uint(
                doc.get(), root, "scene_entities", geom.has_value() ? geom->entities.size() : 0);
            yyjson_mut_obj_add_uint(
                doc.get(), root, "scene_triangles", geom.has_value() ? geom->triangle_count() : 0);
            yyjson_mut_obj_add_uint(
                doc.get(), root, "scene_materials",
                geom.has_value() ? geom->material_names_by_id.size() : 0);
            std::cout << doc.dump() << "\n";
            return 0;
        }
        if (cmd == "scene-load" && argc >= 4) {
            btk::core::Nmo nmo{std::string(argv[2])};
            const std::filesystem::path level_path(argv[3]);
            auto scene = btk::extract::load_scene(level_path, nmo, true);
            auto lobjs = btk::extract::level_objects(level_path, nmo);
            std::size_t total_tris = 0;
            std::size_t visible_objs = 0;
            for (const auto& s : scene) {
                total_tris += s.triangle_count();
                if (s.visible) ++visible_objs;
            }
            btk::core::JsonMutDoc doc;
            yyjson_mut_val* root = yyjson_mut_obj(doc.get());
            yyjson_mut_doc_set_root(doc.get(), root);
            yyjson_mut_obj_add_uint(doc.get(), root, "scene_objects", scene.size());
            yyjson_mut_obj_add_uint(doc.get(), root, "visible_objects", visible_objs);
            yyjson_mut_obj_add_uint(doc.get(), root, "total_triangles", total_tris);
            yyjson_mut_obj_add_uint(doc.get(), root, "level_3d_objects", lobjs.size());
            std::cout << doc.dump() << "\n";
            return 0;
        }
        if (cmd == "state-key" && argc >= 3) {
            auto st = btk::runtime::read_state(argv[2]);
            auto nbk = st.non_ball_bodies_key();
            std::cout << (nbk.has_value() ? std::string(*nbk) : std::string("NONE")) << "\n";
            return 0;
        }
        if (cmd == "ground-stats" && argc >= 4) {
            btk::core::Nmo nmo{std::string(argv[2])};
            const std::filesystem::path level_path(argv[3]);
            auto scene = btk::extract::load_scene(level_path, nmo, true);
            const auto t0 = std::chrono::steady_clock::now();
            auto terrain = btk::autoplay::build_ground(scene);
            const auto t1 = std::chrono::steady_clock::now();
            const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

            double height_sum = 0.0;
            for (double h : terrain.layers.values) height_sum += h;
            btk::core::JsonMutDoc doc;
            yyjson_mut_val* root = yyjson_mut_obj(doc.get());
            yyjson_mut_doc_set_root(doc.get(), root);
            yyjson_mut_obj_add_uint(doc.get(), root, "cells", terrain.cell_count());
            yyjson_mut_obj_add_uint(doc.get(), root, "nodes", terrain.total_nodes());
            yyjson_mut_obj_add_uint(doc.get(), root, "rails", terrain.rails.size());
            yyjson_mut_obj_add_uint(doc.get(), root, "marks", terrain.marks.size());
            yyjson_mut_obj_add_real(doc.get(), root, "height_sum", height_sum);
            yyjson_mut_obj_add_real(doc.get(), root, "build_ms", ms);
            std::cout << doc.dump() << "\n";
            return 0;
        }
        if (cmd == "ground-dump" && argc >= 4) {
            btk::core::Nmo nmo{std::string(argv[2])};
            const std::filesystem::path level_path(argv[3]);
            auto scene = btk::extract::load_scene(level_path, nmo, true);
            auto terrain = btk::autoplay::build_ground(scene);
            for (std::size_t col = 0; col < terrain.layers.cell_count(); ++col) {
                auto c = btk::autoplay::unpack_cell(terrain.layers.cell_keys[col]);
                std::cout << c.i << " " << c.j;
                for (double h : terrain.layers.col_values(col)) std::cout << " " << h;
                std::cout << "\n";
            }
            return 0;
        }
        if (cmd == "modules-inspect" && argc >= 5) {
            btk::core::Nmo nmo{std::string(argv[2])};
            const std::filesystem::path game_path(argv[3]);
            const std::filesystem::path level_path(argv[4]);
            auto pl = btk::autoplay::placed_modules(level_path, nmo);
            auto gp = btk::autoplay::ground_parts(level_path, game_path, nmo);
            auto ff = btk::autoplay::fan_fields(level_path, game_path, nmo);
            auto pu = btk::autoplay::module_pushers(level_path, nmo);
            auto bs = btk::autoplay::bridge_switches(level_path, nmo);
            auto sa = btk::autoplay::stack_axes(level_path, nmo);
            std::size_t gp_tris = 0;
            for (const auto& p : gp) gp_tris += p.triangle_count();

            btk::core::JsonMutDoc doc;
            yyjson_mut_val* root = yyjson_mut_obj(doc.get());
            yyjson_mut_doc_set_root(doc.get(), root);
            yyjson_mut_obj_add_uint(doc.get(), root, "placed", pl.size());
            yyjson_mut_obj_add_uint(doc.get(), root, "ground_parts", gp.size());
            yyjson_mut_obj_add_uint(doc.get(), root, "ground_part_triangles", gp_tris);
            yyjson_mut_obj_add_uint(doc.get(), root, "fan_fields", ff.size());
            yyjson_mut_obj_add_uint(doc.get(), root, "pushers", pu.size());
            yyjson_mut_obj_add_uint(doc.get(), root, "bridge_switches", bs.size());
            yyjson_mut_obj_add_uint(doc.get(), root, "stack_axes", sa.size());
            std::cout << doc.dump() << "\n";
            return 0;
        }
        if (cmd == "guide-stats" && argc >= 5) {
            btk::core::Nmo nmo{std::string(argv[2])};
            const std::filesystem::path game_path(argv[3]);
            const std::filesystem::path level_path(argv[4]);
            auto scene = btk::extract::load_scene(level_path, nmo, true);
            auto parts = btk::autoplay::ground_parts(level_path, game_path, nmo);
            auto fans = btk::autoplay::fan_fields(level_path, game_path, nmo);

            const auto t0 = std::chrono::steady_clock::now();
            auto terrain = btk::autoplay::build_ground(scene, parts);
            const auto t1 = std::chrono::steady_clock::now();

            std::map<std::string, btk::core::Vec3d> trafos;
            std::vector<std::string> goals;
            btk::core::Vec3d start_at{};
            bool has_start = false;
            for (const auto& [name, at] : terrain.marks) {
                if (name.starts_with("P_Trafo_")) trafos[name] = at;
                if (name.starts_with("PC_TwoFlames") || name.starts_with("PC_CheckPoints")) goals.push_back(name);
                if (name.starts_with("PS_FourFlames")) { start_at = at; has_start = true; }
            }
            std::sort(goals.begin(), goals.end());
            for (const auto& [name, _] : terrain.marks) {
                if (name.starts_with("PE_Balloon")) { goals.push_back(name); break; }
            }

            auto ways = std::make_shared<btk::autoplay::Ways>(
                btk::autoplay::Ways::build(terrain, fans, trafos));
            const auto t2 = std::chrono::steady_clock::now();

            double rem_first = -1.0;
            int breaks_first = -1;
            double settle_ms = 0.0;
            if (has_start && !goals.empty()) {
                btk::autoplay::Guide guide(ways, terrain.marks[goals[0]]);
                const auto ts0 = std::chrono::steady_clock::now();
                guide.start_from({start_at.x, start_at.y + 2.0, start_at.z}, "Wood");
                const auto ts1 = std::chrono::steady_clock::now();
                settle_ms = std::chrono::duration<double, std::milli>(ts1 - ts0).count();
                auto bc = guide.break_count({start_at.x, start_at.y + 2.0, start_at.z}, "Wood", false);
                rem_first = bc.cost;
                breaks_first = bc.breaks;
            }

            const auto tr0 = std::chrono::steady_clock::now();
            auto rr = btk::autoplay::compute_rolling_regions(*ways);
            const auto tr1 = std::chrono::steady_clock::now();

            std::size_t back_edges = 0, lift_edges = 0;
            for (const auto& b : ways->back) back_edges += b.size();
            for (const auto& l : ways->lifts) lift_edges += l.size();

            btk::core::JsonMutDoc doc;
            yyjson_mut_val* root = yyjson_mut_obj(doc.get());
            yyjson_mut_doc_set_root(doc.get(), root);
            yyjson_mut_obj_add_uint(doc.get(), root, "nodes", ways->num_nodes());
            yyjson_mut_obj_add_uint(doc.get(), root, "back_edges", back_edges);
            yyjson_mut_obj_add_uint(doc.get(), root, "flights", ways->flights.size());
            yyjson_mut_obj_add_uint(doc.get(), root, "lift_edges", lift_edges);
            yyjson_mut_obj_add_uint(doc.get(), root, "wood_regions", rr.regions[btk::autoplay::kBallWood].size());
            yyjson_mut_obj_add_real(doc.get(), root, "sector1_rem", rem_first);
            yyjson_mut_obj_add_int(doc.get(), root, "sector1_breaks", breaks_first);
            yyjson_mut_obj_add_real(doc.get(), root, "ground_ms",
                std::chrono::duration<double, std::milli>(t1 - t0).count());
            yyjson_mut_obj_add_real(doc.get(), root, "ways_ms",
                std::chrono::duration<double, std::milli>(t2 - t1).count());
            yyjson_mut_obj_add_real(doc.get(), root, "settle_ms", settle_ms);
            yyjson_mut_obj_add_real(doc.get(), root, "regions_ms",
                std::chrono::duration<double, std::milli>(tr1 - tr0).count());
            std::cout << doc.dump() << "\n";
            return 0;
        }
        if (cmd == "pool-smoke" && argc >= 5) {
            btk::core::Nmo nmo{std::string(argv[2])};
            const std::filesystem::path game_path(argv[3]);
            const std::filesystem::path level_path(argv[4]);
            const auto work = std::filesystem::temp_directory_path() / "btk-pool-smoke";
            std::filesystem::create_directories(work);

            const auto t0 = std::chrono::steady_clock::now();
            auto root_sim = btk::autoplay::PoolSim::start(nmo, game_path, level_path, work, 1, "Wood", 4);
            const auto t1 = std::chrono::steady_clock::now();
            const auto start_state = root_sim->state();

            auto children = root_sim->fork_and_submit_many({"step 30 1", "step 30 2", "step 30 4", "step 30 8"});
            std::vector<btk::runtime::State> child_states(4);
            int remaining = 4;
            while (remaining > 0) {
                auto done = root_sim->pool()->wait_sims(children);
                for (const auto& r : done) {
                    if (r.error.has_value()) throw std::runtime_error("child failed: " + *r.error);
                    for (std::size_t i = 0; i < children.size(); ++i) {
                        if (children[i] == r.sim) {
                            child_states[i] = r.sim->receive();
                            --remaining;
                            break;
                        }
                    }
                }
            }
            const auto t2 = std::chrono::steady_clock::now();
            root_sim->pool()->close_many(children);
            root_sim->close();

            // Independent frame-0 replay of child 0 ("step 30 1")
            auto rep = btk::runtime::replay_control_commands(nmo, game_path, level_path, {"step 30 1"}, 1, "Wood");
            const double pos_diff = btk::core::v_dist(child_states[0].at, rep.final_state.at);

            btk::core::JsonMutDoc doc;
            yyjson_mut_val* root = yyjson_mut_obj(doc.get());
            yyjson_mut_doc_set_root(doc.get(), root);
            yyjson_mut_obj_add_int(doc.get(), root, "start_frame", start_state.frame);
            yyjson_mut_obj_add_str(doc.get(), root, "start_ball", start_state.ball.c_str());
            yyjson_mut_obj_add_int(doc.get(), root, "child0_frame", child_states[0].frame);
            yyjson_mut_obj_add_real(doc.get(), root, "replay_pos_diff", pos_diff);
            yyjson_mut_obj_add_bool(doc.get(), root, "early_stop_supported",
                btk::runtime::supports_steer_early_stop(nmo));
            yyjson_mut_obj_add_real(doc.get(), root, "start_ms",
                std::chrono::duration<double, std::milli>(t1 - t0).count());
            yyjson_mut_obj_add_real(doc.get(), root, "batch4_ms",
                std::chrono::duration<double, std::milli>(t2 - t1).count());
            std::cout << doc.dump() << "\n";
            return 0;
        }
        if (cmd == "solve" && argc >= 5) {
            btk::autoplay::SolverConfig cfg;
            cfg.nmo = btk::core::Nmo{std::string(argv[2])};
            cfg.game = std::filesystem::path(argv[3]);
            cfg.level_nmo = std::filesystem::path(argv[4]);
            cfg.work = std::filesystem::temp_directory_path() / "btk-cpp-solve";
            std::filesystem::create_directories(cfg.work);
            cfg.workers = (argc >= 6) ? std::stoi(argv[5]) : 4;
            cfg.log = [](const std::string& msg) { std::cerr << msg << "\n"; };

            btk::autoplay::SolveOptions opts;
            opts.tries = (argc >= 7) ? std::stoi(argv[6]) : 20000;
            opts.race = (argc >= 8) ? (std::string_view(argv[7]) != "0") : false;
            opts.shorten = (argc >= 9) ? (std::string_view(argv[8]) != "0") : false;
            opts.sure = false;

            const auto t0 = std::chrono::steady_clock::now();
            btk::autoplay::Solver solver(std::move(cfg));
            auto sol = solver.solve(opts);
            const auto t1 = std::chrono::steady_clock::now();

            // Independent frame-0 replay verification
            auto rep_state = solver.replay(sol);
            const bool replay_ok = sol.matches_replay(rep_state);
            const auto t2 = std::chrono::steady_clock::now();

            btk::core::JsonMutDoc doc;
            yyjson_mut_val* root = yyjson_mut_obj(doc.get());
            yyjson_mut_doc_set_root(doc.get(), root);
            yyjson_mut_obj_add_bool(doc.get(), root, "finished", sol.finished);
            yyjson_mut_obj_add_int(doc.get(), root, "frame", sol.frame);
            yyjson_mut_obj_add_int(doc.get(), root, "legs", static_cast<int64_t>(sol.legs.size()));
            yyjson_mut_obj_add_int(doc.get(), root, "missed", static_cast<int64_t>(sol.missed.size()));
            yyjson_mut_obj_add_int(doc.get(), root, "commands", static_cast<int64_t>(sol.commands().size()));
            yyjson_mut_obj_add_bool(doc.get(), root, "replay_ok", replay_ok);
            yyjson_mut_obj_add_int(doc.get(), root, "replay_deaths", rep_state.deaths);
            yyjson_mut_obj_add_real(doc.get(), root, "solve_ms",
                std::chrono::duration<double, std::milli>(t1 - t0).count());
            yyjson_mut_obj_add_real(doc.get(), root, "replay_ms",
                std::chrono::duration<double, std::milli>(t2 - t1).count());
            std::cout << doc.dump() << "\n";
            return (sol.finished && replay_ok) ? 0 : 1;
        }
    } catch (const std::exception& ex) {
        std::cerr << "error: " << ex.what() << "\n";
        return 1;
    }
    std::cerr << "unknown parity command: " << cmd << "\n";
    return 2;
}
