#include "btk/runtime/harness.hpp"
#include "btk/verify/specialized.hpp"
#include "btk/verify/topology.hpp"
#include <sstream>
#include <iomanip>
#include "cli_common.hpp"

#include "btk/autoplay/level_analysis.hpp"
#include "btk/autoplay/regions.hpp"
#include "btk/autoplay/solve.hpp"
#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/process.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/check.hpp"
#include "btk/extract/elements.hpp"
#include "btk/extract/materials.hpp"
#include "btk/extract/motion.hpp"
#include "btk/extract/release.hpp"
#include "btk/extract/scene.hpp"
#include "btk/extract/summary.hpp"
#include "btk/extract/surfaces.hpp"
#include "btk/extract/unpack.hpp"
#include "btk/plan/returns.hpp"
#include "btk/rooms/compile.hpp"
#include "btk/route/layout.hpp"
#include "btk/route/progression.hpp"
#include "btk/route/schema.hpp"
#include "btk/route/specs.hpp"
#include "btk/verify/camera_occlusion.hpp"
#include "btk/verify/compare.hpp"
#include "btk/verify/geometry.hpp"
#include "btk/verify/suites.hpp"
#include "btk/verify/gaps.hpp"
#include "btk/verify/traces.hpp"
#include "btk/view/preview.hpp"
#include "btk/view/render.hpp"
#include "btk/view/web3d.hpp"

#include <algorithm>
#include <random>
#include <cctype>
#include "btk/view/canvas.hpp"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace btk::cli {

namespace {

// Generate starter projects at creation time, like the Python new command.
std::string starter_route(bool room) {
    btk::core::JsonMutDoc doc;
    auto* d = doc.get();
    auto* root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_str(d, root, "$schema", "./.btk/route.schema.json");
    yyjson_mut_obj_add_int(d, root, "schema_version", 1);
    auto* start = yyjson_mut_obj_add_obj(d, root, "start");
    yyjson_mut_obj_add_real(d, start, "x", 0);
    yyjson_mut_obj_add_real(d, start, "z", 0);
    yyjson_mut_obj_add_str(d, start, "heading", "+x");
    auto* sectors = yyjson_mut_obj_add_arr(d, root, "sectors");
    auto road = [&](yyjson_mut_val* sector, int length, bool railings) {
        auto* piece = yyjson_mut_arr_add_obj(d, sector);
        yyjson_mut_obj_add_int(d, piece, "road", length);
        if (railings) yyjson_mut_obj_add_str(d, piece, "railings", "both");
    };
    auto* first = yyjson_mut_arr_add_arr(d, sectors);
    if (!room) {
        road(first, 25, true);
        road(yyjson_mut_arr_add_arr(d, sectors), 25, true);
        return doc.dump(false);
    }
    road(first, 10, false);

    auto* piece = yyjson_mut_arr_add_obj(d, first);
    yyjson_mut_obj_add_str(d, piece, "id", "vault_room");
    auto* vault = yyjson_mut_obj_add_obj(d, piece, "room");
    yyjson_mut_obj_add_real(d, vault, "tile_size", 7.5);
    yyjson_mut_obj_add_str(d, vault, "entry_tile", "t0");
    yyjson_mut_obj_add_str(d, vault, "exit_tile", "t2");
    auto* tiles = yyjson_mut_obj_add_arr(d, vault, "tiles");
    auto tile = [&](const char* id, int x, int z) {
        auto* t = yyjson_mut_arr_add_obj(d, tiles);
        yyjson_mut_obj_add_str(d, t, "id", id);
        yyjson_mut_obj_add_int(d, t, "gx", x);
        yyjson_mut_obj_add_int(d, t, "gz", z);
    };
    tile("t0", 0, 0);
    tile("t1", 1, 0);
    tile("t2", 2, 0);
    tile("t3", 1, 1);
    tile("t4", 1, -1);
    tile("t5", 1, -2);
    auto* links = yyjson_mut_obj_add_arr(d, vault, "links");
    auto link = [&](const char* u, const char* v, const char* dir, const char* kind) {
        auto* edge = yyjson_mut_arr_add_obj(d, links);
        yyjson_mut_obj_add_str(d, edge, "u", u);
        yyjson_mut_obj_add_str(d, edge, "v", v);
        yyjson_mut_obj_add_str(d, edge, "dir", dir);
        yyjson_mut_obj_add_str(d, edge, "kind", kind);
    };
    link("t0", "t1", "+x", "open");
    link("t1", "t2", "+x", "open");
    link("t4", "t1", "+z", "open");
    link("t1", "t3", "+z", "push_opening");
    link("t5", "t4", "+z", "open");
    auto* stop = yyjson_mut_arr_add_obj(d, yyjson_mut_obj_add_arr(d, vault, "stoppers"));
    yyjson_mut_obj_add_str(d, stop, "id", "stop_n");
    yyjson_mut_obj_add_str(d, stop, "tile", "t1");
    yyjson_mut_obj_add_str(d, stop, "side", "+z");
    auto* box = yyjson_mut_arr_add_obj(d, yyjson_mut_obj_add_arr(d, vault, "boxes"));
    yyjson_mut_obj_add_str(d, box, "id", "box_01");
    yyjson_mut_obj_add_str(d, box, "tile", "t4");
    road(first, 10, false);
    road(yyjson_mut_arr_add_arr(d, sectors), 25, true);
    return doc.dump(false);
}

std::string safe_pack_stem(std::string_view name, std::string_view fallback) {
    std::string stem;
    stem.reserve(name.size());
    bool last_sep = false;
    for (unsigned char ch : name) {
        const bool bad = ch < 0x20 || ch == '<' || ch == '>' || ch == ':' ||
            ch == '"' || ch == '/' || ch == '\\' || ch == '|' || ch == '?' || ch == '*';
        if (bad) {
            if (!stem.empty() && !last_sep) {
                stem.push_back('_');
                last_sep = true;
            }
        } else {
            stem.push_back(static_cast<char>(ch));
            last_sep = false;
        }
    }
    while (!stem.empty() && (stem.back() == ' ' || stem.back() == '.' || stem.back() == '_')) {
        stem.pop_back();
    }
    while (!stem.empty() && (stem.front() == ' ' || stem.front() == '.' || stem.front() == '_')) {
        stem.erase(stem.begin());
    }
    if (stem.empty() || stem == "." || stem == "..") {
        return fallback.empty() ? std::string("level") : std::string(fallback);
    }
    return stem;
}

void stage_native_dynamics(const std::filesystem::path& src_dir, const std::filesystem::path& dst_dir) {
    const auto nd_path = src_dir / "native_dynamics.json";
    if (!std::filesystem::is_regular_file(nd_path)) return;
    auto nd = btk::core::JsonDoc::parse_file(nd_path);
    auto copy_rel = [&](std::string_view rel_sv) {
        if (rel_sv.empty()) return;
        std::filesystem::path rel(rel_sv);
        if (rel.is_absolute()) return;
        const auto src = src_dir / rel;
        if (!std::filesystem::is_regular_file(src)) {
            throw std::runtime_error("missing native dynamics dependency: " + src.string());
        }
        const auto dst = dst_dir / rel;
        if (dst.has_parent_path()) std::filesystem::create_directories(dst.parent_path());
        std::filesystem::copy_file(src, dst, std::filesystem::copy_options::overwrite_existing);
    };
    if (yyjson_val* files = yyjson_obj_get(nd.root(), "files")) {
        if (yyjson_is_obj(files)) {
            std::size_t i = 0, m = 0;
            yyjson_val* k = nullptr;
            yyjson_val* v = nullptr;
            yyjson_obj_foreach(files, i, m, k, v) {
                (void)v;
                copy_rel(std::string_view(yyjson_get_str(k), yyjson_get_len(k)));
            }
        } else if (yyjson_is_arr(files)) {
            std::size_t i = 0, m = 0;
            yyjson_val* v = nullptr;
            yyjson_arr_foreach(files, i, m, v) {
                if (yyjson_is_str(v)) {
                    copy_rel(std::string_view(yyjson_get_str(v), yyjson_get_len(v)));
                }
            }
        }
    }
}

// The run host searches its writable directory before the retail asset tree.
std::filesystem::path prepare_playback(core::Nmo& nmo, const std::filesystem::path& game,
                                       const std::filesystem::path& saves) {
    std::filesystem::create_directories(saves);
    const auto stage = [&](const char* name) {
        const auto script = saves.parent_path() / name;
        write_text_file(script, core::load_asset_text("verify/" + script.filename().string()).value());
        return script;
    };
    const auto transform = [&](const std::filesystem::path& script, const std::filesystem::path& source) {
        nmo.run({"script", "run", script.string(), source.string(), "-o", (saves / source.filename()).string()});
    };
    const auto entities = game / "3D Entities";
    const auto events = stage("PlaybackEvents.lua");
    transform(events, game / "base.cmo");
    transform(events, entities / "Gameplay.nmo");
    transform(stage("LevelLoader.lua"), entities / "Levelinit.nmo");
    transform(stage("LifeParticles.lua"), entities / "PH" / "P_Extra_Life.nmo");
    return stage("Playback.lua");
}

} // namespace

int cmd_new(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--force", "--json"});
    const std::filesystem::path raw_dir = args.positionals.empty()
        ? std::filesystem::current_path()
        : std::filesystem::path(args.positionals[0]);
    const std::filesystem::path dir = std::filesystem::absolute(raw_dir).lexically_normal();
    std::filesystem::path dir_clean = dir;
    while (!dir_clean.empty() && dir_clean.filename().empty() && dir_clean.has_parent_path() && dir_clean != dir_clean.parent_path()) {
        dir_clean = dir_clean.parent_path();
    }
    const std::string tmpl = args.get_or("--template", "route");
    const std::string default_name = dir_clean.filename().empty() ? "MyLevel" : dir_clean.filename().string();
    const std::string name = args.get_or("--name", default_name);
    const bool force = args.has_flag("--force");

    if (tmpl != "route" && tmpl != "graph" && tmpl != "room") throw std::invalid_argument("unknown project template");
    if (name.empty() || name == "." || name == "..") throw std::invalid_argument("invalid project name");
    if (!force && (std::filesystem::exists(dir / "pipeline.json") ||
                   std::filesystem::exists(dir / (tmpl == "graph" ? "level_graph.json" : "route.json"))))
        throw std::invalid_argument("project already exists, use --force to overwrite");
    std::filesystem::create_directories(dir / ".btk");
    auto write_safe = [&](const std::filesystem::path& p, std::string_view content) {
        if (std::filesystem::exists(p) && !force) {
            throw std::runtime_error("file already exists (pass --force to overwrite): " + p.string());
        }
        write_text_file(p, content);
    };

    write_text_file(dir / ".btk" / "route.schema.json", btk::route::build_route_schema_json(true) + "\n");
    if (!std::filesystem::exists(dir / ".gitignore")) {
        write_text_file(dir / ".gitignore", "out/\n.btk/\n");
    }

    const bool graph = tmpl == "graph";
    const auto source = graph ? "level_graph.json" : "route.json";
    const auto spec = graph ? btk::core::load_asset_text("templates/graph.json").value() : starter_route(tmpl == "room");
    auto named = [&](std::string_view text) {
        auto doc = btk::core::JsonDoc::parse(text);
        btk::core::JsonMutDoc out;
        auto* root = yyjson_val_mut_copy(out.get(), doc.root());
        yyjson_mut_doc_set_root(out.get(), root);
        yyjson_mut_obj_add_strcpy(out.get(), root, "name", name.c_str());
        return out;
    };
    auto project = named(R"({"out":"build","pack":{},"verify":{"strict":false},"camera":{"step":2.5,"pov_top":2},"preview":{"out":"preview","iso_4way":false}})");
    auto* spec_root = yyjson_mut_doc_get_root(project.get());
    yyjson_mut_obj_add_strcpy(project.get(), spec_root, graph ? "graph" : "route", source);
    const std::string pack_stem = safe_pack_stem(name, default_name);
    yyjson_mut_obj_add_strcpy(project.get(), yyjson_mut_obj_get(spec_root, "pack"), "out", (pack_stem + ".nmo").c_str());
    if (auto elements = args.get("--elements"))
        yyjson_mut_obj_add_strcpy(project.get(), spec_root, "elements", elements->c_str());
    write_safe(dir / source, named(spec).dump(true) + "\n");
    write_safe(dir / "pipeline.json", project.dump(true) + "\n");

    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc result;
        auto* root = yyjson_mut_obj(result.get());
        yyjson_mut_doc_set_root(result.get(), root);
        yyjson_mut_obj_add_strcpy(result.get(), root, "dir", dir.string().c_str());
        yyjson_mut_obj_add_strcpy(result.get(), root, "template", tmpl.c_str());
        yyjson_mut_obj_add_strcpy(result.get(), root, "name", name.c_str());
        std::cout << result.dump() << "\n";
    } else {
        std::cout << "Created " << tmpl << " project '" << name << "' in " << dir.string() << "\n";
    }
    return 0;
}

int cmd_unpack(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--overwrite", "--allow-unsupported", "--verify-roundtrip", "--json"}, {{"-o", "--out"}});
    const std::string spec = args.require_positional(0, "level");
    const std::filesystem::path out_dir = args.require_value("--out");
    const auto game = resolve_game(args);
    auto nmo = resolve_nmo(args);
    const auto resolved = resolve_level(spec, game);

    btk::extract::UnpackOptions opts;
    opts.overwrite = args.has_flag("--overwrite");
    opts.allow_unsupported = args.has_flag("--allow-unsupported");
    const auto res = btk::extract::unpack_level(resolved.path, out_dir, nmo, opts);

    const bool verify_rt = args.has_flag("--verify-roundtrip");
    bool roundtrip_ok = true;
    if (verify_rt) {
        const auto tmp_nmo = out_dir / "_roundtrip.nmo";
        btk::core::PackReleaseOptions popts;
        popts.compress = args.get_int("--compress", 9);
        btk::core::pack_project_release(out_dir, tmp_nmo, nmo, popts);
        const auto cmp = btk::verify::compare_nmo_files(nmo, resolved.path, tmp_nmo);
        roundtrip_ok = cmp.identical;
        std::error_code ec;
        std::filesystem::remove(tmp_nmo, ec);
    }

    if (args.has_flag("--json")) {
        auto parsed = btk::core::JsonDoc::parse(res.to_json(false));
        btk::core::JsonMutDoc jdoc;
        yyjson_mut_val* root = yyjson_val_mut_copy(jdoc.get(), parsed.root());
        yyjson_mut_doc_set_root(jdoc.get(), root);
        if (verify_rt) {
            yyjson_mut_val* rt = yyjson_mut_obj_add_obj(jdoc.get(), root, "roundtrip");
            yyjson_mut_obj_add_bool(jdoc.get(), rt, "checked", true);
            yyjson_mut_obj_add_bool(jdoc.get(), rt, "identical", roundtrip_ok);
        }
        std::cout << jdoc.dump(true) << "\n";
    } else {
        std::cout << "Unpacked " << resolved.path.filename().string() << " -> " << res.out_dir.string()
                  << " (" << res.counts.objects << " objects, " << res.counts.meshes
                  << " meshes, " << (res.counts.textures_embedded + res.counts.textures_external)
                  << " textures)";
        if (verify_rt) std::cout << " [roundtrip=" << (roundtrip_ok ? "identical" : "differs") << "]";
        std::cout << "\n";
    }
    return roundtrip_ok ? 0 : 1;
}

int cmd_audit(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const std::filesystem::path src = args.require_positional(0, "source");
    const bool logic = src.extension() == ".json" && std::filesystem::is_regular_file(src);
    if (args.has_value("--min-crossings") && !args.has_value("--gap-trace"))
        throw std::invalid_argument("--min-crossings requires --gap-trace");
    if (logic && args.has_value("--gap-trace")) throw std::invalid_argument("gap trace requires a scene");
    const auto snapshot = std::filesystem::is_regular_file(src / "scene_checks.json")
        ? src / "scene_checks.json" : src / "route.json";
    auto path = args.get_or("--route", (logic ? src : snapshot).string());
    auto route = args.has_value("--route") || std::filesystem::is_regular_file(path)
        ? btk::core::JsonDoc::parse_file(path) : btk::core::JsonDoc::parse("{}");
    if (!yyjson_is_obj(route.root())) throw std::invalid_argument("Expected a route JSON object");
    btk::core::JsonMutDoc result;
    auto d = result.get();
    auto root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    bool failed = false;
    bool review = false;
    auto add = [&](const char* key, const auto& report) {
        auto part = btk::core::JsonDoc::parse(report.to_json());
        yyjson_mut_obj_add_val(d, root, key, yyjson_val_mut_copy(d, part.root()));
        if (report.status == "review") review = true;
        else if (report.status != "passed") failed = true;
    };
    if (auto prog = yyjson_obj_get(route.root(), "progression")) {
        auto sectors = yyjson_obj_get(route.root(), "sectors");
        std::optional<int> count;
        if (yyjson_is_arr(sectors)) count = static_cast<int>(yyjson_arr_size(sectors));
        add("progression", btk::route::analyze_progression(prog, count));
    } else if (logic) throw std::invalid_argument("Logic-only check requires route.progression");
    if (!logic) {
        auto scene = btk::extract::load_scene(src, resolve_nmo(args), true);
        if (auto file = args.get("--gap-trace")) {
            std::vector<btk::verify::DeclaredGap> declared_gaps;
            if (auto* sc = yyjson_obj_get(route.root(), "surface_checks")) {
                if (auto* gaps = yyjson_obj_get(sc, "gaps"); gaps && yyjson_is_arr(gaps)) {
                    std::size_t gi = 0, gn = 0;
                    yyjson_val* gv = nullptr;
                    auto vec3 = [](yyjson_val* v) -> std::optional<btk::core::Vec3d> {
                        if (!v || !yyjson_is_arr(v) || yyjson_arr_size(v) != 3) return std::nullopt;
                        for (std::size_t k = 0; k < 3; ++k)
                            if (!yyjson_is_num(yyjson_arr_get(v, k))) return std::nullopt;
                        return btk::core::Vec3d{
                            yyjson_get_num(yyjson_arr_get(v, 0)),
                            yyjson_get_num(yyjson_arr_get(v, 1)),
                            yyjson_get_num(yyjson_arr_get(v, 2)),
                        };
                    };
                    yyjson_arr_foreach(gaps, gi, gn, gv) {
                        auto id = btk::core::json_str(gv, "id");
                        auto st = vec3(yyjson_obj_get(gv, "start"));
                        auto en = vec3(yyjson_obj_get(gv, "end"));
                        if (!id || id->empty() || !st || !en) continue;
                        declared_gaps.push_back({
                            std::string(*id),
                            std::string(btk::core::json_str(gv, "object").value_or("")),
                            *st,
                            *en,
                            btk::core::json_num(gv, "width").value_or(5.0),
                        });
                    }
                }
            }
            add("floor_gaps", btk::verify::inspect_floor_gaps(scene, btk::verify::read_trace_csv(*file),
                                                             args.get_int("--min-crossings", 0), declared_gaps));
        }
        add("surfaces", btk::extract::inspect_surfaces(scene, yyjson_obj_get(route.root(), "surface_checks"),
                                                       yyjson_obj_get(route.root(), "props")));
    }
    std::cout << result.dump(YYJSON_WRITE_PRETTY) << "\n";
    return failed ? 1 : review ? 3 : 0;
}

int cmd_trace(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const std::filesystem::path src = args.require_positional(0, "source");
    btk::verify::PacingOptions opts;
    if (auto cmp = args.get("--compare")) opts.compare_csv = *cmp;
    if (auto h = args.get("--html")) opts.html_out = *h;
    if (args.has_value("--alternative")) {
        if (!std::filesystem::is_directory(src) || !args.has_value("--beats"))
            throw std::invalid_argument("--alternative requires a run directory and --beats");
        opts.solutions.push_back(src);
        for (auto &dir : args.get_all("--alternative")) opts.solutions.emplace_back(dir);
    }
    if (auto beats = args.get("--beats")) opts.beats = *beats;
    for (auto &ref : args.get_all("--reference")) opts.references.emplace_back(ref);
    opts.cell_size = args.get_double("--cell-size", 10);
    if (auto areas = args.get("--areas")) opts.areas = btk::verify::read_trace_areas(*areas);
    opts.minimum_seconds = args.get_double("--minimum", 4.0);
    opts.frame_ms = args.get_double("--frame-ms", 16.667);
    opts.tolerance = args.get_double("--tolerance", 0.1);

    const std::filesystem::path csv = std::filesystem::is_directory(src) ? (src / "steer.csv") : src;
    if (opts.compare_csv && std::filesystem::is_directory(*opts.compare_csv)) *opts.compare_csv /= "steer.csv";
    opts.bodies = args.get_all("--body");
    if (!opts.bodies.empty() && (!opts.html_out || !std::filesystem::is_directory(src)))
        throw std::invalid_argument("--body requires a run directory with motion.csv and --html");
    if (std::filesystem::is_directory(src) && std::filesystem::exists(src / "result.json")) {
        auto res = btk::core::JsonDoc::parse_file(src / "result.json");
        if (auto camera = args.get("--camera"); camera && std::filesystem::is_regular_file(*camera)) {
            auto sha = btk::core::json_str(res.root(), "map_sha256");
            if (sha && *sha != btk::core::sha256_file(*camera)) throw std::invalid_argument("Trace and level SHA-256 differ");
        }
        size_t i,n;
        yyjson_val* signal;
        yyjson_arr_foreach(yyjson_obj_get(res.root(), "signals"), i, n, signal) {
            auto frame = yyjson_arr_get(signal,0), name = yyjson_arr_get(signal,1);
            if (yyjson_is_int(frame) && yyjson_is_str(name))
                opts.events.emplace_back(static_cast<int>(yyjson_get_int(frame)), yyjson_get_str(name));
        }
        std::sort(opts.events.begin(),opts.events.end());
    }
    if (auto path = args.get("--camera")) {
        const double step = args.get_double("--step",2.5);
        if (!(step > 0)) throw std::invalid_argument("camera sample spacing must be positive");
        auto scene = btk::extract::load_scene(*path, resolve_nmo(args), true);
        const auto rows = btk::verify::read_trace_csv(csv);
        std::vector<btk::verify::TrackCameraSample> samples;
        double distance = 0;
        int chain = 0;
        auto contiguous = [&](size_t i) {
            return i && i < rows.size() && rows[i].frame == rows[i-1].frame + 1 &&
                rows[i].object_name == rows[i-1].object_name && btk::core::v_dist(rows[i].pos,rows[i-1].pos) <= 10;
        };
        for (size_t i=0;i<rows.size();++i) {
            auto p = rows[i].pos;
            if (!contiguous(i)) ++chain;
            else {
                distance += btk::core::v_dist(p,rows[i-1].pos);
                if (distance < step && contiguous(i+1)) continue;
            }
            distance = 0;
            btk::verify::TrackCameraSample sample;
            sample.position = {p.x,p.y-2,p.z};
            sample.frame = rows[i].frame;
            sample.label = "frame "+std::to_string(rows[i].frame);
            sample.chain_id = "trace-"+std::to_string(chain);
            if (contiguous(i+1)) {
                auto next = rows[i+1].pos;
                auto len = std::hypot(next.x-p.x,next.z-p.z);
                if (len>1e-6) {
                    sample.heading = btk::core::Vec2d{(next.x-p.x)/len,(next.z-p.z)/len};
                    sample.slope = (next.y-p.y)/len;
                }
            }
            samples.push_back(sample);
        }
        btk::verify::CameraOcclusion4WayOptions camera_opts;
        camera_opts.frame_ms = opts.frame_ms;
        for (const auto& a : opts.areas) {
            for (const auto& r : rows) {
                auto p = r.pos;
                if (p.x >= a.low.x && p.x <= a.high.x && p.y >= a.low.y && p.y <= a.high.y &&
                    p.z >= a.low.z && p.z <= a.high.z) {
                    camera_opts.destinations.push_back({a.name, p, r.frame});
                    break;
                }
            }
        }
        auto camera = btk::verify::analyze_camera_occlusion_4way(scene,samples,camera_opts);
        opts.camera_json = camera.to_json(false);
    }
    const auto rep = btk::verify::inspect_trace(csv, opts);
    if (args.has_flag("--json")) {
        std::cout << rep.to_json(true) << "\n";
    } else {
        std::cout << "Trace " << csv.string() << ": " << rep.samples << " samples, "
                  << rep.seconds << " s, distance=" << rep.continuous_distance
                  << " u, spans=" << rep.spans.size() << "\n";
        for (const auto& sp : rep.spans) {
            std::cout << "  " << sp.kind << " frames " << sp.start_frame << ".." << sp.end_frame
                      << " (" << sp.seconds << " s)\n";
        }
    }
    return 0;
}

int cmd_connect(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"}, {{"-o", "--out"}});
    const std::filesystem::path route_path = args.require_positional(0, "route");
    const std::string from_nm = args.require_value("--from");
    const std::string to_nm = args.require_value("--to");
    const std::string edge_id = args.require_value("--id");
    const std::filesystem::path out_path = args.get_or("--out", "");
    if (!out_path.empty() && std::filesystem::exists(out_path)) {
        throw std::runtime_error("refusing to overwrite existing output route: " + out_path.string());
    }
    auto source = btk::core::JsonDoc::parse_file(route_path);
    const auto res = btk::plan::plan_return(
        source.root(), from_nm, to_nm, edge_id,
        args.get("--side"), args.get("--target-side"),
        args.get_int("--max-expansions", 1200));
    if (!out_path.empty()) write_text_file(out_path, res.updated_route_json + "\n");
    btk::core::JsonMutDoc doc;
    auto* d = doc.get();
    auto* root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d,root);
    const auto& preview = res.preview;
    yyjson_mut_obj_add_str(d, root, "id", preview.edge_id.c_str());
    yyjson_mut_obj_add_str(d, root, "source", preview.source.c_str());
    yyjson_mut_obj_add_str(d, root, "target", preview.target.c_str());
    yyjson_mut_obj_add_str(d, root, "side", preview.side.c_str());
    yyjson_mut_obj_add_str(d, root, "target_side", preview.target_side.c_str());
    auto* points = yyjson_mut_obj_add_arr(d, root, "points");
    for (auto p : preview.points) {
        auto* xyz = yyjson_mut_arr(d);
        for (double v : {p.x,p.y,p.z}) yyjson_mut_arr_add_real(d,xyz,v);
        yyjson_mut_arr_append(points,xyz);
    }
    yyjson_mut_obj_add_int(d,root,"expanded",preview.expanded);
    yyjson_mut_obj_add_real(d,root,"length",preview.length);
    yyjson_mut_obj_add_str(d,root,"warning","Bidirectional road. Test for shortcuts in both directions before release.");
    if (!out_path.empty() && args.has_flag("--json"))
        yyjson_mut_obj_add_strcpy(d,root,"out",out_path.string().c_str());
    std::cout << doc.dump(false) << '\n';
    return 0;
}

int cmd_pieces(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--open", "--json"});
    const auto& cat = btk::route::PieceCatalog::instance();
    if (auto gdir = args.get("--gallery"); gdir.has_value()) {
        return build_gallery(args,*gdir);
    }

    if (!args.positionals.empty()) {
        const std::string& nm = args.positionals[0];
        if (const auto* spec = cat.get(nm)) {
            if (args.has_flag("--json")) {
                btk::core::JsonMutDoc jdoc;
                yyjson_mut_val* r = yyjson_mut_obj(jdoc.get());
                yyjson_mut_doc_set_root(jdoc.get(), r);
                yyjson_mut_obj_add_strcpy(jdoc.get(), r, "kind", spec->kind.c_str());
                yyjson_mut_obj_add_strcpy(jdoc.get(), r, "category", spec->category.c_str());
                yyjson_mut_obj_add_bool(jdoc.get(), r, "snappable", spec->snappable);
                yyjson_mut_obj_add_bool(jdoc.get(), r, "arbitrary_heading", spec->arbitrary_heading);
                std::cout << jdoc.dump(true) << "\n";
            } else {
                std::cout << spec->kind << " [" << spec->category << "]\n";
            }
            return 0;
        }
        if (auto gtxt = btk::core::load_asset_text("route/piece_guide.json"); gtxt.has_value()) {
            auto gdoc = btk::core::JsonDoc::parse(*gtxt);
            if (yyjson_val* entries = yyjson_obj_get(gdoc.root(), "entries"); entries && yyjson_is_arr(entries)) {
                auto lower = [](std::string_view s) {
                    std::string o(s);
                    for (char& c : o) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
                    return o;
                };
                const std::string q = lower(nm);
                std::size_t ei = 0, em = 0;
                yyjson_val* ent = nullptr;
                yyjson_arr_foreach(entries, ei, em, ent) {
                    const std::string id(btk::core::json_str(ent, "id").value_or(""));
                    const std::string title(btk::core::json_str(ent, "title").value_or(""));
                    const std::string stripped = id.rfind("module:", 0) == 0 ? id.substr(7) : id;
                    if (lower(id) == q || lower(stripped) == q || lower(title) == q) {
                        if (args.has_flag("--json")) {
                            btk::core::JsonMutDoc jdoc;
                            yyjson_mut_doc_set_root(jdoc.get(), yyjson_val_mut_copy(jdoc.get(), ent));
                            std::cout << jdoc.dump(true) << "\n";
                        } else {
                            std::cout << title << " (" << id << "): "
                                      << btk::core::json_str(ent, "summary").value_or("") << "\n";
                        }
                        return 0;
                    }
                }
            }
        }
        throw std::runtime_error("unknown piece kind: " + nm);
    }

    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
        yyjson_mut_doc_set_root(doc.get(), arr);
        for (const auto& k : cat.all_kinds()) yyjson_mut_arr_add_strcpy(doc.get(), arr, k.c_str());
        std::cout << doc.dump(YYJSON_WRITE_PRETTY) << "\n";
    } else {
        for (const auto& k : cat.all_kinds()) {
            const auto* spec = cat.get(k);
            std::cout << "  " << k << "\t(" << (spec ? spec->category : "") << ")\n";
        }
    }
    return 0;
}

int cmd_textures(const std::vector<std::string>& raw) {
    namespace fs = std::filesystem;
    auto args = parse_args(raw, {"--json"}, {{"-o", "--out"}});
    const auto game = resolve_game(args);
    auto nmo = resolve_nmo(args);
    const auto level = resolve_level(args.require_positional(0, "level"), game).path;
    const auto texs = btk::extract::level_textures(level, nmo, game);
    btk::core::JsonMutDoc doc;
    auto d = doc.get();
    const bool json = args.has_flag("--json");
    struct Workspace {
        fs::path dir;
        explicit Workspace(const fs::path& parent)
            : dir(parent / (".btk-textures-" + std::to_string(std::random_device{}()))) {
            fs::create_directories(parent);
            if (!fs::create_directory(dir)) throw std::runtime_error("Temporary directory already exists");
        }
        ~Workspace() {
            std::error_code ec;
            fs::remove_all(dir, ec);
        }
    };

    if (args.has_value("--set")) {
        const fs::path out = args.require_value("--out");
        if (fs::exists(out) && fs::equivalent(out, level))
            throw std::invalid_argument("output must differ from the level read");
        std::map<std::string, std::string> images;
        for (const auto& item : args.get_all("--set")) {
            const auto sep = item.find('=');
            if (!sep || sep == std::string::npos || sep + 1 == item.size())
                throw std::invalid_argument("--set takes NAME=IMAGE");
            images[item.substr(0, sep)] = item.substr(sep + 1);
        }
        for (const auto& [name, image] : images) {
            if (std::none_of(texs.begin(), texs.end(), [&](const auto& t){ return t.name == name; }))
                throw std::invalid_argument("no texture named " + name);
            if (!fs::is_regular_file(image)) throw std::invalid_argument("missing image " + image);
        }
        auto root = yyjson_mut_obj(d);
        yyjson_mut_doc_set_root(d, root);
        yyjson_mut_obj_add_strcpy(d, root, "out", out.string().c_str());
        auto replaced = yyjson_mut_obj_add_arr(d, root, "replaced");
        Workspace work(fs::absolute(out).parent_path());
        auto current = level;
        for (const auto& [name, image] : images) {
            const auto next = work.dir / (current == work.dir / "a.nmo" ? "b.nmo" : "a.nmo");
            nmo.run({"texture", "replace", "--name", name, "--file", image, current.string(), "-o", next.string()});
            if (current != level) fs::remove(current);
            current = next;
            yyjson_mut_arr_add_strcpy(d, replaced, name.c_str());
        }
        nmo.run({"validate", "all", current.string()});
        fs::rename(current, out);
        nmo.invalidate(out);
        if (json) std::cout << doc.dump(YYJSON_WRITE_PRETTY) << "\n";
        else std::cout << "wrote " << out.string() << " with " << images.size() << " textures replaced\n";
        return 0;
    }

    auto result = yyjson_mut_arr(d);
    yyjson_mut_doc_set_root(d, result);
    const auto export_dir = args.get("--export");
    std::map<std::string, fs::path> external;
    auto lower = [](std::string name) {
        for (auto& c : name) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        return name;
    };
    if (export_dir) {
        fs::create_directories(*export_dir);
        if (game && fs::is_directory(*game / "Textures"))
            for (const auto& file : fs::directory_iterator(*game / "Textures"))
                external[lower(file.path().filename().string())] = file.path();
    }
    for (const auto& t : texs) {
        auto entry = yyjson_mut_obj(d);
        yyjson_mut_arr_append(result, entry);
        yyjson_mut_obj_add_strcpy(d, entry, "name", t.name.c_str());
        if (!export_dir) {
            yyjson_mut_obj_add_uint(d, entry, "id", t.id);
            yyjson_mut_obj_add_bool(d, entry, "embedded", t.embedded);
            yyjson_mut_obj_add_int(d, entry, "width", t.width);
            yyjson_mut_obj_add_int(d, entry, "height", t.height);
            if (t.file) yyjson_mut_obj_add_strcpy(d, entry, "file", t.file->c_str());
            else yyjson_mut_obj_add_null(d, entry, "file");
            if (t.in_game) yyjson_mut_obj_add_bool(d, entry, "in_game", *t.in_game);
            else yyjson_mut_obj_add_null(d, entry, "in_game");
            if (!json) std::cout << "  " << t.name << " (" << t.width << "x" << t.height << ")\n";
            continue;
        }
        if (t.name.empty() || t.name.find_first_of("/\\") != std::string::npos)
            throw std::invalid_argument("invalid texture filename: " + t.name);
        const auto target = fs::path(*export_dir) / (t.name + ".png");
        Workspace work(*export_dir);
        fs::path png;
        std::string source;
        if (t.embedded) {
            nmo.run({"texture", "extract", "--out-dir", work.dir.string(), "--id",
                     std::to_string(t.id), "--format", "png", level.string()});
            for (const auto& item : fs::directory_iterator(work.dir))
                if (item.path().extension() == ".png") { png = item.path(); break; }
            source = "file";
        } else if (t.file) {
            auto name = *t.file;
            std::replace(name.begin(), name.end(), '\\', '/');
            auto it = external.find(lower(fs::path(name).filename().string()));
            if (it != external.end()) {
                source = it->second.string();
                png = work.dir / "export.png";
                btk::view::Canvas::read_png(it->second).write_png(png);
            }
        }
        if (png.empty()) yyjson_mut_obj_add_null(d, entry, "png");
        else {
            fs::rename(png, target);
            yyjson_mut_obj_add_strcpy(d, entry, "png", target.string().c_str());
        }
        if (source.empty()) yyjson_mut_obj_add_null(d, entry, "from");
        else yyjson_mut_obj_add_strcpy(d, entry, "from", source.c_str());
        if (!json) std::cout << t.name << ": " << (png.empty() ? "not found" : target.string()) << "\n";
    }
    if (json) std::cout << doc.dump(YYJSON_WRITE_PRETTY) << "\n";
    return 0;
}

int cmd_edit(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"}, {{"-o", "--out"}});
    const std::string spec = args.require_positional(0, "level");
    const std::filesystem::path out_nmo = args.require_value("--out");
    const auto game = resolve_game(args);
    auto nmo = resolve_nmo(args);
    const auto resolved = resolve_level(spec, game);
    if (std::filesystem::weakly_canonical(resolved.path) == std::filesystem::weakly_canonical(out_nmo)) {
        throw std::runtime_error("edit output path must differ from input level");
    }

    const auto before = btk::extract::summarize_level(resolved.path, nmo, game);
    if (out_nmo.has_parent_path()) std::filesystem::create_directories(out_nmo.parent_path());
    const auto staging = out_nmo.string() + ".partial";
    struct Cleanup {
        std::string path;
        ~Cleanup() {
            std::error_code ec;
            std::filesystem::remove(path, ec);
            std::filesystem::remove(path + ".next", ec);
        }
    };
    if (std::filesystem::exists(staging) || std::filesystem::exists(staging + ".next"))
        throw std::runtime_error("edit staging path already in use");
    Cleanup cleanup{staging};
    std::filesystem::copy_file(resolved.path, staging, std::filesystem::copy_options::overwrite_existing);

    auto run_edit_step = [&](std::vector<std::string> cmd) {
        const auto next = out_nmo.string() + ".partial.next";
        cmd.push_back("-o");
        cmd.push_back(next);
        cmd.push_back(staging);
        const auto proc = btk::core::run_process(cmd);
        if (proc.exit_code != 0) throw std::runtime_error("edit step failed: " + proc.stderr_text);
        std::filesystem::rename(next, staging);
        nmo.invalidate(staging);
    };

    btk::core::JsonMutDoc report;
    auto* root = yyjson_mut_obj(report.get());
    yyjson_mut_doc_set_root(report.get(), root);
    yyjson_mut_obj_add_strcpy(report.get(), root, "out", out_nmo.string().c_str());
    auto* done = yyjson_mut_arr(report.get());
    yyjson_mut_obj_add_val(report.get(), root, "done", done);
    for (const auto& [op, value] : args.ordered_values) {
        if (op != "--rename" && op != "--move" && op != "--sector" && op != "--delete") continue;
        const auto eq = value.find('=');
        if (op != "--delete" && (eq == 0 || eq == std::string::npos || eq + 1 == value.size()))
            throw std::invalid_argument(op + " requires NAME=VALUE");
        const auto name = op == "--delete" ? value : value.substr(0, eq);
        const auto arg = op == "--delete" ? "" : value.substr(eq + 1);
        std::string id;
        for (const auto& obj : nmo.object_list(staging)) {
            if (name.starts_with("#") ? name != "#" + std::to_string(obj.id) : name != obj.name) continue;
            if (!id.empty()) throw std::invalid_argument("ambiguous object, use #ID: " + name);
            id = std::to_string(obj.id);
        }
        if (id.empty()) throw std::invalid_argument("no object: " + name);
        std::string desc;
        if (op == "--rename") {
            run_edit_step({nmo.executable(), "object", "rename", id, arg});
            desc = "renamed " + name + " to " + arg;
        } else if (op == "--delete") {
            run_edit_step({nmo.executable(), "object", "delete", id});
            desc = "deleted " + name;
        } else if (op == "--move") {
            std::istringstream coords(arg);
            double dx, dy, dz;
            char a, b;
            if (!(coords >> dx >> a >> dy >> b >> dz) || a != ',' || b != ',' || !(coords >> std::ws).eof() ||
                !std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz))
                throw std::invalid_argument("--move requires NAME=X,Y,Z");
            auto edoc = nmo.run_json({"entity", "show", "--id", id, staging});
            yyjson_val* data = yyjson_obj_get(edoc.root(), "data");
            yyjson_val* pos = data ? yyjson_obj_get(data, "position") : nullptr;
            if (!pos || !yyjson_is_arr(pos) || yyjson_arr_size(pos) < 3) {
                throw std::runtime_error("cannot read current position of entity: " + name);
            }
            const double nx = yyjson_get_num(yyjson_arr_get(pos, 0)) + dx;
            const double ny = yyjson_get_num(yyjson_arr_get(pos, 1)) + dy;
            const double nz = yyjson_get_num(yyjson_arr_get(pos, 2)) + dz;
            auto str = [](double v) { std::ostringstream os; os << std::setprecision(17) << v; return os.str(); };
            run_edit_step({nmo.executable(), "entity", "set-position", "--id", id, str(nx), str(ny), str(nz)});
            desc = "moved " + name + " by (" + arg + ") to (" + str(nx) + ", " + str(ny) + ", " + str(nz) + ")";
        } else {
            if (arg.find_first_not_of("0123456789") != std::string::npos || std::stoi(arg) < 1)
                throw std::invalid_argument("--sector requires NAME=N with positive N");
            const int number = std::stoi(arg);
            const auto target = std::string("Sector_") + (number < 10 ? "0" : "") + std::to_string(number);
            bool present = false;
            for (const auto& [group, members] : nmo.groups(staging)) {
                if (!group.starts_with("Sector_")) continue;
                if (std::none_of(members.begin(), members.end(), [&](auto& m) { return std::to_string(m.id) == id; })) continue;
                if (group == target) present = true;
                else run_edit_step({nmo.executable(), "group", "remove", "--name", group, id});
            }
            if (!present) run_edit_step({nmo.executable(), "group", "add", "--name", target, "--create", id});
            desc = "put " + name + " in sector " + std::to_string(number);
        }
        yyjson_mut_arr_add_strcpy(report.get(), done, desc.c_str());
    }
    if (!yyjson_mut_arr_size(done)) throw std::invalid_argument("no edits given");
    const auto after = btk::extract::summarize_level(staging, nmo, game);
    auto* problems = yyjson_mut_arr(report.get());
    yyjson_mut_obj_add_val(report.get(), root, "new_problems", problems);
    for (const auto& problem : after.problems) {
        if (std::find(before.problems.begin(), before.problems.end(), problem) == before.problems.end())
            yyjson_mut_arr_add_strcpy(report.get(), problems, problem.c_str());
    }
    std::filesystem::rename(staging, out_nmo);
    if (args.has_flag("--json")) std::cout << report.dump(true) << "\n";
    else std::cout << "Saved edited level -> " << out_nmo.string()
                   << " (objects: " << before.objects << " -> " << after.objects << ")\n";
    return 0;
}

int cmd_install(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const auto game = resolve_game(args);
    if (!game.has_value()) throw std::runtime_error("install requires --game DIR");

    auto report = [&](const char* key, const std::filesystem::path& path, const char* mode) {
        if (args.has_flag("--json")) {
            btk::core::JsonMutDoc doc;
            auto* root = yyjson_mut_obj(doc.get());
            yyjson_mut_doc_set_root(doc.get(), root);
            yyjson_mut_obj_add_strcpy(doc.get(), root, key, path.string().c_str());
            yyjson_mut_obj_add_strcpy(doc.get(), root, "mode", mode);
            std::cout << doc.dump() << "\n";
        } else std::cout << key << " " << path.string() << "\n";
    };
    if (args.has_value("--restore")) {
        const int slot = args.get_int("--restore", 0);
        if (slot < 1 || slot > 13 || args.has_value("--slot") || !args.positionals.empty())
            throw std::invalid_argument("expected --restore N for slot 1..13");
        char buf[64];
        std::snprintf(buf, sizeof(buf), "Level_%02d.NMO", slot);
        const auto target = *game / "3D Entities" / "Level" / buf;
        const auto orig = target.string() + ".orig";
        if (!std::filesystem::is_regular_file(orig)) {
            throw std::runtime_error("no .orig backup found for slot " + std::to_string(slot));
        }
        std::filesystem::rename(orig, target);
        report("restored", target, "slot");
        return 0;
    }

    std::filesystem::path src = args.require_positional(0, "level");
    if (std::filesystem::is_directory(src)) {
        auto doc = btk::core::JsonDoc::parse_file(src / "pipeline.json");
        auto* pack = yyjson_obj_get(doc.root(), "pack");
        if (!pack || yyjson_is_false(pack) || yyjson_is_null(pack)) throw std::invalid_argument("project has no pack stage");
        auto name = std::string(btk::core::json_str(doc.root(), "name").value_or("Level_01")) + ".nmo";
        src = src / std::string(btk::core::json_str(doc.root(), "out").value_or("out")) /
              std::string(btk::core::json_str(pack, "out").value_or(name));
    }
    if (!std::filesystem::is_regular_file(src)) throw std::invalid_argument("packed map not found");
    auto nmo = resolve_nmo(args);
    if (btk::core::run_process({nmo.executable(), "validate", "all", src.string()}).exit_code)
        throw std::invalid_argument("invalid packed map");
    if (args.has_value("--slot")) {
        const int slot = args.get_int("--slot", 0);
        if (slot < 1 || slot > 13) throw std::invalid_argument("--slot must be in 1..13");
        char buf[64];
        std::snprintf(buf, sizeof(buf), "Level_%02d.NMO", slot);
        const auto target = *game / "3D Entities" / "Level" / buf;
        const auto orig = target.string() + ".orig";
        if (std::filesystem::is_regular_file(target) && !std::filesystem::exists(orig)) {
            if (!std::getenv("BTK_ELEMENTS_DIR")) (void)btk::extract::cached_elements(*game, nmo);
            std::filesystem::copy_file(target, orig);
        }
        std::filesystem::copy_file(src, target, std::filesystem::copy_options::overwrite_existing);
        report("installed", target, "slot");
        return 0;
    }

    const auto maps_dir = *game / "ModLoader" / "Maps";
    std::filesystem::create_directories(maps_dir);
    const std::string map_name = args.get_or("--name", src.stem().string());
    if (map_name.empty() || std::filesystem::path(map_name).filename() != map_name)
        throw std::invalid_argument("expected a map name");
    const auto dst = maps_dir / (map_name.ends_with(".nmo") ? map_name : map_name + ".nmo");
    std::filesystem::copy_file(src, dst, std::filesystem::copy_options::overwrite_existing);
    report("installed", dst, "map");
    return 0;
}

int cmd_try(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const std::string spec = args.positionals.empty() ? "." : args.positionals[0];
    const auto game = resolve_game(args);
    if (!game.has_value()) throw std::runtime_error("try requires --game DIR");
    auto nmo = resolve_nmo(args);
    const auto work = std::filesystem::absolute(resolve_work_dir(args, "try"));
    if (args.has_value("--warmup") != args.has_value("--warmup-level") ||
        (args.has_value("--warmup") && !args.has_value("--tas"))) {
        throw std::invalid_argument("--warmup and --warmup-level require each other and --tas");
    }
    if (auto recording = args.get("--tas")) {
        const auto level = resolve_level(spec, game).official_level;
        if (!level || args.has_value("--sector"))
            throw std::invalid_argument("--tas requires an official level and starts at level load");
        const auto saves = work / "saves";
        const auto script = prepare_playback(nmo, *game, saves);
        const auto output = nmo.run({
            "behavior", "run", "--physics", "ivp", "--quiet",
            "--path", game->string(), "--write", saves.string(),
            "--frames", args.get_or("--frames", "2147483647"),
            "--lua", script.string(), (saves / "base.cmo").string(), "--",
            std::to_string(*level), *recording,
            args.get_or("--warmup-level", ""), args.get_or("--warmup", ""),
        });
        const auto summary = output.substr(0, output.find_first_of("\r\n"));
        const auto result = core::JsonDoc::parse(summary);
        const bool finished = core::json_bool(result.root(), "finished").value();
        if (args.has_flag("--json")) {
            std::cout << summary << "\n";
        } else {
            std::cout << "Level " << *level << (finished ? " finished" : " recording ended")
                      << " at frame " << core::json_int(result.root(), "frames").value() << "\n";
        }
        return finished ? 0 : 1;
    }
    std::filesystem::path src(spec);
    std::optional<int> official_level;
    if (std::filesystem::is_directory(src) &&
        !std::filesystem::is_regular_file(src / "manifest.json") &&
        std::filesystem::is_regular_file(src / "pipeline.json")) {
        auto pdoc = btk::core::JsonDoc::parse_file(src / "pipeline.json");
        const std::string out_rel(btk::core::json_str(pdoc.root(), "out").value_or("build"));
        const auto candidate_proj = src / out_rel / "project";
        const auto candidate_out = src / out_rel;
        if (std::filesystem::is_regular_file(candidate_proj / "manifest.json")) src = candidate_proj;
        else if (std::filesystem::is_regular_file(candidate_out / "manifest.json")) src = candidate_out;
        else throw std::invalid_argument("try requires a built project or packed map");
    } else {
        const auto resolved = resolve_level(spec, game);
        src = resolved.path;
        official_level = resolved.official_level;
    }
    if (std::filesystem::is_directory(src)) {
        if (!std::filesystem::is_regular_file(src / "manifest.json"))
            throw std::invalid_argument("try requires a built project or packed map");
        btk::extract::pack_release(src, work / "Level_01.NMO", nmo);
        for (const char* file : {"route_points.json", "route_sectors.json"})
            if (std::filesystem::is_regular_file(src / file))
                std::filesystem::copy_file(src / file, work / file, std::filesystem::copy_options::overwrite_existing);
        stage_native_dynamics(src, work);
    } else {
        std::filesystem::copy_file(src, work / "Level_01.NMO", std::filesystem::copy_options::overwrite_existing);
        if (!official_level.has_value() && src.has_parent_path()) {
            stage_native_dynamics(src.parent_path(), work);
        }
    }
    const auto res = btk::verify::run_headless_play(work, args.get_int("--frames", 36000), nmo, *game, args.get_int("--sector", 1));
    if (args.has_flag("--json")) {
        std::cout << res.to_json(true) << "\n";
    } else {
        std::cout << "Trial " << (res.finished_frame.has_value() ? "FINISHED" : "INCOMPLETE")
                  << " (falls=" << res.falls.size() << ", stalls=" << res.stalls.size() << ")\n";
    }
    return res.finished_frame.has_value() ? 0 : 1;
}

int cmd_harness(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const auto path = btk::runtime::ensure_harness(
        resolve_nmo(args), args.get_int("--sector", 1), args.get_or("--ball", "Wood"));
    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        auto* root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), root);
        yyjson_mut_obj_add_strcpy(doc.get(), root, "path", path.string().c_str());
        std::cout << doc.dump(true) << "\n";
    } else {
        std::cout << path.string() << "\n";
    }
    return 0;
}

int cmd_elements(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json", "--check"}, {{"-o", "--out"}});
    const auto game = resolve_game(args);
    if (!game.has_value()) throw std::runtime_error("elements requires --game DIR");
    const bool check = args.has_flag("--check");
    if (check && !args.has_value("--out")) throw std::runtime_error("--check requires --out DIR");
    const std::filesystem::path out_dir = args.has_value("--out")
        ? std::filesystem::path(*args.get("--out")) : btk::extract::cached_elements(*game, resolve_nmo(args));
    std::vector<std::string> stale;
    if (check) {
        stale = btk::extract::stale_resources(out_dir, *game);
    } else if (args.has_value("--out")) {
        auto nmo = resolve_nmo(args);
        btk::extract::RetailLevels retail(*game, nmo);
        btk::extract::export_elements(retail, out_dir);
    }
    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc jdoc;
        yyjson_mut_val* r = yyjson_mut_obj(jdoc.get());
        yyjson_mut_doc_set_root(jdoc.get(), r);
        auto ds = out_dir.string();
        yyjson_mut_obj_add_strcpy(jdoc.get(), r, "dir", ds.c_str());
        if (check) {
            auto* items = yyjson_mut_obj_add_arr(jdoc.get(), r, "stale");
            for (const auto& item : stale) yyjson_mut_arr_add_strcpy(jdoc.get(), items, item.c_str());
        }
        std::cout << jdoc.dump(true) << "\n";
    } else {
        for (const auto& item : stale) std::cerr << "Stale resource: " << item << "\n";
        std::cout << out_dir.string() << "\n";
    }
    return stale.empty() ? 0 : 1;
}

int cmd_materials(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const std::string spec = args.require_positional(0, "level");
    const auto game = resolve_game(args);
    auto nmo = resolve_nmo(args);
    const auto resolved = resolve_level(spec, game);
    std::vector<std::filesystem::path> levels{resolved.path};
    std::cout << btk::extract::extract_materials_json(levels, nmo, true) << "\n";
    return 0;
}

int cmd_resources(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    if (!args.positionals.empty() && std::filesystem::is_directory(args.positionals[0])) {
        const auto rep = btk::verify::check_resources(args.positionals[0], resolve_game(args));
        std::cout << rep.to_json(true) << "\n";
        return rep.status == "failed" ? 1 : 0;
    }
    std::cout << btk::core::load_asset_text("data/resource_catalog.json").value_or("{}") << "\n";
    return 0;
}

int cmd_motion_catalog(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const auto game = resolve_game(args);
    if (!game.has_value()) throw std::runtime_error("motion-catalog requires --game DIR");
    auto nmo = resolve_nmo(args);
    std::cout << btk::extract::measure_motions_json(*game, nmo, true) << "\n";
    return 0;
}

int cmd_play(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--mute", "--approach", "--self"});
    const std::string spec = args.require_positional(0, "level");
    if (args.has_flag("--self") && args.has_flag("--approach")) {
        throw std::invalid_argument("--approach cannot be combined with --self");
    }
    if (args.has_value("--shot-frame") && !args.has_value("--shot")) {
        throw std::invalid_argument("--shot-frame requires --shot");
    }
    const auto game = resolve_game(args);
    if (!game.has_value()) throw std::runtime_error("play requires --game DIR");
    auto nmo = resolve_nmo(args);
    const auto resolved = resolve_level(spec, game);
    const int sector = args.get_int("--sector", 1);
    const auto work = std::filesystem::absolute(resolve_work_dir(args, "play"));
    std::filesystem::create_directories(work);

    std::string ball = args.get_or(
        "--ball",
        resolved.official_level.has_value()
            ? btk::runtime::retail_start_ball(*resolved.official_level)
            : std::string("Wood"));
    if (std::filesystem::is_directory(resolved.path)) {
        if (std::filesystem::is_regular_file(resolved.path / "route_sectors.json") && !args.has_value("--ball")) {
            ball = btk::runtime::project_sector_ball(resolved.path, sector);
        }
        btk::extract::ReleasePackOptions popts;
        popts.check = false;
        btk::extract::pack_release(resolved.path, work / "Level_01.NMO", nmo, popts);
        if (std::filesystem::is_regular_file(resolved.path / "route_points.json")) {
            std::filesystem::copy_file(resolved.path / "route_points.json", work / "route_points.json",
                                       std::filesystem::copy_options::overwrite_existing);
        }
        stage_native_dynamics(resolved.path, work);
    } else {
        std::filesystem::copy_file(resolved.path, work / "Level_01.NMO",
                                   std::filesystem::copy_options::overwrite_existing);
        if (!resolved.official_level.has_value() && resolved.path.has_parent_path()) {
            stage_native_dynamics(resolved.path.parent_path(), work);
        }
    }

    const auto harness_cmo = btk::runtime::ensure_harness(nmo, sector, ball);
    std::vector<std::string> cmd = {
        nmo.executable(), "behavior", "run",
        "--window", "--physics", "ivp",
        "--delta", "16.667",
        "--write", work.string(),
        "--path", game->string(),
    };
    if (args.has_flag("--mute")) cmd.push_back("--mute");
    if (auto shot = args.get("--shot"); shot.has_value()) {
        const auto at_pos = shot->rfind('@');
        if (at_pos != std::string::npos && !args.has_value("--shot-frame")) {
            const auto file_part = shot->substr(0, at_pos);
            const auto frame_part = shot->substr(at_pos + 1);
            cmd.push_back("--shot");
            cmd.push_back(std::filesystem::absolute(file_part).string() + "@" + frame_part);
        } else {
            const int sf = args.get_int("--shot-frame", 4500);
            if (sf < 1) throw std::invalid_argument("--shot-frame must be positive");
            cmd.push_back("--shot");
            cmd.push_back(std::filesystem::absolute(*shot).string() + "@" + std::to_string(sf));
        }
    }
    if (!args.has_flag("--self")) {
        const auto route_points_path = work / "route_points.json";
        if (args.has_flag("--approach") && !std::filesystem::is_regular_file(route_points_path)) {
            throw std::invalid_argument("--approach requires route_points.json");
        }
        if (std::filesystem::is_regular_file(route_points_path)) {
            auto rdoc = btk::core::JsonDoc::parse_file(route_points_path);
            if (yyjson_is_arr(rdoc.root())) {
                std::vector<yyjson_val*> pts;
                std::size_t idx = 0, max_n = 0;
                yyjson_val* pt = nullptr;
                yyjson_arr_foreach(rdoc.root(), idx, max_n, pt) {
                    if (yyjson_is_arr(pt) && yyjson_arr_size(pt) >= 2) pts.push_back(pt);
                }
                if (args.has_flag("--approach")) {
                    if (!pts.empty()) pts.pop_back();
                    if (pts.empty()) {
                        throw std::invalid_argument("--approach requires at least two route points");
                    }
                }
                if (!pts.empty()) {
                    std::ostringstream ss;
                    for (std::size_t pi = 0; pi < pts.size(); ++pi) {
                        if (pi > 0) ss << ";";
                        yyjson_val* p = pts[pi];
                        const std::size_t ncols = yyjson_arr_size(p);
                        for (std::size_t ci = 0; ci < ncols; ++ci) {
                            if (ci > 0) ss << ",";
                            yyjson_val* col = yyjson_arr_get(p, ci);
                            if (yyjson_is_null(col)) {
                                // Empty column (e.g. X,Z,,precision)
                            } else if (yyjson_is_str(col)) {
                                ss << std::string_view(yyjson_get_str(col), yyjson_get_len(col));
                            } else if (yyjson_is_sint(col)) {
                                ss << yyjson_get_sint(col);
                            } else if (yyjson_is_uint(col)) {
                                ss << yyjson_get_uint(col);
                            } else if (yyjson_is_real(col)) {
                                std::ostringstream ns;
                                ns << std::setprecision(9) << yyjson_get_real(col);
                                ss << ns.str();
                            }
                        }
                    }
                    cmd.push_back("--steer-object");
                    cmd.push_back("Ball_Wood,Ball_Stone,Ball_Paper");
                    cmd.push_back("--steer");
                    cmd.push_back(ss.str() + "@" + std::to_string(btk::runtime::steer_from(sector)));
                }
            }
        }
    }
    cmd.push_back(harness_cmo.string());

    btk::core::ProcessOptions popts;
    popts.cwd = *game;
    popts.env_overrides = btk::runtime::harness_run_env(nmo);
    const auto proc = btk::core::run_process(cmd, popts);
    if (!proc.stderr_text.empty()) std::cerr << proc.stderr_text;
    return proc.exit_code;
}

int cmd_check_evidence(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const std::filesystem::path dir = args.positionals.empty()
        ? std::filesystem::current_path()
        : std::filesystem::path(args.positionals[0]);
    const auto insp = btk::core::inspect_project(dir);
    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        auto* d = doc.get();
        auto* root = yyjson_mut_obj(d);
        yyjson_mut_doc_set_root(d, root);
        yyjson_mut_obj_add_strcpy(d, root, "status", insp.status.c_str());
        yyjson_mut_obj_add_strcpy(d, root, "build_id", insp.build_id.c_str());
        yyjson_mut_obj_add_strcpy(d, root, "reason", insp.reason.c_str());
        yyjson_mut_obj_add_uint(d, root, "missing", insp.missing.size());
        yyjson_mut_obj_add_uint(d, root, "changed", insp.changed.size());
        auto* missing = yyjson_mut_obj_add_arr(d, root, "missing_files");
        auto* changed = yyjson_mut_obj_add_arr(d, root, "changed_files");
        for (const auto& item : insp.missing) yyjson_mut_arr_add_strcpy(d, missing, item.c_str());
        for (const auto& item : insp.changed) yyjson_mut_arr_add_strcpy(d, changed, item.c_str());
        std::cout << doc.dump(true) << "\n";
    } else {
        std::cout << "Evidence [" << insp.status << "]: missing=" << insp.missing.size()
                  << ", changed=" << insp.changed.size() << "\n";
        for (const auto& item : insp.missing) std::cout << "  missing " << item << "\n";
        for (const auto& item : insp.changed) std::cout << "  changed " << item << "\n";
    }
    return insp.status == "passed" ? 0 : 1;
}

int cmd_verify_tolerance(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"}, {{"-o", "--out"}});
    if (args.positionals.size() != 2) throw std::invalid_argument("verify-tolerance requires source and suite");
    auto game = resolve_game(args);
    if (!game) throw std::invalid_argument("verify-tolerance requires --game");
    auto out = std::filesystem::absolute(args.require_value("--out"));
    const bool passed = btk::verify::verify_tolerance(std::filesystem::absolute(args.positionals[0]),
        std::filesystem::absolute(args.positionals[1]), out, resolve_nmo(args),
        std::filesystem::absolute(*game), args.get("--experiment"));
    if (args.has_flag("--json")) std::cout << read_text_file(out / "tolerance.json");
    else std::cout << "report: " << (out / "tolerance.json").string() << "\n";
    return passed ? 0 : 1;
}

int cmd_topology(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--strict", "--json"});
    const auto src = std::filesystem::absolute(args.require_positional(0, "source"));
    auto nmo = resolve_nmo(args);
    const auto scene = btk::extract::load_scene(src, nmo, true);

    btk::verify::TopologyOptions opts;
    opts.cell_size = args.get_double("--cell-size", 10.0);
    opts.start_ball = args.get("--start-ball").value_or("Wood");
    if (auto game = resolve_game(args); game.has_value() && !std::filesystem::is_directory(src)) {
        try {
            opts.parts = btk::autoplay::ground_parts(src, *game, nmo, {}, true);
            opts.fans = btk::autoplay::fan_fields(src, *game, nmo);
        } catch (...) {
        }
    }
    if (auto bpath = args.get("--branches")) {
        auto bdoc = btk::core::JsonDoc::parse_file(*bpath);
        if (!yyjson_is_arr(bdoc.root())) throw std::invalid_argument("--branches must be a JSON array");
        std::size_t i = 0, n = 0;
        yyjson_val* item = nullptr;
        yyjson_arr_foreach(bdoc.root(), i, n, item) {
            auto id = btk::core::json_str(item, "id");
            auto* wps = yyjson_obj_get(item, "waypoints");
            if (!id || !wps || !yyjson_is_arr(wps))
                throw std::invalid_argument("each branch requires id and waypoints array");
            btk::verify::TopologyBranchSpec br;
            br.id = std::string(*id);
            if (auto b = btk::core::json_str(item, "ball")) br.required_ball = std::string(*b);
            if (auto r = btk::core::json_num(item, "radius")) br.radius = *r;
            std::size_t wi = 0, wn = 0;
            yyjson_val* wp = nullptr;
            yyjson_arr_foreach(wps, wi, wn, wp) {
                if (!yyjson_is_arr(wp) || yyjson_arr_size(wp) != 3)
                    throw std::invalid_argument("branch waypoint must be [x, y, z]");
                br.waypoints.push_back({yyjson_get_num(yyjson_arr_get(wp, 0)),
                                        yyjson_get_num(yyjson_arr_get(wp, 1)),
                                        yyjson_get_num(yyjson_arr_get(wp, 2))});
            }
            opts.branches.push_back(std::move(br));
        }
    }

    const auto topo = btk::verify::analyze_topology(scene, opts);
    bool ok = (topo.status == "passed");
    std::optional<std::string> space_json;
    std::optional<btk::verify::RevisitOcclusionReport> revisit_occ;

    if (auto tpath = args.get("--trace")) {
        const auto rows = btk::verify::read_trace_csv(*tpath);
        btk::verify::PacingOptions pace;
        pace.cell_size = opts.cell_size;
        if (auto apath = args.get("--areas")) {
            pace.areas = btk::verify::read_trace_areas(*apath);
            btk::verify::CameraOcclusion4WayOptions copts;
            copts.strict = args.has_flag("--strict");
            revisit_occ = btk::verify::analyze_revisit_occlusion(scene, rows, pace.areas, copts);
            if (revisit_occ->status == "failed" || (args.has_flag("--strict") && revisit_occ->status == "review")) {
                ok = false;
            }
        }
        space_json = btk::verify::analyze_space(rows, pace);
    }

    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        auto* d = doc.get();
        auto* root = yyjson_mut_obj(d);
        yyjson_mut_doc_set_root(d, root);
        auto tdoc = btk::core::JsonDoc::parse(topo.to_json(false));
        yyjson_mut_obj_add_val(d, root, "topology", yyjson_val_mut_copy(d, tdoc.root()));
        if (space_json) {
            auto sdoc = btk::core::JsonDoc::parse(*space_json);
            yyjson_mut_obj_add_val(d, root, "space", yyjson_val_mut_copy(d, sdoc.root()));
        }
        if (revisit_occ) {
            auto rdoc = btk::core::JsonDoc::parse(revisit_occ->to_json(false));
            yyjson_mut_obj_add_val(d, root, "revisit_occlusion", yyjson_val_mut_copy(d, rdoc.root()));
        }
        std::cout << doc.dump(true) << "\n";
    } else {
        std::cout << "topology: " << topo.status
                  << " (nodes=" << topo.nodes
                  << ", finish_reachable=" << (topo.finish_reachable ? "true" : "false")
                  << ", max_layers=" << topo.max_layers
                  << ", traps=" << topo.traps.size()
                  << ", drop_shortcuts=" << topo.drop_shortcuts.size() << ")\n";
        for (const auto& f : topo.findings) std::cout << "  finding: " << f << "\n";
        if (revisit_occ) {
            std::cout << "revisit_occlusion: " << revisit_occ->status
                      << " (visits=" << revisit_occ->visits_checked
                      << ", occluded=" << revisit_occ->occluded_visits << ")\n";
        }
    }
    return ok ? 0 : 1;
}

} // namespace btk::cli
