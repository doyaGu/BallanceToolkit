#include "btk/autoplay/pool.hpp"
#include "btk/verify/traces.hpp"
#include "btk/autoplay/solve.hpp"
#include "btk/core/project.hpp"
#include <chrono>
#include "btk/extract/elements.hpp"
#include "btk/verify/camera_occlusion.hpp"
#include "btk/view/preview.hpp"
#include "bounded.hpp"
#include "cli_common.hpp"

#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/extract/release.hpp"
#include "btk/extract/scene.hpp"
#include "btk/game/catalog.hpp"
#include "btk/plan/archetypes.hpp"
#include "btk/plan/compiler.hpp"
#include "btk/rooms/catalog.hpp"
#include "btk/rooms/compile.hpp"
#include "btk/rooms/solve.hpp"
#include "btk/route/layout.hpp"
#include "btk/route/progression.hpp"
#include "btk/route/journey.hpp"
#include "btk/route/schema.hpp"
#include "btk/route/specs.hpp"
#include "btk/verify/report.hpp"
#include "btk/verify/shadow_render.hpp"
#include "btk/verify/suites.hpp"
#include "btk/view/render.hpp"

#include <filesystem>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace btk::cli {

namespace {

void add_string_array(yyjson_mut_doc* doc, yyjson_mut_val* obj, const char* key, const std::vector<std::string>& items) {
    yyjson_mut_val* arr = yyjson_mut_arr(doc);
    for (const auto& s : items) {
        yyjson_mut_arr_add_strcpy(doc, arr, s.c_str());
    }
    yyjson_mut_obj_add_val(doc, obj, key, arr);
}

std::map<std::string, btk::view::CameraPovDirDetail> pov_details_for(
    const btk::verify::CameraHotspot& h) {
    std::map<std::string, btk::view::CameraPovDirDetail> details;
    for (const auto& dir : h.blocked) {
        btk::view::CameraPovDirDetail d;
        d.occluded_fraction = h.occluded_fraction > 0.0 ? h.occluded_fraction : 1.0;
        d.primary_occluder = h.primary_occluder;
        d.blocked = true;
        details[dir] = std::move(d);
    }
    return details;
}

} // namespace

int cmd_schema(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--compact"}, {{"-o", "--out"}});
    bool pretty = !args.has_flag("--compact");
    std::string schema = btk::route::build_route_schema_json(pretty);
    if (auto out = args.get("--out"); out.has_value()) {
        write_text_file(*out, schema + "\n");
        std::cout << "wrote schema to " << *out << " (" << schema.size() << " B)\n";
    } else {
        std::cout << schema << "\n";
    }
    return 0;
}

int cmd_catalog(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const std::string section = args.positionals.empty() ? "all" : args.positionals[0];
    const bool as_json = args.has_flag("--json");

    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);

    auto want = [&](std::string_view name) {
        return section == "all" || section == name;
    };

    if (want("pieces")) {
        const auto& pc = btk::route::PieceCatalog::instance();
        yyjson_mut_val* o = yyjson_mut_obj(doc.get());
        add_string_array(doc.get(), o, "kinds", pc.all_kinds());
        add_string_array(doc.get(), o, "categories", pc.categories());
        yyjson_mut_obj_add_val(doc.get(), root, "pieces", o);
    }
    if (want("rooms")) {
        const auto& rc = btk::rooms::RoomCatalog::instance();
        yyjson_mut_val* o = yyjson_mut_obj(doc.get());
        add_string_array(doc.get(), o, "link_kinds", rc.link_kinds());
        add_string_array(doc.get(), o, "chute_kinds", rc.chute_kinds());
        yyjson_mut_obj_add_val(doc.get(), root, "rooms", o);
    }
    if (want("plan")) {
        const auto& plc = btk::plan::PlanCatalog::instance();
        yyjson_mut_val* o = yyjson_mut_obj(doc.get());
        add_string_array(doc.get(), o, "node_kinds", plc.node_kinds());
        add_string_array(doc.get(), o, "edge_roles", plc.edge_roles());
        add_string_array(doc.get(), o, "edge_kinds", plc.edge_kinds());
        add_string_array(doc.get(), o, "branch_archetypes", plc.branch_archetype_names());
        auto id = btk::plan::planner_identity();
        yyjson_mut_obj_add_strcpy(doc.get(), o, "identity", id.c_str());
        yyjson_mut_obj_add_val(doc.get(), root, "plan", o);
    }
    if (want("calibration")) {
        auto cal = btk::core::JsonDoc::parse(btk::plan::load_calibration_json());
        yyjson_mut_val* copied = yyjson_val_mut_copy(doc.get(), cal.root());
        yyjson_mut_obj_add_val(doc.get(), root, "calibration", copied);
    }
    if (want("gltf")) {
        auto text = btk::core::load_asset_text("specs/gltf_rules.json");
        if (text.has_value()) {
            auto gd = btk::core::JsonDoc::parse(*text);
            yyjson_mut_obj_add_val(doc.get(), root, "gltf", yyjson_val_mut_copy(doc.get(), gd.root()));
        }
    }
    if (want("camera")) {
        const auto& gc = btk::game::catalog();
        yyjson_mut_val* o = yyjson_mut_obj(doc.get());
        for (const auto& [k, v] : gc.camera_directions) {
            yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
            yyjson_mut_arr_add_real(doc.get(), arr, v.x);
            yyjson_mut_arr_add_real(doc.get(), arr, v.y);
            yyjson_mut_arr_add_real(doc.get(), arr, v.z);
            yyjson_mut_obj_add(o, yyjson_mut_strcpy(doc.get(), k.c_str()), arr);
        }
        yyjson_mut_obj_add_val(doc.get(), root, "camera", o);
    }
    if (want("shadow_regression")) {
        const auto& gc = btk::game::catalog();
        yyjson_mut_val* o = yyjson_mut_obj(doc.get());
        for (const auto& [k, v] : gc.shadow_rules) {
            yyjson_mut_obj_add(o, yyjson_mut_strcpy(doc.get(), k.c_str()), yyjson_mut_real(doc.get(), v));
        }
        yyjson_mut_obj_add_val(doc.get(), root, "shadow_regression", o);
    }
    if (want("assets")) {
        yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
        for (const auto& a : btk::core::embedded_assets()) {
            yyjson_mut_val* item = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_strn(doc.get(), item, "path", a.logical_path.data(), a.logical_path.size());
            yyjson_mut_obj_add_uint(doc.get(), item, "size", a.size);
            yyjson_mut_arr_add_val(arr, item);
        }
        yyjson_mut_obj_add_val(doc.get(), root, "assets", arr);
    }

    if (as_json || section != "all") {
        std::cout << doc.dump(true) << "\n";
    } else {
        std::cout << "pieces: " << btk::route::PieceCatalog::instance().all_kinds().size() << " kinds\n";
        std::cout << "rooms: " << btk::rooms::RoomCatalog::instance().link_kinds().size() << " link kinds\n";
        std::cout << "plan: " << btk::plan::PlanCatalog::instance().node_kinds().size()
                  << " node kinds (" << btk::plan::planner_identity() << ")\n";
        std::cout << "elements: " << btk::game::catalog().element_kinds.size() << " element kinds\n";
        std::cout << "embedded_assets: " << btk::core::embedded_assets().size() << " assets\n";
    }
    return 0;
}

int cmd_plan(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"}, {{"-o", "--out"}});
    const std::filesystem::path graph_path = args.require_positional(0, "level_graph.json");
    const int max_exp = args.get_int("--max-expansions", 4000);
    auto res = btk::plan::plan_level_graph_file(graph_path, max_exp);

    auto out_path = args.get("--out");
    if (out_path.has_value()) {
        write_text_file(*out_path, res.route_json + "\n");
    }

    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), root);
        yyjson_mut_obj_add_strcpy(doc.get(), root, "graph_sha256", res.graph_sha256.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), root, "planner_id", res.planner_id.c_str());
        yyjson_mut_obj_add_int(doc.get(), root, "sectors", res.sectors);
        yyjson_mut_val* corr = yyjson_mut_arr(doc.get());
        for (const auto& [k, _] : res.corridors) {
            yyjson_mut_arr_add_strcpy(doc.get(), corr, k.c_str());
        }
        yyjson_mut_obj_add_val(doc.get(), root, "routed_corridors", corr);
        if (out_path.has_value()) {
            yyjson_mut_obj_add_strcpy(doc.get(), root, "out", out_path->c_str());
        }
        std::cout << doc.dump(true) << "\n";
    } else if (!out_path.has_value()) {
        std::cout << res.route_json << "\n";
    } else {
        std::cout << "planned " << res.sectors << " sector(s), graph="
                  << res.graph_sha256.substr(0, 12) << " -> " << *out_path << "\n";
    }
    return 0;
}

int cmd_build(const std::vector<std::string>& raw) {
    auto args = parse_args(
        raw,
        {"--json", "--incremental", "--strict", "--no-optimize", "--board", "--semantics-only"},
        {{"-o", "--out"}});
    const std::filesystem::path route_path = args.require_positional(0, "route.json");
    std::optional<btk::rooms::BoardSpec> board;
    if (args.has_flag("--board")) {
        if (args.has_flag("--incremental")) throw std::invalid_argument("--board does not support --incremental");
        auto source = btk::core::JsonDoc::parse_file(route_path);
        board = btk::rooms::parse_board_spec(source.root());
        if (board->tiles.empty()) throw std::invalid_argument("--board requires tiles");
        if (auto name = args.get("--name")) board->name = *name;
    }
    if (args.has_flag("--semantics-only")) {
        if (!board || args.has_value("--out") || args.has_value("--pack")) {
            throw std::invalid_argument("--semantics-only requires --board without --out or --pack");
        }
        std::cout << btk::rooms::derive_board_semantics_json(*board) << "\n";
        return 0;
    }
    const std::filesystem::path out_dir = args.require_value("--out");

    btk::route::BuildRouteOptions opts;
    opts.name = args.get_or("--name", out_dir.filename().empty() ? "Level" : out_dir.filename().string());
    if (auto elem = args.get("--elements"); elem.has_value()) {
        opts.elements_dir = std::filesystem::path(*elem);
    } else if (auto game = resolve_game(args)) {
        opts.elements_dir = btk::extract::cached_elements(*game, resolve_nmo(args));
    }
    opts.incremental = args.has_flag("--incremental");

    std::optional<std::size_t> packed_bytes;
    auto pack_out = args.get("--pack");
    auto pack = [&](const std::filesystem::path& project, const std::filesystem::path& output) {
        auto nmo = resolve_nmo(args);
        btk::extract::ReleasePackOptions options;
        options.compress = args.get_int("--compress", 9);
        options.strict = args.has_flag("--strict");
        options.optimize = !args.has_flag("--no-optimize");
        packed_bytes = btk::extract::pack_release(project, output, nmo, options).size_bytes;
    };
    if (pack_out) {
        opts.scene_package = *pack_out;
        opts.pack_scene = pack;
    }
    btk::route::BuildRouteResult res;
    std::optional<btk::rooms::CompileBoardResult> compiled;
    if (board) {
        compiled = btk::rooms::compile_board(*board, out_dir, opts.elements_dir);
        res.manifest_path = compiled->manifest_path;
        res.object_count = compiled->object_count;
        res.sector_count = board->checkpoints.size() + 1;
        res.warnings = compiled->warnings;
    } else {
        res = btk::route::build_route_file(route_path, out_dir, opts);
    }
    if (pack_out && !packed_bytes) pack(out_dir, *pack_out);

    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), root);
        auto mstr = res.manifest_path.string();
        auto ostr = std::filesystem::weakly_canonical(out_dir).string();
        yyjson_mut_obj_add_strcpy(doc.get(), root, "manifest", mstr.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), root, "out", ostr.c_str());
        yyjson_mut_obj_add_uint(doc.get(), root, "sectors", res.sector_count);
        yyjson_mut_obj_add_uint(doc.get(), root, "objects", res.object_count);
        yyjson_mut_obj_add_uint(doc.get(), root, "reused_meshes", res.reused_meshes);
        yyjson_mut_obj_add_uint(doc.get(), root, "rebuilt_meshes", res.rebuilt_meshes);
        add_string_array(doc.get(), root, "warnings", res.warnings);
        if (compiled) {
            yyjson_mut_obj_add_uint(doc.get(), root, "solids_checked", compiled->solids_checked);
            auto* approach = yyjson_mut_arr(doc.get());
            for (double pos : compiled->balloon_approach) yyjson_mut_arr_add_real(doc.get(), approach, pos);
            yyjson_mut_obj_add_val(doc.get(), root, "balloon", approach);
        }
        if (packed_bytes.has_value()) {
            yyjson_mut_val* p = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_strcpy(doc.get(), p, "output", pack_out->c_str());
            yyjson_mut_obj_add_uint(doc.get(), p, "size_bytes", *packed_bytes);
            yyjson_mut_obj_add_val(doc.get(), root, "pack", p);
        }
        std::cout << doc.dump(true) << "\n";
    } else {
        std::cout << "built " << res.manifest_path.string()
                  << " (" << res.sector_count << " sector(s), "
                  << res.object_count << " object(s), "
                  << res.warnings.size() << " warning(s))\n";
        for (const auto& w : res.warnings) {
            std::cout << "  warning: " << w << "\n";
        }
        if (packed_bytes.has_value()) {
            std::cout << "packed " << *pack_out << " (" << *packed_bytes << " B)\n";
        }
    }
    return res.exit_code;
}

int cmd_pack(const std::vector<std::string>& raw) {
    auto args = parse_args(
        raw,
        {"--json", "--strict", "--no-check", "--no-optimize"},
        {{"-o", "--out"}});
    const std::filesystem::path folder = args.require_positional(0, "project_dir");
    const std::filesystem::path out_nmo = args.require_value("--out");

    btk::extract::ReleasePackOptions opts;
    opts.compress = args.get_int("--compress", 9);
    opts.optimize = !args.has_flag("--no-optimize");
    opts.check = !args.has_flag("--no-check");
    opts.strict = args.has_flag("--strict");
    for (const auto& code : args.get_all("--block-code")) opts.block_codes.insert(code);

    auto nmo = resolve_nmo(args);
    auto res = btk::extract::pack_release(folder, out_nmo, nmo, opts);

    if (args.has_flag("--json")) {
        std::cout << res.to_json(true) << "\n";
    } else {
        std::cout << "packed " << res.output.string() << " (" << res.size_bytes << " B";
        if (res.checked) {
            std::cout << ", errors=" << res.errors << ", warnings=" << res.warnings;
        }
        std::cout << ")\n";
    }
    return 0;
}

int cmd_puzzle(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const auto input = core::JsonDoc::parse_file(args.require_positional(0, "board.json"));
    if (core::json_str(input.root(), "format") == "btk.scene.v1") {
        if (args.has_value("--limit")) throw std::invalid_argument("--limit is for GridBoard searches");
        auto report = route::analyze_puzzles(input.root());
        auto render = [](yyjson_val* value, bool pretty) {
            core::JsonMutDoc doc;
            yyjson_mut_doc_set_root(doc.get(), yyjson_val_mut_copy(doc.get(), value));
            return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
        };
        if (args.has_flag("--json")) {
            std::cout << render(report.root(), true) << "\n";
        } else {
            size_t i, n;
            yyjson_val* p;
            yyjson_arr_foreach(yyjson_obj_get(report.root(), "puzzles"), i, n, p) {
                std::cout << core::json_str(p, "id").value() << " " << core::json_str(p, "status").value();
                for (auto key : {"shortest", "mandatory", "trapped", "shortest_trap", "unreachable", "unlocks"})
                    std::cout << " " << key << "=" << render(yyjson_obj_get(p, key), false);
                std::cout << "\n";
            }
        }
        return core::json_str(report.root(), "status") == "passed" ? 0 : 1;
    }
    auto result = rooms::solve_board(rooms::parse_board_spec(input.root()), args.get_int("--limit", 300000));
    if (args.has_flag("--json")) std::cout << result.to_json() << "\n";
    else {
        std::cout << result.status << " (" << result.states << " states)\n";
        for (const auto& action : result.actions) std::cout << action << "\n";
    }
    return result.status == "solved" ? 0 : result.status == "unreachable" ? 1 : 3;
}

int cmd_progression(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const std::filesystem::path spec_path = args.require_positional(0, "progression_or_route.json");
    std::optional<int> sectors;
    if (args.has_value("--sectors")) {
        sectors = args.get_int("--sectors", 1);
    }
    const int limit = args.get_int("--limit", 50000);

    auto doc = btk::core::JsonDoc::parse_file(std::filesystem::is_directory(spec_path) ?
        spec_path / "scene_checks.json" : spec_path);
    btk::core::JsonDoc model;
    yyjson_val* spec = doc.root();
    if (auto journey = yyjson_obj_get(spec, "journey")) {
        if (yyjson_obj_get(spec, "rooms")) {
            model = btk::route::compile_journey(spec);
            spec = model.root();
        } else spec = journey;
    }
    if (yyjson_val* prog = yyjson_obj_get(spec, "progression"); prog && yyjson_is_obj(prog)) {
        spec = prog;
    }
    auto rep = btk::route::analyze_progression(spec, sectors, limit);
    if (args.has_flag("--json")) {
        std::cout << rep.to_json(true) << "\n";
    } else {
        std::cout << "progression: " << rep.status
                  << " (" << rep.states << " states, " << rep.transitions << " transitions, "
                  << rep.finishes << " finishes, " << rep.trapped_states << " trapped)\n";
        if (!rep.reason.empty()) std::cout << "  reason: " << rep.reason << "\n";
        if (rep.shortest_trap) {
            std::cout << "  shortest trap: start";
            for (auto& action : *rep.shortest_trap) std::cout << " -> " << action;
            std::cout << "\n";
        }
    }
    return rep.status == "passed" ? 0 : 1;
}

int cmd_pipeline(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    std::filesystem::path manifest_path = args.positionals.empty()
                                              ? std::filesystem::path("pipeline.json")
                                              : std::filesystem::path(args.positionals[0]);
    if (std::filesystem::is_directory(manifest_path)) {
        manifest_path /= "pipeline.json";
    }
    auto spec_doc = btk::core::JsonDoc::parse(read_text_file(manifest_path));
    yyjson_val* spec = spec_doc.root();
    const std::filesystem::path base_dir = std::filesystem::weakly_canonical(manifest_path).parent_path();

    using btk::core::json_bool;
    using btk::core::json_int;
    using btk::core::json_str;
    for (const auto* key : {"game", "nmo"}) {
        auto opt = std::string("--") + key;
        if (auto p = json_str(spec, key); p && !args.has_value(opt))
            args.values[opt] = (base_dir / std::string(*p)).string();
    }
    auto enabled = [&](const char* name) {
        auto* v = yyjson_obj_get(spec, name);
        return v && !yyjson_is_false(v) && !yyjson_is_null(v);
    };
    const std::string out_rel(btk::core::json_str(spec, "out").value_or("out"));
    const std::filesystem::path out_dir = base_dir / out_rel;
    std::filesystem::create_directories(out_dir);

    const std::string level_name(btk::core::json_str(spec, "name").value_or(out_dir.filename().string()));
    const auto game = resolve_game(args);

    btk::core::JsonMutDoc out_doc;
    yyjson_mut_val* out_root = yyjson_mut_obj(out_doc.get());
    yyjson_mut_doc_set_root(out_doc.get(), out_root);
    yyjson_mut_val* stages = yyjson_mut_obj(out_doc.get());
    bool overall_ok = true;
    bool review = false;

    std::filesystem::path route_path;
    if (auto graph_rel = btk::core::json_str(spec, "graph"); graph_rel.has_value()) {
        int max_exp = static_cast<int>(btk::core::json_int(spec, "max_expansions").value_or(4000));
        auto planned = btk::plan::plan_level_graph_file(base_dir / std::string(*graph_rel), max_exp);
        route_path = out_dir / "planned_route.json";
        write_text_file(route_path, planned.route_json + "\n");

        yyjson_mut_val* st = yyjson_mut_obj(out_doc.get());
        yyjson_mut_obj_add_strcpy(out_doc.get(), st, "graph_sha256", planned.graph_sha256.c_str());
        auto rp = route_path.string();
        yyjson_mut_obj_add_strcpy(out_doc.get(), st, "route", rp.c_str());
        yyjson_mut_obj_add_int(out_doc.get(), st, "sectors", planned.sectors);
        yyjson_mut_obj_add_val(out_doc.get(), stages, "plan", st);
    } else if (auto route_rel = btk::core::json_str(spec, "route"); route_rel.has_value()) {
        route_path = base_dir / std::string(*route_rel);
    } else {
        throw std::runtime_error("pipeline.json requires either \"graph\" or \"route\"");
    }

    const std::filesystem::path build_dir = out_dir / "project";
    btk::route::BuildRouteOptions build_opts;
    build_opts.name = level_name;
    if (auto elem_rel = btk::core::json_str(spec, "elements"); elem_rel.has_value()) {
        build_opts.elements_dir = base_dir / std::string(*elem_rel);
    } else if (game) {
        build_opts.elements_dir = btk::extract::cached_elements(*game, resolve_nmo(args));
    }
    auto built = btk::route::build_route_file(route_path, build_dir, build_opts);
    {
        yyjson_mut_val* st = yyjson_mut_obj(out_doc.get());
        auto mp = built.manifest_path.string();
        yyjson_mut_obj_add_strcpy(out_doc.get(), st, "manifest", mp.c_str());
        yyjson_mut_obj_add_uint(out_doc.get(), st, "sectors", built.sector_count);
        yyjson_mut_obj_add_uint(out_doc.get(), st, "objects", built.object_count);
        yyjson_mut_obj_add_uint(out_doc.get(), st, "warnings", built.warnings.size());
        yyjson_mut_obj_add_val(out_doc.get(), stages, "build", st);
    }

    std::optional<std::filesystem::path> packed_nmo;
    if (yyjson_val* pack_v = yyjson_obj_get(spec, "pack"); enabled("pack") || enabled("solve") || enabled("fuzz")) {
        auto nmo = resolve_nmo(args);
        std::string pack_name = level_name + ".nmo";
        btk::extract::ReleasePackOptions popts;
        popts.compress = 9;
        popts.optimize = false;
        popts.check = true;
        popts.strict = false;
        if (yyjson_is_obj(pack_v)) {
            if (auto o = btk::core::json_str(pack_v, "out"); o.has_value()) pack_name = std::string(*o);
            popts.compress = static_cast<int>(btk::core::json_int(pack_v, "compress").value_or(9));
            popts.optimize = btk::core::json_bool(pack_v, "optimize").value_or(false);
            popts.strict = btk::core::json_bool(pack_v, "strict").value_or(false);
            popts.check = btk::core::json_bool(pack_v, "check").value_or(true);
        }
        packed_nmo = out_dir / pack_name;
        const auto pres = btk::extract::pack_release(build_dir, *packed_nmo, nmo, popts);
        yyjson_mut_val* st = yyjson_mut_obj(out_doc.get());
        auto pstr = packed_nmo->string();
        yyjson_mut_obj_add_strcpy(out_doc.get(), st, "output", pstr.c_str());
        yyjson_mut_obj_add_uint(out_doc.get(), st, "size_bytes", pres.size_bytes);
        yyjson_mut_obj_add_strcpy(out_doc.get(), st, "nmo_sha256", pres.nmo_sha256.c_str());
        yyjson_mut_obj_add_bool(out_doc.get(), st, "optimized", pres.optimized);
        yyjson_mut_obj_add_int(out_doc.get(), st, "errors", pres.errors);
        yyjson_mut_obj_add_int(out_doc.get(), st, "warnings", pres.warnings);
        yyjson_mut_obj_add_val(out_doc.get(), stages, "pack", st);
    }

    const std::filesystem::path target_level = packed_nmo.value_or(build_dir);
    if (packed_nmo.has_value()) {
        btk::verify::stage_native_dynamics(build_dir, packed_nmo->parent_path());
    }
    std::optional<std::filesystem::path> tex_dir;
    if (game.has_value() && std::filesystem::is_directory(*game / "Textures")) {
        tex_dir = *game / "Textures";
    }
    const auto route_doc = btk::core::JsonDoc::parse_file(route_path);
    const auto points = btk::route::layout_route(route_doc.root()).points3d;
    if (yyjson_val* sc_v = yyjson_obj_get(spec, "shadow_check"); sc_v && yyjson_is_true(sc_v)) {
        auto nmo = resolve_nmo(args);
        auto scene = btk::extract::load_scene(target_level, nmo, true);
        auto srep = btk::verify::verify_shadow_geometry(scene);
        if (srep.status == "review") review = true;
        else if (srep.status != "passed") overall_ok = false;
        auto sdoc = btk::core::JsonDoc::parse(srep.to_json(false));
        yyjson_mut_obj_add_val(out_doc.get(), stages, "shadow_check", yyjson_val_mut_copy(out_doc.get(), sdoc.root()));
    }

    if (yyjson_val* ver_v = yyjson_obj_get(spec, "verify"); ver_v && !yyjson_is_false(ver_v) && !yyjson_is_null(ver_v)) {
        btk::verify::VerifyLevelOptions vopts;
        vopts.nmo = resolve_nmo(args);
        vopts.game = game;
        vopts.route_points = points;
        vopts.work_dir = out_dir / "verify_work";
        if (yyjson_is_obj(ver_v)) {
            vopts.run_play = yyjson_is_true(yyjson_obj_get(ver_v, "play")) ||
                             btk::core::json_int(ver_v, "play").value_or(0) > 0;
            vopts.strict = json_bool(ver_v, "strict").value_or(false);
            vopts.sector = static_cast<int>(json_int(ver_v, "sector").value_or(1));
            vopts.play_frames = static_cast<int>(json_int(ver_v, "play").value_or(0));
            vopts.workers = static_cast<int>(btk::core::json_int(ver_v, "workers").value_or(4));
        }
        auto vrep = btk::verify::verify_level(target_level, vopts);
        if (vrep.status == "review") review = true;
        else if (vrep.status != "passed") overall_ok = false;
        auto vdoc = btk::core::JsonDoc::parse(vrep.to_json(false));
        yyjson_mut_obj_add_val(out_doc.get(), stages, "verify", yyjson_val_mut_copy(out_doc.get(), vdoc.root()));
    }

    if (auto* camera = yyjson_obj_get(spec, "camera"); camera && !yyjson_is_false(camera) && !yyjson_is_null(camera)) {
        auto scene = btk::extract::load_scene(target_level, resolve_nmo(args), true);
        btk::verify::CameraOcclusion4WayOptions opts;
        if (auto* step = yyjson_obj_get(camera, "step"); yyjson_is_num(step)) opts.sample_step = yyjson_get_num(step);
        if (!(opts.sample_step > 0)) throw std::invalid_argument("camera step must be positive");
        auto rep = btk::verify::analyze_camera_occlusion_4way(scene, btk::verify::sample_camera_path(points, opts.sample_step), opts);
        const int count = static_cast<int>(btk::core::json_int(camera, "pov_top").value_or(0));
        if (count > 0) {
            const auto dir = out_dir / "camera_pov";
            std::filesystem::create_directories(dir);
            int index = 0;
            for (auto& h : btk::verify::hotspot_points(rep, count)) {
                btk::view::render_camera_pov_sheet(
                    scene, h.position, dir / ("hotspot_" + std::to_string(++index) + ".png"),
                    h.label, h.kind, pov_details_for(h), 320, 240, game, tex_dir);
            }
        }
        auto doc = btk::core::JsonDoc::parse(rep.to_json(false));
        yyjson_mut_obj_add_val(out_doc.get(), stages, "camera", yyjson_val_mut_copy(out_doc.get(), doc.root()));
        if (rep.status == "failed") overall_ok = false;
        if (rep.status == "review") review = true;
    }

    std::optional<std::filesystem::path> verified_trace;
    for (const auto* name : {"solve", "fuzz"}) {
        if (!enabled(name)) continue;
        if (!game) throw std::invalid_argument(std::string(name) + " requires --game");
        auto* stage = yyjson_obj_get(spec, name);
        const auto backend = json_str(stage, "backend").value_or("auto");
        auto stage_nmo = resolve_nmo(args);
        auto integer = [&](const char* key, int fallback) {
            auto v = json_int(stage, key).value_or(fallback);
            if (v <= 0 || v > 2147483647) throw std::invalid_argument(std::string("invalid ") + key);
            return static_cast<int>(v);
        };
        const int sector = integer("sector", 1);
        int workers = integer("workers", 1);
        if (workers > 32 || sector > static_cast<int>(built.sector_count))
            throw std::invalid_argument("invalid workers or sector");
        btk::autoplay::select_backend(stage_nmo, backend, workers);
        auto ball = btk::runtime::project_sector_ball(build_dir, sector);
        if (auto b = json_str(stage, "ball")) ball = *b;
        auto* d = out_doc.get();
        auto* result = yyjson_mut_obj_add_obj(d, stages, name);
        yyjson_mut_obj_add_str(d, result, "backend", stage_nmo.fork_control ? "fork" : "pool");
        yyjson_mut_obj_add_strcpy(d, result, "nmo_sha256", btk::core::sha256_file(target_level).c_str());
        std::string status;
        if (std::string_view(name) == "solve") {
            auto* rooms = yyjson_obj_get(stage, "room_goals");
            const bool finish = json_bool(stage, "require_finish").value_or(true);
            const bool bounded = rooms || yyjson_obj_get(stage, "node_budget") || yyjson_obj_get(stage, "max_frames") ||
                                 yyjson_obj_get(stage, "step_frames") || (!finish && !yyjson_obj_get(stage, "tries"));
            btk::autoplay::SolverConfig cfg;
            cfg.nmo = stage_nmo;
            cfg.game = *game;
            cfg.level_nmo = target_level;
            cfg.work = out_dir / "solve";
            cfg.start_ball = ball;
            cfg.workers = workers;
            cfg.sector_beam = integer("sector_beam", 1);
            btk::autoplay::SolveOptions opts;
            opts.first = sector;
            opts.tries = integer("tries", 20000);
            opts.seeds = integer("seeds", 1);
            opts.shorten = opts.race = opts.sure = !json_bool(stage, "quick").value_or(false);
            opts.sector_beam = cfg.sector_beam;
            if (yyjson_obj_get(stage, "last")) opts.last = integer("last", sector);
            else if (!finish && !bounded) opts.last = sector;
            BoundedOptions limits{integer("node_budget", 240), integer("max_frames", 3600), integer("step_frames", 20)};
            if (bounded && (opts.tries != 20000 || opts.seeds != 1 || cfg.sector_beam != 1))
                throw std::invalid_argument("conflicting sector and bounded search budgets");
            const auto start = std::chrono::steady_clock::now();
            btk::autoplay::Solver solver(cfg);
            auto sol = bounded ? solve_bounded(solver, cfg, opts, limits, build_dir, rooms, finish) : solver.solve(opts);
            if (bounded) {
                yyjson_mut_obj_add_int(d, result, "nodes_expanded", limits.used);
                if (!limits.failed.empty()) yyjson_mut_obj_add_strcpy(d, result, "failed_subgoal_id", limits.failed.c_str());
            }
            const auto seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
            const auto requested = json_str(stage, "trace_csv");
            std::optional<std::filesystem::path> physics;
            if (requested || json_bool(yyjson_obj_get(spec, "preview"), "trace_from_solve").value_or(false))
                physics = out_dir / "solve" / "verified-physics.csv";
            const bool complete = sol.missed.empty() && (sol.finished || (bounded && !finish && !sol.legs.empty()) ||
                (opts.last && !sol.legs.empty() && sol.legs.back().sector == *opts.last));
            bool replay_ok = false;
            if (complete) {
                auto replay = solver.replay(sol, opts.first, nullptr, physics);
                replay_ok = sol.matches_replay(replay) && replay.deaths == 0;
            }
            status = replay_ok ? "passed" : "failed";
            yyjson_mut_obj_add_real(d, result, "solve_seconds", seconds);
            yyjson_mut_obj_add_int(d, result, "frame", sol.frame);
            yyjson_mut_obj_add_bool(d, result, "replay_verified", replay_ok);
            yyjson_mut_obj_add_bool(d, result, "finished", sol.finished);
            if (replay_ok) {
                std::ostringstream ctl;
                for (const auto& c : sol.commands()) ctl << c << "\n";
                ctl << "step 300 0\n";
                write_text_file(out_dir / "solve/route.ctl", ctl.str());
                if (physics) {
                    verified_trace = out_dir / std::string(requested.value_or("solve_verified_trace.csv"));
                    btk::verify::extract_ball_trace_csv(*physics, *verified_trace, btk::runtime::steer_from(sector));
                }
            }
            if (verified_trace) yyjson_mut_obj_add_strcpy(d, result, "trace_csv", verified_trace->string().c_str());
            else yyjson_mut_obj_add_null(d, result, "trace_csv");
        } else {
            btk::verify::FuzzOptions options;
            options.seed = json_int(stage, "seed").value_or(1);
            options.sector = sector;
            options.ball = ball;
            options.workers = workers;
            options.trials = integer("episodes", 24);
            options.steps_per_trial = integer("steps_per_episode", 6);
            options.hold_frames = integer("step_frames", 35);
            options.expected_checkpoints = static_cast<int>(built.sector_count) - 1;
            options.route_points = points;
            options.project_dir = build_dir;
            const auto fuzz_dir = out_dir / "fuzz";
            btk::verify::stage_native_dynamics(build_dir, fuzz_dir);
            auto report = btk::verify::fuzz_anti_cheese(stage_nmo, *game, target_level, fuzz_dir, options);
            status = report.status;
            yyjson_mut_obj_add_uint(d, result, "seed", report.seed);
            yyjson_mut_obj_add_int(d, result, "episodes_run", report.trials_run);
            yyjson_mut_obj_add_uint(d, result, "breaches", report.cheese_witnesses.size());
            write_text_file(out_dir / "fuzz.json", report.to_json(true));
        }
        yyjson_mut_obj_add_strcpy(d, result, "status", status.c_str());
        if (status == "review") review = true;
        else if (status != "passed") overall_ok = false;
    }
    if (yyjson_val* pv_v = yyjson_obj_get(spec, "preview"); pv_v && !yyjson_is_false(pv_v) && !yyjson_is_null(pv_v)) {
        auto nmo = resolve_nmo(args);
        auto scene = btk::extract::load_scene(target_level, nmo, true);
        std::filesystem::path pv_dir = out_dir / "preview";
        if (yyjson_is_obj(pv_v)) {
            if (auto o = btk::core::json_str(pv_v, "out"); o.has_value()) pv_dir = out_dir / std::string(*o);
        }
        btk::view::PreviewBundleOptions opts;
        opts.include_iso_4way = json_bool(pv_v, "iso_4way").value_or(false);
        opts.yaw = btk::core::json_num(pv_v, "yaw").value_or(35);
        opts.pitch = btk::core::json_num(pv_v, "pitch").value_or(38);
        opts.game_dir = game;
        opts.textures_dir = tex_dir;
        if (auto trace = json_str(pv_v, "trace")) opts.trace_csv = base_dir / std::string(*trace);
        else if (json_bool(pv_v, "trace_from_solve").value_or(false)) opts.trace_csv = verified_trace;
        auto preview = btk::view::render_review_bundle(scene, pv_dir, opts);
        auto data = btk::core::JsonDoc::parse(preview.to_json(false));
        yyjson_mut_obj_add_val(out_doc.get(), stages, "preview", yyjson_val_mut_copy(out_doc.get(), data.root()));
    }

    yyjson_mut_obj_add_strcpy(out_doc.get(), out_root, "status", !overall_ok ? "failed" : review ? "review" : "passed");
    yyjson_mut_obj_add_val(out_doc.get(), out_root, "stages", stages);
    write_text_file(out_dir / "pipeline_summary.json", out_doc.dump(true) + "\n");
    yyjson_mut_obj_add_strcpy(out_doc.get(), out_root, "summary_file", (out_dir / "pipeline_summary.json").string().c_str());

    if (args.has_flag("--json")) {
        std::cout << out_doc.dump(true) << "\n";
    } else {
        std::cout << "pipeline: " << (!overall_ok ? "failed" : review ? "review" : "passed")
                  << " (" << out_dir.string() << ")\n";
    }
    return !overall_ok ? 1 : review ? 3 : 0;
}

} // namespace btk::cli
