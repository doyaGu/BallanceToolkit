#include "cli_common.hpp"

#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/extract/release.hpp"
#include "btk/extract/scene.hpp"
#include "btk/game/catalog.hpp"
#include "btk/plan/archetypes.hpp"
#include "btk/plan/compiler.hpp"
#include "btk/rooms/catalog.hpp"
#include "btk/route/layout.hpp"
#include "btk/route/progression.hpp"
#include "btk/route/schema.hpp"
#include "btk/route/specs.hpp"
#include "btk/verify/report.hpp"
#include "btk/verify/shadow_render.hpp"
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
        {"--json", "--incremental"},
        {{"-o", "--out"}});
    const std::filesystem::path route_path = args.require_positional(0, "route.json");
    const std::filesystem::path out_dir = args.require_value("--out");

    btk::route::BuildRouteOptions opts;
    opts.name = args.get_or("--name", out_dir.filename().empty() ? "Level" : out_dir.filename().string());
    if (auto elem = args.get("--elements"); elem.has_value()) {
        opts.elements_dir = std::filesystem::path(*elem);
    }
    opts.incremental = args.has_flag("--incremental");

    auto res = btk::route::build_route_file(route_path, out_dir, opts);
    std::optional<std::size_t> packed_bytes;
    auto pack_out = args.get("--pack");
    if (pack_out.has_value()) {
        auto nmo = resolve_nmo(args);
        packed_bytes = pack_project_dir(nmo, out_dir, *pack_out, args.get_int("--compress", 9));
    }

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
        add_string_array(doc.get(), root, "warnings", res.warnings);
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

int cmd_progression(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const std::filesystem::path spec_path = args.require_positional(0, "progression_or_route.json");
    std::optional<int> sectors;
    if (args.has_value("--sectors")) {
        sectors = args.get_int("--sectors", 1);
    }
    const int limit = args.get_int("--limit", 50000);

    auto doc = btk::core::JsonDoc::parse(read_text_file(spec_path));
    yyjson_val* spec = doc.root();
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
        if (!rep.reason.empty()) {
            std::cout << "  reason: " << rep.reason << "\n";
        }
    }
    return rep.status == "failed" ? 1 : 0;
}

int cmd_init(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json", "--force"});
    const std::filesystem::path dir = args.positionals.empty()
                                          ? std::filesystem::current_path()
                                          : std::filesystem::path(args.positionals[0]);
    const std::string name = args.get_or("--name", dir.filename().empty() ? "MyLevel" : dir.filename().string());
    const std::filesystem::path route_path = dir / "route.json";
    const std::filesystem::path pipe_path = dir / "pipeline.json";
    if (!args.has_flag("--force") && std::filesystem::exists(route_path)) {
        throw std::runtime_error("route.json already exists in " + dir.string() + " (pass --force to overwrite)");
    }

    btk::core::JsonMutDoc rdoc;
    {
        yyjson_mut_val* root = yyjson_mut_obj(rdoc.get());
        yyjson_mut_doc_set_root(rdoc.get(), root);
        yyjson_mut_obj_add_int(rdoc.get(), root, "schema_version", 1);
        yyjson_mut_obj_add_strcpy(rdoc.get(), root, "name", name.c_str());
        yyjson_mut_val* st = yyjson_mut_obj(rdoc.get());
        yyjson_mut_obj_add_real(rdoc.get(), st, "x", 0.0);
        yyjson_mut_obj_add_real(rdoc.get(), st, "y", 0.0);
        yyjson_mut_obj_add_real(rdoc.get(), st, "z", 0.0);
        yyjson_mut_obj_add_str(rdoc.get(), st, "heading", "+x");
        yyjson_mut_obj_add_val(rdoc.get(), root, "start", st);
        yyjson_mut_val* sectors = yyjson_mut_arr(rdoc.get());
        yyjson_mut_val* sec0 = yyjson_mut_arr(rdoc.get());
        yyjson_mut_val* p0 = yyjson_mut_obj(rdoc.get());
        yyjson_mut_obj_add_real(rdoc.get(), p0, "road", 25.0);
        yyjson_mut_arr_append(sec0, p0);
        yyjson_mut_val* p1 = yyjson_mut_obj(rdoc.get());
        yyjson_mut_val* area = yyjson_mut_arr(rdoc.get());
        yyjson_mut_arr_add_real(rdoc.get(), area, 10.0);
        yyjson_mut_arr_add_real(rdoc.get(), area, 10.0);
        yyjson_mut_obj_add_val(rdoc.get(), p1, "area", area);
        yyjson_mut_arr_append(sec0, p1);
        yyjson_mut_val* p2 = yyjson_mut_obj(rdoc.get());
        yyjson_mut_obj_add_real(rdoc.get(), p2, "road", 20.0);
        yyjson_mut_arr_append(sec0, p2);
        yyjson_mut_arr_append(sectors, sec0);
        yyjson_mut_obj_add_val(rdoc.get(), root, "sectors", sectors);
    }

    btk::core::JsonMutDoc pdoc;
    {
        yyjson_mut_val* root = yyjson_mut_obj(pdoc.get());
        yyjson_mut_doc_set_root(pdoc.get(), root);
        yyjson_mut_obj_add_strcpy(pdoc.get(), root, "name", name.c_str());
        yyjson_mut_obj_add_str(pdoc.get(), root, "route", "route.json");
        yyjson_mut_obj_add_str(pdoc.get(), root, "out", "out");
        yyjson_mut_val* pack = yyjson_mut_obj(pdoc.get());
        const std::string pack_name = name + ".nmo";
        yyjson_mut_obj_add_strcpy(pdoc.get(), pack, "out", pack_name.c_str());
        yyjson_mut_obj_add_int(pdoc.get(), pack, "compress", 9);
        yyjson_mut_obj_add_val(pdoc.get(), root, "pack", pack);
        yyjson_mut_obj_add_bool(pdoc.get(), root, "shadow_check", true);
        yyjson_mut_val* prev = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_str(pdoc.get(), prev, "out", "preview");
        yyjson_mut_obj_add_val(pdoc.get(), root, "preview", prev);
    }

    write_text_file(route_path, rdoc.dump(true) + "\n");
    write_text_file(pipe_path, pdoc.dump(true) + "\n");

    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), root);
        auto rp = route_path.string();
        auto pp = pipe_path.string();
        yyjson_mut_obj_add_strcpy(doc.get(), root, "route", rp.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), root, "pipeline", pp.c_str());
        std::cout << doc.dump(true) << "\n";
    } else {
        std::cout << "initialized project in " << dir.string() << "\n"
                  << "  route: " << route_path.string() << "\n"
                  << "  pipeline: " << pipe_path.string() << "\n";
    }
    return 0;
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
    if (yyjson_val* pack_v = yyjson_obj_get(spec, "pack"); pack_v && !yyjson_is_false(pack_v) && !yyjson_is_null(pack_v)) {
        auto nmo = resolve_nmo(args);
        std::string pack_name = level_name + ".nmo";
        int compress = 9;
        if (yyjson_is_obj(pack_v)) {
            if (auto o = btk::core::json_str(pack_v, "out"); o.has_value()) pack_name = std::string(*o);
            compress = static_cast<int>(btk::core::json_int(pack_v, "compress").value_or(9));
        }
        packed_nmo = out_dir / pack_name;
        std::size_t sz = pack_project_dir(nmo, build_dir, *packed_nmo, compress);
        yyjson_mut_val* st = yyjson_mut_obj(out_doc.get());
        auto pstr = packed_nmo->string();
        yyjson_mut_obj_add_strcpy(out_doc.get(), st, "output", pstr.c_str());
        yyjson_mut_obj_add_uint(out_doc.get(), st, "size_bytes", sz);
        yyjson_mut_obj_add_val(out_doc.get(), stages, "pack", st);
    }

    const std::filesystem::path target_level = packed_nmo.value_or(build_dir);
    if (yyjson_val* sc_v = yyjson_obj_get(spec, "shadow_check"); sc_v && yyjson_is_true(sc_v)) {
        auto nmo = resolve_nmo(args);
        auto scene = btk::extract::load_scene(target_level, nmo, true);
        auto srep = btk::verify::verify_shadow_geometry(scene);
        if (srep.status != "passed") overall_ok = false;
        auto sdoc = btk::core::JsonDoc::parse(srep.to_json(false));
        yyjson_mut_obj_add_val(out_doc.get(), stages, "shadow_check", yyjson_val_mut_copy(out_doc.get(), sdoc.root()));
    }

    if (yyjson_val* ver_v = yyjson_obj_get(spec, "verify"); ver_v && !yyjson_is_false(ver_v) && !yyjson_is_null(ver_v)) {
        btk::verify::VerifyLevelOptions vopts;
        vopts.nmo = resolve_nmo(args);
        vopts.game = game;
        vopts.work_dir = out_dir / "verify_work";
        if (yyjson_is_obj(ver_v)) {
            vopts.run_play = yyjson_is_true(yyjson_obj_get(ver_v, "play")) ||
                             btk::core::json_int(ver_v, "play").value_or(0) > 0;
            vopts.workers = static_cast<int>(btk::core::json_int(ver_v, "workers").value_or(4));
        }
        auto vrep = btk::verify::verify_level(target_level, vopts);
        if (vrep.status != "passed") overall_ok = false;
        auto vdoc = btk::core::JsonDoc::parse(vrep.to_json(false));
        yyjson_mut_obj_add_val(out_doc.get(), stages, "verify", yyjson_val_mut_copy(out_doc.get(), vdoc.root()));
    }

    if (yyjson_val* pv_v = yyjson_obj_get(spec, "preview"); pv_v && !yyjson_is_false(pv_v) && !yyjson_is_null(pv_v)) {
        auto nmo = resolve_nmo(args);
        auto scene = btk::extract::load_scene(target_level, nmo, true);
        std::filesystem::path pv_dir = out_dir / "preview";
        if (yyjson_is_obj(pv_v)) {
            if (auto o = btk::core::json_str(pv_v, "out"); o.has_value()) pv_dir = out_dir / std::string(*o);
        }
        auto files = btk::view::render_preview_bundle(scene, pv_dir);
        yyjson_mut_val* arr = yyjson_mut_arr(out_doc.get());
        for (const auto& f : files) {
            auto fs = f.string();
            yyjson_mut_arr_add_strcpy(out_doc.get(), arr, fs.c_str());
        }
        yyjson_mut_obj_add_val(out_doc.get(), stages, "preview", arr);
    }

    yyjson_mut_obj_add_strcpy(out_doc.get(), out_root, "status", overall_ok ? "passed" : "failed");
    yyjson_mut_obj_add_val(out_doc.get(), out_root, "stages", stages);

    if (args.has_flag("--json")) {
        std::cout << out_doc.dump(true) << "\n";
    } else {
        std::cout << "pipeline: " << (overall_ok ? "passed" : "failed")
                  << " (" << out_dir.string() << ")\n";
    }
    return overall_ok ? 0 : 1;
}

} // namespace

void register_build_plan_commands(std::vector<CommandSpec>& out) {
    out.push_back(CommandSpec{
        "schema",
        "Emit JSON Schema for route.json",
        "ballance schema [-o route.schema.json] [--compact]",
        {"-o", "--out", "--compact"},
        cmd_schema,
    });
    out.push_back(CommandSpec{
        "catalog",
        "Inspect declarative piece, room, plan, calibration, and asset catalogs",
        "ballance catalog [all|pieces|rooms|plan|calibration|gltf|camera|shadow_regression|assets] [--json]",
        {"--json"},
        cmd_catalog,
    });
    out.push_back(CommandSpec{
        "plan",
        "Compile level_graph.json into a routed route.json",
        "ballance plan <level_graph.json> [-o route.json] [--max-expansions N] [--json]",
        {"-o", "--out", "--max-expansions", "--json"},
        cmd_plan,
    });
    out.push_back(CommandSpec{
        "build",
        "Build route.json into a packable Virtools project folder (manifest.json + OBJs)",
        "ballance build <route.json> -o <out_dir> [--name NAME] [--elements DIR] [--incremental] [--pack out.nmo] [--compress 9] [--json]",
        {"-o", "--out", "--name", "--elements", "--incremental", "--pack", "--compress", "--nmo", "--json"},
        cmd_build,
    });
    out.push_back(CommandSpec{
        "pack",
        "Pack a built level project directory into a validated release .nmo",
        "ballance pack <project_dir> -o <out.nmo> [--compress 9] [--strict] [--no-check] [--no-optimize] [--nmo PATH] [--json]",
        {"-o", "--out", "--compress", "--strict", "--no-check", "--no-optimize", "--nmo", "--json"},
        cmd_pack,
    });
    out.push_back(CommandSpec{
        "progression",
        "Analyze puzzle progression graph for reachability and softlocks",
        "ballance progression <spec_or_route.json> [--sectors N] [--limit 50000] [--json]",
        {"--sectors", "--limit", "--json"},
        cmd_progression,
    });
    out.push_back(CommandSpec{
        "init",
        "Scaffold a starter route.json and pipeline.json project",
        "ballance init [dir] [--name NAME] [--force] [--json]",
        {"--name", "--force", "--json"},
        cmd_init,
    });
    out.push_back(CommandSpec{
        "pipeline",
        "Execute a declarative pipeline.json (plan -> build -> pack -> shadow -> verify -> preview)",
        "ballance pipeline [pipeline.json|dir] [--nmo PATH] [--game DIR] [--json]",
        {"--nmo", "--game", "--json"},
        cmd_pipeline,
    });
}

} // namespace btk::cli
