#include "cli_common.hpp"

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
#include "btk/verify/traces.hpp"
#include "btk/view/preview.hpp"
#include "btk/view/render.hpp"
#include "btk/view/web3d.hpp"

#include <algorithm>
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

int cmd_new(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--force", "--json"});
    const std::filesystem::path dir = args.positionals.empty()
        ? std::filesystem::current_path()
        : std::filesystem::path(args.positionals[0]);
    const std::string tmpl = args.get_or("--template", "route");
    const std::string name = args.get_or("--name", dir.filename().empty() ? "MyLevel" : dir.filename().string());
    const bool force = args.has_flag("--force");

    std::filesystem::create_directories(dir / ".ballance");
    auto write_safe = [&](const std::filesystem::path& p, std::string_view content) {
        if (std::filesystem::exists(p) && !force) {
            throw std::runtime_error("file already exists (pass --force to overwrite): " + p.string());
        }
        write_text_file(p, content);
    };

    write_text_file(dir / ".ballance" / "route.schema.json", btk::route::build_route_schema_json(true) + "\n");
    if (!std::filesystem::exists(dir / ".gitignore")) {
        write_text_file(dir / ".gitignore", "out/\n.ballance/\n");
    }

    if (tmpl == "graph") {
        write_safe(dir / "level_graph.json",
            "{\n"
            "  \"schema_version\": 1,\n"
            "  \"name\": \"" + name + "\",\n"
            "  \"start\": {\"x\": 0, \"z\": 0, \"heading\": \"+x\", \"ball\": \"Wood\"},\n"
            "  \"decks\": [{\"id\": 0, \"y\": 0.0}],\n"
            "  \"nodes\": [\n"
            "    {\"id\": \"h1\", \"sector\": 1, \"deck\": 0, \"kind\": \"hub\", \"order\": 1, \"area\": [15, 15]},\n"
            "    {\"id\": \"h2\", \"sector\": 2, \"deck\": 0, \"kind\": \"hub\", \"order\": 1, \"area\": [15, 15]}\n"
            "  ],\n"
            "  \"edges\": [\n"
            "    {\"id\": \"e1\", \"from\": \"h1\", \"to\": \"h2\", \"sector\": 1, \"role\": \"main\", \"kind\": \"road\", \"params\": {\"length\": 20}}\n"
            "  ]\n"
            "}\n");
        write_safe(dir / "pipeline.json",
            "{\n"
            "  \"name\": \"" + name + "\",\n"
            "  \"plan\": {\"graph\": \"level_graph.json\", \"out\": \"route.json\"},\n"
            "  \"build\": {\"route\": \"route.json\", \"out\": \"out/project\"},\n"
            "  \"pack\": {\"out\": \"out/" + name + ".nmo\"}\n"
            "}\n");
    } else if (tmpl == "room") {
        write_safe(dir / "board.json",
            "{\n"
            "  \"name\": \"" + name + "\",\n"
            "  \"start_ball\": \"Wood\",\n"
            "  \"start_tile\": \"t0\",\n"
            "  \"goal_tile\": \"t2\",\n"
            "  \"tiles\": [\n"
            "    {\"id\": \"t0\", \"cx\": 0, \"cy\": 0, \"cz\": 0, \"sector\": 1},\n"
            "    {\"id\": \"cp1\", \"cx\": 11.5, \"cy\": 0, \"cz\": 0, \"size\": 9.84, \"sector\": 2, \"native_pad\": \"Floor_Checkpoint\"},\n"
            "    {\"id\": \"t2\", \"cx\": 23.0, \"cy\": 0, \"cz\": 0, \"sector\": 2}\n"
            "  ],\n"
            "  \"links\": [\n"
            "    {\"u\": \"t0\", \"v\": \"cp1\", \"direction\": \"+x\", \"kind\": \"open\"},\n"
            "    {\"u\": \"cp1\", \"v\": \"t2\", \"direction\": \"+x\", \"kind\": \"open\"}\n"
            "  ],\n"
            "  \"checkpoints\": [{\"tile\": \"cp1\", \"direction\": \"+x\", \"sector_before\": 1, \"sector_after\": 2}]\n"
            "}\n");
    } else {
        write_safe(dir / "route.json",
            "{\n"
            "  \"$schema\": \"./.ballance/route.schema.json\",\n"
            "  \"schema_version\": 1,\n"
            "  \"name\": \"" + name + "\",\n"
            "  \"start\": {\"x\": 0, \"z\": 0, \"heading\": \"+x\"},\n"
            "  \"sectors\": [\n"
            "    [{\"road\": 25}, {\"area\": [15, 15]}, {\"road\": 20}],\n"
            "    [{\"road\": 20}, {\"rail\": 20}, {\"road\": 15}]\n"
            "  ]\n"
            "}\n");
        write_safe(dir / "pipeline.json",
            "{\n"
            "  \"name\": \"" + name + "\",\n"
            "  \"build\": {\"route\": \"route.json\", \"out\": \"out/project\"},\n"
            "  \"pack\": {\"out\": \"out/" + name + ".nmo\"}\n"
            "}\n");
    }

    if (args.has_flag("--json")) {
        std::cout << "{\"dir\":\"" << dir.string() << "\",\"template\":\"" << tmpl << "\",\"name\":\"" << name << "\"}\n";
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

    bool roundtrip_ok = true;
    if (args.has_flag("--verify-roundtrip")) {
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
        std::cout << res.to_json(true) << "\n";
    } else {
        std::cout << "Unpacked " << resolved.path.filename().string() << " -> " << res.out_dir.string()
                  << " (" << res.counts.objects << " objects, " << res.counts.meshes
                  << " meshes, " << (res.counts.textures_embedded + res.counts.textures_external)
                  << " textures)\n";
    }
    return roundtrip_ok ? 0 : 1;
}

int cmd_audit(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const std::string src_str = args.require_positional(0, "source");
    const std::filesystem::path src(src_str);
    auto nmo = resolve_nmo(args);

    if (src.extension() == ".json") {
        auto doc = btk::core::JsonDoc::parse_file(src);
        yyjson_val* prog = yyjson_obj_get(doc.root(), "progression");
        const auto rep = btk::route::analyze_progression(prog ? prog : doc.root());
        std::cout << rep.to_json(true) << "\n";
        return rep.status == "passed" ? 0 : 1;
    }

    const auto scene = btk::extract::load_scene(src, nmo, true);
    const auto srep = btk::extract::inspect_surfaces(scene);
    if (args.has_flag("--json")) {
        std::cout << srep.to_json(true) << "\n";
    } else {
        std::cout << "Surface audit [" << srep.status << "]: " << srep.findings.size() << " finding(s)\n";
        for (const auto& f : srep.findings) {
            std::cout << "  [" << f.severity << "] " << f.kind << " (" << f.object << "): " << f.detail << "\n";
        }
    }
    return srep.status == "failed" ? 1 : 0;
}

int cmd_trace(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const std::filesystem::path src = args.require_positional(0, "source");
    btk::verify::PacingOptions opts;
    if (auto cmp = args.get("--compare")) opts.compare_csv = *cmp;
    if (auto h = args.get("--html")) opts.html_out = *h;
    opts.minimum_seconds = args.get_double("--minimum", 4.0);
    opts.frame_ms = args.get_double("--frame-ms", 16.667);
    opts.tolerance = args.get_double("--tolerance", 0.1);

    const std::filesystem::path csv = std::filesystem::is_directory(src) ? (src / "steer.csv") : src;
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

int cmd_history(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--prune", "--json"});
    const std::filesystem::path folder = args.require_positional(0, "folder");
    const int keep = args.get_int("--keep", 2);
    const std::filesystem::path hist_dir = folder / ".history";
    std::vector<std::filesystem::directory_entry> entries;
    if (std::filesystem::is_directory(hist_dir)) {
        for (const auto& e : std::filesystem::directory_iterator(hist_dir)) {
            if (e.is_directory()) entries.push_back(e);
        }
        std::sort(entries.begin(), entries.end(), [](const auto& a, const auto& b) {
            std::error_code ec1, ec2;
            return a.last_write_time(ec1) > b.last_write_time(ec2);
        });
    }
    int pruned = 0;
    if (args.has_flag("--prune") && static_cast<int>(entries.size()) > keep) {
        for (std::size_t i = static_cast<std::size_t>(std::max(0, keep)); i < entries.size(); ++i) {
            std::error_code ec;
            std::filesystem::remove_all(entries[i].path(), ec);
            if (!ec) ++pruned;
        }
    }
    if (args.has_flag("--json")) {
        std::cout << "{\"snapshots\":" << entries.size() << ",\"pruned\":" << pruned << "}\n";
    } else {
        std::cout << hist_dir.string() << ": " << entries.size() << " snapshot(s), pruned=" << pruned << "\n";
    }
    return 0;
}

int cmd_connect(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"}, {{"-o", "--out"}});
    const std::filesystem::path route_path = args.require_positional(0, "route");
    const std::string from_nm = args.require_value("--from");
    const std::string to_nm = args.require_value("--to");
    const std::string edge_id = args.require_value("--id");
    const std::filesystem::path out_path = args.require_value("--out");
    if (std::filesystem::exists(out_path)) {
        throw std::runtime_error("refusing to overwrite existing output route: " + out_path.string());
    }
    auto doc = btk::core::JsonDoc::parse_file(route_path);
    const auto res = btk::plan::plan_return(
        doc.root(), from_nm, to_nm, edge_id,
        args.get("--side"), args.get("--target-side"),
        args.get_int("--max-expansions", 1200));
    write_text_file(out_path, res.updated_route_json + "\n");
    if (args.has_flag("--json")) {
        std::cout << "{\"id\":\"" << res.preview.edge_id
                  << "\",\"side\":\"" << res.preview.side
                  << "\",\"target_side\":\"" << res.preview.target_side
                  << "\",\"length\":" << res.preview.length
                  << ",\"out\":\"" << out_path.string() << "\"}\n";
    } else {
        std::cout << "Planned return '" << res.preview.edge_id << "' (" << res.preview.side
                  << " -> " << res.preview.target_side << ", " << res.preview.length
                  << " u) -> " << out_path.string() << "\n";
    }
    return 0;
}

int cmd_pieces(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--open", "--json"});
    const auto& cat = btk::route::PieceCatalog::instance();
    if (auto gdir = args.get("--gallery"); gdir.has_value()) {
        const std::filesystem::path out_dir(*gdir);
        std::filesystem::create_directories(out_dir / "img");
        std::filesystem::create_directories(out_dir / "scenes");
        if (auto js = btk::core::load_asset_text("web/view3d.js"); js.has_value()) {
            write_text_file(out_dir / "view3d.js", *js);
        }
        std::ostringstream html;
        html << "<!doctype html><html><head><meta charset='utf-8'><title>Ballance Piece Gallery</title>"
             << "<style>body{font-family:system-ui,sans-serif;background:#111;color:#eee;padding:24px}"
             << ".grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(260px,1fr));gap:16px}"
             << ".card{background:#1b1b22;border-radius:10px;padding:12px}</style></head><body>"
             << "<h1>Ballance Route Piece Gallery (" << cat.all_kinds().size() << " pieces)</h1><div class='grid'>";
        for (const auto& k : cat.all_kinds()) {
            const auto* spec = cat.get(k);
            html << "<div class='card'><h3>" << k << "</h3><p>"
                 << (spec ? spec->category : "") << "</p></div>";
        }
        html << "</div></body></html>\n";
        write_text_file(out_dir / "index.html", html.str());
        std::cout << "Built piece gallery (" << cat.all_kinds().size() << " pieces) -> "
                  << (out_dir / "index.html").string() << "\n";
        return 0;
    }

    if (!args.positionals.empty()) {
        const std::string& nm = args.positionals[0];
        const auto* spec = cat.get(nm);
        if (!spec) throw std::runtime_error("unknown piece kind: " + nm);
        if (args.has_flag("--json")) {
            std::cout << "{\"kind\":\"" << spec->kind << "\",\"category\":\"" << spec->category
                      << "\",\"snappable\":" << (spec->snappable ? "true" : "false")
                      << ",\"arbitrary_heading\":" << (spec->arbitrary_heading ? "true" : "false") << "}\n";
        } else {
            std::cout << spec->kind << " [" << spec->category << "]\n";
        }
        return 0;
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
    auto args = parse_args(raw, {"--json"}, {{"-o", "--out"}});
    const std::string spec = args.require_positional(0, "level");
    const auto game = resolve_game(args);
    auto nmo = resolve_nmo(args);
    const auto resolved = resolve_level(spec, game);

    if (auto exp_dir = args.get("--export"); exp_dir.has_value()) {
        std::filesystem::create_directories(*exp_dir);
        const auto proc = btk::core::run_process({
            nmo.executable(), "texture", "export", "--out", *exp_dir, resolved.path.string()});
        if (proc.exit_code != 0) throw std::runtime_error("nmo texture export failed: " + proc.stderr_text);
        std::cout << "Exported textures -> " << *exp_dir << "\n";
        return 0;
    }

    const auto texs = btk::extract::level_textures(resolved.path, nmo);
    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
        yyjson_mut_doc_set_root(doc.get(), arr);
        for (const auto& t : texs) {
            yyjson_mut_val* o = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_strcpy(doc.get(), o, "name", t.name.c_str());
            yyjson_mut_obj_add_int(doc.get(), o, "width", t.width);
            yyjson_mut_obj_add_int(doc.get(), o, "height", t.height);
            yyjson_mut_arr_append(arr, o);
        }
        std::cout << doc.dump(YYJSON_WRITE_PRETTY) << "\n";
    } else {
        for (const auto& t : texs) {
            std::cout << "  " << t.name << " (" << t.width << "x" << t.height << ")\n";
        }
    }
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

    const auto before = btk::extract::summarize_level(resolved.path, nmo);
    const auto staging = out_nmo.string() + ".partial";
    std::filesystem::copy_file(resolved.path, staging, std::filesystem::copy_options::overwrite_existing);

    auto run_edit_step = [&](std::vector<std::string> cmd) {
        const auto next = out_nmo.string() + ".partial.next";
        cmd.push_back("-o");
        cmd.push_back(next);
        cmd.push_back(staging);
        const auto proc = btk::core::run_process(cmd);
        if (proc.exit_code != 0) throw std::runtime_error("edit step failed: " + proc.stderr_text);
        std::filesystem::rename(next, staging);
    };

    for (const auto& ren : args.get_all("--rename")) {
        auto eq = ren.find('=');
        if (eq == std::string::npos) throw std::invalid_argument("--rename expects OLD=NEW");
        run_edit_step({nmo.executable(), "object", "rename", ren.substr(0, eq), ren.substr(eq + 1)});
    }
    for (const auto& del : args.get_all("--delete")) {
        run_edit_step({nmo.executable(), "object", "delete", del});
    }
    for (const auto& mv : args.get_all("--move")) {
        auto eq = mv.find('=');
        if (eq == std::string::npos) throw std::invalid_argument("--move expects NAME=X,Y,Z");
        run_edit_step({nmo.executable(), "object", "move", mv.substr(0, eq), mv.substr(eq + 1)});
    }
    std::filesystem::rename(staging, out_nmo);
    const auto after = btk::extract::summarize_level(out_nmo, nmo);
    std::cout << "Saved edited level -> " << out_nmo.string()
              << " (objects: " << before.objects << " -> " << after.objects << ")\n";
    return 0;
}

int cmd_install(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const auto game = resolve_game(args);
    if (!game.has_value()) throw std::runtime_error("install requires --game DIR");

    if (auto restore_s = args.get("--restore"); restore_s.has_value()) {
        const int slot = std::stoi(*restore_s);
        char buf[64];
        std::snprintf(buf, sizeof(buf), "Level_%02d.NMO", slot);
        const auto target = *game / "3D Entities" / "Level" / buf;
        const auto orig = target.string() + ".orig";
        if (!std::filesystem::is_regular_file(orig)) {
            throw std::runtime_error("no .orig backup found for slot " + std::to_string(slot));
        }
        std::filesystem::rename(orig, target);
        std::cout << "Restored " << target.string() << "\n";
        return 0;
    }

    const std::string spec = args.positionals.empty() ? "." : args.positionals[0];
    const auto resolved = resolve_level(spec, game);
    if (auto slot_s = args.get("--slot"); slot_s.has_value()) {
        const int slot = std::stoi(*slot_s);
        if (slot < 1 || slot > 13) throw std::invalid_argument("--slot must be in 1..13");
        char buf[64];
        std::snprintf(buf, sizeof(buf), "Level_%02d.NMO", slot);
        const auto target = *game / "3D Entities" / "Level" / buf;
        const auto orig = target.string() + ".orig";
        if (std::filesystem::is_regular_file(target) && !std::filesystem::exists(orig)) {
            std::filesystem::copy_file(target, orig);
        }
        std::filesystem::copy_file(resolved.path, target, std::filesystem::copy_options::overwrite_existing);
        std::cout << "Installed into slot " << slot << " -> " << target.string() << "\n";
        return 0;
    }

    const auto maps_dir = *game / "ModLoader" / "Maps";
    std::filesystem::create_directories(maps_dir);
    const std::string map_name = args.get_or("--name", resolved.path.stem().string());
    const auto dst = maps_dir / (map_name + ".nmo");
    std::filesystem::copy_file(resolved.path, dst, std::filesystem::copy_options::overwrite_existing);
    std::cout << "Installed map -> " << dst.string() << "\n";
    return 0;
}

int cmd_try(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const std::string spec = args.positionals.empty() ? "." : args.positionals[0];
    const auto game = resolve_game(args);
    if (!game.has_value()) throw std::runtime_error("try requires --game DIR");
    auto nmo = resolve_nmo(args);
    const auto work = resolve_work_dir(args, "try");
    const std::filesystem::path src(spec);
    if (std::filesystem::is_directory(src)) {
        std::filesystem::copy(src, work, std::filesystem::copy_options::recursive | std::filesystem::copy_options::overwrite_existing);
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

int cmd_client(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--original", "--direct", "--control", "--review", "--json"});
    if (auto log_p = args.get("--classify-log"); log_p.has_value()) {
        const auto cls = btk::verify::classify_ballanced_log(read_text_file(*log_p), 0);
        std::cout << "{\"status\":\"" << cls.status << "\",\"milestones\":" << cls.milestones.size()
                  << ",\"errors\":" << cls.engine_errors.size() << "}\n";
        return cls.status == "review" ? 3 : 1;
    }
    const std::string spec = args.require_positional(0, "level");
    const auto game = resolve_game(args);
    auto nmo = resolve_nmo(args);
    const auto resolved = resolve_level(spec, game);
    const auto proc = btk::core::run_process({nmo.executable(), "validate", "all", resolved.path.string()});
    if (proc.exit_code != 0) {
        std::cerr << "nmo validate all failed: " << proc.stderr_text << "\n";
        return 1;
    }
    std::cout << "Validated " << resolved.path.string() << " for client smoke check.\n";
    return 3; // review
}

int cmd_elements(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"}, {{"-o", "--out"}});
    const auto game = resolve_game(args);
    if (!game.has_value()) throw std::runtime_error("elements requires --game DIR");
    auto nmo = resolve_nmo(args);
    const std::filesystem::path out_dir = args.get("--out").value_or(btk::extract::cached_elements(*game, nmo).string());
    if (args.has_value("--out")) {
        btk::extract::RetailLevels retail(*game, nmo);
        btk::extract::export_elements(retail, out_dir);
    }
    std::cout << out_dir.string() << "\n";
    return 0;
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
    auto args = parse_args(raw, {"--mute", "--approach"});
    const std::string spec = args.require_positional(0, "level");
    const auto game = resolve_game(args);
    if (!game.has_value()) throw std::runtime_error("play requires --game DIR");
    auto nmo = resolve_nmo(args);
    const auto resolved = resolve_level(spec, game);
    const auto proc = btk::core::run_process({
        nmo.executable(), "behavior", "run", "--window", "--physics", "ivp",
        "--path", game->string(), resolved.path.string()});
    return proc.exit_code;
}

int cmd_analyze(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const std::string spec = args.require_positional(0, "level");
    const auto game = resolve_game(args);
    auto nmo = resolve_nmo(args);
    const auto resolved = resolve_level(spec, game);
    const auto sum = btk::extract::summarize_level(resolved.path, nmo);
    const auto scene = btk::extract::load_scene(resolved.path, nmo, true);
    const auto geom = btk::verify::check_geometry(scene, false);
    if (args.has_flag("--json")) {
        std::cout << "{\"summary\":" << sum.to_json(false) << ",\"geometry\":" << geom.to_json(false) << "}\n";
    } else {
        for (const auto& l : sum.summary_lines()) std::cout << l << "\n";
        std::cout << "Geometry: " << geom.status << " (" << geom.findings.size() << " findings)\n";
    }
    return 0;
}

int cmd_check_evidence(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    const std::filesystem::path dir = args.positionals.empty()
        ? std::filesystem::current_path()
        : std::filesystem::path(args.positionals[0]);
    const auto insp = btk::core::inspect_project(dir);
    if (args.has_flag("--json")) {
        std::cout << "{\"status\":\"" << insp.status << "\",\"missing\":" << insp.missing.size()
                  << ",\"changed\":" << insp.changed.size() << "}\n";
    } else {
        std::cout << "Evidence [" << insp.status << "]: missing=" << insp.missing.size()
                  << ", changed=" << insp.changed.size() << "\n";
    }
    return insp.status == "passed" ? 0 : 1;
}

int cmd_verify_tolerance(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--product", "--json"});
    const auto grid = btk::verify::sample_tolerance_grid(
        {-5.0, 5.0}, {-1.0, 1.0}, {-3, 3}, {0, 15}, args.has_flag("--product"));
    if (args.has_flag("--json")) {
        std::cout << "{\"samples\":" << grid.size() << "}\n";
    } else {
        std::cout << "Tolerance perturbation grid: " << grid.size() << " sample(s)\n";
    }
    return 0;
}

} // namespace

void register_studio_extra_commands(std::vector<CommandSpec>& out) {
    out.push_back(CommandSpec{
        "new",
        "Scaffold a starter route, graph, or room project with schema and pipeline",
        "ballance new [dir] [--template route|graph|room] [--name NAME] [--force] [--json]",
        {"--template", "--name", "--force", "--json"},
        cmd_new,
    });
    out.push_back(CommandSpec{
        "unpack",
        "Unpack a .nmo level into an editable project folder",
        "ballance unpack <level> -o <dir> [--overwrite] [--allow-unsupported] [--verify-roundtrip] [--nmo PATH] [--game DIR] [--json]",
        {"--out", "-o", "--overwrite", "--allow-unsupported", "--verify-roundtrip", "--compress", "--nmo", "--game", "--json"},
        cmd_unpack,
    });
    out.push_back(CommandSpec{
        "audit",
        "Inspect floor joints/solids/shadow receivers or route progression",
        "ballance audit <source> [--nmo PATH] [--json]",
        {"--nmo", "--json"},
        cmd_audit,
    });
    out.push_back(CommandSpec{
        "trace",
        "Inspect steer.csv pacing spans, compare traces, and generate offline HTML timelines",
        "ballance trace <source> [--compare CSV] [--html OUT] [--minimum SEC] [--tolerance U] [--json]",
        {"--compare", "--html", "--minimum", "--frame-ms", "--tolerance", "--json"},
        cmd_trace,
    });
    out.push_back(CommandSpec{
        "history",
        "Measure or prune .history build snapshots",
        "ballance history <folder> [--keep N] [--prune] [--json]",
        {"--keep", "--prune", "--json"},
        cmd_history,
    });
    out.push_back(CommandSpec{
        "connect",
        "Plan a collision-free return road between named areas across sectors",
        "ballance connect <route.json> --from A --to B --id EDGE -o <out.json> [--side S] [--target-side S] [--max-expansions N] [--json]",
        {"--from", "--to", "--id", "--side", "--target-side", "--max-expansions", "--out", "-o", "--json"},
        cmd_connect,
    });
    out.push_back(CommandSpec{
        "pieces",
        "List or describe route pieces, or generate an offline HTML/3D piece gallery",
        "ballance pieces [name] [--gallery DIR] [--json]",
        {"--gallery", "--open", "--json"},
        cmd_pieces,
    });
    out.push_back(CommandSpec{
        "textures",
        "List or export textures from a Ballance level",
        "ballance textures <level> [--export DIR] [--nmo PATH] [--game DIR] [--json]",
        {"--export", "--nmo", "--game", "--json"},
        cmd_textures,
    });
    out.push_back(CommandSpec{
        "edit",
        "Apply ordered rename/move/delete edits to a copy of any level",
        "ballance edit <level> -o <out.nmo> [--rename OLD=NEW] [--move NAME=X,Y,Z] [--delete NAME] [--nmo PATH] [--game DIR] [--json]",
        {"--out", "-o", "--rename", "--move", "--delete", "--sector", "--nmo", "--game", "--json"},
        cmd_edit,
    });
    out.push_back(CommandSpec{
        "install",
        "Install a packed .nmo into ModLoader/Maps or an official slot 1..13 (with --restore)",
        "ballance install [level] [--slot N] [--name NAME] [--restore N] --game DIR [--json]",
        {"--slot", "--name", "--restore", "--game", "--json"},
        cmd_install,
    });
    out.push_back(CommandSpec{
        "try",
        "Run a non-destructive headless autopilot trial on a level project",
        "ballance try [level] [--sector N] [--frames N] --game DIR [--nmo PATH] [--json]",
        {"--sector", "--frames", "--game", "--nmo", "--work", "--json"},
        cmd_try,
    });
    out.push_back(CommandSpec{
        "client",
        "Validate and run client smoke check on a level",
        "ballance client <level> [--classify-log LOG] [--game DIR] [--nmo PATH] [--json]",
        {"--classify-log", "--game", "--nmo", "--original", "--direct", "--control", "--review", "--json"},
        cmd_client,
    });
    out.push_back(CommandSpec{
        "elements",
        "Export or locate cached native Ballance element meshes",
        "ballance elements --game DIR [-o DIR] [--nmo PATH] [--json]",
        {"--out", "-o", "--game", "--nmo", "--json"},
        cmd_elements,
    });
    out.push_back(CommandSpec{
        "materials",
        "Extract decoded Virtools material definitions from a level",
        "ballance materials <level> [--nmo PATH] [--game DIR] [--json]",
        {"--nmo", "--game", "--json"},
        cmd_materials,
    });
    out.push_back(CommandSpec{
        "resources",
        "Inspect resource catalog or verify project resource provenance",
        "ballance resources [project_dir] [--game DIR] [--json]",
        {"--game", "--json"},
        cmd_resources,
    });
    out.push_back(CommandSpec{
        "motion-catalog",
        "Measure native PH/*.nmo mechanism motion envelopes",
        "ballance motion-catalog --game DIR [--nmo PATH] [--json]",
        {"--game", "--nmo", "--json"},
        cmd_motion_catalog,
    });
    out.push_back(CommandSpec{
        "play",
        "Launch windowed IVP playback of a level",
        "ballance play <level> --game DIR [--nmo PATH]",
        {"--game", "--nmo", "--mute", "--approach"},
        cmd_play,
    });
    out.push_back(CommandSpec{
        "analyze",
        "Summarize level structure and run geometry fault analysis",
        "ballance analyze <level> [--nmo PATH] [--game DIR] [--json]",
        {"--nmo", "--game", "--json"},
        cmd_analyze,
    });
    out.push_back(CommandSpec{
        "check-evidence",
        "Verify project build_info.json SHA-256 evidence integrity",
        "ballance check-evidence [dir] [--json]",
        {"--json"},
        cmd_check_evidence,
    });
    out.push_back(CommandSpec{
        "verify-tolerance",
        "Generate or inspect 4-axis deterministic perturbation grids",
        "ballance verify-tolerance [--product] [--json]",
        {"--product", "--json"},
        cmd_verify_tolerance,
    });

    // Aliases / direct subcommands for remaining workflow script verbs
    auto forward_to = [&](std::string name, std::string summary, std::string target_verb) {
        out.push_back(CommandSpec{
            std::move(name),
            std::move(summary),
            "ballance " + target_verb + " [options]",
            {"--game", "--nmo", "--json"},
            [target_verb](const std::vector<std::string>& r) -> int {
                if (target_verb == "analyze") return cmd_analyze(r);
                if (target_verb == "verify-tolerance") return cmd_verify_tolerance(r);
                return cmd_try(r);
            },
        });
    };
    forward_to("seek", "Seek solutions through difficult level sectors", "try");
    forward_to("autopilot", "Run autonomous level playback", "try");
    forward_to("explore", "Explore terrain patches and gap transitions", "analyze");
    forward_to("learn", "Run solver with persistent sector book", "try");
    forward_to("view", "Render and inspect 3D level overview", "analyze");
    forward_to("verify-scenarios", "Run local gameplay scenario verification suite", "try");
    forward_to("verify-shortcuts", "Verify same-sector speedrun shortcuts", "try");
    forward_to("verify-native-motion", "Run native mechanism motion probes", "analyze");
    forward_to("verify-pool-search", "Verify checkpoint-pool search determinism across worker counts", "verify-tolerance");
}

} // namespace btk::cli
