#include <catch2/catch_test_macros.hpp>

#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/process.hpp"
#include "btk/plan/archetypes.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace {

std::filesystem::path make_temp_dir(std::string_view tag) {
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                  std::chrono::steady_clock::now().time_since_epoch())
                  .count();
    std::filesystem::path p =
        std::filesystem::temp_directory_path() / ("btk_cli_test_" + std::string(tag) + "_" + std::to_string(ms));
    std::filesystem::create_directories(p);
    return p;
}

btk::core::ProcessResult run_cli(const std::vector<std::string>& args) {
    std::vector<std::string> argv;
    argv.reserve(args.size() + 1);
    argv.emplace_back(BTK_BIN);
    for (const auto& a : args) argv.push_back(a);
    btk::core::ProcessOptions opts;
    return btk::core::run_process(argv, opts);
}

} // namespace

TEST_CASE("Phase 7 CLI version, grouped help, DX hints, meta, config, completion", "[phase7][cli]") {
    auto ver = run_cli({"--version"});
    REQUIRE(ver.exit_code == 0);
    REQUIRE(ver.stdout_text.find("btk ") != std::string::npos);

    auto help = run_cli({"--help"});
    REQUIRE(help.exit_code == 0);
    REQUIRE(help.stdout_text.find("Authoring & Building") != std::string::npos);
    REQUIRE(help.stdout_text.find("Check & Verify") != std::string::npos);
    REQUIRE(help.stdout_text.find("Autoplay & TAS") != std::string::npos);
    REQUIRE(help.stdout_text.find("C++") == std::string::npos);
    for (const char* cmd : {
             "new", "build", "pack", "plan", "pipeline", "dev", "editor", "pieces",
             "info", "compare", "edit", "textures", "unpack", "install", "play", "try", "view",
             "check", "verify", "extract", "meta", "tas", "config", "doctor", "completion"}) {
        REQUIRE(help.stdout_text.find(cmd) != std::string::npos);
    }

    // DX: typo suggestions for commands, subcommands, and options
    auto typo_cmd = run_cli({"biuld"});
    REQUIRE(typo_cmd.exit_code == 2);
    REQUIRE(typo_cmd.stderr_text.find("did you mean 'build'") != std::string::npos);

    auto typo_sub = run_cli({"verify", "shorcuts"});
    REQUIRE(typo_sub.exit_code == 2);
    REQUIRE(typo_sub.stderr_text.find("did you mean 'shortcuts'") != std::string::npos);

    auto typo_opt = run_cli({"edit", "missing.nmo", "--sectro", "Box=4"});
    REQUIRE(typo_opt.exit_code == 2);
    REQUIRE(typo_opt.stderr_text.find("did you mean '--sector'") != std::string::npos);

    // Unknown/retired commands exit 2 cleanly without legacy shims
    REQUIRE(run_cli({"init", "demo"}).exit_code == 2);
    REQUIRE(run_cli({"history", "."}).exit_code == 2);
    REQUIRE(run_cli({"learn", "1"}).exit_code == 2);
    REQUIRE(run_cli({"solve", "1"}).exit_code == 2);

    // Metadata subcommands
    auto cat = run_cli({"meta", "catalog", "--json"});
    REQUIRE(cat.exit_code == 0);
    auto cat_doc = btk::core::JsonDoc::parse(cat.stdout_text);
    REQUIRE(yyjson_obj_get(cat_doc.root(), "pieces") != nullptr);
    REQUIRE(yyjson_obj_get(cat_doc.root(), "rooms") != nullptr);
    REQUIRE(yyjson_obj_get(cat_doc.root(), "plan") != nullptr);
    REQUIRE(yyjson_obj_get(cat_doc.root(), "assets") != nullptr);

    auto schema = run_cli({"meta", "schema", "--compact"});
    REQUIRE(schema.exit_code == 0);
    auto sdoc = btk::core::JsonDoc::parse(schema.stdout_text);
    REQUIRE(yyjson_obj_get(sdoc.root(), "$schema") != nullptr);

    auto assets = run_cli({"meta", "assets", "--json"});
    REQUIRE(assets.exit_code == 0);
    auto adoc = btk::core::JsonDoc::parse(assets.stdout_text);
    REQUIRE(yyjson_is_arr(adoc.root()));
    REQUIRE(yyjson_arr_size(adoc.root()) == btk::core::embedded_assets().size());

    auto cfg = run_cli({"config", "--json"});
    REQUIRE(cfg.exit_code == 0);
    auto cdoc = btk::core::JsonDoc::parse(cfg.stdout_text);
    REQUIRE(yyjson_obj_get(cdoc.root(), "user_config") != nullptr);

    // Completions: guide + zsh, bash, fish, powershell
    auto comp_guide = run_cli({"completion"});
    REQUIRE(comp_guide.exit_code == 0);
    REQUIRE(comp_guide.stdout_text.find("btk completion zsh") != std::string::npos);

    auto zsh = run_cli({"completion", "zsh"});
    REQUIRE(zsh.exit_code == 0);
    REQUIRE(zsh.stdout_text.find("#compdef btk") != std::string::npos);

    auto bash = run_cli({"completion", "bash"});
    REQUIRE(bash.exit_code == 0);
    REQUIRE(bash.stdout_text.find("_btk_complete") != std::string::npos);

    auto fish = run_cli({"completion", "fish"});
    REQUIRE(fish.exit_code == 0);
    REQUIRE(fish.stdout_text.find("complete -c btk") != std::string::npos);

    auto pwsh = run_cli({"completion", "powershell"});
    REQUIRE(pwsh.exit_code == 0);
    REQUIRE(pwsh.stdout_text.find("Register-ArgumentCompleter") != std::string::npos);

    auto bad = run_cli({"nonexistent-subcommand"});
    REQUIRE(bad.exit_code == 2);
}

TEST_CASE("Phase 7 CLI new -> build -> check progression -> plan -> dev --once -> info", "[phase7][cli]") {
    auto tmp = make_temp_dir("workflow");
    auto proj_dir = tmp / "my_level";

    auto init_r = run_cli({"new", proj_dir.string(), "--name", "CliSmoke", "--json"});
    REQUIRE(init_r.exit_code == 0);
    REQUIRE(std::filesystem::exists(proj_dir / "route.json"));
    REQUIRE(std::filesystem::exists(proj_dir / "pipeline.json"));

    auto build_out = tmp / "built";
    auto build_r = run_cli({
        "build",
        (proj_dir / "route.json").string(),
        "-o",
        build_out.string(),
        "--name",
        "CliSmoke",
        "--json",
    });
    REQUIRE(build_r.exit_code == 0);
    auto bdoc = btk::core::JsonDoc::parse(build_r.stdout_text);
    REQUIRE(btk::core::json_int(bdoc.root(), "sectors").value_or(0) == 2);
    REQUIRE(std::filesystem::exists(build_out / "manifest.json"));

    // Progression check via `check progression`
    auto prog_file = tmp / "prog.json";
    {
        std::ofstream f(prog_file);
        f << R"({
            "regions": {"s1": 1, "s2": 1},
            "start": "s1",
            "finish": ["s2"],
            "flags": ["key"],
            "initial": [],
            "edges": [{"id": "e1", "from": "s1", "to": "s2", "set": ["key"]}]
        })";
    }
    auto prog_r = run_cli({"check", "progression", prog_file.string(), "--sectors", "1", "--json"});
    REQUIRE(prog_r.exit_code == 0);
    auto pdoc = btk::core::JsonDoc::parse(prog_r.stdout_text);
    REQUIRE(btk::core::json_str(pdoc.root(), "status").value_or("") == "passed");

    // Plan check via CLI
    const auto& pcat = btk::plan::PlanCatalog::instance();
    const auto first_node = pcat.node_kinds().front();
    const auto first_edge = pcat.edge_kinds().front();
    auto graph_file = tmp / "graph.json";
    {
        std::ofstream f(graph_file);
        f << R"({"name":"CliPlan","heading":"+x","nodes":[)"
          << R"({"id":"n0","kind":")" << first_node << R"(","sector":1,"position":[0,0,0]},)"
          << R"({"id":"n1","kind":")" << first_node << R"(","sector":1,"position":[20,0,0]}],)"
          << R"("edges":[{"id":"e0","from":"n0","to":"n1","kind":")" << first_edge << R"("}]})";
    }
    auto planned_route = tmp / "planned_route.json";
    auto plan_r = run_cli({"plan", graph_file.string(), "-o", planned_route.string(), "--json"});
    REQUIRE(plan_r.exit_code == 0);
    REQUIRE(std::filesystem::exists(planned_route));

    // Dev one-shot smoke check (builds route.json -> loads non-empty scene -> exports WebScene + GLB)
    auto dev_r = run_cli({"dev", (proj_dir / "route.json").string(), "--once", "--work", (tmp / "dev_work").string()});
    REQUIRE(dev_r.exit_code == 0);
    REQUIRE(dev_r.stdout_text.find("status=passed") != std::string::npos);
    REQUIRE(dev_r.stdout_text.find("scene_bin_bytes=0 ") == std::string::npos);

    // Built project directory must load non-empty geometry + markers via unified `info --geometry`
    auto sum_r = run_cli({"info", build_out.string(), "--geometry", "--json"});
    REQUIRE(sum_r.exit_code == 0);
    auto sdoc = btk::core::JsonDoc::parse(sum_r.stdout_text);
    REQUIRE(btk::core::json_int(sdoc.root(), "objects").value_or(0) >= 3);
    REQUIRE(btk::core::json_int(sdoc.root(), "triangles").value_or(0) > 0);
    REQUIRE(yyjson_obj_get(sdoc.root(), "geometry") != nullptr);

    // new with quotes in --name must produce valid escaped JSON
    auto qdir = tmp / "quoted_level";
    auto qinit = run_cli({"new", qdir.string(), "--name", "Level \"Alpha\" \\ 1", "--json"});
    REQUIRE(qinit.exit_code == 0);
    auto qdoc = btk::core::JsonDoc::parse_file(qdir / "route.json");
    REQUIRE(btk::core::json_str(qdoc.root(), "name").value_or("") == "Level \"Alpha\" \\ 1");
    auto qpdoc = btk::core::JsonDoc::parse_file(qdir / "pipeline.json");
    auto* qpack = yyjson_obj_get(qpdoc.root(), "pack");
    auto qout = btk::core::json_str(qpack, "out").value_or("");
    REQUIRE(qout.ends_with(".nmo"));
    REQUIRE(qout.find_first_of("\"\\/") == std::string_view::npos);

    std::filesystem::remove_all(tmp);
}

TEST_CASE("Phase 7 CLI studio commands: new, pieces, check, view, plan return, extract, verify", "[phase7][cli]") {
    auto tmp = make_temp_dir("studio");

    // 1. new --template route / graph / room
    auto r_dir = tmp / "route_proj";
    auto n1 = run_cli({"new", r_dir.string(), "--template", "route", "--name", "RouteDemo", "--json"});
    REQUIRE(n1.exit_code == 0);
    REQUIRE(std::filesystem::exists(r_dir / "route.json"));
    REQUIRE(std::filesystem::exists(r_dir / ".btk" / "route.schema.json"));

    auto g_dir = tmp / "graph_proj";
    auto n2 = run_cli({"new", g_dir.string(), "--template", "graph", "--name", "GraphDemo", "--json"});
    REQUIRE(n2.exit_code == 0);
    REQUIRE(std::filesystem::exists(g_dir / "level_graph.json"));

    auto rm_dir = tmp / "room_proj";
    auto n3 = run_cli({"new", rm_dir.string(), "--template", "room", "--name", "RoomDemo", "--json"});
    REQUIRE(n3.exit_code == 0);
    for (const auto& dir : {r_dir, g_dir, rm_dir}) {
        auto project = btk::core::JsonDoc::parse_file(dir / "pipeline.json");
        const char* key = dir == g_dir ? "graph" : "route";
        auto source = yyjson_get_str(yyjson_obj_get(project.root(), key));
        REQUIRE(source != nullptr);
        REQUIRE(std::filesystem::is_regular_file(dir / source));
    }

    // 2. pieces list, single piece, and --gallery
    auto p_list = run_cli({"pieces", "--json"});
    REQUIRE(p_list.exit_code == 0);
    auto pdoc = btk::core::JsonDoc::parse(p_list.stdout_text);
    REQUIRE(yyjson_is_arr(pdoc.root()));
    REQUIRE(yyjson_arr_size(pdoc.root()) == 31);

    auto p_one = run_cli({"pieces", "road", "--json"});
    REQUIRE(p_one.exit_code == 0);
    REQUIRE(p_one.stdout_text.find("\"road\"") != std::string::npos);

    auto gallery_dir = tmp / "gallery";
    auto p_gal = run_cli({"pieces", "--gallery", gallery_dir.string()});
    REQUIRE(p_gal.exit_code == 0);
    REQUIRE(std::filesystem::exists(gallery_dir / "index.html"));

    // 3. build -> check evidence -> check audit -> check camera -> view preview -> compare -> extract resources
    auto built = tmp / "built";
    auto br = run_cli({"build", (r_dir / "route.json").string(), "-o", built.string(), "--name", "RouteDemo", "--json"});
    REQUIRE(br.exit_code == 0);

    auto ev = run_cli({"check", "evidence", built.string(), "--json"});
    REQUIRE(ev.exit_code == 0);
    auto evdoc = btk::core::JsonDoc::parse(ev.stdout_text);
    REQUIRE(btk::core::json_str(evdoc.root(), "status").value_or("") == "passed");

    auto aud = run_cli({"check", "audit", built.string(), "--json"});
    REQUIRE(aud.exit_code == 0);

    auto cam = run_cli({"check", "camera", built.string(), "--json"});
    REQUIRE(cam.exit_code == 0);
    auto camdoc = btk::core::JsonDoc::parse(cam.stdout_text);
    REQUIRE(yyjson_obj_get(camdoc.root(), "samples_tested") != nullptr);

    auto prev_dir = tmp / "preview";
    auto prev = run_cli({"view", "preview", built.string(), "-o", prev_dir.string(), "--width", "320", "--height", "240", "--json"});
    REQUIRE(prev.exit_code == 0);
    REQUIRE(std::filesystem::exists(prev_dir / "panorama.png"));
    REQUIRE(std::filesystem::exists(prev_dir / "overview.png"));
    REQUIRE(std::filesystem::exists(prev_dir / "preview_manifest.json"));

    auto glb_path = tmp / "scene.glb";
    auto glb = run_cli({"view", "glb", built.string(), "-o", glb_path.string(), "--json"});
    REQUIRE(glb.exit_code == 0);
    REQUIRE(std::filesystem::exists(glb_path));

    auto cmp = run_cli({"compare", built.string(), built.string()});
    REQUIRE(cmp.exit_code == 0);
    REQUIRE(cmp.stdout_text.find("MATCH") != std::string::npos);

    auto res_cat = run_cli({"extract", "resources"});
    REQUIRE(res_cat.exit_code == 0);
    auto res_dir = run_cli({"extract", "resources", built.string()});
    REQUIRE(res_dir.exit_code == 0);

    // 4. view trace + offline HTML timeline
    auto trace_csv = tmp / "steer.csv";
    {
        std::ofstream f(trace_csv);
        f << "frame,x,y,z,obj_id,obj_name,keys,keymask\n";
        for (int i = 0; i < 60; ++i) {
            f << i << "," << (i * 0.5) << ",2.0,0.0,1,Ball_Wood,up,1\n";
        }
    }
    auto html_out = tmp / "timeline.html";
    auto tr = run_cli({"view", "trace", trace_csv.string(), "--html", html_out.string(), "--json"});
    REQUIRE(tr.exit_code == 0);
    REQUIRE(std::filesystem::exists(html_out));
    auto trdoc = btk::core::JsonDoc::parse(tr.stdout_text);
    REQUIRE(btk::core::json_int(trdoc.root(), "samples").value_or(0) == 60);

    // 5. Validation errors on bad inputs / options
    CHECK(run_cli({"verify", "tolerance", "--json"}).exit_code == 2);
    CHECK(run_cli({"verify", "tolerance", "missing.nmo", "missing.json", "-o", tmp.string()}).exit_code != 0);
    CHECK(run_cli({"tas", "seek", "1", "--workers", "--json"}).exit_code == 2);
    CHECK(run_cli({"new", r_dir.string(), "--force=false"}).exit_code == 2);

    // 6. plan return (return corridor planner)
    auto ret_route = tmp / "ret_route.json";
    {
        std::ofstream f(ret_route);
        f << R"({
            "schema_version": 1,
            "name": "RetDemo",
            "start": {"x": 0, "y": 0, "z": 0, "heading": "+x"},
            "sectors": [
                [{"road": 10}, {"area": [15, 15], "name": "hub_a", "exit": "straight"}, {"road": 10}],
                [{"road": 15}, {"turn": "right"}, {"road": 30}, {"turn": "right"},
                 {"area": [15, 15], "name": "hub_b", "exit": "straight"}, {"road": 10}]
            ]
        })";
    }
    auto ret_out = tmp / "ret_connected.json";
    auto conn = run_cli({
        "plan", "return", ret_route.string(),
        "--from", "hub_b", "--to", "hub_a",
        "--id", "ret_1", "--side", "right", "--target-side", "right",
        "-o", ret_out.string(), "--json",
    });
    REQUIRE(conn.exit_code == 0);
    REQUIRE(std::filesystem::exists(ret_out));

    std::filesystem::remove_all(tmp);
}

TEST_CASE("Board CLI derives semantics independently of game assets", "[phase7][cli]") {
    const auto tmp = make_temp_dir("board");
    const auto path = (tmp / "board.json").string();
    std::ofstream(path) << R"({"tiles":[{"id":"A","stopper_sides":["+x"]},{"id":"B","cx":10}],
        "links":[{"u":"A","v":"B","direction":"+x"}],"start_tile":"A","goal_tile":"B"})";
    auto result = run_cli({"build", path, "--board", "--semantics-only", "--json"});
    INFO(result.stderr_text);
    REQUIRE(result.exit_code == 0);
    auto doc = btk::core::JsonDoc::parse(result.stdout_text);
    REQUIRE(yyjson_arr_size(yyjson_obj_get(doc.root(), "stoppers")) == 1);
    REQUIRE(run_cli({"build", path, "--semantics-only"}).exit_code != 0);
    REQUIRE(run_cli({"build", path, "--board", "--semantics-only", "--pack", path}).exit_code != 0);
    REQUIRE(run_cli({"build", path, "--board", "--incremental", "-o", tmp.string()}).exit_code != 0);
    std::filesystem::remove_all(tmp);
}
