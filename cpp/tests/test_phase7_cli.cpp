#include <catch2/catch_test_macros.hpp>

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
    argv.emplace_back(BTK_BALLANCE_BIN);
    for (const auto& a : args) argv.push_back(a);
    btk::core::ProcessOptions opts;
    return btk::core::run_process(argv, opts);
}

} // namespace

TEST_CASE("Phase 7 CLI version, help, catalog, schema, assets, config, completion", "[phase7][cli]") {
    auto ver = run_cli({"--version"});
    REQUIRE(ver.exit_code == 0);
    REQUIRE(ver.stdout_text.find("ballance ") != std::string::npos);

    auto help = run_cli({"--help"});
    REQUIRE(help.exit_code == 0);
    REQUIRE(help.stdout_text.find("solve") != std::string::npos);
    REQUIRE(help.stdout_text.find("build") != std::string::npos);
    REQUIRE(help.stdout_text.find("dev") != std::string::npos);

    auto cat = run_cli({"catalog", "--json"});
    REQUIRE(cat.exit_code == 0);
    auto cat_doc = btk::core::JsonDoc::parse(cat.stdout_text);
    REQUIRE(yyjson_obj_get(cat_doc.root(), "pieces") != nullptr);
    REQUIRE(yyjson_obj_get(cat_doc.root(), "rooms") != nullptr);
    REQUIRE(yyjson_obj_get(cat_doc.root(), "plan") != nullptr);
    REQUIRE(yyjson_obj_get(cat_doc.root(), "assets") != nullptr);

    auto schema = run_cli({"schema", "--compact"});
    REQUIRE(schema.exit_code == 0);
    auto sdoc = btk::core::JsonDoc::parse(schema.stdout_text);
    REQUIRE(yyjson_obj_get(sdoc.root(), "$schema") != nullptr);

    auto assets = run_cli({"assets", "--json"});
    REQUIRE(assets.exit_code == 0);
    auto adoc = btk::core::JsonDoc::parse(assets.stdout_text);
    REQUIRE(yyjson_is_arr(adoc.root()));
    REQUIRE(yyjson_arr_size(adoc.root()) == 18);

    auto cfg = run_cli({"config", "--json"});
    REQUIRE(cfg.exit_code == 0);
    auto cdoc = btk::core::JsonDoc::parse(cfg.stdout_text);
    REQUIRE(yyjson_obj_get(cdoc.root(), "user_config") != nullptr);

    auto zsh = run_cli({"completion", "zsh"});
    REQUIRE(zsh.exit_code == 0);
    REQUIRE(zsh.stdout_text.find("#compdef ballance") != std::string::npos);

    auto bash = run_cli({"completion", "bash"});
    REQUIRE(bash.exit_code == 0);
    REQUIRE(bash.stdout_text.find("_ballance_complete") != std::string::npos);

    auto fish = run_cli({"completion", "fish"});
    REQUIRE(fish.exit_code == 0);
    REQUIRE(fish.stdout_text.find("complete -c ballance") != std::string::npos);

    auto bad = run_cli({"nonexistent-subcommand"});
    REQUIRE(bad.exit_code == 2);
}

TEST_CASE("Phase 7 CLI init -> build -> progression -> plan -> dev --once", "[phase7][cli]") {
    auto tmp = make_temp_dir("workflow");
    auto proj_dir = tmp / "my_level";

    auto init_r = run_cli({"init", proj_dir.string(), "--name", "CliSmoke", "--json"});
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
    REQUIRE(btk::core::json_int(bdoc.root(), "sectors").value_or(0) == 1);
    REQUIRE(std::filesystem::exists(build_out / "manifest.json"));

    // Progression check via CLI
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
    auto prog_r = run_cli({"progression", prog_file.string(), "--sectors", "1", "--json"});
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

    // Built project directory must load non-empty geometry + markers via CLI summary
    auto sum_r = run_cli({"summary", build_out.string(), "--json"});
    REQUIRE(sum_r.exit_code == 0);
    auto sdoc = btk::core::JsonDoc::parse(sum_r.stdout_text);
    REQUIRE(btk::core::json_int(sdoc.root(), "objects").value_or(0) >= 3);
    REQUIRE(btk::core::json_int(sdoc.root(), "triangles").value_or(0) > 0);

    // init with quotes in --name must produce valid escaped JSON
    auto qdir = tmp / "quoted_level";
    auto qinit = run_cli({"init", qdir.string(), "--name", "Level \"Alpha\" \\ 1", "--json"});
    REQUIRE(qinit.exit_code == 0);
    std::ifstream qrf(qdir / "route.json");
    std::string qtext((std::istreambuf_iterator<char>(qrf)), std::istreambuf_iterator<char>());
    auto qdoc = btk::core::JsonDoc::parse(qtext);
    REQUIRE(btk::core::json_str(qdoc.root(), "name").value_or("") == "Level \"Alpha\" \\ 1");

    std::filesystem::remove_all(tmp);
}
