#include <nanobind/nanobind.h>
#include <nanobind/stl/filesystem.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include "btk/autoplay/solve.hpp"
#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/nmo.hpp"
#include "btk/core/version.hpp"
#include "btk/extract/scene.hpp"
#include "btk/plan/compiler.hpp"
#include "btk/route/layout.hpp"
#include "btk/route/progression.hpp"
#include "btk/route/schema.hpp"
#include "btk/verify/compare.hpp"
#include "btk/verify/report.hpp"
#include "btk/verify/shadow_render.hpp"

namespace nb = nanobind;

NB_MODULE(_btk_native, m) {
    m.doc() = "Native bindings for BallanceToolkit";
    m.attr("__version__") = btk::core::kToolkitVersion;

    m.def("embedded_asset_paths", []() {
        std::vector<std::string> out;
        for (const auto& a : btk::core::embedded_assets()) {
            out.emplace_back(a.logical_path);
        }
        return out;
    });

    m.def("build_route_schema_json", &btk::route::build_route_schema_json, nb::arg("pretty") = true);

    m.def(
        "build_route",
        [](const std::filesystem::path& route_json,
           const std::filesystem::path& out_dir,
           const std::string& name,
           const std::optional<std::filesystem::path>& elements_dir,
           bool incremental) {
            btk::route::BuildRouteOptions opts;
            opts.name = name;
            opts.elements_dir = elements_dir;
            opts.incremental = incremental;
            auto res = btk::route::build_route_file(route_json, out_dir, opts);
            nb::dict d;
            d["exit_code"] = res.exit_code;
            d["manifest"] = res.manifest_path.string();
            d["sectors"] = res.sector_count;
            d["objects"] = res.object_count;
            d["warnings"] = res.warnings;
            return d;
        },
        nb::arg("route_json"),
        nb::arg("out_dir"),
        nb::arg("name") = "Level",
        nb::arg("elements_dir") = std::nullopt,
        nb::arg("incremental") = false);

    m.def(
        "plan_level_graph",
        [](const std::filesystem::path& graph_json, int max_expansions) {
            auto res = btk::plan::plan_level_graph_file(graph_json, max_expansions);
            nb::dict d;
            d["route_json"] = res.route_json;
            d["graph_sha256"] = res.graph_sha256;
            d["planner_id"] = res.planner_id;
            d["sectors"] = res.sectors;
            return d;
        },
        nb::arg("graph_json"),
        nb::arg("max_expansions") = 4000);

    m.def(
        "analyze_progression_json",
        [](const std::string& spec_json, std::optional<int> sectors, int limit) {
            auto doc = btk::core::JsonDoc::parse(spec_json);
            return btk::route::analyze_progression(doc.root(), sectors, limit).to_json(true);
        },
        nb::arg("spec_json"),
        nb::arg("sectors") = std::nullopt,
        nb::arg("limit") = 50000);

    m.def(
        "verify_shadow_geometry_json",
        [](const std::filesystem::path& level_path, const std::optional<std::string>& nmo_exe) {
            btk::core::Nmo nmo(nmo_exe);
            auto scene = btk::extract::load_scene(level_path, nmo, true);
            return btk::verify::verify_shadow_geometry(scene).to_json(true);
        },
        nb::arg("level_path"),
        nb::arg("nmo_exe") = std::nullopt);

    m.def(
        "compare_nmo_json",
        [](const std::filesystem::path& a,
           const std::filesystem::path& b,
           const std::optional<std::string>& nmo_exe,
           double pos_tol) {
            btk::core::Nmo nmo(nmo_exe);
            return btk::verify::compare_nmo_files(nmo, a, b, pos_tol).to_json(true);
        },
        nb::arg("a"),
        nb::arg("b"),
        nb::arg("nmo_exe") = std::nullopt,
        nb::arg("pos_tol") = 1e-4);

    m.def(
        "solve_level",
        [](const std::filesystem::path& level_nmo,
           const std::filesystem::path& game_dir,
           const std::filesystem::path& work_dir,
           const std::optional<std::string>& nmo_exe,
           int workers,
           int tries,
           bool race,
           bool shorten) {
            btk::autoplay::SolverConfig cfg;
            cfg.nmo = btk::core::Nmo(nmo_exe);
            cfg.game = game_dir;
            cfg.level_nmo = level_nmo;
            cfg.work = work_dir;
            cfg.workers = workers;
            btk::autoplay::SolveOptions opts;
            opts.tries = tries;
            opts.race = race;
            opts.shorten = shorten;
            btk::autoplay::Solver solver(std::move(cfg));
            auto sol = solver.solve(opts);
            nb::dict d;
            d["finished"] = sol.finished;
            d["frame"] = sol.frame;
            d["legs"] = sol.legs.size();
            d["commands"] = sol.commands();
            return d;
        },
        nb::arg("level_nmo"),
        nb::arg("game_dir"),
        nb::arg("work_dir"),
        nb::arg("nmo_exe") = std::nullopt,
        nb::arg("workers") = 4,
        nb::arg("tries") = 20000,
        nb::arg("race") = true,
        nb::arg("shorten") = true);
}
