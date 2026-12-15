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
#include "btk/extract/check.hpp"
#include "btk/extract/release.hpp"
#include "btk/extract/scene.hpp"
#include "btk/extract/summary.hpp"
#include "btk/extract/unpack.hpp"
#include "btk/plan/compiler.hpp"
#include "btk/plan/returns.hpp"
#include "btk/rooms/compile.hpp"
#include "btk/route/layout.hpp"
#include "btk/route/progression.hpp"
#include "btk/route/schema.hpp"
#include "btk/verify/camera_occlusion.hpp"
#include "btk/verify/compare.hpp"
#include "btk/verify/geometry.hpp"
#include "btk/verify/report.hpp"
#include "btk/verify/shadow_render.hpp"
#include "btk/verify/traces.hpp"
#include "btk/view/diagnostic_export.hpp"
#include "btk/view/preview.hpp"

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

    m.def(
        "check_level_json",
        [](const std::filesystem::path& level_path, const std::optional<std::string>& nmo_exe) {
            btk::core::Nmo nmo(nmo_exe);
            return btk::extract::check_level(level_path, nmo).to_json(level_path, true);
        },
        nb::arg("level_path"),
        nb::arg("nmo_exe") = std::nullopt);

    m.def(
        "summarize_level_json",
        [](const std::filesystem::path& level_path,
           const std::optional<std::string>& nmo_exe,
           const std::optional<std::filesystem::path>& game_dir) {
            btk::core::Nmo nmo(nmo_exe);
            return btk::extract::summarize_level(level_path, nmo, game_dir).to_json(true);
        },
        nb::arg("level_path"),
        nb::arg("nmo_exe") = std::nullopt,
        nb::arg("game_dir") = std::nullopt);

    m.def(
        "unpack_level_json",
        [](const std::filesystem::path& source,
           const std::filesystem::path& out_dir,
           const std::optional<std::string>& nmo_exe,
           bool overwrite,
           bool allow_unsupported) {
            btk::core::Nmo nmo(nmo_exe);
            btk::extract::UnpackOptions opts;
            opts.overwrite = overwrite;
            opts.allow_unsupported = allow_unsupported;
            return btk::extract::unpack_level(source, out_dir, nmo, opts).to_json(true);
        },
        nb::arg("source"),
        nb::arg("out_dir"),
        nb::arg("nmo_exe") = std::nullopt,
        nb::arg("overwrite") = false,
        nb::arg("allow_unsupported") = false);

    m.def(
        "pack_release_json",
        [](const std::filesystem::path& folder,
           const std::filesystem::path& output,
           const std::optional<std::string>& nmo_exe,
           int compress,
           bool optimize,
           bool check,
           bool strict) {
            btk::core::Nmo nmo(nmo_exe);
            btk::extract::ReleasePackOptions opts;
            opts.compress = compress;
            opts.optimize = optimize;
            opts.check = check;
            opts.strict = strict;
            return btk::extract::pack_release(folder, output, nmo, opts).to_json(true);
        },
        nb::arg("folder"),
        nb::arg("output"),
        nb::arg("nmo_exe") = std::nullopt,
        nb::arg("compress") = 9,
        nb::arg("optimize") = true,
        nb::arg("check") = true,
        nb::arg("strict") = false);

    m.def(
        "compile_board_json",
        [](const std::string& board_json, const std::filesystem::path& out_dir) {
            auto doc = btk::core::JsonDoc::parse(board_json);
            auto board = btk::rooms::parse_board_spec(doc.root());
            auto res = btk::rooms::compile_board(board, out_dir);
            nb::dict d;
            d["manifest"] = res.manifest_path.string();
            d["semantics"] = res.semantics_path.string();
            d["objects"] = res.object_count;
            d["floor_chunks"] = res.floor_chunks;
            d["wall_chunks"] = res.wall_chunks;
            d["stopper_chunks"] = res.stopper_chunks;
            d["warnings"] = res.warnings;
            return d;
        },
        nb::arg("board_json"),
        nb::arg("out_dir"));

    m.def(
        "plan_return_json",
        [](const std::string& route_json,
           const std::string& source_name,
           const std::string& target_name,
           const std::string& edge_id,
           const std::optional<std::string>& side,
           const std::optional<std::string>& target_side,
           int max_expansions) {
            auto doc = btk::core::JsonDoc::parse(route_json);
            auto res = btk::plan::plan_return(
                doc.root(), source_name, target_name, edge_id, side, target_side, max_expansions);
            nb::dict d;
            d["route_json"] = res.updated_route_json;
            d["edge_id"] = res.preview.edge_id;
            d["length"] = res.preview.length;
            d["expanded"] = res.preview.expanded;
            return d;
        },
        nb::arg("route_json"),
        nb::arg("source_name"),
        nb::arg("target_name"),
        nb::arg("edge_id"),
        nb::arg("side") = std::nullopt,
        nb::arg("target_side") = std::nullopt,
        nb::arg("max_expansions") = 1200);

    m.def(
        "check_geometry_json",
        [](const std::filesystem::path& level_path,
           const std::optional<std::string>& nmo_exe,
           bool strict) {
            btk::core::Nmo nmo(nmo_exe);
            auto scene = btk::extract::load_scene(level_path, nmo, true);
            return btk::verify::check_geometry(scene, strict).to_json(true);
        },
        nb::arg("level_path"),
        nb::arg("nmo_exe") = std::nullopt,
        nb::arg("strict") = false);

    m.def(
        "analyze_camera_4way_json",
        [](const std::filesystem::path& level_path,
           const std::optional<std::string>& nmo_exe,
           double sample_step,
           bool strict) {
            btk::core::Nmo nmo(nmo_exe);
            auto scene = btk::extract::load_scene(level_path, nmo, true);
            btk::verify::CameraOcclusion4WayOptions opts;
            opts.sample_step = sample_step;
            opts.strict = strict;
            return btk::verify::analyze_camera_occlusion_4way(scene, {}, opts).to_json(true);
        },
        nb::arg("level_path"),
        nb::arg("nmo_exe") = std::nullopt,
        nb::arg("sample_step") = 2.5,
        nb::arg("strict") = false);

    m.def(
        "inspect_trace_json",
        [](const std::filesystem::path& steer_csv,
           const std::optional<std::filesystem::path>& compare_csv,
           const std::optional<std::filesystem::path>& html_out) {
            btk::verify::PacingOptions opts;
            opts.compare_csv = compare_csv;
            opts.html_out = html_out;
            return btk::verify::inspect_trace(steer_csv, opts).to_json(true);
        },
        nb::arg("steer_csv"),
        nb::arg("compare_csv") = std::nullopt,
        nb::arg("html_out") = std::nullopt);

    m.def(
        "render_review_bundle_json",
        [](const std::filesystem::path& level_path,
           const std::filesystem::path& out_dir,
           const std::optional<std::string>& nmo_exe,
           int width,
           int height,
           bool include_iso_4way) {
            btk::core::Nmo nmo(nmo_exe);
            auto scene = btk::extract::load_scene(level_path, nmo, true);
            btk::view::PreviewBundleOptions opts;
            opts.width = width;
            opts.height = height;
            opts.include_iso_4way = include_iso_4way;
            return btk::view::render_review_bundle(scene, out_dir, opts).to_json(true);
        },
        nb::arg("level_path"),
        nb::arg("out_dir"),
        nb::arg("nmo_exe") = std::nullopt,
        nb::arg("width") = 1280,
        nb::arg("height") = 720,
        nb::arg("include_iso_4way") = false);

    m.def(
        "export_diagnostic_glb_json",
        [](const std::filesystem::path& level_path,
           const std::filesystem::path& out_glb,
           const std::optional<std::string>& nmo_exe,
           const std::optional<std::filesystem::path>& trace_csv) {
            btk::core::Nmo nmo(nmo_exe);
            auto scene = btk::extract::load_scene(level_path, nmo, true);
            btk::view::DiagnosticExportOptions opts;
            opts.trace_csv = trace_csv;
            auto rep = btk::view::export_diagnostic_glb(scene, out_glb, opts);
            nb::dict d;
            d["glb"] = rep.glb_path.string();
            d["nodes"] = rep.node_count;
            d["triangles"] = rep.triangle_count;
            d["layers"] = rep.emitted_layers;
            return d;
        },
        nb::arg("level_path"),
        nb::arg("out_glb"),
        nb::arg("nmo_exe") = std::nullopt,
        nb::arg("trace_csv") = std::nullopt);
}
