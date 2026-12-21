#include "cli_common.hpp"
#include "cli_ux.hpp"

#include <iostream>
#include <vector>

namespace btk::cli {

namespace {

OptionSpec flag(std::string long_name, std::string desc, std::string short_name = {}) {
    return OptionSpec{std::move(long_name), std::move(short_name), "", std::move(desc), ""};
}

OptionSpec val(
    std::string long_name,
    std::string hint,
    std::string desc,
    std::string short_name = {},
    std::string def = {}) {
    return OptionSpec{
        std::move(long_name), std::move(short_name), std::move(hint),
        std::move(desc), std::move(def)};
}

OptionSpec opt_nmo()  { return val("--nmo", "PATH", "Path to nmo executable (or $NMO / config)"); }
OptionSpec opt_game() { return val("--game", "DIR", "Ballance installation directory (or $BALLANCE / config)"); }
OptionSpec opt_json() { return flag("--json", "Emit machine-readable JSON output"); }
OptionSpec opt_out(std::string desc = "Output file or directory", std::string hint = "PATH") {
    return val("--out", std::move(hint), std::move(desc), "-o");
}
OptionSpec opt_work() { return val("--work", "DIR", "Working directory for scratch files"); }
OptionSpec opt_workers(std::string def = "4") {
    return val("--workers", "N", "Parallel simulation workers", "-w", std::move(def));
}

int cmd_completion(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {});
    if (args.positionals.empty()) {
        print_completion_guide();
        return 0;
    }
    const auto tree = build_command_tree();
    std::cout << generate_completion_script(args.positionals[0], tree);
    return 0;
}

} // namespace

std::vector<CommandSpec> build_command_tree() {
    std::vector<CommandSpec> cmds;

    // -------------------------------------------------------------------------
    // Group 1: Authoring & Building
    // -------------------------------------------------------------------------
    cmds.push_back(CommandSpec{
        "new", CommandGroup::Authoring,
        "Create a starter route, graph, or room level project",
        "btk new [dir] [options]",
        {
            val("--template", "KIND", "Starter template: route, graph, or room", "", "route"),
            val("--name", "NAME", "Project and level name"),
            val("--elements", "DIR", "Extracted retail element meshes directory"),
            flag("--force", "Overwrite existing project files"),
            opt_json(),
        },
        {
            "btk new my-level",
            "btk new . --template room",
            "btk new demo --template graph --name DemoGraph",
        },
        {}, cmd_new,
    });

    cmds.push_back(CommandSpec{
        "build", CommandGroup::Authoring,
        "Compile a route, puzzle board or editable scene into a Virtools level project folder",
        "btk build <route.json|scene.json|board.json> -o <out_dir> [options]",
        {
            opt_out("Output project directory", "DIR"),
            val("--name", "NAME", "Override level name"),
            val("--elements", "DIR", "Extracted retail element meshes directory"),
            flag("--board", "Compile a GridBoard specification"),
            flag("--semantics-only", "Print --board gameplay semantics without creating a project"),
            flag("--incremental", "Reuse verified scene meshes or unchanged route sectors"),
            val("--pack", "FILE", "Also pack the built project to a release .nmo"),
            val("--compress", "N", "NMO compression level (0-9)", "", "9"),
            flag("--strict", "Treat warnings as errors when packing"),
            flag("--no-optimize", "Skip mesh optimization when packing"),
            opt_nmo(), opt_game(), opt_json(),
        },
        {
            "btk build route.json -o build/project",
            "btk build board.json --board --semantics-only",
            "btk build scene.json -o build/scene --pack build/level.nmo",
            "btk build route.json -o build/project --incremental --pack build/level.nmo",
        },
        {}, cmd_build,
    });

    cmds.push_back(CommandSpec{
        "pack", CommandGroup::Authoring,
        "Pack a built project directory into a validated release .nmo",
        "btk pack <project_dir> -o <out.nmo> [options]",
        {
            opt_out("Output .nmo file", "FILE"),
            val("--compress", "N", "NMO compression level (0-9)", "", "9"),
            flag("--strict", "Treat check warnings as fatal"),
            flag("--no-check", "Skip pre-release level integrity checks"),
            flag("--no-optimize", "Skip post-pack optimization"),
            val("--block-code", "CODE", "Block release if this check code appears"),
            opt_nmo(), opt_json(),
        },
        {
            "btk pack build/project -o build/my-level.nmo",
        },
        {}, cmd_pack,
    });

    cmds.push_back(CommandSpec{
        "plan", CommandGroup::Authoring,
        "Compile level_graph.json into route.json (or plan return roads)",
        "btk plan <level_graph.json> [options]\n  btk plan return <route.json> --from A --to B --id EDGE [options]",
        {
            opt_out("Output route.json path", "FILE"),
            val("--max-expansions", "N", "Maximum 3D A* corridor expansions", "", "4000"),
            opt_json(),
        },
        {
            "btk plan level_graph.json -o route.json",
            "btk plan return route.json --from hub_a --to hub_b --id ret_1",
        },
        {
            CommandSpec{
                "return", CommandGroup::Authoring,
                "Plan a collision-free return road between named areas across sectors",
                "btk plan return <route.json> --from A --to B --id EDGE [options]",
                {
                    val("--from", "AREA", "Starting named area"),
                    val("--to", "AREA", "Destination named area"),
                    val("--id", "ID", "Edge identifier for the generated return road"),
                    val("--side", "SIDE", "Exit side of the starting area"),
                    val("--target-side", "SIDE", "Entry side of the destination area"),
                    val("--max-expansions", "N", "Maximum A* search expansions", "", "1200"),
                    opt_out("Write updated route JSON to file", "FILE"),
                    opt_json(),
                },
                {"btk plan return route.json --from plaza --to start_pad --id loop_1 -o out.json"},
                {}, cmd_connect,
            },
        },
        cmd_plan,
    });

    cmds.push_back(CommandSpec{
        "pipeline", CommandGroup::Authoring,
        "Run a declarative pipeline.json (plan -> build -> pack -> verify -> preview)",
        "btk pipeline [dir|pipeline.json] [options]",
        {opt_nmo(), opt_game(), opt_json()},
        {"btk pipeline .", "btk pipeline my-level --json"},
        {}, cmd_pipeline,
    });

    cmds.push_back(CommandSpec{
        "dev", CommandGroup::Authoring,
        "Watch project files, auto-rebuild, and serve live 3D web preview",
        "btk dev [dir|route.json|level.nmo] [options]",
        {
            val("--host", "ADDR", "HTTP bind address", "", "127.0.0.1"),
            val("--port", "PORT", "HTTP server port", "", "8765"),
            flag("--open", "Open live preview in your browser"),
            flag("--try", "Run headless autopilot trial after each rebuild"),
            flag("--play", "Launch windowed preview after rebuild"),
            flag("--once", "Build once and exit without starting the watcher"),
            flag("--no-serve", "Watch and rebuild without serving HTTP"),
            val("--interval", "MS", "File poll interval in milliseconds"),
            val("--elements", "DIR", "Extracted retail element meshes directory"),
            opt_work(), opt_nmo(), opt_game(),
        },
        {"btk dev --try --open", "btk dev route.json --once"},
        {}, cmd_dev,
    });

    cmds.push_back(CommandSpec{
        "editor", CommandGroup::Authoring,
        "Launch local interactive route editor and live play workbench",
        "btk editor <route.json|scene.json> <workspace> [options]",
        {
            val("--port", "PORT", "HTTP server port"),
            flag("--open", "Open editor in your browser"),
            val("--suite", "JSON", "Room trials with optional case-to-room dependencies"),
            val("--issues", "JSON", "Jump to findings in a previous rooms.json"),
            val("--elements", "DIR", "Extracted retail element meshes directory"),
            opt_nmo(), opt_game(),
        },
        {"btk editor route.json .editor --open"},
        {}, cmd_editor,
    });

    cmds.push_back(CommandSpec{
        "pieces", CommandGroup::Authoring,
        "List or describe route pieces, or generate a 3D piece gallery",
        "btk pieces [name] [options]",
        {
            val("--gallery", "DIR", "Build an offline HTML/3D gallery of every piece"),
            flag("--open", "Open generated gallery in your browser"),
            val("--elements", "DIR", "Extracted retail element meshes directory"),
            opt_nmo(), opt_game(), opt_json(),
        },
        {
            "btk pieces",
            "btk pieces P_Modul_03",
            "btk pieces --gallery out/pieces --open",
        },
        {}, cmd_pieces,
    });

    // -------------------------------------------------------------------------
    // Group 2: Level Tools & Play
    // -------------------------------------------------------------------------
    cmds.push_back(CommandSpec{
        "info", CommandGroup::LevelPlay,
        "Inspect level structure, geometry metrics, rolling regions, and problems",
        "btk info <level|1..13> [options]",
        {
            flag("--geometry", "Include mesh triangle counts, bounds, and geometry faults"),
            flag("--regions", "Include rolling region counts and ball-plan transitions"),
            flag("--full", "Include all structural, geometry, and reachability diagnostics"),
            val("--ball", "BALL", "Highlight transitions for a starting ball (Wood|Stone|Paper)"),
            opt_nmo(), opt_game(), opt_json(),
        },
        {
            "btk info 1",
            "btk info build/my-level.nmo --geometry",
            "btk info 3 --full --json",
        },
        {}, cmd_info,
    });

    cmds.push_back(CommandSpec{
        "compare", CommandGroup::LevelPlay,
        "Compare two levels object-by-object (renames, moves, reshapes, or raw diff)",
        "btk compare <expected> <actual> [options]",
        {
            flag("--raw", "Emit raw vertex/geometry differences instead of semantic summary"),
            val("--tol", "EPS", "Numeric comparison tolerance", "", "1e-4"),
            opt_nmo(), opt_game(), opt_json(),
        },
        {"btk compare 1 edited.nmo", "btk compare a.nmo b.nmo --raw --json"},
        {}, cmd_compare,
    });

    cmds.push_back(CommandSpec{
        "edit", CommandGroup::LevelPlay,
        "Apply ordered rename, move, delete, or sector edits to a level copy",
        "btk edit <level|1..13> -o <out.nmo> [options]",
        {
            opt_out("Output modified .nmo file", "FILE"),
            val("--rename", "OLD=NEW", "Rename an object (repeatable)"),
            val("--move", "OBJ=X,Y,Z", "Translate an object by offset (repeatable)"),
            val("--delete", "OBJ", "Delete an object (repeatable)"),
            val("--sector", "OBJ=N", "Move an element into sector N (repeatable)"),
            opt_nmo(), opt_game(), opt_json(),
        },
        {"btk edit 1 -o out.nmo --move P_Box_01=5,0,0 --sector P_Box_01=2"},
        {}, cmd_edit,
    });

    cmds.push_back(CommandSpec{
        "textures", CommandGroup::LevelPlay,
        "List, export, or replace textures in a level",
        "btk textures <level|1..13> [options]",
        {
            val("--export", "DIR", "Export every texture as PNG into DIR"),
            val("--set", "NAME=PNG", "Replace texture NAME with image file (repeatable)"),
            opt_out("Output .nmo file when using --set", "FILE"),
            opt_nmo(), opt_game(), opt_json(),
        },
        {
            "btk textures 1 --export pngs/",
            "btk textures 1 --set Floor_Side=custom.png -o out.nmo",
        },
        {}, cmd_textures,
    });

    cmds.push_back(CommandSpec{
        "unpack", CommandGroup::LevelPlay,
        "Unpack a .nmo level into an editable manifest + OBJ project folder",
        "btk unpack <level|1..13> -o <dir> [options]",
        {
            opt_out("Output project directory", "DIR"),
            flag("--overwrite", "Overwrite existing files in output directory"),
            flag("--allow-unsupported", "Skip unsupported Virtools classes instead of failing"),
            flag("--verify-roundtrip", "Repack and verify structural round-trip parity"),
            val("--compress", "N", "Compression level used for round-trip check", "", "9"),
            opt_nmo(), opt_game(), opt_json(),
        },
        {"btk unpack 1 -o unpacked_l1 --verify-roundtrip"},
        {}, cmd_unpack,
    });

    cmds.push_back(CommandSpec{
        "install", CommandGroup::LevelPlay,
        "Install a packed .nmo into ModLoader/Maps or official slot 1..13",
        "btk install [level.nmo] [options]",
        {
            val("--slot", "1..13", "Install into an official Level_NN.NMO slot (backs up original)"),
            val("--name", "NAME", "Custom filename under ModLoader/Maps"),
            val("--restore", "1..13", "Restore a backed-up official slot"),
            opt_nmo(), opt_game(), opt_json(),
        },
        {
            "btk install build/my-level.nmo",
            "btk install build/my-level.nmo --slot 1",
            "btk install --restore 1",
        },
        {}, cmd_install,
    });

    cmds.push_back(CommandSpec{
        "play", CommandGroup::LevelPlay,
        "Launch interactive windowed IVP playback via the Ballance harness",
        "btk play <level|1..13> [options]",
        {
            val("--sector", "N", "Starting sector", "", "1"),
            val("--ball", "BALL", "Starting ball (Wood|Stone|Paper)"),
            flag("--self", "Drive manually instead of following route_points.json"),
            flag("--mute", "Disable audio"),
            flag("--approach", "Stop autopilot just before the finish balloon"),
            val("--shot", "FILE", "Capture screenshot to FILE"),
            val("--shot-frame", "N", "Frame number at which to capture screenshot", "", "4500"),
            opt_work(), opt_nmo(), opt_game(),
        },
        {"btk play build/my-level.nmo --self", "btk play 1 --sector 2"},
        {}, cmd_play,
    });

    cmds.push_back(CommandSpec{
        "try", CommandGroup::LevelPlay,
        "Run a fast headless autopilot trial and report falls, stalls, and finish time",
        "btk try [level|dir] [options]",
        {
            val("--sector", "N", "Starting sector", "", "1"),
            val("--frames", "N", "Simulation limit (default 36000 for autopilot, full recording for TAS)"),
            val("--tas", "FILE", "Play a legacy BallanceTAS recording through the retail base.cmo"),
            val("--warmup-level", "N", "Official level for the preceding recording"),
            val("--warmup", "FILE", "Finish this recording before loading the requested level"),
            opt_work(), opt_nmo(), opt_game(), opt_json(),
        },
        {"btk try .", "btk try build/my-level.nmo --frames 4000 --json", "btk try 1 --tas run.tas"},
        {}, cmd_try,
    });

    cmds.push_back(CommandSpec{
        "view", CommandGroup::LevelPlay,
        "Render orthographic sheets, review previews, glTF 3D exports, or trace timelines",
        "btk view <source> -o <out.png> [options]\n  btk view <preview|glb|trace|tas> ...",
        {
            opt_out("Output PNG image path", "FILE"),
            val("--views", "LIST", "Panels to render: top,front,side,iso,view", "", "top,front,side,iso"),
            val("--box", "X0,X1,Z0,Z1", "Crop region in world XZ coordinates"),
            val("--around", "OBJ[:R]", "Frame around a named object with optional radius"),
            val("--reach", "R", "Override framing radius"),
            val("--heights", "Y0,Y1", "Height slice filter"),
            val("--yaw", "DEG", "Custom isometric yaw angle", "", "30"),
            val("--pitch", "DEG", "Custom isometric pitch angle", "", "40"),
            val("--scale", "PX", "Pixels per world unit", "", "8"),
            val("--route", "FILE", "Overlay route_points.json path"),
            val("--trace", "CSV", "Overlay ball trace CSV"),
            opt_nmo(), opt_game(), opt_json(),
        },
        {
            "btk view build/project -o sheet.png --views top,iso",
            "btk view preview 1 -o out/previews --iso-4way",
            "btk view glb build/project -o scene.glb",
            "btk view trace steer.csv --html timeline.html",
        },
        {
            CommandSpec{
                "tas", CommandGroup::LevelPlay,
                "Build a portable input editor from native TAS samples",
                "btk view tas <capture> -o movie.html",
                {opt_out("New HTML file", "FILE")},
                {"btk view tas take-01 -o take-01.html"},
                {}, cmd_tas_editor,
            },
            CommandSpec{
                "preview", CommandGroup::LevelPlay,
                "Render review previews (panorama, overview, optional 4-way isometric)",
                "btk view preview <level|1..13> -o <out_dir> [options]",
                {
                    opt_out("Output directory for PNGs and preview_manifest.json", "DIR"),
                    val("--scale", "S", "Overview pixels per world unit"),
                    val("--max-width", "PX", "Maximum image width"),
                    flag("--camera-overlay", "Draw 4-way camera occlusion markers"),
                    flag("--no-camera-overlay", "Disable camera occlusion overlay"),
                    val("--pov-top", "K", "Render top K occluded POV thumbnails"),
                    val("--headless-frames", "LIST", "Headless capture frames"),
                    val("--width", "PX", "Panorama width", "", "1280"),
                    val("--height", "PX", "Panorama height", "", "720"),
                    val("--yaw", "DEG", "Panorama yaw angle", "", "35"),
                    val("--pitch", "DEG", "Panorama pitch angle", "", "38"),
                    flag("--iso-4way", "Also render 4-way isometric views"),
                    flag("--no-overview", "Skip orthographic overview image"),
                    val("--trace", "CSV", "Overlay ball trace CSV"),
                    opt_nmo(), opt_game(), opt_json(),
                },
                {"btk view preview build/my-level.nmo -o out/preview --iso-4way"},
                {}, cmd_preview,
            },
            CommandSpec{
                "glb", CommandGroup::LevelPlay,
                "Export a level and optional diagnostic overlays to binary glTF 2.0 (.glb)",
                "btk view glb <level|1..13> -o <out.glb> [options]",
                {
                    opt_out("Output .glb file path", "FILE"),
                    val("--layers", "LIST", "Diagnostic layers (death_zones,markers,shadow_chunks)"),
                    flag("--no-layers", "Export raw level geometry only"),
                    val("--trace", "CSV", "Embed ball trajectory ribbon from trace CSV"),
                    opt_nmo(), opt_game(), opt_json(),
                },
                {"btk view glb build/project -o scene.glb --layers death_zones,markers"},
                {}, cmd_export_scene,
            },
            CommandSpec{
                "trace", CommandGroup::LevelPlay,
                "Inspect steer.csv pacing spans, compare traces, and emit offline HTML timelines",
                "btk view trace <steer.csv> [options]",
                {
                    val("--compare", "CSV", "Second trace CSV to diff against"),
                    val("--html", "FILE", "Write interactive offline HTML timeline"),
                    val("--cell-size", "U", "Spatial revisit grid spacing", "", "10"),
                    val("--alternative", "DIR", "Completed run with the same map and start, compared by decision order (repeatable)"),
                    val("--beats", "JSON", "Event annotations [{signal,kind,id}] for decisions and mechanics"),
                    val("--reference", "CSV", "Reference trajectory for pacing comparison (repeatable)"),
                    val("--areas", "JSON", "Named volumes [{name,low:[x,y,z],high:[x,y,z],role}]"),
                    val("--minimum", "SEC", "Minimum span duration in seconds", "", "4"),
                    val("--frame-ms", "MS", "Frame duration in milliseconds", "", "16.667"),
                    val("--tolerance", "U", "Position comparison tolerance", "", "0.1"),
                    val("--body", "NAME", "Filter additional physics bodies"),
                    val("--camera", "LEVEL", "Overlay static camera checks for a level"),
                    val("--step", "DIST", "Sample distance in world units", "", "2.5"),
                    opt_nmo(), opt_json(),
                },
                {"btk view trace steer.csv --html timeline.html"},
                {}, cmd_trace,
            },
        },
        cmd_view,
    });

    // -------------------------------------------------------------------------
    // Group 3: Check & Verify
    // -------------------------------------------------------------------------
    cmds.push_back(CommandSpec{
        "check", CommandGroup::CheckVerify,
        "Run fast static checks on a level, route, progression, camera, or evidence",
        "btk check <level|1..13> [options]\n  btk check <audit|puzzle|progression|camera|evidence> ...",
        {
            flag("--strict", "Fail on warnings as well as errors"),
            opt_nmo(), opt_game(), opt_json(),
        },
        {
            "btk check build/my-level.nmo --strict",
            "btk check camera build/my-level.nmo",
            "btk check audit build/project",
        },
        {
            CommandSpec{
                "audit", CommandGroup::CheckVerify,
                "Inspect floor joints, solids, shadow receivers, or route progression",
                "btk check audit <source> [options]",
                {
                    val("--route", "FILE", "Route JSON to cross-check against scene"),
                    val("--gap-trace", "CSV", "Measure static floor gaps crossed by a single-ball trace"),
                    val("--min-crossings", "N", "Require at least N floor crossings with --gap-trace"),
                    opt_nmo(), opt_json(),
                },
                {"btk check audit build/project --json"},
                {}, cmd_audit,
            },
            CommandSpec{
                "puzzle", CommandGroup::CheckVerify,
                "Solve GridBoards or check scene puzzle inputs, mandatory pads and softlocks",
                "btk check puzzle <board.json|scene.json> [options]",
                {val("--limit", "N", "Maximum distinct states", "", "300000"), opt_json()},
                {"btk check puzzle board.json --json", "btk check puzzle scene.json --json"},
                {}, cmd_puzzle,
            },
            CommandSpec{
                "progression", CommandGroup::CheckVerify,
                "Analyze puzzle progression graph for reachability and softlocks",
                "btk check progression <spec.json|scene.json|project_dir> [options]",
                {
                    val("--sectors", "N", "Expected sector count"),
                    val("--limit", "N", "Maximum state-space exploration nodes", "", "50000"),
                    opt_json(),
                },
                {"btk check progression progression.json --sectors 3"},
                {}, cmd_progression,
            },
            CommandSpec{
                "readability", CommandGroup::CheckVerify,
                "Check stock-camera puzzle cues, pacing and first-play observations",
                "btk check readability <project_dir> <review.json> [options]",
                {val("--trace","CSV","Use a continuous player trace instead of authored waypoints"),opt_nmo(),opt_json()},
                {"btk check readability build/project review.json --json",
                 "Set waypoints [{frame,at}] and beats [{id,first,touch,feedback,return,last,goal,response,landmark}].",
                 "Use ports, scene object names or XYZ for targets. Optional poses are absolute translations."},
                {}, cmd_readability,
            },
            CommandSpec{
                "camera", CommandGroup::CheckVerify,
                "Run 4-way overhead camera occlusion analysis or trace sightline checks",
                "btk check camera <level|1..13> [options]",
                {
                    val("--trace", "CSV", "Evaluate sightlines along a recorded trace CSV"),
                    val("--step", "DIST", "Path sampling interval", "", "2.5"),
                    flag("--strict", "Treat partial occlusions as failures"),
                    val("--pov-out", "DIR", "Render occluded POV contact sheets into DIR"),
                    val("--pov-top", "K", "Maximum POV sheets to render"),
                    val("--margin", "DIST", "Ball clearance margin", "", "2.2"),
                    val("--max-occluded", "FRAC", "Maximum allowed occluded fraction", "", "0.05"),
                    opt_nmo(), opt_game(), opt_json(),
                },
                {"btk check camera build/my-level.nmo --strict"},
                {}, cmd_camera,
            },
            CommandSpec{
                "evidence", CommandGroup::CheckVerify,
                "Verify project build_info.json SHA-256 provenance integrity",
                "btk check evidence [project_dir] [options]",
                {opt_json()},
                {"btk check evidence build/project"},
                {}, cmd_check_evidence,
            },
            CommandSpec{
                "topology", CommandGroup::CheckVerify,
                "Analyze 3D reachability, geometric softlocks, multi-visit layers, branches, and per-visit occlusion",
                "btk check topology <level|project> [options]",
                {
                    val("--branches", "FILE", "JSON list of {id, waypoints, ball?} branch specs"),
                    val("--trace", "CSV", "Player trace CSV for multi-visit layer and occlusion analysis"),
                    val("--areas", "FILE", "Named 3D area boxes JSON for per-visit occlusion checks"),
                    val("--cell-size", "U", "Spatial column grid size", "", "10"),
                    val("--start-ball", "BALL", "Starting ball material", "", "Wood"),
                    flag("--strict", "Treat review-level occlusion findings as failures"),
                    opt_nmo(), opt_json(),
                },
                {"btk check topology build/project --json"},
                {}, cmd_topology,
            },
        },
        cmd_check,
    });

    cmds.push_back(CommandSpec{
        "verify", CommandGroup::CheckVerify,
        "Run physics and runtime verification gates, fuzzers, and specialized suites",
        "btk verify <level|1..13> [options]\n  btk verify <acceptance|shadow|physics|fuzz|scenarios|shortcuts|tolerance|motion|pool|penetration|models|visual|client> ...",
        {
            OptionSpec{"--play", "", "FRAMES", "Also run live headless play or autoplay solve", "", true},
            val("--sector", "N", "Starting sector", "", "1"),
            flag("--strict", "Treat review findings and warnings as failures"),
            opt_workers("4"),
            opt_out("Write verification report JSON to file", "FILE"),
            opt_work(), opt_nmo(), opt_game(), opt_json(),
        },
        {
            "btk verify build/my-level.nmo --strict",
            "btk verify shadow build/my-level.nmo",
            "btk verify motion --resources Pusher -o out/motion",
        },
        {
            CommandSpec{
                "acceptance", CommandGroup::CheckVerify,
                "Run integrated playtest, difficulty/repetition, branch coverage, and frame-by-frame physics & shadow acceptance",
                "btk verify acceptance <level|project> [options]",
                {
                    val("--branches", "FILE", "JSON array of branch waypoint specs"),
                    val("--areas", "FILE", "JSON array of named 3D areas for per-visit occlusion"),
                    val("--trace", "SPEC", "Played trace CSV (repeatable: PATH, id=PATH, or native:id=PATH)"),
                    flag("--play", "Run integrated autoplay playtest and verified IVP replay"),
                    val("--sector", "N", "Starting sector for --play", "", "1"),
                    val("--tries", "N", "Autoplay try budget per sector", "", "600"),
                    opt_workers("2"),
                    val("--cell-size", "U", "Spatial column cell size in units", "", "10"),
                    val("--start-ball", "BALL", "Starting ball (Wood|Stone|Paper)", "", "Wood"),
                    flag("--strict", "Treat review findings as failures"),
                    opt_out("Output directory for acceptance.json and solve scratch", "DIR"),
                    opt_nmo(), opt_game(), opt_json(),
                },
                {"btk verify acceptance build/level.nmo --branches branches.json --trace main.csv --json"},
                {}, cmd_verify_acceptance,
            },
            CommandSpec{
                "shadow", CommandGroup::CheckVerify,
                "Compare headless shadow rendering against a shadow-off control or audit gaps",
                "btk verify shadow <level|1..13> [options]",
                {
                    val("--gap", "DIST", "Geometry gap audit threshold", "", "2.5"),
                    val("--ball-height", "Y", "Ball probe height", "", "4.0"),
                    val("--compare-old", "FILE", "Compare against a baseline shadow image"),
                    val("--upper-y", "Y", "Upper floor height cutoff"),
                    val("--frame", "N", "Simulation frame to capture"),
                    flag("--disable-shadows", "Render control without shadows"),
                    val("--diff-out", "FILE", "Save pixel diff image"),
                    opt_nmo(), opt_game(), opt_json(),
                },
                {"btk verify shadow build/my-level.nmo --gap 2.5"},
                {}, cmd_shadow_check,
            },
            CommandSpec{
                "fuzz", CommandGroup::CheckVerify,
                "Run deterministic SplitMix64 anti-cheese fuzzer over SimPool",
                "btk verify fuzz <level|1..13> [options]",
                {
                    val("--seed", "N", "Deterministic PRNG seed", "", "1"),
                    val("--episodes", "N", "Number of fuzz episodes", "", "24"),
                    val("--steps", "N", "Actions per episode", "", "6"),
                    val("--step-frames", "N", "Frames per action", "", "35"),
                    val("--sector", "N", "Starting sector", "", "1"),
                    val("--ball", "BALL", "Starting ball (Wood|Stone|Paper)"),
                    val("--checkpoints", "N", "Expected checkpoint count"),
                    val("--backend", "NAME", "Simulation backend (auto|pool|fork)"),
                    opt_workers("1"),
                    opt_work(), opt_nmo(), opt_game(), opt_json(),
                },
                {"btk verify fuzz build/my-level.nmo --episodes 32 --seed 7"},
                {}, cmd_fuzz,
            },
            CommandSpec{
                "physics", CommandGroup::CheckVerify,
                "Replay IVP inputs on a packed map and check timing and moving bodies",
                "btk verify physics <level.nmo> <suite.json> -o <out_dir> [options]",
                {opt_out("Report and native logs", "DIR"), opt_nmo(), opt_game(), opt_json()},
                {"btk verify physics level.nmo suite.json -o out/physics --json",
                 R"(Suite: {"version":1,"cases":[{"id":"door","frames":900,"keys":"Up@280-650","timing":[{"from":"Open","to":"Close","min":60,"max":80}]}]})",
                 "Set timeline to true on a case to export steer.csv and result.json for btk view trace.",
                 "Use points (XZ pairs) or points_file relative to the suite instead of keys for steering.",
                 R"(Use recording: {"file":"Inputs.json","track":"viewer"} for long arrow traces pinned to map SHA-256, seed 1 and 16.667 ms.)",
                 R"(Optional puzzles: [{"id":"Key","presses":["start.A","step1.B"],"solved":true,"drives":["Gate"]}]. Use the replay object from check puzzle for the shortest input sequence.)",
                 R"(Optional motion: [{"body":"Lift_Deck","first":10,"last":500,"axis":[0,1,0],"origin":[0,2,0],"min":-3,"max":1,"min_span":2,"max_drift":0.05,"max_tilt":1,"cycles":{"low":-2,"high":0,"min":1}}]. Add pivot XYZ for signed hinge degrees. Resting entity rotation is identity.)",
                 R"(Optional clearance: [{"a":"Ball_Wood","b":"Cargo","first":300,"last":500,"radius_a":2,"radius_b":2,"min_gap":-0.1,"max_gap":0.1}] (swept spheres). Replace radius_b with "half_box_b":[4,1,0.5] for a centered rotating box.)",
                 R"(Optional passage: {"entry":[0,2,0],"exit":[20,2,0],"radius":2,"stall_frames":60,"expect":{"Paper":"pass","Stone":"blocked","Wood":"pass"}})",
                 R"(Optional shortcuts: {"before":"Door","target":"Checkpoint reached","occurrence":1,"max_gain":30,"splices":[[2,6]]} (zero-based retained endpoints).)"},
                {}, cmd_verify_physics,
            },
            CommandSpec{
                "stability", CommandGroup::CheckVerify,
                "Compare ten Ballanced + BML+ cold starts in numbered directories 1 through 10",
                "btk verify stability <captures> [options]",
                {opt_json()},
                {"btk verify stability out/cold --json"},
                {}, cmd_verify_stability,
            },
            CommandSpec{
                "receivers", CommandGroup::CheckVerify,
                "Match native render channels to visible faces under the ball",
                "btk verify receivers <level.nmo> <capture> [options]",
                {val("--branches", "FILE", "JSON object mapping branch IDs to ordered surface names"), opt_nmo(), opt_json()},
                {"btk verify receivers level.nmo out/client --branches branches.json --json"},
                {}, cmd_verify_receivers,
            },
            CommandSpec{
                "branches", CommandGroup::CheckVerify,
                "Prove ordered passage endpoints and mesh contacts in pure native replays",
                "btk verify branches <level.nmo> <checks.json> <branches.json> --capture DIR [options]",
                {val("--capture", "DIR", "Normal all-frame replay (repeatable)"), opt_nmo(), opt_json()},
                {"btk verify branches level.nmo scene_checks.json branches.json --capture east --capture west --json"},
                {}, cmd_verify_branches,
            },
            CommandSpec{
                "shadow-pixels", CommandGroup::CheckVerify,
                "Measure native shadow darkening on aligned full-frame replays",
                "btk verify shadow-pixels <level.nmo> <normal> --control DIR [options]",
                {val("--control", "DIR", "Matched --shadow-off capture"),
                 flag("--subpixel", "Allow watched mesh drift below 1/32 px and 0.001 world units; require exact camera and ball"), opt_nmo(), opt_json()},
                {"btk verify shadow-pixels level.nmo on --control off --json"},
                {}, cmd_verify_shadow_pixels,
            },
            CommandSpec{
                "rooms", CommandGroup::CheckVerify,
                "Probe reusable mechanisms with timed IVP placements and export surface layers",
                "btk verify rooms <project_dir> <suite.json> -o <out_dir> [options]",
                {opt_out("Output report directory", "DIR"),val("--case","ID","Reproduce one named trial"),opt_nmo(),opt_game(),opt_json()},
                {"btk verify rooms build/project trials.json -o out/trials",
                 R"(Case fields: id, relay, ball, frames, steps [{frame, at, offset, velocity}], expect, forbid. Frames relative to the first probe placement. Use a port name, object name or world XYZ for at. Optional suite dependencies map case IDs to arrays of room IDs. Unspecified cases always run.)"},
                {}, cmd_verify_rooms,
            },
            CommandSpec{
                "scenarios", CommandGroup::CheckVerify,
                "Replay an authored gameplay scenario suite against a built project",
                "btk verify scenarios <project_dir> <suite.json> -o <out_dir> [options]",
                {
                    opt_out("Output report directory", "DIR"),
                    val("--scenario", "ID", "Run only a single scenario ID"),
                    opt_nmo(), opt_game(), opt_json(),
                },
                {"btk verify scenarios build/project scenarios.json -o out/sc"},
                {}, cmd_verify_scenarios,
            },
            CommandSpec{
                "shortcuts", CommandGroup::CheckVerify,
                "Verify same-sector speedrun cuts and measure frame savings",
                "btk verify shortcuts <project_dir> <shortcuts.json> -o <out_dir> [options]",
                {
                    opt_out("Output report directory", "DIR"),
                    opt_nmo(), opt_game(), opt_json(),
                },
                {"btk verify shortcuts build/project shortcuts.json -o out/cuts"},
                {}, cmd_verify_shortcuts,
            },
            CommandSpec{
                "tolerance", CommandGroup::CheckVerify,
                "Measure fixed-key gameplay tolerance against a perturbation grid",
                "btk verify tolerance <source> <suite.json> -o <out_dir> [options]",
                {
                    opt_out("Output report directory", "DIR"),
                    val("--experiment", "ID", "Run only a single experiment ID"),
                    opt_nmo(), opt_game(), opt_json(),
                },
                {"btk verify tolerance build/project tol.json -o out/tol"},
                {}, cmd_verify_tolerance,
            },
            CommandSpec{
                "motion", CommandGroup::CheckVerify,
                "Probe the 7 native retail mechanisms (Pusher, Lift, Swing, Flaps, Plates, Seesaw, StoneBox)",
                "btk verify motion -o <out_dir> [options]",
                {
                    opt_out("Output probe directory", "DIR"),
                    val("--resources", "LIST", "Comma-separated mechanism names to probe"),
                    val("--frames", "N", "Simulation frames per probe", "", "1600"),
                    flag("--recovery", "Also verify Plates recovery behavior"),
                    opt_nmo(), opt_game(), opt_json(),
                },
                {"btk verify motion --resources Pusher,Lift -o out/motion"},
                {}, cmd_verify_native_motion,
            },
            CommandSpec{
                "pool", CommandGroup::CheckVerify,
                "Verify checkpoint-pool search determinism across worker widths (1, 4, 8)",
                "btk verify pool -o <report.json> [options]",
                {
                    opt_out("Output JSON report file", "FILE"),
                    val("--level", "1..13", "Official retail level to benchmark", "", "1"),
                    val("--sector", "N", "Starting sector", "", "1"),
                    val("--seed", "N", "Deterministic PRNG seed", "", "1"),
                    val("--tries", "N", "Search trial budget", "", "3000"),
                    val("--cache", "N", "Checkpoint cache entries per worker", "", "2"),
                    val("--workers", "LIST", "Comma-separated worker widths", "", "1,4,8"),
                    val("--turn", "N", "Logical search frontier width"),
                    flag("--terrain", "Force slope and mechanism guidance for the verification search"),
                    val("--ball", "BALL", "Starting ball override"),
                    opt_nmo(), opt_game(), opt_json(),
                },
                {"btk verify pool --level 2 --sector 1 -o pool_report.json"},
                {}, cmd_verify_pool_search,
            },
            CommandSpec{
                "penetration", CommandGroup::CheckVerify,
                "Sweep the player against recorded moving meshes from TAS or IVP",
                "btk verify penetration <level.nmo> --run DIR [options]",
                {val("--run", "DIR", "Native TAS or IVP run with motion.csv or physics.csv"),
                 val("--body", "NAME", "Restrict to an expected mechanism (repeatable)"),
                 val("--radius", "N", "Player radius"), val("--allowance", "N", "Allowed surface penetration"),
                 opt_nmo(),opt_json()},
                {"btk verify penetration level.nmo --run capture --body Bridge --json"},
                {}, cmd_penetration,
            },
            CommandSpec{
                "models", CommandGroup::CheckVerify,
                "Inspect visible geometry, topology and UVs, optionally against a known-good level",
                "btk verify models <level.nmo> [options]",
                {val("--reference", "NMO", "Approved level for named surface and visibility comparisons"),
                 opt_nmo(), opt_json()},
                {"btk verify models candidate.nmo --reference accepted.nmo --json"},
                {}, cmd_models,
            },
            CommandSpec{
                "visual", CommandGroup::CheckVerify,
                "Compare two local native captures with ball, shadow and optional image regions",
                "btk verify visual <capture_dir> --baseline <reference_dir> [options]",
                {val("--baseline", "DIR", "Reference capture"),
                 val("--models", "NMO", "Attribute image changes to projected reference meshes"), opt_nmo(),
                 val("--regions", "JSON", "Array of {frame,name,rect:[x,y,width,height],limit}"),
                 val("--html", "FILE", "Portable comparison including all images (requires --out)"),
                 opt_out("Difference heatmaps and report", "DIR"), opt_json()},
                {"btk verify visual current --baseline reference -o diff --json"},
                {}, cmd_visual,
            },
            CommandSpec{
                "client", CommandGroup::CheckVerify,
                "Run a real game client (Ballanced or Wine) smoke check on a level",
                "btk verify client <level|1..13> [options]",
                {
                    val("--baseline", "DIR", "Automatically compare a new capture against a reference"),
                    val("--replay", "RUN", "Replay a TAS input movie or import a verified IVP run directory"),
                    val("--guide", "PATH", "Capture or XZ targets for assisted rerecording (+X forward, +Z left)"),
                    val("--rerecord-from", "FRAME", "First input to correct using --guide (not a replay verdict)"),
                    val("--park-at", "FRAME", "Keep the native game live at this tick until btk tas resume DIR"),
                    flag("--shadow-off", "Neutralize only TT_SimpleShadow blending for a native control capture"),
                    flag("--fast", "Run all TAS ticks with sparse rendering (verify sync separately)"),
                    val("--record", "N", "Record N native arrow ticks after BallNav activation"),
                    val("--until", "FRAME", "End on this tick (extends native movies with released keys)"),
                    val("--edit", "FROM-TO:MASK", "Replace arrow ticks (U=1 D=2 L=4 R=8, repeatable)"),
                    val("--sync", "DIR", "Require exact native trajectory agreement before the first edit"),
                    val("--capture", "DIR", "Save native frames and poses to an empty directory"),
                    val("--frames", "LIST", "Frame list or all for every normal --replay tick (one image per frame)", "", "270,360,450"),
                    val("--watch", "NAME", "Observe a uniquely named 3D object (repeatable)"),
                    val("--ballanced", "DIR", "Native Ballanced runtime directory"),
                    val("--wine", "PATH", "Wine executable for retail Windows Player.exe"),
                    val("--seconds", "N", "Smoke run duration in seconds"),
                    flag("--control", "Run a control baseline alongside the test level"),
                    flag("--review", "Keep staged logs for manual review"),
                    flag("--original", "Test unmodified retail level"),
                    flag("--direct", "Launch directly without staging harness"),
                    val("--classify-log", "FILE", "Classify an existing client log file"),
                    opt_nmo(), opt_game(), opt_json(),
                },
                {"btk verify client build/my-level.nmo --ballanced /path/to/Ballanced"},
                {}, cmd_client,
            },
        },
        cmd_verify,
    });

    // -------------------------------------------------------------------------
    // Group 4: Extract & Metadata
    // -------------------------------------------------------------------------
    cmds.push_back(CommandSpec{
        "extract", CommandGroup::ExtractMeta,
        "Extract meshes, materials, resources, and motion envelopes from retail Ballance",
        "btk extract <elements|harness|materials|resources|motions> [options]",
        {},
        {
            "btk extract elements --game /path/to/Ballance",
            "btk extract materials 1 --json",
            "btk extract resources build/project",
        },
        {
            CommandSpec{
                "elements", CommandGroup::ExtractMeta,
                "Export or locate cached native Ballance element meshes",
                "btk extract elements [options]",
                {opt_out("Custom output cache directory", "DIR"),
                 flag("--check", "Check --out against game sources and catalog without writing"), opt_nmo(), opt_game(), opt_json()},
                {"btk extract elements --json"},
                {}, cmd_elements,
            },
            CommandSpec{
                "harness", CommandGroup::ExtractMeta,
                "Prepare the cached IVP level harness and print its path",
                "btk extract harness [options]",
                {val("--sector", "N", "Starting sector", "", "1"),
                 val("--ball", "KIND", "Starting ball", "", "Wood"), opt_nmo(), opt_json()},
                {"btk extract harness --json"},
                {}, cmd_harness,
            },
            CommandSpec{
                "materials", CommandGroup::ExtractMeta,
                "Extract decoded Virtools material definitions from a level",
                "btk extract materials <level|1..13> [options]",
                {opt_nmo(), opt_game(), opt_json()},
                {"btk extract materials 1 --json"},
                {}, cmd_materials,
            },
            CommandSpec{
                "resources", CommandGroup::ExtractMeta,
                "Inspect the retail resource catalog or verify project resource provenance",
                "btk extract resources [project_dir] [options]",
                {opt_game(), opt_json()},
                {"btk extract resources", "btk extract resources build/project --json"},
                {}, cmd_resources,
            },
            CommandSpec{
                "motions", CommandGroup::ExtractMeta,
                "Measure native PH/*.nmo mechanism motion envelopes",
                "btk extract motions [options]",
                {opt_nmo(), opt_game(), opt_json()},
                {"btk extract motions --json"},
                {}, cmd_motion_catalog,
            },
        },
        nullptr,
    });

    cmds.push_back(CommandSpec{
        "meta", CommandGroup::ExtractMeta,
        "Inspect declarative route JSON Schema, catalogs, and embedded assets",
        "btk meta <schema|catalog|assets> [options]",
        {},
        {
            "btk meta schema -o route.schema.json",
            "btk meta catalog pieces --json",
            "btk meta assets",
        },
        {
            CommandSpec{
                "schema", CommandGroup::ExtractMeta,
                "Emit JSON Schema for route.json",
                "btk meta schema [options]",
                {
                    opt_out("Write schema to file", "FILE"),
                    flag("--compact", "Emit minified JSON without indentation"),
                },
                {"btk meta schema -o .btk/route.schema.json"},
                {}, cmd_schema,
            },
            CommandSpec{
                "catalog", CommandGroup::ExtractMeta,
                "Inspect piece, room, plan, calibration, and asset catalogs",
                "btk meta catalog [all|pieces|rooms|plan|calibration|gltf|camera|shadow_regression|assets] [options]",
                {opt_json()},
                {"btk meta catalog --json", "btk meta catalog pieces"},
                {}, cmd_catalog,
            },
            CommandSpec{
                "assets", CommandGroup::ExtractMeta,
                "List or dump embedded specs, catalogs, and web assets",
                "btk meta assets [options]",
                {
                    val("--dump", "PATH", "Print the raw contents of an embedded asset"),
                    opt_json(),
                },
                {"btk meta assets", "btk meta assets --dump specs/game_rules.json"},
                {}, cmd_assets,
            },
        },
        nullptr,
    });

    // -------------------------------------------------------------------------
    // Group 5: Autoplay & TAS
    // -------------------------------------------------------------------------
    cmds.push_back(CommandSpec{
        "tas", CommandGroup::Tas,
        "Auto-solve levels, seek SR/HR TAS routes, refine inputs, and view records",
        "btk tas <session|resume|solve|seek|refine|records> [options]",
        {},
        {
            "btk tas solve 1 -w 8",
            "btk tas seek 1 --mode sr --work out/tas",
            "btk tas records --work out/tas",
        },
        {
            CommandSpec{
                "resume", CommandGroup::Tas,
                "Resume one parked Ballanced instance with optional future arrow edits",
                "btk tas resume <capture> [--edit FROM-TO:MASK]",
                {val("--edit", "FROM-TO:MASK", "Replace subsequent arrow inputs (repeatable)")},
                {"btk tas resume take --edit 501-510:1"},
                {}, cmd_tas_resume,
            },
            CommandSpec{
                "session", CommandGroup::Tas,
                "Keep live IVP snapshots. Read step N MASK, save SLOT, load SLOT, drop SLOT, search X Y Z HOLD DEPTH WIDTH, export FILE or quit from stdin",
                "btk tas session <level> [--script FILE] [-w N]",
                {opt_workers("1"), val("--script", "FILE", "Read session commands from file"), opt_nmo(), opt_game()},
                {"btk tas session 1 --script inputs.txt"},
                {}, cmd_tas_session,
            },
            CommandSpec{
                "solve", CommandGroup::Tas,
                "Auto-solve a level with checkpoint-pooled parallel search and independent replay",
                "btk tas solve <level|1..13> [options]",
                {
                    val("--level", "1..13", "Official level number (alternative to positional)"),
                    opt_workers("1"),
                    val("--tries", "N", "Per-sector trial budget", "", "20000"),
                    val("--sector", "N", "Starting sector", "", "1"),
                    val("--last", "N", "Stop after completing sector N"),
                    val("--ball", "BALL", "Starting ball override (Wood|Stone|Paper)"),
                    flag("--quick", "Skip race, shortening, and confirmation passes"),
                    flag("--on", "Enable extended steering heuristics"),
                    flag("--no-race", "Skip race speedup pass"),
                    flag("--no-shorten", "Skip path shortening pass"),
                    flag("--no-sure", "Skip reliability confirmation pass"),
                    flag("--no-replay", "Skip independent replay verification"),
                    val("--seeds", "N", "Number of search seeds", "", "1"),
                    val("--again", "N", "Retry attempts per sector", "", "1"),
                    val("--sector-beam", "N", "Cross-sector beam width", "", "1"),
                    val("--audit", "FILE", "Check ordered constraints on a finished route without steering towards them"),
                    val("--forbid", "FILE", "Flag any visited target from a second constraints file"),
                    val("--hunt-skips", "DIR", "Audit a free solve and replay its exact keys too when --native-capture is set"),
                    val("--movie-out", "FILE", "Export a btk.tas.v1 movie after a fresh arrows-only IVP replay"),
                    flag("--native-rerecord", "Adapt the simulated trajectory to Ballanced, then independently replay the resulting keys"),
                    val("--native-runs", "N", "Require 1 to 10 independent key replays, compare motion and retain every attempt"),
                    val("--native-capture", "DIR", "Replay the movie in Ballanced + BML+ and require native completion"),
                    val("--ballanced", "DIR", "Ballanced runtime for --native-capture"),
                    val("--constraints", "FILE", "Ordered branch, port, XYZ, ball and body goals with independent replay"),
                    val("--budget", "N", "Bounded-search node budget"),
                    val("--max-frames", "N", "Bounded-search max frames"),
                    val("--step-frames", "N", "Bounded-search step granularity"),
                    flag("--benchmark", "Run solver throughput benchmark"),
                    val("--bench-workers", "LIST", "Worker counts for --benchmark"),
                    val("--backend", "NAME", "Simulation backend (auto|pool|fork)"),
                    val("--route-out", "FILE", "Export verified route JSON"),
                    val("--trace-csv", "FILE", "Export per-frame ball trace CSV"),
                    opt_out("Write solve summary JSON to file", "FILE"),
                    opt_work(), opt_nmo(), opt_game(), opt_json(),
                    flag("--quiet", "Suppress progress logs", "-q"),
                },
                {
                    "btk tas solve 1 -w 8 --quick",
                    "btk tas solve build/project --route-out verified.json --trace-csv trace.csv",
                },
                {}, cmd_solve,
            },
            CommandSpec{
                "seek", CommandGroup::Tas,
                "Seek and refine TAS routes (frames, SR active time, or HR max score)",
                "btk tas seek <level|1..13> [options]",
                {
                    val("--mode", "MODE", "Optimization objective: frames, sr, or hr", "", "frames"),
                    flag("--full-rewards", "Require all pickups/pieces (with --mode hr)"),
                    flag("--best", "Preset: multiscale beam refinement with wider beam"),
                    flag("--speedrun", "Optimize frame count aggressively"),
                    flag("--quick", "Skip speed optimization passes"),
                    flag("--route", "Replay and refine existing route.ctl in --work"),
                    val("--route-in", "FILE", "Rescore and refine a specific route.ctl"),
                    val("--refine", "N", "Number of beam refinement rounds", "", "0"),
                    val("--beam", "N", "Refinement beam width"),
                    flag("--multiscale", "Refine across hold schedule 8 -> 4 -> 2 -> 1"),
                    flag("--diagonal", "Allow diagonal key inputs"),
                    flag("--no-diagonal", "Restrict to cardinal arrow keys"),
                    opt_workers("auto"),
                    val("--tries", "N", "Per-sector trial budget", "", "20000"),
                    val("--sector", "N", "Starting sector", "", "1"),
                    val("--last", "N", "Ending sector"),
                    val("--ball", "BALL", "Starting ball override (unranked modes)"),
                    val("--seeds", "N", "Search seeds", "", "3"),
                    val("--again", "N", "Retry attempts", "", "1"),
                    val("--sector-beam", "N", "Cross-sector beam width", "", "3"),
                    flag("--on", "Enable extended steering heuristics"),
                    flag("--pipeline", "Run full seek pipeline"),
                    flag("--no-pipeline", "Skip pipeline wrapper"),
                    val("--book", "PATH", "Guidance book directory or JSON file"),
                    val("--turn", "N", "Minimum hold frames per turn"),
                    val("--at-once", "N", "Parallel worker batch size"),
                    val("--backend", "NAME", "Simulation backend (auto|pool|fork)"),
                    opt_work(), opt_nmo(), opt_game(), opt_json(),
                    flag("--quiet", "Suppress progress logs", "-q"),
                },
                {
                    "btk tas seek 1 --mode sr --work out/tas",
                    "btk tas seek 1 --mode hr --full-rewards --work out/tas",
                },
                {}, cmd_seek,
            },
            CommandSpec{
                "refine", CommandGroup::Tas,
                "Refine an existing route into pure arrow-key step sequences via beam search",
                "btk tas refine <level|1..13> --route <file> [options]",
                {
                    val("--route", "FILE", "Input route JSON or route.ctl"),
                    val("--level", "1..13", "Official level number (alternative to positional)"),
                    val("--passes", "N", "Number of refinement passes", "", "1"),
                    val("--beam", "N", "Beam width", "", "2"),
                    val("--hold", "N", "Initial key hold duration in frames", "", "8"),
                    flag("--multiscale", "Refine across hold schedule 8 -> 4 -> 2 -> 1"),
                    flag("--diagonal", "Allow diagonal key combinations"),
                    flag("--no-diagonal", "Restrict to 4 cardinal directions"),
                    val("--sector", "N", "Starting sector", "", "1"),
                    val("--ball", "BALL", "Starting ball override"),
                    val("--backend", "NAME", "Simulation backend (auto|pool|fork)"),
                    val("--route-out", "FILE", "Write refined route JSON"),
                    val("--trace-csv", "FILE", "Export per-frame ball trace CSV"),
                    opt_workers("1"),
                    opt_out("Write refinement report JSON", "FILE"),
                    opt_work(), opt_nmo(), opt_game(), opt_json(),
                    flag("--quiet", "Suppress progress logs", "-q"),
                },
                {"btk tas refine 1 --route verified.json --multiscale -w 8"},
                {}, cmd_refine,
            },
            CommandSpec{
                "records", CommandGroup::Tas,
                "Display replayed SR times and HR scores for all 13 retail levels",
                "btk tas records [options]",
                {opt_work(), opt_json()},
                {"btk tas records --work out/tas"},
                {}, cmd_records,
            },
        },
        nullptr,
    });

    // -------------------------------------------------------------------------
    // Group 6: Setup & Environment
    // -------------------------------------------------------------------------
    cmds.push_back(CommandSpec{
        "config", CommandGroup::Setup,
        "Inspect or save nmo, game, and elements paths in btk.toml or user config",
        "btk config [path | set <nmo|game|elements> <value> [--project]] [options]",
        {
            flag("--project", "Write setting to ./btk.toml instead of user config"),
            opt_json(),
        },
        {
            "btk config",
            "btk config set nmo /path/to/nmo",
            "btk config set game /path/to/Ballance",
        },
        {}, cmd_config,
    });

    cmds.push_back(CommandSpec{
        "doctor", CommandGroup::Setup,
        "Diagnose nmo CLI, libnmo shared library, game assets, and embedded data",
        "btk doctor [options]",
        {
            flag("--fix", "Extract missing cached retail element meshes automatically"),
            val("--elements", "DIR", "Extracted retail element meshes directory"),
            opt_nmo(), opt_game(), opt_json(),
        },
        {"btk doctor", "btk doctor --fix"},
        {}, cmd_doctor,
    });

    cmds.push_back(CommandSpec{
        "completion", CommandGroup::Setup,
        "Print shell completion script (zsh, bash, fish, powershell) or setup guide",
        "btk completion [zsh|bash|fish|powershell]",
        {},
        {
            "btk completion",
            "eval \"$(btk completion zsh)\"",
            "btk completion powershell | Out-String | Invoke-Expression",
        },
        {}, cmd_completion,
    });

    return cmds;
}

} // namespace btk::cli
