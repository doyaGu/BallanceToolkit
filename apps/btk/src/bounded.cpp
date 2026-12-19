#include "bounded.hpp"
#include "btk/autoplay/objectives.hpp"
#include "btk/core/project.hpp"
#include <algorithm>
#include <queue>
#include <stdexcept>

namespace btk::cli {
using namespace btk::autoplay;
namespace {
std::string field(yyjson_val *obj, const char *key) {
    auto value = btk::core::json_str(obj, key);
    if (!value || value->empty())
        throw std::invalid_argument(std::string("missing room field: ") + key);
    return std::string(*value);
}
btk::core::Vec3d point(yyjson_val *array) {
    if (yyjson_arr_size(array) != 3)
        throw std::invalid_argument("invalid room position");
    double coords[3];
    for (size_t i = 0; i < 3; ++i) {
        auto v = yyjson_arr_get(array, i);
        if (!yyjson_is_num(v))
            throw std::invalid_argument("expected numeric coordinates");
        coords[i] = yyjson_get_num(v);
    }
    return {coords[0], coords[1], coords[2]};
}
using Boxes = std::map<std::string, std::string>;
struct Move {
    std::string from, to, box;
};
struct RoomState {
    std::string player;
    Boxes boxes;
    std::vector<Move> path;
};

// Search the finite tile graph before issuing physics commands. A push moves
// the player into the old box tile and requires an unoccupied destination.
void room_plan(GoalPlan &plan, yyjson_val *room, yyjson_val *request) {
    const auto id = field(room, "entity_id");
    const int sector = static_cast<int>(btk::core::json_int(room, "sector").value_or(1));
    std::map<std::string, btk::core::Vec3d> tiles;
    std::map<std::string, yyjson_val *> boxes;
    RoomState initial;
    initial.player =
        yyjson_obj_get(request, "start_tile") ? field(request, "start_tile") : field(room, "entry_tile");
    size_t i, n;
    yyjson_val *v;
    yyjson_arr_foreach(yyjson_obj_get(room, "tiles"), i, n, v)
        tiles[yyjson_obj_get(v, "local_id") ? field(v, "local_id") : field(v, "id")] =
            point(yyjson_obj_get(v, "center"));
    yyjson_arr_foreach(yyjson_obj_get(room, "boxes"), i, n, v) {
        auto name = field(v, "entity_id");
        boxes[name] = v;
        if (request)
            initial.boxes[name] = field(v, "start_tile");
    }
    auto target = request ? field(request, "goal_tile") : field(room, "exit_tile");
    auto goal = request ? field(request, "goal_box_id") : std::string{};
    if (request && !boxes.contains(goal) && boxes.contains(id + "/box/" + goal))
        goal = id + "/box/" + goal;
    if (!tiles.contains(target) || !tiles.contains(initial.player) || (request && !boxes.contains(goal)))
        throw std::invalid_argument("unknown target in room " + id);
    std::queue<RoomState> queue;
    std::set<std::pair<std::string, Boxes>> seen;
    auto enqueue = [&](RoomState next) {
        if (seen.size() > 100000)
            throw std::runtime_error("room state limit exceeded");
        if (seen.emplace(next.player, next.boxes).second)
            queue.push(std::move(next));
    };
    enqueue(initial);
    while (!queue.empty()) {
        auto state = std::move(queue.front());
        queue.pop();
        if ((request ? state.boxes.at(goal) : state.player) == target) {
            auto add = [&](const std::string &tile, double radius, const std::string &box = "") {
                SemanticSubgoal sg;
                sg.sector = sector;
                sg.subgoal_id = id + "/" + std::to_string(plan.goals.size() + 1);
                sg.kind = box.empty() ? "reach" : "push_box";
                sg.target = tiles.at(tile);
                sg.radius = radius;
                if (!box.empty()) {
                    auto b = boxes.at(box);
                    sg.box_name = std::string(btk::core::json_str(b, "native_name").value_or(box));
                    if (auto spawn = yyjson_obj_get(b, "spawn_position"))
                        sg.box_spawn = point(spawn);
                    sg.stand_target = plan.goals.back().target;
                }
                plan.goals.push_back(std::move(sg));
            };
            if (!request)
                add(initial.player, 2.6);
            for (const auto &step : state.path) {
                if (!step.box.empty())
                    add(step.from, 2.2);
                add(step.to, step.box.empty() ? 2.5 : 2.4, step.box);
            }
            if (request && state.path.empty()) {
                add(initial.player, 2.2);
                add(target, 2.4, goal);
            }
            return;
        }
        std::map<std::string, std::string> occupied;
        for (const auto &[box, tile] : state.boxes)
            occupied[tile] = box;
        yyjson_arr_foreach(yyjson_obj_get(room, "player_edges"), i, n, v) {
            if (field(v, "from_tile") != state.player)
                continue;
            auto to = field(v, "to_tile");
            if (occupied.contains(to))
                continue;
            auto next = state;
            next.path.push_back({state.player, to, {}});
            next.player = to;
            enqueue(std::move(next));
        }
        if (!request)
            continue;
        yyjson_arr_foreach(yyjson_obj_get(room, "legal_box_pushes"), i, n, v) {
            if (field(v, "stand_tile") != state.player)
                continue;
            auto from = field(v, "from_tile"), to = field(v, "to_tile");
            if (!occupied.contains(from) || occupied.contains(to))
                continue;
            auto next = state;
            next.path.push_back({state.player, to, occupied.at(from)});
            next.player = from;
            next.boxes[occupied.at(from)] = to;
            enqueue(std::move(next));
        }
    }
    throw std::invalid_argument("unreachable room goal in " + id);
}
} // namespace

Solution solve_bounded(Solver &solver, const SolverConfig &cfg, const SolveOptions &opts,
                       BoundedOptions &limits, const std::filesystem::path &project, yyjson_val *objectives,
                       bool finish) {
    GoalPlan plan;
    plan.node_budget = limits.nodes;
    plan.max_frames = limits.frames;
    plan.step_frames = limits.step;
    const auto &markers = solver.markers();
    if (opts.first > static_cast<int>(markers.size()) ||
        opts.last.value_or(opts.first) > static_cast<int>(markers.size()))
        throw std::invalid_argument("sector outside level");
    std::map<std::string, yyjson_val *> requests;
    if (objectives && !yyjson_is_arr(objectives))
        throw std::invalid_argument("expected array of room_goals");
    size_t i, n;
    yyjson_val *r;
    yyjson_arr_foreach(objectives, i, n, r) {
        if (!requests.emplace(field(r, "room_id"), r).second)
            throw std::invalid_argument("duplicate room goal");
    }
    auto semantics = project / "gameplay_semantics.json";
    if (std::filesystem::is_regular_file(semantics)) {
        if (btk::core::inspect_project(project).status != "passed")
            throw std::invalid_argument("unverified project semantics");
        auto doc = btk::core::JsonDoc::parse_file(semantics);
        yyjson_arr_foreach(yyjson_obj_get(doc.root(), "rooms"), i, n, r) {
            int sector = static_cast<int>(btk::core::json_int(r, "sector").value_or(1));
            if (sector < opts.first || (opts.last && sector > *opts.last))
                continue;
            auto id = field(r, "entity_id");
            auto it = requests.find(id);
            room_plan(plan, r, it == requests.end() ? nullptr : it->second);
            if (it != requests.end())
                requests.erase(it);
        }
    }
    if (!requests.empty())
        throw std::invalid_argument("unknown room goal: " + requests.begin()->first);
    const bool constrained = !limits.goals.empty();
    for (const auto& g : limits.goals) {
        if (g.sector < opts.first || g.sector > opts.last.value_or(int(markers.size())))
            throw std::invalid_argument("constraint outside solve sectors");
        plan.goals.push_back(g);
    }
    for (const auto &marker : markers) {
        if (marker.sector < opts.first || (opts.last && marker.sector > *opts.last) ||
            (!finish && marker.kind == "finish"))
            continue;
        SemanticSubgoal sg;
        sg.subgoal_id = marker.id;
        sg.kind = marker.kind;
        sg.target = marker.target;
        sg.sector = marker.sector;
        if (sg.kind == "checkpoint")
            sg.checkpoint_sector = sg.sector;
        sg.radius = 5;
        plan.goals.push_back(sg);
    }
    std::stable_sort(plan.goals.begin(), plan.goals.end(),
                     [](auto &a, auto &b) { return a.sector < b.sector; });
    if (plan.goals.empty())
        throw std::invalid_argument("no semantic goals");
    plan.validate();
    Solution sol;
    sol.official_level = cfg.official_level;
    sol.level_nmo = solver.level_path();
    auto sim = PoolSim::start(cfg.nmo, cfg.game, sol.level_nmo, cfg.work / "bounded", opts.first,
                              solver.start_ball(), cfg.workers);
    sol.opening = sim->opening();
    bind_checkpoints(plan.goals, sim->state(), opts.first);
    TerrainPlanner planner([&]() { return solver.scene(); });
    for (const auto &goal : plan.goals) {
        bind_goals(plan.goals, sim->state(), goal.sector);
        SearchGoalResult result;
        int remaining = limits.nodes - limits.used;
        // Stay in the same simulation. Beyond the last requested visit in a sector,
        // use the sector navigator for detours that local steering cannot see.
        if (constrained && remaining > 0 && (goal.kind == "checkpoint" || goal.kind == "finish") &&
            !subgoal_satisfied(goal, sim->state(), 0)) {
            for (int seed = 1; seed <= 4 && remaining > 0 && !result.win_sim; ++seed) {
                auto seeker = solver.prepare_sector_seeker(goal.sector, sim, seed, seed % 2 == 1);
                auto* node = seeker->seek(std::min(remaining, seed == 4 ? remaining : 2000), nullptr, true);
                if (node && node->sim && node->state.frame <= limits.frames &&
                    subgoal_satisfied(goal, node->state, 0)) {
                    result.win_sim = node->sim->fork();
                    result.win_commands = node_commands(node);
                }
                result.nodes_used += seeker->tries;
                remaining -= seeker->tries;
                seeker->close();
            }
        } else {
            result = search_goal(sim, goal, cfg.workers, remaining, limits.frames, limits.step, &planner);
        }
        limits.used += result.nodes_used;
        if (!result.win_sim || result.win_sim->state().frame > limits.frames || limits.used > limits.nodes) {
            limits.failed = goal.subgoal_id;
            sol.missed.push_back(goal.sector);
            break;
        }
        Leg leg;
        leg.ball = sim->state().ball;
        leg.sector = goal.sector;
        leg.tries = result.nodes_used;
        leg.commands = std::move(result.win_commands);
        leg.frames = result.win_sim->state().frame - sim->state().frame;
        sol.legs.push_back(std::move(leg));
        if (result.win_sim != sim)
            sim->close();
        sim = std::move(result.win_sim);
    }
    limits.goals = std::move(plan.goals);
    sol.frame = sim->state().frame;
    sol.final_state = sim->state();
    sol.finished = sol.missed.empty() && sim->state().finished;
    sim->close();
    return sol;
}
} // namespace btk::cli
