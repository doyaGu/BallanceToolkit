#include "btk/rooms/solve.hpp"
#include "btk/rooms/catalog.hpp"
#include "btk/core/json_util.hpp"
#include <algorithm>
#include <map>
#include <set>
#include <stdexcept>
#include <utility>

namespace btk::rooms {
namespace {
using Strings = std::vector<std::string>;
struct State {
    size_t stage = 0;
    std::string room, ball;
    Strings boxes, loose;
    std::set<std::string> open;
    std::map<std::string, int> filled;
    auto operator<=>(const State&) const = default;
};
bool has(const Strings& list, const std::string& key) {
    return std::find(list.begin(), list.end(), key) != list.end();
}
void check_ball(const std::string& ball) {
    if (ball != "Wood" && ball != "Paper" && ball != "Stone")
        throw std::invalid_argument("unknown material: " + ball);
}
struct Pit {
    std::string id;
    int capacity;
    Strings balls;
    std::vector<std::pair<std::string, std::string>> entries;
};
struct Stage {
    BoardSpec board;
    State initial;
    std::vector<Pit> pits;
    std::vector<PushRule> boxes, loose;
    Strings finish;
};
std::vector<yyjson_val*> array(yyjson_val* obj, const char* key) {
    std::vector<yyjson_val*> values;
    size_t i, n;
    yyjson_val* v;
    yyjson_arr_foreach(yyjson_obj_get(obj, key), i, n, v) values.push_back(v);
    return values;
}
Strings strings(yyjson_val* obj, const char* key) {
    Strings out;
    for (auto v : array(obj, key))
        out.emplace_back(yyjson_get_str(v));
    return out;
}

// Consume the compiler's legal moves, including stoppers and generated
// pushes, so rendered and solved boards use the same adjacency rules.
Stage prepare(BoardSpec board, size_t index) {
    Stage s;
    auto& start = s.initial;
    start.stage = index;
    start.room = board.start_tile.value();
    start.ball = board.start_ball;
    start.boxes = board.box_starts;
    std::sort(start.boxes.begin(), start.boxes.end());
    for (auto& fb : board.free_balls) {
        check_ball(fb.kind);
        start.loose.push_back(fb.start_room);
    }
    for (auto& [id, t] : board.tiles)
        if (t.trafo) check_ball(*t.trafo);
    for (auto& link : board.links) {
        const auto& spec = RoomCatalog::instance().require_link(link.kind);
        if (spec.requires_latch && !link.latch_id) throw std::invalid_argument("missing latch_id");
    }
    auto doc = core::JsonDoc::parse(derive_board_semantics_json(board, false));
    if (board.tiles.at(*board.goal_tile).native_pad != "Floor_Checkpoint")
        s.finish = strings(doc.root(), "goal_allowed_balls");
    for (auto v : array(doc.root(), "pits")) {
        Pit p;
        p.id = core::json_str(v, "id").value();
        p.capacity = static_cast<int>(core::json_int(v, "capacity").value());
        if (p.capacity < 1) throw std::invalid_argument("invalid pit capacity");
        p.balls = strings(v, "push_balls");
        for (auto entry : array(v, "entries"))
            p.entries.emplace_back(yyjson_get_str(yyjson_arr_get(entry, 0)),
                                   yyjson_get_str(yyjson_arr_get(entry, 1)));
        start.filled[p.id] = 0;
        s.pits.push_back(std::move(p));
    }
    auto read = [&](const char* key, std::vector<PushRule>& rules) {
        for (auto v : array(doc.root(), key)) {
            PushRule p;
            p.pusher_room = core::json_str(v, "pusher_room").value();
            p.from_room = core::json_str(v, "from_room").value();
            p.to_room = core::json_str(v, "to_room").value();
            p.player_follows = core::json_bool(v, "player_follows").value();
            p.push_balls = strings(v, "push_balls");
            p.clear_rooms = strings(v, "clear_rooms");
            p.requires_pit = core::json_str(v, "requires_pit");
            p.requires_latch = core::json_str(v, "requires_latch");
            rules.push_back(std::move(p));
        }
    };
    read("box_pushes", s.boxes);
    read("free_ball_pushes", s.loose);
    s.board = std::move(board);
    return s;
}

std::vector<Stage> stages(const BoardSpec& b) {
    if (!b.start_tile || !b.goal_tile || !b.tiles.contains(*b.start_tile) ||
        !b.tiles.contains(*b.goal_tile))
        throw std::invalid_argument("puzzle needs a start and a goal tile");
    check_ball(b.start_ball);
    std::vector<Stage> result;
    auto cps = b.checkpoints;
    std::sort(cps.begin(), cps.end(), [](auto& a, auto& z) { return a.sector_before < z.sector_before; });
    for (size_t i = 0; i <= cps.size(); ++i) {
        BoardSpec part = b;
        if (!cps.empty()) {
            int sector = static_cast<int>(i) + 1;
            if (i < cps.size() && (cps[i].sector_before != sector || cps[i].sector_after != sector + 1))
                throw std::invalid_argument("non-contiguous puzzle checkpoints");
            if (i) part.start_tile = cps[i - 1].tile_id;
            if (i < cps.size()) part.goal_tile = cps[i].tile_id;
            part.checkpoints.clear();
            auto outside = [&](auto& id) { return b.tiles.at(id).sector != sector; };
            std::erase_if(part.tiles, [&](auto& kv) {
                return outside(kv.first) && kv.first != part.start_tile && kv.first != part.goal_tile;
            });
            std::erase_if(part.links, [&](auto& e) { return e.sector != sector; });
            std::erase_if(part.chutes, [&](auto& e) { return e.sector != sector; });
            std::erase_if(part.box_starts, outside);
            std::erase_if(part.free_balls, [&](auto& f) { return outside(f.start_room); });
            std::erase_if(part.switches, [&](auto& sw) { return outside(sw.room); });
            auto inactive = [&](auto& r) {
                return !part.tiles.contains(r.pusher_room) || !part.tiles.contains(r.from_room) ||
                       !part.tiles.contains(r.to_room);
            };
            std::erase_if(part.manual_box_pushes, inactive);
            std::erase_if(part.free_ball_pushes, inactive);
        }
        result.push_back(prepare(std::move(part), i));
    }
    return result;
}

template <class Emit> void expand(const Stage& stage, const State& s, Emit emit) {
    const auto& b = stage.board;
    auto full = [&](const std::string& id) {
        for (auto& p : stage.pits)
            if (p.id == id) return s.filled.at(id) >= p.capacity;
        throw std::invalid_argument("unknown pit: " + id);
    };
    auto enabled = [&](auto& rule) {
        return (!rule.requires_latch || s.open.contains(*rule.requires_latch)) &&
               (!rule.requires_pit || full(*rule.requires_pit));
    };
    if (auto t = b.tiles.at(s.room).trafo; t && *t != s.ball) {
        auto n = s;
        n.ball = *t;
        emit(n, "TRAFO " + s.ball + "->" + *t + " @" + s.room);
    }
    for (const auto& e : b.links) {
        bool forward = e.u == s.room;
        if (!forward && e.v != s.room) continue;
        const auto& spec = RoomCatalog::instance().require_link(e.kind);
        if (!forward && spec.directed) continue;
        if (e.blocked_by_box_at && has(s.boxes, *e.blocked_by_box_at)) continue;
        const auto& k = spec.edge_kind;
        auto n = s;
        n.room = forward ? e.v : e.u;
        std::string action = "MOVE";
        if (k == "paper_lift" || k == "paper_slabs") {
            if (s.ball != "Paper") continue;
        } else if (k == "plates") {
            if (s.ball == "Stone") continue;
        } else if (k == "box_pit") {
            if (!full(e.pit_id.value_or(e.u))) continue;
        } else if (k == "switch_bridge" || k == "stonebox" || k == "drawbridge") {
            const auto& latch = e.latch_id.value();
            if (!s.open.contains(latch)) {
                if (k != "drawbridge" || !forward || s.ball == "Paper") continue;
                n.open.insert(latch);
                action = "TIP " + latch;
            }
        } else if (k != "open" && k != "drop")
            throw std::invalid_argument("unknown puzzle edge: " + k);
        emit(n, action + " " + s.room + "->" + n.room);
    }
    auto push = [&](const PushRule& p, bool cargo) {
        if (p.pusher_room != s.room || !has(p.push_balls, s.ball) || !enabled(p) ||
            has(s.boxes, p.to_room) || has(s.loose, p.to_room))
            return;
        for (auto& id : p.clear_rooms)
            if (has(s.boxes, id)) return;
        auto& objects = cargo ? s.loose : s.boxes;
        for (size_t i = 0; i < objects.size(); ++i)
            if (objects[i] == p.from_room) {
                auto n = s;
                (cargo ? n.loose : n.boxes)[i] = p.to_room;
                if (!cargo) std::sort(n.boxes.begin(), n.boxes.end());
                if (p.player_follows) n.room = p.from_room;
                emit(n, (cargo ? "PUSH_BALL " + b.free_balls[i].id + " " : "PUSH_BOX ") + p.from_room +
                            "->" + p.to_room);
            }
    };
    for (auto& p : stage.boxes)
        push(p, false);
    for (auto& p : stage.pits)
        if (!full(p.id) && has(p.balls, s.ball)) {
            for (auto& [from, box] : p.entries)
                if (from == s.room && has(s.boxes, box)) {
                    auto n = s;
                    n.boxes.erase(std::find(n.boxes.begin(), n.boxes.end(), box));
                    ++n.filled.at(p.id);
                    n.room = box;
                    emit(n, "FILL_PIT " + p.id + " @" + box);
                }
        }
    for (auto& p : stage.loose)
        push(p, true);
    for (auto& sw : b.switches) {
        if (sw.room != s.room || s.open.contains(sw.latch_id) || !has(sw.player_balls, s.ball) ||
            !enabled(sw))
            continue;
        auto n = s;
        n.open.insert(sw.latch_id);
        if (!sw.needs_free_ball_kind)
            emit(n, "SWITCH " + sw.id);
        else
            for (size_t i = 0; i < s.loose.size(); ++i) {
                if (s.loose[i] != sw.free_ball_room.value_or(s.room) ||
                    b.free_balls[i].kind != sw.needs_free_ball_kind)
                    continue;
                auto used = n;
                used.loose[i].clear();
                emit(used, "SWITCH " + sw.id + " with " + b.free_balls[i].id);
            }
    }
}
} // namespace

PuzzleSolution solve_board(const BoardSpec& board, int limit) {
    if (limit < 1) throw std::invalid_argument("expected positive puzzle state limit");
    auto levels = stages(board);
    struct Step {
        const State* state;
        size_t parent;
        std::string action;
    };
    std::set<State> visited;
    std::vector<Step> queue;
    auto enqueue = [&](State n, size_t parent, std::string action) {
        // Only the material survives a sector change. Do not choose a
        // locally shortest exit if it makes a later sector impossible.
        while (n.stage + 1 < levels.size() && n.room == levels[n.stage].board.goal_tile) {
            auto ball = n.ball;
            n = levels[n.stage + 1].initial;
            n.ball = ball;
        }
        if (!visited.contains(n)) {
            if (visited.size() >= static_cast<size_t>(limit)) return false;
            auto it = visited.insert(std::move(n)).first;
            queue.push_back({&*it, parent, std::move(action)});
        }
        return true;
    };
    enqueue(levels.front().initial, 0, "");
    PuzzleSolution result;
    for (size_t i = 0; i < queue.size(); ++i) {
        auto& s = *queue[i].state;
        auto& level = levels[s.stage];
        if (s.room == level.board.goal_tile && (level.finish.empty() || has(level.finish, s.ball))) {
            result.status = "solved";
            result.exit_ball = s.ball;
            for (size_t j = i; j; j = queue[j].parent)
                result.actions.push_back(queue[j].action);
            std::reverse(result.actions.begin(), result.actions.end());
            break;
        }
        // A goal already queued before the cap is still a shortest witness.
        if (result.status == "inconclusive") continue;
        bool capped = false;
        expand(level, s, [&](const State& next, std::string action) {
            if (!enqueue(next, i, std::move(action))) capped = true;
        });
        if (capped) result.status = "inconclusive";
    }
    result.states = static_cast<int>(visited.size());
    if (result.status.empty()) result.status = "unreachable";
    return result;
}

std::string PuzzleSolution::to_json() const {
    core::JsonMutDoc doc;
    auto d = doc.get();
    auto root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_strcpy(d, root, "status", status.c_str());
    yyjson_mut_obj_add_int(d, root, "states", states);
    if (status == "solved") {
        yyjson_mut_obj_add_uint(d, root, "min_steps", actions.size());
        yyjson_mut_obj_add_strcpy(d, root, "exit_ball", exit_ball.c_str());
        auto list = yyjson_mut_obj_add_arr(d, root, "actions");
        for (auto& action : actions)
            yyjson_mut_arr_add_strcpy(d, list, action.c_str());
    }
    return doc.dump(YYJSON_WRITE_PRETTY);
}
} // namespace btk::rooms
