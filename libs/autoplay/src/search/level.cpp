#include "btk/autoplay/level.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <sstream>

namespace btk::autoplay {

namespace {

constexpr int kExploreAttempts = 10;
constexpr double kNearLink = 15.0;
constexpr double kTakeOut = 3.5;
constexpr double kNearAim = 6.0;
constexpr int kOffGround = 30;
constexpr int kSectorFrames = 12000;

Terrain remove_cells_near(const Terrain& src, btk::core::Vec3d at, double radius) {
    Terrain out;
    out.rails = src.rails;
    out.marks = src.marks;
    out.spans = src.spans;
    for (std::size_t col = 0; col < src.layers.cell_count(); ++col) {
        const uint64_t key = src.layers.cell_keys[col];
        const Cell c = unpack_cell(key);
        if (std::hypot(cell_centre(c.i) - at.x, cell_centre(c.j) - at.z) < radius) continue;
        out.layers.push_cell(key, src.layers.col_values(col));
    }
    return out;
}

} // namespace

LevelExplorer::LevelExplorer(
    btk::core::Nmo nmo,
    std::filesystem::path game,
    std::filesystem::path level_nmo,
    std::filesystem::path work,
    std::string start_ball,
    int workers,
    std::function<void(const std::string&)> log)
    : nmo_(std::move(nmo)),
      game_(std::move(game)),
      level_nmo_(std::move(level_nmo)),
      work_(std::move(work)),
      start_ball_(std::move(start_ball)),
      workers_(std::max(1, workers)),
      log_(std::move(log)),
      runner_(nmo_, game_, level_nmo_, work_) {
    std::filesystem::create_directories(work_);
    auto base = btk::extract::load_scene(level_nmo_, nmo_, true);
    parts_placed_ = ground_parts(level_nmo_, game_, nmo_);
    scene_ = base;
    scene_.insert(scene_.end(), parts_placed_.begin(), parts_placed_.end());

    // Separate fixed mechanism platforms from loose/pushable obstacles (boxes, loose balls)
    // so routes can pass through pushable boxes with push holds instead of dead-ending.
    std::vector<btk::extract::SceneObject> fixed_parts;
    std::vector<btk::extract::SceneObject> loose_parts;
    for (const auto& obj : parts_placed_) {
        const bool is_loose = (obj.name.rfind("P_Box", 0) == 0) ||
                              (obj.name.rfind("P_Ball_", 0) == 0);
        if (is_loose) {
            loose_parts.push_back(obj);
            loose_boxes_.push_back(obj.at);
        } else {
            fixed_parts.push_back(obj);
        }
    }
    for (const auto& obj : base) {
        if (obj.name.rfind("P_Box", 0) == 0 || obj.name.rfind("P_Ball_", 0) == 0) {
            loose_boxes_.push_back(obj.at);
        }
    }

    for (const auto& ff : fan_fields(level_nmo_, game_, nmo_)) {
        lifts_.push_back({(ff.low.x + ff.high.x) * 0.5, ff.low.y, (ff.low.z + ff.high.z) * 0.5});
    }
    ground_ = build_ground(base, fixed_parts);
    parts_ = compute_patches(ground_);
    links_ = compute_links(ground_, parts_, lifts_);
    explorer_ = std::make_unique<Explorer>(
        ground_, parts_, runner_, work_ / "trials.json", workers_, log_);

    std::vector<std::string> names;
    names.reserve(ground_.marks.size());
    for (const auto& [k, _] : ground_.marks) names.push_back(k);
    std::sort(names.begin(), names.end());
    for (const auto& n : names) {
        if (n.rfind("PR_Resetpoint_", 0) == 0) resets_.push_back(n);
    }
    for (const auto& n : names) {
        if (n.rfind("PC_TwoFlames_", 0) == 0 || n.rfind("PC_CheckPoints_", 0) == 0) {
            goals_.push_back(n);
        }
    }
    for (const auto& n : names) {
        if (n.rfind("PE_Balloon_", 0) == 0) {
            goals_.push_back(n);
            break;
        }
    }
}

std::map<std::string, Node> LevelExplorer::trafos_of(const Terrain& g) const {
    std::map<std::string, Node> out;
    for (const auto& [name, at] : g.marks) {
        if (name.rfind("P_Trafo_", 0) != 0) continue;
        if (auto n = terrain_nearest(g, at); n.has_value()) {
            out[name] = *n;
        }
    }
    return out;
}

void LevelExplorer::remake_world() {
    parts_ = compute_patches(ground_);
    links_ = compute_links(ground_, parts_, lifts_);
    explorer_ = std::make_unique<Explorer>(
        ground_, parts_, runner_, work_ / "trials.json", workers_, log_);
}

ExploreSectorResult LevelExplorer::play_sector(int k, const std::string& ball) {
    ExploreSectorResult result;
    result.sector = k;
    result.ball = ball;
    if (k < 1 || static_cast<std::size_t>(k) > resets_.size() ||
        static_cast<std::size_t>(k) > goals_.size()) {
        result.attempts.push_back("sector index out of range");
        return result;
    }

    const std::string& reset_name = resets_[static_cast<std::size_t>(k - 1)];
    const std::string& goal_name = goals_[static_cast<std::size_t>(k - 1)];
    const btk::core::Vec3d g_pos = ground_.marks.at(goal_name);
    auto at_node = terrain_nearest(ground_, ground_.marks.at(reset_name), 4);

    std::set<std::pair<std::string, std::string>> banned;
    std::vector<std::pair<double, double>> rushes;
    std::vector<std::tuple<double, double, int>> pushes;
    std::optional<btk::core::Vec3d> last_where;

    auto near_loose_box = [&](double x, double z, double r = 7.5) {
        for (const auto& lb : loose_boxes_) {
            if (std::hypot(lb.x - x, lb.z - z) < r) return true;
        }
        return false;
    };

    for (int attempt = 0; attempt < kExploreAttempts; ++attempt) {
        auto goal_node = terrain_nearest(ground_, g_pos, 4);
        if (!goal_node.has_value()) goal_node = terrain_nearest(ground_, g_pos, kOffGround);
        if (!at_node.has_value() || !goal_node.has_value()) {
            result.attempts.push_back("start or goal off the ground");
            return result;
        }
        const auto trafos = trafos_of(ground_);
        auto way = find_explore_way(
            *explorer_, links_, *at_node, *goal_node, ball, trafos, k, 40, banned);
        if (!way.has_value()) {
            result.attempts.push_back("no way");
            return result;
        }
        auto points = route_explore_way(*explorer_, *way, *at_node, *goal_node, trafos, ball);
        if (goal_name.rfind("PE_", 0) == 0) {
            SteerPoint gp;
            gp.x = g_pos.x;
            gp.z = g_pos.z;
            points.push_back(gp);
        }
        // Automatically mark points passing through loose boxes as push targets
        for (auto& pt : points) {
            if (pt.hold == 0 && near_loose_box(pt.x, pt.z, 5.5)) {
                pt.hold = 180;
            }
        }
        for (const auto& [rx, rz] : rushes) {
            for (auto& pt : points) {
                if (std::hypot(pt.x - rx, pt.z - rz) < 1.5) pt.hold = -1;
            }
        }
        for (const auto& [px, pz, ph] : pushes) {
            for (auto& pt : points) {
                if (std::hypot(pt.x - px, pt.z - pz) < 3.0) pt.hold = ph;
            }
        }
        const std::string run_name = "s" + std::to_string(k) + "_a" + std::to_string(attempt);
        auto out = runner_.run(points, k, ball, kSectorFrames, run_name);
        result.outcome = out;
        result.attempts.push_back(std::to_string(way->steps.size()) + " steps: " + out.summary());
        if (log_) log_("  attempt " + std::to_string(attempt) + ": " + result.attempts.back());
        if (out.done()) {
            return result;
        }
        if (out.trace.empty()) return result;

        const auto [where, index] = out.failure();
        result.failed_at = where;

        // If stuck near a loose box, escalate push duration instead of excising the floor
        if (index >= 0 && static_cast<std::size_t>(index) < points.size() && near_loose_box(where.x, where.z, 8.5)) {
            const auto& aim = points[static_cast<std::size_t>(index)];
            const int cur_h = std::max(180, aim.hold);
            if (cur_h < 420) {
                pushes.emplace_back(aim.x, aim.z, cur_h + 120);
                if (log_) log_("  escalating box push at point " + std::to_string(index) + " to " + std::to_string(cur_h + 120));
                continue;
            }
        }

        // Check if failure occurred near a non-static link and ban it
        double best_link_d = kNearLink;
        std::optional<std::pair<std::string, std::string>> ban_cand;
        for (const auto& st : way->steps) {
            if (st.kind != "link" || !st.link.has_value() || st.link->is_static) continue;
            const auto pa = node_point(st.a, ground_);
            const auto pb = node_point(st.b, ground_);
            const double d = std::min(
                btk::core::v_len(btk::core::v_sub(pa, where)),
                btk::core::v_len(btk::core::v_sub(pb, where)));
            if (d < best_link_d) {
                best_link_d = d;
                ban_cand = {st.link->key(), st.ball};
            }
        }
        if (ban_cand.has_value()) {
            banned.insert(*ban_cand);
            if (log_) log_("  banning link " + ban_cand->first + " for " + ban_cand->second);
            continue;
        }

        if (index >= 0 && static_cast<std::size_t>(index) < points.size() &&
            (!last_where.has_value() ||
             btk::core::v_len(btk::core::v_sub(*last_where, where)) > 6.0)) {
            last_where = where;
            rushes.emplace_back(points[static_cast<std::size_t>(index)].x,
                                points[static_cast<std::size_t>(index)].z);
            if (log_) log_("  adding rush at point " + std::to_string(index));
            continue;
        }

        btk::core::Vec3d out_at = where;
        if (index >= 0 && static_cast<std::size_t>(index) < points.size()) {
            const auto& aim = points[static_cast<std::size_t>(index)];
            if (std::hypot(aim.x - where.x, aim.z - where.z) < kNearAim) {
                out_at = {aim.x, where.y, aim.z};
            }
        }
        if (log_) {
            log_("  excising terrain around (" + std::to_string(static_cast<int>(out_at.x)) +
                 ", " + std::to_string(static_cast<int>(out_at.z)) + ")");
        }
        ground_ = remove_cells_near(ground_, out_at, kTakeOut);
        remake_world();
        at_node = terrain_nearest(ground_, ground_.marks.at(reset_name), 4);
        rushes.clear();
        last_where.reset();
    }
    return result;
}

std::vector<ExploreSectorResult> LevelExplorer::play(const std::optional<std::vector<int>>& sectors) {
    std::string ball = start_ball_;
    std::vector<ExploreSectorResult> results;
    const std::size_t count = sector_count();
    for (std::size_t idx = 1; idx <= count; ++idx) {
        const int k = static_cast<int>(idx);
        if (sectors.has_value() &&
            std::find(sectors->begin(), sectors->end(), k) == sectors->end()) {
            continue;
        }
        if (log_) {
            log_("== sector " + std::to_string(k) + ": " + resets_[idx - 1] +
                 " to " + goals_[idx - 1] + " as " + ball);
        }
        auto res = play_sector(k, ball);
        if (res.passed() && !res.outcome->kind().empty()) {
            ball = res.outcome->kind();
        }
        results.push_back(std::move(res));
    }
    return results;
}

} // namespace btk::autoplay
