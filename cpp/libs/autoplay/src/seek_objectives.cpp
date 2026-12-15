#include "btk/autoplay/seek_objectives.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace btk::autoplay {
namespace {

std::string fmt_g(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.12g", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

std::string fmt_3f(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.3f", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

std::string fmt_9f(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.9f", v == 0.0 ? 0.0 : v);
    return std::string(buf);
}

btk::core::Vec3d behind_weight(btk::core::Vec3d weight, std::pair<double, double> axis) noexcept {
    return {weight.x - 8.0 * axis.first, weight.y - kBallUp, weight.z - 8.0 * axis.second};
}

std::vector<ObjectiveAction> roll_weight(
    const btk::runtime::State& state,
    int body,
    std::pair<double, double> axis,
    const std::string& label,
    bool retreat = false,
    double push_past = 0.0,
    double run_back = 8.0) {
    const auto& bodies = state.bodies();
    if (!bodies.has_value()) return {};
    auto it = bodies->find(body);
    if (it == bodies->end()) return {};
    const btk::core::Vec3d wp = it->second.position;
    if (btk::core::v_dist(state.at, wp) > std::max(17.0, run_back + 4.0)) return {};

    const double dx = axis.first;
    const double dz = axis.second;
    const auto bw = behind_weight(wp, axis);

    std::vector<ObjectiveAction> out;
    if (push_past > 4.0 && retreat) {
        const double bx = wp.x - run_back * dx;
        const double bz = wp.z - run_back * dz;
        const double rx = wp.x - 10.0 * dx;
        const double rz = wp.z - 10.0 * dz;
        const int pf = std::max(240, std::min(520, static_cast<int>(180.0 + 10.0 * (run_back + push_past))));
        for (double through : {push_past, push_past + 4.0, push_past + 8.0}) {
            out.push_back(ObjectiveAction{
                label,
                {
                    "steer 240 0 " + fmt_g(bx) + "," + fmt_g(bz),
                    "steer " + std::to_string(pf) + " 0 " + fmt_g(wp.x + through * dx) + "," +
                        fmt_g(wp.z + through * dz) + ",,rush",
                    "steer 220 0 " + fmt_g(rx) + "," + fmt_g(rz),
                    "step 300 0",
                },
            });
        }
        return out;
    }

    const std::vector<double> throughs = retreat
        ? std::vector<double>{-1.0, 1.5, 3.0}
        : std::vector<double>{1.5, 3.0};
    for (double through : throughs) {
        std::vector<std::string> cmds;
        cmds.push_back("steer 230 0 " + fmt_g(bw.x) + "," + fmt_g(bw.z));
        cmds.push_back("steer 120 0 " + fmt_g(wp.x + through * dx) + "," +
                       fmt_g(wp.z + through * dz) + ",,rush");
        if (retreat) {
            cmds.push_back("steer 140 0 " + fmt_g(bw.x) + "," + fmt_g(bw.z));
        }
        cmds.push_back("step 240 0");
        out.push_back(ObjectiveAction{label, std::move(cmds)});
    }
    return out;
}

std::pair<double, double> pusher_on_axis(
    btk::core::Vec3d start, std::pair<double, double> axis, double travel, double grid = 0.5) noexcept {
    const double dx = axis.first;
    const double dz = axis.second;
    const double origin = start.x * dx + start.z * dz;
    const double snapped = std::nearbyint((origin + travel) / grid) * grid - origin;
    return {start.x + snapped * dx, start.z + snapped * dz};
}

} // namespace

// ---------------------------------------------------------------------------
// PressSwitch
// ---------------------------------------------------------------------------

btk::core::Vec3d PressSwitch::approach() const noexcept {
    if (weight.has_value()) {
        return behind_weight(weight->second, sw.towards);
    }
    return {
        sw.pedal.x - 4.0 * sw.towards.first,
        sw.pedal.y,
        sw.pedal.z - 4.0 * sw.towards.second,
    };
}

std::optional<std::string> PressSwitch::material() const {
    return weight.has_value() ? weight_ball : std::optional<std::string>(ball);
}

bool PressSwitch::reached(const btk::runtime::State& state) const {
    const auto& bodies = state.bodies();
    const auto& turns = state.turns();
    if (!bodies.has_value() || !turns.has_value()) return false;
    auto bit = bodies->find(body);
    auto tit = turns->find(body);
    if (bit == bodies->end() || tit == turns->end()) return false;
    if (!(btk::core::v_dist(sw.pedal, bit->second.position) < 6.0 && sw.opened(tit->second))) {
        return false;
    }
    if (!weight.has_value()) return true;
    auto wit = bodies->find(weight->first);
    if (wit != bodies->end() && btk::core::v_dist(wit->second.position, weight->second) <= 3.0) {
        return false;
    }
    if (btk::core::v_dist(state.at, {sw.pedal.x, sw.pedal.y + kBallUp, sw.pedal.z}) <= 8.0) {
        return false;
    }
    if (weight->second.y > sw.pedal.y + 4.0 && state.at.y < weight->second.y - 4.0) {
        const double dx = sw.towards.first;
        const double dz = sw.towards.second;
        const double rx = state.at.x - weight->second.x;
        const double rz = state.at.z - weight->second.z;
        if (rx * dx + rz * dz > 0.0 && std::abs(rx * dz - rz * dx) < 8.0) {
            return false;
        }
    }
    return true;
}

std::vector<ObjectiveAction> PressSwitch::actions(const btk::runtime::State& state) const {
    const double dx = sw.towards.first;
    const double dz = sw.towards.second;
    if (weight.has_value()) {
        if (weight_ball.has_value() && state.ball != *weight_ball) return {};
        return roll_weight(state, weight->first, sw.towards, "roll weight onto switch", true, push_past, run_back);
    }
    if (state.ball != ball ||
        btk::core::v_dist(state.at, {sw.pedal.x, sw.pedal.y + kBallUp, sw.pedal.z}) > 11.0) {
        return {};
    }
    const int wait_frames = (ball == "Wood") ? 60 : 22;
    std::vector<ObjectiveAction> out;
    for (double across : {0.0, -1.5, 1.5}) {
        out.push_back(ObjectiveAction{
            "press switch",
            {
                "steer 180 0 " + fmt_g(sw.pedal.x + dx - across * dz) + "," +
                    fmt_g(sw.pedal.z + dz + across * dx) + ",,rush",
                "step " + std::to_string(wait_frames) + " 0",
            },
        });
    }
    if (ball == "Wood") {
        for (double across : {0.0, -1.5, 1.5}) {
            out.push_back(ObjectiveAction{
                "press switch",
                {
                    "steer 180 0 " + fmt_g(sw.pedal.x + 2.5 * dx - across * dz) + "," +
                        fmt_g(sw.pedal.z + 2.5 * dz + across * dx) + ",,push:90",
                    "step 45 0",
                },
            });
        }
    }
    return out;
}

// ---------------------------------------------------------------------------
// SlidePusher
// ---------------------------------------------------------------------------

btk::core::Vec3d SlidePusher::approach() const noexcept {
    if (weight.has_value()) return behind_weight(weight->second, pusher.axis);
    const auto [px, pz] = pusher_on_axis(start, pusher.axis, -(run_back + 0.5), 1.0);
    return {px, start.y - 1.1, pz};
}

std::optional<std::string> SlidePusher::material() const {
    return weight.has_value() ? std::nullopt : ball;
}

bool SlidePusher::reached(const btk::runtime::State& state) const {
    const auto& bodies = state.bodies();
    if (!bodies.has_value()) return false;
    auto it = bodies->find(body);
    return it != bodies->end() &&
           btk::core::v_dist(start, it->second.position) < 18.0 &&
           pusher.cleared(start, it->second.position);
}

std::vector<ObjectiveAction> SlidePusher::actions(const btk::runtime::State& state) const {
    if (weight.has_value()) {
        return roll_weight(state, weight->first, pusher.axis, "roll weight into pusher", true);
    }
    const auto mat = material();
    if ((mat.has_value() && state.ball != *mat) || btk::core::v_dist(state.at, approach()) > 18.0) {
        return {};
    }
    const auto [ex, ez] = pusher_on_axis(start, pusher.axis, 1.5, 0.5);
    std::vector<double> backs{run_back};
    if (run_back > 10.5) backs.push_back(9.5);
    else if (run_back > 8.5) backs.push_back(8.0);
    std::vector<ObjectiveAction> out;
    for (double b : backs) {
        const auto [sx, sz] = pusher_on_axis(start, pusher.axis, -b, 0.5);
        out.push_back(ObjectiveAction{
            "slide pusher",
            {
                "steer 420 0 " + fmt_9f(sx) + "," + fmt_9f(sz) + ";" +
                    fmt_9f(ex) + "," + fmt_9f(ez) + ",,push:175",
            },
        });
    }
    return out;
}

// ---------------------------------------------------------------------------
// ReachFloor
// ---------------------------------------------------------------------------

bool ReachFloor::reached(const btk::runtime::State& state) const {
    if ((material_kind.has_value() && state.ball != *material_kind) ||
        btk::core::v_dist(state.at, {approach_pt.x, approach_pt.y + kBallUp, approach_pt.z}) >= radius) {
        return false;
    }
    return !run_up || state.speed() < 0.16;
}

std::vector<ObjectiveAction> ReachFloor::actions(const btk::runtime::State& state) const {
    if (!run_up || (material_kind.has_value() && state.ball != *material_kind)) return {};
    if (btk::core::v_dist(state.at, {approach_pt.x, approach_pt.y + kBallUp, approach_pt.z}) > 12.0) {
        return {};
    }
    return {ObjectiveAction{
        "stage for run-up",
        {"steer 180 0 " + fmt_g(approach_pt.x) + "," + fmt_g(approach_pt.z)},
    }};
}

// ---------------------------------------------------------------------------
// LowerStack
// ---------------------------------------------------------------------------

btk::core::Vec3d LowerStack::approach() const noexcept {
    const double stage = back.value_or(7.0);
    return {
        crate.x - stage * axis.first,
        crate.y - 2.5,
        crate.z - stage * axis.second,
    };
}

btk::core::Vec3d LowerStack::far_floor() const noexcept {
    const auto app = approach();
    return {crate.x + 7.0 * axis.first, app.y, crate.z + 7.0 * axis.second};
}

bool LowerStack::deployed(const btk::runtime::State& state) const {
    const auto& bodies = state.bodies();
    if (!bodies.has_value()) return false;
    auto it = bodies->find(stone);
    if (it == bodies->end()) return false;
    const auto& p = it->second.position;
    const double drop = start.y - p.y;
    return drop >= 3.7 && drop <= 6.0 && std::hypot(p.x - start.x, p.z - start.z) < 2.0;
}

bool LowerStack::reached(const btk::runtime::State& state) const {
    const double dx = axis.first;
    const double dz = axis.second;
    const double behind = (crate.x - state.at.x) * dx + (crate.z - state.at.z) * dz;
    const bool back_ok = (behind >= 8.0) || (
        retreats.has_value() && behind >= 4.8 &&
        std::hypot(state.at.x - crate.x, state.at.z - crate.z) >= 7.0);
    const bool exited_through = (behind <= -4.5);
    const bool exited = both ? (exited_through || back_ok) : (through ? exited_through : back_ok);
    const double dy_ball = state.at.y - approach().y - kBallUp;
    const bool height_ok = std::abs(dy_ball) < kBallUp || (
        exited_through && both && dy_ball > -12.0 && dy_ball < kBallUp &&
        std::abs(state.velocity.y) <= 0.15);
    return deployed(state) && exited && height_ok;
}

std::vector<ObjectiveAction> LowerStack::actions(const btk::runtime::State& state) const {
    if (state.ball != "Stone" || btk::core::v_dist(state.at, approach()) > 12.0) return {};
    const double dx = axis.first;
    const double dz = axis.second;

    auto target = [&](double along, double across = 0.0) {
        return fmt_3f(crate.x + along * dx - across * dz) + "," +
               fmt_3f(crate.z + along * dz + across * dx);
    };

    std::vector<ObjectiveAction> through_actions;
    for (int frames : {120, 170, 225}) {
        for (double side : {0.0, 1.25, -1.25}) {
            through_actions.push_back(ObjectiveAction{
                "dislodge crate and roll through",
                {
                    "steer " + std::to_string(frames) + " 0 " + target(8.0, side) + ",,rush",
                    "steer 140 0 " + target(7.0),
                    "step 90 0",
                },
            });
        }
    }
    bool allow_deep_runup = !retreats.has_value();
    if (retreats.has_value()) {
        for (const auto& r : *retreats) {
            if (r[0] <= -10.5) { allow_deep_runup = true; break; }
        }
    }
    if (allow_deep_runup) {
        std::vector<ObjectiveAction> extra;
        for (double side : {0.0, 1.0, -1.0}) {
            extra.push_back(ObjectiveAction{
                "dislodge crate and roll through",
                {
                    "steer 150 0 " + target(-11.0, side) + ",,precision",
                    "steer 185 0 " + target(8.0, side) + ",,rush",
                    "step 120 0",
                },
            });
        }
        through_actions.insert(through_actions.begin() + 1, extra.begin(), extra.end());
    }

    std::vector<ObjectiveAction> back_actions;
    if (!retreats.has_value()) {
        for (int frames : {190, 165, 215}) {
            for (double side : {3.4, -3.4, 0.0}) {
                back_actions.push_back(ObjectiveAction{
                    "dislodge crate and back away",
                    {
                        "steer 150 0 " + target(-11.35, side),
                        "steer " + std::to_string(frames) + " 0 " + target(7.0) + ",,push:390",
                        "steer 270 0 " + target(-14.85, side),
                        "step 120 0",
                    },
                });
            }
        }
    } else if (!retreats->empty()) {
        const std::vector<int> frame_set = (retreats->size() <= 3)
            ? std::vector<int>{175, 130, 235}
            : std::vector<int>{140, 205};
        for (int frames : frame_set) {
            for (const auto& r : *retreats) {
                const double sa = r[0], sx = r[1], ea = r[2], ex = r[3];
                if (std::abs(ex - sx) > 2.5) {
                    back_actions.push_back(ObjectiveAction{
                        "dislodge crate and back away",
                        {
                            "steer 150 0 " + target(sa, sx),
                            "steer " + std::to_string(frames) + " 0 " + target(7.0) + ",,push:390",
                            "steer 160 0 " + target(sa, sx),
                            "steer 220 0 " + target(ea, ex),
                            "step 120 0",
                        },
                    });
                } else {
                    back_actions.push_back(ObjectiveAction{
                        "dislodge crate and back away",
                        {
                            "steer 150 0 " + target(sa, sx),
                            "steer " + std::to_string(frames) + " 0 " + target(7.0) + ",,push:390",
                            "steer 270 0 " + target(ea, ex),
                            "step 120 0",
                        },
                    });
                }
            }
        }
        bool has_far_blocker = false;
        if (const auto& bodies = state.bodies(); bodies.has_value()) {
            for (const auto& [_, bs] : *bodies) {
                if (!bs.name.starts_with("P_Ball_") && !bs.name.starts_with("P_Box_")) continue;
                const double along = (bs.position.x - crate.x) * dx + (bs.position.z - crate.z) * dz;
                const double across = -(bs.position.x - crate.x) * dz + (bs.position.z - crate.z) * dx;
                if (along >= 1.5 && along <= 9.0 && std::abs(across) <= 3.5 &&
                    std::abs(bs.position.y - crate.y) <= 4.0) {
                    has_far_blocker = true;
                    break;
                }
            }
        }
        const auto& r0 = (*retreats)[0];
        if (std::abs(r0[3] - r0[1]) > 2.5) {
            for (const auto& [pf, tx] : std::vector<std::pair<int, double>>{{160, 4.0}, {135, 5.5}, {185, 5.5}}) {
                back_actions.push_back(ObjectiveAction{
                    "dislodge crate (double push)",
                    {
                        "steer 150 0 " + target(r0[0], r0[1]),
                        "steer " + std::to_string(pf) + " 0 " + target(tx) + ",,rush",
                        "steer 150 0 " + target(r0[0], r0[1]),
                        "steer " + std::to_string(pf) + " 0 " + target(tx) + ",,rush",
                        "steer 160 0 " + target(r0[0], r0[1]),
                        "steer 220 0 " + target(r0[2], r0[3]),
                        "step 120 0",
                    },
                });
            }
        } else if (has_far_blocker) {
            std::array<double, 4> center = r0;
            for (const auto& r : *retreats) {
                if (std::abs(r[1]) < 0.5) { center = r; break; }
            }
            const double csa = center[0], csx = center[1], cea = center[2], cex = center[3];
            const double run_a = std::min(csa, std::max(cea, -14.0));
            const double short_a = std::max(run_a, -9.5);
            struct DpSpec { double ra; int f1; double tx1; int f2; double tx2; int settle; };
            const std::array<DpSpec, 6> specs{{
                {short_a, 120, 1.0, 120, 2.0, 180},
                {short_a, 135, 0.5, 135, 2.0, 180},
                {run_a, 120, 1.0, 120, 2.0, 180},
                {run_a, 155, 8.5, 105, 4.5, 120},
                {run_a, 155, 8.5, 145, 6.0, 120},
                {run_a, 155, 8.5, 185, 8.5, 120},
            }};
            for (const auto& sp : specs) {
                back_actions.push_back(ObjectiveAction{
                    "dislodge crate (double push)",
                    {
                        "steer 150 0 " + target(sp.ra, csx),
                        "steer " + std::to_string(sp.f1) + " 0 " + target(sp.tx1) + ",,rush",
                        "steer 160 0 " + target(sp.ra, csx),
                        "steer " + std::to_string(sp.f2) + " 0 " + target(sp.tx2) + ",,rush",
                        "steer 240 0 " + target(sp.ra > cea ? sp.ra : cea, cex),
                        "step " + std::to_string(sp.settle) + " 0",
                    },
                });
            }
            if (both) {
                back_actions.push_back(ObjectiveAction{
                    "dislodge crate (double push through)",
                    {
                        "steer 150 0 " + target(run_a, csx),
                        "steer 155 0 " + target(8.5) + ",,rush",
                        "steer 160 0 " + target(run_a, csx),
                        "steer 185 0 " + target(9.0) + ",,rush",
                        "step 120 0",
                    },
                });
            }
        }
    }

    if (both) {
        through_actions.insert(through_actions.end(), back_actions.begin(), back_actions.end());
        return through_actions;
    }
    return through ? through_actions : back_actions;
}

// ---------------------------------------------------------------------------
// DropBridge
// ---------------------------------------------------------------------------

btk::core::Vec3d DropBridge::approach() const noexcept {
    const double dx = towards.first;
    const double dz = towards.second;
    if (paddle.has_value()) {
        return {paddle->x + kArmRunUp * dx, paddle->y, paddle->z + kArmRunUp * dz};
    }
    const double stage = back.value_or(5.5);
    return {hinge.x - stage * dx, hinge.y, hinge.z - stage * dz};
}

bool DropBridge::opened(const btk::runtime::BodyAxes& axes) const noexcept {
    const double dx = towards.first;
    const double dz = towards.second;
    return std::abs(axes[1]) < 0.25 && std::abs(axes[0] * dx + axes[2] * dz) >= 0.9;
}

bool DropBridge::reached(const btk::runtime::State& state) const {
    const auto& turns = state.turns();
    if (!turns.has_value()) return false;
    auto it = turns->find(body);
    if (it == turns->end() || !opened(it->second)) return false;
    return state.at.y >= hinge.y - 1.5;
}

std::vector<ObjectiveAction> DropBridge::actions(const btk::runtime::State& state) const {
    if (state.ball != "Stone" && state.ball != "Wood") return {};
    const double dx = towards.first;
    const double dz = towards.second;
    std::vector<ObjectiveAction> out;
    if (paddle.has_value()) {
        const auto app = approach();
        if (btk::core::v_dist(state.at, {app.x, app.y + kBallUp, app.z}) > 14.0) return {};
        const double ex = paddle->x - 4.0 * dx;
        const double ez = paddle->z - 4.0 * dz;
        for (double across : {0.0, -1.2, 1.2}) {
            out.push_back(ObjectiveAction{
                "turn arm",
                {
                    "steer 160 0 " + fmt_g(app.x - across * dz) + "," + fmt_g(app.z + across * dx),
                    "steer 120 0 " + fmt_g(ex - across * dz) + "," + fmt_g(ez + across * dx) + ",,rush",
                    "step 40 0",
                },
            });
        }
        return out;
    }
    if (btk::core::v_dist(state.at, {hinge.x, hinge.y + kBallUp, hinge.z}) > 14.0) return {};
    const double stage = back.value_or(5.5);
    const double sx = hinge.x - stage * dx, sz = hinge.z - stage * dz;
    const double ex = hinge.x + 1.2 * dx, ez = hinge.z + 1.2 * dz;
    const double bx = hinge.x - std::min(4.5, stage) * dx, bz = hinge.z - std::min(4.5, stage) * dz;
    if (retreat.has_value()) {
        for (double across : {0.0, -1.2, 1.2}) {
            out.push_back(ObjectiveAction{
                "drop bridge",
                {
                    "steer 160 0 " + fmt_g(sx - across * dz) + "," + fmt_g(sz + across * dx),
                    "steer 80 0 " + fmt_g(ex - across * dz) + "," + fmt_g(ez + across * dx) + ",,rush",
                    "steer 120 0 " + fmt_g(bx) + "," + fmt_g(bz),
                    "steer 160 0 " + fmt_g(retreat->first) + "," + fmt_g(retreat->second),
                    "step 55 0",
                },
            });
        }
        return out;
    }
    for (double across : {0.0, -1.2, 1.2}) {
        out.push_back(ObjectiveAction{
            "drop bridge",
            {
                "steer 160 0 " + fmt_g(sx - across * dz) + "," + fmt_g(sz + across * dx),
                "steer 90 0 " + fmt_g(ex - across * dz) + "," + fmt_g(ez + across * dx) + ",,rush",
                "steer 100 0 " + fmt_g(bx - across * dz) + "," + fmt_g(bz + across * dx),
                "step 55 0",
            },
        });
    }
    return out;
}

// ---------------------------------------------------------------------------
// RaiseLift
// ---------------------------------------------------------------------------

bool RaiseLift::reached(const btk::runtime::State& state) const {
    const auto& bodies = state.bodies();
    if (!bodies.has_value()) return false;
    auto it = bodies->find(floor_body);
    if (it == bodies->end() || it->second.position.y <= centre.y + kLiftRisen) return false;
    if (material_kind == "Stone" && exit_to.has_value()) {
        return state.at.y > centre.y + 3.0;
    }
    return state.at.y > centre.y + kLiftRisen - 1.0;
}

std::vector<ObjectiveAction> RaiseLift::actions(const btk::runtime::State& state) const {
    if (state.ball != material_kind ||
        btk::core::v_dist(state.at, {gate.x, gate.y + kBallUp, gate.z}) > 10.0) {
        return {};
    }
    const std::string into = "steer 120 0 " + fmt_g(centre.x) + "," + fmt_g(centre.z);
    auto seq = [&](std::optional<double> radius, int frames, bool push, const std::string& finish) {
        std::vector<std::string> cmds;
        cmds.push_back(into);
        for (const auto& [wx, wz] : walls) {
            double tx = wx, tz = wz;
            if (radius.has_value()) {
                const double dx = wx - centre.x, dz = wz - centre.z;
                const double len = std::hypot(dx, dz);
                const double inv = (len > 0.0) ? (*radius / len) : 0.0;
                tx = centre.x + dx * inv;
                tz = centre.z + dz * inv;
            }
            std::string cmd = "steer " + std::to_string(frames) + " 0 " + fmt_g(tx) + "," + fmt_g(tz);
            if (push) cmd += ",,push:" + std::to_string(frames);
            cmds.push_back(std::move(cmd));
            cmds.push_back(into);
        }
        cmds.push_back(finish);
        return cmds;
    };

    std::vector<ObjectiveAction> out;
    if (material_kind == "Stone") {
        const double radius = wall_radius.value_or(7.4);
        if (exit_to.has_value()) {
            out.push_back(ObjectiveAction{
                "raise lift",
                seq(radius, push_frames, false,
                    "steer 500 0 " + fmt_g(exit_to->first) + "," + fmt_g(exit_to->second) + ",,push:500"),
            });
        }
        out.push_back(ObjectiveAction{"raise lift", seq(radius, push_frames, false, "step 300 0")});
        return out;
    }
    if (!wall_radius.has_value()) {
        out.push_back(ObjectiveAction{"raise lift", seq(std::nullopt, push_frames, false, "step 300 0")});
        return out;
    }
    out.push_back(ObjectiveAction{"raise lift", seq(*wall_radius, push_frames, false, "step 300 0")});
    out.push_back(ObjectiveAction{"raise lift", seq(std::nullopt, 50, true, "step 300 0")});
    out.push_back(ObjectiveAction{"raise lift", seq(std::nullopt, 90, false, "step 300 0")});
    return out;
}

// ---------------------------------------------------------------------------
// ClearFan
// ---------------------------------------------------------------------------

bool ClearFan::reached(const btk::runtime::State& state) const {
    const auto& bodies = state.bodies();
    if (!bodies.has_value()) return true;
    auto it = bodies->find(body);
    if (it == bodies->end()) return true;
    const auto& p = it->second.position;
    return std::hypot(p.x - fan_at.x, p.z - fan_at.z) >= 4.2 || p.y < fan_at.y - 2.5;
}

std::vector<ObjectiveAction> ClearFan::actions(const btk::runtime::State& state) const {
    if (state.ball != "Stone" && state.ball != "Wood") return {};
    if (btk::core::v_dist(state.at, {fan_at.x, fan_at.y + kBallUp, fan_at.z}) > 16.0) return {};
    const double dx = towards.first, dz = towards.second;
    const double ex = fan_at.x + 4.5 * dx, ez = fan_at.z + 4.5 * dz;
    std::vector<ObjectiveAction> out;
    for (double across : {0.0, -1.2, 1.2}) {
        out.push_back(ObjectiveAction{
            "clear fan blocker",
            {
                "steer 160 0 " + fmt_g(approach_pt.x - across * dz) + "," + fmt_g(approach_pt.z + across * dx),
                "steer 120 0 " + fmt_g(ex - across * dz) + "," + fmt_g(ez + across * dx) + ",,rush",
                "steer 120 0 " + fmt_g(approach_pt.x) + "," + fmt_g(approach_pt.z),
                "step 45 0",
            },
        });
    }
    return out;
}

// ---------------------------------------------------------------------------
// FlipFlaps
// ---------------------------------------------------------------------------

btk::core::Vec3d FlipFlaps::approach() const noexcept {
    return {flap_at.x - 7.5 * towards.first, flap_at.y, flap_at.z - 7.5 * towards.second};
}

bool FlipFlaps::reached(const btk::runtime::State& state) const {
    const auto& turns = state.turns();
    if (!turns.has_value()) return false;
    auto it = turns->find(body);
    if (it == turns->end()) return false;
    double trace = 0.0;
    for (int i = 0; i < 9; ++i) trace += it->second[i] * initial_axes[i];
    if (trace > 2.0) return false;
    if (through) {
        const double dx = towards.first, dz = towards.second;
        const double rx = state.at.x - flap_at.x, rz = state.at.z - flap_at.z;
        const double along = rx * dx + rz * dz;
        const double across = -rx * dz + rz * dx;
        return along >= 5.5 && std::abs(across) <= 3.5 &&
               std::abs(state.at.y - (flap_at.y + kBallUp)) < 3.5;
    }
    return true;
}

std::vector<ObjectiveAction> FlipFlaps::actions(const btk::runtime::State& state) const {
    if (state.ball != "Stone" && state.ball != "Wood") return {};
    if (btk::core::v_dist(state.at, {flap_at.x, flap_at.y + kBallUp, flap_at.z}) > 16.0) return {};
    const double dx = towards.first, dz = towards.second;
    const double sx = flap_at.x - 7.5 * dx, sz = flap_at.z - 7.5 * dz;
    const double ex = flap_at.x + 8.5 * dx, ez = flap_at.z + 8.5 * dz;
    const double bx = flap_at.x - 5.5 * dx, bz = flap_at.z - 5.5 * dz;
    std::vector<ObjectiveAction> out;
    for (double across : {0.0, -1.2, 1.2}) {
        const double ox = -across * dz, oz = across * dx;
        out.push_back(ObjectiveAction{
            "flip flaps through",
            {
                "steer 160 0 " + fmt_g(sx + ox) + "," + fmt_g(sz + oz),
                "steer 140 0 " + fmt_g(ex + ox) + "," + fmt_g(ez + oz) + ",,rush",
                "steer 100 0 " + fmt_g(ex + ox) + "," + fmt_g(ez + oz),
                "step 20 0",
            },
        });
        if (!through) {
            out.push_back(ObjectiveAction{
                "flip flaps back",
                {
                    "steer 160 0 " + fmt_g(sx + ox) + "," + fmt_g(sz + oz),
                    "steer 110 0 " + fmt_g(flap_at.x + 2.5 * dx + ox) + "," + fmt_g(flap_at.z + 2.5 * dz + oz) + ",,rush",
                    "steer 120 0 " + fmt_g(bx + ox) + "," + fmt_g(bz + oz),
                    "step 40 0",
                },
            });
        }
    }
    return out;
}

// ---------------------------------------------------------------------------
// TipSeesaw
// ---------------------------------------------------------------------------

btk::core::Vec3d TipSeesaw::approach() const noexcept {
    return {low_at.x - 3.5 * towards.first, low_at.y, low_at.z - 3.5 * towards.second};
}

bool TipSeesaw::reached(const btk::runtime::State& state) const {
    const auto& turns = state.turns();
    if (!turns.has_value()) return false;
    auto it = turns->find(body);
    if (it == turns->end()) return false;
    const auto& cur = it->second;
    if (local_axis.x * cur[1] + local_axis.y * cur[4] + local_axis.z * cur[7] > -0.10) {
        return false;
    }
    if (through) {
        const double past = (state.at.x - high_at.x) * towards.first +
                            (state.at.z - high_at.z) * towards.second;
        return past >= 0.0;
    }
    return true;
}

std::vector<ObjectiveAction> TipSeesaw::actions(const btk::runtime::State& state) const {
    if (state.ball != "Wood" && state.ball != "Stone") return {};
    if (btk::core::v_dist(state.at, {low_at.x, low_at.y + kBallUp, low_at.z}) > 16.0) return {};
    const double dx = towards.first, dz = towards.second;
    const double sx = low_at.x - 3.0 * dx, sz = low_at.z - 3.0 * dz;
    const double tx = high_at.x - 1.5 * dx, tz = high_at.z - 1.5 * dz;
    const double ex = high_at.x + 4.5 * dx, ez = high_at.z + 4.5 * dz;
    const double bx = low_at.x - 4.0 * dx, bz = low_at.z - 4.0 * dz;
    std::vector<ObjectiveAction> out;
    for (double across : {0.0, -1.5, 1.5}) {
        const double ox = -across * dz, oz = across * dx;
        out.push_back(ObjectiveAction{
            "tip seesaw through",
            {
                "steer 150 0 " + fmt_g(sx + ox) + "," + fmt_g(sz + oz),
                "steer 160 0 " + fmt_g(tx + ox) + "," + fmt_g(tz + oz),
                "step 45 0",
                "steer 140 0 " + fmt_g(ex + ox) + "," + fmt_g(ez + oz),
                "step 45 0",
            },
        });
        if (!through) {
            out.push_back(ObjectiveAction{
                "tip seesaw back",
                {
                    "steer 150 0 " + fmt_g(sx + ox) + "," + fmt_g(sz + oz),
                    "steer 160 0 " + fmt_g(tx + ox) + "," + fmt_g(tz + oz),
                    "step 45 0",
                    "steer 150 0 " + fmt_g(bx + ox) + "," + fmt_g(bz + oz),
                    "step 45 0",
                },
            });
        }
    }
    return out;
}

// ---------------------------------------------------------------------------
// SurfBall / ClimbHelix / RideRaft / EscortChute / EscortConvoy
// ---------------------------------------------------------------------------

bool SurfBall::reached(const btk::runtime::State& state) const {
    if (state.ball != material_kind) return false;
    const double along = (state.at.x - pb_start.x) * axis.first + (state.at.z - pb_start.z) * axis.second;
    return along >= drop_s + 6.0 && state.at.y >= land_at.y - 1.5;
}

bool ClimbHelix::reached(const btk::runtime::State& state) const {
    if (state.finished) return true;
    if (exit_path.empty()) return false;
    const auto [gx, gz] = exit_path.back();
    return state.at.y >= exit_y - 4.0 && state.at.y <= exit_y + 18.0 &&
           std::hypot(state.at.x - center.first, state.at.z - center.second) >= radius + 8.0 &&
           std::hypot(state.at.x - gx, state.at.z - gz) <= 32.0;
}

bool RideRaft::reached(const btk::runtime::State& state) const {
    const double dx = axis.first, dz = axis.second;
    const double px = -dz, pz = dx;
    const double along = (state.at.x - dock_at.x) * dx + (state.at.z - dock_at.z) * dz;
    const double across = std::abs((state.at.x - dock_at.x) * px + (state.at.z - dock_at.z) * pz);
    return along >= -8.0 && across <= 4.0 && state.at.y >= dock_at.y - 3.5;
}

bool EscortChute::reached(const btk::runtime::State& state) const {
    if (state.finished) return true;
    return state.ball == "Paper" &&
           std::hypot(state.at.x - exit_at.x, state.at.z - exit_at.z) <= 18.0 &&
           state.at.y >= exit_at.y - 8.0;
}

bool EscortConvoy::reached(const btk::runtime::State& state) const {
    if (state.finished) return true;
    return state.ball == "Paper" &&
           std::hypot(state.at.x - exit_at.x, state.at.z - exit_at.z) <= 18.0 &&
           state.at.y >= exit_at.y - 8.0;
}

// ---------------------------------------------------------------------------
// Variant dispatch
// ---------------------------------------------------------------------------

btk::core::Vec3d objective_approach(const Objective& obj) noexcept {
    return std::visit([](const auto& o) { return o.approach(); }, obj);
}

std::optional<std::string> objective_material(const Objective& obj) {
    return std::visit([](const auto& o) { return o.material(); }, obj);
}

bool objective_reached(const Objective& obj, const btk::runtime::State& state) {
    return std::visit([&](const auto& o) { return o.reached(state); }, obj);
}

std::vector<ObjectiveAction> objective_actions(const Objective& obj, const btk::runtime::State& state) {
    return std::visit([&](const auto& o) { return o.actions(state); }, obj);
}

std::string objective_part(const Objective& obj) {
    return std::visit([](const auto& o) -> std::string {
        using T = std::decay_t<decltype(o)>;
        if constexpr (std::is_same_v<T, PressSwitch>) return o.sw.part;
        else if constexpr (std::is_same_v<T, SlidePusher>) return o.pusher.part;
        else return o.part;
    }, obj);
}

} // namespace btk::autoplay
