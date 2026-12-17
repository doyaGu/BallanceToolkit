#pragma once

#include "btk/autoplay/guide.hpp"
#include "btk/autoplay/modules.hpp"
#include "btk/core/types.hpp"
#include "btk/runtime/control.hpp"

#include <array>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

namespace btk::autoplay {

inline constexpr double kArmRunUp = 8.0;
inline constexpr double kLiftRisen = 8.0;

struct ObjectiveAction {
    std::string label;
    std::vector<std::string> commands;
};

struct PressSwitch {
    BridgeSwitch sw;
    int body = 0;
    std::optional<std::pair<int, btk::core::Vec3d>> weight;
    std::string ball = "Stone";
    std::optional<std::string> weight_ball;
    double push_past = 0.0;
    double run_back = 8.0;

    btk::core::Vec3d approach() const noexcept;
    std::optional<std::string> material() const;
    bool reached(const btk::runtime::State& state) const;
    std::vector<ObjectiveAction> actions(const btk::runtime::State& state) const;
};

struct SlidePusher {
    Pusher pusher;
    int body = 0;
    btk::core::Vec3d start{};
    std::optional<std::pair<int, btk::core::Vec3d>> weight;
    double run_back = 14.0;
    std::optional<std::string> ball = std::string("Stone");

    btk::core::Vec3d approach() const noexcept;
    std::optional<std::string> material() const;
    bool reached(const btk::runtime::State& state) const;
    std::vector<ObjectiveAction> actions(const btk::runtime::State& state) const;
};

struct ReachFloor {
    std::string part;
    btk::core::Vec3d approach_pt{};
    std::optional<std::string> material_kind;
    std::optional<std::string> avoid;
    bool run_up = false;
    double radius = 3.5;

    btk::core::Vec3d approach() const noexcept { return approach_pt; }
    std::optional<std::string> material() const { return material_kind; }
    bool reached(const btk::runtime::State& state) const;
    std::vector<ObjectiveAction> actions(const btk::runtime::State& state) const;
};

struct LowerStack {
    std::string part;
    btk::core::Vec3d crate{};
    int stone = 0;
    btk::core::Vec3d start{};
    std::pair<double, double> axis{0.0, 0.0};
    bool through = false;
    bool both = false;
    std::optional<std::vector<std::array<double, 4>>> retreats;
    std::optional<double> back;

    btk::core::Vec3d approach() const noexcept;
    std::optional<std::string> material() const { return std::string("Stone"); }
    btk::core::Vec3d far_floor() const noexcept;
    bool deployed(const btk::runtime::State& state) const;
    bool reached(const btk::runtime::State& state) const;
    std::vector<ObjectiveAction> actions(const btk::runtime::State& state) const;
};

struct DropBridge {
    std::string part;
    int body = 0;
    btk::core::Vec3d hinge{};
    std::pair<double, double> towards{0.0, 0.0};
    std::string material_kind = "Stone";
    std::optional<btk::core::Vec3d> paddle;
    std::optional<double> back;
    std::optional<std::pair<double, double>> retreat;

    btk::core::Vec3d approach() const noexcept;
    std::optional<std::string> material() const { return material_kind; }
    bool opened(const btk::runtime::BodyAxes& axes) const noexcept;
    bool reached(const btk::runtime::State& state) const;
    std::vector<ObjectiveAction> actions(const btk::runtime::State& state) const;
};

struct RaiseLift {
    std::string part;
    int floor_body = 0;
    btk::core::Vec3d centre{};
    std::vector<std::pair<double, double>> walls;
    btk::core::Vec3d gate{};
    std::string material_kind = "Wood";
    std::optional<double> wall_radius;
    int push_frames = 90;
    std::optional<std::pair<double, double>> exit_to;

    btk::core::Vec3d approach() const noexcept { return gate; }
    std::optional<std::string> material() const { return material_kind; }
    bool reached(const btk::runtime::State& state) const;
    std::vector<ObjectiveAction> actions(const btk::runtime::State& state) const;
};

struct ClearFan {
    std::string part;
    int body = 0;
    btk::core::Vec3d fan_at{};
    btk::core::Vec3d approach_pt{};
    std::pair<double, double> towards{0.0, 0.0};
    std::string material_kind = "Wood";

    btk::core::Vec3d approach() const noexcept { return approach_pt; }
    std::optional<std::string> material() const { return material_kind; }
    bool reached(const btk::runtime::State& state) const;
    std::vector<ObjectiveAction> actions(const btk::runtime::State& state) const;
};

struct FlipFlaps {
    std::string part;
    int body = 0;
    btk::core::Vec3d flap_at{};
    std::pair<double, double> towards{0.0, 0.0};
    btk::runtime::BodyAxes initial_axes{};
    std::string material_kind = "Stone";
    bool through = false;

    btk::core::Vec3d approach() const noexcept;
    std::optional<std::string> material() const { return material_kind; }
    bool reached(const btk::runtime::State& state) const;
    std::vector<ObjectiveAction> actions(const btk::runtime::State& state) const;
};

struct TipSeesaw {
    std::string part;
    int body = 0;
    btk::core::Vec3d low_at{};
    btk::core::Vec3d high_at{};
    std::pair<double, double> towards{0.0, 0.0};
    btk::core::Vec3d local_axis{};
    std::string material_kind = "Wood";
    bool through = false;

    btk::core::Vec3d approach() const noexcept;
    std::optional<std::string> material() const { return material_kind; }
    bool reached(const btk::runtime::State& state) const;
    std::vector<ObjectiveAction> actions(const btk::runtime::State& state) const;
};

struct SurfBall {
    std::string part;
    int body = 0;
    btk::core::Vec3d fan_at{};
    btk::core::Vec3d pb_start{};
    std::pair<double, double> axis{0.0, 0.0};
    double drop_s = 0.0;
    btk::core::Vec3d land_at{};
    std::string material_kind = "Paper";

    btk::core::Vec3d approach() const noexcept { return fan_at; }
    std::optional<std::string> material() const { return material_kind; }
    bool reached(const btk::runtime::State& state) const;
    std::vector<ObjectiveAction> actions(const btk::runtime::State&) const { return {}; }
};

struct ClimbHelix {
    std::string part;
    std::pair<double, double> center{0.0, 0.0};
    double radius = 0.0;
    double pitch = 0.0;
    double winding = 1.0;
    btk::core::Vec3d entry_at{};
    std::pair<double, double> ring_at{0.0, 0.0};
    double exit_y = 0.0;
    std::vector<std::pair<double, double>> exit_path;
    std::string material_kind = "Wood";

    btk::core::Vec3d approach() const noexcept { return entry_at; }
    std::optional<std::string> material() const { return material_kind; }
    bool reached(const btk::runtime::State& state) const;
    std::vector<ObjectiveAction> actions(const btk::runtime::State&) const { return {}; }
};

struct RideRaft {
    std::string part;
    std::pair<double, double> axis{0.0, 0.0};
    btk::core::Vec3d entry_at{};
    std::vector<std::array<int, 4>> rafts;
    double exit_lon = 0.0;
    btk::core::Vec3d dock_at{};
    std::vector<std::pair<btk::core::Vec3d, double>> hurdle_fans;
    std::optional<std::string> material_kind;

    btk::core::Vec3d approach() const noexcept { return entry_at; }
    std::optional<std::string> material() const { return material_kind; }
    bool reached(const btk::runtime::State& state) const;
    std::vector<ObjectiveAction> actions(const btk::runtime::State&) const { return {}; }
};

struct EscortChuteRelay {
    btk::core::Vec3d cradle_fan{};
    int relay_body = 0;
    btk::core::Vec3d corner_fan{};
    std::pair<double, double> relay_axis{0.0, 0.0};
    btk::core::Vec3d relay_chute{};
    std::optional<btk::core::Vec3d> exit_fan;
};

struct EscortChute {
    std::string part;
    btk::core::Vec3d entry_at{};
    int piston = 0;
    std::pair<double, double> axis{0.0, 0.0};
    btk::core::Vec3d trafo_at{};
    std::vector<btk::core::Vec3d> chutes;
    std::vector<std::tuple<double, double, int>> cutouts;
    std::optional<EscortChuteRelay> relay;
    btk::core::Vec3d exit_at{};
    std::optional<std::string> material_kind = std::string("Stone");

    btk::core::Vec3d approach() const noexcept { return entry_at; }
    std::optional<std::string> material() const { return material_kind; }
    bool reached(const btk::runtime::State& state) const;
    std::vector<ObjectiveAction> actions(const btk::runtime::State&) const { return {}; }
};

struct ConvoyStackBay {
    btk::core::Vec3d stone_trafo{};
    btk::core::Vec3d paper_trafo{};
    btk::core::Vec3d return_fan{};
    double outer_lat = 0.0;
    double beam_y = 0.0;
    std::vector<std::tuple<double, int, int>> stacks; // (kiste_lon, kiste_id, stone_id)
};

struct ConvoySackBay {
    btk::core::Vec3d stone_trafo{};
    btk::core::Vec3d paper_trafo{};
    int deck_sgn = 1;
    double deck_lane = 0.0;
    std::vector<std::pair<double, int>> sacks; // (sack_lon, sack_id)
};

struct EscortConvoy {
    std::string part;
    btk::core::Vec3d entry_at{};
    std::pair<double, double> axis{0.0, 0.0};
    double track_lat = 0.0;
    std::vector<int> stones;
    std::optional<ConvoyStackBay> stack_bay;
    std::optional<ConvoySackBay> sack_bay;
    btk::core::Vec3d term_stone{};
    btk::core::Vec3d term_paper{};
    int rail_sgn = 1;
    double defl_lon = 0.0;
    btk::core::Vec3d exit_fan{};
    btk::core::Vec3d exit_at{};
    std::optional<std::string> material_kind = std::string("Paper");

    btk::core::Vec3d approach() const noexcept { return entry_at; }
    std::optional<std::string> material() const { return material_kind; }
    bool reached(const btk::runtime::State& state) const;
    std::vector<ObjectiveAction> actions(const btk::runtime::State&) const { return {}; }
};

using Objective = std::variant<
    PressSwitch,
    SlidePusher,
    DropBridge,
    FlipFlaps,
    TipSeesaw,
    RaiseLift,
    ClearFan,
    SurfBall,
    ClimbHelix,
    RideRaft,
    EscortChute,
    EscortConvoy,
    ReachFloor,
    LowerStack>;

btk::core::Vec3d objective_approach(const Objective& obj) noexcept;
std::optional<std::string> objective_material(const Objective& obj);
bool objective_reached(const Objective& obj, const btk::runtime::State& state);
std::vector<ObjectiveAction> objective_actions(const Objective& obj, const btk::runtime::State& state);
std::string objective_part(const Objective& obj);

} // namespace btk::autoplay
