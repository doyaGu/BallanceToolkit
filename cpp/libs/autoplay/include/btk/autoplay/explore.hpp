#pragma once

#include "btk/autoplay/runner.hpp"
#include "btk/autoplay/search.hpp"
#include "btk/autoplay/steer.hpp"
#include "btk/autoplay/terrain.hpp"
#include "btk/core/flat_map.hpp"
#include "btk/core/types.hpp"

#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace btk::autoplay {

inline constexpr int kExploreReach = 12;
inline constexpr int kExploreFallReach = 22;
inline constexpr double kExploreFalling = 3.0;
inline constexpr double kExploreRise = 7.0;
inline constexpr double kExploreDrop = 24.0;
inline constexpr std::size_t kExploreSmall = 2;
inline constexpr int kExploreRunUp = 7;
inline constexpr double kExploreSpawnLift = 3.6;
inline constexpr double kExploreArrive = 2.5;
inline constexpr double kExploreHeightLo = 0.5;
inline constexpr double kExploreHeightHi = 4.5;
inline constexpr double kExploreSwitchCost = 15.0;
inline constexpr double kExploreLinkCost = 10.0;
inline constexpr int kExploreAlternatives = 3;
inline constexpr double kExploreAlternativeApart = 2.5;
inline constexpr int kExploreLiftReach = 14;
inline constexpr double kExploreLiftRiseLo = 3.0;
inline constexpr double kExploreLiftRiseHi = 45.0;
inline constexpr double kExploreFlameUnder = 3.7;
inline constexpr double kExploreTrafoClear = 4.5;

btk::core::Vec3d node_point(Node node, const Terrain& ground);
std::vector<EntityMove> spawn_moves(int sector, btk::core::Vec3d at);

struct Patches {
    btk::core::FlatU64Map<int> of;
    std::vector<std::vector<Node>> members;

    std::optional<int> patch_of(Node n) const noexcept {
        const int* p = of.find(pack_node(n));
        return p ? std::optional<int>(*p) : std::nullopt;
    }
};

Patches compute_patches(const Terrain& ground);

struct ExploreLink {
    Node a{};
    Node b{};
    bool is_static = false;
    std::optional<double> lift;

    std::string key() const;
};

std::vector<ExploreLink> compute_links(
    const Terrain& ground,
    const Patches& parts,
    const std::vector<btk::core::Vec3d>& lifts = {});

struct ExploreTrial {
    bool held = false;
    bool rush = false;
    std::string note;
    double offset = 0.0;
};

std::pair<btk::core::Vec3d, btk::core::Vec3d> link_crossing(
    const ExploreLink& link,
    const Terrain& ground,
    double offset = 0.0);

class Explorer {
public:
    Explorer(
        const Terrain& ground,
        const Patches& parts,
        Runner& runner,
        std::filesystem::path store,
        int workers = 12,
        std::function<void(const std::string&)> log = nullptr);

    const Terrain& ground() const noexcept { return ground_; }
    const Patches& parts() const noexcept { return parts_; }
    const ClearanceMap& clearance() const noexcept { return clear_; }

    void save() const;
    void follow(
        const std::vector<SteerPoint>& points,
        Node end,
        std::string ball,
        std::string start_ball);

    std::optional<ExploreTrial> known(const ExploreLink& link, std::string_view ball, int sector) const;
    Node spawn_for(const ExploreLink& link) const;
    bool try_link(const ExploreLink& link, std::string_view ball, int sector, bool rush, double offset = 0.0);
    ExploreTrial trial(const ExploreLink& link, std::string_view ball, int sector);
    void try_all(const std::vector<std::pair<ExploreLink, std::string>>& wanted, int sector);

private:
    const Terrain& ground_;
    const Patches& parts_;
    Runner& runner_;
    std::filesystem::path store_;
    int workers_ = 12;
    std::function<void(const std::string&)> log_;
    ClearanceMap clear_;
    std::map<std::string, std::map<std::string, ExploreTrial>> trials_;

    std::optional<std::vector<SteerPoint>> lead_;
    std::optional<Node> lead_end_;
    std::string lead_ball_;
    std::string lead_start_;
};

struct ExploreStep {
    std::string kind; // "link" or "trafo"
    Node a{};
    Node b{};
    std::string ball;
    bool rush = false;
    std::optional<ExploreLink> link;
    double offset = 0.0;
};

struct ExploreWay {
    std::vector<ExploreStep> steps;
    double cost = 0.0;
};

std::optional<ExploreWay> find_explore_way(
    Explorer& explorer,
    const std::vector<ExploreLink>& all_links,
    Node start,
    Node goal,
    std::string_view ball,
    const std::map<std::string, Node>& trafos,
    int sector,
    int rounds = 40,
    const std::set<std::pair<std::string, std::string>>& banned = {},
    const std::optional<std::string>& want_ball = std::nullopt);

std::vector<SteerPoint> route_explore_way(
    const Explorer& explorer,
    const ExploreWay& way,
    Node start,
    Node goal,
    const std::map<std::string, Node>& trafos,
    std::string_view ball);

} // namespace btk::autoplay
