#pragma once

#include "btk/core/json_util.hpp"
#include "btk/rooms/primitives.hpp"

#include <array>
#include <filesystem>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <vector>

namespace btk::rooms {

struct TileNode {
    std::string id;
    double cx = 0.0, cy = 0.0, cz = 0.0;
    double size = kRoomTile;
    int deck = 0;
    int sector = 1;
    std::optional<std::string> trafo; // "Wood", "Stone", "Paper"
    std::string top_mat = "Floor_Top_Boderless";
    std::set<std::string> open_sides;
    std::set<std::string> lintel_sides;
    std::set<std::string> stopper_sides;
    bool has_fan_hole = false;
    bool is_chute_pad = false;
    bool can_fall = false;
    std::optional<double> guide_width;
    bool bevel_entrances = false;
    std::optional<std::string> native_pad; // "Floor_Start" or "Floor_Checkpoint"
    std::optional<std::string> checkpoint_dir;
    bool no_walls = false;
    std::string note;
};

struct LinkSpec {
    std::string u;
    std::string v;
    std::string direction; // "+x", "-x", "+z", "-z"
    std::string kind = "open";
    std::optional<std::string> latch_id;
    std::optional<std::string> pit_id;
    int pit_capacity = 2;
    int slab_count = 3;
    std::optional<std::string> blocked_by_box_at;
    std::string switch_side = "right";
    std::optional<std::string> switch_room;
    std::vector<std::string> switch_player_balls{"Wood", "Stone"};
    int sector = 1;
    std::string note;
};

struct ChuteSpec {
    std::string pusher_tile;
    std::string box_tile;
    std::string landing_tile;
    std::string direction;
    std::string kind = "box"; // "box" or "ball"
    int sector = 1;
};

struct FreeBallSpec {
    std::string id;
    std::string kind = "Stone";
    std::string start_room;
};

struct PushRule {
    std::string pusher_room;
    std::string from_room;
    std::string to_room;
    std::vector<std::string> push_balls{"Wood", "Stone"};
    std::optional<std::string> requires_latch;
    std::optional<std::string> requires_pit;
    bool player_follows = true;
    std::vector<std::string> blocked_by;
    std::vector<std::string> clear_rooms{};
};

struct SwitchSpec {
    std::string id;
    std::string latch_id;
    std::string room;
    std::vector<std::string> player_balls{"Wood", "Stone"};
    std::optional<std::string> needs_free_ball_kind;
    std::optional<std::string> free_ball_room;
    std::optional<std::string> requires_latch{}, requires_pit{};
};

struct CheckpointSpec {
    std::string tile_id;
    std::string direction = "+x";
    int sector_before = 1;
    int sector_after = 2;
};

struct BoardSpec {
    std::string name = "RoomLevel";
    std::string start_ball = "Wood";
    std::optional<std::string> start_tile;
    std::string start_dir = "+x";
    std::optional<std::string> goal_tile;
    std::string goal_dir = "+x";

    std::map<std::string, TileNode> tiles;
    std::vector<LinkSpec> links;
    std::vector<ChuteSpec> chutes;
    std::vector<std::string> box_starts;
    std::vector<FreeBallSpec> free_balls;
    std::vector<PushRule> manual_box_pushes;
    std::vector<PushRule> free_ball_pushes;
    std::vector<SwitchSpec> switches;
    std::vector<std::string> extra_points;
    std::vector<std::string> extra_lives;
    std::vector<CheckpointSpec> checkpoints;
    bool waive_checkpoint = false;

    /// Adds a tile to the board.
    TileNode& add_tile(TileNode tile);

    /// Connects `u` -> `v` along `direction` and applies side-effects (`open_sides`, `lintel_sides`,
    /// `has_fan_hole`, `can_fall`, `switch_room` opening).
    void connect(LinkSpec link);

    /// Adds a box or ball drop chute.
    void add_chute(ChuteSpec chute);

    /// Adds a checkpoint tile (`size=9.84`, `native_pad=Floor_Checkpoint`).
    TileNode& add_checkpoint(
        std::string id, double cx, double cy, double cz,
        std::string direction, int sector_before, int sector_after);
};

/// Parses a `BoardSpec` from JSON.
BoardSpec parse_board_spec(yyjson_val* root);

/// Checks box-pit runway distances against `max_pit_runway` (default 12.6u).
std::vector<std::string> check_board_runways(const BoardSpec& board, double max_pit_runway = 12.6);

/// Derives `gameplay_semantics.json` (v1) matching `ballance.rooms.semantics`.
std::string derive_board_semantics_json(const BoardSpec& board, bool pretty = true);

struct CompileBoardResult {
    std::filesystem::path manifest_path;
    std::filesystem::path semantics_path;
    std::size_t object_count = 0;
    std::size_t floor_chunks = 0;
    std::size_t wall_chunks = 0;
    std::size_t stopper_chunks = 0;
    std::size_t solids_checked = 0;
    std::array<double, 3> balloon_approach{};
    std::vector<std::string> warnings;
};

/// Compiles `board` into a complete packable project directory (`manifest.json`, floor/wall/stopper/fall
/// OBJs, `gameplay_semantics.json`, `route_sectors.json`) with overlap & shadow-isolation verification.
CompileBoardResult compile_board(
    const BoardSpec& board,
    const std::filesystem::path& out_dir,
    std::optional<std::filesystem::path> elements_dir = std::nullopt);

} // namespace btk::rooms
