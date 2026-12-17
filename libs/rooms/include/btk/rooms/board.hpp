#pragma once

#include "btk/core/types.hpp"
#include "btk/rooms/catalog.hpp"

#include <filesystem>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace btk::rooms {

struct BoardSpec;
struct CompileBoardResult;

using TileCoord = std::tuple<int, int, int>; // (col, row, deck)

struct RoomTile {
    TileCoord coord{0, 0, 0};
    int sector = 1;
    std::string role; // "floor", "start", "checkpoint", "finish", "socket", "trafo"
    std::string ball; // for trafo tiles
    std::string label;
};

struct RoomLink {
    TileCoord u{0, 0, 0};
    TileCoord v{0, 0, 0};
    std::string kind;
    std::string id;
    std::optional<std::string> latch_id;
};

struct RoomBox {
    std::string name;
    TileCoord tile{0, 0, 0};
    int sector = 1;
};

struct RoomBoardSemantics {
    bool start_reaches_finish = false;
    std::set<TileCoord> reachable_tiles;
    std::vector<std::string> errors;
    std::string to_json(bool pretty = true) const;
};

/// Structured 3D tile-grid puzzle board with link topology validation and semantics compilation.
class RoomBoard {
public:
    explicit RoomBoard(std::string name = "RoomLevel");

    void add_tile(RoomTile tile);
    void add_link(RoomLink link);
    void add_box(RoomBox box);

    btk::core::Vec3d tile_center(TileCoord coord) const noexcept;

    /// Evaluates ball reachability and validates link contracts against `RoomCatalog`.
    RoomBoardSemantics analyze_semantics() const;

    /// Emits `gameplay_semantics.json` subgoals for this board.
    std::string compile_gameplay_semantics_json(bool pretty = true) const;

    /// Converts this grid board into a `BoardSpec` for full 3D compilation.
    BoardSpec to_board_spec() const;

    /// Compiles this board via `compile_board(to_board_spec(), ...)`.
    CompileBoardResult compile(
        const std::filesystem::path& out_dir,
        std::optional<std::filesystem::path> elements_dir = std::nullopt) const;

    const std::map<TileCoord, RoomTile>& tiles() const noexcept { return tiles_; }
    const std::vector<RoomLink>& links() const noexcept { return links_; }
    const std::vector<RoomBox>& boxes() const noexcept { return boxes_; }

private:
    std::string name_;
    std::map<TileCoord, RoomTile> tiles_;
    std::vector<RoomLink> links_;
    std::vector<RoomBox> boxes_;
};

} // namespace btk::rooms
