#pragma once
#include "btk/rooms/compile.hpp"
#include <string>
#include <vector>

namespace btk::rooms {
struct PuzzleSolution {
    std::string status, exit_ball;
    int states = 0;
    std::vector<std::string> actions;
    std::string to_json() const;
};

PuzzleSolution solve_board(const BoardSpec& board, int limit = 300000);
} // namespace btk::rooms
