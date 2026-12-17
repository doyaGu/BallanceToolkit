#pragma once

#include "btk/core/obj.hpp"

#include <optional>
#include <string_view>
#include <utility>

namespace btk::kit {

void add_funnel(
    btk::core::MeshBuilder& mesh,
    double x,
    double z,
    std::pair<int, int> toward,
    double edge,
    std::optional<double> gap,
    bool end_wall = false);

void add_strip(
    btk::core::MeshBuilder& mesh,
    double x,
    double z,
    std::pair<int, int> toward,
    double length,
    double top);

void add_channel(
    btk::core::MeshBuilder& mesh,
    double x,
    double z,
    std::pair<int, int> toward,
    double length,
    double edge);

void add_pad(
    btk::core::MeshBuilder& mesh,
    double x,
    double z,
    double top,
    std::string_view material);

void add_block(
    btk::core::MeshBuilder& mesh,
    double x,
    double z,
    double bottom,
    double top);

} // namespace btk::kit
