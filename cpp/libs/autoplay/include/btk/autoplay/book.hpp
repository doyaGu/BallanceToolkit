#pragma once

#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace btk::autoplay {

inline constexpr double kBookTryCost = 12.0;
inline constexpr double kBookDearest = 400.0;
inline constexpr double kBookTrust = 2.0;
inline constexpr int kBookMost = 20000;

/// Experience book tracking win/loss rates by step kind and option family.
class Book {
public:
    explicit Book(const std::optional<std::filesystem::path>& path = std::nullopt);

    bool ground_bias = false; // matches Python _GroundBook after mechanism motion

    uint64_t version() const noexcept { return version_; }
    void save() const;

    void record_step(std::string_view ball, std::string_view kind_key, bool won);
    double price(std::string_view ball, std::string_view kind_key, double doubt = 0.0) const;

    void record_option(
        std::string_view ball, std::string_view ahead_key, std::string_view family, bool won);
    double chance(
        std::string_view ball, std::string_view ahead_key, std::string_view family) const;

private:
    double odds(std::string_view ball, std::string_view kind_key, double doubt) const;

    std::optional<std::filesystem::path> path_;
    uint64_t version_ = 0;
    std::map<std::string, std::pair<int, int>> steps_;
    std::map<std::string, std::pair<int, int>> options_;
};

} // namespace btk::autoplay
