#pragma once
#include <filesystem>
#include <string>
namespace btk::verify {
struct NativeReport {
    std::string status, json;
};
NativeReport verify_stability(const std::filesystem::path& captures);
} // namespace btk::verify
