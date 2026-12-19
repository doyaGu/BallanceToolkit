#pragma once
#include "btk/route/layout.hpp"
#include "scene_evidence.hpp"

namespace btk::route::detail {
class SceneTransaction {
    const BuildRouteOptions& opts;
    BuildRouteResult& result;
    std::filesystem::path out, source, stage, pack_dir, package;
    core::JsonDoc prior, seed;
    bool inside = false;
    core::JsonDoc verify_previous() const;

  public:
    SceneTransaction(const BuildRouteOptions&, BuildRouteResult&, const std::filesystem::path& out,
                     const std::filesystem::path& source);
    ~SceneTransaction();
    SceneTransaction(const SceneTransaction&) = delete;
    SceneTransaction& operator=(const SceneTransaction&) = delete;
    const std::filesystem::path& directory() const { return stage; }
    bool reuse(const std::string& name, const std::string& key);
    void publish(SceneEvidence&);
};
} // namespace btk::route::detail
