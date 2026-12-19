#include "btk/extract/release.hpp"

#include "btk/extract/check.hpp"
#include "btk/extract/scene.hpp"
#include "btk/extract/surfaces.hpp"


namespace btk::extract {

btk::core::PackReleaseResult pack_release(
    const std::filesystem::path& folder,
    const std::filesystem::path& output,
    const btk::core::Nmo& nmo,
    const ReleasePackOptions& opts) {
    btk::core::PackReleaseOptions popts;
    popts.compress = opts.compress;
    popts.optimize = opts.optimize;
    popts.strict = opts.strict;
    popts.block_codes = opts.block_codes;
    if (opts.check) {
        popts.checker = [folder](const std::filesystem::path& staged, const btk::core::Nmo& runner) {
            auto rep = check_level(staged, runner);
            auto snap = folder / std::string(btk::core::kRouteSnapshotFile);
            if (!std::filesystem::is_regular_file(snap)) snap = folder / "scene_checks.json";
            if (std::filesystem::is_regular_file(snap)) {
                auto rdoc = btk::core::JsonDoc::parse_file(snap);
                auto* props = yyjson_obj_get(rdoc.root(), "props");
                auto* sc = yyjson_obj_get(rdoc.root(), "surface_checks");
                bool has_shadow_prop = false;
                std::size_t i, n;
                yyjson_val* pv;
                yyjson_arr_foreach(props, i, n, pv) {
                    auto sh = btk::core::json_str(pv, "shadow").value_or("");
                    if (sh == "deck" || sh == "layered") has_shadow_prop = true;
                }
                if (sc || has_shadow_prop) {
                    auto scene = load_scene(staged, runner, true);
                    auto fallback = btk::core::JsonDoc::parse(R"({"receivers":[]})");
                    auto srep = inspect_surfaces(scene, sc ? sc : fallback.root(), props);
                    for (const auto& f : srep.findings) {
                        rep.add(f.severity, f.kind, "Packed surface check (" + f.object + "): " + f.detail);
                    }
                }
            }
            return rep.to_summary();
        };
    }
    return btk::core::pack_project_release(folder, output, nmo, popts);
}

} // namespace btk::extract
