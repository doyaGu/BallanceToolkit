#include "btk/extract/release.hpp"

#include "btk/extract/check.hpp"
#include "btk/extract/scene.hpp"
#include "btk/extract/surfaces.hpp"

#include <fstream>
#include <sstream>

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
            const auto snap = folder / std::string(btk::core::kRouteSnapshotFile);
            if (std::filesystem::is_regular_file(snap)) {
                std::ifstream in(snap, std::ios::binary);
                std::ostringstream oss;
                oss << in.rdbuf();
                try {
                    auto rdoc = btk::core::JsonDoc::parse(oss.str());
                    yyjson_val* root = rdoc.root();
                    yyjson_val* props = root ? yyjson_obj_get(root, "props") : nullptr;
                    yyjson_val* sc = root ? yyjson_obj_get(root, "surface_checks") : nullptr;
                    bool has_shadow_prop = false;
                    if (props && yyjson_is_arr(props)) {
                        std::size_t i = 0, m = 0;
                        yyjson_val* pv = nullptr;
                        yyjson_arr_foreach(props, i, m, pv) {
                            auto sh = btk::core::json_str(pv, "shadow").value_or("");
                            if (sh == "deck" || sh == "layered") has_shadow_prop = true;
                        }
                    }
                    if (sc || has_shadow_prop) {
                        auto scene = load_scene(staged, runner, true);
                        auto fallback_sc = btk::core::JsonDoc::parse(R"({"receivers":[]})");
                        yyjson_val* eff_sc = (sc && yyjson_is_obj(sc)) ? sc : fallback_sc.root();
                        auto srep = inspect_surfaces(scene, eff_sc, props);
                        for (const auto& f : srep.findings) {
                            rep.add(f.severity, f.kind, "Packed surface check (" + f.object + "): " + f.detail);
                        }
                    }
                } catch (...) {
                }
            }
            return rep.to_summary();
        };
    }
    return btk::core::pack_project_release(folder, output, nmo, popts);
}

} // namespace btk::extract
