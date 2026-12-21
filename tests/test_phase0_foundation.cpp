#include <catch2/catch_test_macros.hpp>

#include "btk/autoplay/layer.hpp"
#include "btk/core/embedded_assets.hpp"
#include "btk/core/version.hpp"
#include "btk/extract/layer.hpp"
#include "btk/game/layer.hpp"
#include "btk/kit/layer.hpp"
#include "btk/plan/layer.hpp"
#include "btk/rooms/layer.hpp"
#include "btk/route/layer.hpp"
#include "btk/runtime/layer.hpp"
#include "btk/verify/layer.hpp"
#include "btk/view/layer.hpp"

#include <toml++/toml.hpp>
#include <yyjson.h>

#include <filesystem>
#include <fstream>
#include <string>

TEST_CASE("All 11 architectural layers link and identify themselves", "[phase0][layers]") {
    CHECK(btk::core::kLayerName == "core");
    CHECK(btk::game::layer_name() == "game");
    CHECK(btk::kit::layer_name() == "kit");
    CHECK(btk::runtime::layer_name() == "runtime");
    CHECK(btk::extract::layer_name() == "extract");
    CHECK(btk::view::layer_name() == "view");
    CHECK(btk::route::layer_name() == "route");
    CHECK(btk::rooms::layer_name() == "rooms");
    CHECK(btk::plan::layer_name() == "plan");
    CHECK(btk::autoplay::layer_name() == "autoplay");
    CHECK(btk::verify::layer_name() == "verify");
}

TEST_CASE("Embedded JSON specs and catalogs parse cleanly with yyjson", "[phase0][assets]") {
    const auto all = btk::core::embedded_assets();
    REQUIRE(all.size() == 28);
    REQUIRE(btk::core::find_embedded_asset("specs/machine_presets.json").has_value());
    REQUIRE(btk::core::find_embedded_asset("verify/Playback.lua").has_value());
    REQUIRE(btk::core::find_embedded_asset("verify/PlaybackEvents.lua").has_value());
    REQUIRE(btk::core::find_embedded_asset("verify/LevelLoader.lua").has_value());
    REQUIRE(btk::core::find_embedded_asset("verify/LifeParticles.lua").has_value());
    REQUIRE(btk::core::find_embedded_asset("web/tas.html").has_value());
    REQUIRE(btk::core::find_embedded_asset("web/visual.html").has_value());

    std::size_t json_count = 0;
    for (const auto& entry : all) {
        REQUIRE(entry.data != nullptr);
        REQUIRE(entry.size > 0);
        if (entry.logical_path.ends_with(".json")) {
            ++json_count;
            yyjson_doc* doc = yyjson_read(
                reinterpret_cast<const char*>(entry.data), entry.size, 0);
            INFO("Asset failed JSON parse: " << entry.logical_path);
            REQUIRE(doc != nullptr);
            yyjson_doc_free(doc);
        }
    }
    CHECK(json_count == 16);
}

TEST_CASE("Asset loader prefers explicit override directory over embedded data", "[phase0][assets]") {
    const auto tmp = std::filesystem::temp_directory_path() / "btk_phase0_asset_override_test";
    std::error_code ec;
    std::filesystem::remove_all(tmp, ec);
    std::filesystem::create_directories(tmp / "specs", ec);
    REQUIRE(!ec);

    {
        std::ofstream out(tmp / "specs/game_rules.json", std::ios::binary);
        out << R"({"override":true})";
    }

    auto text = btk::core::load_asset_text("specs/game_rules.json", tmp);
    REQUIRE(text.has_value());
    CHECK(*text == R"({"override":true})");

    auto fallback = btk::core::load_asset_text("specs/gltf_rules.json", tmp);
    REQUIRE(fallback.has_value());
    CHECK(fallback->size() > 100);

    std::filesystem::remove_all(tmp, ec);
}

TEST_CASE("toml++ parses btk.toml configuration cleanly", "[phase0][toml]") {
    const std::string sample = R"(
nmo = "/opt/libnmo/cli/nmo"
game = "/Games/Ballance"
)";
    auto tbl = toml::parse(sample);
    CHECK(tbl["nmo"].value_or(std::string{}) == "/opt/libnmo/cli/nmo");
    CHECK(tbl["game"].value_or(std::string{}) == "/Games/Ballance");
}
