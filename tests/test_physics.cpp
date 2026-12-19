#include <catch2/catch_test_macros.hpp>
#include "btk/verify/physics.hpp"
#include <sstream>

TEST_CASE("Read native signal order and distinguish recipients", "[physics]") {
    std::istringstream log("unrelated\n[9] Send#1 sends \"Door open\" to Room#77\n"
                           "[9] Sound#2 sends \"Door open\" to All_Sound#17\n"
                           "[24] Send#1 sends \"Door closed\" to Room#77\nFrames: 31\n");
    auto trace = btk::verify::read_playback(log);
    REQUIRE(trace.frames == 31);
    REQUIRE(trace.signals.size() == 3);
    CHECK(trace.signals[0].name == "Door open");
    CHECK(trace.signals[1].recipient == "All_Sound");
    CHECK(trace.signals[2].frame == 24);
}
