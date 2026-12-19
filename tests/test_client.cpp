#include <catch2/catch_test_macros.hpp>
#include "btk/view/client.hpp"
using namespace btk::view;
TEST_CASE("Client evidence requires matched frames, matrices and successful readback", "[client]") {
    CHECK_THROWS(client_samples("5,5", {}));
    CHECK_THROWS(client_samples("0", {}));
    CHECK_THROWS(client_samples("1", {"Foo\""}));
    auto sample = client_samples("30,60", {"Bridge"});
    std::string tag = "[ToolkitProbe] visual 30 ";
    std::string mat = " 1 0 0 0 0 1 0 0 0 0 1 0 2 3 4 1\n";
    auto data = tag + "ball Ball_Stone" + mat + tag + "view" + mat + tag + "projection" + mat;
    auto ok = tag + "capture 0 640 480\n";
    CHECK(read_client_frames(sample, data + ok).empty());
    data += tag + "body 0" + mat;
    CHECK(read_client_frames(sample, data + tag + "capture -1 640 480\n").empty());
    CHECK(read_client_frames(sample, data + ok + ok).empty());
    auto rows = read_client_frames(sample, data + ok);
    REQUIRE(rows.size() == 1);
    CHECK(rows.front().bodies.at("Bridge")[14] == 4);
}
