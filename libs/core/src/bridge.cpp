#include "btk/core/bridge.hpp"
#include <algorithm>
#include <cmath>
#include <set>

namespace btk::core {
BridgeProgram BridgeProgram::parse(yyjson_val* entry) {
    auto bad = [](const std::string& field) {
        throw std::invalid_argument("invalid borrow_bridge field: " + field);
    };
    auto str = [&](const char* key) {
        auto s = json_str(entry, key);
        if (!s || s->empty() || s->find('\0') != s->npos) bad(key);
        return std::string(*s);
    };
    auto num = [&](const char* key) {
        auto x = json_num(entry, key);
        if (!x || !std::isfinite(*x) || *x <= 0) bad(key);
        return *x;
    };
    auto point = [&](const char* key) {
        auto a = yyjson_obj_get(entry, key);
        if (yyjson_arr_size(a) != 3) bad(key);
        auto get = [&](size_t i) {
            auto v = yyjson_arr_get(a, i);
            if (!yyjson_is_num(v) || !std::isfinite(yyjson_get_num(v))) bad(key);
            return yyjson_get_num(v);
        };
        return Vec3d{get(0), get(1), get(2)};
    };
    BridgeProgram p{str("id"),
                    str("deck"),
                    str("gate"),
                    str("weight"),
                    str("key"),
                    str("socket"),
                    str("reset"),
                    str("recall"),
                    point("home"),
                    point("away"),
                    point("closed"),
                    point("open"),
                    point("spawn"),
                    num("duration_ms"),
                    num("reach"),
                    num("seat_radius"),
                    num("mass"),
                    num("keep_out"),
                    {}};
    if (v_dist(p.home, p.away) < 1e-4 || v_dist(p.closed, p.open) < 1e-4) bad("travel");
    std::set<std::string> allowed{"Wood", "Paper", "Stone"};
    size_t i, n;
    yyjson_val* v;
    yyjson_arr_foreach(yyjson_obj_get(entry, "balls"), i, n, v) {
        if (!yyjson_is_str(v) || !allowed.erase(yyjson_get_str(v))) bad("balls");
        p.balls.emplace_back(yyjson_get_str(v));
    }
    if (p.balls.empty()) bad("balls");
    return p;
}
} // namespace btk::core
