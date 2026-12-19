#pragma once
#include "btk/verify/native_evidence.hpp"
#include "btk/verify/playback.hpp"
#include "btk/core/project.hpp"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>

namespace btk::verify::capture {
namespace fs = std::filesystem;
using O = yyjson_mut_val*;
using V = yyjson_val*;
inline void require(bool ok, const std::string& why) {
    if (!ok) throw std::invalid_argument(why);
}
struct Report {
    core::JsonMutDoc doc;
    yyjson_mut_doc* d = doc.get();
    O root = yyjson_mut_obj(d);
    Report() { yyjson_mut_doc_set_root(d, root); }
    void str(O o, const char* k, const std::string& v) { yyjson_mut_obj_add_strcpy(d, o, k, v.c_str()); }
    void num(O o, const char* k, int64_t x) { yyjson_mut_obj_add_int(d, o, k, x); }
    NativeReport finish(const std::string& status) {
        str(root, "status", status);
        return {status, doc.dump(YYJSON_WRITE_PRETTY)};
    }
};
inline bool player(const std::string& name) {
    return name == "Ball_Wood" || name == "Ball_Stone" || name == "Ball_Paper";
}
using Poses = std::map<std::string, core::Mat4d>;
class Motion {
    std::ifstream file;
    std::string line;
    std::set<std::string> watched;
    bool first = true;

  public:
    explicit Motion(const fs::path& dir) : file(dir / "motion.csv") {
        require(std::getline(file, line) &&
                    line == "frame,id,name,m0,m1,m2,m3,m4,m5,m6,m7,m8,m9,m10,m11,m12,m13,m14,m15",
                "bad motion header");
        std::getline(file, line);
    }
    Poses read(int tick) {
        Poses poses;
        int balls = 0;
        std::set<std::string> bodies;
        auto prefix = std::to_string(tick) + ",";
        while (line.starts_with(prefix)) {
            std::istringstream row(line.substr(prefix.size()));
            int id;
            char c;
            std::string name;
            require((row >> id >> c >> std::quoted(name)) && c == ',' && !name.empty() &&
                        !poses.contains(name),
                    "duplicate or invalid body");
            for (auto& v : poses[name])
                require((row >> c >> v) && c == ',' && std::isfinite(v), "bad pose for " + name);
            require((row >> std::ws).eof(), "extra motion fields");
            if (player(name))
                ++balls;
            else
                bodies.insert(name);
            if (!std::getline(file, line)) {
                line.clear();
                break;
            }
        }
        require(balls == 1, "missing or ambiguous active ball");
        if (first) {
            watched = bodies;
            first = false;
        }
        require(bodies == watched, "incomplete watch set");
        return poses;
    }
    void end() { require(line.empty() && file.eof(), "extra motion data"); }
};
} // namespace btk::verify::capture
