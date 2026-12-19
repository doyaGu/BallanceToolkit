#include "btk/verify/native_evidence.hpp"
#include "btk/verify/playback.hpp"
#include "btk/core/project.hpp"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>

namespace btk::verify {
namespace {
namespace fs = std::filesystem;
using O = yyjson_mut_val*;
using V = yyjson_val*;
void require(bool ok, const std::string& why) {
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
bool player(const std::string& name) {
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
} // namespace
NativeReport verify_stability(const fs::path& captures) {
    Report r;
    auto runs = yyjson_mut_obj_add_arr(r.d, r.root, "runs");
    std::set<std::string> logs;
    std::string config;
    ClientPlayback base;
    int passed = 0;
    for (int i = 1; i <= 10; ++i) {
        auto dir = captures / std::to_string(i);
        auto out = yyjson_mut_arr_add_obj(r.d, runs);
        r.num(out, "run", i);
        int tick = 0;
        try {
            auto data = core::JsonDoc::parse_file(dir / "playback.json");
            auto obj = data.root();
            auto mode = std::string(core::json_str(obj, "playback").value_or("unknown"));
            r.str(out, "mode", mode);
            auto digest = std::string(core::json_str(obj, "map_sha256").value_or(""));
            auto movie = prepare_playback(dir / "movie.json", digest);
            auto count = movie.last - movie.first + 1;
            r.num(out, "logical", count);
            r.num(out, "rendered", core::json_int(obj, "rendered").value_or(-1));
            r.num(out, "captured", core::json_int(obj, "captured_frames").value_or(-1));
            require(core::json_str(obj, "platform") == "Ballanced + BML+" && mode == "keys",
                    "pure keys required");
            std::string signature;
            for (auto k : {"map_sha256", "probe_sha256", "player_sha256", "base_sha256", "loader_sha256"}) {
                auto value = core::json_str(obj, k);
                require(value && value->size() == 64, "missing build hash");
                signature += *value;
            }
            auto level = core::json_int(obj, "level_number").value_or(-1);
            require(level > 0 &&
                        core::json_str(obj, "render_schedule") == (movie.sparse ? "sparse" : "normal"),
                    "invalid runtime settings");
            signature += std::to_string(level);
            if (i == 1) {
                config = signature;
                base = movie;
                r.str(r.root, "map_sha256", digest);
                r.str(r.root, "config_sha256", core::sha256_text(config));
                r.num(r.root, "first", base.first);
                r.num(r.root, "last", base.last);
                r.str(r.root, "render_schedule", movie.sparse ? "sparse" : "normal");
            }
            require(config == signature && base.first == movie.first && base.last == movie.last &&
                        movie.sparse == base.sparse && movie.samples == base.samples,
                    "different configuration or frame range");
            auto path = dir / "replay.log";
            std::ifstream stream(path);
            std::ostringstream content;
            content << stream.rdbuf();
            auto hash = core::sha256_text(content.str());
            r.str(out, "log_sha256", hash);
            require(!content.str().empty() && logs.insert(hash).second, "missing or duplicated launch log");
            auto evidence = check_playback(movie, content.str(), movie.tape.substr(9), dir / "motion.csv");
            require(evidence.last == movie.last && evidence.observed == count && evidence.rendered > 0 &&
                        core::json_int(obj, "last") == movie.last &&
                        core::json_int(obj, "observed") == count &&
                        core::json_int(obj, "rendered") == evidence.rendered,
                    "incomplete replay");
            Motion actual(dir), reference(captures / "1");
            for (tick = movie.first; tick <= movie.last; ++tick) {
                require(base.tape.at(9 + tick - movie.first) == movie.tape.at(9 + tick - movie.first),
                        "input divergence");
                auto poses = actual.read(tick);
                auto expected = reference.read(tick);
                if (i == 1 && tick == movie.first) {
                    auto names = yyjson_mut_obj_add_arr(r.d, r.root, "watch");
                    for (auto& [name, m] : poses)
                        if (!player(name)) yyjson_mut_arr_add_strcpy(r.d, names, name.c_str());
                }
                require(poses.size() == expected.size(), "watch count mismatch");
                for (auto& [name, m] : expected) {
                    require(poses.contains(name), "missing " + name);
                    for (size_t k = 0; k < m.size(); ++k)
                        require(poses.at(name)[k] == m[k], name + " m" + std::to_string(k) + " diverged");
                }
            }
            tick = 0;
            actual.end();
            reference.end();
            require(core::json_bool(obj, "inputs_match") == true &&
                        core::json_str(obj, "tape_sha256") == core::sha256_text(movie.tape),
                    "unconfirmed input stream");
            r.str(out, "status", "passed");
            ++passed;
        } catch (const std::exception& e) {
            r.str(out, "status", "failed");
            if (tick) r.num(out, "first_error_frame", tick);
            r.str(out, "reason", e.what());
        }
    }
    r.num(r.root, "passed", passed);
    return r.finish(passed == 10 ? "passed" : "failed");
}
} // namespace btk::verify
