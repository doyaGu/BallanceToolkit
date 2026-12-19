#include "btk/verify/playback.hpp"
#include "btk/verify/traces.hpp"
#include <bit>
#include <fstream>
#include <sstream>
#include <cmath>
#include <iomanip>
#include <map>
namespace btk::verify {
ClientPlayback prepare_playback(const std::filesystem::path& run, const std::string& digest, bool poses) {
    auto doc = core::JsonDoc::parse_file(run / "result.json");
    if (core::json_str(doc.root(), "map_sha256") != digest)
        throw std::invalid_argument("replay map mismatch");
    ClientPlayback out;
    out.poses = poses;
    out.map_digest = digest;
    PacingOptions opts;
    size_t i, n;
    yyjson_val* e;
    yyjson_arr_foreach(yyjson_obj_get(doc.root(), "signals"), i, n, e) {
        auto f = yyjson_arr_get(e, 0), s = yyjson_arr_get(e, 1);
        if (!yyjson_is_int(f) || !yyjson_is_str(s)) throw std::invalid_argument("bad replay event");
        opts.events.emplace_back(int(yyjson_get_int(f)), yyjson_get_str(s));
        if (opts.events.back().second == "Checkpoint reached") ++out.checkpoints;
    }
    std::ifstream csv(run / "steer.csv");
    std::string text;
    std::getline(csv, text);
    if (!text.empty() && text.back() == '\r') text.pop_back();
    if (text != "frame,x,y,z,keymask,ball") throw std::invalid_argument("expected IVP timeline steer.csv");
    std::vector<TraceRow> rows;
    while (std::getline(csv, text)) {
        TraceRow row;
        std::istringstream fields(text);
        auto take = [&](auto& v) {
            if (!(fields >> v) || fields.get() != ',') throw std::invalid_argument("bad timeline row");
        };
        take(row.frame);
        take(row.pos.x);
        take(row.pos.y);
        take(row.pos.z);
        take(row.keymask);
        if (!(fields >> row.object_name) || (fields >> std::ws && !fields.eof()) || row.frame < 1 ||
            row.frame > 2000000 || (!rows.empty() && rows.back().frame >= row.frame))
            throw std::invalid_argument("invalid timeline frame");
        rows.push_back(std::move(row));
    }
    if (rows.empty() || rows.front().frame < 1 || rows.back().frame > 2000000 ||
        core::json_int(doc.root(), "finish") != rows.back().frame || opts.events.empty() ||
        opts.events.front() != std::make_pair(rows.front().frame, std::string("BallNav activate")) ||
        opts.events.back() != std::make_pair(rows.back().frame, std::string("Level_Finish")) ||
        !yyjson_is_arr(yyjson_obj_get(doc.root(), "falls")) ||
        yyjson_arr_size(yyjson_obj_get(doc.root(), "falls")))
        throw std::invalid_argument("expected a complete no-fall replay from activation to finish");
    out.first = rows.front().frame;
    out.last = rows.back().frame;
    out.rows = int(rows.size());
    std::map<int, std::pair<std::string, core::Mat4d>> matrices;
    if (poses) {
        std::ifstream file(run / "physics.csv");
        std::string line;
        while (std::getline(file, line)) {
            if (line.find(",\"Ball_") == std::string::npos) continue;
            std::istringstream in(line);
            int frame, id;
            char c;
            std::string name;
            if (!(in >> frame >> c >> id >> c >> std::quoted(name)))
                throw std::invalid_argument("bad IVP record");
            if (frame < out.first || frame > out.last ||
                (name != "Ball_Wood" && name != "Ball_Stone" && name != "Ball_Paper"))
                continue;
            core::Mat4d m;
            for (auto& x : m)
                if (!(in >> c >> x) || c != ',' || !std::isfinite(x) || std::abs(x) > 1e7)
                    throw std::invalid_argument("invalid IVP pose");
            if (!matrices.emplace(frame, std::make_pair(name, m)).second)
                throw std::invalid_argument("ambiguous ball pose");
        }
    }
    auto word = [&](uint32_t x) {
        for (int k = 0; k < 4; ++k)
            out.tape.push_back(char(x >> (k * 8)));
    };
    word(out.first);
    word(out.last);
    word(poses);
    for (size_t k = 0; k < rows.size(); ++k) {
        auto& r = rows[k];
        if (k && r.frame != rows[k - 1].frame + 1) {
            if (!nearby_change(rows[k - 1], r, opts)) throw std::invalid_argument("unexpected replay gap");
            out.tape.append(66 * (r.frame - rows[k - 1].frame - 1), '\0');
        }
        int material = r.object_name == "Ball_Wood"    ? 1
                       : r.object_name == "Ball_Stone" ? 2
                       : r.object_name == "Ball_Paper" ? 3
                                                       : 0;
        if (!material || !r.has_input || r.keymask < 0 || r.keymask > 15 || !(v_len(r.pos) < 1e7))
            throw std::invalid_argument("invalid player sample");
        auto m = core::kIdentityMat4d;
        m[12] = r.pos.x;
        m[13] = r.pos.y;
        m[14] = r.pos.z;
        if (poses) {
            auto it = matrices.find(r.frame);
            if (it == matrices.end() || it->second.first != r.object_name ||
                v_dist(r.pos, {it->second.second[12], it->second.second[13], it->second.second[14]}) > .01)
                throw std::invalid_argument("missing or mismatched IVP pose");
            m = it->second.second;
        }
        out.tape.push_back(char(material));
        out.tape.push_back(
            k + 1 < rows.size() && rows[k + 1].frame == r.frame + 1 ? char(rows[k + 1].keymask) : 0);
        for (double x : m)
            word(std::bit_cast<uint32_t>(float(x)));
    }
    return out;
}
ClientEvidence check_playback(const ClientPlayback& tape, const std::string& events) {
    ClientEvidence out;
    std::istringstream log(events);
    std::string line;
    int ends = 0;
    constexpr std::string_view tag = "[ToolkitProbe] replay-end ";
    while (std::getline(log, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.ends_with("On Message LevelFinish")) out.finish = true;
        if (line.ends_with("On Message BallOff")) out.fell = true;
        if (line.ends_with("On Message PreCheckpoint")) ++out.checkpoints;
        if (auto p = line.find(tag); p != std::string::npos) {
            ++ends;
            std::istringstream values(line.substr(p + tag.size()));
            if (!(values >> out.last >> out.rendered >> out.observed >> out.drift >> out.wrong)) return out;
        }
    }
    out.complete = ends == 1 && out.last == tape.last && out.rendered == tape.last - tape.first + 1 &&
                   out.observed == tape.rows && !out.drift && !out.wrong && !out.fell &&
                   out.checkpoints == tape.checkpoints && (tape.poses || out.finish);
    return out;
}
} // namespace btk::verify
