#include "btk/verify/playback.hpp"
#include "btk/verify/traces.hpp"
#include <algorithm>
#include <bit>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <cmath>
#include <iomanip>
#include <map>
namespace btk::verify {
static ClientPlayback import_run(const std::filesystem::path& run, const std::string& digest) {
    auto doc = core::JsonDoc::parse_file(run / "result.json");
    if (core::json_str(doc.root(), "map_sha256") != digest)
        throw std::invalid_argument("replay map mismatch");
    ClientPlayback out;
    out.full = true;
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
    if (rows.front().keymask) throw std::invalid_argument("first tick must be neutral");
    for (size_t i = 0; i < rows.size(); ++i) {
        auto& r = rows[i];
        if (i && r.frame != rows[i - 1].frame + 1 && !nearby_change(rows[i - 1], r, opts))
            throw std::invalid_argument("unexpected replay gap");
        if ((r.object_name != "Ball_Wood" && r.object_name != "Ball_Paper" &&
             r.object_name != "Ball_Stone") ||
            r.keymask < 0 || r.keymask > 15 || !(v_len(r.pos) < 1e7))
            throw std::invalid_argument("invalid player sample");
    }
    out.reference = std::move(rows);
    return out;
}

ClientPlayback prepare_playback(const std::filesystem::path& run, const std::string& digest, int until,
                                const std::vector<std::string>& edits, int record) {
    ClientPlayback out;
    out.map_digest = digest;
    std::string keys;
    if (record) {
        if (record < 2 || record > 2000000 || !edits.empty() || until || !run.empty())
            throw std::invalid_argument("invalid recording range");
        out.recording = true;
        out.first = 1;
        out.last = record;
        keys.resize(record);
    } else if (std::filesystem::is_directory(run)) {
        out = import_run(run, digest);
        keys.resize(out.last - out.first + 1);
        for (auto& row : out.reference)
            keys[row.frame - out.first] = char(row.keymask);
    } else {
        auto doc = core::JsonDoc::parse_file(run);
        auto r = doc.root();
        auto first = core::json_int(r, "first").value_or(-1), last = core::json_int(r, "last").value_or(-1);
        auto data = yyjson_obj_get(r, "inputs");
        if (core::json_str(r, "map_sha256") != digest || core::json_str(r, "format") != "btk.tas.v1" ||
            core::json_num(r, "frame_ms") != 16.667 || first < 1 || last < first || last > 2000000 ||
            !yyjson_is_arr(data))
            throw std::invalid_argument("bad TAS movie or wrong level");
        out.first = int(first);
        out.last = int(last);
        // Rendering can affect the trajectory of loose bodies, even at a fixed
        // physics step. Preserve both cadence and warm-up ticks across exports.
        if (auto render = yyjson_obj_get(r, "sparse_samples")) {
            if (!yyjson_is_arr(render) || yyjson_arr_size(render) > 128)
                throw std::invalid_argument("invalid sparse TAS samples");
            out.sparse = true;
            size_t index, count;
            yyjson_val* sample;
            yyjson_arr_foreach(render, index, count, sample) {
                auto tick = yyjson_get_sint(sample);
                if (!yyjson_is_int(sample) || tick < first || tick > last ||
                    (!out.samples.empty() && tick <= out.samples.back()))
                    throw std::invalid_argument("invalid sparse TAS frame");
                out.samples.push_back(int(tick));
            }
        }
        keys.resize(last - first + 1);
        size_t i, n;
        yyjson_val* e;
        auto prev = first - 1;
        yyjson_arr_foreach(data, i, n, e) {
            auto field = [&](int k) {
                auto v = yyjson_arr_get(e, k);
                if (!yyjson_is_int(v)) throw std::invalid_argument("expected integer input");
                return yyjson_get_sint(v);
            };
            auto a = field(0), b = field(1), m = field(2);
            if (yyjson_arr_size(e) != 3 || a <= prev || b < a || b > last || m < 0 || m > 15)
                throw std::invalid_argument("invalid input interval");
            std::fill(keys.begin() + (a - first), keys.begin() + (b - first + 1), char(m));
            prev = b;
        }
    }
    if (until) {
        if (until < out.first || until > 2000000 || (until > out.last && out.full))
            throw std::invalid_argument("stop frame outside movie");
        // Extending a native branch appends released keys. Require agreement
        // through the entire old movie unless an earlier edit is requested.
        if (until > out.last) out.edited = out.last + 1;
        if (until < out.last) out.full = false;
        out.last = until;
        std::erase_if(out.samples, [&](int f) { return f > until; });
        keys.resize(out.last - out.first + 1);
    }
    for (auto& edit : edits) {
        int a, b, m;
        std::istringstream in(edit);
        if (!(in >> a) || in.get() != '-' || !(in >> b) || in.get() != ':' || !(in >> m) ||
            in.peek() != EOF || a < out.first || b < a || b > out.last || m < 0 || m > 15)
            throw std::invalid_argument("expected --edit FROM-TO:MASK");
        if (!out.edited || a < out.edited) out.edited = a;
        std::fill(keys.begin() + (a - out.first), keys.begin() + (b - out.first + 1), char(m));
        out.full = false;
    }
    if (keys.front()) throw std::invalid_argument("activation tick must be neutral");
    for (int frame : {out.first, out.last})
        for (int k = 0; k < 4; ++k)
            out.tape.push_back(char(frame >> (k * 8)));
    out.tape.push_back(char(out.recording));
    out.tape += keys;
    return out;
}

std::string input_movie(const ClientPlayback& tape, const std::string& masks) {
    if (masks.empty() || tape.first < 1 || tape.last < tape.first ||
        masks.size() > size_t(tape.last - tape.first + 1) || masks.front())
        throw std::invalid_argument("invalid recorded inputs");
    core::JsonMutDoc doc;
    auto d = doc.get();
    auto root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_str(d, root, "format", "btk.tas.v1");
    yyjson_mut_obj_add_strcpy(d, root, "map_sha256", tape.map_digest.c_str());
    yyjson_mut_obj_add_real(d, root, "frame_ms", 16.667);
    yyjson_mut_obj_add_int(d, root, "first", tape.first);
    yyjson_mut_obj_add_int(d, root, "last", tape.first + int(masks.size()) - 1);
    if (tape.sparse) {
        auto frames = yyjson_mut_obj_add_arr(d, root, "sparse_samples");
        for (int sample : tape.samples)
            if (sample < tape.first + int(masks.size())) yyjson_mut_arr_add_int(d, frames, sample);
    }
    auto inputs = yyjson_mut_obj_add_arr(d, root, "inputs");
    for (size_t i = 0, j; i < masks.size(); i = j) {
        for (j = i + 1; j < masks.size() && masks[j] == masks[i]; ++j) {
        }
        if (!masks[i]) continue;
        if ((unsigned char)masks[i] > 15) throw std::invalid_argument("invalid mask");
        auto e = yyjson_mut_arr_add_arr(d, inputs);
        for (int v : {tape.first + int(i), tape.first + int(j) - 1, int(masks[i])})
            yyjson_mut_arr_add_int(d, e, v);
    }
    return doc.dump(YYJSON_WRITE_PRETTY);
}

std::string recording_targets(const ClientPlayback& tape, const std::filesystem::path& capture) {
    std::string line, result;
    auto append = [&](float f) {
        uint32_t bits = std::bit_cast<uint32_t>(f);
        for (int i = 0; i < 4; ++i)
            result.push_back(char(bits >> (8 * i)));
    };
    if (std::filesystem::is_regular_file(capture)) {
        auto doc = core::JsonDoc::parse_file(capture);
        auto points = yyjson_obj_get(doc.root(), "xz");
        if (core::json_str(doc.root(), "format") != "btk.tas.targets.v1" ||
            core::json_str(doc.root(), "map_sha256") != tape.map_digest ||
            core::json_int(doc.root(), "first") != tape.first ||
            yyjson_arr_size(points) < size_t(tape.last - tape.first + 1))
            throw std::invalid_argument("invalid TAS guide range or map");
        size_t i, n;
        yyjson_val* pt;
        yyjson_arr_foreach(points, i, n, pt) {
            if (i > size_t(tape.last - tape.first)) break;
            if (yyjson_arr_size(pt) != 2) throw std::invalid_argument("expected target pair");
            for (int k = 0; k < 2; ++k) {
                auto v = yyjson_arr_get(pt, k);
                if (!yyjson_is_num(v) || !(std::abs(yyjson_get_num(v)) <= 1e8))
                    throw std::invalid_argument("invalid guide coordinate");
                append(float(yyjson_get_num(v)));
            }
        }
        return result;
    }
    auto doc = core::JsonDoc::parse_file(capture / "playback.json");
    if (core::json_str(doc.root(), "map_sha256") != tape.map_digest ||
        core::json_str(doc.root(), "playback") != "keys")
        throw std::invalid_argument("expected a same-map native arrow run as guide");
    auto source = prepare_playback(capture / "movie.json", tape.map_digest);
    if (source.first != tape.first || source.last < tape.last ||
        source.tape.compare(9, tape.tape.size() - 9, tape.tape, 9) != 0)
        throw std::invalid_argument("guide inputs differ from movie");
    std::ifstream csv(capture / "motion.csv");
    if (!std::getline(csv, line) || !line.starts_with("frame,id,name,m0,"))
        throw std::invalid_argument("missing native guide motion");
    int expected = tape.first;
    while (expected <= tape.last && std::getline(csv, line)) {
        std::istringstream stream(line);
        int frame, id;
        std::string name;
        if (!(stream >> frame) || stream.get() != ',' || !(stream >> id) || stream.get() != ',' ||
            !(stream >> std::quoted(name)))
            throw std::invalid_argument("invalid guide sample");
        if (name != "Ball_Wood" && name != "Ball_Stone" && name != "Ball_Paper") continue;
        if (frame != expected++) throw std::invalid_argument("missing guide tick");
        core::Mat4d matrix;
        for (auto& x : matrix)
            if (stream.get() != ',' || !(stream >> x) || !std::isfinite(x) || std::abs(x) > 1e8)
                throw std::invalid_argument("invalid guide matrix");
        append(float(matrix[12]));
        append(float(matrix[14]));
    }
    if (expected <= tape.last) throw std::invalid_argument("short guide motion");
    return result;
}

// Compare logged logic ticks, including every watched entity. Render timing is irrelevant.
int compare_motion(const std::filesystem::path& reference, const std::filesystem::path& actual, int first,
                   int last) {
    if (last < first || first < 1) throw std::invalid_argument("empty TAS prefix");
    std::ifstream a(reference), b(actual);
    std::string left, right;
    if (!std::getline(a, left) || !std::getline(b, right) || left != right ||
        !left.starts_with("frame,id,name,"))
        throw std::invalid_argument("invalid motion streams");
    std::getline(a, left);
    std::getline(b, right);
    for (int f = first; f <= last; ++f) {
        auto prefix = std::to_string(f) + ",";
        if (!left.starts_with(prefix) || !right.starts_with(prefix)) return f;
        while (left.starts_with(prefix) || right.starts_with(prefix)) {
            if (left != right) return f;
            if (!std::getline(a, left)) left.clear();
            if (!std::getline(b, right)) right.clear();
        }
    }
    return 0;
}

ClientEvidence check_playback(const ClientPlayback& tape, const std::string& events,
                              const std::string& masks, const std::filesystem::path& motion) {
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
            if (!(values >> out.last >> out.rendered >> out.observed)) return out;
        }
    }
    std::ifstream file(motion);
    size_t i = 0;
    int previous = 0, observed = 0;
    while (std::getline(file, line)) {
        if (line.find(",\"Ball_") == std::string::npos) continue;
        std::istringstream in(line);
        int frame, id;
        char c;
        std::string name;
        if (!(in >> frame >> c >> id >> c >> std::quoted(name))) return out;
        if (name != "Ball_Wood" && name != "Ball_Paper" && name != "Ball_Stone") continue;
        core::Mat4d m;
        for (auto& v : m)
            if (!(in >> c >> v) || c != ',' || !std::isfinite(v)) return out;
        if (frame <= previous || frame < tape.first || frame > tape.last) return out;
        previous = frame;
        ++observed;
        while (i < tape.reference.size() && tape.reference[i].frame < frame) {
            if (!out.drift) out.drift = tape.reference[i].frame;
            ++i;
        }
        if (i < tape.reference.size() && tape.reference[i].frame == frame) {
            auto& r = tape.reference[i++];
            if (name != r.object_name) ++out.wrong;
            if (!out.drift && v_dist(r.pos, {m[12], m[13], m[14]}) > 1.) out.drift = frame;
        }
    }
    out.synced = !tape.recording && masks.size() == size_t(tape.last - tape.first + 1) &&
                 masks == std::string_view(tape.tape).substr(9);
    out.complete = ends == 1 && out.last == tape.last && out.observed == tape.last - tape.first + 1 &&
                   observed > 0 && previous == out.last && out.synced && !out.fell &&
                   (!tape.full || (!out.drift && !out.wrong && i == tape.reference.size() &&
                                   out.checkpoints == tape.checkpoints)) &&
                   out.finish;
    return out;
}
} // namespace btk::verify
