#include "btk/view/client.hpp"
#include "btk/view/canvas.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/project.hpp"
#include <charconv>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace btk::view {
namespace fs = std::filesystem;
ClientSamples client_samples(const std::string& frames, const std::vector<std::string>& bodies) {
    ClientSamples s;
    std::istringstream list(frames);
    std::string item;
    while (std::getline(list, item, ',')) {
        int f = 0;
        auto [end, err] = std::from_chars(item.data(), item.data() + item.size(), f);
        if (err != std::errc{} || end != item.data() + item.size() || f < 1 || !s.frames.insert(f).second)
            throw std::invalid_argument("expected distinct positive render frames");
    }
    if (s.frames.empty() || frames.back() == ',' || s.frames.size() > 128 || bodies.size() > 32)
        throw std::invalid_argument("expect 1..128 frames and at most 32 bodies");
    std::set<std::string> names;
    for (auto& body : bodies) {
        if (body.empty() || body.size() > 128 || !names.insert(body).second ||
            body.find_first_of("\"\\") != std::string::npos)
            throw std::invalid_argument("invalid or duplicate watch name");
        for (unsigned char c : body)
            if (c < 32) throw std::invalid_argument("control character in watch name");
    }
    s.bodies = bodies;
    return s;
}

std::vector<ClientFrame> read_client_frames(const ClientSamples& samples, const std::string& events) {
    struct Pending {
        ClientFrame frame;
        std::set<std::string> fields;
        bool bad = false;
    };
    std::map<int, Pending> pending;
    std::istringstream lines(events);
    std::string line;
    constexpr std::string_view prefix = "[ToolkitProbe] visual ";
    while (std::getline(lines, line)) {
        auto pos = line.find(prefix);
        if (pos == std::string::npos) continue;
        std::istringstream row(line.substr(pos + prefix.size()));
        std::string field;
        int n;
        if (!(row >> n >> field) || !samples.frames.contains(n)) continue;
        auto& p = pending[n];
        auto& f = p.frame;
        f.number = n;
        core::Mat4d* mat = nullptr;
        if (field == "view")
            mat = &f.view;
        else if (field == "projection")
            mat = &f.projection;
        else if (field == "ball") {
            row >> f.material;
            mat = &f.ball;
            if (f.material != "Ball_Paper" && f.material != "Ball_Wood" && f.material != "Ball_Stone")
                p.bad = true;
        } else if (field == "body") {
            size_t i;
            if (!(row >> i) || i >= samples.bodies.size()) {
                p.bad = true;
                continue;
            }
            mat = &f.bodies[samples.bodies[i]];
            field += std::to_string(i);
        } else if (field == "capture") {
            int code;
            if (!(row >> code >> f.width >> f.height) || code || f.width <= 0 || f.height <= 0)
                p.bad = true;
        } else
            continue;
        if (mat)
            for (auto& x : *mat)
                if (!(row >> x) || !std::isfinite(x)) p.bad = true;
        std::string extra;
        if ((row >> extra) || !p.fields.insert(field).second) p.bad = true;
    }
    std::vector<ClientFrame> result;
    for (auto& [n, p] : pending)
        if (!p.bad && p.fields.size() == 4 + samples.bodies.size()) result.push_back(std::move(p.frame));
    return result;
}

size_t save_client_samples(const ClientSamples& samples, const std::string& events, const fs::path& game,
                           const fs::path& out, const std::string& digest) {
    fs::create_directories(out);
    core::JsonMutDoc json;
    auto d = json.get();
    auto root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_strcpy(d, root, "map_sha256", digest.c_str());
    auto frames = yyjson_mut_obj_add_arr(d, root, "frames");
    std::set<int> missing = samples.frames;
    std::map<std::string, fs::path> files;
    for (auto& f : fs::recursive_directory_iterator(game)) {
        if (f.is_symlink() || !f.is_regular_file() || !f.path().filename().string().starts_with("frame-"))
            continue;
        auto name = f.path().filename().string();
        if (!files.emplace(name, f.path()).second) throw std::runtime_error("ambiguous client screenshot");
    }
    for (auto& f : read_client_frames(samples, events)) {
        auto stem = "frame-" + std::to_string(f.number);
        auto it = files.find(stem + ".bmp");
        if (it == files.end()) continue;
        auto image = Canvas::read_png(it->second);
        if (image.width() != f.width || image.height() != f.height) continue;
        auto path = out / (stem + ".png");
        image.write_png(path);
        auto o = yyjson_mut_arr_add_obj(d, frames);
        yyjson_mut_obj_add_int(d, o, "frame", f.number);
        yyjson_mut_obj_add_strcpy(d, o, "sha256", core::sha256_file(path).c_str());
        yyjson_mut_obj_add_strcpy(d, o, "material", f.material.c_str());
        auto matrix = [&](yyjson_mut_val* parent, const char* key, const core::Mat4d& m) {
            auto arr = yyjson_mut_arr(d);
            for (double value : m)
                yyjson_mut_arr_add_real(d, arr, value);
            yyjson_mut_obj_add(parent, yyjson_mut_strcpy(d, key), arr);
        };
        matrix(o, "view", f.view);
        matrix(o, "projection", f.projection);
        matrix(o, "ball", f.ball);
        auto bodies = yyjson_mut_obj_add_obj(d, o, "bodies");
        for (auto& [name, mat] : f.bodies)
            matrix(bodies, name.c_str(), mat);
        missing.erase(f.number);
    }
    auto absent = yyjson_mut_obj_add_arr(d, root, "missing");
    for (int n : missing)
        yyjson_mut_arr_add_int(d, absent, n);
    core::write_text_atomic(out / "frames.json", json.dump(YYJSON_WRITE_PRETTY));
    return samples.frames.size() - missing.size();
}
} // namespace btk::view
