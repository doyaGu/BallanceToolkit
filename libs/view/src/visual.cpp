#include "btk/view/visual.hpp"
#include "btk/view/client.hpp"
#include "btk/core/embedded_assets.hpp"
#include <fstream>
#include "btk/core/project.hpp"
#include "btk/core/json_util.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace btk::view {
namespace fs = std::filesystem;
namespace {
int difference(const Canvas& a, const Canvas& b, int x, int y) {
    size_t off = 4 * (size_t(y) * a.width() + x);
    int diff = 0;
    for (int k = 0; k < 3; ++k)
        diff = std::max(diff, std::abs(int(a.pixels()[off + k]) - b.pixels()[off + k]));
    return diff;
}
core::Mat4d matrix(yyjson_val* a) {
    if (yyjson_arr_size(a) != 16) throw std::invalid_argument("expected 4x4 capture matrix");
    core::Mat4d result{};
    for (size_t i = 0; i < 16; ++i) {
        auto v = yyjson_arr_get(a, i);
        if (!yyjson_is_num(v) || !std::isfinite(yyjson_get_num(v)))
            throw std::invalid_argument("bad matrix");
        result[i] = yyjson_get_num(v);
    }
    return result;
}
struct Capture {
    std::string digest;
    std::map<int, ClientFrame> frames;
    std::map<int, std::string> hashes;
};
int integer(yyjson_val* v) {
    if (!yyjson_is_int(v) || yyjson_get_sint(v) < 0 || yyjson_get_sint(v) > 2147483647)
        throw std::invalid_argument("expected nonnegative integer");
    return static_cast<int>(yyjson_get_sint(v));
}
Capture load(const fs::path& path) {
    auto doc = core::JsonDoc::parse_file(path / "frames.json");
    Capture c;
    c.digest = core::json_str(doc.root(), "map_sha256").value();
    auto missing = yyjson_obj_get(doc.root(), "missing");
    if (!yyjson_is_arr(missing) || yyjson_arr_size(missing))
        throw std::invalid_argument("incomplete capture");
    size_t i, n;
    yyjson_val* item;
    yyjson_arr_foreach(yyjson_obj_get(doc.root(), "frames"), i, n, item) {
        ClientFrame f;
        f.number = integer(yyjson_obj_get(item, "frame"));
        f.material = core::json_str(item, "material").value();
        f.view = matrix(yyjson_obj_get(item, "view"));
        f.projection = matrix(yyjson_obj_get(item, "projection"));
        f.ball = matrix(yyjson_obj_get(item, "ball"));
        size_t j, m;
        yyjson_val *k, *v;
        yyjson_obj_foreach(yyjson_obj_get(item, "bodies"), j, m, k, v)
            f.bodies.emplace(yyjson_get_str(k), matrix(v));
        c.hashes[f.number] = core::json_str(item, "sha256").value();
        if (!c.frames.emplace(f.number, f).second) throw std::invalid_argument("duplicate render frame");
    }
    if (c.frames.empty()) throw std::invalid_argument("empty capture");
    return c;
}
void embed_png(std::string& page, const fs::path& file) {
    static constexpr char alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::ifstream in(file, std::ios::binary);
    if (!in) throw std::runtime_error("cannot open " + file.string());
    page += R"(<img src="data:image/png;base64,)";
    unsigned char data[3];
    while (in.read(reinterpret_cast<char*>(data), 3) || in.gcount()) {
        const auto n = in.gcount();
        const unsigned bits =
            (unsigned(data[0]) << 16) | (n > 1 ? unsigned(data[1]) << 8 : 0) | (n > 2 ? data[2] : 0);
        page += alphabet[bits >> 18];
        page += alphabet[(bits >> 12) & 63];
        page += n > 1 ? alphabet[(bits >> 6) & 63] : '=';
        page += n > 2 ? alphabet[bits & 63] : '=';
    }
    if (!in.eof()) throw std::runtime_error("cannot read " + file.string());
    page += R"(">)";
}
struct Screen {
    double x, y, r;
};
Screen project(const ClientFrame& f, core::Vec3d point, int w, int h) {
    auto eye = place_point(f.view, point);
    auto& m = f.projection;
    auto clip = place_point(m, eye);
    double depth = eye.x * m[3] + eye.y * m[7] + eye.z * m[11] + m[15];
    if (!(depth > 0) || clip.z < 0 || clip.z > depth) return {-1, -1, 0};
    return {w * (1 + clip.x / depth) * .5, h * (1 - clip.y / depth) * .5, std::abs(m[0]) * w / depth};
}
core::Vec3d center(const core::Mat4d& m) { return {m[12], m[13], m[14]}; }
} // namespace

void write_tas_editor(const fs::path& capture, const fs::path& html, const std::string& movie) {
    if (fs::exists(html) || html.extension() != ".html")
        throw std::invalid_argument("TAS editor requires a new .html file");
    const auto frames = load(capture);
    auto doc = core::JsonDoc::parse(movie);
    if (core::json_str(doc.root(), "map_sha256") != frames.digest ||
        core::json_int(doc.root(), "first").value_or(-1) > frames.frames.begin()->first ||
        core::json_int(doc.root(), "last").value_or(-1) < frames.frames.rbegin()->first)
        throw std::invalid_argument("TAS movie and screenshots differ");
    auto page = core::load_asset_text("web/tas.html").value();
    for (const auto& [frame, hash] : frames.hashes) {
        auto path = capture / ("frame-" + std::to_string(frame) + ".png");
        if (core::sha256_file(path) != hash) throw std::invalid_argument("TAS screenshot digest mismatch");
        page += "<template data-frame=\"" + std::to_string(frame) + "\">";
        embed_png(page, path);
        page += "</template>";
    }
    page += R"(<script id="movie" type="application/json">)";
    for (char ch : movie) {
        if (ch == '<') page += "\\u003c";
        else page += ch;
    }
    page += "</script>";
    core::write_text_atomic(html, page);
}

double changed_fraction(const Canvas& a, const Canvas& b, const Region& r) {
    if (a.width() != b.width() || a.height() != b.height() || r.x < 0 || r.y < 0 || r.w <= 0 || r.h <= 0 ||
        r.w > a.width() - r.x || r.h > a.height() - r.y)
        throw std::invalid_argument("invalid visual region");
    size_t changed = 0;
    for (int y = r.y; y < r.y + r.h; ++y)
        for (int x = r.x; x < r.x + r.w; ++x)
            if (difference(a, b, x, y) > 40) ++changed;
    return double(changed) / (double(r.w) * r.h);
}

// Rasterize reference surfaces into an object ID buffer. Only count interior
// pixels, so subpixel camera jitter along a silhouette cannot dominate a thin part.
std::vector<ModelDelta> model_pixels(const Canvas& a, const Canvas& b, const ClientFrame& camera,
                                     const std::vector<extract::SceneObject>& scene) {
    const int w = a.width(), h = a.height();
    if (w != b.width() || h != b.height() || size_t(w) * h > 32000000)
        throw std::invalid_argument("invalid model viewport");
    std::vector<float> depth(size_t(w) * h, 2.f);
    std::vector<int> ids(depth.size(), -1);
    std::vector<ModelDelta> result;
    for (auto& obj : scene) {
        if (!obj.visible || obj.packed.empty()) continue;
        int index = int(result.size());
        result.push_back({obj.name});
        auto& xyz = obj.packed.positions;
        for (size_t i = 0; i + 8 < xyz.size(); i += 9) {
            core::Vec3d p[3];
            bool valid = true;
            for (int k = 0; k < 3; ++k) {
                auto v = xyz.data() + i + 3 * k;
                auto eye = core::place_point(camera.view, {v[0], v[1], v[2]});
                auto& m = camera.projection;
                auto clip = place_point(m, eye);
                double t = eye.x * m[3] + eye.y * m[7] + eye.z * m[11] + m[15];
                if (!(t > 0 && clip.z >= 0 && clip.z <= t)) {
                    valid = false;
                    break;
                }
                p[k] = {w * (1 + clip.x / t) * .5, h * (1 - clip.y / t) * .5, clip.z / t};
                if (!(v_len(p[k]) < 1e8)) {
                    valid = false;
                    break;
                }
            }
            if (!valid) continue;
            auto [u, v, q] = p;
            int left = std::max(0, int(std::min({u.x, v.x, q.x}))),
                right = std::min(w - 1, int(std::max({u.x, v.x, q.x})));
            int top = std::max(0, int(std::min({u.y, v.y, q.y}))),
                bottom = std::min(h - 1, int(std::max({u.y, v.y, q.y})));
            auto edge = [](auto p, auto q, double x, double y) {
                return (q.x - p.x) * (y - p.y) - (q.y - p.y) * (x - p.x);
            };
            double area = edge(u, v, q.x, q.y);
            if (std::abs(area) < 1e-6) continue;
            for (int y = top; y <= bottom; ++y)
                for (int x = left; x <= right; ++x) {
                    double l = edge(v, q, x + .5, y + .5) / area, r = edge(q, u, x + .5, y + .5) / area;
                    if (l < 0 || r < 0 || l + r > 1) continue;
                    float z = float(l * u.z + r * v.z + (1 - l - r) * q.z);
                    auto at = size_t(y) * w + x;
                    if (z < depth[at]) {
                        depth[at] = z;
                        ids[at] = index;
                    }
                }
        }
    }
    auto player = project(camera, center(camera.ball), w, h);
    for (int y = 1; y < h - 1; ++y)
        for (int x = 1; x < w - 1; ++x) {
            size_t i = size_t(y) * w + x;
            int id = ids[i];
            if (id < 0 || ids[i - 1] != id || ids[i + 1] != id || ids[i - w] != id || ids[i + w] != id)
                continue;
            if (std::hypot(x - player.x, y - player.y) < player.r * 2) continue;
            ++result[id].visible;
            if (difference(a, b, x, y) > 40) ++result[id].changed;
        }
    std::erase_if(result, [](const auto& d) { return d.visible < 48; });
    return result;
}

VisualResult compare_captures(const fs::path& reference, const fs::path& current,
                              const std::optional<fs::path>& regions, const std::optional<fs::path>& out,
                              const std::optional<fs::path>& html, const ModelBaseline* models) {
    if (html && (!out || fs::exists(*html) || html->extension() != ".html"))
        throw std::invalid_argument("visual HTML needs --out and an unused .html file");
    if (fs::equivalent(reference, current)) throw std::invalid_argument("expected two distinct captures");
    auto base = load(reference), test = load(current);
    if (models && base.digest != models->digest)
        throw std::invalid_argument("model baseline differs from reference capture");
    if (base.frames.size() != test.frames.size()) throw std::invalid_argument("different sample counts");
    std::map<int, std::vector<Region>> extra;
    if (regions) {
        auto list = core::JsonDoc::parse_file(*regions);
        if (!yyjson_arr_size(list.root())) throw std::invalid_argument("expected visual regions");
        size_t i, n;
        yyjson_val* v;
        yyjson_arr_foreach(list.root(), i, n, v) {
            int f = integer(yyjson_obj_get(v, "frame"));
            auto rect = yyjson_obj_get(v, "rect");
            auto limit = core::json_num(v, "limit").value();
            if (!base.frames.contains(f) || yyjson_arr_size(rect) != 4 || !(limit >= 0 && limit <= 1))
                throw std::invalid_argument("invalid region specification");
            auto coord = [&](int k) { return integer(yyjson_arr_get(rect, k)); };
            extra[f].push_back({std::string(core::json_str(v, "name").value()), coord(0), coord(1),
                                coord(2), coord(3), limit});
        }
    }
    core::JsonMutDoc json;
    auto d = json.get();
    auto root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_strcpy(d, root, "reference_map", base.digest.c_str());
    yyjson_mut_obj_add_strcpy(d, root, "candidate_map", test.digest.c_str());
    auto samples = yyjson_mut_obj_add_arr(d, root, "frames");
    std::string overall = "passed";
    if (out) fs::create_directories(*out);
    for (auto& [n, f] : base.frames) {
        if (!test.frames.contains(n)) throw std::invalid_argument("different render frames");
        auto& g = test.frames.at(n);
        auto name = "frame-" + std::to_string(n) + ".png";
        if (core::sha256_file(reference / name) != base.hashes.at(n) ||
            core::sha256_file(current / name) != test.hashes.at(n))
            throw std::invalid_argument("image digest mismatch at " + name);
        auto a = Canvas::read_png(reference / name), b = Canvas::read_png(current / name);
        int w = a.width(), h = a.height();
        auto o = yyjson_mut_arr_add_obj(d, samples);
        yyjson_mut_obj_add_int(d, o, "frame", n);
        auto u = project(f, center(f.ball), w, h), v = project(g, center(g.ball), w, h);
        auto anchor = project(g, center(f.ball), w, h);
        double drift = std::hypot(u.x - anchor.x, u.y - anchor.y);
        // Rotation about the player can leave its center unchanged.
        for (auto offset : {core::Vec3d{5, 0, 0}, core::Vec3d{0, 5, 0}, core::Vec3d{0, 0, 5}}) {
            auto p = v_add(center(f.ball), offset);
            auto from = project(f, p, w, h), to = project(g, p, w, h);
            drift = std::max(drift, std::hypot(from.x - to.x, from.y - to.y));
        }
        yyjson_mut_obj_add_real(d, o, "camera_drift_px", drift);
        bool aligned = f.material == g.material && drift <= 5 && std::hypot(u.x - v.x, u.y - v.y) <= 5 &&
                       std::abs(u.r - v.r) <= 3 && u.r >= 2 && u.r < w * .5 && u.x >= u.r &&
                       u.x < w - u.r && u.y >= u.r && u.y < h - u.r;
        std::vector<Region> checks = {{"scene", 0, 0, w, h, .10}};
        if (aligned) {
            int x = int(u.x), y = int(u.y), r = int(u.r);
            checks.push_back({"player", x - r, y - r, 2 * r, 2 * r, .28});
            if (y + 2 * r < h)
                checks.push_back({"shadow_band", x - r, y + r / 2, 2 * r, r, .20});
            else
                aligned = false;
        }
        for (auto& r : extra[n])
            checks.push_back(r);
        auto flat = [](const Canvas& canvas) {
            int low = 255, high = 0;
            for (size_t i = 0; i < canvas.pixels().size(); i += 4) {
                int value = (canvas.pixels()[i] + canvas.pixels()[i + 1] + canvas.pixels()[i + 2]) / 3;
                low = std::min(low, value);
                high = std::max(high, value);
                if (high - low > 5) return false;
            }
            return true;
        };
        if (flat(a)) throw std::invalid_argument("empty reference image");
        bool fail = flat(b);
        auto bodies = yyjson_mut_obj_add_arr(d, o, "bodies");
        if (f.bodies.size() != g.bodies.size()) throw std::invalid_argument("different body sets");
        for (auto& [id, m] : f.bodies) {
            auto& after = g.bodies.at(id);
            auto body = yyjson_mut_arr_add_obj(d, bodies);
            yyjson_mut_obj_add_strcpy(d, body, "name", id.c_str());
            double delta = v_dist(center(m), center(after));
            yyjson_mut_obj_add_real(d, body, "displacement", delta);
            double axis = 0;
            for (int j : {0, 4, 8})
                axis = std::max(axis, v_dist(core::Vec3d{m[j], m[j + 1], m[j + 2]},
                                             core::Vec3d{after[j], after[j + 1], after[j + 2]}));
            yyjson_mut_obj_add_real(d, body, "axis_delta", axis);
            if (delta > .5 || axis > .35) fail = true;
        }
        auto values = yyjson_mut_obj_add_arr(d, o, "regions");
        for (auto& r : checks) {
            auto item = yyjson_mut_arr_add_obj(d, values);
            double delta = changed_fraction(a, b, r);
            yyjson_mut_obj_add_strcpy(d, item, "name", r.name.c_str());
            yyjson_mut_obj_add_real(d, item, "fraction", delta);
            yyjson_mut_obj_add_real(d, item, "limit", r.limit);
            if (delta > r.limit) fail = true;
        }
        if (out) {
            Canvas heat(w, h);
            for (int y = 0; y < h; ++y)
                for (int x = 0; x < w; ++x) {
                    int diff = difference(a, b, x, y);
                    size_t i = 4 * (size_t(y) * w + x);
                    for (int k = 0; k < 3; ++k)
                        heat.pixels()[i + k] = diff > 40 ? (k == 0 ? 255 : 0) : b.pixels()[i + k] / 3;
                }
            heat.write_png(*out / ("diff-" + name));
        }
        bool review = !aligned;
        if (models) {
            auto deltas =
                aligned && drift <= 1 ? model_pixels(a, b, f, models->scene) : std::vector<ModelDelta>{};
            yyjson_mut_obj_add_uint(d, o, "projected_models", deltas.size());
            auto changes = yyjson_mut_obj_add_arr(d, o, "model_changes");
            if (deltas.empty()) review = true;
            for (auto& item : deltas)
                if (item.changed > .35 * item.visible) {
                    auto entry = yyjson_mut_arr_add_obj(d, changes);
                    yyjson_mut_obj_add_strcpy(d, entry, "object", item.name.c_str());
                    yyjson_mut_obj_add_int(d, entry, "interior_pixels", item.visible);
                    yyjson_mut_obj_add_int(d, entry, "changed_pixels", item.changed);
                    review = true;
                }
        }
        std::string status = !aligned ? "review" : fail ? "failed" : review ? "review" : "passed";
        yyjson_mut_obj_add_strcpy(d, o, "status", status.c_str());
        if (overall == "passed" || status == "failed") overall = status;
    }
    yyjson_mut_obj_add_strcpy(d, root, "status", overall.c_str());
    VisualResult result{overall, json.dump(YYJSON_WRITE_PRETTY)};
    if (out) core::write_text_atomic(*out / "visual.json", result.json);
    if (html) {
        auto page = core::load_asset_text("web/visual.html").value();
        for (const auto& [frame, unused] : base.frames) {
            auto file = "frame-" + std::to_string(frame) + ".png";
            page += "<template>";
            embed_png(page, reference / file);
            embed_png(page, current / file);
            embed_png(page, *out / ("diff-" + file));
            page += "</template>";
        }
        page += R"(<script id="report" type="application/json">)";
        for (char ch : result.json) {
            if (ch == '<')
                page += "\\u003c";
            else
                page += ch;
        }
        page += "</script>";
        core::write_text_atomic(*html, page);
    }
    return result;
}
} // namespace btk::view
