#include "btk/verify/shadow_render.hpp"
#include "btk/view/canvas.hpp"
#include "cli_common.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <numbers>
#include <random>
#include <stdexcept>

namespace btk::cli {
namespace {
namespace fs = std::filesystem;
using namespace btk::verify;
using Vec = btk::core::Vec3d;
using Matrix = std::array<double, 16>;
using Canvas = btk::view::Canvas;

std::pair<Matrix, Vec> camera_and_ball(const std::string &json) {
    auto doc = btk::core::JsonDoc::parse(json);
    auto data = yyjson_obj_get(doc.root(), "data");
    std::map<std::string, Matrix> observed;
    size_t i, n;
    yyjson_val *v;
    yyjson_arr_foreach(yyjson_obj_get(data, "observed_entities"), i, n, v) {
        if (!btk::core::json_bool(v, "found").value_or(false))
            continue;
        auto &m = observed[std::string(btk::core::json_str(v, "name").value_or(""))];
        for (size_t k = 0; k < m.size(); ++k)
            m[k] = btk::core::json_num(v, ("m" + std::to_string(k)).c_str()).value();
    }
    const auto &cam = observed.at("InGameCam");
    double best = 1e30;
    Vec ball{};
    for (auto name : {"Ball_Wood", "Ball_Stone", "Ball_Paper"}) {
        if (!observed.contains(name))
            continue;
        const auto &m = observed.at(name);
        double x = m[12] - cam[12], y = m[13] - cam[13], z = m[14] - cam[14];
        double a = x * cam[8] + y * cam[9] + z * cam[10];
        double score =
            a <= 1 ? 1e9 + std::abs(a)
                   : std::hypot(x - a * cam[8], y - a * cam[9], z - a * cam[10]) + 0.05 * std::abs(a - 41.34);
        if (score < best) {
            best = score;
            ball = {m[12], m[13], m[14]};
        }
    }
    if (best == 1e30)
        throw std::runtime_error("No observed ball");
    return {cam, ball};
}

void mask_disc(std::vector<uint8_t> &mask, int w, int h, const Matrix &cam, Vec centre, double radius) {
    int x0 = w, y0 = h, x1 = 0, y1 = 0;
    for (int j = 0; j <= 8; ++j) {
        double a = j * std::numbers::pi / 4;
        auto pt = centre;
        if (j < 8) {
            pt.x += radius * std::cos(a);
            pt.z += radius * std::sin(a);
        }
        auto p = project_world_point(pt, cam, w, h);
        if (!p)
            continue;
        double x = std::clamp((*p)[0], -10., w + 10.), y = std::clamp((*p)[1], -10., h + 10.);
        x0 = std::min(x0, static_cast<int>(std::floor(x)) - 4);
        x1 = std::max(x1, static_cast<int>(std::ceil(x)) + 4);
        y0 = std::min(y0, static_cast<int>(std::floor(y)) - 4);
        y1 = std::max(y1, static_cast<int>(std::ceil(y)) + 4);
    }
    for (int y = std::max(0, y0); y < std::min(h, y1); ++y)
        for (int x = std::max(0, x0); x < std::min(w, x1); ++x)
            mask[static_cast<size_t>(y * w + x)] = 1;
}

std::vector<double> upper_decks(const fs::path &level, const btk::core::Nmo &nmo, Vec ball) {
    std::map<int, std::pair<double, int>> buckets;
    for (const auto &obj : btk::extract::load_scene(level, nmo, false)) {
        if (!obj.visible || std::find(obj.groups.begin(), obj.groups.end(), "Shadow") == obj.groups.end())
            continue;
        auto &positions = obj.packed.positions;
        for (size_t i = 0; i + 8 < positions.size(); i += 9) {
            const auto *p = positions.data() + i;
            if (std::max({p[0], p[3], p[6]}) < ball.x - 3.5 || std::min({p[0], p[3], p[6]}) > ball.x + 3.5 ||
                std::max({p[2], p[5], p[8]}) < ball.z - 3.5 || std::min({p[2], p[5], p[8]}) > ball.z + 3.5)
                continue;
            double y = (p[1] + p[4] + p[7]) / 3.;
            if (y < ball.y + 2.5 || y > ball.y + 20)
                continue;
            double a = p[3] - p[0], b = p[4] - p[1], c = p[5] - p[2], d = p[6] - p[0], e = p[7] - p[1],
                   f = p[8] - p[2];
            double ny = c * d - a * f;
            if (ny <= 0.5 * std::hypot(b * f - c * e, ny, a * e - b * d))
                continue;
            auto &bucket = buckets[static_cast<int>(std::nearbyint(y * 2))];
            bucket.first += y;
            ++bucket.second;
        }
    }
    std::vector<double> heights;
    for (auto &[_, v] : buckets)
        heights.push_back(v.first / v.second);
    return heights;
}
} // namespace

int shadow_check_render(const ParsedArgs &args, const fs::path &level, const fs::path &game) {
    auto nmo = resolve_nmo(args);
    int frame = args.get_int("--frame", 400);
    auto work = fs::temp_directory_path() / ("btk-shadows-" + std::to_string(std::random_device{}()));
    if (!fs::create_directory(work))
        throw std::runtime_error("cannot create shadow workspace");
    struct Cleanup {
        fs::path path;
        ~Cleanup() {
            std::error_code ec;
            fs::remove_all(path, ec);
        }
    } cleanup{work};
    auto compare = args.get("--compare-old");
    auto run = [&](const fs::path &source, bool disabled, std::string tag) {
        auto off = work / (tag + ".nmo");
        auto groups = nmo.groups(source);
        std::vector<std::string> cmd{"group", "remove", "--name", "Shadow"};
        for (const auto &m : groups["Shadow"])
            cmd.push_back(std::to_string(m.id));
        if (cmd.size() == 4)
            fs::copy_file(source, off);
        else {
            cmd.insert(cmd.end(), {source.string(), "-o", off.string()});
            nmo.run(cmd);
        }
        std::string observations;
        auto a = Canvas::read_png(render_headless_shot(disabled ? off : source, nmo, game, work / "a.png",
                                                       frame, 1, &observations));
        auto b = Canvas::read_png(render_headless_shot(off, nmo, game, work / "b.png", frame));
        auto [cam, ball] = camera_and_ball(observations);
        int w = a.width(), h = a.height();
        if (w != b.width() || h != b.height())
            throw std::runtime_error("shadow image size mismatch");
        size_t size = static_cast<size_t>(w) * h;
        std::vector<uint8_t> low(size), high(size), rgb(3 * size), blank(3 * size);
        mask_disc(low, w, h, cam, {ball.x, ball.y - 2, ball.z}, 3.2);
        auto heights = args.has_value("--upper-y") ? std::vector<double>{args.get_double("--upper-y", 0)}
                                                   : upper_decks(source, nmo, ball);
        for (double y : heights)
            mask_disc(high, w, h, cam, {ball.x, y, ball.z}, 3.5);
        for (size_t i = 0; i < size; ++i)
            for (size_t j = 0; j < 3; ++j) {
                rgb[3 * i + j] = a.pixels()[4 * i + j];
                blank[3 * i + j] = b.pixels()[4 * i + j];
            }
        if (auto dest = args.get("--diff-out")) {
            fs::path path = *dest;
            if (compare)
                path /= "shadow_" + tag + "_diff.png";
            if (path.extension() != ".png")
                throw std::invalid_argument("expected PNG diff path");
            if (path.has_parent_path())
                fs::create_directories(path.parent_path());
            Canvas sheet(w * 3, h);
            sheet.blit(a, 0, 0);
            sheet.blit(b, w, 0);
            for (size_t i = 0; i < size; ++i) {
                for (size_t j = 0; j < 3; ++j)
                    sheet.pixels()[4 * ((i / w) * 3 * w + 2 * w + i % w) + j] =
                        static_cast<uint8_t>(std::min(255, 4 * std::abs(rgb[3 * i + j] - blank[3 * i + j])));
            }
            sheet.write_png(path);
        }
        return evaluate_shadow_differential(rgb, blank, low, high);
    };
    auto result = run(level, args.has_flag("--disable-shadows") && !compare, "new");
    if (!compare) {
        std::cout << result.to_json(true) << "\n";
        return result.status == "passed" ? 0 : 1;
    }
    auto old = run(*compare, false, "old");
    auto off = run(level, true, "disabled");
    bool passed = old.bleed_detected && result.status == "passed" && !off.active_shadow_ok;
    btk::core::JsonMutDoc doc;
    auto d = doc.get();
    auto root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_str(d, root, "status", passed ? "passed" : "failed");
    yyjson_mut_obj_add_bool(d, root, "old_bleed_caught", old.bleed_detected);
    yyjson_mut_obj_add_bool(d, root, "new_clean_passed", result.status == "passed");
    yyjson_mut_obj_add_bool(d, root, "shadow_off_caught", !off.active_shadow_ok);
    auto add = [&](const char *key, const auto &r) {
        auto value = btk::core::JsonDoc::parse(r.to_json());
        yyjson_mut_obj_add_val(d, root, key, yyjson_val_mut_copy(d, value.root()));
    };
    add("old", old);
    add("new", result);
    add("shadow_disabled", off);
    std::cout << doc.dump(YYJSON_WRITE_PRETTY) << "\n";
    return passed ? 0 : 1;
}
} // namespace btk::cli
