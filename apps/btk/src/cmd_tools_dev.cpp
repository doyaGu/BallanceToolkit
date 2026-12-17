#include "btk/core/process.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/elements.hpp"
#include "btk/extract/release.hpp"
#include "btk/runtime/control.hpp"
#include "btk/runtime/harness.hpp"
#include "cli_common.hpp"

#include "btk/core/config.hpp"
#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/jsonlines.hpp"
#include "btk/core/libnmo_locator.hpp"
#include "btk/core/version.hpp"
#include "btk/extract/scene.hpp"
#include "btk/route/analysis.hpp"
#include "btk/route/layout.hpp"
#include "btk/route/specs.hpp"
#include "btk/verify/suites.hpp"
#include "btk/view/diagnostic_export.hpp"
#include "btk/view/web3d.hpp"

#include <httplib.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <optional>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace btk::cli {

namespace {

std::atomic<bool> g_stop_dev{false};

void handle_sigint(int) {
    g_stop_dev.store(true);
}

constexpr double kMarkerRise = 1.0;
constexpr std::size_t kPieceTextLimit = 4000;
constexpr double kDefaultFrameMs = 1000.0 / 60.0;

double round2(double v) noexcept {
    double r = std::round(v * 100.0) / 100.0;
    return (r == 0.0) ? 0.0 : r;
}

double round1(double v) noexcept {
    double r = std::round(v * 10.0) / 10.0;
    return (r == 0.0) ? 0.0 : r;
}

std::string format_clock(int frames) {
    if (frames < 0) frames = 0;
    const double seconds = static_cast<double>(frames) * kDefaultFrameMs / 1000.0;
    const int mins = static_cast<int>(seconds / 60.0);
    const double rem = seconds - static_cast<double>(mins) * 60.0;
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%d:%04.1f", mins, rem);
    return std::string(buf);
}

struct PieceMarker {
    int n = 0;
    std::string pointer;
    std::string label;
    int line = 0;
    std::string kind;
    int sector = 1;
    std::array<double, 3> at{0.0, kMarkerRise, 0.0};
    std::string json;
    bool warned = false;
    btk::core::Vec3d entry_pos{};
    btk::core::Vec3d end_pos{};
};

struct WarningItem {
    std::string message;
    std::optional<std::string> pointer;
    std::optional<int> n;
    std::optional<int> line;
};

struct ErrorPlace {
    std::optional<std::string> pointer;
    std::optional<int> line;
    std::optional<int> n;
};

std::string infer_piece_kind(yyjson_val* pc) {
    if (!pc || !yyjson_is_obj(pc)) return "piece";
    if (yyjson_obj_get(pc, "area") != nullptr) return "area";
    try {
        if (auto pk = btk::route::PieceCatalog::instance().piece_kind(pc);
            pk.has_value() && !pk->empty()) {
            return *pk;
        }
    } catch (...) {
    }
    if (auto k = btk::core::json_str(pc, "kind"); k.has_value() && !k->empty()) {
        return std::string(*k);
    }
    static constexpr std::array<const char*, 21> kFallbackKeys = {
        "use", "gap", "strip", "arc", "slope", "stair", "bridge", "end",
        "curve", "wave", "weave", "eased_turn", "floor_polygon", "resource",
        "road", "turn", "rail", "room", "area", "module", "trafo",
    };
    for (const char* key : kFallbackKeys) {
        if (yyjson_obj_get(pc, key) != nullptr) return key;
    }
    if (auto t = btk::core::json_str(pc, "type"); t.has_value() && !t->empty()) {
        return std::string(*t);
    }
    if (auto nm = btk::core::json_str(pc, "name"); nm.has_value() && !nm->empty()) {
        return std::string(*nm);
    }
    return "piece";
}

std::string pretty_piece_json(yyjson_val* pc) {
    if (!pc) return {};
    std::size_t len = 0;
    char* raw = yyjson_val_write(pc, YYJSON_WRITE_PRETTY, &len);
    if (!raw) return {};
    std::string out(raw, std::min(len, kPieceTextLimit));
    std::free(raw);
    return out;
}

std::vector<PieceMarker> collect_piece_markers(const std::filesystem::path& route_path) {
    std::vector<PieceMarker> out;
    try {
        std::string text = read_text_file(route_path);
        auto line_map = btk::core::json_pointer_lines(text);
        auto doc = btk::core::JsonDoc::parse(text);
        yyjson_val* root = doc.root();
        yyjson_val* sectors = yyjson_is_obj(root) ? yyjson_obj_get(root, "sectors") : nullptr;
        if (!yyjson_is_arr(sectors)) return out;

        struct LayoutPartSpan {
            btk::core::Vec3d entry{};
            btk::core::Vec3d end{};
            std::string what;
        };
        std::map<std::string, LayoutPartSpan> parts_by_ptr;
        std::vector<std::array<double, 2>> track_points;
        try {
            std::optional<btk::route::RouteLayout> layout_opt;
            try {
                layout_opt = btk::route::layout_route(root);
            } catch (...) {
                try {
                    const std::string exp_text = btk::route::expand_route_templates(root);
                    auto exp_doc = btk::core::JsonDoc::parse(exp_text);
                    layout_opt = btk::route::layout_route(exp_doc.root());
                } catch (...) {
                }
            }
            if (layout_opt.has_value()) {
                track_points = layout_opt->points;
                for (const auto& part : layout_opt->parts) {
                    if (part.pointer.empty()) continue;
                    btk::core::Vec3d entry_p = part.end_pos.value_or(btk::core::Vec3d{});
                    btk::core::Vec3d end_p = part.end_pos.value_or(btk::core::Vec3d{});
                    if (!part.entity_id.empty()) {
                        if (auto eit = layout_opt->entry_poses.find(part.entity_id);
                            eit != layout_opt->entry_poses.end()) {
                            entry_p = eit->second.position;
                        }
                        if (auto xit = layout_opt->exit_poses.find(part.entity_id);
                            xit != layout_opt->exit_poses.end()) {
                            end_p = xit->second.position;
                        }
                    }
                    parts_by_ptr[part.pointer] = LayoutPartSpan{entry_p, end_p, part.what};
                }
            }
        } catch (...) {
        }

        std::size_t si = 0, sm = 0;
        yyjson_val* sec = nullptr;
        yyjson_arr_foreach(sectors, si, sm, sec) {
            yyjson_val* pieces = nullptr;
            std::string ptr_prefix = "/sectors/" + std::to_string(si) + "/";
            if (yyjson_is_arr(sec)) {
                pieces = sec;
            } else if (yyjson_is_obj(sec)) {
                pieces = yyjson_obj_get(sec, "pieces");
                ptr_prefix += "pieces/";
            }
            if (!yyjson_is_arr(pieces)) continue;

            std::size_t pi = 0, pm_idx = 0;
            yyjson_val* pc = nullptr;
            yyjson_arr_foreach(pieces, pi, pm_idx, pc) {
                if (!yyjson_is_obj(pc)) continue;
                std::string ptr = ptr_prefix + std::to_string(pi);
                PieceMarker m;
                m.n = static_cast<int>(out.size()) + 1;
                m.pointer = ptr;
                m.sector = static_cast<int>(si) + 1;
                if (auto it = line_map.find(ptr); it != line_map.end()) m.line = it->second;
                m.kind = infer_piece_kind(pc);
                std::string name(btk::core::json_str(pc, "name").value_or(""));
                m.label = name.empty() ? m.kind : (name + " (" + m.kind + ")");
                m.json = pretty_piece_json(pc);

                if (auto pit = parts_by_ptr.find(ptr); pit != parts_by_ptr.end()) {
                    const auto& span = pit->second;
                    m.entry_pos = span.entry;
                    m.end_pos = span.end;
                    const double query_x = 0.5 * (span.entry.x + span.end.x);
                    const double query_z = 0.5 * (span.entry.z + span.end.z);
                    double mx = query_x;
                    double mz = query_z;
                    if (!track_points.empty()) {
                        double best_d2 = 1e30;
                        for (const auto& tp : track_points) {
                            const double dx = tp[0] - query_x;
                            const double dz = tp[1] - query_z;
                            const double d2 = dx * dx + dz * dz;
                            if (d2 < best_d2) {
                                best_d2 = d2;
                                mx = tp[0];
                                mz = tp[1];
                            }
                        }
                    }
                    const double my = std::max(span.entry.y, span.end.y) + kMarkerRise;
                    m.at = {round2(mx), round2(my), round2(mz)};
                } else {
                    yyjson_val* pos_v = yyjson_obj_get(pc, "at");
                    if (!pos_v) pos_v = yyjson_obj_get(pc, "position");
                    if (pos_v && yyjson_is_arr(pos_v) && yyjson_arr_size(pos_v) >= 3 &&
                        yyjson_is_num(yyjson_arr_get(pos_v, 0)) &&
                        yyjson_is_num(yyjson_arr_get(pos_v, 1)) &&
                        yyjson_is_num(yyjson_arr_get(pos_v, 2))) {
                        const double x = yyjson_get_num(yyjson_arr_get(pos_v, 0));
                        const double y = yyjson_get_num(yyjson_arr_get(pos_v, 1));
                        const double z = yyjson_get_num(yyjson_arr_get(pos_v, 2));
                        m.entry_pos = {x, y, z};
                        m.end_pos = {x, y, z};
                        m.at = {round2(x), round2(y + kMarkerRise), round2(z)};
                    }
                }
                out.push_back(std::move(m));
            }
        }
    } catch (...) {
    }
    return out;
}

ErrorPlace compute_error_place(
    const std::string& message,
    const std::string& route_text,
    const std::vector<PieceMarker>& pieces) {
    ErrorPlace place;
    static const std::regex kPtrRe(R"(at (/[^\s\]\)]+))");
    static const std::regex kSyntaxLineRe(R"(line (\d+))");
    static const std::regex kByteOffsetRe(R"(at byte (\d+))");
    std::smatch match;
    if (std::regex_search(message, match, kPtrRe)) {
        std::string ptr = match[1].str();
        while (!ptr.empty() && (ptr.back() == '.' || ptr.back() == ',' || ptr.back() == ':' || ptr.back() == ';')) {
            ptr.pop_back();
        }
        if (!route_text.empty()) {
            try {
                auto lines = btk::core::json_pointer_lines(route_text);
                while (!ptr.empty() && lines.find(ptr) == lines.end()) {
                    const auto slash = ptr.rfind('/');
                    if (slash == std::string::npos) {
                        ptr.clear();
                        break;
                    }
                    ptr.resize(slash);
                }
                if (!ptr.empty()) {
                    place.pointer = ptr;
                    place.line = lines[ptr];
                }
            } catch (...) {
            }
        } else if (!ptr.empty()) {
            place.pointer = ptr;
        }
        if (place.pointer.has_value()) {
            for (const auto& pm : pieces) {
                if (pm.pointer == *place.pointer) {
                    place.n = pm.n;
                    break;
                }
            }
        }
        return place;
    }
    if (std::regex_search(message, match, kSyntaxLineRe)) {
        try {
            place.line = std::stoi(match[1].str());
        } catch (...) {
        }
        return place;
    }
    if (!route_text.empty() && std::regex_search(message, match, kByteOffsetRe)) {
        try {
            const std::size_t off = std::min<std::size_t>(std::stoull(match[1].str()), route_text.size());
            int line = 1;
            for (std::size_t i = 0; i < off; ++i) {
                if (route_text[i] == '\n') ++line;
            }
            place.line = line;
        } catch (...) {
        }
    }
    return place;
}

std::vector<WarningItem> resolve_build_warnings(
    const std::filesystem::path& project_dir,
    const std::vector<std::string>& fallback_warnings,
    const std::string& route_text,
    std::vector<PieceMarker>& pieces) {
    std::vector<WarningItem> out;
    const auto warn_file = project_dir / "build_warnings.json";
    if (std::filesystem::is_regular_file(warn_file)) {
        try {
            auto doc = btk::core::JsonDoc::parse_file(warn_file);
            if (yyjson_is_arr(doc.root())) {
                std::size_t i = 0, m = 0;
                yyjson_val* item = nullptr;
                yyjson_arr_foreach(doc.root(), i, m, item) {
                    if (!yyjson_is_obj(item)) continue;
                    WarningItem w;
                    w.message = std::string(btk::core::json_str(item, "message").value_or(""));
                    if (auto ptr = btk::core::json_str(item, "pointer"); ptr.has_value() && !ptr->empty()) {
                        w.pointer = std::string(*ptr);
                    }
                    out.push_back(std::move(w));
                }
            }
        } catch (...) {
        }
    }
    if (out.empty() && !fallback_warnings.empty()) {
        for (const auto& msg : fallback_warnings) {
            out.push_back(WarningItem{msg, std::nullopt, std::nullopt, std::nullopt});
        }
    }
    std::map<std::string, PieceMarker*> by_ptr;
    for (auto& pm : pieces) {
        by_ptr[pm.pointer] = &pm;
    }
    for (auto& w : out) {
        if (!w.pointer.has_value() && !route_text.empty()) {
            auto ep = compute_error_place(w.message, route_text, pieces);
            if (ep.pointer.has_value()) w.pointer = ep.pointer;
            if (ep.line.has_value()) w.line = ep.line;
        }
        if (w.pointer.has_value()) {
            if (auto it = by_ptr.find(*w.pointer); it != by_ptr.end()) {
                PieceMarker* pm = it->second;
                w.n = pm->n;
                if (pm->line > 0) w.line = pm->line;
                pm->warned = true;
            }
        }
    }
    return out;
}

std::string trial_piece_name(const std::string& pointer) {
    if (pointer.rfind("/sectors/", 0) != 0) return pointer;
    std::vector<std::string> parts;
    std::size_t pos = 1;
    while (pos <= pointer.size()) {
        std::size_t slash = pointer.find('/', pos);
        if (slash == std::string::npos) {
            parts.push_back(pointer.substr(pos));
            break;
        }
        parts.push_back(pointer.substr(pos, slash - pos));
        pos = slash + 1;
    }
    if (parts.size() < 3 || parts[0] != "sectors") return pointer;
    try {
        const int sec1 = std::stoi(parts[1]) + 1;
        const int piece_idx = (parts.size() >= 4 && parts[2] == "pieces")
                                  ? (std::stoi(parts[3]) + 1)
                                  : (std::stoi(parts[2]) + 1);
        return "sector " + std::to_string(sec1) + "'s piece " + std::to_string(piece_idx);
    } catch (...) {
        return pointer;
    }
}

struct TrialBuildResult {
    std::string trial_json;
    std::string path_json;
    std::vector<std::string> lines;
};

TrialBuildResult summarize_trial(
    const btk::verify::PlayRunResult& pr,
    int start_sector,
    double elapsed_s,
    const std::vector<PieceMarker>& pieces) {
    const int first = pr.trace.empty() ? 0 : pr.trace.front().frame;
    const std::optional<int> finish = pr.finished_frame;
    std::vector<int> reached;
    for (int f : pr.checkpoint_frames) {
        if (f >= first && (!finish.has_value() || f <= *finish)) {
            reached.push_back(f);
        }
    }
    std::sort(reached.begin(), reached.end());

    auto sector_at = [&](int frame) -> int {
        auto it = std::upper_bound(reached.begin(), reached.end(), frame);
        return start_sector + static_cast<int>(it - reached.begin());
    };
    auto place_at = [&](int frame) -> std::array<double, 3> {
        if (pr.trace.empty()) return {0.0, 0.0, 0.0};
        auto it = std::upper_bound(
            pr.trace.begin(), pr.trace.end(), frame,
            [](int f, const btk::verify::TraceRow& row) { return f < row.frame; });
        std::size_t idx = (it == pr.trace.begin()) ? 0 : static_cast<std::size_t>((it - pr.trace.begin()) - 1);
        const auto& p = pr.trace[idx].pos;
        return {round2(p.x), round2(p.y), round2(p.z)};
    };
    auto nearest_piece = [&](const std::array<double, 3>& at) -> const PieceMarker* {
        if (pieces.empty()) return nullptr;
        const PieceMarker* best = nullptr;
        double best_dist = 1e30;
        double best_len = 1e30;
        for (const auto& pm : pieces) {
            const btk::core::Vec3d a = pm.entry_pos;
            const btk::core::Vec3d b = pm.end_pos;
            const double vx = b.x - a.x, vy = b.y - a.y, vz = b.z - a.z;
            const double len2 = vx * vx + vy * vy + vz * vz;
            double nx = a.x, ny = a.y, nz = a.z;
            if (len2 > 1e-12) {
                const double t = std::clamp(
                    ((at[0] - a.x) * vx + (at[1] - a.y) * vy + (at[2] - a.z) * vz) / len2,
                    0.0, 1.0);
                nx = a.x + t * vx;
                ny = a.y + t * vy;
                nz = a.z + t * vz;
            } else {
                nx = pm.at[0];
                ny = pm.at[1] - kMarkerRise;
                nz = pm.at[2];
            }
            const double d = round1(std::hypot(at[0] - nx, at[1] - ny, at[2] - nz));
            const double len = std::sqrt(len2);
            if (d < best_dist || (d == best_dist && len < best_len)) {
                best_dist = d;
                best_len = len;
                best = &pm;
            }
        }
        return best;
    };

    auto add_piece_obj = [&](yyjson_mut_doc* d, yyjson_mut_val* item, const PieceMarker* pm) {
        if (!pm) return;
        yyjson_mut_val* po = yyjson_mut_obj(d);
        yyjson_mut_obj_add_strcpy(d, po, "pointer", pm->pointer.c_str());
        yyjson_mut_obj_add_strcpy(d, po, "kind", pm->kind.c_str());
        const std::string nm = trial_piece_name(pm->pointer);
        yyjson_mut_obj_add_strcpy(d, po, "name", nm.c_str());
        yyjson_mut_obj_add_val(d, item, "piece", po);
    };

    btk::core::JsonMutDoc tdoc;
    yyjson_mut_doc* d = tdoc.get();
    yyjson_mut_val* root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);

    const bool finished = finish.has_value();
    const int last_frame = finished ? *finish : (pr.trace.empty() ? 0 : pr.trace.back().frame);
    const std::string time_str = finished ? format_clock(*finish - first) : std::string{};
    const double secs = round1(elapsed_s);

    yyjson_mut_obj_add_bool(d, root, "finished", finished);
    yyjson_mut_obj_add_int(d, root, "sector", start_sector);
    if (finished) yyjson_mut_obj_add_strcpy(d, root, "time", time_str.c_str());
    else yyjson_mut_obj_add_null(d, root, "time");
    yyjson_mut_obj_add_int(d, root, "frames", std::max(0, last_frame - first));
    yyjson_mut_obj_add_real(d, root, "seconds", secs);
    yyjson_mut_obj_add_strcpy(d, root, "ball", pr.finish_ball.c_str());

    std::vector<int> ends = reached;
    if (finished) ends.push_back(*finish);
    yyjson_mut_val* sarr = yyjson_mut_arr(d);
    int began = first;
    int sec_num = start_sector;
    std::vector<std::string> out_lines;
    {
        std::ostringstream head;
        head << "trial: ";
        if (finished) {
            head << "finished in " << time_str;
            if (start_sector > 1) head << " from sector " << start_sector;
            if (!pr.finish_ball.empty()) {
                std::string low = pr.finish_ball;
                for (char& c : low) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
                head << " as " << low;
            }
        } else {
            head << "did not finish";
            if (start_sector > 1) head << " from sector " << start_sector;
            if (!pr.falls.empty()) {
                head << " (fell " << (pr.falls.size() == 1 ? "once" : std::to_string(pr.falls.size()) + " times") << ")";
            } else {
                head << " (no balloon)";
            }
        }
        head << " (the run took " << secs << " s)";
        out_lines.push_back(head.str());
    }
    for (int end_f : ends) {
        const int df = std::max(0, end_f - began);
        const std::string stime = format_clock(df);
        yyjson_mut_val* so = yyjson_mut_obj(d);
        yyjson_mut_obj_add_int(d, so, "sector", sec_num);
        yyjson_mut_obj_add_int(d, so, "frames", df);
        yyjson_mut_obj_add_strcpy(d, so, "time", stime.c_str());
        yyjson_mut_arr_append(sarr, so);
        out_lines.push_back("  sector " + std::to_string(sec_num) + "  " + stime);
        began = end_f;
        ++sec_num;
    }
    yyjson_mut_obj_add_val(d, root, "sectors", sarr);

    yyjson_mut_val* farr = yyjson_mut_arr(d);
    for (int f : pr.falls) {
        const auto at = place_at(f);
        const int fsec = sector_at(f);
        const std::string ftime = format_clock(f - first);
        yyjson_mut_val* fo = yyjson_mut_obj(d);
        yyjson_mut_obj_add_int(d, fo, "frame", f);
        yyjson_mut_obj_add_strcpy(d, fo, "time", ftime.c_str());
        yyjson_mut_val* aa = yyjson_mut_arr(d);
        for (double v : at) yyjson_mut_arr_add_real(d, aa, v);
        yyjson_mut_obj_add_val(d, fo, "at", aa);
        yyjson_mut_obj_add_int(d, fo, "sector", fsec);
        const PieceMarker* pm = nearest_piece(at);
        add_piece_obj(d, fo, pm);
        yyjson_mut_arr_append(farr, fo);
        out_lines.push_back(
            "  fell at " + ftime + " in sector " + std::to_string(fsec) +
            (pm ? (", near " + trial_piece_name(pm->pointer) + " (" + pm->kind + ")") : ""));
    }
    yyjson_mut_obj_add_val(d, root, "falls", farr);

    yyjson_mut_val* starr = yyjson_mut_arr(d);
    for (const auto& st : pr.stalls) {
        const auto at = std::array<double, 3>{round2(st.where.x), round2(st.where.y), round2(st.where.z)};
        const double st_sec = round1(static_cast<double>(st.end_frame - st.start_frame) * kDefaultFrameMs / 1000.0);
        const std::string st_time = format_clock(st.start_frame - first);
        const int ssec = sector_at(st.start_frame);
        yyjson_mut_val* sto = yyjson_mut_obj(d);
        yyjson_mut_obj_add_int(d, sto, "frame", st.start_frame);
        yyjson_mut_obj_add_strcpy(d, sto, "time", st_time.c_str());
        yyjson_mut_obj_add_real(d, sto, "seconds", st_sec);
        yyjson_mut_val* aa = yyjson_mut_arr(d);
        for (double v : at) yyjson_mut_arr_add_real(d, aa, v);
        yyjson_mut_obj_add_val(d, sto, "at", aa);
        yyjson_mut_obj_add_str(d, sto, "waits", "");
        yyjson_mut_obj_add_int(d, sto, "sector", ssec);
        const PieceMarker* pm = nearest_piece(at);
        add_piece_obj(d, sto, pm);
        yyjson_mut_arr_append(starr, sto);
        std::ostringstream sl;
        sl << "  stood still " << st_sec << " s at " << st_time;
        if (pm) sl << ", near " << trial_piece_name(pm->pointer) << " (" << pm->kind << ")";
        out_lines.push_back(sl.str());
    }
    yyjson_mut_obj_add_val(d, root, "stalls", starr);

    yyjson_mut_val* marr = yyjson_mut_arr(d);
    for (const auto& r : pr.missed_rewards) {
        yyjson_mut_val* mo = yyjson_mut_obj(d);
        yyjson_mut_obj_add_strcpy(d, mo, "name", r.c_str());
        yyjson_mut_val* aa = yyjson_mut_arr(d);
        yyjson_mut_arr_add_real(d, aa, 0.0);
        yyjson_mut_arr_add_real(d, aa, 0.0);
        yyjson_mut_arr_add_real(d, aa, 0.0);
        yyjson_mut_obj_add_val(d, mo, "at", aa);
        yyjson_mut_obj_add_real(d, mo, "near", 0.0);
        yyjson_mut_arr_append(marr, mo);
    }
    yyjson_mut_obj_add_val(d, root, "missed", marr);

    btk::core::JsonMutDoc pdoc;
    yyjson_mut_doc* pd = pdoc.get();
    yyjson_mut_val* proot = yyjson_mut_obj(pd);
    yyjson_mut_doc_set_root(pd, proot);
    yyjson_mut_val* pts = yyjson_mut_arr(pd);
    yyjson_mut_val* psec = yyjson_mut_arr(pd);
    constexpr std::size_t kPathStep = 2;
    for (std::size_t i = 0; i < pr.trace.size(); ++i) {
        if ((i % kPathStep) != 0 && i + 1 != pr.trace.size()) continue;
        const auto& row = pr.trace[i];
        yyjson_mut_val* pt = yyjson_mut_arr(pd);
        yyjson_mut_arr_add_real(pd, pt, round2(row.pos.x));
        yyjson_mut_arr_add_real(pd, pt, round2(row.pos.y));
        yyjson_mut_arr_add_real(pd, pt, round2(row.pos.z));
        yyjson_mut_arr_append(pts, pt);
        yyjson_mut_arr_add_int(pd, psec, sector_at(row.frame));
    }
    yyjson_mut_obj_add_val(pd, proot, "points", pts);
    yyjson_mut_obj_add_val(pd, proot, "sectors", psec);

    return TrialBuildResult{tdoc.dump(false), pdoc.dump(false), std::move(out_lines)};
}

} // namespace

int cmd_config(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json", "--project"});

    if (!args.positionals.empty() && args.positionals[0] == "path") {
        const auto user_path = btk::core::user_config_path();
        if (args.has_flag("--json")) {
            btk::core::JsonMutDoc doc;
            yyjson_mut_val* root = yyjson_mut_obj(doc.get());
            yyjson_mut_doc_set_root(doc.get(), root);
            const auto up = user_path.string();
            yyjson_mut_obj_add_strcpy(doc.get(), root, "path", up.c_str());
            yyjson_mut_obj_add_strcpy(doc.get(), root, "user_config", up.c_str());
            std::cout << doc.dump(true) << "\n";
        } else {
            std::cout << user_path.string() << "\n";
        }
        return 0;
    }

    if (!args.positionals.empty() && args.positionals[0] == "set") {
        const std::string key = args.require_positional(1, "key");
        const std::string val = args.require_positional(2, "value");
        if (key != "nmo" && key != "game" && key != "elements") {
            throw std::runtime_error("unknown config key (expected nmo, game, or elements): " + key);
        }
        std::filesystem::path target = args.has_flag("--project")
                                           ? (std::filesystem::current_path() / "btk.toml")
                                           : btk::core::user_config_path();
        auto existing = std::filesystem::exists(target)
                            ? btk::core::read_config_file(target)
                            : std::map<std::string, std::string>{};
        existing[key] = val;
        btk::core::write_config(target, existing);
        std::cout << "saved " << key << " = " << val << " -> " << target.string() << "\n";
        return 0;
    }

    if (!args.positionals.empty() && args.positionals[0] != "show") {
        throw std::invalid_argument("unknown config subcommand: " + args.positionals[0]);
    }

    auto resolved = btk::core::resolved_config();
    auto user_path = btk::core::user_config_path();
    auto proj_path = btk::core::project_config_path();
    auto cache_p = btk::core::cache_dir();

    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), root);
        auto up = user_path.string();
        auto cp = cache_p.string();
        yyjson_mut_obj_add_strcpy(doc.get(), root, "user_config", up.c_str());
        if (proj_path.has_value()) {
            auto pp = proj_path->string();
            yyjson_mut_obj_add_strcpy(doc.get(), root, "project_config", pp.c_str());
        }
        yyjson_mut_obj_add_strcpy(doc.get(), root, "cache_dir", cp.c_str());
        yyjson_mut_val* settings = yyjson_mut_obj(doc.get());
        for (const auto& [k, entry] : resolved) {
            yyjson_mut_val* eo = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_strcpy(doc.get(), eo, "value", entry.value.c_str());
            yyjson_mut_obj_add_strcpy(doc.get(), eo, "source", entry.source.c_str());
            yyjson_mut_obj_add(settings, yyjson_mut_strcpy(doc.get(), k.c_str()), eo);
        }
        yyjson_mut_obj_add_val(doc.get(), root, "settings", settings);
        std::cout << doc.dump(true) << "\n";
    } else {
        std::cout << "user_config: " << user_path.string() << "\n";
        std::cout << "project_config: " << (proj_path.has_value() ? proj_path->string() : "(none)") << "\n";
        std::cout << "cache_dir: " << cache_p.string() << "\n";
        for (const auto& [k, entry] : resolved) {
            std::cout << "  " << k << " = " << entry.value << " [" << entry.source << "]\n";
        }
    }
    return 0;
}

bool viewer_available(const btk::core::Nmo& nmo) {
    auto r = btk::core::run_process({nmo.executable(),"behavior","run","--window","/dev/null.nmo"});
    return r.exit_code != 127 && (r.stdout_text+r.stderr_text).find("NMO_VIEWER")==std::string::npos;
}

int cmd_doctor(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json", "--fix"});
    auto nmo = resolve_nmo(args);
    auto game = resolve_game(args);
    auto lib_path = btk::core::discover_library(std::filesystem::path(nmo.executable()));
    auto data_p = btk::core::data_dir(std::filesystem::path(nmo.executable()));
    bool native_ok = nmo.native_available();
    bool cli_ok = btk::core::find_executable_on_path(nmo.executable()).has_value();
    auto exe = btk::core::find_executable_on_path(nmo.executable());
    bool game_ok = game.has_value() && std::filesystem::exists(*game / "3D Entities" / "Level");

    namespace fs = std::filesystem;
    std::vector<std::string> fixed;
    auto config = btk::core::resolved_config();
    fs::path elements;
    if (auto dir = args.get("--elements")) elements = *dir;
    else if (config.contains("elements")) elements = config.at("elements").value;
    else if (game_ok) {
        elements = btk::extract::game_elements_cache_dir(*game);
        if (args.has_flag("--fix") && cli_ok && !fs::is_regular_file(elements/"resource_index.json")) {
            elements = btk::extract::cached_elements(*game,nmo);
            fixed.push_back("game meshes extracted into "+elements.string());
        }
    }
    auto settings = btk::core::user_config_path();
    if (args.has_flag("--fix")) {
        auto user = fs::exists(settings) ? btk::core::read_config_file(settings) : std::map<std::string,std::string>{};
        auto project = btk::core::project_config_path();
        auto saved = project ? btk::core::read_config_file(*project) : std::map<std::string,std::string>{};
        std::ostringstream extra;
        auto remember = [&](const std::string& key,const fs::path& path) {
            if (saved.contains(key) || user.contains(key)) return;
            auto absolute = fs::absolute(path).string();
            extra << key << " = " << std::quoted(absolute) << "\n";
            fixed.push_back(key+" = "+absolute+" -> "+settings.string());
        };
        if (exe) remember("nmo",*exe);
        if (game_ok) remember("game",*game);
        if (!extra.str().empty()) {
            auto before = fs::exists(settings) ? read_text_file(settings)+"\n" : std::string{};
            if (!settings.parent_path().empty()) fs::create_directories(settings.parent_path());
            btk::core::write_text_atomic(settings,before+extra.str());
        }
    }
    bool element_ok = !elements.empty() && fs::is_regular_file(elements/"resource_index.json");
    bool pool_ok = cli_ok && btk::runtime::supports_checkpoint_pool(nmo);
    bool view_ok = cli_ok && viewer_available(nmo);
    const char* status = !cli_ok ? "error" : game_ok && element_ok && pool_ok ? "ready" : "partial";
    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), root);
        yyjson_mut_obj_add_strn(
            doc.get(), root, "version",
            btk::core::kToolkitVersion.data(), btk::core::kToolkitVersion.size());
        auto d = doc.get();
        auto check = [&](const char* key,bool ok,std::optional<fs::path> path) {
            auto obj = yyjson_mut_obj_add_obj(d, root,key);
            yyjson_mut_obj_add_bool(d,obj,"ok",ok);
            if (path) yyjson_mut_obj_add_strcpy(d,obj,"path",path->string().c_str());
            else yyjson_mut_obj_add_null(d,obj,"path");
        };
        yyjson_mut_obj_add_strcpy(d,root,"status",status);
        yyjson_mut_obj_add_strcpy(d,root,"settings",settings.string().c_str());
        check("nmo_cli",cli_ok,exe);
        check("checkpoint_pool",pool_ok,{});
        check("play_window",view_ok,{});
        check("elements_dir",element_ok,elements);
        check("game_dir",game_ok,game);
        check("nmo_data_dir",data_p.has_value(),data_p);
        auto changes = yyjson_mut_obj_add_arr(d,root,"fixed");
        for (const auto& action:fixed) yyjson_mut_arr_add_strcpy(d,changes,action.c_str());
        auto hints = yyjson_mut_obj_add_arr(d,root,"hints");
        if (!pool_ok) yyjson_mut_arr_add_str(d,hints,"Use a checkpoints-enabled nmo build.");
        if (!element_ok) yyjson_mut_arr_add_str(d,hints,"Run doctor --fix with a valid game and nmo.");
        yyjson_mut_obj_add_strcpy(doc.get(), root, "nmo_executable", nmo.executable().c_str());
        yyjson_mut_obj_add_bool(doc.get(), root, "nmo_cli_found", cli_ok);
        yyjson_mut_obj_add_bool(doc.get(), root, "libnmo_native", native_ok);
        if (lib_path.has_value()) {
            auto ls = lib_path->string();
            yyjson_mut_obj_add_strcpy(doc.get(), root, "libnmo_library", ls.c_str());
        }
        if (data_p.has_value()) {
            auto ds = data_p->string();
            yyjson_mut_obj_add_strcpy(doc.get(), root, "libnmo_data_dir", ds.c_str());
        }
        if (game.has_value()) {
            auto gs = game->string();
            yyjson_mut_obj_add_strcpy(doc.get(), root, "game_path", gs.c_str());
        }
        yyjson_mut_obj_add_bool(doc.get(), root, "game_valid", game_ok);
        yyjson_mut_obj_add_uint(doc.get(), root, "embedded_assets", btk::core::embedded_assets().size());
        std::cout << doc.dump(true) << "\n";
    } else {
        std::cout << "btk " << btk::core::kToolkitVersion << "\n";
        std::cout << "  status: " << status << "\n  elements: " << elements.string() << (element_ok?" [OK]":" [MISSING]") << "\n";
        for (const auto& action : fixed) std::cout << "  " << action << "\n";
        std::cout << "  nmo CLI:       " << nmo.executable() << (cli_ok ? " [OK]" : " [MISSING]") << "\n";
        std::cout << "  libnmo native: " << (native_ok ? "available" : "unavailable")
                  << (lib_path.has_value() ? (" (" + lib_path->string() + ")") : "") << "\n";
        std::cout << "  libnmo data:   " << (data_p.has_value() ? data_p->string() : "(not found)") << "\n";
        std::cout << "  game dir:      " << (game.has_value() ? game->string() : "(unset)")
                  << (game_ok ? " [OK]" : " [NOT SET/INVALID]") << "\n";
        std::cout << "  assets:        " << btk::core::embedded_assets().size() << " embedded\n";
    }
    return cli_ok ? 0 : 1;
}

int cmd_assets(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--json"});
    if (auto dump_path = args.get("--dump"); dump_path.has_value()) {
        auto bytes = btk::core::load_asset_bytes(*dump_path);
        if (!bytes.has_value()) {
            throw std::runtime_error("embedded asset not found: " + *dump_path);
        }
        std::cout.write(
            reinterpret_cast<const char*>(bytes->data()),
            static_cast<std::streamsize>(bytes->size()));
        return 0;
    }
    if (args.has_flag("--json")) {
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
        yyjson_mut_doc_set_root(doc.get(), arr);
        for (const auto& a : btk::core::embedded_assets()) {
            yyjson_mut_val* o = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_strn(doc.get(), o, "path", a.logical_path.data(), a.logical_path.size());
            yyjson_mut_obj_add_uint(doc.get(), o, "size", a.size);
            yyjson_mut_arr_add_val(arr, o);
        }
        std::cout << doc.dump(true) << "\n";
    } else {
        for (const auto& a : btk::core::embedded_assets()) {
            std::cout << a.logical_path << "\t" << a.size << "\n";
        }
    }
    return 0;
}

int cmd_dev(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {"--once","--play","--try","--open","--no-serve"});
    const double interval_ms = args.get_double("--interval", 250.0);
    if (interval_ms <= 0.0 || interval_ms > 86400000.0) throw std::invalid_argument("invalid watch interval");
    const auto poll_interval = std::chrono::milliseconds(
        std::max<int64_t>(1, static_cast<int64_t>(std::llround(interval_ms))));
    if (args.has_flag("--open") && args.has_flag("--no-serve")) throw std::invalid_argument("--open requires serving");
    const std::string host = args.get_or("--host", "127.0.0.1");
    const int port = args.get_int("--port", 8765);
    const auto game = resolve_game(args);
    auto nmo = resolve_nmo(args);

    std::optional<std::filesystem::path> elements_dir;
    if (auto elem = args.get("--elements"); elem.has_value()) {
        elements_dir = std::filesystem::path(*elem);
    } else if (auto cfg = btk::core::resolved_config();
               cfg.contains("elements") && !cfg.at("elements").value.empty()) {
        elements_dir = std::filesystem::path(cfg.at("elements").value);
    } else if (game.has_value()) {
        try {
            elements_dir = btk::extract::cached_elements(*game, nmo);
        } catch (const std::exception& ex) {
            std::cerr << "warning: building without cached game meshes: " << ex.what() << "\n";
        }
    }

    std::filesystem::path target = args.positionals.empty()
                                       ? std::filesystem::current_path()
                                       : std::filesystem::path(args.positionals[0]);
    if (args.has_flag("--play") && (!game || !viewer_available(nmo))) throw std::invalid_argument("--play requires a game and nmo with NMO_VIEWER=ON");
    if (args.has_flag("--try") && !game) throw std::invalid_argument("--try requires a game");
    auto manifest = std::filesystem::is_directory(target) ? target/"pipeline.json" : target;
    bool pipeline = manifest.filename()=="pipeline.json" && std::filesystem::is_regular_file(manifest);
    std::optional<std::filesystem::path> watch_graph;
    if (pipeline) {
        manifest = std::filesystem::absolute(manifest);
        auto spec = btk::core::JsonDoc::parse_file(manifest);
        if (auto r = btk::core::json_str(spec.root(), "route"); r.has_value()) {
            target = manifest.parent_path() / std::string(*r);
        } else if (auto g = btk::core::json_str(spec.root(), "graph"); g.has_value()) {
            watch_graph = std::filesystem::absolute(manifest.parent_path() / std::string(*g));
            const std::string out_rel(btk::core::json_str(spec.root(), "out").value_or("out"));
            target = manifest.parent_path() / out_rel / "planned_route.json";
        } else {
            target = manifest.parent_path() / "route.json";
        }
    }
    std::optional<std::filesystem::path> watch_route;
    std::filesystem::path build_dir = resolve_work_dir(args, "dev");
    if (std::filesystem::is_directory(target) && std::filesystem::exists(target / "route.json")) {
        watch_route = std::filesystem::absolute(target / "route.json");
    } else if (target.extension() == ".json") {
        watch_route = std::filesystem::absolute(target);
    }

    struct LiveState {
        std::mutex mu;
        int version = 0;
        int scene_rev = 0;
        std::string status = "building";
        std::string name;
        std::optional<double> finished;
        std::string error;
        ErrorPlace error_place;
        std::vector<std::string> lines;
        std::vector<WarningItem> warnings;
        std::vector<PieceMarker> pieces;
        std::string scene_json;
        std::string scene_bin;
        std::map<std::string, std::string> textures_png;
        std::string glb_bytes;
        std::optional<std::string> trial_json;
        std::string path_json = R"({"points":[],"sectors":[]})";
    };
    auto live = std::make_shared<LiveState>();
    live->name = target.filename().empty() ? "Level" : target.filename().string();
    if (pipeline) {
        live->name = manifest.parent_path().filename().empty() ? "Level" : manifest.parent_path().filename().string();
    } else if (watch_route.has_value() && watch_route->filename() == "route.json" &&
               !watch_route->parent_path().filename().empty()) {
        live->name = watch_route->parent_path().filename().string();
    }

    auto rebuild = [&](bool publish_building) {
        if (publish_building) {
            std::lock_guard<std::mutex> lock(live->mu);
            live->status = "building";
            live->version++;
        }
        std::filesystem::path scene_src = target;
        std::string build_status = "passed";
        std::vector<std::string> fallback_warnings;
        std::vector<std::string> lines;
        std::vector<PieceMarker> pieces;
        std::string route_text;
        std::string err;
        btk::view::WebScene web;
        std::string glb;
        std::optional<std::string> trial_json;
        std::string path_json = R"({"points":[],"sectors":[]})";
        try {
            if (watch_route && std::filesystem::is_regular_file(*watch_route)) {
                route_text = read_text_file(*watch_route);
                pieces = collect_piece_markers(*watch_route);
            }
            auto child = [&](const std::string& command, const std::filesystem::path& file) -> int {
                std::vector<std::string> call{cli_executable, command, file.string(), "--nmo", nmo.executable()};
                if (game) { call.push_back("--game"); call.push_back(game->string()); }
                auto res = btk::core::run_process(call);
                if (res.exit_code && !(command == "pipeline" && res.exit_code == 3)) {
                    throw std::runtime_error(command + ": " + res.stderr_text + res.stdout_text.substr(0, 300));
                }
                lines.push_back(res.stdout_text);
                std::cout << res.stdout_text << std::flush;
                return res.exit_code;
            };
            if (pipeline) {
                const int rc = child("pipeline", manifest);
                if (rc == 3) build_status = "review";
                for (const auto& ln : lines) {
                    if (ln.find("pipeline: review") != std::string::npos) build_status = "review";
                }
                auto spec = btk::core::JsonDoc::parse_file(manifest);
                scene_src = manifest.parent_path() / std::string(btk::core::json_str(spec.root(), "out").value_or("out")) / "project";
                if (watch_route && std::filesystem::is_regular_file(*watch_route)) {
                    route_text = read_text_file(*watch_route);
                    pieces = collect_piece_markers(*watch_route);
                }
            } else if (watch_route.has_value()) {
                btk::route::BuildRouteOptions opts;
                opts.name = live->name;
                opts.elements_dir = elements_dir;
                opts.route_dir = watch_route->parent_path();
                auto built = btk::route::build_route_file(*watch_route, build_dir / "project", opts);
                fallback_warnings = std::move(built.warnings);
                lines.push_back("built " + built.manifest_path.string() +
                                " (" + std::to_string(built.sector_count) + " sector(s), " +
                                std::to_string(built.object_count) + " object(s))");
                scene_src = build_dir / "project";
            } else {
                scene_src = resolve_level(target.string(), game).path;
                lines.push_back("loaded " + scene_src.string());
            }

            if (args.has_flag("--try") && game.has_value()) {
                try {
                    const auto trial_dir = build_dir / "test-run";
                    std::error_code ec;
                    std::filesystem::remove_all(trial_dir, ec);
                    std::filesystem::create_directories(trial_dir);
                    const bool is_dir = std::filesystem::is_directory(scene_src);
                    const std::filesystem::path src_dir =
                        is_dir ? scene_src
                               : (scene_src.has_parent_path() ? scene_src.parent_path() : std::filesystem::current_path());
                    if (is_dir) {
                        btk::extract::pack_release(scene_src, trial_dir / "Level_01.NMO", nmo);
                        for (const char* fname : {"route_points.json", "route_sectors.json",
                                                  "scripts.json", "script_keyframes.json"}) {
                            if (std::filesystem::is_regular_file(scene_src / fname)) {
                                std::filesystem::copy_file(
                                    scene_src / fname, trial_dir / fname,
                                    std::filesystem::copy_options::overwrite_existing);
                            }
                        }
                    } else {
                        std::filesystem::copy_file(
                            scene_src, trial_dir / "Level_01.NMO",
                            std::filesystem::copy_options::overwrite_existing);
                        for (const char* fname : {"route_points.json", "route_sectors.json"}) {
                            if (std::filesystem::is_regular_file(src_dir / fname)) {
                                std::filesystem::copy_file(
                                    src_dir / fname, trial_dir / fname,
                                    std::filesystem::copy_options::overwrite_existing);
                            }
                        }
                    }
                    btk::verify::stage_native_dynamics(src_dir, trial_dir);
                    const auto t0 = std::chrono::steady_clock::now();
                    const auto pr = btk::verify::run_headless_play(trial_dir, 36000, nmo, *game, 1);
                    const double elapsed = std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - t0).count();
                    auto tsum = summarize_trial(pr, 1, elapsed, pieces);
                    trial_json = std::move(tsum.trial_json);
                    path_json = std::move(tsum.path_json);
                    for (const auto& tl : tsum.lines) {
                        lines.push_back(tl);
                        std::cout << tl << "\n";
                    }
                } catch (const std::exception& tex) {
                    const std::string tmsg = std::string("trial: ") + tex.what();
                    lines.push_back(tmsg);
                    std::cerr << tmsg << "\n";
                }
            }

            if (args.has_flag("--play")) {
                auto level = scene_src;
                if (std::filesystem::is_directory(level)) {
                    level = build_dir/"dev.nmo";
                    btk::extract::pack_release(scene_src,level,nmo);
                }
                child("play",level);
            }
            auto scene = btk::extract::load_scene(scene_src, nmo, true);
            std::optional<std::filesystem::path> tex_dir;
            if (game.has_value()) tex_dir = *game / "Textures";
            web = btk::view::build_web_scene(
                scene, tex_dir,
                {"Tower", "Stick", "Floor_Columns", "Pillar", "PE_Balloon", "SkyLayer"});
            std::filesystem::path glb_path = build_dir / "live.glb";
            btk::view::export_diagnostic_glb(scene, glb_path);
            glb = read_text_file(glb_path);
        } catch (const std::exception& ex) {
            err = ex.what();
        }
        const double finished_ts = std::chrono::duration<double>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        std::lock_guard<std::mutex> lock(live->mu);
        live->version++;
        live->finished = finished_ts;
        if (err.empty()) {
            auto warnings = resolve_build_warnings(
                std::filesystem::is_directory(scene_src) ? scene_src : std::filesystem::path{},
                fallback_warnings, route_text, pieces);
            live->status = build_status;
            live->error.clear();
            live->error_place = ErrorPlace{};
            live->lines = std::move(lines);
            live->warnings = std::move(warnings);
            live->pieces = std::move(pieces);
            live->scene_json = std::move(web.meta_json);
            live->scene_bin = std::move(web.bin_bytes);
            live->textures_png = std::move(web.textures_png);
            live->glb_bytes = std::move(glb);
            live->trial_json = std::move(trial_json);
            live->path_json = std::move(path_json);
            live->scene_rev++;
        } else {
            live->status = "failed";
            if (!pieces.empty()) {
                live->pieces = std::move(pieces);
            }
            live->error = std::move(err);
            live->error_place = compute_error_place(live->error, route_text, live->pieces);
        }
    };

    rebuild(false);
    if (args.has_flag("--once")) {
        std::lock_guard<std::mutex> lock(live->mu);
        std::cout << "dev-check: status=" << live->status
                  << " scene_bin_bytes=" << live->scene_bin.size()
                  << " glb_bytes=" << live->glb_bytes.size()
                  << (live->error.empty() ? "" : (" error=" + live->error)) << "\n";
        return live->status == "failed" ? 1 : 0;
    }

    httplib::Server svr;
    const auto html_asset = btk::core::load_asset_text("web/live_page.html")
                                .value_or("<!doctype html><h1>Ballance Dev Preview</h1>");
    const auto js_asset = btk::core::load_asset_text("web/view3d.js").value_or("");

    svr.Get("/", [html_asset](const httplib::Request&, httplib::Response& res) {
        res.set_content(html_asset, "text/html; charset=utf-8");
    });
    svr.Get("/index.html", [html_asset](const httplib::Request&, httplib::Response& res) {
        res.set_content(html_asset, "text/html; charset=utf-8");
    });
    svr.Get("/view3d.js", [js_asset](const httplib::Request&, httplib::Response& res) {
        res.set_content(js_asset, "application/javascript; charset=utf-8");
    });
    svr.Get("/scene.json", [live](const httplib::Request&, httplib::Response& res) {
        std::lock_guard<std::mutex> lock(live->mu);
        if (live->scene_json.empty()) {
            res.status = 404;
            res.set_content("{}", "application/json");
            return;
        }
        res.set_content(live->scene_json, "application/json");
    });
    svr.Get("/scene.bin", [live](const httplib::Request&, httplib::Response& res) {
        std::lock_guard<std::mutex> lock(live->mu);
        if (live->scene_json.empty()) {
            res.status = 404;
            res.set_content("scene not ready", "text/plain");
            return;
        }
        res.set_content(live->scene_bin, "application/octet-stream");
    });
    svr.Get(R"(/texture/(.+)\.png)", [live](const httplib::Request& req, httplib::Response& res) {
        std::lock_guard<std::mutex> lock(live->mu);
        const std::string key = req.matches[1];
        auto it = live->textures_png.find(key);
        if (it == live->textures_png.end()) {
            res.status = 404;
            res.set_content("texture not found", "text/plain");
            return;
        }
        res.set_content(it->second, "image/png");
    });
    svr.Get("/path.json", [live](const httplib::Request&, httplib::Response& res) {
        std::lock_guard<std::mutex> lock(live->mu);
        res.set_content(live->path_json, "application/json");
    });
    svr.Get("/scene.glb", [live](const httplib::Request&, httplib::Response& res) {
        std::lock_guard<std::mutex> lock(live->mu);
        if (live->glb_bytes.empty()) {
            res.status = 404;
            res.set_content("scene not ready", "text/plain");
            return;
        }
        res.set_content(live->glb_bytes, "model/gltf-binary");
    });
    svr.Get("/state", [live, watch_route](const httplib::Request&, httplib::Response& res) {
        std::lock_guard<std::mutex> lock(live->mu);
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), root);
        yyjson_mut_obj_add_int(doc.get(), root, "version", live->version);
        yyjson_mut_obj_add_strcpy(doc.get(), root, "status", live->status.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), root, "name", live->name.c_str());
        if (watch_route.has_value()) {
            auto rs = watch_route->string();
            yyjson_mut_obj_add_strcpy(doc.get(), root, "route", rs.c_str());
        } else {
            yyjson_mut_obj_add_null(doc.get(), root, "route");
        }
        if (live->finished.has_value()) {
            yyjson_mut_obj_add_real(doc.get(), root, "finished", *live->finished);
        } else {
            yyjson_mut_obj_add_null(doc.get(), root, "finished");
        }
        yyjson_mut_obj_add_int(doc.get(), root, "scene", live->scene_rev);
        yyjson_mut_val* parr = yyjson_mut_arr(doc.get());
        for (const auto& pm : live->pieces) {
            yyjson_mut_val* po = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_int(doc.get(), po, "n", pm.n);
            yyjson_mut_obj_add_strcpy(doc.get(), po, "pointer", pm.pointer.c_str());
            yyjson_mut_obj_add_strcpy(doc.get(), po, "label", pm.label.c_str());
            if (pm.line > 0) yyjson_mut_obj_add_int(doc.get(), po, "line", pm.line);
            else yyjson_mut_obj_add_null(doc.get(), po, "line");
            yyjson_mut_obj_add_strcpy(doc.get(), po, "kind", pm.kind.c_str());
            yyjson_mut_obj_add_int(doc.get(), po, "sector", pm.sector);
            yyjson_mut_val* at_arr = yyjson_mut_arr(doc.get());
            for (double v : pm.at) yyjson_mut_arr_add_real(doc.get(), at_arr, v);
            yyjson_mut_obj_add_val(doc.get(), po, "at", at_arr);
            yyjson_mut_obj_add_strcpy(doc.get(), po, "json", pm.json.c_str());
            yyjson_mut_obj_add_bool(doc.get(), po, "warned", pm.warned);
            yyjson_mut_arr_add_val(parr, po);
        }
        yyjson_mut_obj_add_val(doc.get(), root, "pieces", parr);
        if (live->trial_json.has_value()) {
            try {
                auto tdoc = btk::core::JsonDoc::parse(*live->trial_json);
                yyjson_mut_obj_add_val(doc.get(), root, "trial", yyjson_val_mut_copy(doc.get(), tdoc.root()));
            } catch (...) {
                yyjson_mut_obj_add_null(doc.get(), root, "trial");
            }
        } else {
            yyjson_mut_obj_add_null(doc.get(), root, "trial");
        }
        yyjson_mut_val* larr = yyjson_mut_arr(doc.get());
        for (const auto& l : live->lines) yyjson_mut_arr_add_strcpy(doc.get(), larr, l.c_str());
        yyjson_mut_obj_add_val(doc.get(), root, "lines", larr);
        if (!live->error.empty()) {
            yyjson_mut_val* eo = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_strcpy(doc.get(), eo, "message", live->error.c_str());
            if (live->error_place.pointer.has_value()) {
                yyjson_mut_obj_add_strcpy(doc.get(), eo, "pointer", live->error_place.pointer->c_str());
            } else {
                yyjson_mut_obj_add_null(doc.get(), eo, "pointer");
            }
            if (live->error_place.line.has_value()) {
                yyjson_mut_obj_add_int(doc.get(), eo, "line", *live->error_place.line);
            } else {
                yyjson_mut_obj_add_null(doc.get(), eo, "line");
            }
            if (live->error_place.n.has_value()) {
                yyjson_mut_obj_add_int(doc.get(), eo, "n", *live->error_place.n);
            } else {
                yyjson_mut_obj_add_null(doc.get(), eo, "n");
            }
            yyjson_mut_obj_add_val(doc.get(), root, "error", eo);
        } else {
            yyjson_mut_obj_add_null(doc.get(), root, "error");
        }
        yyjson_mut_val* warr = yyjson_mut_arr(doc.get());
        for (const auto& w : live->warnings) {
            yyjson_mut_val* wo = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_strcpy(doc.get(), wo, "message", w.message.c_str());
            yyjson_mut_obj_add_strcpy(doc.get(), wo, "text", w.message.c_str());
            if (w.pointer.has_value()) yyjson_mut_obj_add_strcpy(doc.get(), wo, "pointer", w.pointer->c_str());
            else yyjson_mut_obj_add_null(doc.get(), wo, "pointer");
            if (w.n.has_value()) yyjson_mut_obj_add_int(doc.get(), wo, "n", *w.n);
            else yyjson_mut_obj_add_null(doc.get(), wo, "n");
            if (w.line.has_value()) yyjson_mut_obj_add_int(doc.get(), wo, "line", *w.line);
            else yyjson_mut_obj_add_null(doc.get(), wo, "line");
            yyjson_mut_arr_add_val(warr, wo);
        }
        yyjson_mut_obj_add_val(doc.get(), root, "warnings", warr);
        res.set_content(doc.dump(false), "application/json");
    });

    g_stop_dev.store(false);
    struct SigGuard {
        void (*prev)(int) = SIG_DFL;
        explicit SigGuard(void (*handler)(int)) : prev(std::signal(SIGINT, handler)) {}
        ~SigGuard() { std::signal(SIGINT, prev); }
    } sig_guard(handle_sigint);

    std::thread watcher([&]() {
        auto manifest_time = pipeline ? std::filesystem::last_write_time(manifest) : std::filesystem::file_time_type{};
        std::filesystem::file_time_type graph_time{};
        bool has_graph_mtime = false;
        if (watch_graph.has_value()) {
            std::error_code ec;
            auto gt = std::filesystem::last_write_time(*watch_graph, ec);
            if (!ec) { graph_time = gt; has_graph_mtime = true; }
        }
        std::filesystem::file_time_type last_mtime{};
        bool has_mtime = false;
        if (watch_route.has_value()) {
            std::error_code ec;
            auto mt = std::filesystem::last_write_time(*watch_route, ec);
            if (!ec) { last_mtime = mt; has_mtime = true; }
        }
        while (!g_stop_dev.load()) {
            auto until = std::chrono::steady_clock::now() + poll_interval;
            while (!g_stop_dev.load() && std::chrono::steady_clock::now() < until)
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            if (g_stop_dev.load()) break;
            bool changed = false;
            if (pipeline) {
                std::error_code ec;
                auto now = std::filesystem::last_write_time(manifest, ec);
                if (!ec && now != manifest_time) { manifest_time = now; changed = true; }
            }
            if (watch_graph.has_value()) {
                std::error_code ec;
                auto gt = std::filesystem::last_write_time(*watch_graph, ec);
                if (!ec && (!has_graph_mtime || gt != graph_time)) {
                    graph_time = gt;
                    has_graph_mtime = true;
                    changed = true;
                }
            }
            if (watch_route.has_value()) {
                std::error_code ec;
                auto mt = std::filesystem::last_write_time(*watch_route, ec);
                if (!ec && (!has_mtime || mt != last_mtime)) {
                    last_mtime = mt;
                    has_mtime = true;
                    changed = true;
                }
            }
            if (changed) {
                rebuild(true);
            }
        }
        // Wait briefly if SIGINT arrived right before svr.listen() started.
        for (int tries = 0; tries < 40 && !svr.is_running(); ++tries) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        if (svr.is_running()) svr.stop();
    });

    struct ThreadGuard {
        std::thread& t;
        httplib::Server& s;
        ~ThreadGuard() {
            g_stop_dev.store(true);
            if (s.is_running()) s.stop();
            if (t.joinable()) t.join();
        }
    } thread_guard{watcher, svr};

    if (args.has_flag("--no-serve")) {
        while (!g_stop_dev.load()) std::this_thread::sleep_for(std::chrono::milliseconds(30));
    } else {
        int actual = port;
        if (port <= 0 || !svr.bind_to_port(host,port)) actual = svr.bind_to_any_port(host);
        if (actual<1) throw std::runtime_error("cannot bind preview server");
        auto url = "http://"+host+":"+std::to_string(actual)+"/";
        std::cout << "btk dev listening at " << url << " (Ctrl+C to stop)" << std::endl;
        if (args.has_flag("--open")) open_page(url);
        if (!g_stop_dev.load() && !svr.listen_after_bind()) throw std::runtime_error("preview server stopped");
    }
    return 0;
}

} // namespace btk::cli
