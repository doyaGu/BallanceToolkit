#include "btk/core/project.hpp"
#include <iomanip>
#include "btk/verify/traces.hpp"

#include "btk/core/embedded_assets.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>

namespace btk::verify {

namespace {

constexpr double kPi = 3.14159265358979323846;

std::vector<std::string> split_csv_line(const std::string& line) {
    std::vector<std::string> cols;
    std::size_t s = 0;
    while (s <= line.size()) {
        auto c = line.find(',', s);
        if (c == std::string::npos) { cols.push_back(line.substr(s)); break; }
        cols.push_back(line.substr(s, c - s));
        s = c + 1;
    }
    for (auto& col : cols) {
        while (!col.empty() && (col.back() == '\r' || col.back() == ' ')) col.pop_back();
        while (!col.empty() && col.front() == ' ') col.erase(col.begin());
        if (col.size() >= 2 && col.front() == '"' && col.back() == '"') col = col.substr(1, col.size() - 2);
    }
    return cols;
}

std::string encode_keymask(int mask) {
    std::string s;
    if (mask & 1) s += "U";
    if (mask & 2) s += "D";
    if (mask & 4) s += "L";
    if (mask & 8) s += "R";
    return s;
}

} // namespace

std::size_t extract_ball_trace_csv(const std::filesystem::path& physics,
                                   const std::filesystem::path& out, int first) {
    std::ifstream log(physics);
    if (!log) throw std::runtime_error("missing replay physics log");
    std::map<int, std::pair<btk::core::Vec3d, std::string>> poses;
    std::string line;
    while (std::getline(log, line)) {
        if (line.find("\"Ball_") == std::string::npos) continue;
        auto fields = split_csv_line(line);
        if (fields.size() < 19 || (fields[2] != "Ball_Wood" && fields[2] != "Ball_Stone" &&
                                    fields[2] != "Ball_Paper")) continue;
        const auto frame = std::stoi(fields[0]);
        if (frame < first) continue;
        btk::core::Vec3d pos{std::stod(fields[15]), std::stod(fields[16]), std::stod(fields[17])};
        if (std::isfinite(pos.x) && std::isfinite(pos.y) && std::isfinite(pos.z))
            poses[frame] = {pos, fields[2].substr(5)};
    }
    if (poses.empty()) throw std::runtime_error("replay physics log contains no ball frames");
    std::ostringstream csv;
    csv << "frame,x,y,z,speed,ball\r\n" << std::fixed << std::setprecision(4);
    auto last = poses.begin()->second.first;
    for (const auto& [frame, sample] : poses) {
        const auto& [p, ball] = sample;
        csv << frame << ',' << p.x << ',' << p.y << ',' << p.z << ','
            << std::hypot(p.x - last.x, p.z - last.z) << ',' << ball << "\r\n";
        last = p;
    }
    btk::core::write_text_atomic(out, csv.str());
    return poses.size();
}

std::vector<TraceRow> read_trace_csv(const std::filesystem::path& csv_path) {
    std::ifstream in(csv_path);
    if (!in) throw std::runtime_error("cannot read trace CSV: " + csv_path.string());
    std::vector<TraceRow> rows;
    std::string line;
    int col_f = 0, col_x = 1, col_y = 2, col_z = 3, col_id = 4, col_nm = 5, col_k = -1;
    std::array<int, 4> arrows{-1, -1, -1, -1};
    bool hdr_done = false;

    while (std::getline(in, line)) {
        if (line.empty()) continue;
        auto cols = split_csv_line(line);
        if (!hdr_done) {
            hdr_done = true;
            int fx = -1, fy = -1, fz = -1;
            for (std::size_t i = 0; i < cols.size(); ++i) {
                const std::array<std::string_view,4> names{"up","down","left","right"};
                for (std::size_t k = 0; k < names.size(); ++k)
                    if (cols[i] == names[k]) arrows[k] = static_cast<int>(i);
                if (cols[i] == "frame") col_f = static_cast<int>(i);
                else if (cols[i] == "x" || cols[i] == "pos_x") fx = static_cast<int>(i);
                else if (cols[i] == "y" || cols[i] == "pos_y") fy = static_cast<int>(i);
                else if (cols[i] == "z" || cols[i] == "pos_z") fz = static_cast<int>(i);
                else if (cols[i] == "object_id" || cols[i] == "id") col_id = static_cast<int>(i);
                else if (cols[i] == "object_name" || cols[i] == "ball") col_nm = static_cast<int>(i);
                else if (cols[i] == "keys" || cols[i] == "keymask") col_k = static_cast<int>(i);
            }
            if (fx >= 0 && fy >= 0 && fz >= 0) {
                col_x = fx; col_y = fy; col_z = fz;
                continue;
            }
            if (cols.size() >= 18) { col_x = 15; col_y = 16; col_z = 17; col_k = 1; col_nm = 2; }
            try { (void)std::stoi(cols[0]); } catch (...) { continue; }
        }
        const std::size_t need = static_cast<std::size_t>(std::max({col_f, col_x, col_y, col_z})) + 1;
        if (cols.size() < need) continue;
        try {
            TraceRow r;
            r.has_input = col_k >= 0 || arrows[0] >= 0;
            r.frame = std::stoi(cols[static_cast<std::size_t>(col_f)]);
            r.pos.x = std::stod(cols[static_cast<std::size_t>(col_x)]);
            r.pos.y = std::stod(cols[static_cast<std::size_t>(col_y)]);
            r.pos.z = std::stod(cols[static_cast<std::size_t>(col_z)]);
            if (col_id >= 0 && static_cast<std::size_t>(col_id) < cols.size()) {
                try { r.object_id = std::stoi(cols[static_cast<std::size_t>(col_id)]); } catch (...) {}
            }
            if (col_nm >= 0 && static_cast<std::size_t>(col_nm) < cols.size()) {
                r.object_name = cols[static_cast<std::size_t>(col_nm)];
            }
            if (col_k >= 0 && static_cast<std::size_t>(col_k) < cols.size()) {
                try {
                    r.keymask = std::stoi(cols[static_cast<std::size_t>(col_k)]);
                    r.keys = encode_keymask(r.keymask);
                } catch (...) {
                    r.keys = cols[static_cast<std::size_t>(col_k)];
                }
            }
            if (arrows[0] >= 0) {
                for (int k = 0; k < 4; ++k) {
                    const auto& v = cols.at(arrows[k]);
                    if (v != "0" && v != "1") throw std::runtime_error("invalid binary key");
                    if (v == "1") r.keymask |= (1 << k);
                }
                r.keys = encode_keymask(r.keymask);
            }
            rows.push_back(std::move(r));
        } catch (...) {
            if (arrows[0] >= 0) throw;
        }
    }
    return rows;
}

std::string PacingReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    auto d = doc.get();
    yyjson_mut_obj_add_real(d,root,"frame_ms",frame_ms);
    yyjson_mut_obj_add_uint(d,root,"events",events);
    if (!tempo_json.empty()) {
        auto tempo = btk::core::JsonDoc::parse(tempo_json);
        yyjson_mut_obj_add_val(d, root, "tempo", yyjson_val_mut_copy(d,tempo.root()));
    }
    if (!space_json.empty()) {
        auto space = btk::core::JsonDoc::parse(space_json);
        yyjson_mut_obj_add_val(d,root,"space",yyjson_val_mut_copy(d,space.root()));
    }
    if (!camera_json.empty()) {
        auto camera = btk::core::JsonDoc::parse(camera_json);
        auto copy = yyjson_val_mut_copy(d,camera.root());
        auto findings = yyjson_mut_obj_get(copy,"findings");
        size_t i,n;
        yyjson_mut_val* f;
        yyjson_mut_arr_foreach(findings,i,n,f) {
            auto label = yyjson_mut_get_str(yyjson_mut_obj_get(f,"label"));
            if (label && std::string_view(label).starts_with("frame "))
                yyjson_mut_obj_add_int(d,f,"frame",std::stoi(label+6));
            if (!yyjson_mut_obj_get(f,"blocked")) yyjson_mut_obj_add_arr(d,f,"blocked");
            auto objects = yyjson_mut_obj_add_arr(d,f,"objects");
            auto occ = yyjson_mut_get_str(yyjson_mut_obj_get(f,"primary_occluder"));
            if (occ && *occ) yyjson_mut_arr_add_strcpy(d,objects,occ);
        }
        yyjson_mut_obj_add_val(d,root,"camera",copy);
    }
    if (compared) {
        auto compare = yyjson_mut_obj_add_obj(d,root,"comparison");
        if (first_divergence_frame) {
            auto diff = yyjson_mut_obj_add_obj(d,compare,"first_divergence");
            yyjson_mut_obj_add_int(d,diff,"frame",*first_divergence_frame);
        } else yyjson_mut_obj_add_null(d,compare,"first_divergence");
        yyjson_mut_obj_add_real(d,compare,"max_distance",peak_divergence);
    }
    yyjson_mut_obj_add_uint(doc.get(), root, "samples", samples);
    yyjson_mut_obj_add_int(doc.get(), root, "start", start_frame);
    yyjson_mut_obj_add_int(doc.get(), root, "end", end_frame);
    yyjson_mut_obj_add_real(doc.get(), root, "seconds", seconds);
    yyjson_mut_obj_add_int(doc.get(), root, "trace_gaps", trace_gaps);
    yyjson_mut_obj_add_real(doc.get(), root, "continuous_distance", continuous_distance);
    yyjson_mut_obj_add_int(doc.get(), root, "input_changes", input_changes);
    yyjson_mut_val* sarr = yyjson_mut_arr(doc.get());
    for (const auto& sp : spans) {
        yyjson_mut_val* o = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), o, "kind", sp.kind.c_str());
        yyjson_mut_obj_add_int(doc.get(), o, "start", sp.start_frame);
        yyjson_mut_obj_add_int(doc.get(), o, "end", sp.end_frame);
        yyjson_mut_obj_add_real(doc.get(), o, "seconds", sp.seconds);
        yyjson_mut_obj_add_real(doc.get(), o, "distance", sp.distance);
        yyjson_mut_obj_add_strcpy(doc.get(), o, "keys", sp.keys.c_str());
        yyjson_mut_arr_append(sarr, o);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "spans", sarr);
    if (first_divergence_frame.has_value()) {
        yyjson_mut_obj_add_int(doc.get(), root, "first_divergence", *first_divergence_frame);
        yyjson_mut_obj_add_real(doc.get(), root, "peak_divergence", peak_divergence);
    }
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

PacingReport inspect_trace(const std::filesystem::path& steer_csv, const PacingOptions& opts) {
    const auto rows = read_trace_csv(steer_csv);
    PacingReport rep;
    rep.samples = rows.size();
    rep.camera_json = opts.camera_json;
    rep.events = opts.events.size();
    rep.frame_ms = opts.frame_ms;
    rep.compared = opts.compare_csv.has_value();
    if (rows.empty()) throw std::invalid_argument("empty steer trace");
    if (opts.frame_ms <= 0 || opts.minimum_seconds < 0 || opts.tolerance < 0) throw std::invalid_argument("invalid timing or tolerance");
    if (opts.compare_csv && !std::filesystem::is_regular_file(*opts.compare_csv)) throw std::invalid_argument("missing reference trace");
    for (size_t i=0; i<rows.size(); ++i)
        if (rows[i].frame < 0 || (i && rows[i].frame<=rows[i-1].frame)) throw std::invalid_argument("unordered steer trace");

    rep.space_json = analyze_space(rows, opts);
    rep.tempo_json = analyze_tempo(rows, opts);
    const double dt = opts.frame_ms / 1000.0;
    rep.start_frame = rows.front().frame;
    rep.end_frame = rows.back().frame;
    rep.seconds = static_cast<double>(rep.end_frame - rep.start_frame) * dt;

    std::string cur_kind;
    std::string cur_keys;
    int span_start = rows[0].frame;
    btk::core::Vec3d span_at = rows[0].pos;
    double span_dist = 0.0;

    auto flush_span = [&](int end_f) {
        const double sec = static_cast<double>(end_f - span_start) * dt;
        if (!cur_kind.empty() && sec >= opts.minimum_seconds) {
            rep.spans.push_back(PacingSpan{cur_kind, span_start, end_f, sec, span_dist, span_at, cur_keys});
        }
    };

    for (std::size_t i = 1; i < rows.size(); ++i) {
        const auto& prev = rows[i - 1];
        const auto& cur = rows[i];
        const int df = cur.frame - prev.frame;
        if (df != 1 || cur.object_name != prev.object_name) {
            if (df != 1) ++rep.trace_gaps;
            flush_span(prev.frame);
            cur_kind.clear();
            span_start = cur.frame;
            span_at = cur.pos;
            span_dist = 0.0;
            continue;
        }
        const double step = std::hypot(cur.pos.x - prev.pos.x, cur.pos.y - prev.pos.y, cur.pos.z - prev.pos.z);
        if (step > 10) {
            flush_span(prev.frame);
            cur_kind.clear();
            span_dist = 0;
            continue;
        }
        if (cur.has_input && prev.has_input && cur.keys != prev.keys) ++rep.input_changes;
        rep.continuous_distance += step;
        const double speed = step / std::max(1e-6, dt);
        const std::string kind = (speed < 0.5) ? "stationary" : (!cur.has_input ? "moving" : (cur.keys.empty() ? "coasting" : "held"));
        if (kind == cur_kind && (kind != "held" || cur.keys == cur_keys)) {
            span_dist += step;
        } else {
            flush_span(prev.frame);
            cur_kind = kind;
            cur_keys = cur.keys;
            span_start = prev.frame;
            span_at = prev.pos;
            span_dist = step;
        }
    }
    flush_span(rows.back().frame);
    std::sort(rep.spans.begin(), rep.spans.end(), [](const PacingSpan& a, const PacingSpan& b) {
        return a.seconds > b.seconds;
    });

    if (opts.compare_csv.has_value() && std::filesystem::is_regular_file(*opts.compare_csv)) {
        const auto other = read_trace_csv(*opts.compare_csv);
        std::map<int, btk::core::Vec3d> by_frame;
        for (const auto& r : other) by_frame[r.frame] = r.pos;
        for (const auto& r : rows) {
            auto it = by_frame.find(r.frame);
            if (it == by_frame.end()) continue;
            const double d = std::hypot(r.pos.x - it->second.x, r.pos.y - it->second.y, r.pos.z - it->second.z);
            rep.peak_divergence = std::max(rep.peak_divergence, d);
            if (!rep.first_divergence_frame.has_value() && d > opts.tolerance) {
                rep.first_divergence_frame = r.frame;
            }
        }
    }

    if (opts.html_out.has_value()) {
        if (std::filesystem::exists(*opts.html_out)) {
            throw std::runtime_error("refusing to overwrite existing timeline HTML: " + opts.html_out->string());
        }
        std::string tpl = btk::core::load_asset_text("web/timeline.html")
                              .value_or("<!doctype html><script>const DATA = /*DATA*/;</script>");
        btk::core::JsonMutDoc timeline;
        auto d = timeline.get();
        auto root = yyjson_mut_obj(d);
        yyjson_mut_doc_set_root(d,root);
        auto report = btk::core::JsonDoc::parse(rep.to_json(false));
        yyjson_mut_obj_add_val(d,root,"report",yyjson_val_mut_copy(d,report.root()));
        auto sample = [&](yyjson_mut_val* a,int frame,btk::core::Vec3d pos){
            auto row = yyjson_mut_arr_add_arr(d,a);
            yyjson_mut_arr_add_int(d,row,frame);
            auto xyz = yyjson_mut_arr_add_arr(d,row);
            for (auto x : {pos.x,pos.y,pos.z}) yyjson_mut_arr_add_real(d,xyz,x);
            return row;
        };
        auto series = [&](const char* key,const std::vector<TraceRow>& records){
            auto a = yyjson_mut_obj_add_arr(d,root,key);
            for (const auto& r: records) {
                auto row = sample(a,r.frame,r.pos);
                yyjson_mut_arr_add_strcpy(d,row,r.keys.c_str());
                yyjson_mut_arr_add_strcpy(d,row,r.object_name.c_str());
            }
        };
        series("rows",rows);
        series("other",opts.compare_csv ? read_trace_csv(*opts.compare_csv) : std::vector<TraceRow>{});
        auto events = yyjson_mut_obj_add_arr(d,root,"events");
        for (const auto& [frame,name]:opts.events) {
            auto e = yyjson_mut_arr_add_arr(d,events);
            yyjson_mut_arr_add_int(d,e,frame);
            yyjson_mut_arr_add_strcpy(d,e,name.c_str());
        }
        auto tracks = yyjson_mut_obj_add_obj(d,root,"tracks");
        if (!opts.bodies.empty()) {
            std::map<std::string,yyjson_mut_val*> selected;
            for (const auto& name : opts.bodies) {
                if (selected.contains(name)) continue;
                auto a = yyjson_mut_arr(d);
                yyjson_mut_obj_add(tracks,yyjson_mut_strcpy(d,name.c_str()),a);
                selected[name] = a;
            }
            std::ifstream motion(steer_csv.parent_path()/"motion.csv");
            std::string line;
            if (!std::getline(motion,line)) throw std::invalid_argument("missing motion.csv");
            auto header = split_csv_line(line);
            std::map<std::string,size_t> col;
            for (size_t i=0;i<header.size();++i) col[header[i]]=i;
            while (std::getline(motion,line)) {
                if (line.empty()) continue;
                auto cells = split_csv_line(line);
                auto it = selected.find(cells.at(col.at("name")));
                if (it==selected.end()) continue;
                auto num = [&](const char* k){return std::stod(cells.at(col.at(k)));};
                sample(it->second,std::stoi(cells.at(col.at("frame"))),{num("m12"),num("m13"),num("m14")});
            }
            for (const auto& [name,a]:selected)
                if (!yyjson_mut_arr_size(a)) throw std::invalid_argument("body missing from motion.csv: "+name);
        }
        std::string payload = timeline.dump(false);
        std::string safe;
        safe.reserve(payload.size());
        for (char c : payload) {
            if (c == '<') safe += "\\u003c";
            else safe.push_back(c);
        }
        auto pos = tpl.find("/*DATA*/");
        if (pos != std::string::npos) tpl.replace(pos, 8, safe);
        if (opts.html_out->has_parent_path()) std::filesystem::create_directories(opts.html_out->parent_path());
        std::ofstream out(*opts.html_out);
        out << tpl;
    }

    return rep;
}

double rotation_degrees(const std::array<double, 16>& mat, const std::array<double, 16>& ref) {
    // 3x3 upper-left rotation matrices (row-major): tr(R_ref^T * R)
    double tr = 0.0;
    for (int r = 0; r < 3; ++r) {
        double n1 = 0.0, n2 = 0.0;
        for (int c = 0; c < 3; ++c) {
            const double a = mat[static_cast<std::size_t>(r * 4 + c)];
            const double b = ref[static_cast<std::size_t>(r * 4 + c)];
            n1 += a * a;
            n2 += b * b;
            tr += a * b;
        }
        if (std::sqrt(n1) < 1e-8 || std::sqrt(n2) < 1e-8) {
            throw std::invalid_argument("degenerate basis vector in rotation_degrees");
        }
    }
    const double cos_a = std::clamp((tr - 1.0) * 0.5, -1.0, 1.0);
    return std::acos(cos_a) * (180.0 / kPi);
}

std::pair<double, double> signed_rotation_around_axis(
    const std::array<double, 16>& r0,
    const std::array<double, 16>& rt,
    btk::core::Vec3d axis) {
    const double alen = std::sqrt(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z);
    if (alen < 1e-8) throw std::invalid_argument("zero rotation axis");
    const btk::core::Vec3d a{axis.x / alen, axis.y / alen, axis.z / alen};

    // Row-vector R_rel = R0^T * Rt
    double rel[3][3]{};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            double s = 0.0;
            for (int k = 0; k < 3; ++k) {
                s += r0[static_cast<std::size_t>(k * 4 + i)] * rt[static_cast<std::size_t>(k * 4 + j)];
            }
            rel[i][j] = s;
        }
    }
    const btk::core::Vec3d a_rot{
        a.x * rel[0][0] + a.y * rel[1][0] + a.z * rel[2][0],
        a.x * rel[0][1] + a.y * rel[1][1] + a.z * rel[2][1],
        a.x * rel[0][2] + a.y * rel[1][2] + a.z * rel[2][2],
    };
    const double drift = std::hypot(a_rot.x - a.x, a_rot.y - a.y, a_rot.z - a.z);

    // Choose reference vector most orthogonal to axis
    btk::core::Vec3d ref{1, 0, 0};
    if (std::abs(a.x) > 0.8) ref = {0, 1, 0};
    const double dref = ref.x * a.x + ref.y * a.y + ref.z * a.z;
    btk::core::Vec3d u{ref.x - dref * a.x, ref.y - dref * a.y, ref.z - dref * a.z};
    const double ulen = std::hypot(u.x, u.y, u.z);
    u = {u.x / ulen, u.y / ulen, u.z / ulen};
    const btk::core::Vec3d v{a.y * u.z - a.z * u.y, a.z * u.x - a.x * u.z, a.x * u.y - a.y * u.x};

    const btk::core::Vec3d u_rot{
        u.x * rel[0][0] + u.y * rel[1][0] + u.z * rel[2][0],
        u.x * rel[0][1] + u.y * rel[1][1] + u.z * rel[2][1],
        u.x * rel[0][2] + u.y * rel[1][2] + u.z * rel[2][2],
    };
    const double ca = u_rot.x * u.x + u_rot.y * u.y + u_rot.z * u.z;
    const double sa = u_rot.x * v.x + u_rot.y * v.y + u_rot.z * v.z;
    return {std::atan2(sa, ca) * (180.0 / kPi), drift};
}

LandingResult observe_landing(
    std::string_view id,
    btk::core::Vec3d departure,
    btk::core::Vec3d landing,
    double landing_radius,
    const std::vector<TraceRow>& rows) {
    LandingResult res;
    res.id = std::string(id);
    const double rad = std::max(0.5, landing_radius);

    int dep_frame = -1;
    int dep_obj_id = -1;
    std::string dep_ball;
    int land_streak = 0;
    int land_start = -1;

    for (std::size_t i = 0; i < rows.size(); ++i) {
        const auto& r = rows[i];
        if (dep_frame >= 0 && i > 0) {
            const auto& prev = rows[i - 1];
            const double jump = std::hypot(r.pos.x - prev.pos.x, r.pos.y - prev.pos.y, r.pos.z - prev.pos.z);
            if (r.frame != prev.frame + 1 || r.object_name != dep_ball ||
                (dep_obj_id > 0 && r.object_id != dep_obj_id) || jump >= 20.0 ||
                (r.frame - dep_frame) > 600) {
                dep_frame = -1;
                land_streak = 0;
            }
        }
        const double d_dep = std::hypot(r.pos.x - departure.x, r.pos.y - departure.y, r.pos.z - departure.z);
        if (d_dep <= 2.0) {
            dep_frame = r.frame;
            dep_obj_id = r.object_id;
            dep_ball = r.object_name;
            land_streak = 0;
            continue;
        }
        if (dep_frame >= 0) {
            const double xz = std::hypot(r.pos.x - landing.x, r.pos.z - landing.z);
            if (xz <= rad && std::abs(r.pos.y - landing.y) <= 0.5 && r.pos.y < departure.y - 1.0) {
                if (land_streak == 0) land_start = r.frame;
                if (++land_streak >= 3) {
                    res.status = "passed";
                    res.departure_frame = dep_frame;
                    res.landing_frame = land_start;
                    res.confirmed_frame = r.frame;
                    res.ball = dep_ball;
                    return res;
                }
            } else {
                land_streak = 0;
            }
        }
    }
    res.reason = dep_frame < 0 ? "ball never departed launch zone" : "ball did not hold inside landing zone for 3 frames";
    return res;
}

std::string GameplayInspectReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
    for (const auto& c : contracts) {
        yyjson_mut_val* o = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), o, "id", c.id.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), o, "status", c.status.c_str());
        yyjson_mut_obj_add_int(doc.get(), o, "sector", c.sector);
        if (c.frame >= 0) yyjson_mut_obj_add_int(doc.get(), o, "frame", c.frame);
        if (!c.reason.empty()) yyjson_mut_obj_add_strcpy(doc.get(), o, "reason", c.reason.c_str());
        yyjson_mut_arr_append(arr, o);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "contracts", arr);
    return doc.dump(pretty ? YYJSON_WRITE_PRETTY : 0);
}

GameplayInspectReport inspect_gameplay_contracts(
    const std::filesystem::path& run_dir,
    yyjson_val* contracts_spec,
    int sector,
    std::optional<int> finish_frame) {
    GameplayInspectReport rep;
    if (!contracts_spec || !yyjson_is_obj(contracts_spec)) return rep;
    yyjson_val* carr = yyjson_obj_get(contracts_spec, "contracts");
    if (!carr || !yyjson_is_arr(carr) || yyjson_arr_size(carr) == 0) return rep;

    // Parse All_Gameplay events from run.log
    std::vector<std::pair<int, std::string>> events;
    std::vector<int> cp_frames;
    if (std::filesystem::is_regular_file(run_dir / "run.log")) {
        std::ifstream lf(run_dir / "run.log");
        std::string line;
        std::regex ev_re(R"(^\[(\d+)\]\s+.+?#\d+\s+sends\s+\"([^\"]+)\"\s+to\s+All_Gameplay)");
        std::smatch m;
        while (std::getline(lf, line)) {
            if (std::regex_search(line, m, ev_re)) {
                const int f = std::stoi(m[1].str());
                const std::string ev = m[2].str();
                if (!finish_frame.has_value() || f <= *finish_frame) {
                    events.emplace_back(f, ev);
                    if (ev == "Checkpoint reached") cp_frames.push_back(f);
                }
            }
        }
    }

    std::vector<TraceRow> trace;
    if (std::filesystem::is_regular_file(run_dir / "steer.csv")) {
        trace = read_trace_csv(run_dir / "steer.csv");
    }

    auto sector_at = [&](int frame) {
        int s = sector;
        for (int cf : cp_frames) {
            if (frame > cf) ++s;
        }
        return s;
    };

    std::map<std::string, ContractResult> by_id;
    bool any_failed = false;
    std::size_t i = 0, m = 0;
    yyjson_val* cv = nullptr;
    yyjson_arr_foreach(carr, i, m, cv) {
        ContractResult cr;
        cr.id = std::string(btk::core::json_str(cv, "id").value_or("c_" + std::to_string(i)));
        cr.sector = static_cast<int>(btk::core::json_int(cv, "sector").value_or(1));
        if (cr.sector < sector) {
            cr.status = "skipped";
            by_id[cr.id] = cr;
            rep.contracts.push_back(cr);
            continue;
        }
        const std::string kind(btk::core::json_str(cv, "kind").value_or(""));
        if (kind == "message" || yyjson_obj_get(cv, "event")) {
            const std::string want(btk::core::json_str(cv, "event").value_or(""));
            for (const auto& [f, ev] : events) {
                if (ev == want && sector_at(f) == cr.sector) {
                    cr.status = "passed";
                    cr.frame = f;
                    break;
                }
            }
            if (cr.status != "passed") cr.reason = "event '" + want + "' not observed in sector " + std::to_string(cr.sector);
        } else if (kind == "passage" || yyjson_obj_get(cv, "position")) {
            btk::core::Vec3d pos{};
            if (yyjson_val* pv = yyjson_obj_get(cv, "position"); pv && yyjson_is_arr(pv) && yyjson_arr_size(pv) >= 3) {
                pos = {yyjson_get_num(yyjson_arr_get(pv, 0)),
                       yyjson_get_num(yyjson_arr_get(pv, 1)),
                       yyjson_get_num(yyjson_arr_get(pv, 2))};
            }
            const double rad = btk::core::json_num(cv, "radius").value_or(4.0);
            const std::string want_ball = "Ball_" + std::string(btk::core::json_str(cv, "ball").value_or("Wood"));
            for (const auto& r : trace) {
                if (finish_frame.has_value() && r.frame > *finish_frame) break;
                if (sector_at(r.frame) != cr.sector) continue;
                const double d = std::hypot(r.pos.x - pos.x, r.pos.y - pos.y, r.pos.z - pos.z);
                if (d <= rad) {
                    if (!r.object_name.empty() && r.object_name != want_ball) {
                        cr.status = "failed";
                        cr.reason = "passage crossed with " + r.object_name + " instead of " + want_ball;
                        break;
                    }
                    cr.status = "passed";
                    cr.frame = r.frame;
                    break;
                }
            }
            if (cr.status != "passed" && cr.reason.empty()) cr.reason = "ball never entered passage radius";
        } else {
            cr.status = "skipped";
        }

        // Check `after` dependencies
        if (cr.status == "passed") {
            if (yyjson_val* after = yyjson_obj_get(cv, "after"); after && yyjson_is_arr(after)) {
                std::size_t ai = 0, am = 0;
                yyjson_val* av = nullptr;
                yyjson_arr_foreach(after, ai, am, av) {
                    if (!yyjson_is_str(av)) continue;
                    const std::string dep(yyjson_get_str(av));
                    auto it = by_id.find(dep);
                    if (it != by_id.end() && it->second.status != "skipped") {
                        if (it->second.status != "passed" || it->second.frame > cr.frame) {
                            cr.status = "failed";
                            cr.reason = "dependency '" + dep + "' not satisfied before frame " + std::to_string(cr.frame);
                            break;
                        }
                    }
                }
            }
        }
        if (cr.status == "failed") any_failed = true;
        by_id[cr.id] = cr;
        rep.contracts.push_back(std::move(cr));
    }

    rep.status = any_failed ? "failed" : "passed";
    return rep;
}

ElevatorSummary summarize_elevator_trace(
    const std::filesystem::path& physics_csv,
    std::string_view entity_name,
    btk::core::Vec3d rest_position,
    double rise) {
    ElevatorSummary s;
    s.expected_bottom_y = rest_position.y;
    s.expected_top_y = rest_position.y + rise;
    s.min_y = std::numeric_limits<double>::infinity();
    s.max_y = -std::numeric_limits<double>::infinity();

    std::ifstream in(physics_csv);
    if (!in) return s;
    std::string line;
    bool hdr = true;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        if (hdr) { hdr = false; continue; }
        auto cols = split_csv_line(line);
        if (cols.size() < 19 || cols[2] != entity_name) continue;
        try {
            // m0..m15 at cols[3..18]; up_y = m5 (cols[8]); pos = m12,m13,m14 (cols[15..17])
            const double up_y = std::stod(cols[8]);
            const double px = std::stod(cols[15]);
            const double py = std::stod(cols[16]);
            const double pz = std::stod(cols[17]);
            s.min_y = std::min(s.min_y, py);
            s.max_y = std::max(s.max_y, py);
            s.min_up_y = std::min(s.min_up_y, up_y);
            s.max_xz_drift = std::max(s.max_xz_drift, std::hypot(px - rest_position.x, pz - rest_position.z));
            ++s.samples;
        } catch (...) {
        }
    }
    if (s.samples > 0) {
        s.reached_bottom = std::abs(s.min_y - s.expected_bottom_y) <= 0.25;
        s.reached_top = std::abs(s.max_y - s.expected_top_y) <= 0.35;
    } else {
        s.min_y = s.max_y = 0.0;
    }
    return s;
}

} // namespace btk::verify
