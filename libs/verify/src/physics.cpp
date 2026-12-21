#include "btk/verify/physics.hpp"
#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/machine.hpp"
#include "btk/core/process.hpp"
#include "btk/core/project.hpp"
#include "btk/runtime/harness.hpp"
#include "btk/verify/suites.hpp"
#include "btk/verify/traces.hpp"
#include <algorithm>
#include <charconv>
#include <fstream>
#include <map>
#include <numbers>
#include <array>
#include <limits>
#include <regex>
#include <cmath>
#include <sstream>
#include <iomanip>
#include <set>
#include <stdexcept>

namespace btk::verify {
namespace fs = std::filesystem;
namespace {
double closest_fraction(core::Vec3d p, core::Vec3d q) {
    auto d = v_sub(q, p);
    double len2 = v_dot(d, d);
    return len2 > 0 ? std::clamp(-v_dot(p, d) / len2, 0., 1.) : 0.;
}
} // namespace

Passage measure_passage(const std::vector<TraceRow>& rows, const std::string& ball, core::Vec3d entry,
                        core::Vec3d exit, double radius, int stall_frames) {
    if (radius <= 0 || v_dist(entry, exit) <= 2 * radius || stall_frames < 2)
        throw std::invalid_argument("invalid passage");
    Passage result;
    const TraceRow* prev = nullptr;
    core::Vec3d anchor{};
    int stalled = 0;
    for (const auto& row : rows) {
        if (row.object_name != "Ball_" + ball || row.object_id <= 0 || !std::isfinite(v_len(row.pos)) ||
            (prev && (row.object_id != prev->object_id || row.frame != prev->frame + 1)))
            return result;
        auto start = prev ? prev->pos : row.pos;
        auto closest = [&](core::Vec3d center) {
            return closest_fraction(v_sub(start, center), v_sub(row.pos, center));
        };
        double t = closest(entry), u = closest(exit);
        bool entered = result.entry >= 0;
        if (!entered && v_dist(v_lerp(start, row.pos, t), entry) <= radius) result.entry = row.frame;
        if (result.entry >= 0) {
            if ((entered || u > t) && v_dist(v_lerp(start, row.pos, u), exit) <= radius) {
                result.exit = row.frame;
                result.outcome = "pass";
                return result;
            }
            // Original camera: up is +X, right is -Z. A fall or idle input
            // does not establish a block, even if the exit was never visited.
            int k = row.keymask;
            core::Vec3d push{double((k & 1) - ((k >> 1) & 1)), 0., double(((k >> 2) & 1) - ((k >> 3) & 1))};
            auto delta = v_sub(exit, row.pos);
            if (v_dot(push, delta) <= 0 || v_dist(row.pos, entry) > v_dist(entry, exit) + radius)
                stalled = 0;
            else {
                if (!stalled || v_dist(anchor, row.pos) > 0.25) {
                    anchor = row.pos;
                    stalled = 0;
                }
                result.pushing = std::max(result.pushing, ++stalled);
            }
        }
        prev = &row;
    }
    if (stalled >= stall_frames) result.outcome = "blocked";
    return result;
}

namespace {
using Axes = std::array<core::Vec3d, 3>;

bool rigid(Axes& axes) {
    for (auto& axis : axes)
        if (std::abs(v_len(axis) - 1.) > 0.001) return false;
    auto x = v_unit(axes[0]);
    auto z = v_unit(v_cross(x, axes[1]));
    auto y = v_cross(z, x);
    if (v_dist(z, axes[2]) > 0.001 || v_dist(y, axes[1]) > 0.001) return false;
    axes = {x, y, z};
    return true;
}

// The translation is linear and the basis follows the shortest rigid turn.
// Every point on the box moves at most |delta| + angle * corner_radius
// per frame relative to the ball. Bound the gap missed between samples.
std::optional<Approach> sweep_box(core::Vec3d p, core::Vec3d q, const Axes& from, const Axes& to,
                                  core::Vec3d half, double radius, int frame) {
    core::Vec3d axis{};
    double trace = 0;
    for (size_t i = 0; i < 3; ++i) {
        axis = v_add(axis, v_cross(from[i], to[i]));
        trace += v_dot(from[i], to[i]);
    }
    double angle = std::atan2(v_len(axis), trace - 1.);
    if (angle > 3.14159) return {}; // Ambiguous half turn.
    axis = v_unit(axis);
    double travel = v_dist(p, q) + angle * v_len(half);
    if (!std::isfinite(travel) || travel > 40) return {};
    int steps = std::max(1, int(std::ceil(travel / 0.01)));
    Approach best{0, std::numeric_limits<double>::infinity(), travel / (2 * steps)};
    for (int i = 0; i <= steps; ++i) {
        double t = double(i) / steps;
        // Rotate the relative point backwards into the first box frame.
        auto r = v_lerp(p, q, t);
        double c = std::cos(t * angle), s = std::sin(t * angle);
        r = v_add(v_add(v_scale(r, c), v_scale(v_cross(axis, r), -s)),
                  v_scale(axis, (1 - c) * v_dot(axis, r)));
        double x = std::abs(v_dot(r, from[0])) - half.x;
        double y = std::abs(v_dot(r, from[1])) - half.y;
        double z = std::abs(v_dot(r, from[2])) - half.z;
        double gap = std::hypot(std::max(x, 0.), std::max(y, 0.), std::max(z, 0.)) +
                     std::min(0., std::max({x, y, z})) - radius;
        if (gap < best.gap) {
            best.frame = frame + t;
            best.gap = gap;
        }
    }
    return best;
}
} // namespace

// Machine meshes bake yaw into vertices. The resting entity basis is identity.
// Measure translation in world units, or signed twist in degrees if pivot is set.
std::optional<MotionRange> measure_motion(std::istream& csv, const std::string& body, int first, int last,
                                        core::Vec3d origin, core::Vec3d axis, std::optional<core::Vec3d> pivot,
                                        double low, double high) {
    if (first<0 || last<=first || v_len(axis)<1e-6 || !std::isfinite(v_len(axis)) || !(low<high))
        throw std::invalid_argument("invalid mechanism axis, frame window or cycle thresholds");
    axis=v_unit(axis);
    std::string line;
    if (!std::getline(csv,line) || !line.starts_with("frame,id,name,m0,")) return {};
    MotionRange out{};
    out.minimum=std::numeric_limits<double>::infinity();
    out.maximum=-out.minimum;
    out.drift_frame=out.tilt_frame=first;
    int next=first;
    long long owner=0;
    bool armed=false, raised=false;
    constexpr double degrees=180./std::numbers::pi;
    while (std::getline(csv,line)) {
        int frame;
        long long id;
        char sep;
        std::string name;
        std::istringstream row(line);
        if (!(row>>frame>>sep) || sep!=',' || !(row>>id>>sep) || sep!=',' || !(row>>std::quoted(name))) return {};
        if (name!=body || frame<first || frame>last) continue;
        if (frame!=next++ || id<=0 || (owner && id!=owner)) return {};
        owner=id;
        double m[16];
        for (auto& v:m) if (!(row>>sep>>v) || sep!=',' || !std::isfinite(v)) return {};
        if (m[3]!=0 || m[7]!=0 || m[11]!=0 || m[15]!=1) return {};
        Axes basis{{{m[0],m[1],m[2]},{m[4],m[5],m[6]},{m[8],m[9],m[10]}}};
        if (!rigid(basis)) return {};
        auto rotate=[&](core::Vec3d p) {
            return v_add(v_scale(basis[0],p.x),v_add(v_scale(basis[1],p.y),v_scale(basis[2],p.z)));
        };
        core::Vec3d center{m[12],m[13],m[14]};
        auto delta=v_sub(center,origin);
        double value=v_dot(delta,axis);
        double drift=v_len(v_sub(delta,v_scale(axis,value)));
        double trace=basis[0].x+basis[1].y+basis[2].z;
        double cosine=(trace-1)*.5;
        if (pivot) {
            drift=v_dist(v_add(center,rotate(v_sub(*pivot,origin))),*pivot);
            cosine=v_dot(axis,rotate(axis));
            core::Vec3d skew{basis[1].z-basis[2].y,basis[2].x-basis[0].z,basis[0].y-basis[1].x};
            if (cosine < -0.999999) return {};
            value=std::atan2(v_dot(axis,skew),trace-cosine)*degrees;
        }
        double tilt=std::acos(std::clamp(cosine,-1.,1.))*degrees;
        if (!std::isfinite(value) || !std::isfinite(drift)) return {};
        if (value<out.minimum) {out.minimum=value;out.min_frame=frame;}
        if (value>out.maximum) {out.maximum=value;out.max_frame=frame;}
        if (drift>out.drift) {out.drift=drift;out.drift_frame=frame;}
        if (tilt>out.tilt) {out.tilt=tilt;out.tilt_frame=frame;}
        if (value<=low) {
            if (raised) ++out.cycles;
            armed=true;
            raised=false;
        } else if (armed && value>=high) raised=true;
    }
    if (next!=last+1 || !csv.eof()) return {};
    return out;
}

std::optional<ResetCheckResult> measure_reset(
    std::istream& csv, const std::string& body, core::Vec3d rest_pos,
    int actuate_first, int actuate_last,
    int reset_first, int reset_last,
    double pos_tol, double angle_tol, int settle_frames,
    std::optional<std::pair<int, int>> reactuate) {
    if (actuate_first < 0 || actuate_last <= actuate_first ||
        reset_first < actuate_first || reset_last <= reset_first ||
        pos_tol < 0.0 || angle_tol < 0.0 || settle_frames < 1)
        throw std::invalid_argument("invalid reset verification parameters");
    if (reactuate && (reactuate->first < reset_first || reactuate->second <= reactuate->first))
        throw std::invalid_argument("invalid reactuate frame window");

    std::string line;
    if (!std::getline(csv, line) || !line.starts_with("frame,id,name,m0,")) return {};

    const int min_f = actuate_first;
    const int max_f = reactuate ? std::max(reset_last, reactuate->second) : reset_last;
    ResetCheckResult out{};
    out.actuate_frame = actuate_first;
    out.reactuate_frame = reactuate ? reactuate->first : -1;

    int expected = min_f;
    long long owner = 0;
    int cur_streak = 0;
    double cur_max_pos = 0.0, cur_max_ang = 0.0;
    bool settled = false;
    constexpr double kDeg = 180.0 / std::numbers::pi;

    while (std::getline(csv, line)) {
        int frame;
        long long id;
        char sep;
        std::string name;
        std::istringstream row(line);
        if (!(row >> frame >> sep) || sep != ',' || !(row >> id >> sep) || sep != ',' || !(row >> std::quoted(name)))
            return {};
        if (name != body || frame < min_f || frame > max_f) continue;
        if (frame != expected++ || id <= 0 || (owner && id != owner)) return {};
        owner = id;
        double m[16];
        for (auto& v : m)
            if (!(row >> sep >> v) || sep != ',' || !std::isfinite(v)) return {};
        if (m[3] != 0 || m[7] != 0 || m[11] != 0 || m[15] != 1) return {};
        Axes basis{{{m[0], m[1], m[2]}, {m[4], m[5], m[6]}, {m[8], m[9], m[10]}}};
        if (!rigid(basis)) return {};

        const core::Vec3d center{m[12], m[13], m[14]};
        const double pos_dev = v_dist(center, rest_pos);
        const double trace = basis[0].x + basis[1].y + basis[2].z;
        const double ang_deg = std::acos(std::clamp((trace - 1.0) * 0.5, -1.0, 1.0)) * kDeg;

        if (frame >= actuate_first && frame <= actuate_last) {
            if (pos_dev > out.peak_pos_dev || (pos_dev == out.peak_pos_dev && ang_deg > out.peak_angle_deg)) {
                out.actuate_frame = frame;
            }
            out.peak_pos_dev = std::max(out.peak_pos_dev, pos_dev);
            out.peak_angle_deg = std::max(out.peak_angle_deg, ang_deg);
        }
        if (frame >= reset_first && frame <= reset_last) {
            if (pos_dev <= pos_tol && ang_deg <= angle_tol) {
                if (cur_streak == 0) {
                    cur_max_pos = pos_dev;
                    cur_max_ang = ang_deg;
                } else {
                    cur_max_pos = std::max(cur_max_pos, pos_dev);
                    cur_max_ang = std::max(cur_max_ang, ang_deg);
                }
                ++cur_streak;
                if (cur_streak >= settle_frames && !settled) {
                    settled = true;
                    out.settled_frame = frame - settle_frames + 1;
                    out.reset_pos_dev = cur_max_pos;
                    out.reset_angle_deg = cur_max_ang;
                }
                out.settled_streak = std::max(out.settled_streak, cur_streak);
            } else {
                cur_streak = 0;
            }
        }
        if (reactuate && frame >= reactuate->first && frame <= reactuate->second) {
            if (pos_dev > out.reactuate_pos_dev ||
                (pos_dev == out.reactuate_pos_dev && ang_deg > out.reactuate_angle_deg)) {
                out.reactuate_frame = frame;
            }
            out.reactuate_pos_dev = std::max(out.reactuate_pos_dev, pos_dev);
            out.reactuate_angle_deg = std::max(out.reactuate_angle_deg, ang_deg);
        }
    }
    if (expected != max_f + 1 || !csv.eof()) return {};
    return out;
}

VanillaScriptsAudit audit_vanilla_scripts(const std::filesystem::path& scripts_json) {
    VanillaScriptsAudit audit;
    auto rules_text = core::load_asset_text("specs/script_rules.json");
    if (!rules_text) throw std::runtime_error("missing embedded script_rules.json");
    auto rules = core::JsonDoc::parse(*rules_text);
    std::set<std::string> retail_dlls;
    size_t i = 0, n = 0;
    yyjson_val* item = nullptr;
    yyjson_arr_foreach(yyjson_obj_get(rules.root(), "retail_stock_dlls"), i, n, item) {
        if (yyjson_is_str(item)) retail_dlls.emplace(yyjson_get_str(item), yyjson_get_len(item));
    }
    auto* bbs = yyjson_obj_get(rules.root(), "building_blocks");
    auto check_bb = [&](const char* name, std::vector<std::string>& out_findings) {
        auto* bb = bbs ? yyjson_obj_get(bbs, name) : nullptr;
        auto dll = core::json_str(bb, "dll");
        if (!bb || !dll || !retail_dlls.contains(std::string(*dll))) {
            out_findings.push_back(std::string("non-retail building block: ") + name);
            return false;
        }
        return true;
    };

    auto doc = core::JsonDoc::parse_file(scripts_json);
    auto* list = yyjson_obj_get(doc.root(), "scripts");
    if (!list || !yyjson_is_arr(list)) {
        audit.status = "failed";
        audit.findings.push_back("scripts.json missing scripts array");
        return audit;
    }

    yyjson_arr_foreach(list, i, n, item) {
        if (core::json_str(item, "kind") != "machine") continue;
        const auto m = core::Machine::parse(item);
        const auto analysis = core::analyze_machine(m);
        VanillaMachineCheck chk;
        chk.id = m.id;
        chk.vanilla_compatible = analysis.vanilla_compatible;
        chk.has_reset = analysis.has_reset;
        chk.findings = analysis.findings;

        bool bbs_ok = check_bb("Physicalize", chk.findings);
        for (const auto& j : m.joints) {
            if (j.kind == "hinge") {
                bbs_ok &= check_bb("Set Physics Hinge", chk.findings);
                bbs_ok &= check_bb("Set Orientation", chk.findings);
            } else if (j.kind == "slider") {
                bbs_ok &= check_bb("Set Physics Slider", chk.findings);
            } else if (j.kind == "ball") {
                bbs_ok &= check_bb("Set Physics Ball Joint", chk.findings);
            }
        }
        if (!m.springs.empty()) bbs_ok &= check_bb("Set Physics Spring", chk.findings);
        for (const auto& d : m.drives) {
            bbs_ok &= check_bb("Physics WakeUp", chk.findings);
            bbs_ok &= check_bb(d.kind == "force" ? "SetPhysicsForce" : "Physics Impulse", chk.findings);
        }
        if (m.trigger || m.reset) bbs_ok &= check_bb("Proximity", chk.findings);
        if (m.reset || m.reset_on_death) {
            bbs_ok &= check_bb("Identity", chk.findings);
            bbs_ok &= check_bb("Set Position", chk.findings);
            bbs_ok &= check_bb("Set Orientation", chk.findings);
        }
        if (m.reset_on_death) bbs_ok &= check_bb("Wait Message", chk.findings);

        if (!bbs_ok || !analysis.disconnected_bodies.empty()) chk.vanilla_compatible = false;
        if (!chk.vanilla_compatible) {
            audit.status = "failed";
            for (const auto& f : chk.findings) audit.findings.push_back(m.id + ": " + f);
        }
        audit.machines.push_back(std::move(chk));
    }
    return audit;
}

// Sweep the relative center trajectory. IVP poses are sampled after each step,
// so a crossing between two non-overlapping endpoint samples still counts.
std::optional<Approach> closest_approach(std::istream& csv, const std::string& a, const std::string& b,
                                         int first, int last, double radii,
                                         std::optional<core::Vec3d> half_box) {
    if (half_box && std::min({half_box->x, half_box->y, half_box->z}) <= 0)
        throw std::invalid_argument("expected positive box half extents");
    Axes axes{}, last_axes{};
    double error = 0;
    if (a == b || first < 0 || last <= first || radii <= 0) throw std::invalid_argument("invalid sweep");
    std::string line;
    int frame = first;
    long long ids[2] = {};
    std::optional<core::Vec3d> centers[2], previous;
    std::optional<Approach> best;
    if (!std::getline(csv, line) || !line.starts_with("frame,id,name,m0,")) return {};
    while (std::getline(csv, line)) {
        int f = 0;
        if (std::from_chars(line.data(), line.data() + line.size(), f).ec != std::errc{}) return {};
        if (f < first) continue;
        if (f > last) break;
        if (f != frame) {
            if (f != frame + 1 || !centers[0] || !centers[1]) return {};
            frame = f;
            centers[0].reset();
            centers[1].reset();
        }
        std::istringstream row(line);
        long long id;
        char sep;
        std::string name;
        if (!(row >> f >> sep) || sep != ',' || !(row >> id >> sep) || sep != ',' ||
            !(row >> std::quoted(name)))
            return {};
        if (name != a && name != b) continue;
        int k = name == a ? 0 : 1;
        if (centers[k] || id <= 0 || (ids[k] && id != ids[k])) return {};
        ids[k] = id;
        double m[16];
        for (auto& value : m)
            if (!(row >> sep >> value) || sep != ',' || !std::isfinite(value)) return {};
        if (k == 1 && half_box) {
            for (size_t i = 0; i < 3; ++i) axes[i] = {m[4 * i], m[4 * i + 1], m[4 * i + 2]};
            if (!rigid(axes)) return {};
        }
        centers[k] = core::Vec3d{m[12], m[13], m[14]};
        if (!centers[0] || !centers[1]) continue;
        auto p = v_sub(*centers[0], *centers[1]);
        if (previous && half_box) {
            auto hit = sweep_box(*previous, p, last_axes, axes, *half_box, radii, frame - 1);
            if (!hit) return {};
            error = std::max(error, hit->error);
            if (!best || hit->gap < best->gap) best = hit;
        } else if (previous) {
            double t = closest_fraction(*previous, p);
            double gap = v_len(v_lerp(*previous, p, t)) - radii;
            if (!best || gap < best->gap) best = Approach{frame - 1 + t, gap};
        }
        last_axes = axes;
        previous = p;
    }
    if (frame != last || !centers[0] || !centers[1]) return {};
    if (best) best->error = error;
    return best;
}

PuzzleTrace check_puzzle_trace(const Playback& trace, int frames, const std::string& id,
                               const std::vector<std::string>& presses, bool solved,
                               const std::vector<std::string>& drives) {
    PuzzleTrace out;
    auto finish = [&](std::string status, std::string why) {
        out.status = status;
        out.reason = why;
        return out;
    };
    std::map<std::string, std::string> targets;
    std::set<std::string> locked, fired;
    for (const auto& name : drives)
        if (!targets.emplace(name + "_Fired", name).second || name.empty())
            throw std::invalid_argument("empty or duplicate puzzle drive");
    auto lock = id + ".locked.", press = id + ".press.";
    size_t index = 0;
    int last = -1;
    for (const auto& event : trace.signals) {
        if (event.recipient != "Script_Dispatcher") continue;
        const auto& name = event.name;
        if (!name.starts_with(id + ".") && !targets.contains(name)) continue;
        out.events.push_back(event);
        if (event.frame < last || event.frame < 0 || event.frame > frames)
            return finish("inconclusive", "invalid event timeline");
        last = event.frame;
        if (name.starts_with(lock)) {
            if (!locked.insert(name.substr(lock.size())).second || out.solved >= 0)
                return finish("failed", "unexpected relock");
        } else if (name == id + ".armed") {
            if (out.armed >= 0) return finish("failed", "duplicate activation");
            out.armed = last;
        } else if (name.starts_with(press)) {
            if (out.armed < 0 || out.solved >= 0 || index >= presses.size() || name != press + presses[index])
                return finish("failed", "unexpected press " + name);
            ++index;
        } else if (name == id + ".solved") {
            if (!solved || out.solved >= 0 || out.armed < 0 || index != presses.size() || !index)
                return finish("failed", "premature or unexpected solution");
            out.solved = last;
        } else if (targets.contains(name)) {
            auto& gate = targets.at(name);
            if (out.solved < 0 || !locked.contains(gate) || !fired.insert(gate).second)
                return finish("failed", "unexpected drive " + gate);
        }
    }
    if (trace.frames != frames || out.armed < 0)
        return finish("inconclusive", "missing activation or incomplete trace");
    for (const auto& gate : drives)
        if (!locked.contains(gate)) return finish("inconclusive", "missing lock " + gate);
    if (index != presses.size() || solved != (out.solved >= 0) || (solved && fired.size() != drives.size()))
        return finish("failed", "incomplete press, solution or drive sequence");
    return finish("passed", "observed expected presses, solution and drive state");
}

Playback read_playback(std::istream& log) {
    Playback trace;
    std::string line;
    while (std::getline(log, line)) {
        if (line.starts_with("Frames: ")) {
            std::from_chars(line.data() + 8, line.data() + line.size(), trace.frames);
            continue;
        }
        if (!line.starts_with("[")) continue;
        auto start = line.find(" sends \"");
        if (start == std::string::npos) continue;
        start += 8;
        auto end = line.find("\" to ", start);
        if (end == std::string::npos) continue;
        int frame = 0;
        auto first = line.find_first_not_of(' ', 1);
        if (first >= start) continue;
        auto [p, ec] = std::from_chars(line.data() + first, line.data() + start, frame);
        if (ec != std::errc{} || *p != ']') continue;
        auto target = line.substr(end + 5);
        if (target.ends_with('\r')) target.pop_back();
        target.resize(std::min(target.size(), target.rfind('#')));
        trace.signals.push_back({frame, line.substr(start, end - start), target});
    }
    return trace;
}

GuardHit observe_guard(const Playback& trace, const std::string& before, const std::string& target,
                       int occurrence) {
    if (occurrence < 1 || before == target) throw std::invalid_argument("invalid shortcut guard");
    GuardHit hit;
    for (const auto& e : trace.signals) {
        if (e.recipient == "All_Sound") continue;
        if (e.name == "Ball Off") hit.prerequisite = -1;
        if (e.name == before) hit.prerequisite = e.frame;
        if (e.name == target && --occurrence == 0) {
            hit.target = e.frame;
            break;
        }
    }
    return hit;
}

namespace {
using Val = yyjson_val;
void fields(Val* obj, std::initializer_list<std::string_view> keys) {
    if (!yyjson_is_obj(obj)) throw std::runtime_error("expected physics suite object");
    size_t i, n;
    Val *k, *v;
    std::set<std::string_view> seen;
    yyjson_obj_foreach(obj, i, n, k, v) {
        std::string_view name = yyjson_get_str(k);
        if (!seen.insert(name).second || std::find(keys.begin(), keys.end(), name) == keys.end())
            throw std::runtime_error("unknown or duplicate physics field: " + std::string(name));
    }
}
std::string required(Val* obj, const char* key) {
    auto s = core::json_str(obj, key);
    if (!s || s->empty()) throw std::runtime_error(std::string("missing string: ") + key);
    return std::string(*s);
}
int number(Val* obj, const char* key, int min, int max) {
    auto v = yyjson_obj_get(obj, key);
    if (!yyjson_is_int(v) || yyjson_get_sint(v) < min || yyjson_get_sint(v) > max)
        throw std::runtime_error(std::string("expected in-range integer: ") + key);
    return static_cast<int>(yyjson_get_sint(v));
}
std::vector<Val*> items(Val* obj, const char* key) {
    auto arr = yyjson_obj_get(obj, key);
    if (!arr) return {};
    if (!yyjson_arr_size(arr)) throw std::runtime_error(std::string("expected nonempty array: ") + key);
    std::vector<Val*> out;
    size_t i, n;
    Val* v;
    yyjson_arr_foreach(arr, i, n, v) out.push_back(v);
    return out;
}
void put(yyjson_mut_doc* doc, yyjson_mut_val* obj, const char* key, const std::string& value) {
    yyjson_mut_obj_add_strcpy(doc, obj, key, value.c_str());
}
struct Checks {
    yyjson_mut_doc* doc;
    yyjson_mut_val* array;
    std::string status = "passed";
    yyjson_mut_val* add(const char* type, Val* rule) {
        auto o = yyjson_mut_arr_add_obj(doc, array);
        put(doc, o, "type", type);
        yyjson_mut_obj_add_val(doc, o, "rule", yyjson_val_mut_copy(doc, rule));
        return o;
    }
    void finish(yyjson_mut_val* o, const std::string& result, const std::string& reason) {
        put(doc, o, "status", result);
        put(doc, o, "reason", reason);
        if (status == "passed" || result == "failed") status = result;
    }
};
void puzzle(Checks& checks, Val* rule, const Playback& trace, int frames) {
    fields(rule, {"id", "presses", "solved", "drives"});
    auto list = [&](const char* key) {
        auto arr = yyjson_obj_get(rule, key);
        if (!yyjson_is_arr(arr)) throw std::invalid_argument(std::string("expected array ") + key);
        std::vector<std::string> values;
        size_t i, n;
        Val* v;
        yyjson_arr_foreach(arr, i, n, v) {
            if (!yyjson_is_str(v) || !yyjson_get_len(v)) throw std::invalid_argument("empty puzzle event");
            values.emplace_back(yyjson_get_str(v), yyjson_get_len(v));
        }
        return values;
    };
    auto solved = core::json_bool(rule, "solved");
    if (!solved) throw std::invalid_argument("expected solved boolean");
    auto r = check_puzzle_trace(trace, frames, required(rule, "id"), list("presses"), *solved, list("drives"));
    auto o = checks.add("puzzle", rule);
    auto events = yyjson_mut_obj_add_arr(checks.doc, o, "events");
    for (auto& e : r.events) {
        auto v = yyjson_mut_arr_add_obj(checks.doc, events);
        yyjson_mut_obj_add_int(checks.doc, v, "frame", e.frame);
        put(checks.doc, v, "name", e.name);
    }
    checks.finish(o, r.status, r.reason);
}
void timing(Checks& checks, Val* rule, const Playback& trace, int frames) {
    fields(rule, {"from", "to", "min", "max", "recipient"});
    auto from = required(rule, "from"), to = required(rule, "to");
    if (from == to) throw std::runtime_error("timing needs distinct signals");
    int lo = number(rule, "min", 0, frames), hi = number(rule, "max", lo, frames);
    auto recipient = yyjson_obj_get(rule, "recipient") ? required(rule, "recipient") : "";
    auto o = checks.add("timing", rule);
    auto pairs = yyjson_mut_obj_add_arr(checks.doc, o, "pairs");
    int open = -1, count = 0;
    std::string error;
    for (const auto& e : trace.signals) {
        if (recipient.empty() ? e.recipient == "All_Sound" : e.recipient != recipient) continue;
        if (e.name == from) {
            if (open >= 0) {
                error = "retrigger before completion";
                break;
            }
            open = e.frame;
        } else if (e.name == to) {
            if (open < 0) {
                error = "unexpected completion";
                break;
            }
            auto pair = yyjson_mut_arr_add_obj(checks.doc, pairs);
            yyjson_mut_obj_add_int(checks.doc, pair, "start", open);
            yyjson_mut_obj_add_int(checks.doc, pair, "end", e.frame);
            int dt = e.frame - open;
            yyjson_mut_obj_add_int(checks.doc, pair, "elapsed", dt);
            if (dt < lo || dt > hi) {
                error = "outside timing window";
                break;
            }
            ++count;
            open = -1;
        }
    }
    if (trace.frames != frames || trace.signals.empty())
        checks.finish(o, "inconclusive", "missing playback evidence");
    else if (!error.empty())
        checks.finish(o, "failed", error);
    else if (open >= 0 || !count)
        checks.finish(o, "failed", "missing signal");
    else
        checks.finish(o, "passed", "all cycles in range");
}

double scalar(Val* obj, const char* key) {
    auto v = yyjson_obj_get(obj, key);
    if (!yyjson_is_num(v) || !std::isfinite(yyjson_get_num(v)))
        throw std::runtime_error(std::string("expected number: ") + key);
    return yyjson_get_num(v);
}
core::Vec3d vector3(Val* obj, const char* key);
void clearance(Checks& checks, Val* rule, const fs::path& folder, int frames) {
    fields(rule, {"a", "b", "first", "last", "radius_a", "radius_b", "half_box_b", "min_gap", "max_gap"});
    int first = number(rule, "first", 0, frames), last = number(rule, "last", first + 1, frames);
    std::optional<core::Vec3d> box;
    if (yyjson_obj_get(rule, "half_box_b")) box = vector3(rule, "half_box_b");
    if (box && yyjson_obj_get(rule, "radius_b")) throw std::invalid_argument("choose one body B shape");
    double ra = scalar(rule, "radius_a"), rb = box ? 0. : scalar(rule, "radius_b"),
           minimum = scalar(rule, "min_gap");
    bool contact = yyjson_obj_get(rule, "max_gap");
    double maximum = contact ? scalar(rule, "max_gap") : minimum;
    if (ra <= 0 || (!box && rb <= 0) || maximum < minimum)
        throw std::runtime_error("invalid clearance range");
    std::ifstream log(folder / "physics.csv");
    auto result =
        closest_approach(log, required(rule, "a"), required(rule, "b"), first, last, ra + rb, box);
    auto o = checks.add(box ? "swept_box" : "swept_spheres", rule);
    if (!result) return checks.finish(o, "inconclusive", "missing, ambiguous or discontinuous body poses");
    yyjson_mut_obj_add_real(checks.doc, o, "closest_frame", result->frame);
    yyjson_mut_obj_add_real(checks.doc, o, "gap", result->gap);
    yyjson_mut_obj_add_real(checks.doc, o, "gap_error_bound", result->error);
    if (result->gap < minimum)
        checks.finish(o, "failed", "insufficient clearance");
    else if (contact && result->gap - result->error > maximum)
        checks.finish(o, "failed", "bodies never close enough");
    else if (result->gap - result->error < minimum || (contact && result->gap > maximum))
        checks.finish(o, "inconclusive", "threshold within interpolation error");
    else
        checks.finish(o, "passed", "closest distance in range");
}

core::Vec3d vector3(Val* obj, const char* key) {
    auto a = items(obj, key);
    if (a.size() != 3 || !std::all_of(a.begin(), a.end(), [](auto v) { return yyjson_is_num(v); }))
        throw std::runtime_error("expected XYZ coordinates");
    return {yyjson_get_num(a[0]), yyjson_get_num(a[1]), yyjson_get_num(a[2])};
}
void motion(Checks& checks, Val* rule, const fs::path& folder, int frames) {
    fields(rule, {"body", "first", "last", "axis", "origin", "pivot", "min", "max", "min_span", "max_drift",
                  "max_tilt", "cycles"});
    auto name = required(rule, "body");
    auto first = number(rule, "first", 0, frames), last = number(rule, "last", first + 1, frames);
    auto axis = vector3(rule, "axis"), origin = vector3(rule, "origin");
    std::optional<core::Vec3d> pivot;
    if (yyjson_obj_get(rule, "pivot")) pivot = vector3(rule, "pivot");
    double min = scalar(rule, "min"), max = scalar(rule, "max"), span = scalar(rule, "min_span");
    double drift = scalar(rule, "max_drift"), tilt = scalar(rule, "max_tilt");
    if (!(min < max) || span < 0 || span > max - min || drift < 0 || tilt < 0 || tilt > 180)
        throw std::invalid_argument("invalid motion limits");
    int cycles = 0;
    double low = min, high = max;
    if (auto range = yyjson_obj_get(rule, "cycles")) {
        fields(range, {"low", "high", "min"});
        low = scalar(range, "low");
        high = scalar(range, "high");
        cycles = number(range, "min", 1, frames);
        if (low < min || high > max || low >= high) throw std::invalid_argument("invalid cycle thresholds");
    }
    std::ifstream csv(folder / "physics.csv");
    auto result = measure_motion(csv, name, first, last, origin, axis, pivot, low, high);
    auto o = checks.add(pivot ? "hinge" : "slider", rule);
    if (!result) return checks.finish(o, "inconclusive", "missing, ambiguous or discontinuous body poses");
    auto& r = *result;
    yyjson_mut_obj_add_real(checks.doc, o, "min", r.minimum);
    yyjson_mut_obj_add_real(checks.doc, o, "max", r.maximum);
    yyjson_mut_obj_add_real(checks.doc, o, "drift", r.drift);
    yyjson_mut_obj_add_real(checks.doc, o, "tilt", r.tilt);
    yyjson_mut_obj_add_int(checks.doc, o, "min_frame", r.min_frame);
    yyjson_mut_obj_add_int(checks.doc, o, "max_frame", r.max_frame);
    yyjson_mut_obj_add_int(checks.doc, o, "drift_frame", r.drift_frame);
    yyjson_mut_obj_add_int(checks.doc, o, "tilt_frame", r.tilt_frame);
    yyjson_mut_obj_add_int(checks.doc, o, "cycles", r.cycles);
    if (r.minimum < min || r.maximum > max)
        checks.finish(o, "failed", "travel outside limits");
    else if (r.maximum - r.minimum < span)
        checks.finish(o, "failed", "insufficient travel");
    else if (r.drift > drift || r.tilt > tilt)
        checks.finish(o, "failed", "off-axis motion");
    else if (r.cycles < cycles)
        checks.finish(o, "failed", "missing complete cycles");
    else
        checks.finish(o, "passed", "travel, axis and cycle checks passed");
}

void reset_check(Checks& checks, Val* rule, const fs::path& folder, int frames) {
    fields(rule, {"body", "origin", "actuate", "reset", "reactuate", "min_travel", "min_angle",
                  "pos_tol", "angle_tol", "settle_frames"});
    auto name = required(rule, "body");
    auto origin = vector3(rule, "origin");
    auto read_win = [&](const char* key) -> std::pair<int, int> {
        auto a = items(rule, key);
        if (a.size() != 2 || !yyjson_is_int(a[0]) || !yyjson_is_int(a[1]))
            throw std::invalid_argument(std::string(key) + " must be [first, last]");
        int f0 = static_cast<int>(yyjson_get_int(a[0])), f1 = static_cast<int>(yyjson_get_int(a[1]));
        if (f0 < 0 || f1 <= f0 || f1 > frames)
            throw std::invalid_argument(std::string(key) + " frame range out of bounds");
        return {f0, f1};
    };
    const auto act = read_win("actuate");
    const auto rst = read_win("reset");
    std::optional<std::pair<int, int>> react;
    if (yyjson_obj_get(rule, "reactuate")) react = read_win("reactuate");
    const double min_travel = yyjson_obj_get(rule, "min_travel") ? scalar(rule, "min_travel") : 0.0;
    const double min_angle = yyjson_obj_get(rule, "min_angle") ? scalar(rule, "min_angle") : 0.0;
    const double pos_tol = yyjson_obj_get(rule, "pos_tol") ? scalar(rule, "pos_tol") : 0.15;
    const double angle_tol = yyjson_obj_get(rule, "angle_tol") ? scalar(rule, "angle_tol") : 2.0;
    const int settle = yyjson_obj_get(rule, "settle_frames") ? number(rule, "settle_frames", 1, frames) : 10;
    if (min_travel < 0.0 || min_angle < 0.0 || (min_travel == 0.0 && min_angle == 0.0))
        throw std::invalid_argument("reset check requires positive min_travel or min_angle");

    std::ifstream csv(folder / "physics.csv");
    auto result = measure_reset(csv, name, origin, act.first, act.second, rst.first, rst.second,
                                pos_tol, angle_tol, settle, react);
    auto o = checks.add("reset", rule);
    if (!result) return checks.finish(o, "inconclusive", "missing, ambiguous or discontinuous body poses");
    const auto& r = *result;
    yyjson_mut_obj_add_real(checks.doc, o, "peak_pos_dev", r.peak_pos_dev);
    yyjson_mut_obj_add_real(checks.doc, o, "peak_angle_deg", r.peak_angle_deg);
    yyjson_mut_obj_add_real(checks.doc, o, "reset_pos_dev", r.reset_pos_dev);
    yyjson_mut_obj_add_real(checks.doc, o, "reset_angle_deg", r.reset_angle_deg);
    yyjson_mut_obj_add_int(checks.doc, o, "actuate_frame", r.actuate_frame);
    yyjson_mut_obj_add_int(checks.doc, o, "settled_frame", r.settled_frame);
    yyjson_mut_obj_add_int(checks.doc, o, "settled_streak", r.settled_streak);
    if (react) {
        yyjson_mut_obj_add_real(checks.doc, o, "reactuate_pos_dev", r.reactuate_pos_dev);
        yyjson_mut_obj_add_real(checks.doc, o, "reactuate_angle_deg", r.reactuate_angle_deg);
        yyjson_mut_obj_add_int(checks.doc, o, "reactuate_frame", r.reactuate_frame);
    }
    const bool actuated = (min_travel <= 0.0 || r.peak_pos_dev >= min_travel) &&
                          (min_angle <= 0.0 || r.peak_angle_deg >= min_angle);
    const bool reset_ok = r.settled_frame >= 0 && r.settled_streak >= settle;
    const bool react_ok = !react || ((min_travel <= 0.0 || r.reactuate_pos_dev >= min_travel) &&
                                     (min_angle <= 0.0 || r.reactuate_angle_deg >= min_angle));
    if (!actuated)
        checks.finish(o, "failed", "body did not actuate before reset");
    else if (!reset_ok)
        checks.finish(o, "failed", "body did not return and settle at rest pose");
    else if (!react_ok)
        checks.finish(o, "failed", "body did not re-actuate after reset");
    else
        checks.finish(o, "passed", "actuation, reset settling and re-actuation checks passed");
}

std::vector<std::string> materials(Val* gate) {
    if (!gate) return {"Wood"};
    fields(gate, {"entry", "exit", "radius", "expect", "stall_frames"});
    auto expect = yyjson_obj_get(gate, "expect");
    fields(expect, {"Wood", "Stone", "Paper"});
    std::vector<std::string> balls;
    for (auto ball : {"Wood", "Stone", "Paper"})
        if (yyjson_obj_get(expect, ball)) {
            auto outcome = required(expect, ball);
            if (outcome != "blocked" && outcome != "pass")
                throw std::runtime_error("expected pass or blocked");
            balls.emplace_back(ball);
        }
    if (balls.empty()) throw std::runtime_error("specify passage expectations");
    return balls;
}
void passage(Checks& checks, Val* gate, const std::string& ball, const fs::path& folder, int frames) {
    auto want = required(yyjson_obj_get(gate, "expect"), ball.c_str());
    int stall = yyjson_obj_get(gate, "stall_frames") ? number(gate, "stall_frames", 2, frames) : 60;
    auto rows = read_trace_csv(folder / "steer.csv");
    auto p = measure_passage(rows, ball, vector3(gate, "entry"), vector3(gate, "exit"),
                             scalar(gate, "radius"), stall);
    if (p.outcome == "blocked" && rows.back().frame < frames - 1) p.outcome = "inconclusive";
    auto o = checks.add("passage", gate);
    put(checks.doc, o, "observed", p.outcome);
    yyjson_mut_obj_add_int(checks.doc, o, "entry_frame", p.entry);
    yyjson_mut_obj_add_int(checks.doc, o, "exit_frame", p.exit);
    yyjson_mut_obj_add_int(checks.doc, o, "stall_frames", p.pushing);
    if (p.outcome == "inconclusive")
        checks.finish(o, "inconclusive", "no continuous crossing or sustained block");
    else
        checks.finish(o, p.outcome == want ? "passed" : "failed",
                      "expected " + want + ", observed " + p.outcome);
}

std::string steering(Val* points) {
    if (!yyjson_arr_size(points)) throw std::runtime_error("expected steering points");
    size_t i, n;
    Val* p;
    yyjson_arr_foreach(points, i, n, p) {
        if (!yyjson_is_num(yyjson_arr_get(p, 0)) || !yyjson_is_num(yyjson_arr_get(p, 1)))
            throw std::runtime_error("expected XZ steering coordinates");
    }
    return format_steer_points_json(points) + "@276";
}
// Long recordings exceed both the OS argument size and the native --keys
// interval budget. Only validated arrow edges are emitted, after frame N-1.
struct Controls {
    std::map<int, std::string> edits;
    std::map<int, std::vector<std::pair<int, bool>>> edges;
    void add(const std::string& interval, int frames) {
        static const std::regex pattern(R"((Up|Down|Left|Right)@([0-9]+)(-([0-9]+))?)");
        std::smatch match;
        if (!std::regex_match(interval, match, pattern))
            throw std::invalid_argument("expected arrow interval");
        int start = std::stoi(match[2]), end = match[4].matched ? std::stoi(match[4]) : start;
        if (start < 1 || end < start || end > frames)
            throw std::invalid_argument("arrow interval outside replay");
        auto key = "run:key(\"" + match[1].str() + "\",";
        int bit = match[1] == "Up" ? 1 : match[1] == "Down" ? 2 : match[1] == "Left" ? 4 : 8;
        edges[start].emplace_back(bit, true);
        edges[end + 1].emplace_back(bit, false);
        edits[start - 1] += key + "true) ";
        edits[end] += key + "false) ";
    }
    std::string script() const {
        std::ostringstream out;
        out << "local edits = {\n";
        for (auto& [frame, commands] : edits)
            out << "[" << frame << "]=function(run) " << commands << "end,\n";
        out << "}\nfunction on_frame(run)\n local change=edits[run.frame]\n if change then change(run) "
               "end\nend\n";
        return out.str();
    }
};

// Reconstruct the key mask in exactly the order used by the arrow hook.
// Poses come from the IVP world, never from the input waypoints.
void save_timeline(const fs::path& folder, const std::string& digest, const Playback& trace,
                   const Controls& controls) {
    core::JsonMutDoc json;
    auto d = json.get();
    auto root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    put(d, root, "map_sha256", digest);
    auto signals = yyjson_mut_obj_add_arr(d, root, "signals");
    auto falls = yyjson_mut_obj_add_arr(d, root, "falls");
    int start = -1, finish = -1;
    for (auto& event : trace.signals) {
        // The stock transformation starts with a sound-only Trafo message.
        if (event.recipient == "All_Sound" && event.name != "Trafo") continue;
        if (start < 0 && event.name == "BallNav activate") start = event.frame;
        if (start < 0) continue;
        if (event.name == "Ball Off") yyjson_mut_arr_add_int(d, falls, event.frame);
        auto pair = yyjson_mut_arr_add_arr(d, signals);
        yyjson_mut_arr_add_int(d, pair, event.frame);
        yyjson_mut_arr_add_strcpy(d, pair, event.name.c_str());
        if (event.name == "Level_Finish") {
            finish = event.frame;
            break;
        }
    }
    if (start < 0) throw std::runtime_error("timeline missing player activation");
    if (finish > 0) yyjson_mut_obj_add_int(d, root, "finish", finish);
    if (!controls.edits.empty()) {
        auto path = folder / "player.csv";
        extract_ball_trace_csv(folder / "physics.csv", path, start);
        auto rows = read_trace_csv(path);
        std::ostringstream csv;
        csv << "frame,x,y,z,keymask,ball\n" << std::setprecision(12);
        int mask = 0;
        auto next = controls.edges.begin();
        for (auto& r : rows) {
            if (finish > 0 && r.frame > finish) break;
            while (next != controls.edges.end() && next->first <= r.frame) {
                for (auto [bit, down] : next->second)
                    mask = down ? mask | bit : mask & ~bit;
                ++next;
            }
            csv << r.frame << ',' << r.pos.x << ',' << r.pos.y << ',' << r.pos.z << ',' << mask << ",Ball_"
                << r.object_name << '\n';
        }
        core::write_text_atomic(folder / "steer.csv", csv.str());
    }
    core::write_text_atomic(folder / "result.json", json.dump(YYJSON_WRITE_PRETTY));
}

void recorded_events(Checks& checks, Val* recording, const Playback& trace, int frames) {
    auto o = yyjson_mut_arr_add_obj(checks.doc, checks.array);
    put(checks.doc, o, "type", "recording");
    auto expected = items(recording, "events");
    std::set<std::string> names;
    for (auto pair : expected) {
        if (yyjson_arr_size(pair) != 2 || !yyjson_is_uint(yyjson_arr_get(pair, 0)) ||
            !yyjson_is_str(yyjson_arr_get(pair, 1)))
            throw std::invalid_argument("expected frame and message in recording");
        names.insert(yyjson_get_str(yyjson_arr_get(pair, 1)));
    }
    if (expected.empty()) throw std::invalid_argument("recording must declare events");
    if (trace.frames != frames || trace.signals.empty())
        return checks.finish(o, "inconclusive", "incomplete recording");
    size_t i = 0;
    for (auto& e : trace.signals) {
        if (!names.contains(e.name) || e.recipient == "All_Sound") continue;
        if (i >= expected.size() || e.frame != yyjson_get_sint(yyjson_arr_get(expected[i], 0)) ||
            e.name != yyjson_get_str(yyjson_arr_get(expected[i], 1))) {
            yyjson_mut_obj_add_uint(checks.doc, o, "index", i);
            yyjson_mut_obj_add_int(checks.doc, o, "frame", e.frame);
            put(checks.doc, o, "message", e.name);
            return checks.finish(o, "failed", "first event mismatch");
        }
        ++i;
    }
    yyjson_mut_obj_add_uint(checks.doc, o, "matched", i);
    if (i != expected.size())
        checks.finish(o, "failed", "missing recorded events");
    else
        checks.finish(o, "passed", "recorded event frames matched");
}
Playback replay(const fs::path& folder, const fs::path& level, const core::Nmo& nmo, const fs::path& game,
                int frames, const std::string& ball, const Controls& controls, const std::string& steer,
                bool poses) {
    fs::create_directories(folder);
    fs::copy_file(level, folder / "Level_01.NMO", fs::copy_options::overwrite_existing);
    auto harness = runtime::ensure_harness(nmo, 1, ball);
    std::vector<std::string> cmd = {nmo.executable(),
                                    "behavior",
                                    "run",
                                    "--physics",
                                    "ivp",
                                    "--delta",
                                    "16.667",
                                    "--seed",
                                    "1",
                                    "--write",
                                    folder.string(),
                                    "--path",
                                    fs::absolute(game).string(),
                                    "-n",
                                    std::to_string(frames)};
    if (!controls.edits.empty()) {
        auto script = folder / "arrows.lua";
        core::write_text_atomic(script, controls.script());
        cmd.insert(cmd.end(), {"--lua", script.string()});
    } else
        cmd.insert(cmd.end(), {"--steer", steer, "--steer-object", "Ball_Wood,Ball_Stone,Ball_Paper",
                               "--steer-log", (folder / "steer.csv").string()});
    if (poses) cmd.insert(cmd.end(), {"--physics-log", (folder / "physics.csv").string()});
    cmd.push_back(fs::absolute(harness).string());
    core::ProcessOptions opts;
    opts.cwd = fs::absolute(game);
    opts.env_overrides = runtime::harness_run_env(nmo);
    auto events = folder / "runtime.log";
    std::ofstream log(events);
    if (!log) throw std::runtime_error("cannot write event log");
    auto child = core::PipeProcess::spawn(cmd, opts);
    child.close_stdin();
    std::string line;
    while (child.read_line(line)) {
        if (line.starts_with("Frames: ") || line.find(" sends \"") != std::string::npos)
            log << line << '\n';
    }
    log.close();
    if (!log) throw std::runtime_error("incomplete event log");
    if (child.wait() != 0) throw std::runtime_error("IVP replay failed: " + folder.string());
    std::ifstream stream(events);
    return read_playback(stream);
}

struct Splice {
    int from, to;
    std::string steer;
};
std::vector<Splice> splice_routes(Val* rule, Val* points) {
    if (!rule) return {};
    fields(rule, {"before", "target", "occurrence", "splices", "max_gain"});
    auto pairs = items(rule, "splices");
    if (!points || pairs.empty() || pairs.size() > 128)
        throw std::invalid_argument("shortcut trials need points and 1..128 splices");
    std::vector<Splice> result;
    std::set<std::pair<int, int>> seen;
    for (auto pair : pairs) {
        auto a = yyjson_arr_get(pair, 0), b = yyjson_arr_get(pair, 1);
        if (yyjson_arr_size(pair) != 2 || !yyjson_is_uint(a) || !yyjson_is_uint(b) ||
            yyjson_get_uint(b) >= yyjson_arr_size(points) || yyjson_get_uint(a) >= yyjson_get_uint(b) - 1 ||
            yyjson_get_uint(b) < 2)
            throw std::invalid_argument("expected two valid nonadjacent waypoint indices");
        int from = static_cast<int>(yyjson_get_uint(a)), to = static_cast<int>(yyjson_get_uint(b));
        if (!seen.emplace(from, to).second) throw std::invalid_argument("duplicate splice");
        core::JsonMutDoc doc;
        auto arr = yyjson_mut_arr(doc.get());
        yyjson_mut_doc_set_root(doc.get(), arr);
        size_t i, n;
        Val* p;
        yyjson_arr_foreach(points, i, n, p) if (i <= size_t(from) || i >= size_t(to))
            yyjson_mut_arr_append(arr, yyjson_val_mut_copy(doc.get(), p));
        auto modified = core::JsonDoc::parse(doc.dump());
        result.push_back({from, to, steering(modified.root())});
    }
    return result;
}
void shortcut(Checks& checks, Val* rule, const Playback& trace, int frames, const GuardHit* baseline,
              const fs::path& folder) {
    auto before = required(rule, "before"), target = required(rule, "target");
    int occurrence = yyjson_obj_get(rule, "occurrence") ? number(rule, "occurrence", 1, frames) : 1;
    int max_gain = yyjson_obj_get(rule, "max_gain") ? number(rule, "max_gain", 0, frames) : frames;
    auto hit = observe_guard(trace, before, target, occurrence);
    auto o = checks.add("shortcut", rule);
    yyjson_mut_obj_add_int(checks.doc, o, "prerequisite_frame", hit.prerequisite);
    yyjson_mut_obj_add_int(checks.doc, o, "target_frame", hit.target);
    if (trace.frames != frames || hit.target < 0)
        return checks.finish(o, "inconclusive", "target not observed in complete replay");
    if (hit.prerequisite < 0) return checks.finish(o, "failed", "target reached without prerequisite");
    if (!baseline) return checks.finish(o, "passed", "baseline reached in order");
    if (baseline->target < 0 || baseline->prerequisite < 0)
        return checks.finish(o, "inconclusive", "invalid baseline");
    int gain = baseline->target - hit.target;
    yyjson_mut_obj_add_int(checks.doc, o, "frames_saved", gain);
    if (gain > max_gain) return checks.finish(o, "failed", "arrival earlier than permitted");
    auto original = read_trace_csv(folder.parent_path() / "steer.csv");
    auto trial = read_trace_csv(folder / "steer.csv");
    for (size_t i = 0; i < std::min(original.size(), trial.size()); ++i) {
        if (original[i].frame != trial[i].frame || trial[i].frame >= hit.target) break;
        if (original[i].keymask != trial[i].keymask) {
            yyjson_mut_obj_add_int(checks.doc, o, "first_changed_input", trial[i].frame);
            return checks.finish(o, "passed", "guard held for this splice");
        }
    }
    checks.finish(o, "inconclusive", "no distinct input before target");
}
} // namespace

PhysicsReport run_physics(const fs::path& level, const fs::path& suite, const fs::path& out,
                          const core::Nmo& nmo, const fs::path& game) {
    auto destination = fs::absolute(out) / "physics.json";
    if (fs::exists(destination) &&
        (fs::equivalent(destination, suite) || fs::equivalent(destination, level)))
        throw std::invalid_argument("report would overwrite physics input");
    auto input = core::JsonDoc::parse_file(suite);
    fields(input.root(), {"version", "cases"});
    number(input.root(), "version", 1, 1);
    auto cases = items(input.root(), "cases");
    if (cases.empty()) throw std::runtime_error("missing physics cases");
    core::JsonMutDoc report;
    auto doc = report.get();
    auto root = yyjson_mut_obj(doc);
    yyjson_mut_doc_set_root(doc, root);
    auto digest = core::sha256_file(level);
    yyjson_mut_obj_add_uint(doc, root, "version", 1);
    yyjson_mut_obj_add_uint(doc, root, "seed", 1);
    yyjson_mut_obj_add_real(doc, root, "delta_ms", 16.667);
    put(doc, root, "level_sha256", digest);
    put(doc, root, "suite_sha256", core::sha256_file(suite));
    auto runs = yyjson_mut_obj_add_arr(doc, root, "runs");
    std::string status = "passed";
    size_t next_run = 1;
    std::set<std::string> ids;
    for (auto c : cases) {
        fields(c, {"id", "frames", "keys", "recording", "points", "points_file", "timing", "clearance", "motion",
                   "reset", "passage", "shortcuts", "timeline", "puzzles"});
        auto id = required(c, "id");
        if (!ids.insert(id).second) throw std::runtime_error("duplicate case: " + id);
        int frames = number(c, "frames", 1, 1000000);
        auto puzzles = items(c, "puzzles");
        auto times = items(c, "timing");
        auto gaps = items(c, "clearance");
        auto motions = items(c, "motion");
        auto resets = items(c, "reset");
        if (auto flag = yyjson_obj_get(c, "timeline"); flag && !yyjson_is_bool(flag))
            throw std::invalid_argument("expected boolean timeline");
        bool timeline = core::json_bool(c, "timeline").value_or(false);
        auto gate = yyjson_obj_get(c, "passage");
        auto guard = yyjson_obj_get(c, "shortcuts");
        auto recording = yyjson_obj_get(c, "recording");
        if (puzzles.empty() && times.empty() && gaps.empty() && motions.empty() && resets.empty() && !gate && !guard && !recording)
            throw std::runtime_error("case needs checks");
        auto points = yyjson_obj_get(c, "points");
        if (int(recording != nullptr) + int(points != nullptr) + int(yyjson_obj_get(c, "keys") != nullptr) +
                int(yyjson_obj_get(c, "points_file") != nullptr) !=
            1)
            throw std::runtime_error("choose exactly one of keys, recording, points, points_file");
        core::JsonDoc route;
        if (yyjson_obj_get(c, "points_file")) {
            route = core::JsonDoc::parse_file(suite.parent_path() / required(c, "points_file"));
            points = route.root();
        }
        Controls controls;
        std::string steer, record_hash;
        Val* track = nullptr;
        if (points)
            steer = steering(points);
        else if (recording) {
            fields(recording, {"file", "track"});
            auto path = suite.parent_path() / required(recording, "file");
            route = core::JsonDoc::parse_file(path);
            record_hash = core::sha256_file(path);
            if (required(route.root(), "map_sha256") != digest || number(route.root(), "seed", 1, 1) != 1 ||
                scalar(route.root(), "delta_ms") != 16.667)
                throw std::invalid_argument("recording map or simulation settings mismatch");
            track = yyjson_obj_get(route.root(), required(recording, "track").c_str());
            if (!track) throw std::invalid_argument("unknown recording track");
            for (auto v : items(track, "keys")) {
                if (!yyjson_is_str(v)) throw std::invalid_argument("expected arrow interval");
                controls.add(yyjson_get_str(v), frames);
            }
            if (controls.edits.empty()) throw std::invalid_argument("empty recording");
        } else {
            std::istringstream keys(required(c, "keys"));
            std::string interval;
            while (std::getline(keys, interval, ','))
                controls.add(interval, frames);
        }
        if (gate && !points) throw std::runtime_error("passage requires steering points");
        auto splices = splice_routes(guard, points);
        for (const auto& ball : materials(gate)) {
            // Never consume a stale CSV or overwrite logs referenced by a previous report.
            fs::create_directories(out);
            fs::path folder;
            do {
                folder = fs::absolute(out) / ("run-" + std::to_string(next_run++));
            } while (!fs::create_directory(folder));
            GuardHit baseline;
            auto trial = [&](const fs::path& path, const std::string& input, const Splice* splice) {
                auto trace = replay(path, level, nmo, game, frames, ball, controls, input,
                                    (!splice && (!gaps.empty() || !motions.empty() || !resets.empty())) ||
                                        (timeline && !controls.edits.empty()));
                if (timeline) save_timeline(path, digest, trace, controls);
                auto run = yyjson_mut_arr_add_obj(doc, runs);
                put(doc, run, "id", id);
                put(doc, run, "ball", ball);
                put(doc, run, "directory", path.lexically_relative(fs::absolute(out)).generic_string());
                if (splice) {
                    yyjson_mut_obj_add_int(doc, run, "splice_from", splice->from);
                    yyjson_mut_obj_add_int(doc, run, "splice_to", splice->to);
                }
                if (recording) {
                    put(doc, run, "recording_sha256", record_hash);
                    put(doc, run, "track", required(recording, "track"));
                } else if (points)
                    put(doc, run, "steer", input);
                else
                    put(doc, run, "keys", required(c, "keys"));
                yyjson_mut_obj_add_int(doc, run, "frames", trace.frames);
                Checks checks{doc, yyjson_mut_obj_add_arr(doc, run, "checks")};
                if (guard) {
                    shortcut(checks, guard, trace, frames, splice ? &baseline : nullptr, path);
                    if (!splice && trace.frames == frames)
                        baseline = observe_guard(
                            trace, required(guard, "before"), required(guard, "target"),
                            yyjson_obj_get(guard, "occurrence") ? number(guard, "occurrence", 1, frames)
                                                                : 1);
                }
                if (!splice) {
                    if (track) recorded_events(checks, track, trace, frames);
                    for (auto r : puzzles) puzzle(checks, r, trace, frames);
                    for (auto r : times)
                        timing(checks, r, trace, frames);
                    for (auto r : gaps)
                        clearance(checks, r, folder, frames);
                    for (auto r : motions) motion(checks, r, folder, frames);
                    for (auto r : resets) reset_check(checks, r, folder, frames);
                    if (gate) passage(checks, gate, ball, folder, frames);
                }
                if (trace.frames != frames && checks.status == "passed") {
                    auto issue = yyjson_mut_arr_add_obj(doc, checks.array);
                    put(doc, issue, "type", "playback");
                    checks.finish(issue, "inconclusive", "native frame count mismatch");
                }
                put(doc, run, "status", checks.status);
                if (status == "passed" || checks.status == "failed") status = checks.status;
            };
            trial(folder, steer, nullptr);
            for (auto& splice : splices)
                trial(folder / ("skip-" + std::to_string(splice.from) + "-" + std::to_string(splice.to)),
                      splice.steer, &splice);
        }
    }
    put(doc, root, "status", status);
    PhysicsReport result{status, report.dump(YYJSON_WRITE_PRETTY), destination};
    core::write_text_atomic(result.path, result.json);
    return result;
}
} // namespace btk::verify
