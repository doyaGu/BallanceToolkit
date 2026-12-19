#include "btk/core/embedded_assets.hpp"
#include "btk/core/project.hpp"
#include "btk/core/scene_record.hpp"
#include "btk/core/version.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace btk::core {

namespace detail {
bool has_project_extras(const std::filesystem::path& folder);
std::filesystem::path apply_project_extras(
    const std::filesystem::path& folder,
    const std::filesystem::path& raw_nmo,
    const std::filesystem::path& stage_dir,
    const Nmo& nmo);
} // namespace detail

namespace {

constexpr std::array<uint32_t, 64> kSha256K = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
};

inline uint32_t rotr32(uint32_t x, uint32_t n) noexcept {
    return (x >> n) | (x << (32u - n));
}

constexpr std::array<std::string_view, 21> kSideFiles = {
    "scene_checks.json",
    "route.json",
    "route_points.json",
    "route_sectors.json",
    "death_zones.json",
    "scenery_placement.json",
    "props.json",
    "gltf_anchors.json",
    "source_map.json",
    "connections.json",
    "spatial_constraints.json",
    "gameplay_contracts.json",
    "gameplay_semantics.json",
    "routes_witness.json",
    "resources.json",
    "sector_cache.json",
    "native_dynamics.json",
    "scripts.json",
    "script_keyframes.json",
    "script_graphs.json",
    "data_arrays.json",
};

constexpr std::array<const char*, 13> kToolAssets = {
    "specs/game_rules.json",
    "specs/gltf_rules.json",
    "specs/mechanism_rules.json",
    "specs/physics_calibration.json",
    "specs/piece_catalog.json",
    "specs/plan_archetypes.json",
    "specs/room_catalog.json",
    "specs/script_rules.json",
    "data/base_ballance_bb_manifest.json",
    "data/level_materials.json",
    "data/mechanism_parameters.json",
    "data/motion_catalog.json",
    "data/resource_catalog.json",
};

void write_canonical_json(yyjson_val* v, std::string& out, std::string_view skip_obj_key = {}) {
    if (!v || yyjson_is_null(v)) {
        out += "null";
    } else if (yyjson_is_bool(v)) {
        out += yyjson_get_bool(v) ? "true" : "false";
    } else if (yyjson_is_sint(v)) {
        out += std::to_string(yyjson_get_sint(v));
    } else if (yyjson_is_uint(v)) {
        out += std::to_string(yyjson_get_uint(v));
    } else if (yyjson_is_real(v)) {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%.17g", yyjson_get_real(v));
        out += buf;
    } else if (yyjson_is_str(v)) {
        std::size_t len = 0;
        char* raw = yyjson_val_write(v, 0, &len);
        if (raw) {
            out.append(raw, len);
            std::free(raw);
        }
    } else if (yyjson_is_arr(v)) {
        out.push_back('[');
        std::size_t idx = 0, max = 0;
        yyjson_val* item = nullptr;
        yyjson_arr_foreach(v, idx, max, item) {
            if (idx > 0) out.push_back(',');
            write_canonical_json(item, out);
        }
        out.push_back(']');
    } else if (yyjson_is_obj(v)) {
        std::vector<std::pair<std::string_view, yyjson_val*>> entries;
        entries.reserve(yyjson_obj_size(v));
        std::size_t idx = 0, max = 0;
        yyjson_val* k = nullptr;
        yyjson_val* val = nullptr;
        yyjson_obj_foreach(v, idx, max, k, val) {
            std::string_view ks(yyjson_get_str(k), yyjson_get_len(k));
            if (!skip_obj_key.empty() && ks == skip_obj_key) continue;
            entries.emplace_back(ks, val);
        }
        std::sort(entries.begin(), entries.end(), [](const auto& a, const auto& b) {
            return a.first < b.first;
        });
        out.push_back('{');
        for (std::size_t i = 0; i < entries.size(); ++i) {
            if (i > 0) out.push_back(',');
            JsonMutDoc kdoc;
            yyjson_mut_val* ks = yyjson_mut_strn(kdoc.get(), entries[i].first.data(), entries[i].first.size());
            yyjson_mut_doc_set_root(kdoc.get(), ks);
            out += kdoc.dump(false);
            out.push_back(':');
            write_canonical_json(entries[i].second, out);
        }
        out.push_back('}');
    }
}

void collect_material_files(yyjson_val* mat, std::set<std::string>& files) {
    if (!mat || !yyjson_is_obj(mat)) return;
    if (auto ts = json_str(mat, "texture_save"); ts.has_value()) {
        std::string lower(*ts);
        std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) {
            return static_cast<char>(std::tolower(c));
        });
        if (lower == "external") return;
    }
    if (auto tex = json_str(mat, "texture"); tex.has_value() && !tex->empty()) {
        files.emplace(*tex);
    }
    if (yyjson_val* slots = yyjson_obj_get(mat, "textures"); slots && yyjson_is_arr(slots)) {
        std::size_t i = 0, m = 0;
        yyjson_val* sv = nullptr;
        yyjson_arr_foreach(slots, i, m, sv) {
            if (yyjson_is_str(sv) && yyjson_get_len(sv) > 0) {
                files.emplace(yyjson_get_str(sv), yyjson_get_len(sv));
            } else if (yyjson_is_obj(sv)) {
                if (auto p = json_str(sv, "path"); p.has_value() && !p->empty()) {
                    files.emplace(*p);
                }
            }
        }
    }
}

std::string read_all_bytes(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("Cannot open file: " + path.string());
    std::ostringstream oss;
    oss << in.rdbuf();
    return oss.str();
}

} // namespace

std::string sha256_bytes(const void* data, std::size_t len) {
    uint32_t h[8] = {
        0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
        0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u,
    };
    const auto* bytes = static_cast<const uint8_t*>(data);
    const uint64_t bit_len = static_cast<uint64_t>(len) * 8ULL;

    const std::size_t total = ((len + 9 + 63) / 64) * 64;
    std::vector<uint8_t> msg(total, 0);
    if (len > 0 && bytes != nullptr) std::memcpy(msg.data(), bytes, len);
    msg[len] = 0x80u;
    for (int i = 0; i < 8; ++i) {
        msg[total - 1 - static_cast<std::size_t>(i)] = static_cast<uint8_t>((bit_len >> (i * 8)) & 0xffu);
    }

    for (std::size_t off = 0; off < total; off += 64) {
        uint32_t w[64];
        for (int i = 0; i < 16; ++i) {
            const std::size_t k = off + static_cast<std::size_t>(i) * 4;
            w[i] = (uint32_t(msg[k]) << 24) | (uint32_t(msg[k + 1]) << 16) |
                   (uint32_t(msg[k + 2]) << 8) | uint32_t(msg[k + 3]);
        }
        for (int i = 16; i < 64; ++i) {
            const uint32_t s0 = rotr32(w[i - 15], 7) ^ rotr32(w[i - 15], 18) ^ (w[i - 15] >> 3);
            const uint32_t s1 = rotr32(w[i - 2], 17) ^ rotr32(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
        for (int i = 0; i < 64; ++i) {
            const uint32_t S1 = rotr32(e, 6) ^ rotr32(e, 11) ^ rotr32(e, 25);
            const uint32_t ch = (e & f) ^ ((~e) & g);
            const uint32_t t1 = hh + S1 + ch + kSha256K[static_cast<std::size_t>(i)] + w[i];
            const uint32_t S0 = rotr32(a, 2) ^ rotr32(a, 13) ^ rotr32(a, 22);
            const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const uint32_t t2 = S0 + maj;
            hh = g; g = f; f = e; e = d + t1;
            d = c; c = b; b = a; a = t1 + t2;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d;
        h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
    }

    static constexpr char kHex[] = "0123456789abcdef";
    std::string hex(64, '0');
    for (int i = 0; i < 8; ++i) {
        for (int j = 0; j < 8; ++j) {
            hex[static_cast<std::size_t>(i * 8 + j)] = kHex[(h[i] >> ((7 - j) * 4)) & 0xfu];
        }
    }
    return hex;
}

std::string sha256_text(std::string_view text) {
    return sha256_bytes(text.data(), text.size());
}

std::string sha256_file(const std::filesystem::path& path) {
    auto bytes = read_all_bytes(path);
    return sha256_bytes(bytes.data(), bytes.size());
}

std::string canonical_json_sha256(yyjson_val* val) {
    std::string canonical;
    write_canonical_json(val, canonical);
    return sha256_text(canonical);
}

void write_text_atomic(const std::filesystem::path& path, std::string_view content) {
    if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path());
    }
    static std::atomic<uint64_t> s_seq{0};
    const auto tmp = path.parent_path() /
        ("." + path.filename().string() + "-" +
         std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + "-" +
         std::to_string(++s_seq) + ".tmp");
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        if (!out) throw std::runtime_error("Cannot create temp file: " + tmp.string());
        out.write(content.data(), static_cast<std::streamsize>(content.size()));
        if (!out) {
            std::error_code ec;
            std::filesystem::remove(tmp, ec);
            throw std::runtime_error("Failed writing temp file: " + tmp.string());
        }
    }
    std::error_code ec;
    std::filesystem::rename(tmp, path, ec);
    if (ec) {
        std::error_code rm_ec;
        std::filesystem::remove(path, rm_ec);
        std::filesystem::rename(tmp, path);
    }
}

std::vector<std::string> project_inputs(const std::filesystem::path& folder) {
    auto doc = JsonDoc::parse(read_all_bytes(folder / "manifest.json"));
    yyjson_val* root = doc.root();
    std::set<std::string> files{"manifest.json"};

    auto scan_objects = [&](yyjson_val* objs) {
        if (!objs || !yyjson_is_arr(objs)) return;
        std::size_t oi = 0, om = 0;
        yyjson_val* obj = nullptr;
        yyjson_arr_foreach(objs, oi, om, obj) {
            if (!yyjson_is_obj(obj)) continue;
            if (yyjson_val* mesh = yyjson_obj_get(obj, "mesh"); mesh && yyjson_is_obj(mesh)) {
                if (auto m = json_str(mesh, "obj"); m.has_value() && !m->empty()) {
                    files.emplace(*m);
                }
            }
            collect_material_files(yyjson_obj_get(obj, "material"), files);
            if (yyjson_val* mats = yyjson_obj_get(obj, "materials"); mats && yyjson_is_arr(mats)) {
                std::size_t mi = 0, mm = 0;
                yyjson_val* mv = nullptr;
                yyjson_arr_foreach(mats, mi, mm, mv) collect_material_files(mv, files);
            }
        }
    };

    if (yyjson_val* scenes = yyjson_obj_get(root, "scenes"); scenes && yyjson_is_arr(scenes)) {
        std::size_t si = 0, sm = 0;
        yyjson_val* sc = nullptr;
        yyjson_arr_foreach(scenes, si, sm, sc) {
            if (yyjson_is_obj(sc)) scan_objects(yyjson_obj_get(sc, "objects"));
        }
    }
    scan_objects(yyjson_obj_get(root, "objects"));

    if (yyjson_val* mats = yyjson_obj_get(root, "materials"); mats && yyjson_is_arr(mats)) {
        std::size_t mi = 0, mm = 0;
        yyjson_val* mv = nullptr;
        yyjson_arr_foreach(mats, mi, mm, mv) collect_material_files(mv, files);
    }
    for (auto sf : kSideFiles) {
        if (std::filesystem::is_regular_file(folder / std::string(sf))) {
            files.emplace(sf);
        }
    }
    const auto nd_path = folder / "native_dynamics.json";
    if (std::filesystem::is_regular_file(nd_path)) {
        auto nd = JsonDoc::parse(read_all_bytes(nd_path));
        if (yyjson_val* fl = yyjson_obj_get(nd.root(), "files"); fl && yyjson_is_arr(fl)) {
            std::size_t fi = 0, fm = 0;
            yyjson_val* fv = nullptr;
            yyjson_arr_foreach(fl, fi, fm, fv) {
                if (yyjson_is_str(fv)) files.emplace(yyjson_get_str(fv), yyjson_get_len(fv));
            }
        }
    }
    return std::vector<std::string>(files.begin(), files.end());
}

static void record_build(const std::filesystem::path& folder, const std::vector<std::string>& warnings,
                         bool native_assets, yyjson_val* scene) {
    auto names = project_inputs(folder);

    JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_int(doc.get(), root, "schema_version", 2);
    yyjson_mut_obj_add_bool(doc.get(), root, "native_assets", native_assets);
    yyjson_mut_val* warr = yyjson_mut_arr(doc.get());
    for (const auto& w : warnings) yyjson_mut_arr_add_strcpy(doc.get(), warr, w.c_str());
    yyjson_mut_obj_add_val(doc.get(), root, "warnings", warr);
    if (scene) {
        yyjson_mut_obj_add_val(doc.get(), root, "scene", yyjson_val_mut_copy(doc.get(), scene));
        yyjson_mut_obj_add_str(doc.get(), root, "toolkit_version", kToolkitVersion.data());
    }
    auto* tools = yyjson_mut_obj_add_obj(doc.get(), root, "tools");
    for (const auto* name : kToolAssets) {
        if (auto asset = load_asset_text(name))
            yyjson_mut_obj_add_strcpy(doc.get(), tools, name, sha256_text(*asset).c_str());
    }
    yyjson_mut_val* fobj = yyjson_mut_obj(doc.get());
    for (const auto& n : names) {
        std::string h = sha256_file(folder / n);
        yyjson_mut_obj_add(fobj, yyjson_mut_strcpy(doc.get(), n.c_str()), yyjson_mut_strcpy(doc.get(), h.c_str()));
    }
    yyjson_mut_obj_add_val(doc.get(), root, "files", fobj);

    auto tmp_doc = JsonDoc::parse(doc.dump(false));
    const std::string bid = canonical_json_sha256(tmp_doc.root());
    yyjson_mut_obj_add_strcpy(doc.get(), root, "build_id", bid.c_str());

    write_text_atomic(folder / std::string(kBuildRecordFile), doc.dump(true) + "\n");
    std::error_code ec;
    std::filesystem::remove(folder / "validation.json", ec);
}

void record_project_build(const std::filesystem::path& folder, std::string_view route_json_text,
                          const std::vector<std::string>& warnings, bool native_assets) {
    write_text_atomic(folder / std::string(kRouteSnapshotFile), std::string(route_json_text) + "\n");
    record_build(folder, warnings, native_assets, nullptr);
}

void record_scene_build(const std::filesystem::path& folder, yyjson_val* provenance, bool native_assets) {
    record_build(folder, {}, native_assets, provenance);
}

ProjectInspection inspect_project(const std::filesystem::path& folder) {
    ProjectInspection out;
    auto names = project_inputs(folder);
    std::set<std::string> missing_set;
    for (const auto& n : names) {
        if (!std::filesystem::is_regular_file(folder / n)) missing_set.insert(n);
    }
    const auto rec_path = folder / std::string(kBuildRecordFile);
    if (!std::filesystem::is_regular_file(rec_path)) {
        out.status = missing_set.empty() ? "unavailable" : "failed";
        out.missing.assign(missing_set.begin(), missing_set.end());
        out.reason = "No build record; rebuild to record source and mesh hashes.";
        return out;
    }
    auto doc = JsonDoc::parse(read_all_bytes(rec_path));
    yyjson_val* root = doc.root();
    auto sv = json_int(root, "schema_version").value_or(0);
    if (sv != 1 && sv != 2) {
        throw std::runtime_error("unsupported build record version in " + rec_path.string());
    }
    out.build_id = std::string(json_str(root, "build_id").value_or(""));
    out.native_assets = json_bool(root, "native_assets").value_or(false);
    if (yyjson_val* warr = yyjson_obj_get(root, "warnings"); warr && yyjson_is_arr(warr)) {
        std::size_t wi = 0, wm = 0;
        yyjson_val* wv = nullptr;
        yyjson_arr_foreach(warr, wi, wm, wv) {
            if (yyjson_is_str(wv)) out.warnings.emplace_back(yyjson_get_str(wv), yyjson_get_len(wv));
        }
    }

    std::map<std::string, std::string> expected;
    if (yyjson_val* fobj = yyjson_obj_get(root, "files"); fobj && yyjson_is_obj(fobj)) {
        std::size_t fi = 0, fm = 0;
        yyjson_val* k = nullptr;
        yyjson_val* v = nullptr;
        yyjson_obj_foreach(fobj, fi, fm, k, v) {
            if (yyjson_is_str(v)) {
                expected.emplace(
                    std::string(yyjson_get_str(k), yyjson_get_len(k)),
                    std::string(yyjson_get_str(v), yyjson_get_len(v)));
            }
        }
    }
    if (auto it = expected.find(std::string(kRouteSnapshotFile)); it != expected.end()) {
        out.route_sha256 = it->second;
    }
    std::set<std::string> changed_set;
    if (auto scene = yyjson_obj_get(root, "scene")) {
        if (json_str(root, "toolkit_version") != kToolkitVersion) changed_set.insert("toolkit_version");
        if (auto package = json_str(scene, "package")) {
            std::filesystem::path name(*package);
            if (name.has_parent_path() || !std::filesystem::is_regular_file(folder / name))
                missing_set.emplace(*package);
            else if (sha256_file(folder / name) != json_str(scene, "package_sha256"))
                changed_set.emplace(*package);
        }
        auto deps = yyjson_obj_get(scene, "dependencies");
        if (!yyjson_arr_size(deps) || out.build_id.empty()) changed_set.insert(std::string(kBuildRecordFile));
        std::map<std::filesystem::path, std::string> hashes;
        size_t i, n;
        yyjson_val* dep;
        yyjson_arr_foreach(deps, i, n, dep) {
            std::filesystem::path path(json_str(dep, "path").value_or(""));
            auto label = std::string(json_str(dep, "kind").value_or("?")) + " " + path.string() + " " +
                         std::string(json_str(dep, "field").value_or("")) + " -> " +
                         std::string(json_str(dep, "output").value_or(""));
            if (!path.is_absolute() || !std::filesystem::is_regular_file(path)) {
                missing_set.insert(label);
                continue;
            }
            if (!hashes.contains(path)) hashes[path] = sha256_file(path);
            if (json_str(dep, "sha256") != hashes.at(path)) changed_set.insert(label);
        }
    }
    for (const auto& [name, hash] : expected) {
        if (!std::filesystem::is_regular_file(folder / name)) {
            missing_set.insert(name);
        } else if (sha256_file(folder / name) != hash) {
            changed_set.insert(name);
        }
    }
    for (const auto& name : names) {
        if (expected.find(name) == expected.end()) changed_set.insert(name);
    }
    if (sv == 2) {
        std::map<std::string, std::string> actual_tools;
        for (const auto* name : kToolAssets) {
            if (auto asset = load_asset_text(name)) {
                actual_tools.emplace(name, sha256_text(*asset));
            }
        }
        std::map<std::string, std::string> recorded_tools;
        if (yyjson_val* tobj = yyjson_obj_get(root, "tools"); tobj && yyjson_is_obj(tobj)) {
            std::size_t ti = 0, tm = 0;
            yyjson_val* tk = nullptr;
            yyjson_val* tv = nullptr;
            yyjson_obj_foreach(tobj, ti, tm, tk, tv) {
                std::string kstr(yyjson_get_str(tk), yyjson_get_len(tk));
                std::string vstr = yyjson_is_str(tv)
                    ? std::string(yyjson_get_str(tv), yyjson_get_len(tv))
                    : std::string{};
                recorded_tools.emplace(std::move(kstr), std::move(vstr));
            }
        }
        for (const auto& [name, rec_hash] : recorded_tools) {
            auto it = actual_tools.find(name);
            if (it == actual_tools.end() || it->second != rec_hash) {
                changed_set.insert(name);
            }
        }
        for (const auto& [name, act_hash] : actual_tools) {
            auto it = recorded_tools.find(name);
            if (it == recorded_tools.end() || it->second != act_hash) {
                changed_set.insert(name);
            }
        }
        if (!out.build_id.empty()) {
            std::string canonical_no_bid;
            write_canonical_json(root, canonical_no_bid, "build_id");
            if (out.build_id != sha256_text(canonical_no_bid)) {
                changed_set.insert(std::string(kBuildRecordFile));
            }
        }
    }
    out.missing.assign(missing_set.begin(), missing_set.end());
    out.changed.assign(changed_set.begin(), changed_set.end());
    out.status = (out.missing.empty() && out.changed.empty()) ? "passed" : "failed";
    return out;
}

std::string PackReleaseResult::to_json(bool pretty) const {
    JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    auto os = output.string();
    yyjson_mut_obj_add_strcpy(doc.get(), root, "output", os.c_str());
    yyjson_mut_obj_add_strcpy(doc.get(), root, "nmo_sha256", nmo_sha256.c_str());
    if (!build_id.empty()) yyjson_mut_obj_add_strcpy(doc.get(), root, "build_id", build_id.c_str());
    else yyjson_mut_obj_add_null(doc.get(), root, "build_id");
    yyjson_mut_obj_add_uint(doc.get(), root, "size_bytes", size_bytes);
    yyjson_mut_obj_add_int(doc.get(), root, "compress", compress);
    yyjson_mut_obj_add_bool(doc.get(), root, "optimized", optimized);
    yyjson_mut_obj_add_bool(doc.get(), root, "checked", checked);
    yyjson_mut_obj_add_int(doc.get(), root, "errors", errors);
    yyjson_mut_obj_add_int(doc.get(), root, "warnings", warnings);
    yyjson_mut_obj_add_int(doc.get(), root, "notes", notes);
    yyjson_mut_val* farr = yyjson_mut_arr(doc.get());
    for (const auto& f : findings) {
        yyjson_mut_val* fo = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), fo, "severity", f.severity.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), fo, "code", f.code.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), fo, "message", f.message.c_str());
        yyjson_mut_arr_append(farr, fo);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "findings", farr);
    return doc.dump(pretty);
}

PackReleaseResult pack_project_release(
    const std::filesystem::path& folder_in,
    const std::filesystem::path& output_in,
    const Nmo& nmo,
    const PackReleaseOptions& opts) {
    if (opts.compress < 0 || opts.compress > 9) {
        throw std::invalid_argument("compress must be between 0 and 9");
    }
    if (!opts.checker && (opts.strict || !opts.block_codes.empty())) {
        throw std::invalid_argument("strict and block_codes require a level checker");
    }
    const auto folder = std::filesystem::weakly_canonical(folder_in);
    const auto output = std::filesystem::absolute(output_in);
    for (const auto& name : project_inputs(folder)) {
        if (!std::filesystem::is_regular_file(folder / name)) {
            throw std::runtime_error("missing project input: " + (folder / name).string());
        }
    }
    if (output.has_parent_path()) std::filesystem::create_directories(output.parent_path());

    std::string build_id;
    if (std::filesystem::is_regular_file(folder / std::string(kBuildRecordFile))) {
        auto insp = inspect_project(folder);
        if (insp.status == "passed") build_id = insp.build_id;
    }

    static std::atomic<uint64_t> s_pack_seq{0};
    const auto stage_dir = output.parent_path() /
        (".nmo-pack-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
         "-" + std::to_string(++s_pack_seq));
    std::filesystem::create_directories(stage_dir);
    struct DirCleanup {
        std::filesystem::path p;
        ~DirCleanup() { std::error_code ec; std::filesystem::remove_all(p, ec); }
    } cleanup{stage_dir};

    const auto staged = stage_dir / "packed.nmo";
    const bool has_extras = detail::has_project_extras(folder);
    std::filesystem::path final_staged = staged;
    if (has_extras) {
        const auto raw = stage_dir / "raw.nmo";
        (void)nmo.run({
            "patch", "apply",
            "--project", (folder / "manifest.json").string(),
            "--compress", "0",
            "--fast-save",
            "-o", raw.string(),
        });
        const auto built = detail::apply_project_extras(folder, raw, stage_dir, nmo);
        if (opts.compress > 0 || opts.optimize) {
            std::vector<std::string> cargs = {
                "convert", "copy",
                "--compress", std::to_string(opts.compress),
                "--validate",
            };
            if (opts.optimize) {
                cargs.push_back("--optimize");
                cargs.push_back("--keep-unique-groups");
                cargs.push_back("Shadow");
                cargs.push_back("--collider-groups");
                cargs.push_back("DepthTestCubes");
            }
            cargs.push_back("-o");
            cargs.push_back(staged.string());
            cargs.push_back(built.string());
            (void)nmo.run(cargs);
        } else {
            final_staged = built;
        }
    } else {
        std::vector<std::string> args = {
            "patch", "apply",
            "--project", (folder / "manifest.json").string(),
            "--compress", std::to_string(opts.compress),
        };
        if (opts.optimize) {
            args.push_back("--optimize");
            args.push_back("--keep-unique-groups");
            args.push_back("Shadow");
            args.push_back("--collider-groups");
            args.push_back("DepthTestCubes");
        }
        args.push_back("-o");
        args.push_back(staged.string());
        (void)nmo.run(args);
    }
    (void)nmo.run({"validate", "all", final_staged.string()});

    PackReleaseResult res;
    res.output = output;
    res.build_id = build_id;
    res.compress = opts.compress;
    res.optimized = opts.optimize;
    res.checked = static_cast<bool>(opts.checker);

    if (opts.checker) {
        auto sum = opts.checker(final_staged, nmo);
        res.errors = sum.errors;
        res.warnings = sum.warnings;
        res.notes = sum.notes;
        res.findings = std::move(sum.findings);
        int blocked = 0;
        for (const auto& f : res.findings) {
            if (opts.block_codes.count(f.code) > 0) ++blocked;
        }
        if (res.errors > 0 || (opts.strict && res.warnings > 0) || blocked > 0) {
            std::ostringstream oss;
            oss << "level check failed (" << res.errors << " errors, " << res.warnings
                << " warnings, " << blocked << " blocked):";
            for (const auto& f : res.findings) {
                oss << "\n  " << f.severity << " " << f.code << ": " << f.message;
            }
            throw std::runtime_error(oss.str());
        }
    }

    res.nmo_sha256 = sha256_file(final_staged);
    std::error_code ren_ec;
    std::filesystem::rename(final_staged, output, ren_ec);
    if (ren_ec) {
        std::error_code rm_ec;
        std::filesystem::remove(output, rm_ec);
        std::filesystem::rename(final_staged, output);
    }
    res.size_bytes = static_cast<std::size_t>(std::filesystem::file_size(output));
    return res;
}

} // namespace btk::core
