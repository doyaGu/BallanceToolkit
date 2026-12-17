#include "btk/extract/unpack.hpp"

#include "btk/core/geometry.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/obj.hpp"
#include "btk/core/project.hpp"
#include "btk/extract/materials.hpp"
#include "btk/extract/scene.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tuple>
#include <vector>

namespace btk::extract {

namespace {

constexpr uint32_t kCkBehaviorScript = 0x0002u;
constexpr uint32_t kCkBehaviorBuildingBlock = 0x8000u;
constexpr uint32_t kCkBehaviorIoActive = 0x0100u;
constexpr uint32_t kNmoChunkOptionFile = 0x0008u;
constexpr uint32_t kCkParamObjArrayId = 0x00000050u;
constexpr int64_t kNmoCidObjectArray = 80;

constexpr const char* kGuidNull = "{00000000-00000000}";
constexpr const char* kGuidBool = "{1AD52A8E-5E741920}";
constexpr const char* kGuidInt = "{5A5716FD-44E276D7}";
constexpr const char* kGuidFloat = "{47884C3F-432C2C20}";
constexpr const char* kGuidTime = "{54B4422B-730F0F4F}";
constexpr const char* kGuidAngle = "{11262CF5-30B0233A}";
constexpr const char* kGuidPercentage = "{F3C84B4E-0FFACC34}";
constexpr const char* kGuidString = "{6BD010E2-115617EA}";
constexpr const char* kGuid2dVector = "{4EFCB34A-6079E42F}";
constexpr const char* kGuidVector = "{48824EAE-2FE47960}";
constexpr const char* kGuidVector4 = "{4E4D4F08-00800003}";
constexpr const char* kGuidQuaternion = "{06C439EE-45B50FC2}";
constexpr const char* kGuidColor = "{57D42FEE-7CBB3B91}";
constexpr const char* kGuidRect = "{7AB20D20-693044A9}";
constexpr const char* kGuidMatrix = "{643F046E-65211B71}";
constexpr const char* kGuidObjectArray = "{71DF7142-C437133A}";
constexpr const char* kManagerGuidMessage = "{466A0FAC-00000000}";
constexpr const char* kManagerGuidAttribute = "{3D242466-00000000}";

const std::set<std::string> k3dEntityClasses = {
    "CK3dObject", "CK3dEntity", "CKCamera", "CKTargetCamera", "CKLight", "CKTargetLight",
};
const std::set<std::string> kManifestObjectClasses = {
    "CK3dObject", "CK3dEntity", "CKCamera", "CKTargetCamera", "CKLight", "CKTargetLight",
    "CKBeObject", "CKDataArray",
};
const std::set<std::string> kSupportedClasses = {
    "CKMesh", "CKMaterial", "CKTexture", "CKGroup",
    "CK3dObject", "CK3dEntity", "CKCamera", "CKTargetCamera", "CKLight", "CKTargetLight",
    "CKBeObject", "CKDataArray",
    "CKBehavior", "CKBehaviorIO", "CKBehaviorLink",
    "CKParameterIn", "CKParameterOut", "CKParameterLocal", "CKParameter", "CKParameterOperation",
};

std::string to_lower(std::string_view s) {
    std::string out(s);
    for (char& c : out) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return out;
}

std::string to_upper(std::string_view s) {
    std::string out(s);
    for (char& c : out) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return out;
}

std::string trim_ws(std::string_view sv) {
    while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.front()))) sv.remove_prefix(1);
    while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.back()))) sv.remove_suffix(1);
    return std::string(sv);
}

std::string normalize_guid(std::string_view value) {
    std::string s = to_upper(trim_ws(value));
    if (s.empty()) return kGuidNull;
    if (s.front() != '{') s.insert(s.begin(), '{');
    if (s.back() != '}') s.push_back('}');
    return s;
}

bool is_null_guid(std::string_view value) {
    return normalize_guid(value) == kGuidNull;
}

std::string sanitize_stem(std::string_view name, std::string_view fallback) {
    std::string out;
    out.reserve(name.size());
    bool prev_us = false;
    for (char c : name) {
        if (std::isalnum(static_cast<unsigned char>(c)) || c == '.' || c == '_' || c == '-') {
            out.push_back(c);
            prev_us = false;
        } else if (!prev_us) {
            out.push_back('_');
            prev_us = true;
        }
    }
    while (!out.empty() && (out.front() == '.' || out.front() == '_')) out.erase(out.begin());
    while (!out.empty() && (out.back() == '.' || out.back() == '_')) out.pop_back();
    return out.empty() ? std::string(fallback) : out;
}

std::string unique_relpath(
    std::string_view dir,
    std::string_view base,
    uint32_t id,
    std::string_view ext,
    std::set<std::string>& used_lower) {
    auto try_name = [&](const std::string& rel) -> bool {
        return used_lower.insert(to_lower(rel)).second;
    };
    std::string cand = std::string(dir) + "/" + std::string(base) + std::string(ext);
    if (try_name(cand)) return cand;
    cand = std::string(dir) + "/" + std::string(base) + "_" + std::to_string(id) + std::string(ext);
    if (try_name(cand)) return cand;
    for (int idx = 2;; ++idx) {
        cand = std::string(dir) + "/" + std::string(base) + "_" + std::to_string(id) + "_" +
               std::to_string(idx) + std::string(ext);
        if (try_name(cand)) return cand;
    }
}

double clean_float(double v) {
    if (std::abs(v) < 1e-12) return 0.0;
    return v;
}

std::optional<double> clean_f32_bytes(const uint8_t* raw4) {
    float val = 0.0f;
    std::memcpy(&val, raw4, 4);
    if (!std::isfinite(val)) return std::nullopt;
    if (val == 0.0f) return 0.0;
    uint32_t target_bits = 0;
    std::memcpy(&target_bits, raw4, 4);
    char buf[64];
    for (int digits : {3, 4, 5, 6}) {
        std::snprintf(buf, sizeof(buf), "%.*f", digits, static_cast<double>(val));
        double d = std::strtod(buf, nullptr);
        float cand = static_cast<float>(d);
        uint32_t cand_bits = 0;
        std::memcpy(&cand_bits, &cand, 4);
        if (cand_bits == target_bits) {
            return (d == 0.0) ? 0.0 : d;
        }
    }
    std::snprintf(buf, sizeof(buf), "%.9g", static_cast<double>(val));
    double d = std::strtod(buf, nullptr);
    float cand = static_cast<float>(d);
    uint32_t cand_bits = 0;
    std::memcpy(&cand_bits, &cand, 4);
    if (cand_bits == target_bits) {
        return (d == 0.0) ? 0.0 : d;
    }
    return static_cast<double>(val);
}

double clean_f32(double value) {
    if (!std::isfinite(value)) return value;
    float f = static_cast<float>(value);
    uint8_t b[4];
    std::memcpy(b, &f, 4);
    return clean_f32_bytes(b).value_or(value);
}

std::vector<uint8_t> hex_to_bytes(std::string_view hex) {
    std::vector<uint8_t> out;
    out.reserve(hex.size() / 2);
    int hi = -1;
    for (char c : hex) {
        int v = -1;
        if (c >= '0' && c <= '9') v = c - '0';
        else if (c >= 'a' && c <= 'f') v = 10 + (c - 'a');
        else if (c >= 'A' && c <= 'F') v = 10 + (c - 'A');
        else continue;
        if (hi < 0) hi = v;
        else {
            out.push_back(static_cast<uint8_t>((hi << 4) | v));
            hi = -1;
        }
    }
    return out;
}

std::string bytes_to_hex_lower(const uint8_t* data, std::size_t len) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out;
    out.reserve(len * 2);
    for (std::size_t i = 0; i < len; ++i) {
        out.push_back(kHex[(data[i] >> 4) & 0xfu]);
        out.push_back(kHex[data[i] & 0xfu]);
    }
    return out;
}

yyjson_val* field_entry(const ExportedObject& obj, const char* name) {
    auto it = obj.fields.find(name);
    if (it == obj.fields.end() || !it->second) return nullptr;
    return it->second;
}

yyjson_val* field_val(const ExportedObject& obj, const char* name) {
    yyjson_val* f = field_entry(obj, name);
    return f ? yyjson_obj_get(f, "value") : nullptr;
}

std::string field_str_of(const ExportedObject& obj, const char* name) {
    yyjson_val* v = field_val(obj, name);
    if (v && yyjson_is_str(v)) return std::string(yyjson_get_str(v), yyjson_get_len(v));
    return {};
}

bool field_bool_of(const ExportedObject& obj, const char* name, bool fallback = false) {
    yyjson_val* v = field_val(obj, name);
    if (!v || yyjson_is_null(v)) return fallback;
    if (yyjson_is_bool(v)) return yyjson_get_bool(v);
    if (yyjson_is_int(v)) return yyjson_get_sint(v) != 0;
    if (yyjson_is_uint(v)) return yyjson_get_uint(v) != 0;
    if (yyjson_is_str(v)) {
        std::string_view sv(yyjson_get_str(v), yyjson_get_len(v));
        return sv == "true" || sv == "1";
    }
    return fallback;
}

int64_t field_i64_of(const ExportedObject& obj, const char* name, int64_t fallback = 0) {
    yyjson_val* v = field_val(obj, name);
    if (!v || yyjson_is_null(v)) return fallback;
    if (yyjson_is_sint(v)) return yyjson_get_sint(v);
    if (yyjson_is_uint(v)) return static_cast<int64_t>(yyjson_get_uint(v));
    if (yyjson_is_real(v)) return static_cast<int64_t>(yyjson_get_real(v));
    if (yyjson_is_str(v)) {
        try { return std::stoll(std::string(yyjson_get_str(v), yyjson_get_len(v))); } catch (...) {}
    }
    return fallback;
}

double field_double_of(const ExportedObject& obj, const char* name, double fallback = 0.0) {
    yyjson_val* v = field_val(obj, name);
    if (!v || yyjson_is_null(v)) return fallback;
    if (yyjson_is_num(v)) return yyjson_get_num(v);
    if (yyjson_is_str(v)) {
        try { return std::stod(std::string(yyjson_get_str(v), yyjson_get_len(v))); } catch (...) {}
    }
    return fallback;
}

uint32_t field_u32_raw_or_val(yyjson_val* field_obj) {
    if (!field_obj) return 0;
    yyjson_val* v = yyjson_obj_get(field_obj, "value");
    if (v && !yyjson_is_null(v)) {
        if (yyjson_is_uint(v)) return static_cast<uint32_t>(yyjson_get_uint(v));
        if (yyjson_is_sint(v)) return static_cast<uint32_t>(yyjson_get_sint(v));
        if (yyjson_is_str(v)) {
            const char* s = yyjson_get_str(v);
            const std::size_t len = yyjson_get_len(v);
            if (len > 0) {
                try {
                    std::size_t pos = 0;
                    const std::string str(s, len);
                    const long long parsed = std::stoll(str, &pos, 10);
                    if (pos == str.size()) return static_cast<uint32_t>(parsed);
                } catch (...) {}
            }
        }
    }
    if (auto rh = btk::core::json_str(field_obj, "raw_hex"); rh && rh->size() >= 8) {
        auto bytes = hex_to_bytes(rh->substr(0, 8));
        if (bytes.size() == 4) {
            return static_cast<uint32_t>(bytes[0]) |
                   (static_cast<uint32_t>(bytes[1]) << 8) |
                   (static_cast<uint32_t>(bytes[2]) << 16) |
                   (static_cast<uint32_t>(bytes[3]) << 24);
        }
    }
    return 0;
}

uint32_t field_flags_u32(yyjson_val* field_obj) {
    if (!field_obj) return 0;
    if (auto rh = btk::core::json_str(field_obj, "raw_hex"); rh && rh->size() >= 8) {
        auto bytes = hex_to_bytes(rh->substr(0, 8));
        if (bytes.size() == 4) {
            return static_cast<uint32_t>(bytes[0]) |
                   (static_cast<uint32_t>(bytes[1]) << 8) |
                   (static_cast<uint32_t>(bytes[2]) << 16) |
                   (static_cast<uint32_t>(bytes[3]) << 24);
        }
    }
    yyjson_val* v = yyjson_obj_get(field_obj, "value");
    if (!v || yyjson_is_null(v) || yyjson_is_bool(v)) return 0;
    if (yyjson_is_uint(v)) return static_cast<uint32_t>(yyjson_get_uint(v));
    if (yyjson_is_sint(v)) return static_cast<uint32_t>(yyjson_get_sint(v));
    return 0;
}

uint32_t field_u32_of(const ExportedObject& obj, const char* name) {
    return field_u32_raw_or_val(field_entry(obj, name));
}

uint32_t field_flags_u32_of(const ExportedObject& obj, const char* name) {
    return field_flags_u32(field_entry(obj, name));
}

std::optional<btk::core::Mat4d> parse_matrix_field(const ExportedObject& obj, const char* name) {
    yyjson_val* f = field_entry(obj, name);
    if (!f) return std::nullopt;
    if (auto rh = btk::core::json_str(f, "raw_hex"); rh && rh->size() >= 128) {
        auto bytes = hex_to_bytes(rh->substr(0, 128));
        if (bytes.size() == 64) {
            btk::core::Mat4d mat{};
            bool all_finite = true;
            for (std::size_t i = 0; i < 16; ++i) {
                auto fv = clean_f32_bytes(bytes.data() + i * 4);
                if (!fv) { all_finite = false; break; }
                mat[i] = *fv;
            }
            if (all_finite) return mat;
        }
    }
    const std::string wm = field_str_of(obj, name);
    if (wm.empty()) return std::nullopt;
    return parse_matrix_text(wm);
}

std::vector<uint32_t> behavior_ref_ids(yyjson_val* field_obj) {
    std::vector<uint32_t> out;
    if (!field_obj) return out;
    yyjson_val* items = yyjson_obj_get(field_obj, "items");
    if (!items || !yyjson_is_arr(items)) return out;
    std::size_t i = 0, m = 0;
    yyjson_val* item = nullptr;
    yyjson_arr_foreach(items, i, m, item) {
        if (yyjson_is_int(item) || yyjson_is_uint(item)) {
            uint32_t v = static_cast<uint32_t>(yyjson_get_uint(item));
            if (v != 0) out.push_back(v);
        } else if (yyjson_is_obj(item)) {
            if (yyjson_val* flds = yyjson_obj_get(item, "fields"); flds && yyjson_is_arr(flds)) {
                std::size_t si = 0, sm = 0;
                yyjson_val* sf = nullptr;
                yyjson_arr_foreach(flds, si, sm, sf) {
                    if (btk::core::json_str(sf, "name").value_or("") == "ref") {
                        yyjson_val* sv = yyjson_obj_get(sf, "value");
                        if (sv && (yyjson_is_int(sv) || yyjson_is_uint(sv))) {
                            uint32_t v = static_cast<uint32_t>(yyjson_get_uint(sv));
                            if (v != 0) out.push_back(v);
                        }
                        break;
                    }
                }
            }
        }
    }
    return out;
}

std::vector<double> parse_floats_n(std::string_view text, std::size_t count) {
    std::vector<double> vals;
    std::size_t i = 0;
    const std::size_t n = text.size();
    auto is_delim = [](char c) {
        return c == ' ' || c == '\t' || c == '\r' || c == '\n' ||
               c == '(' || c == ')' || c == '[' || c == ']' || c == ',' || c == ';';
    };
    while (i < n) {
        while (i < n && is_delim(text[i])) ++i;
        std::size_t start = i;
        while (i < n && !is_delim(text[i])) ++i;
        if (i > start) {
            std::string tok(text.substr(start, i - start));
            char* endptr = nullptr;
            double v = std::strtod(tok.c_str(), &endptr);
            if (!endptr || *endptr != '\0' || !std::isfinite(v)) return {};
            vals.push_back(v);
        }
    }
    if (vals.size() != count) return {};
    return vals;
}

std::optional<std::string> unquote_param_text(std::string_view text) {
    std::string s = trim_ws(text);
    if (s.size() < 2 || s.front() != '"' || s.back() != '"') return std::nullopt;
    try {
        auto d = btk::core::JsonDoc::parse(s);
        if (d.root() && yyjson_is_str(d.root())) {
            return std::string(yyjson_get_str(d.root()), yyjson_get_len(d.root()));
        }
    } catch (...) {
    }
    return s.substr(1, s.size() - 2);
}

uint32_t parse_shown_object_id(yyjson_val* param_info) {
    if (!param_info) return 0;
    if (yyjson_val* oid_v = yyjson_obj_get(param_info, "object_id");
        oid_v && !yyjson_is_null(oid_v) && (yyjson_is_int(oid_v) || yyjson_is_uint(oid_v))) {
        return static_cast<uint32_t>(yyjson_get_uint(oid_v));
    }
    std::string val = trim_ws(btk::core::json_str(param_info, "value").value_or(""));
    if (val.size() >= 2 && val[0] == '#' && std::isdigit(static_cast<unsigned char>(val[1]))) {
        try {
            std::size_t idx = 1;
            while (idx < val.size() && std::isdigit(static_cast<unsigned char>(val[idx]))) ++idx;
            return static_cast<uint32_t>(std::stoul(val.substr(1, idx - 1)));
        } catch (...) {
        }
    }
    return 0;
}

struct ObjectAnchor {
    std::string class_name;
    std::string name;
    int occurrence = 0;
    std::optional<std::tuple<std::string, std::string, int>> of_entity;
};

class ObjectAnchorTable {
public:
    ObjectAnchorTable(
        const std::vector<btk::core::NmoObjectSummary>& obj_list,
        const std::map<uint32_t, std::string>& renamed_names,
        const std::map<uint32_t, uint32_t>& entity_by_mesh_id,
        const std::map<uint32_t, uint32_t>& alias_by_id)
        : alias_by_id_(alias_by_id), entity_by_mesh_id_(entity_by_mesh_id) {
        std::map<std::pair<std::string, std::string>, int> counts;
        for (std::size_t file_idx = 0; file_idx < obj_list.size(); ++file_idx) {
            const auto& o = obj_list[file_idx];
            file_index_to_id_[static_cast<uint32_t>(file_idx)] = o.id;
            auto ait = alias_by_id_.find(o.id);
            if (ait != alias_by_id_.end() && ait->second != o.id) continue;
            auto rit = renamed_names.find(o.id);
            const std::string eff_name = (rit != renamed_names.end()) ? rit->second : o.name;
            int occ = counts[{o.class_name, eff_name}]++;
            anchor_by_id_[o.id] = ObjectAnchor{o.class_name, eff_name, occ, std::nullopt};
        }
    }

    uint32_t runtime_id_for_file_index(uint32_t file_index) const {
        if (file_index == 0xFFFFFFFFu) return 0;
        auto it = file_index_to_id_.find(file_index);
        return it == file_index_to_id_.end() ? 0 : it->second;
    }

    std::optional<ObjectAnchor> anchor_for_id(uint32_t obj_id) const {
        if (obj_id == 0) return std::nullopt;
        std::set<uint32_t> seen;
        while (true) {
            auto ait = alias_by_id_.find(obj_id);
            if (ait == alias_by_id_.end() || ait->second == obj_id || !seen.insert(obj_id).second) break;
            obj_id = ait->second;
        }
        if (auto eit = entity_by_mesh_id_.find(obj_id); eit != entity_by_mesh_id_.end()) {
            if (auto oit = anchor_by_id_.find(eit->second); oit != anchor_by_id_.end()) {
                ObjectAnchor out;
                out.class_name = "CKMesh";
                out.of_entity = std::make_tuple(oit->second.class_name, oit->second.name, oit->second.occurrence);
                return out;
            }
        }
        auto it = anchor_by_id_.find(obj_id);
        if (it == anchor_by_id_.end()) return std::nullopt;
        return it->second;
    }

    static yyjson_mut_val* to_json(yyjson_mut_doc* doc, const ObjectAnchor& a) {
        yyjson_mut_val* obj = yyjson_mut_obj(doc);
        yyjson_mut_obj_add_strcpy(doc, obj, "class", a.class_name.c_str());
        if (a.of_entity.has_value()) {
            yyjson_mut_val* oe = yyjson_mut_obj(doc);
            yyjson_mut_obj_add_strcpy(doc, oe, "class", std::get<0>(*a.of_entity).c_str());
            yyjson_mut_obj_add_strcpy(doc, oe, "name", std::get<1>(*a.of_entity).c_str());
            if (std::get<2>(*a.of_entity) > 0) {
                yyjson_mut_obj_add_int(doc, oe, "occurrence", std::get<2>(*a.of_entity));
            }
            yyjson_mut_obj_add_val(doc, obj, "of_entity", oe);
        } else {
            yyjson_mut_obj_add_strcpy(doc, obj, "name", a.name.c_str());
            if (a.occurrence > 0) yyjson_mut_obj_add_int(doc, obj, "occurrence", a.occurrence);
        }
        return obj;
    }

private:
    std::map<uint32_t, uint32_t> alias_by_id_;
    std::map<uint32_t, uint32_t> entity_by_mesh_id_;
    std::map<uint32_t, uint32_t> file_index_to_id_;
    std::map<uint32_t, ObjectAnchor> anchor_by_id_;
};

yyjson_mut_val* format_transform(yyjson_mut_doc* doc, const btk::core::Mat4d& m) {
    for (double v : m) if (!std::isfinite(v)) return nullptr;
    constexpr double kTol = 1e-6;
    constexpr double kExactTol = 5e-9;
    const double px = clean_float(m[12]), py = clean_float(m[13]), pz = clean_float(m[14]);

    auto make_pos = [&]() {
        yyjson_mut_val* arr = yyjson_mut_arr(doc);
        yyjson_mut_arr_add_real(doc, arr, px);
        yyjson_mut_arr_add_real(doc, arr, py);
        yyjson_mut_arr_add_real(doc, arr, pz);
        return arr;
    };

    bool pure_trans = true;
    for (int i = 0; i < 16; ++i) {
        if (i == 12 || i == 13 || i == 14) continue;
        if (std::abs(m[static_cast<std::size_t>(i)] - btk::core::kIdentityMat4d[static_cast<std::size_t>(i)]) > kExactTol) {
            pure_trans = false;
            break;
        }
    }
    if (pure_trans) {
        yyjson_mut_val* tr = yyjson_mut_obj(doc);
        yyjson_mut_obj_add_val(doc, tr, "position", make_pos());
        return tr;
    }

    const bool pure_y_rot =
        std::abs(m[1]) <= kExactTol && std::abs(m[3]) <= kExactTol &&
        std::abs(m[4]) <= kExactTol && std::abs(m[5] - 1.0) <= kExactTol && std::abs(m[6]) <= kExactTol && std::abs(m[7]) <= kExactTol &&
        std::abs(m[9]) <= kExactTol && std::abs(m[11]) <= kExactTol && std::abs(m[15] - 1.0) <= kExactTol &&
        std::abs(m[0] - m[10]) <= kTol && std::abs(m[2] + m[8]) <= kTol &&
        std::abs(m[0] * m[0] + m[2] * m[2] - 1.0) <= 1e-4;
    if (pure_y_rot) {
        double deg = std::atan2(-m[2], m[0]) * (180.0 / 3.14159265358979323846);
        deg = std::fmod(deg, 360.0);
        if (deg < 0.0) deg += 360.0;
        const double clean_deg = clean_float(deg);
        const float rad_f = static_cast<float>(clean_deg) * (3.14159265358979323846f / 180.0f);
        const double c_f = static_cast<double>(std::cos(rad_f));
        const double s_f = static_cast<double>(std::sin(rad_f));
        if (std::abs(m[0] - c_f) <= kExactTol && std::abs(m[2] + s_f) <= kExactTol &&
            std::abs(m[8] - s_f) <= kExactTol && std::abs(m[10] - c_f) <= kExactTol) {
            yyjson_mut_val* tr = yyjson_mut_obj(doc);
            yyjson_mut_obj_add_val(doc, tr, "position", make_pos());
            yyjson_mut_val* rot = yyjson_mut_arr(doc);
            yyjson_mut_arr_add_real(doc, rot, 0.0);
            yyjson_mut_arr_add_real(doc, rot, clean_deg);
            yyjson_mut_arr_add_real(doc, rot, 0.0);
            yyjson_mut_obj_add_val(doc, tr, "rotation_euler_deg", rot);
            return tr;
        }
    }

    yyjson_mut_val* tr = yyjson_mut_obj(doc);
    yyjson_mut_val* mat = yyjson_mut_arr(doc);
    for (double v : m) yyjson_mut_arr_add_real(doc, mat, clean_float(v));
    yyjson_mut_obj_add_val(doc, tr, "matrix", mat);
    return tr;
}

struct ObjStreams {
    std::vector<btk::core::Vec3d> positions;
    std::vector<btk::core::Vec3d> normals;
    std::vector<btk::core::Vec2d> uvs;
};

ObjStreams read_exported_obj_streams(const std::filesystem::path& obj_path) {
    ObjStreams s;
    std::ifstream in(obj_path, std::ios::binary);
    if (!in) return s;
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream iss(line);
        std::string head;
        if (!(iss >> head)) continue;
        if (head == "v") {
            double x = 0, y = 0, z = 0;
            if (iss >> x >> y >> z) s.positions.push_back({x, y, z});
        } else if (head == "vt") {
            double u = 0, v = 0;
            if (iss >> u >> v) s.uvs.push_back({u, v});
        } else if (head == "vn") {
            double x = 0, y = 0, z = 0;
            if (iss >> x >> y >> z) s.normals.push_back({x, y, z});
        }
    }
    return s;
}

std::vector<btk::core::Vec3d> parse_vertex_rgb(yyjson_val* vcolors_arr, std::size_t expected_count) {
    if (!vcolors_arr || !yyjson_is_arr(vcolors_arr) || expected_count == 0 ||
        yyjson_arr_size(vcolors_arr) != expected_count) {
        return {};
    }
    std::vector<btk::core::Vec3d> out;
    out.reserve(expected_count);
    bool has_non_white = false;
    std::size_t i = 0, m = 0;
    yyjson_val* item = nullptr;
    yyjson_arr_foreach(vcolors_arr, i, m, item) {
        double r = 1.0, g = 1.0, b = 1.0;
        if (yyjson_is_int(item) || yyjson_is_uint(item)) {
            uint32_t c = static_cast<uint32_t>(yyjson_get_uint(item));
            r = static_cast<double>((c >> 16) & 0xFFu) / 255.0;
            g = static_cast<double>((c >> 8) & 0xFFu) / 255.0;
            b = static_cast<double>(c & 0xFFu) / 255.0;
        } else if (yyjson_is_str(item)) {
            std::string_view sv(yyjson_get_str(item), yyjson_get_len(item));
            auto parts = parse_floats_n(sv, 4);
            if (parts.empty()) parts = parse_floats_n(sv, 3);
            if (parts.size() >= 3) {
                double mx = std::max({parts[0], parts[1], parts[2]});
                if (mx > 1.0) {
                    r = parts[0] / 255.0;
                    g = parts[1] / 255.0;
                    b = parts[2] / 255.0;
                } else {
                    r = parts[0];
                    g = parts[1];
                    b = parts[2];
                }
            }
        }
        if (std::abs(r - 1.0) > 1e-3 || std::abs(g - 1.0) > 1e-3 || std::abs(b - 1.0) > 1e-3) {
            has_non_white = true;
        }
        out.push_back({r, g, b});
    }
    return has_non_white ? out : std::vector<btk::core::Vec3d>{};
}

struct MeshPayload {
    std::vector<btk::core::Vec3d> positions;
    std::vector<btk::core::Vec3d> normals;
    std::vector<btk::core::Vec2d> uvs;
    std::vector<uint32_t> indices;
    std::vector<uint32_t> face_mats;
    std::vector<uint32_t> mat_slot_ids;
    std::vector<btk::core::Vec3d> vertex_rgb;
    bool zero_normals_stored = false;
};

bool write_mesh_obj(
    const MeshPayload& payload,
    const std::filesystem::path& obj_path,
    const std::map<uint32_t, std::string>& mat_name_by_id) {
    const std::size_t n_verts = payload.positions.size();
    const std::size_t tri_count = payload.indices.size() / 3;
    if (n_verts == 0 || tri_count == 0) return false;

    bool all_zero_normals = true;
    for (const auto& n : payload.normals) {
        if (n.x != 0.0 || n.y != 0.0 || n.z != 0.0) {
            all_zero_normals = false;
            break;
        }
    }
    const bool omit_normals = all_zero_normals && !payload.zero_normals_stored;

    std::vector<std::optional<std::string>> slot_names;
    slot_names.reserve(payload.mat_slot_ids.size());
    for (uint32_t mid : payload.mat_slot_ids) {
        if (mid == 0) {
            slot_names.push_back(std::nullopt);
        } else {
            auto it = mat_name_by_id.find(mid);
            slot_names.push_back(it != mat_name_by_id.end() ? std::optional<std::string>(it->second) : std::nullopt);
        }
    }
    const std::optional<std::string> default_mat =
        slot_names.empty() ? std::nullopt : slot_names[0];

    using TriIdx = std::array<uint32_t, 3>;
    std::vector<TriIdx> unassigned_faces;
    std::vector<std::string> material_order;
    std::map<std::string, std::vector<TriIdx>> faces_by_material;

    for (std::size_t fi = 0; fi < tri_count; ++fi) {
        const uint32_t ia = payload.indices[fi * 3];
        const uint32_t ib = payload.indices[fi * 3 + 1];
        const uint32_t ic = payload.indices[fi * 3 + 2];
        if (ia >= n_verts || ib >= n_verts || ic >= n_verts) continue;
        std::optional<std::string> mat_name;
        if (fi < payload.face_mats.size()) {
            const uint32_t mg = payload.face_mats[fi];
            if (mg < slot_names.size()) mat_name = slot_names[mg];
        } else {
            mat_name = default_mat;
        }
        const TriIdx f{ia + 1, ib + 1, ic + 1};
        if (!mat_name.has_value()) {
            unassigned_faces.push_back(f);
        } else {
            auto it = faces_by_material.find(*mat_name);
            if (it == faces_by_material.end()) {
                material_order.push_back(*mat_name);
                faces_by_material.emplace(*mat_name, std::vector<TriIdx>{f});
            } else {
                it->second.push_back(f);
            }
        }
    }

    if (unassigned_faces.empty() && faces_by_material.empty()) return false;

    std::ostringstream oss;
    oss << "# Unpacked by BallanceToolkit\n";
    const bool has_vrgb = (payload.vertex_rgb.size() == n_verts);
    for (std::size_t i = 0; i < n_verts; ++i) {
        const auto& p = payload.positions[i];
        oss << "v " << btk::core::obj_decimal(p.x) << " "
            << btk::core::obj_decimal(p.y) << " " << btk::core::obj_decimal(p.z);
        if (has_vrgb) {
            const auto& c = payload.vertex_rgb[i];
            oss << " " << btk::core::obj_decimal(c.x) << " "
                << btk::core::obj_decimal(c.y) << " " << btk::core::obj_decimal(c.z);
        }
        oss << "\n";
    }
    const bool has_uvs = (payload.uvs.size() == n_verts);
    for (const auto& uv : payload.uvs) {
        if (has_uvs) {
            oss << "vt " << btk::core::obj_decimal(uv.x) << " " << btk::core::obj_decimal(uv.y) << "\n";
        }
    }
    if (!omit_normals) {
        for (const auto& n : payload.normals) {
            oss << "vn " << btk::core::obj_decimal(n.x) << " "
                << btk::core::obj_decimal(n.y) << " " << btk::core::obj_decimal(n.z) << "\n";
        }
    }

    auto emit_faces = [&](const std::vector<TriIdx>& tris) {
        for (const auto& f : tris) {
            if (!has_uvs && omit_normals) {
                oss << "f " << f[0] << " " << f[1] << " " << f[2] << "\n";
            } else if (!has_uvs) {
                oss << "f " << f[0] << "//" << f[0] << " "
                    << f[1] << "//" << f[1] << " "
                    << f[2] << "//" << f[2] << "\n";
            } else if (omit_normals) {
                oss << "f " << f[0] << "/" << f[0] << " "
                    << f[1] << "/" << f[1] << " "
                    << f[2] << "/" << f[2] << "\n";
            } else {
                oss << "f " << f[0] << "/" << f[0] << "/" << f[0] << " "
                    << f[1] << "/" << f[1] << "/" << f[1] << " "
                    << f[2] << "/" << f[2] << "/" << f[2] << "\n";
            }
        }
    };

    // Emit unassigned (material_id == 0) faces before any `usemtl`.
    if (!unassigned_faces.empty()) {
        emit_faces(unassigned_faces);
    }
    for (const auto& mname : material_order) {
        oss << "usemtl " << mname << "\n";
        emit_faces(faces_by_material.at(mname));
    }

    btk::core::write_text_atomic(obj_path, oss.str());
    return true;
}

yyjson_mut_val* extract_camera_json(
    yyjson_mut_doc* doc,
    std::string_view cls_name,
    const ExportedObject& eo,
    const std::map<uint32_t, std::string>& ref_by_id) {
    const double fov = field_double_of(eo, "fov", 0.0);
    const double near_p = field_double_of(eo, "near_plane", 0.0);
    const double far_p = field_double_of(eo, "far_plane", 0.0);
    constexpr double kPi = 3.14159265358979323846;
    if (!(std::isfinite(fov) && fov > 0.0 && fov < kPi)) return nullptr;
    if (!(std::isfinite(near_p) && std::isfinite(far_p))) return nullptr;
    yyjson_mut_val* out = yyjson_mut_obj(doc);
    yyjson_mut_obj_add_real(doc, out, "fov", clean_float(fov));
    yyjson_mut_obj_add_real(doc, out, "near", clean_float(near_p));
    yyjson_mut_obj_add_real(doc, out, "far", clean_float(far_p));
    if (cls_name == "CKTargetCamera") {
        const uint32_t tid = field_u32_of(eo, "target");
        if (tid != 0) {
            if (auto it = ref_by_id.find(tid); it != ref_by_id.end()) {
                yyjson_mut_obj_add_strcpy(doc, out, "target", it->second.c_str());
            }
        }
    }
    return out;
}

yyjson_mut_val* extract_light_json(
    yyjson_mut_doc* doc,
    std::string_view cls_name,
    const ExportedObject& eo,
    const std::map<uint32_t, std::string>& ref_by_id) {
    yyjson_val* ldata = field_val(eo, "light_data");
    if (!ldata || !yyjson_is_arr(ldata)) return nullptr;
    std::map<std::string, yyjson_val*> ld;
    std::size_t i = 0, m = 0;
    yyjson_val* item = nullptr;
    yyjson_arr_foreach(ldata, i, m, item) {
        if (auto nm = btk::core::json_str(item, "name")) {
            ld[std::string(*nm)] = yyjson_obj_get(item, "value");
        }
    }
    const char* ltype = nullptr;
    if (auto it = ld.find("type"); it != ld.end() && it->second) {
        if (yyjson_is_str(it->second)) {
            std::string_view sv(yyjson_get_str(it->second), yyjson_get_len(it->second));
            if (sv == "VX_LIGHTPOINT") ltype = "point";
            else if (sv == "VX_LIGHTSPOT") ltype = "spot";
            else if (sv == "VX_LIGHTDIREC") ltype = "directional";
        } else if (yyjson_is_int(it->second) || yyjson_is_uint(it->second)) {
            int64_t tv = yyjson_get_sint(it->second);
            if (tv == 1) ltype = "point";
            else if (tv == 2) ltype = "spot";
            else if (tv == 3) ltype = "directional";
        }
    }
    if (!ltype) return nullptr;

    auto dit = ld.find("diffuse");
    if (dit == ld.end() || !dit->second || !yyjson_is_arr(dit->second)) return nullptr;
    std::map<std::string, double> diff;
    std::size_t di = 0, dm = 0;
    yyjson_val* dv = nullptr;
    yyjson_arr_foreach(dit->second, di, dm, dv) {
        if (auto ch = btk::core::json_str(dv, "name")) {
            if (auto val = btk::core::json_num(dv, "value")) {
                diff[std::string(*ch)] = *val;
            }
        }
    }
    if (!diff.count("r") || !diff.count("g") || !diff.count("b") || !diff.count("a")) return nullptr;

    double lrange = 5000.0;
    if (auto rit = ld.find("range"); rit != ld.end() && rit->second && yyjson_is_num(rit->second)) {
        double v = yyjson_get_num(rit->second);
        if (std::isfinite(v)) lrange = v;
    }

    yyjson_mut_val* out = yyjson_mut_obj(doc);
    yyjson_mut_obj_add_str(doc, out, "type", ltype);
    yyjson_mut_val* darr = yyjson_mut_arr(doc);
    for (const char* ch : {"r", "g", "b", "a"}) {
        yyjson_mut_arr_add_real(doc, darr, clean_float(diff[ch]));
    }
    yyjson_mut_obj_add_val(doc, out, "diffuse", darr);
    yyjson_mut_obj_add_real(doc, out, "range", clean_float(lrange));
    if (cls_name == "CKTargetLight") {
        const uint32_t tid = field_u32_of(eo, "target");
        if (tid != 0) {
            if (auto it = ref_by_id.find(tid); it != ref_by_id.end()) {
                yyjson_mut_obj_add_strcpy(doc, out, "target", it->second.c_str());
            }
        }
    }
    return out;
}

yyjson_mut_val* extract_data_array_json(
    yyjson_mut_doc* doc,
    const std::filesystem::path& source,
    const ExportedObject& da_obj,
    const ObjectAnchorTable& anchors,
    const btk::core::Nmo& nmo) {
    auto shown_doc = nmo.run_json({"data", "show", "--id", std::to_string(da_obj.id), source.string()});
    yyjson_val* sdata = yyjson_obj_get(shown_doc.root(), "data");
    yyjson_val* raw_cols = sdata ? yyjson_obj_get(sdata, "columns") : nullptr;
    if (!raw_cols || !yyjson_is_arr(raw_cols) || yyjson_arr_size(raw_cols) == 0) return nullptr;

    std::vector<std::string> param_guids_by_col;
    if (yyjson_val* cf = field_entry(da_obj, "column_formats")) {
        if (yyjson_val* items = yyjson_obj_get(cf, "items"); items && yyjson_is_arr(items)) {
            std::size_t ii = 0, im = 0;
            yyjson_val* item = nullptr;
            yyjson_arr_foreach(items, ii, im, item) {
                std::string pguid = kGuidNull;
                if (yyjson_val* sflds = yyjson_obj_get(item, "fields"); sflds && yyjson_is_arr(sflds)) {
                    std::size_t si = 0, sm = 0;
                    yyjson_val* sf = nullptr;
                    yyjson_arr_foreach(sflds, si, sm, sf) {
                        if (btk::core::json_str(sf, "name").value_or("") == "parameter_type_guid") {
                            pguid = normalize_guid(btk::core::json_str(sf, "value").value_or(""));
                            break;
                        }
                    }
                }
                param_guids_by_col.push_back(std::move(pguid));
            }
        }
    }

    yyjson_mut_val* entry = yyjson_mut_obj(doc);
    auto target_anchor = anchors.anchor_for_id(da_obj.id);
    if (target_anchor.has_value()) {
        yyjson_mut_obj_add_val(doc, entry, "target", ObjectAnchorTable::to_json(doc, *target_anchor));
    } else {
        yyjson_mut_val* tgt = yyjson_mut_obj(doc);
        yyjson_mut_obj_add_str(doc, tgt, "class", "CKDataArray");
        yyjson_mut_obj_add_strcpy(doc, tgt, "name", da_obj.name.c_str());
        yyjson_mut_obj_add_val(doc, entry, "target", tgt);
    }

    yyjson_mut_val* cols_out = yyjson_mut_arr(doc);
    struct ColMeta { std::string type; std::string param_guid; };
    std::vector<ColMeta> col_metas;
    {
        std::size_t ci = 0, cm = 0;
        yyjson_val* col = nullptr;
        yyjson_arr_foreach(raw_cols, ci, cm, col) {
            const std::string cname(btk::core::json_str(col, "name").value_or(""));
            const std::string ctype(btk::core::json_str(col, "type").value_or(""));
            yyjson_mut_val* co = yyjson_mut_obj(doc);
            yyjson_mut_obj_add_strcpy(doc, co, "name", cname.c_str());
            yyjson_mut_obj_add_strcpy(doc, co, "type", ctype.c_str());
            std::string pguid;
            if (ctype == "parameter" && ci < param_guids_by_col.size() && !is_null_guid(param_guids_by_col[ci])) {
                pguid = param_guids_by_col[ci];
                yyjson_mut_obj_add_strcpy(doc, co, "parameter", pguid.c_str());
            }
            yyjson_mut_arr_append(cols_out, co);
            col_metas.push_back({ctype, std::move(pguid)});
        }
    }
    yyjson_mut_obj_add_val(doc, entry, "columns", cols_out);

    auto dump_doc = nmo.run_json({"data", "dump", "--id", std::to_string(da_obj.id), source.string()});
    yyjson_val* ddata = yyjson_obj_get(dump_doc.root(), "data");
    yyjson_val* raw_rows = ddata ? yyjson_obj_get(ddata, "rows") : nullptr;
    yyjson_mut_val* rows_out = yyjson_mut_arr(doc);
    if (raw_rows && yyjson_is_arr(raw_rows)) {
        std::size_t ri = 0, rm = 0;
        yyjson_val* raw_row = nullptr;
        yyjson_arr_foreach(raw_rows, ri, rm, raw_row) {
            if (!yyjson_is_arr(raw_row)) continue;
            yyjson_mut_val* row_out = yyjson_mut_arr(doc);
            std::size_t ci = 0, cm = 0;
            yyjson_val* val = nullptr;
            yyjson_arr_foreach(raw_row, ci, cm, val) {
                const std::string ctype = (ci < col_metas.size()) ? col_metas[ci].type : "";
                if (ctype == "object") {
                    uint32_t oid = 0;
                    if (val && (yyjson_is_int(val) || yyjson_is_uint(val))) oid = static_cast<uint32_t>(yyjson_get_uint(val));
                    else if (val && yyjson_is_str(val)) {
                        try { oid = static_cast<uint32_t>(std::stoul(yyjson_get_str(val))); } catch (...) {}
                    }
                    auto a = (oid != 0 && oid != 0xFFFFFFFFu) ? anchors.anchor_for_id(oid) : std::nullopt;
                    if (a.has_value()) yyjson_mut_arr_append(row_out, ObjectAnchorTable::to_json(doc, *a));
                    else yyjson_mut_arr_add_null(doc, row_out);
                } else if (ctype == "float" && val && yyjson_is_num(val) && !yyjson_is_bool(val)) {
                    yyjson_mut_arr_add_real(doc, row_out, clean_f32(yyjson_get_num(val)));
                } else if (ctype == "parameter") {
                    uint32_t pid = 0;
                    if (val && (yyjson_is_int(val) || yyjson_is_uint(val))) pid = static_cast<uint32_t>(yyjson_get_uint(val));
                    else if (val && yyjson_is_str(val)) {
                        try { pid = static_cast<uint32_t>(std::stoul(yyjson_get_str(val))); } catch (...) {}
                    }
                    if (pid == 0) {
                        yyjson_mut_arr_add_str(doc, row_out, "");
                    } else {
                        auto pdoc = nmo.run_json({"parameter", "show", std::to_string(pid), source.string()});
                        yyjson_val* pd = yyjson_obj_get(pdoc.root(), "data");
                        if (pd && btk::core::json_str(pd, "mode").value_or("") == "object") {
                            const uint32_t oid = parse_shown_object_id(pd);
                            auto a = (oid != 0 && oid != 0xFFFFFFFFu) ? anchors.anchor_for_id(oid) : std::nullopt;
                            yyjson_mut_val* ow = yyjson_mut_obj(doc);
                            if (a.has_value()) yyjson_mut_obj_add_val(doc, ow, "object", ObjectAnchorTable::to_json(doc, *a));
                            else yyjson_mut_obj_add_null(doc, ow, "object");
                            yyjson_mut_arr_append(row_out, ow);
                        } else {
                            std::string text(pd ? btk::core::json_str(pd, "value").value_or("") : "");
                            if (ci < col_metas.size() && normalize_guid(col_metas[ci].param_guid) == kGuidString) {
                                if (auto dec = unquote_param_text(text); dec.has_value()) text = *dec;
                            }
                            yyjson_mut_arr_add_strcpy(doc, row_out, text.c_str());
                        }
                    }
                } else {
                    yyjson_mut_arr_append(row_out, yyjson_val_mut_copy(doc, val));
                }
            }
            yyjson_mut_arr_append(rows_out, row_out);
        }
    }
    yyjson_mut_obj_add_val(doc, entry, "rows", rows_out);
    return entry;
}

std::map<uint32_t, std::vector<uint32_t>> extract_object_arrays(
    const std::filesystem::path& source,
    const std::vector<uint32_t>& pids,
    const ObjectAnchorTable& anchors,
    const btk::core::Nmo& nmo) {
    std::map<uint32_t, std::vector<uint32_t>> out;
    if (pids.empty()) return out;
    std::set<uint32_t> wanted(pids.begin(), pids.end());
    auto clist = nmo.run_json({"chunk", "list", source.string()});
    yyjson_val* cdata = yyjson_obj_get(clist.root(), "data");
    yyjson_val* chunks = cdata ? yyjson_obj_get(cdata, "chunks") : nullptr;
    std::map<uint32_t, int64_t> flat_idx_by_owner;
    if (chunks && yyjson_is_arr(chunks)) {
        std::size_t i = 0, m = 0;
        yyjson_val* ch = nullptr;
        yyjson_arr_foreach(chunks, i, m, ch) {
            if (btk::core::json_int(ch, "depth").value_or(0) == 1 &&
                btk::core::json_int(ch, "class_id").value_or(0) == kNmoCidObjectArray) {
                const uint32_t owner_id = static_cast<uint32_t>(
                    btk::core::json_int(ch, "owner_object_id").value_or(0));
                if (wanted.count(owner_id) && !flat_idx_by_owner.count(owner_id)) {
                    auto fidx = btk::core::json_int(ch, "index");
                    if (!fidx.has_value()) fidx = btk::core::json_int(ch, "flat_index");
                    if (fidx.has_value()) flat_idx_by_owner[owner_id] = *fidx;
                }
            }
        }
    }
    for (uint32_t pid : pids) {
        auto fit = flat_idx_by_owner.find(pid);
        if (fit == flat_idx_by_owner.end()) {
            out[pid] = {};
            continue;
        }
        auto cshow = nmo.run_json({
            "chunk", "show", "--index", std::to_string(fit->second),
            "--hexdump", "--max-bytes", "1048576", source.string()
        });
        yyjson_val* sdata = yyjson_obj_get(cshow.root(), "data");
        auto raw_hex = sdata ? btk::core::json_str(sdata, "data_hex") : std::nullopt;
        std::vector<uint8_t> data = raw_hex ? hex_to_bytes(*raw_hex) : std::vector<uint8_t>{};
        if (data.size() < 12) {
            out[pid] = {};
            continue;
        }
        auto read_u32 = [&](std::size_t off) -> uint32_t {
            return static_cast<uint32_t>(data[off]) |
                   (static_cast<uint32_t>(data[off + 1]) << 8) |
                   (static_cast<uint32_t>(data[off + 2]) << 16) |
                   (static_cast<uint32_t>(data[off + 3]) << 24);
        };
        const uint32_t ident = read_u32(0);
        const uint32_t count = read_u32(8);
        if (ident != kCkParamObjArrayId || data.size() < 12 + 4 * static_cast<std::size_t>(count)) {
            continue;
        }
        const uint32_t options = static_cast<uint32_t>(btk::core::json_int(sdata, "options").value_or(0));
        const bool is_file_indexed = (options & kNmoChunkOptionFile) != 0;
        std::vector<uint32_t> ids;
        ids.reserve(count);
        for (uint32_t k = 0; k < count; ++k) {
            const uint32_t raw_id = read_u32(12 + 4 * static_cast<std::size_t>(k));
            if (is_file_indexed) {
                ids.push_back(anchors.runtime_id_for_file_index(raw_id));
            } else {
                ids.push_back(raw_id == 0xFFFFFFFFu ? 0u : raw_id);
            }
        }
        out[pid] = std::move(ids);
    }
    return out;
}

struct LuaInterfaceData {
    std::string layouts_hex;
    std::vector<int64_t> labels;
};

void extract_lua_extras(
    const std::filesystem::path& source,
    const std::filesystem::path& stage,
    const std::vector<uint32_t>& subchunk_pids,
    const std::vector<uint32_t>& attribute_pids,
    const std::vector<uint32_t>& interface_bids,
    const btk::core::Nmo& nmo,
    std::map<uint32_t, std::string>& out_subchunks,
    std::map<uint32_t, std::string>& out_attr_names,
    std::map<uint32_t, LuaInterfaceData>& out_interfaces) {
    if (subchunk_pids.empty() && attribute_pids.empty() && interface_bids.empty()) return;

    const auto tmp = stage / ".lua_unpack";
    std::filesystem::create_directories(tmp);
    struct Cleanup {
        std::filesystem::path p;
        ~Cleanup() { std::error_code ec; std::filesystem::remove_all(p, ec); }
    } cleanup{tmp};

    const auto out_path = tmp / "extras.txt";
    const auto lua_path = tmp / "dump_extras.lua";

    btk::core::JsonMutDoc jout;
    yyjson_mut_val* jstr = yyjson_mut_strcpy(jout.get(), out_path.string().c_str());
    yyjson_mut_doc_set_root(jout.get(), jstr);
    const std::string out_path_json = jout.dump(false);

    std::ostringstream lua;
    lua << "local ex = require(\"nmo._executor\")\n"
        << "local script = require(\"nmo.script\")\n"
        << "local m = ex.model()\n"
        << "local function to_hex(s)\n"
        << "    if not s or #s == 0 then return \"\" end\n"
        << "    local t = {}\n"
        << "    for i = 1, #s do t[i] = string.format(\"%02x\", string.byte(s, i)) end\n"
        << "    return table.concat(t)\n"
        << "end\n"
        << "local f = assert(io.open(" << out_path_json << ", \"wb\"))\n";
    for (uint32_t pid : subchunk_pids) {
        lua << "do local s = script.stored(m.file, " << pid << "); "
            << "if s and s.chunk then f:write(\"S:" << pid << ":\" .. to_hex(s.chunk) .. \"\\n\") end end\n";
    }
    for (uint32_t pid : attribute_pids) {
        lua << "do local s = script.stored(m.file, " << pid << "); "
            << "if s and s.entry then f:write(\"A:" << pid << ":\" .. tostring(s.entry) .. \"\\n\") end end\n";
    }
    for (uint32_t bid : interface_bids) {
        lua << "do local lay, lbl = script.layouts(m.file, " << bid << "); "
            << "if lay and #lay > 0 then "
            << "local ls = {}; "
            << "for i = 1, #(lbl or {}) do ls[i] = tostring(lbl[i]) end; "
            << "f:write(\"I:" << bid << ":\" .. to_hex(lay) .. \":\" .. table.concat(ls, \",\") .. \"\\n\") "
            << "end end\n";
    }
    lua << "f:close()\n";
    btk::core::write_text_atomic(lua_path, lua.str());
    (void)nmo.run({"script", "run", "--dry-run", lua_path.string(), source.string()});

    if (std::filesystem::is_regular_file(out_path)) {
        std::ifstream in(out_path, std::ios::binary);
        std::string line;
        while (std::getline(in, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (line.rfind("S:", 0) == 0) {
                auto c2 = line.find(':', 2);
                if (c2 != std::string::npos) {
                    uint32_t pid = static_cast<uint32_t>(std::stoul(line.substr(2, c2 - 2)));
                    std::string hex = line.substr(c2 + 1);
                    if (!hex.empty()) out_subchunks[pid] = std::move(hex);
                }
            } else if (line.rfind("A:", 0) == 0) {
                auto c2 = line.find(':', 2);
                if (c2 != std::string::npos) {
                    uint32_t pid = static_cast<uint32_t>(std::stoul(line.substr(2, c2 - 2)));
                    out_attr_names[pid] = line.substr(c2 + 1);
                }
            } else if (line.rfind("I:", 0) == 0) {
                auto c2 = line.find(':', 2);
                auto c3 = (c2 != std::string::npos) ? line.find(':', c2 + 1) : std::string::npos;
                if (c2 != std::string::npos && c3 != std::string::npos) {
                    uint32_t bid = static_cast<uint32_t>(std::stoul(line.substr(2, c2 - 2)));
                    LuaInterfaceData lid;
                    lid.layouts_hex = line.substr(c2 + 1, c3 - c2 - 1);
                    std::istringstream lss(line.substr(c3 + 1));
                    std::string tok;
                    while (std::getline(lss, tok, ',')) {
                        std::string t = trim_ws(tok);
                        if (!t.empty()) lid.labels.push_back(std::stoll(t));
                    }
                    out_interfaces[bid] = std::move(lid);
                }
            }
        }
    }
}

void add_decoded_param_fields(
    yyjson_mut_doc* doc,
    yyjson_mut_val* target_obj,
    const std::string& type_guid_raw,
    const std::string& mode,
    bool has_state,
    const std::string& buffer_hex,
    uint32_t object_ref,
    const std::string& manager_guid_raw,
    int64_t manager_value,
    const std::optional<std::string>& message_name,
    const std::optional<std::string>& attribute_name,
    const std::optional<std::string>& subchunk_hex,
    const std::vector<uint32_t>* object_array_ids,
    const ObjectAnchorTable& anchors,
    const std::map<uint32_t, std::string>& sym_by_id) {
    if (!has_state || mode == "CKPARAM_MODE_NONE") return;
    const std::string tguid = normalize_guid(type_guid_raw);

    if (mode == "CKPARAM_MODE_OBJECT") {
        if (object_ref == 0 || object_ref == 0xFFFFFFFFu) {
            yyjson_mut_obj_add_null(doc, target_obj, "object");
        } else if (auto sit = sym_by_id.find(object_ref); sit != sym_by_id.end()) {
            yyjson_mut_obj_add_strcpy(doc, target_obj, "graph_ref", sit->second.c_str());
        } else if (auto a = anchors.anchor_for_id(object_ref); a.has_value()) {
            yyjson_mut_obj_add_val(doc, target_obj, "object", ObjectAnchorTable::to_json(doc, *a));
        } else {
            throw std::runtime_error("parameter object reference #" + std::to_string(object_ref) + " not found");
        }
        return;
    }

    if (mode == "CKPARAM_MODE_MANAGER") {
        const std::string mguid = normalize_guid(manager_guid_raw);
        if (mguid == kManagerGuidMessage && message_name.has_value()) {
            yyjson_mut_obj_add_strcpy(doc, target_obj, "message", message_name->c_str());
            return;
        }
        yyjson_mut_val* mgr = yyjson_mut_obj(doc);
        yyjson_mut_obj_add_strcpy(doc, mgr, "guid", mguid.c_str());
        yyjson_mut_obj_add_int(doc, mgr, "value", manager_value);
        if (mguid == kManagerGuidAttribute && attribute_name.has_value() && !attribute_name->empty()) {
            yyjson_mut_obj_add_strcpy(doc, mgr, "name", attribute_name->c_str());
        }
        yyjson_mut_obj_add_val(doc, target_obj, "manager", mgr);
        return;
    }

    if (mode == "CKPARAM_MODE_SUBCHUNK") {
        if (tguid == kGuidObjectArray && object_array_ids != nullptr) {
            yyjson_mut_val* arr = yyjson_mut_arr(doc);
            for (uint32_t oid : *object_array_ids) {
                if (oid == 0 || oid == 0xFFFFFFFFu) {
                    yyjson_mut_arr_add_null(doc, arr);
                } else if (auto sit = sym_by_id.find(oid); sit != sym_by_id.end()) {
                    yyjson_mut_val* go = yyjson_mut_obj(doc);
                    yyjson_mut_obj_add_strcpy(doc, go, "graph_ref", sit->second.c_str());
                    yyjson_mut_arr_append(arr, go);
                } else if (auto a = anchors.anchor_for_id(oid); a.has_value()) {
                    yyjson_mut_arr_append(arr, ObjectAnchorTable::to_json(doc, *a));
                } else {
                    throw std::runtime_error("OBJECTARRAY element #" + std::to_string(oid) + " not found");
                }
            }
            yyjson_mut_obj_add_val(doc, target_obj, "object_array", arr);
            return;
        }
        if (subchunk_hex.has_value() && !subchunk_hex->empty()) {
            std::string lo = to_lower(*subchunk_hex);
            yyjson_mut_obj_add_strcpy(doc, target_obj, "subchunk_hex", lo.c_str());
        }
        return;
    }

    if (mode == "CKPARAM_MODE_BUFFER") {
        const std::vector<uint8_t> raw = hex_to_bytes(buffer_hex);
        if (raw.empty()) return;
        auto read_u32 = [&](std::size_t off) -> uint32_t {
            return static_cast<uint32_t>(raw[off]) |
                   (static_cast<uint32_t>(raw[off + 1]) << 8) |
                   (static_cast<uint32_t>(raw[off + 2]) << 16) |
                   (static_cast<uint32_t>(raw[off + 3]) << 24);
        };
        if (tguid == kGuidBool && raw.size() == 4) {
            uint32_t u = read_u32(0);
            if (u == 0u || u == 1u) {
                yyjson_mut_obj_add_bool(doc, target_obj, "bool", u != 0u);
                return;
            }
        } else if (tguid == kGuidInt && raw.size() == 4) {
            int32_t iv = 0;
            uint32_t uv = read_u32(0);
            std::memcpy(&iv, &uv, 4);
            yyjson_mut_obj_add_int(doc, target_obj, "int", iv);
            return;
        } else if ((tguid == kGuidFloat || tguid == kGuidTime || tguid == kGuidAngle || tguid == kGuidPercentage) &&
                   raw.size() == 4) {
            if (auto fv = clean_f32_bytes(raw.data()); fv.has_value()) {
                yyjson_mut_obj_add_real(doc, target_obj, "float", *fv);
                return;
            }
        } else if (tguid == kGuid2dVector && raw.size() == 8) {
            auto f0 = clean_f32_bytes(raw.data());
            auto f1 = clean_f32_bytes(raw.data() + 4);
            if (f0 && f1) {
                yyjson_mut_val* a = yyjson_mut_arr(doc);
                yyjson_mut_arr_add_real(doc, a, *f0);
                yyjson_mut_arr_add_real(doc, a, *f1);
                yyjson_mut_obj_add_val(doc, target_obj, "vec2", a);
                return;
            }
        } else if (tguid == kGuidVector && raw.size() == 12) {
            auto f0 = clean_f32_bytes(raw.data());
            auto f1 = clean_f32_bytes(raw.data() + 4);
            auto f2 = clean_f32_bytes(raw.data() + 8);
            if (f0 && f1 && f2) {
                yyjson_mut_val* a = yyjson_mut_arr(doc);
                yyjson_mut_arr_add_real(doc, a, *f0);
                yyjson_mut_arr_add_real(doc, a, *f1);
                yyjson_mut_arr_add_real(doc, a, *f2);
                yyjson_mut_obj_add_val(doc, target_obj, "vec3", a);
                return;
            }
        } else if ((tguid == kGuidVector4 || tguid == kGuidQuaternion || tguid == kGuidColor || tguid == kGuidRect) &&
                   raw.size() == 16) {
            std::array<std::optional<double>, 4> fs;
            bool ok = true;
            for (std::size_t k = 0; k < 4; ++k) {
                fs[k] = clean_f32_bytes(raw.data() + 4 * k);
                if (!fs[k]) { ok = false; break; }
            }
            if (ok) {
                yyjson_mut_val* a = yyjson_mut_arr(doc);
                for (std::size_t k = 0; k < 4; ++k) yyjson_mut_arr_add_real(doc, a, *fs[k]);
                yyjson_mut_obj_add_val(doc, target_obj, "vec4", a);
                return;
            }
        } else if (tguid == kGuidMatrix && raw.size() == 64) {
            std::array<std::optional<double>, 16> fs;
            bool ok = true;
            for (std::size_t k = 0; k < 16; ++k) {
                fs[k] = clean_f32_bytes(raw.data() + 4 * k);
                if (!fs[k]) { ok = false; break; }
            }
            if (ok) {
                yyjson_mut_val* a = yyjson_mut_arr(doc);
                for (std::size_t k = 0; k < 16; ++k) yyjson_mut_arr_add_real(doc, a, *fs[k]);
                yyjson_mut_obj_add_val(doc, target_obj, "matrix", a);
                return;
            }
        } else if (tguid == kGuidString && raw.back() == 0) {
            bool interior_nul = false;
            for (std::size_t k = 0; k + 1 < raw.size(); ++k) {
                if (raw[k] == 0) { interior_nul = true; break; }
            }
            if (!interior_nul) {
                std::string s(reinterpret_cast<const char*>(raw.data()), raw.size() - 1);
                yyjson_mut_obj_add_strcpy(doc, target_obj, "string", s.c_str());
                return;
            }
        }
        std::string lo = bytes_to_hex_lower(raw.data(), raw.size());
        yyjson_mut_obj_add_strcpy(doc, target_obj, "hex", lo.c_str());
    }
}

struct ScriptGraphsResult {
    std::size_t scripts = 0;
    std::size_t behaviors = 0;
    std::string json_text;
};

ScriptGraphsResult extract_script_graphs(
    const std::filesystem::path& source,
    const std::filesystem::path& stage,
    const std::vector<std::pair<uint32_t, uint32_t>>& attached_scripts,
    const std::map<std::string, int>& class_counts,
    const ObjectAnchorTable& anchors,
    const btk::core::Nmo& nmo) {
    ScriptGraphsResult out;
    auto cnt_it = class_counts.find("CKBehavior");
    if (cnt_it == class_counts.end() || cnt_it->second <= 0) return out;

    auto filter_class = [&](const char* cls_name) -> std::vector<ExportedObject> {
        std::vector<ExportedObject> vec;
        for (auto& eo : export_objects_with_fields(nmo, source, cls_name)) {
            if (btk::core::json_str(eo.doc.root(), "class_name").value_or("") == cls_name) {
                vec.push_back(std::move(eo));
            }
        }
        return vec;
    };

    auto has_cls = [&](const char* cls_name) {
        auto it = class_counts.find(cls_name);
        return it != class_counts.end() && it->second > 0;
    };

    auto raw_behaviors = filter_class("CKBehavior");
    auto raw_ios = has_cls("CKBehaviorIO") ? filter_class("CKBehaviorIO") : std::vector<ExportedObject>{};
    auto raw_links = has_cls("CKBehaviorLink") ? filter_class("CKBehaviorLink") : std::vector<ExportedObject>{};
    auto raw_pins = has_cls("CKParameterIn") ? filter_class("CKParameterIn") : std::vector<ExportedObject>{};
    auto raw_ops = has_cls("CKParameterOperation") ? filter_class("CKParameterOperation") : std::vector<ExportedObject>{};
    std::vector<ExportedObject> raw_params_all;
    if (has_cls("CKParameter") || has_cls("CKParameterOut") || has_cls("CKParameterLocal")) {
        raw_params_all = export_objects_with_fields(nmo, source, "CKParameter");
    }

    std::map<uint32_t, const ExportedObject*> behaviors_by_id, ios_by_id, links_by_id, pins_by_id, ops_by_id;
    std::map<uint32_t, const ExportedObject*> pout_by_id, plocal_by_id, pbare_by_id;
    for (const auto& o : raw_behaviors) behaviors_by_id[o.id] = &o;
    for (const auto& o : raw_ios) ios_by_id[o.id] = &o;
    for (const auto& o : raw_links) links_by_id[o.id] = &o;
    for (const auto& o : raw_pins) pins_by_id[o.id] = &o;
    for (const auto& o : raw_ops) ops_by_id[o.id] = &o;
    for (const auto& o : raw_params_all) {
        auto cname = btk::core::json_str(o.doc.root(), "class_name").value_or("");
        if (cname == "CKParameterOut") pout_by_id[o.id] = &o;
        else if (cname == "CKParameterLocal") plocal_by_id[o.id] = &o;
        else if (cname == "CKParameter") pbare_by_id[o.id] = &o;
    }

    std::set<uint32_t> child_behavior_ids;
    for (const auto& b : raw_behaviors) {
        for (uint32_t sub : behavior_ref_ids(field_entry(b, "sub_behaviors"))) {
            child_behavior_ids.insert(sub);
        }
    }

    std::vector<std::pair<uint32_t, uint32_t>> root_specs;
    std::set<uint32_t> seen_roots;
    for (const auto& [owner_id, bid] : attached_scripts) {
        if (behaviors_by_id.count(bid) && seen_roots.insert(bid).second) {
            root_specs.emplace_back(owner_id, bid);
        }
    }
    for (const auto& [bid, bptr] : behaviors_by_id) {
        if (seen_roots.count(bid) || child_behavior_ids.count(bid)) continue;
        const uint32_t flags = field_flags_u32_of(*bptr, "flags");
        if ((flags & kCkBehaviorScript) != 0 || (flags & kCkBehaviorBuildingBlock) == 0) {
            root_specs.emplace_back(0u, bid);
            seen_roots.insert(bid);
        }
    }
    if (root_specs.empty()) return out;

    std::map<uint32_t, std::string> sym_by_id;
    std::map<uint32_t, uint32_t> param_owner_by_id;
    std::map<std::string, int> counters{{"b", 0}, {"io", 0}, {"p", 0}, {"op", 0}};
    std::map<int64_t, uint32_t> message_pids_by_val;
    std::vector<uint32_t> object_array_pids, raw_subchunk_pids, attribute_pids, interface_bids;
    std::set<uint32_t> seen_special_pids;
    std::size_t reachable_behaviors = 0;

    auto alloc_sym = [&](const char* prefix, uint32_t obj_id) -> const std::string& {
        auto it = sym_by_id.find(obj_id);
        if (it != sym_by_id.end()) return it->second;
        int n = ++counters[prefix];
        return sym_by_id.emplace(obj_id, std::string(prefix) + std::to_string(n)).first->second;
    };

    auto inspect_value_param = [&](uint32_t pid) {
        if (!seen_special_pids.insert(pid).second) return;
        const ExportedObject* pobj = nullptr;
        if (auto it = plocal_by_id.find(pid); it != plocal_by_id.end()) pobj = it->second;
        else if (auto it2 = pout_by_id.find(pid); it2 != pout_by_id.end()) pobj = it2->second;
        else if (auto it3 = pbare_by_id.find(pid); it3 != pbare_by_id.end()) pobj = it3->second;
        if (!pobj || !field_bool_of(*pobj, "has_state", false)) return;
        const std::string mode = field_str_of(*pobj, "mode");
        const std::string tguid = normalize_guid(field_str_of(*pobj, "type_guid"));
        if (mode == "CKPARAM_MODE_MANAGER") {
            const std::string mguid = normalize_guid(field_str_of(*pobj, "manager_guid"));
            const int64_t mval = field_i64_of(*pobj, "manager_value", 0);
            if (mguid == kManagerGuidMessage) message_pids_by_val.emplace(mval, pid);
            else if (mguid == kManagerGuidAttribute) attribute_pids.push_back(pid);
        } else if (mode == "CKPARAM_MODE_SUBCHUNK") {
            if (tguid == kGuidObjectArray) object_array_pids.push_back(pid);
            else raw_subchunk_pids.push_back(pid);
        }
    };

    std::function<void(uint32_t)> prepass_behavior = [&](uint32_t bid) {
        auto bit = behaviors_by_id.find(bid);
        if (bit == behaviors_by_id.end() || sym_by_id.count(bid)) return;
        const ExportedObject& beh = *bit->second;
        ++reachable_behaviors;
        alloc_sym("b", bid);
        if (field_bool_of(beh, "has_interface", false)) interface_bids.push_back(bid);
        for (uint32_t io_id : behavior_ref_ids(field_entry(beh, "inputs"))) {
            if (ios_by_id.count(io_id)) alloc_sym("io", io_id);
        }
        for (uint32_t io_id : behavior_ref_ids(field_entry(beh, "outputs"))) {
            if (ios_by_id.count(io_id)) alloc_sym("io", io_id);
        }
        const uint32_t tp_id = field_u32_of(beh, "target_parameter");
        if (tp_id != 0 && pins_by_id.count(tp_id)) {
            alloc_sym("p", tp_id);
            param_owner_by_id.emplace(tp_id, bid);
            uint32_t src_id = field_u32_of(*pins_by_id[tp_id], "source");
            if (pbare_by_id.count(src_id)) inspect_value_param(src_id);
        }
        for (uint32_t pid : behavior_ref_ids(field_entry(beh, "local_parameters"))) {
            if (plocal_by_id.count(pid) || pbare_by_id.count(pid)) {
                alloc_sym("p", pid);
                param_owner_by_id.emplace(pid, bid);
                inspect_value_param(pid);
            }
        }
        for (uint32_t sub_id : behavior_ref_ids(field_entry(beh, "sub_behaviors"))) {
            prepass_behavior(sub_id);
        }
        for (uint32_t pid : behavior_ref_ids(field_entry(beh, "in_parameters"))) {
            if (pins_by_id.count(pid)) {
                alloc_sym("p", pid);
                param_owner_by_id.emplace(pid, bid);
                uint32_t src_id = field_u32_of(*pins_by_id[pid], "source");
                if (pbare_by_id.count(src_id)) inspect_value_param(src_id);
            }
        }
        for (uint32_t pid : behavior_ref_ids(field_entry(beh, "out_parameters"))) {
            if (pout_by_id.count(pid)) {
                alloc_sym("p", pid);
                param_owner_by_id.emplace(pid, bid);
                inspect_value_param(pid);
            }
        }
        for (uint32_t op_id : behavior_ref_ids(field_entry(beh, "operations"))) {
            auto oit = ops_by_id.find(op_id);
            if (oit == ops_by_id.end()) continue;
            alloc_sym("op", op_id);
            for (const char* slot : {"in1", "in2"}) {
                uint32_t sid = field_u32_of(*oit->second, slot);
                if (sid != 0 && pins_by_id.count(sid)) {
                    alloc_sym("p", sid);
                    uint32_t src_id = field_u32_of(*pins_by_id[sid], "source");
                    if (pbare_by_id.count(src_id)) inspect_value_param(src_id);
                }
            }
            uint32_t oid = field_u32_of(*oit->second, "out");
            if (oid != 0 && pout_by_id.count(oid)) alloc_sym("p", oid);
        }
    };

    for (const auto& [_, root_bid] : root_specs) {
        prepass_behavior(root_bid);
    }

    std::map<int64_t, std::string> message_name_by_val;
    for (const auto& [mval, sample_pid] : message_pids_by_val) {
        auto pdoc = nmo.run_json({"parameter", "show", std::to_string(sample_pid), source.string()});
        yyjson_val* pd = yyjson_obj_get(pdoc.root(), "data");
        if (auto raw_val = pd ? btk::core::json_str(pd, "value") : std::nullopt) {
            if (auto dec = unquote_param_text(*raw_val); dec.has_value()) {
                message_name_by_val[mval] = *dec;
            }
        }
    }

    auto object_arrays_by_pid = extract_object_arrays(source, object_array_pids, anchors, nmo);
    std::map<uint32_t, std::string> subchunk_hex_by_pid, attr_name_by_pid;
    std::map<uint32_t, LuaInterfaceData> interfaces_by_bid;
    extract_lua_extras(source, stage, raw_subchunk_pids, attribute_pids, interface_bids, nmo,
                       subchunk_hex_by_pid, attr_name_by_pid, interfaces_by_bid);

    btk::core::JsonMutDoc sdoc;
    yyjson_mut_val* sroot = yyjson_mut_obj(sdoc.get());
    yyjson_mut_doc_set_root(sdoc.get(), sroot);
    yyjson_mut_obj_add_int(sdoc.get(), sroot, "schema_version", 1);

    auto encode_value_into = [&](yyjson_mut_val* dst, const ExportedObject& pobj) {
        const std::string mode = field_str_of(pobj, "mode");
        const std::string mguid = normalize_guid(field_str_of(pobj, "manager_guid"));
        const int64_t mval = field_i64_of(pobj, "manager_value", 0);
        yyjson_val* bdf = field_entry(pobj, "buffer_data");
        const std::string buf_hex(bdf ? btk::core::json_str(bdf, "raw_hex").value_or("") : "");
        std::optional<std::string> msg_name;
        if (mguid == kManagerGuidMessage) {
            if (auto mit = message_name_by_val.find(mval); mit != message_name_by_val.end()) msg_name = mit->second;
        }
        std::optional<std::string> attr_name;
        if (mguid == kManagerGuidAttribute) {
            if (auto ait = attr_name_by_pid.find(pobj.id); ait != attr_name_by_pid.end()) attr_name = ait->second;
        }
        std::optional<std::string> sub_hex;
        if (auto sit = subchunk_hex_by_pid.find(pobj.id); sit != subchunk_hex_by_pid.end()) sub_hex = sit->second;
        const std::vector<uint32_t>* oa_ptr = nullptr;
        if (auto oait = object_arrays_by_pid.find(pobj.id); oait != object_arrays_by_pid.end()) oa_ptr = &oait->second;

        add_decoded_param_fields(
            sdoc.get(), dst, field_str_of(pobj, "type_guid"),
            mode.empty() ? "CKPARAM_MODE_NONE" : mode,
            field_bool_of(pobj, "has_state", false),
            buf_hex, field_u32_of(pobj, "object_ref"),
            mguid, mval, msg_name, attr_name, sub_hex, oa_ptr,
            anchors, sym_by_id);
    };

    auto serialize_pin = [&](uint32_t pid, bool include_kind) -> yyjson_mut_val* {
        const ExportedObject& pobj = *pins_by_id.at(pid);
        yyjson_mut_val* entry = yyjson_mut_obj(sdoc.get());
        yyjson_mut_obj_add_strcpy(sdoc.get(), entry, "sym", sym_by_id.at(pid).c_str());
        yyjson_mut_obj_add_strcpy(sdoc.get(), entry, "name", pobj.name.c_str());
        const std::string tguid = normalize_guid(field_str_of(pobj, "type_guid"));
        yyjson_mut_obj_add_strcpy(sdoc.get(), entry, "type_guid", tguid.c_str());
        if (include_kind && field_i64_of(pobj, "is_shared", 0) != 0) {
            yyjson_mut_obj_add_bool(sdoc.get(), entry, "shared", true);
        }
        if (field_i64_of(pobj, "is_disabled", 0) != 0) {
            yyjson_mut_obj_add_bool(sdoc.get(), entry, "disabled", true);
        }
        const uint32_t src_id = field_u32_of(pobj, "source");
        if (src_id != 0) {
            if (auto sit = sym_by_id.find(src_id); sit != sym_by_id.end()) {
                yyjson_mut_obj_add_strcpy(sdoc.get(), entry, "source", sit->second.c_str());
            } else if (auto bit = pbare_by_id.find(src_id); bit != pbare_by_id.end()) {
                const ExportedObject& bare = *bit->second;
                yyjson_mut_val* inl = yyjson_mut_obj(sdoc.get());
                const std::string bname = bare.name.empty() ? pobj.name : bare.name;
                const std::string bguid = normalize_guid(field_str_of(bare, "type_guid"));
                yyjson_mut_obj_add_strcpy(sdoc.get(), inl, "name", bname.c_str());
                yyjson_mut_obj_add_strcpy(sdoc.get(), inl, "type_guid", bguid.c_str());
                encode_value_into(inl, bare);
                yyjson_mut_obj_add_val(sdoc.get(), entry, "inline_value", inl);
            }
        }
        return entry;
    };

    auto serialize_destinations = [&](const ExportedObject& pobj) -> yyjson_mut_val* {
        yyjson_val* df = field_entry(pobj, "destination_ids");
        yyjson_val* items = df ? yyjson_obj_get(df, "items") : nullptr;
        if (!items || !yyjson_is_arr(items)) return nullptr;
        yyjson_mut_val* darr = nullptr;
        std::size_t i = 0, m = 0;
        yyjson_val* dv = nullptr;
        yyjson_arr_foreach(items, i, m, dv) {
            uint32_t did = static_cast<uint32_t>(yyjson_get_uint(dv));
            if (sym_by_id.count(did) && (plocal_by_id.count(did) || pout_by_id.count(did))) {
                if (!darr) darr = yyjson_mut_arr(sdoc.get());
                yyjson_mut_arr_add_strcpy(sdoc.get(), darr, sym_by_id.at(did).c_str());
            }
        }
        return darr;
    };

    std::function<yyjson_mut_val*(uint32_t, std::optional<uint32_t>)> serialize_behavior =
        [&](uint32_t bid, std::optional<uint32_t> owner_id) -> yyjson_mut_val* {
        const ExportedObject& beh = *behaviors_by_id.at(bid);
        const uint32_t flags = field_flags_u32_of(beh, "flags");
        const bool is_bb = (flags & kCkBehaviorBuildingBlock) != 0;

        yyjson_mut_val* node = yyjson_mut_obj(sdoc.get());
        yyjson_mut_obj_add_strcpy(sdoc.get(), node, "sym", sym_by_id.at(bid).c_str());
        yyjson_mut_obj_add_str(sdoc.get(), node, "kind", is_bb ? "bb" : "graph");
        yyjson_mut_obj_add_strcpy(sdoc.get(), node, "name", beh.name.c_str());
        if (owner_id.has_value()) {
            auto oa = (*owner_id != 0) ? anchors.anchor_for_id(*owner_id) : std::nullopt;
            if (oa.has_value()) yyjson_mut_obj_add_val(sdoc.get(), node, "owner", ObjectAnchorTable::to_json(sdoc.get(), *oa));
            else yyjson_mut_obj_add_null(sdoc.get(), node, "owner");
        }
        if (is_bb) {
            const std::string bguid = normalize_guid(field_str_of(beh, "block_guid"));
            yyjson_mut_obj_add_strcpy(sdoc.get(), node, "block_guid", bguid.c_str());
        }
        yyjson_mut_obj_add_uint(sdoc.get(), node, "flags", flags);
        if (const int64_t prio = field_i64_of(beh, "priority", 0); prio != 0) {
            yyjson_mut_obj_add_int(sdoc.get(), node, "priority", prio);
        }
        if (const int64_t compat = field_i64_of(beh, "compatible_class_id", 0); compat != 0) {
            yyjson_mut_obj_add_int(sdoc.get(), node, "compatible_class", compat);
        }
        if (const int64_t bver = field_i64_of(beh, "block_version", 0); bver != 0) {
            yyjson_mut_obj_add_int(sdoc.get(), node, "block_version", bver);
        }
        if (const uint32_t rflags = field_flags_u32_of(beh, "runtime_flags"); rflags != 0) {
            yyjson_mut_obj_add_uint(sdoc.get(), node, "runtime_flags", rflags);
        }
        if (field_bool_of(beh, "has_single_activity", false)) {
            yyjson_mut_obj_add_bool(sdoc.get(), node, "has_activity", true);
            if (const uint32_t aflags = field_flags_u32_of(beh, "single_activity_flags"); aflags != 0) {
                yyjson_mut_obj_add_uint(sdoc.get(), node, "activity_flags", aflags);
            }
        }

        for (const char* io_key : {"inputs", "outputs"}) {
            yyjson_mut_val* io_arr = nullptr;
            for (uint32_t io_id : behavior_ref_ids(field_entry(beh, io_key))) {
                auto iit = ios_by_id.find(io_id);
                if (iit == ios_by_id.end()) continue;
                if (!io_arr) io_arr = yyjson_mut_arr(sdoc.get());
                yyjson_mut_val* ioe = yyjson_mut_obj(sdoc.get());
                yyjson_mut_obj_add_strcpy(sdoc.get(), ioe, "sym", sym_by_id.at(io_id).c_str());
                yyjson_mut_obj_add_strcpy(sdoc.get(), ioe, "name", iit->second->name.c_str());
                if ((field_i64_of(*iit->second, "old_flags", 0) & kCkBehaviorIoActive) != 0) {
                    yyjson_mut_obj_add_bool(sdoc.get(), ioe, "active", true);
                }
                yyjson_mut_arr_append(io_arr, ioe);
            }
            if (io_arr) yyjson_mut_obj_add_val(sdoc.get(), node, io_key, io_arr);
        }

        const uint32_t tp_id = field_u32_of(beh, "target_parameter");
        if (tp_id != 0 && pins_by_id.count(tp_id)) {
            yyjson_mut_obj_add_val(sdoc.get(), node, "target_parameter", serialize_pin(tp_id, false));
        }

        {
            yyjson_mut_val* in_arr = nullptr;
            for (uint32_t pid : behavior_ref_ids(field_entry(beh, "in_parameters"))) {
                if (!pins_by_id.count(pid)) continue;
                if (!in_arr) in_arr = yyjson_mut_arr(sdoc.get());
                if (param_owner_by_id[pid] != bid) {
                    yyjson_mut_val* ro = yyjson_mut_obj(sdoc.get());
                    yyjson_mut_obj_add_strcpy(sdoc.get(), ro, "ref", sym_by_id.at(pid).c_str());
                    yyjson_mut_arr_append(in_arr, ro);
                } else {
                    yyjson_mut_arr_append(in_arr, serialize_pin(pid, true));
                }
            }
            if (in_arr) yyjson_mut_obj_add_val(sdoc.get(), node, "in_parameters", in_arr);
        }

        {
            yyjson_mut_val* out_arr = nullptr;
            for (uint32_t pid : behavior_ref_ids(field_entry(beh, "out_parameters"))) {
                auto pit = pout_by_id.find(pid);
                if (pit == pout_by_id.end()) continue;
                if (!out_arr) out_arr = yyjson_mut_arr(sdoc.get());
                if (param_owner_by_id[pid] != bid) {
                    yyjson_mut_val* ro = yyjson_mut_obj(sdoc.get());
                    yyjson_mut_obj_add_strcpy(sdoc.get(), ro, "ref", sym_by_id.at(pid).c_str());
                    yyjson_mut_arr_append(out_arr, ro);
                    continue;
                }
                const ExportedObject& pobj = *pit->second;
                yyjson_mut_val* pe = yyjson_mut_obj(sdoc.get());
                yyjson_mut_obj_add_strcpy(sdoc.get(), pe, "sym", sym_by_id.at(pid).c_str());
                yyjson_mut_obj_add_strcpy(sdoc.get(), pe, "name", pobj.name.c_str());
                const std::string tguid = normalize_guid(field_str_of(pobj, "type_guid"));
                yyjson_mut_obj_add_strcpy(sdoc.get(), pe, "type_guid", tguid.c_str());
                encode_value_into(pe, pobj);
                if (yyjson_mut_val* dests = serialize_destinations(pobj)) {
                    yyjson_mut_obj_add_val(sdoc.get(), pe, "destinations", dests);
                }
                yyjson_mut_arr_append(out_arr, pe);
            }
            if (out_arr) yyjson_mut_obj_add_val(sdoc.get(), node, "out_parameters", out_arr);
        }

        {
            yyjson_mut_val* loc_arr = nullptr;
            for (uint32_t pid : behavior_ref_ids(field_entry(beh, "local_parameters"))) {
                const ExportedObject* pobj = nullptr;
                if (auto it = plocal_by_id.find(pid); it != plocal_by_id.end()) pobj = it->second;
                else if (auto it2 = pbare_by_id.find(pid); it2 != pbare_by_id.end()) pobj = it2->second;
                if (!pobj) continue;
                if (!loc_arr) loc_arr = yyjson_mut_arr(sdoc.get());
                yyjson_mut_val* pe = yyjson_mut_obj(sdoc.get());
                yyjson_mut_obj_add_strcpy(sdoc.get(), pe, "sym", sym_by_id.at(pid).c_str());
                yyjson_mut_obj_add_strcpy(sdoc.get(), pe, "name", pobj->name.c_str());
                if (field_i64_of(*pobj, "is_myself", 0) != 0) {
                    yyjson_mut_obj_add_str(sdoc.get(), pe, "kind", "this");
                } else {
                    if (field_i64_of(*pobj, "is_setting", 0) != 0) {
                        yyjson_mut_obj_add_str(sdoc.get(), pe, "kind", "setting");
                    }
                    const std::string tguid = normalize_guid(field_str_of(*pobj, "type_guid"));
                    yyjson_mut_obj_add_strcpy(sdoc.get(), pe, "type_guid", tguid.c_str());
                    encode_value_into(pe, *pobj);
                }
                yyjson_mut_arr_append(loc_arr, pe);
            }
            if (loc_arr) yyjson_mut_obj_add_val(sdoc.get(), node, "local_parameters", loc_arr);
        }

        if (!is_bb) {
            yyjson_mut_val* sub_arr = nullptr;
            for (uint32_t sub_id : behavior_ref_ids(field_entry(beh, "sub_behaviors"))) {
                if (!behaviors_by_id.count(sub_id)) continue;
                if (!sub_arr) sub_arr = yyjson_mut_arr(sdoc.get());
                yyjson_mut_arr_append(sub_arr, serialize_behavior(sub_id, std::nullopt));
            }
            if (sub_arr) yyjson_mut_obj_add_val(sdoc.get(), node, "sub_behaviors", sub_arr);

            yyjson_mut_val* ops_arr = nullptr;
            for (uint32_t op_id : behavior_ref_ids(field_entry(beh, "operations"))) {
                auto oit = ops_by_id.find(op_id);
                if (oit == ops_by_id.end()) continue;
                if (!ops_arr) ops_arr = yyjson_mut_arr(sdoc.get());
                const ExportedObject& op_obj = *oit->second;
                yyjson_mut_val* oe = yyjson_mut_obj(sdoc.get());
                yyjson_mut_obj_add_strcpy(sdoc.get(), oe, "sym", sym_by_id.at(op_id).c_str());
                const std::string oguid = normalize_guid(field_str_of(op_obj, "operation_guid"));
                yyjson_mut_obj_add_strcpy(sdoc.get(), oe, "operation_guid", oguid.c_str());
                for (const char* slot : {"in1", "in2"}) {
                    uint32_t sid = field_u32_of(op_obj, slot);
                    if (sid != 0 && pins_by_id.count(sid)) {
                        yyjson_mut_obj_add_val(sdoc.get(), oe, slot, serialize_pin(sid, false));
                    }
                }
                uint32_t out_id = field_u32_of(op_obj, "out");
                if (out_id != 0 && pout_by_id.count(out_id)) {
                    const ExportedObject& out_obj = *pout_by_id.at(out_id);
                    yyjson_mut_val* out_e = yyjson_mut_obj(sdoc.get());
                    yyjson_mut_obj_add_strcpy(sdoc.get(), out_e, "sym", sym_by_id.at(out_id).c_str());
                    const std::string out_guid = normalize_guid(field_str_of(out_obj, "type_guid"));
                    yyjson_mut_obj_add_strcpy(sdoc.get(), out_e, "type_guid", out_guid.c_str());
                    if (yyjson_mut_val* dests = serialize_destinations(out_obj)) {
                        yyjson_mut_obj_add_val(sdoc.get(), out_e, "destinations", dests);
                    }
                    yyjson_mut_obj_add_val(sdoc.get(), oe, "out", out_e);
                }
                yyjson_mut_arr_append(ops_arr, oe);
            }
            if (ops_arr) yyjson_mut_obj_add_val(sdoc.get(), node, "operations", ops_arr);

            yyjson_mut_val* lks_arr = nullptr;
            for (uint32_t lid : behavior_ref_ids(field_entry(beh, "sub_behavior_links"))) {
                auto lit = links_by_id.find(lid);
                if (lit == links_by_id.end()) continue;
                const ExportedObject& lobj = *lit->second;
                const uint32_t in_io = field_u32_of(lobj, "in_io");
                const uint32_t out_io = field_u32_of(lobj, "out_io");
                auto fit = sym_by_id.find(in_io);
                auto tit = sym_by_id.find(out_io);
                if (fit == sym_by_id.end() || tit == sym_by_id.end()) continue;
                if (!lks_arr) lks_arr = yyjson_mut_arr(sdoc.get());
                yyjson_mut_val* le = yyjson_mut_obj(sdoc.get());
                yyjson_mut_obj_add_strcpy(sdoc.get(), le, "from", fit->second.c_str());
                yyjson_mut_obj_add_strcpy(sdoc.get(), le, "to", tit->second.c_str());
                int64_t delay = field_i64_of(lobj, "initial_activation_delay", 0);
                if (delay == 0) delay = field_i64_of(lobj, "activation_delay", 0);
                if (delay != 0) yyjson_mut_obj_add_int(sdoc.get(), le, "delay", delay);
                yyjson_mut_arr_append(lks_arr, le);
            }
            if (lks_arr) yyjson_mut_obj_add_val(sdoc.get(), node, "links", lks_arr);
        }

        if (auto iit = interfaces_by_bid.find(bid); iit != interfaces_by_bid.end()) {
            yyjson_mut_val* iface = yyjson_mut_obj(sdoc.get());
            yyjson_mut_obj_add_strcpy(sdoc.get(), iface, "layouts_hex", iit->second.layouts_hex.c_str());
            yyjson_mut_val* larr = yyjson_mut_arr(sdoc.get());
            for (int64_t lv : iit->second.labels) yyjson_mut_arr_add_int(sdoc.get(), larr, lv);
            yyjson_mut_obj_add_val(sdoc.get(), iface, "labels", larr);
            yyjson_mut_obj_add_val(sdoc.get(), node, "interface", iface);
        }

        return node;
    };

    yyjson_mut_val* scripts_arr = yyjson_mut_arr(sdoc.get());
    for (const auto& [owner_id, root_bid] : root_specs) {
        yyjson_mut_arr_append(scripts_arr, serialize_behavior(root_bid, owner_id));
    }
    yyjson_mut_obj_add_val(sdoc.get(), sroot, "scripts", scripts_arr);

    out.scripts = root_specs.size();
    out.behaviors = reachable_behaviors;
    out.json_text = sdoc.dump(true) + "\n";
    return out;
}

} // namespace

UnpackResult unpack_level(
    const std::filesystem::path& source_in,
    const std::filesystem::path& out_dir_in,
    const btk::core::Nmo& nmo,
    const UnpackOptions& opts) {
    const auto source = std::filesystem::weakly_canonical(source_in);
    if (!std::filesystem::is_regular_file(source)) {
        throw std::runtime_error("source .nmo file not found: " + source.string());
    }
    if (std::filesystem::is_symlink(out_dir_in)) {
        throw std::invalid_argument("unpack output directory must not be a symlink");
    }
    const auto out_dir = std::filesystem::absolute(out_dir_in);
    const auto cwd = std::filesystem::weakly_canonical(std::filesystem::current_path());
    {
        std::error_code ec;
        auto out_canon = std::filesystem::weakly_canonical(out_dir, ec);
        if (!ec && out_canon == cwd) {
            throw std::invalid_argument("unpack output directory must be a dedicated folder");
        }
    }
    if (std::filesystem::exists(out_dir) && !opts.overwrite) {
        if (!std::filesystem::is_directory(out_dir) || !std::filesystem::is_empty(out_dir)) {
            throw std::runtime_error("output directory exists and is non-empty (pass --overwrite): " + out_dir.string());
        }
    }

    UnpackResult res;
    res.source_name = source.filename().string();
    res.out_dir = out_dir;

    // 1. Validate object classes
    const auto all_objs = nmo.object_list(source);
    std::map<std::string, int> class_counts;
    std::map<uint32_t, std::string> class_by_id;
    for (const auto& o : all_objs) {
        class_counts[o.class_name]++;
        class_by_id[o.id] = o.class_name;
    }
    std::vector<std::string> unsupported;
    for (const auto& [cls, cnt] : class_counts) {
        if (!kSupportedClasses.count(cls)) {
            unsupported.push_back(cls);
            res.skipped_classes[cls] = cnt;
        }
    }
    if (!unsupported.empty()) {
        std::ostringstream msg;
        for (std::size_t i = 0; i < unsupported.size(); ++i) {
            if (i > 0) msg << ", ";
            msg << unsupported[i] << " (" << res.skipped_classes[unsupported[i]] << ")";
        }
        if (!opts.allow_unsupported) {
            throw std::runtime_error("unsupported object classes in " + res.source_name + ": " + msg.str());
        }
        res.warnings.push_back("skipped unsupported classes: " + msg.str());
    }

    // Atomic staging directory
    std::filesystem::create_directories(out_dir.parent_path());
    static std::atomic<uint64_t> s_seq{0};
    const auto stage = out_dir.parent_path() /
        ("." + out_dir.filename().string() + ".unpack-" +
         std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + "-" +
         std::to_string(++s_seq));
    std::filesystem::create_directories(stage);
    const auto backup = out_dir.parent_path() / (stage.filename().string() + "-old");

    try {
        std::set<std::string> used_paths;

        // 2. Textures
        auto texs = class_counts["CKTexture"] > 0
            ? export_objects_with_fields(nmo, source, "CKTexture")
            : std::vector<ExportedObject>{};
        std::map<uint32_t, const ExportedObject*> tex_by_id;
        std::map<uint32_t, std::string> embedded_paths;
        for (const auto& t : texs) {
            tex_by_id[t.id] = &t;
            if (is_embedded_texture(t)) {
                auto ttmp = stage / (".tex_" + std::to_string(t.id));
                std::filesystem::create_directories(ttmp);
                try {
                    (void)nmo.run({"texture", "extract", "--id", std::to_string(t.id),
                                   "--format", "png", "--out-dir", ttmp.string(), source.string()});
                    std::filesystem::path png;
                    for (const auto& e : std::filesystem::directory_iterator(ttmp)) {
                        if (e.path().extension() == ".png") { png = e.path(); break; }
                    }
                    if (!png.empty()) {
                        std::filesystem::create_directories(stage / "textures");
                        std::string stem = sanitize_stem(t.name, "texture_" + std::to_string(t.id));
                        std::string rel = unique_relpath("textures", stem, t.id, ".png", used_paths);
                        std::filesystem::rename(png, stage / rel);
                        embedded_paths[t.id] = rel;
                        ++res.counts.textures_embedded;
                    } else {
                        res.warnings.push_back("embedded texture " + t.name + " produced no PNG");
                    }
                } catch (const std::exception& ex) {
                    res.warnings.push_back("failed to extract texture " + t.name + ": " + ex.what());
                }
                std::error_code ec;
                std::filesystem::remove_all(ttmp, ec);
            } else {
                ++res.counts.textures_external;
            }
        }

        // 3. Build manifest.json
        btk::core::JsonMutDoc mdoc;
        yyjson_mut_val* root = yyjson_mut_obj(mdoc.get());
        yyjson_mut_doc_set_root(mdoc.get(), root);
        yyjson_mut_obj_add_int(mdoc.get(), root, "version", 1);

        const std::string doc_name = source.stem().empty() ? "Level" : source.stem().string();
        yyjson_mut_val* dinfo = yyjson_mut_obj(mdoc.get());
        yyjson_mut_obj_add_strcpy(mdoc.get(), dinfo, "name", doc_name.c_str());
        yyjson_mut_obj_add_str(mdoc.get(), dinfo, "kind", "objects");
        yyjson_mut_obj_add_val(mdoc.get(), root, "document", dinfo);

        // Materials (preserving order, deduplicating identical duplicates, disambiguating conflicting ones)
        auto mats = class_counts["CKMaterial"] > 0
            ? export_objects_with_fields(nmo, source, "CKMaterial")
            : std::vector<ExportedObject>{};
        yyjson_mut_val* mats_arr = yyjson_mut_arr(mdoc.get());
        std::map<std::string, std::string> mat_json_by_name;
        std::map<std::string, uint32_t> canonical_id_by_mat_name;
        std::map<uint32_t, std::string> mat_name_by_id;
        std::map<uint32_t, uint32_t> alias_by_id;
        std::set<uint32_t> bound_tex_ids;
        for (const auto& m : mats) {
            for (int slot = 0; slot < 4; ++slot) {
                const std::string tkey = "texture_" + std::to_string(slot);
                const uint32_t tid = static_cast<uint32_t>(field_i64_of(m, tkey.c_str(), 0));
                if (tid != 0) bound_tex_ids.insert(tid);
            }
            std::string mname = m.name;
            if (mname.empty()) {
                mname = "Material_" + std::to_string(m.id);
                res.warnings.push_back("unnamed CKMaterial #" + std::to_string(m.id) + " renamed to '" + mname + "'");
            }
            btk::core::JsonMutDoc tmp_d;
            yyjson_mut_val* entry = build_unpack_material_entry(
                tmp_d.get(), m, tex_by_id, embedded_paths, mname, &res.warnings);
            yyjson_mut_doc_set_root(tmp_d.get(), entry);
            const std::string serialized = tmp_d.dump(false);
            if (auto it = mat_json_by_name.find(mname); it != mat_json_by_name.end()) {
                if (it->second == serialized) {
                    mat_name_by_id[m.id] = mname;
                    alias_by_id[m.id] = canonical_id_by_mat_name.at(mname);
                    continue;
                }
                std::string disambig = mname + "__" + std::to_string(m.id);
                int idx = 2;
                while (mat_json_by_name.count(disambig)) {
                    disambig = mname + "__" + std::to_string(m.id) + "_" + std::to_string(idx++);
                }
                btk::core::JsonMutDoc tmp_d2;
                yyjson_mut_val* entry2 = build_unpack_material_entry(
                    tmp_d2.get(), m, tex_by_id, embedded_paths, disambig, &res.warnings);
                yyjson_mut_doc_set_root(tmp_d2.get(), entry2);
                mat_json_by_name[disambig] = tmp_d2.dump(false);
                canonical_id_by_mat_name[disambig] = m.id;
                yyjson_mut_arr_append(mats_arr, yyjson_mut_val_mut_copy(mdoc.get(), entry2));
                mat_name_by_id[m.id] = disambig;
                res.warnings.push_back(
                    "duplicate conflicting CKMaterial '" + mname + "' (#" + std::to_string(m.id) +
                    ") disambiguated to '" + disambig + "'");
            } else {
                mat_json_by_name[mname] = serialized;
                canonical_id_by_mat_name[mname] = m.id;
                yyjson_mut_arr_append(mats_arr, yyjson_mut_val_mut_copy(mdoc.get(), entry));
                mat_name_by_id[m.id] = mname;
            }
            ++res.counts.materials;
        }
        std::map<uint32_t, std::string> extra_renamed_names;
        for (const auto& t : texs) {
            if (bound_tex_ids.count(t.id)) continue;
            std::string tname = t.name;
            if (tname.empty()) {
                tname = "Texture_" + std::to_string(t.id);
                extra_renamed_names[t.id] = tname;
                res.warnings.push_back("unnamed CKTexture #" + std::to_string(t.id) + " renamed to '" + tname + "'");
            }
            bool is_ext = false;
            std::string tpath;
            if (auto eit = embedded_paths.find(t.id); eit != embedded_paths.end()) {
                tpath = eit->second;
            } else if (!is_embedded_texture(t)) {
                is_ext = true;
                if (yyjson_val* sf = field_entry(t, "slot_filenames")) {
                    if (yyjson_val* items = yyjson_obj_get(sf, "items"); items && yyjson_is_arr(items)) {
                        yyjson_val* first = yyjson_arr_get(items, 0);
                        if (first && yyjson_is_str(first)) {
                            tpath = decode_slot_filename(std::string_view(yyjson_get_str(first), yyjson_get_len(first)));
                        }
                    }
                }
                if (tpath.empty()) tpath = tname + ".bmp";
            } else {
                continue;
            }
            std::string fmt;
            if (field_bool_of(t, "has_desired_video_format", false)) {
                const std::string dvf = field_str_of(t, "desired_video_format");
                if (dvf == "_32_ARGB8888") fmt = "argb8888";
                else if (dvf == "_32_RGB888") fmt = "rgb888";
                else if (dvf == "_16_RGB565") fmt = "rgb565";
                else if (dvf == "_16_ARGB1555") fmt = "argb1555";
                else if (dvf == "_16_ARGB4444") fmt = "argb4444";
            }
            std::string carrier = "__btk_tex_" + tname;
            int cidx = 2;
            while (mat_json_by_name.count(carrier)) {
                carrier = "__btk_tex_" + tname + "_" + std::to_string(cidx++);
            }
            yyjson_mut_val* centry = yyjson_mut_obj(mdoc.get());
            yyjson_mut_obj_add_strcpy(mdoc.get(), centry, "name", carrier.c_str());
            yyjson_mut_val* diff = yyjson_mut_arr(mdoc.get());
            for (int k = 0; k < 4; ++k) yyjson_mut_arr_add_real(mdoc.get(), diff, 1.0);
            yyjson_mut_obj_add_val(mdoc.get(), centry, "diffuse", diff);
            if (is_ext) yyjson_mut_obj_add_str(mdoc.get(), centry, "texture_save", "external");
            if (!fmt.empty()) yyjson_mut_obj_add_strcpy(mdoc.get(), centry, "texture_format", fmt.c_str());
            yyjson_mut_obj_add_strcpy(mdoc.get(), centry, "texture", tpath.c_str());
            yyjson_mut_obj_add_strcpy(mdoc.get(), centry, "texture_name", tname.c_str());
            yyjson_mut_arr_append(mats_arr, centry);
            mat_json_by_name[carrier] = "{}";
        }
        yyjson_mut_obj_add_val(mdoc.get(), root, "materials", mats_arr);

        // Groups (preserving exact order, empty groups, and duplicate group aliases)
        auto raw_groups = class_counts["CKGroup"] > 0
            ? export_objects_with_fields(nmo, source, "CKGroup")
            : std::vector<ExportedObject>{};
        std::vector<std::string> group_names_ordered;
        std::map<std::string, uint32_t> canonical_id_by_group_name;
        std::map<uint32_t, std::vector<std::string>> obj_groups_by_id;
        std::map<uint32_t, std::string> renamed_names = mat_name_by_id;
        for (const auto& [tid, tnm] : extra_renamed_names) renamed_names.emplace(tid, tnm);

        if (!raw_groups.empty() || class_counts["CKGroup"] == 0) {
            for (const auto& grp : raw_groups) {
                std::string gname = grp.name;
                if (gname.empty()) {
                    gname = "Group_" + std::to_string(grp.id);
                    renamed_names[grp.id] = gname;
                    res.warnings.push_back("unnamed CKGroup #" + std::to_string(grp.id) + " renamed to '" + gname + "'");
                }
                if (!canonical_id_by_group_name.count(gname)) {
                    canonical_id_by_group_name[gname] = grp.id;
                    group_names_ordered.push_back(gname);
                } else {
                    alias_by_id[grp.id] = canonical_id_by_group_name[gname];
                }
                if (yyjson_val* oids_f = field_entry(grp, "object_ids")) {
                    if (yyjson_val* items = yyjson_obj_get(oids_f, "items"); items && yyjson_is_arr(items)) {
                        std::size_t mi = 0, mm = 0;
                        yyjson_val* mv = nullptr;
                        yyjson_arr_foreach(items, mi, mm, mv) {
                            uint32_t mid = static_cast<uint32_t>(yyjson_get_uint(mv));
                            if (mid != 0) {
                                auto& vec = obj_groups_by_id[mid];
                                if (std::find(vec.begin(), vec.end(), gname) == vec.end()) {
                                    vec.push_back(gname);
                                }
                            }
                        }
                    }
                }
            }
        } else {
            for (const auto& [gname, mems] : nmo.groups(source)) {
                group_names_ordered.push_back(gname);
                for (const auto& mem : mems) {
                    if (mem.id != 0) obj_groups_by_id[mem.id].push_back(gname);
                }
            }
        }

        yyjson_mut_val* grps_arr = yyjson_mut_arr(mdoc.get());
        for (const auto& gname : group_names_ordered) {
            yyjson_mut_val* go = yyjson_mut_obj(mdoc.get());
            yyjson_mut_obj_add_strcpy(mdoc.get(), go, "name", gname.c_str());
            yyjson_mut_arr_append(grps_arr, go);
            ++res.counts.groups;
        }
        yyjson_mut_obj_add_val(mdoc.get(), root, "groups", grps_arr);

        // Objects (3D entities, CKBeObject, CKDataArray) sorted by ID
        auto be_objs = export_objects_with_fields(nmo, source, "CKBeObject");
        std::vector<const ExportedObject*> manifest_objs;
        std::map<std::string, int> name_freq;
        std::set<std::string> reserved_refs;
        for (const auto& eo : be_objs) {
            auto cit = class_by_id.find(eo.id);
            const std::string cls = (cit == class_by_id.end()) ? "CK3dObject" : cit->second;
            if (!kManifestObjectClasses.count(cls)) continue;
            manifest_objs.push_back(&eo);
            if (!eo.name.empty()) {
                name_freq[eo.name]++;
                reserved_refs.insert(eo.name);
            }
        }
        std::sort(manifest_objs.begin(), manifest_objs.end(), [](const ExportedObject* a, const ExportedObject* b) {
            return a->id < b->id;
        });

        std::map<uint32_t, std::string> ref_by_id;
        std::set<uint32_t> needs_explicit_id;
        std::map<uint32_t, uint32_t> entity_by_mesh_id;
        for (const auto* eo : manifest_objs) {
            if (eo->name.empty()) {
                renamed_names[eo->id] = "Object_" + std::to_string(eo->id);
            }
            if (eo->name.empty() || name_freq[eo->name] > 1) {
                needs_explicit_id.insert(eo->id);
                std::string cand = "obj_" + std::to_string(eo->id);
                int suffix = 2;
                while (reserved_refs.count(cand)) {
                    cand = "obj_" + std::to_string(eo->id) + "_" + std::to_string(suffix++);
                }
                reserved_refs.insert(cand);
                ref_by_id[eo->id] = cand;
            } else {
                ref_by_id[eo->id] = eo->name;
            }
            const std::string cls = class_by_id.count(eo->id) ? class_by_id[eo->id] : "CK3dObject";
            if (k3dEntityClasses.count(cls)) {
                const uint32_t mid = field_u32_of(*eo, "current_mesh");
                if (mid != 0 && !entity_by_mesh_id.count(mid)) {
                    entity_by_mesh_id[mid] = eo->id;
                }
            }
        }

        std::vector<std::pair<uint32_t, std::string>> unattached_meshes;
        for (const auto& ao : all_objs) {
            if (ao.class_name != "CKMesh" || entity_by_mesh_id.count(ao.id)) continue;
            std::string mname = ao.name;
            if (mname.empty()) {
                mname = "Mesh_" + std::to_string(ao.id);
                renamed_names[ao.id] = mname;
                res.warnings.push_back("unnamed CKMesh #" + std::to_string(ao.id) + " renamed to '" + mname + "'");
            }
            unattached_meshes.emplace_back(ao.id, std::move(mname));
        }

        ObjectAnchorTable anchors(all_objs, renamed_names, entity_by_mesh_id, alias_by_id);

        // Meshes: prefer native bridge mesh_view, fall back to CKMesh export + CLI `mesh export`
        auto bridge = nmo.native_bridge();
        std::map<uint32_t, ExportedObject> ckmeshes_by_id;
        std::map<uint32_t, std::filesystem::path> raw_mesh_objs;
        const auto mesh_tmp = stage / ".meshes_raw";
        if (!bridge && class_counts["CKMesh"] > 0) {
            for (auto& mo : export_objects_with_fields(nmo, source, "CKMesh")) {
                ckmeshes_by_id.emplace(mo.id, std::move(mo));
            }
            std::filesystem::create_directories(mesh_tmp);
            try {
                (void)nmo.run({"mesh", "export", "--all", "--out-dir", mesh_tmp.string(), source.string()});
                for (const auto& e : std::filesystem::directory_iterator(mesh_tmp)) {
                    if (e.path().extension() != ".obj") continue;
                    const std::string stem = e.path().stem().string();
                    auto us = stem.rfind('_');
                    if (us != std::string::npos) {
                        try {
                            uint32_t mid = static_cast<uint32_t>(std::stoul(stem.substr(us + 1)));
                            raw_mesh_objs[mid] = e.path();
                        } catch (...) {}
                    }
                }
            } catch (const std::exception& ex) {
                res.warnings.push_back(std::string("bulk mesh export failed: ") + ex.what());
            }
        }

        auto load_mesh_payload = [&](uint32_t mid) -> std::optional<MeshPayload> {
            if (bridge) {
                std::optional<btk::core::NativeMeshView> mv;
                try { mv = bridge->mesh_view(source, mid); } catch (...) {}
                if (mv.has_value()) {
                    MeshPayload mp;
                    const std::size_t nv = mv->vertex_count;
                    if (mv->vertices.size() >= nv * 8) {
                        mp.positions.resize(nv);
                        mp.normals.resize(nv);
                        mp.uvs.resize(nv);
                        bool all_zero = true;
                        for (std::size_t i = 0; i < nv; ++i) {
                            const float* v = mv->vertices.data() + i * 8;
                            mp.positions[i] = {v[0], v[1], v[2]};
                            mp.normals[i] = {v[3], v[4], v[5]};
                            mp.uvs[i] = {v[6], v[7]};
                            if (all_zero && (v[3] != 0.0f || v[4] != 0.0f || v[5] != 0.0f)) {
                                all_zero = false;
                            }
                        }
                        mp.indices.assign(mv->indices.begin(), mv->indices.end());
                        mp.face_mats = mv->face_materials;
                        mp.mat_slot_ids = mv->material_ids;
                        if (mv->prelit() || all_zero) {
                            try {
                                auto mdoc_j = bridge->export_object_json(source, mid);
                                if (yyjson_val* flds = yyjson_obj_get(mdoc_j.root(), "fields"); flds && yyjson_is_arr(flds)) {
                                    std::size_t fi = 0, fm = 0;
                                    yyjson_val* f = nullptr;
                                    yyjson_arr_foreach(flds, fi, fm, f) {
                                        auto fn = btk::core::json_str(f, "name").value_or("");
                                        if (fn == "zero_normals_stored") {
                                            mp.zero_normals_stored = btk::core::json_bool(f, "value").value_or(false);
                                        } else if (fn == "vertex_colors" && mv->prelit()) {
                                            mp.vertex_rgb = parse_vertex_rgb(yyjson_obj_get(f, "items"), nv);
                                        }
                                    }
                                }
                            } catch (...) {
                            }
                        }
                    }
                    return mp;
                }
            }
            auto mit = ckmeshes_by_id.find(mid);
            if (mit == ckmeshes_by_id.end()) return std::nullopt;
            const ExportedObject& mesh = mit->second;
            MeshPayload mp;
            if (yyjson_val* mg = field_entry(mesh, "material_groups")) {
                if (yyjson_val* items = yyjson_obj_get(mg, "items"); items && yyjson_is_arr(items)) {
                    std::size_t i = 0, m = 0;
                    yyjson_val* iv = nullptr;
                    yyjson_arr_foreach(items, i, m, iv) {
                        uint32_t m_id = 0;
                        if (yyjson_val* sflds = yyjson_obj_get(iv, "fields"); sflds && yyjson_is_arr(sflds)) {
                            std::size_t si = 0, sm = 0;
                            yyjson_val* sf = nullptr;
                            yyjson_arr_foreach(sflds, si, sm, sf) {
                                if (btk::core::json_str(sf, "name").value_or("") == "material") {
                                    m_id = field_u32_raw_or_val(sf);
                                    break;
                                }
                            }
                        }
                        mp.mat_slot_ids.push_back(m_id);
                    }
                }
            }
            if (yyjson_val* vf = field_entry(mesh, "vertices")) {
                if (yyjson_val* items = yyjson_obj_get(vf, "items"); items && yyjson_is_arr(items)) {
                    std::size_t i = 0, m = 0;
                    yyjson_val* vobj = nullptr;
                    yyjson_arr_foreach(items, i, m, vobj) {
                        btk::core::Vec3d p{}, n{};
                        btk::core::Vec2d uv{};
                        if (yyjson_val* sflds = yyjson_obj_get(vobj, "fields"); sflds && yyjson_is_arr(sflds)) {
                            std::size_t si = 0, sm = 0;
                            yyjson_val* sf = nullptr;
                            yyjson_arr_foreach(sflds, si, sm, sf) {
                                auto fn = btk::core::json_str(sf, "name").value_or("");
                                auto sv = btk::core::json_str(sf, "value").value_or("");
                                if (fn == "position") {
                                    auto fl = parse_floats_n(sv, 3);
                                    if (fl.size() == 3) p = {fl[0], fl[1], fl[2]};
                                } else if (fn == "normal") {
                                    auto fl = parse_floats_n(sv, 3);
                                    if (fl.size() == 3) n = {fl[0], fl[1], fl[2]};
                                } else if (fn == "uv") {
                                    auto fl = parse_floats_n(sv, 2);
                                    if (fl.size() == 2) uv = {fl[0], fl[1]};
                                }
                            }
                        }
                        mp.positions.push_back(p);
                        mp.normals.push_back(n);
                        mp.uvs.push_back(uv);
                    }
                }
            }
            if (auto oit = raw_mesh_objs.find(mid); oit != raw_mesh_objs.end()) {
                bool all_zero_raw = true;
                for (const auto& n : mp.normals) {
                    if (n.x != 0.0 || n.y != 0.0 || n.z != 0.0) { all_zero_raw = false; break; }
                }
                auto exp = read_exported_obj_streams(oit->second);
                if (exp.positions.size() == mp.positions.size()) mp.positions = std::move(exp.positions);
                if (exp.uvs.size() == mp.uvs.size()) mp.uvs = std::move(exp.uvs);
                if (!all_zero_raw && exp.normals.size() == mp.normals.size()) mp.normals = std::move(exp.normals);
            }
            if (yyjson_val* idxf = field_entry(mesh, "face_vertex_indices")) {
                if (yyjson_val* items = yyjson_obj_get(idxf, "items"); items && yyjson_is_arr(items)) {
                    std::size_t i = 0, m = 0;
                    yyjson_val* iv = nullptr;
                    yyjson_arr_foreach(items, i, m, iv) {
                        mp.indices.push_back(static_cast<uint32_t>(yyjson_get_uint(iv)));
                    }
                }
            }
            if (yyjson_val* ff = field_entry(mesh, "faces")) {
                if (yyjson_val* items = yyjson_obj_get(ff, "items"); items && yyjson_is_arr(items)) {
                    std::size_t i = 0, m = 0;
                    yyjson_val* fobj = nullptr;
                    yyjson_arr_foreach(items, i, m, fobj) {
                        uint32_t mg = 0;
                        if (yyjson_val* sflds = yyjson_obj_get(fobj, "fields"); sflds && yyjson_is_arr(sflds)) {
                            std::size_t si = 0, sm = 0;
                            yyjson_val* sf = nullptr;
                            yyjson_arr_foreach(sflds, si, sm, sf) {
                                if (btk::core::json_str(sf, "name").value_or("") == "material_group_idx") {
                                    mg = field_u32_raw_or_val(sf);
                                    break;
                                }
                            }
                        }
                        mp.face_mats.push_back(mg);
                    }
                }
            }
            if (yyjson_val* vcf = field_entry(mesh, "vertex_colors")) {
                mp.vertex_rgb = parse_vertex_rgb(yyjson_obj_get(vcf, "items"), mp.positions.size());
            }
            mp.zero_normals_stored = field_bool_of(mesh, "zero_normals_stored", false);
            return mp;
        };

        std::map<uint32_t, std::string> mesh_owner_by_id;
        std::vector<std::pair<uint32_t, uint32_t>> attached_scripts;

        btk::core::JsonMutDoc dadoc;
        yyjson_mut_val* daroot = yyjson_mut_obj(dadoc.get());
        yyjson_mut_doc_set_root(dadoc.get(), daroot);
        yyjson_mut_obj_add_int(dadoc.get(), daroot, "schema_version", 1);
        yyjson_mut_val* da_arr = yyjson_mut_arr(dadoc.get());

        yyjson_mut_val* objs_arr = yyjson_mut_arr(mdoc.get());
        for (const auto* eo : manifest_objs) {
            const std::string cls = class_by_id.count(eo->id) ? class_by_id[eo->id] : "CK3dObject";
            std::string oname = eo->name;
            if (oname.empty()) {
                oname = "Object_" + std::to_string(eo->id);
                res.warnings.push_back("unnamed " + cls + " #" + std::to_string(eo->id) + " renamed to '" + oname + "'");
            }
            const std::string oref = ref_by_id.at(eo->id);

            if (yyjson_val* sf = field_entry(*eo, "scripts")) {
                if (yyjson_val* items = yyjson_obj_get(sf, "items"); items && yyjson_is_arr(items)) {
                    std::size_t si = 0, sm = 0;
                    yyjson_val* sv = nullptr;
                    yyjson_arr_foreach(items, si, sm, sv) {
                        uint32_t sid = static_cast<uint32_t>(yyjson_get_uint(sv));
                        if (sid != 0) attached_scripts.emplace_back(eo->id, sid);
                    }
                }
            }

            yyjson_mut_val* o = yyjson_mut_obj(mdoc.get());
            if (needs_explicit_id.count(eo->id)) yyjson_mut_obj_add_strcpy(mdoc.get(), o, "id", oref.c_str());
            yyjson_mut_obj_add_strcpy(mdoc.get(), o, "name", oname.c_str());
            yyjson_mut_obj_add_strcpy(mdoc.get(), o, "class", cls.c_str());

            std::map<std::string, std::string> obj_fields;
            if (cls == "CKBeObject") {
                if (field_bool_of(*eo, "has_single_activity", false)) {
                    obj_fields["has_single_activity"] = "true";
                    obj_fields["single_activity_flags"] = std::to_string(field_flags_u32_of(*eo, "single_activity_flags"));
                }
                if (const int64_t prio = field_i64_of(*eo, "priority", 0); prio != 0) {
                    obj_fields["priority"] = std::to_string(prio);
                }
            }

            if (k3dEntityClasses.count(cls)) {
                const uint32_t parent_id = field_u32_of(*eo, "parent");
                if (parent_id != 0) {
                    if (auto pit = ref_by_id.find(parent_id); pit != ref_by_id.end()) {
                        yyjson_mut_obj_add_strcpy(mdoc.get(), o, "parent", pit->second.c_str());
                    } else {
                        res.warnings.push_back(
                            "object '" + oname + "' (#" + std::to_string(eo->id) +
                            ") references non-unpacked parent #" + std::to_string(parent_id));
                    }
                }

                const uint32_t mid = field_u32_of(*eo, "current_mesh");
                if (mid != 0) {
                    if (auto oit = mesh_owner_by_id.find(mid); oit != mesh_owner_by_id.end()) {
                        yyjson_mut_val* mo = yyjson_mut_obj(mdoc.get());
                        yyjson_mut_obj_add_strcpy(mdoc.get(), mo, "of", oit->second.c_str());
                        yyjson_mut_obj_add_val(mdoc.get(), o, "mesh", mo);
                        ++res.counts.shared_mesh_objects;
                    } else {
                        auto mp = load_mesh_payload(mid);
                        if (mp.has_value()) {
                            std::filesystem::create_directories(stage / "meshes");
                            std::string stem = sanitize_stem(oname, "mesh_" + std::to_string(mid));
                            std::string rel = unique_relpath("meshes", stem, mid, ".obj", used_paths);
                            if (write_mesh_obj(*mp, stage / rel, mat_name_by_id)) {
                                yyjson_mut_val* mo = yyjson_mut_obj(mdoc.get());
                                yyjson_mut_obj_add_strcpy(mdoc.get(), mo, "obj", rel.c_str());
                                yyjson_mut_obj_add_val(mdoc.get(), o, "mesh", mo);
                                mesh_owner_by_id[mid] = oref;
                                ++res.counts.meshes;
                            } else {
                                res.warnings.push_back(
                                    "object '" + oname + "' (#" + std::to_string(eo->id) +
                                    ") mesh #" + std::to_string(mid) + " has no triangles; omitted");
                            }
                        } else {
                            res.warnings.push_back(
                                "object '" + oname + "' (#" + std::to_string(eo->id) +
                                ") references missing CKMesh #" + std::to_string(mid));
                        }
                    }
                }

                if (auto mat_opt = parse_matrix_field(*eo, "world_matrix")) {
                    if (auto* tr = format_transform(mdoc.get(), *mat_opt)) {
                        yyjson_mut_obj_add_val(mdoc.get(), o, "transform", tr);
                    }
                }
                bool visible = true;
                if (yyjson_val* vf = field_val(*eo, "visibility_flags"); vf && !yyjson_is_null(vf)) {
                    if (yyjson_is_str(vf)) {
                        std::string_view sv(yyjson_get_str(vf), yyjson_get_len(vf));
                        visible = (sv.find("CK_OBJECT_INTERFACEOBJ") != std::string_view::npos);
                    } else if (yyjson_is_int(vf) || yyjson_is_uint(vf)) {
                        visible = (yyjson_get_uint(vf) & btk::core::kNmoCkObjectVisible) != 0;
                    }
                }
                if (!visible) {
                    yyjson_mut_obj_add_bool(mdoc.get(), o, "visible", false);
                }

                if (cls == "CKCamera" || cls == "CKTargetCamera") {
                    if (auto* cam = extract_camera_json(mdoc.get(), cls, *eo, ref_by_id)) {
                        yyjson_mut_obj_add_val(mdoc.get(), o, "camera", cam);
                    }
                } else if (cls == "CKLight" || cls == "CKTargetLight") {
                    if (auto* lgt = extract_light_json(mdoc.get(), cls, *eo, ref_by_id)) {
                        yyjson_mut_obj_add_val(mdoc.get(), o, "light", lgt);
                    }
                }
            } else if (cls == "CKDataArray") {
                const int64_t order = field_i64_of(*eo, "order", 0);
                const int64_t col_idx = field_i64_of(*eo, "column_index", 0);
                const int64_t key_col = field_i64_of(*eo, "key_column", -1);
                if (order != 0) obj_fields["order"] = std::to_string(order);
                if (col_idx != 0) obj_fields["column_index"] = std::to_string(col_idx);
                if (key_col != -1) obj_fields["key_column"] = std::to_string(key_col);
                try {
                    if (auto* da_entry = extract_data_array_json(dadoc.get(), source, *eo, anchors, nmo)) {
                        yyjson_mut_arr_append(da_arr, da_entry);
                    }
                } catch (...) {
                    res.warnings.push_back("could not dump CKDataArray #" + std::to_string(eo->id) + " (" + oname + ")");
                }
            }

            if (!obj_fields.empty()) {
                yyjson_mut_val* fo = yyjson_mut_obj(mdoc.get());
                for (const auto& [fk, fv] : obj_fields) {
                    yyjson_mut_obj_add(fo, yyjson_mut_strcpy(mdoc.get(), fk.c_str()),
                                       yyjson_mut_strcpy(mdoc.get(), fv.c_str()));
                }
                yyjson_mut_obj_add_val(mdoc.get(), o, "fields", fo);
            }

            if (auto git = obj_groups_by_id.find(eo->id); git != obj_groups_by_id.end() && !git->second.empty()) {
                yyjson_mut_val* ga = yyjson_mut_arr(mdoc.get());
                for (const auto& gn : git->second) yyjson_mut_arr_add_strcpy(mdoc.get(), ga, gn.c_str());
                yyjson_mut_obj_add_val(mdoc.get(), o, "groups", ga);
            }
            yyjson_mut_arr_append(objs_arr, o);
            ++res.counts.objects;
        }

        for (const auto& [mid, mname] : unattached_meshes) {
            yyjson_mut_val* o = yyjson_mut_obj(mdoc.get());
            if (reserved_refs.count(mname)) {
                std::string cand = "mesh_" + std::to_string(mid);
                int suffix = 2;
                while (reserved_refs.count(cand)) {
                    cand = "mesh_" + std::to_string(mid) + "_" + std::to_string(suffix++);
                }
                reserved_refs.insert(cand);
                yyjson_mut_obj_add_strcpy(mdoc.get(), o, "id", cand.c_str());
            } else {
                reserved_refs.insert(mname);
            }
            yyjson_mut_obj_add_strcpy(mdoc.get(), o, "name", mname.c_str());
            yyjson_mut_obj_add_str(mdoc.get(), o, "class", "CKMesh");
            if (auto git = obj_groups_by_id.find(mid); git != obj_groups_by_id.end() && !git->second.empty()) {
                yyjson_mut_val* ga = yyjson_mut_arr(mdoc.get());
                for (const auto& gn : git->second) yyjson_mut_arr_add_strcpy(mdoc.get(), ga, gn.c_str());
                yyjson_mut_obj_add_val(mdoc.get(), o, "groups", ga);
            }
            yyjson_mut_arr_append(objs_arr, o);
            ++res.counts.objects;
        }

        std::error_code rm_ec;
        std::filesystem::remove_all(mesh_tmp, rm_ec);

        if (yyjson_mut_arr_size(da_arr) > 0) {
            res.counts.data_arrays = yyjson_mut_arr_size(da_arr);
            yyjson_mut_obj_add_val(dadoc.get(), daroot, "arrays", da_arr);
            btk::core::write_text_atomic(stage / "data_arrays.json", dadoc.dump(true) + "\n");
        }

        auto sg = extract_script_graphs(source, stage, attached_scripts, class_counts, anchors, nmo);
        res.counts.scripts = sg.scripts;
        res.counts.behaviors = sg.behaviors;
        if (sg.scripts > 0 && !sg.json_text.empty()) {
            btk::core::write_text_atomic(stage / "script_graphs.json", sg.json_text);
        }

        yyjson_mut_val* scenes = yyjson_mut_arr(mdoc.get());
        yyjson_mut_val* s0 = yyjson_mut_obj(mdoc.get());
        yyjson_mut_obj_add_strcpy(mdoc.get(), s0, "name", doc_name.c_str());
        yyjson_mut_obj_add_val(mdoc.get(), s0, "objects", objs_arr);
        yyjson_mut_arr_append(scenes, s0);
        yyjson_mut_obj_add_val(mdoc.get(), root, "scenes", scenes);

        btk::core::write_text_atomic(stage / "manifest.json", mdoc.dump(true) + "\n");

        // unpack_info.json
        btk::core::JsonMutDoc udoc;
        yyjson_mut_val* uroot = yyjson_mut_obj(udoc.get());
        yyjson_mut_doc_set_root(udoc.get(), uroot);
        yyjson_mut_obj_add_int(udoc.get(), uroot, "schema_version", 1);
        auto src_s = source.string();
        yyjson_mut_obj_add_strcpy(udoc.get(), uroot, "source", src_s.c_str());
        yyjson_mut_obj_add_strcpy(udoc.get(), uroot, "source_name", res.source_name.c_str());
        const std::string src_sha = btk::core::sha256_file(source);
        yyjson_mut_obj_add_strcpy(udoc.get(), uroot, "source_sha256", src_sha.c_str());
        yyjson_mut_obj_add_strcpy(udoc.get(), uroot, "document_name", doc_name.c_str());
        yyjson_mut_val* ucnt = yyjson_mut_obj(udoc.get());
        yyjson_mut_obj_add_uint(udoc.get(), ucnt, "objects", res.counts.objects);
        yyjson_mut_obj_add_uint(udoc.get(), ucnt, "meshes", res.counts.meshes);
        yyjson_mut_obj_add_uint(udoc.get(), ucnt, "shared_mesh_objects", res.counts.shared_mesh_objects);
        yyjson_mut_obj_add_uint(udoc.get(), ucnt, "materials", res.counts.materials);
        yyjson_mut_obj_add_uint(udoc.get(), ucnt, "textures_external", res.counts.textures_external);
        yyjson_mut_obj_add_uint(udoc.get(), ucnt, "textures_embedded", res.counts.textures_embedded);
        yyjson_mut_obj_add_uint(udoc.get(), ucnt, "groups", res.counts.groups);
        yyjson_mut_obj_add_uint(udoc.get(), ucnt, "scripts", res.counts.scripts);
        yyjson_mut_obj_add_uint(udoc.get(), ucnt, "behaviors", res.counts.behaviors);
        yyjson_mut_obj_add_uint(udoc.get(), ucnt, "data_arrays", res.counts.data_arrays);
        yyjson_mut_obj_add_val(udoc.get(), uroot, "counts", ucnt);
        yyjson_mut_val* uwarn = yyjson_mut_arr(udoc.get());
        for (const auto& w : res.warnings) yyjson_mut_arr_add_strcpy(udoc.get(), uwarn, w.c_str());
        yyjson_mut_obj_add_val(udoc.get(), uroot, "warnings", uwarn);
        yyjson_mut_val* uskip = yyjson_mut_obj(udoc.get());
        for (const auto& [sc, sn] : res.skipped_classes) {
            yyjson_mut_obj_add(uskip, yyjson_mut_strcpy(udoc.get(), sc.c_str()), yyjson_mut_int(udoc.get(), sn));
        }
        yyjson_mut_obj_add_val(udoc.get(), uroot, "skipped_classes", uskip);
        btk::core::write_text_atomic(stage / "unpack_info.json", udoc.dump(true) + "\n");

        // Atomic publish
        std::error_code ec;
        bool had_existing = std::filesystem::exists(out_dir, ec);
        if (had_existing) {
            std::filesystem::rename(out_dir, backup);
        }
        try {
            std::filesystem::rename(stage, out_dir);
        } catch (...) {
            if (had_existing && std::filesystem::exists(backup, ec)) {
                std::filesystem::rename(backup, out_dir, ec);
            }
            throw;
        }
        std::filesystem::remove_all(backup, ec);
    } catch (...) {
        std::error_code ec;
        std::filesystem::remove_all(stage, ec);
        throw;
    }

    return res;
}

std::string UnpackResult::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "source_name", source_name.c_str());
    auto os = out_dir.string();
    yyjson_mut_obj_add_strcpy(doc.get(), root, "out_dir", os.c_str());
    yyjson_mut_val* cnt = yyjson_mut_obj(doc.get());
    yyjson_mut_obj_add_uint(doc.get(), cnt, "objects", counts.objects);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "meshes", counts.meshes);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "shared_mesh_objects", counts.shared_mesh_objects);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "materials", counts.materials);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "textures_embedded", counts.textures_embedded);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "textures_external", counts.textures_external);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "groups", counts.groups);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "scripts", counts.scripts);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "behaviors", counts.behaviors);
    yyjson_mut_obj_add_uint(doc.get(), cnt, "data_arrays", counts.data_arrays);
    yyjson_mut_obj_add_val(doc.get(), root, "counts", cnt);
    yyjson_mut_val* wa = yyjson_mut_arr(doc.get());
    for (const auto& w : warnings) yyjson_mut_arr_add_strcpy(doc.get(), wa, w.c_str());
    yyjson_mut_obj_add_val(doc.get(), root, "warnings", wa);
    return doc.dump(pretty);
}

} // namespace btk::extract
