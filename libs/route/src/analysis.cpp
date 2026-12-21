#include "btk/route/analysis.hpp"

#include "btk/core/embedded_assets.hpp"
#include "btk/core/project.hpp"
#include "btk/core/shadow.hpp"
#include "btk/game/catalog.hpp"
#include "btk/kit/sculpt.hpp"
#include "btk/route/shadow_split.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <map>
#include <numbers>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>

namespace btk::route {

namespace {

constexpr double kCpTriggerRadius = 6.5;
constexpr double kFinishTriggerRadius = 5.0;
constexpr double kProximitySafetyMargin = 0.5;
constexpr double kClashOverlapMin = 0.25;

// --- Template expansion & mirror helpers ---

std::string flip_side_str(std::string_view s) {
    if (s == "left") return "right";
    if (s == "right") return "left";
    if (s == "+z") return "-z";
    if (s == "-z") return "+z";
    return std::string(s);
}

std::string flip_room_dir_str(std::string_view s) {
    if (s == "left") return "right";
    if (s == "right") return "left";
    if (s == "north") return "south";
    if (s == "south") return "north";
    if (s == "+z") return "-z";
    if (s == "-z") return "+z";
    return std::string(s);
}

void negate_mut_num(yyjson_mut_val* v) {
    if (!v) return;
    if (yyjson_mut_is_real(v)) yyjson_mut_set_real(v, -yyjson_mut_get_real(v));
    else if (yyjson_mut_is_sint(v)) yyjson_mut_set_sint(v, -yyjson_mut_get_sint(v));
    else if (yyjson_mut_is_uint(v)) yyjson_mut_set_sint(v, -static_cast<int64_t>(yyjson_mut_get_uint(v)));
}

yyjson_mut_val* clone_with_params(
    yyjson_mut_doc* doc,
    yyjson_val* v,
    const std::map<std::string, yyjson_val*>& params) {
    if (!v) return yyjson_mut_null(doc);
    if (yyjson_is_str(v)) {
        std::string_view sv(yyjson_get_str(v), yyjson_get_len(v));
        if (sv.size() >= 4 && sv[0] == '$' && sv[1] == '{' && sv.back() == '}') {
            const std::string key(sv.substr(2, sv.size() - 3));
            auto it = params.find(key);
            if (it == params.end()) {
                throw std::invalid_argument("missing template parameter: " + key);
            }
            return yyjson_val_mut_copy(doc, it->second);
        }
        return yyjson_mut_strn(doc, sv.data(), sv.size());
    }
    if (yyjson_is_arr(v)) {
        yyjson_mut_val* arr = yyjson_mut_arr(doc);
        std::size_t i = 0, m = 0;
        yyjson_val* item = nullptr;
        yyjson_arr_foreach(v, i, m, item) {
            yyjson_mut_arr_append(arr, clone_with_params(doc, item, params));
        }
        return arr;
    }
    if (yyjson_is_obj(v)) {
        yyjson_mut_val* obj = yyjson_mut_obj(doc);
        std::size_t i = 0, m = 0;
        yyjson_val* k = nullptr;
        yyjson_val* val = nullptr;
        yyjson_obj_foreach(v, i, m, k, val) {
            yyjson_mut_obj_add(
                obj,
                yyjson_mut_strn(doc, yyjson_get_str(k), yyjson_get_len(k)),
                clone_with_params(doc, val, params));
        }
        return obj;
    }
    return yyjson_val_mut_copy(doc, v);
}

void negate_index1(yyjson_mut_val* arr) {
    if (!arr || !yyjson_mut_is_arr(arr) || yyjson_mut_arr_size(arr) < 2) return;
    negate_mut_num(yyjson_mut_arr_get(arr, 1));
}

void negate_point_list_index1(yyjson_mut_val* arr) {
    if (!arr || !yyjson_mut_is_arr(arr)) return;
    std::size_t i = 0, m = 0;
    yyjson_mut_val* pt = nullptr;
    yyjson_mut_arr_foreach(arr, i, m, pt) negate_index1(pt);
}

void mirror_section_mut(yyjson_mut_doc* doc, yyjson_mut_val* obj, const char* key) {
    yyjson_mut_val* sec = yyjson_mut_obj_get(obj, key);
    if (!sec || !yyjson_mut_is_arr(sec)) return;
    std::vector<std::pair<double, double>> pts;
    pts.reserve(yyjson_mut_arr_size(sec));
    std::size_t i = 0, m = 0;
    yyjson_mut_val* p = nullptr;
    yyjson_mut_arr_foreach(sec, i, m, p) {
        if (yyjson_mut_is_arr(p) && yyjson_mut_arr_size(p) >= 2) {
            pts.emplace_back(
                -yyjson_mut_get_num(yyjson_mut_arr_get(p, 0)),
                yyjson_mut_get_num(yyjson_mut_arr_get(p, 1)));
        }
    }
    std::reverse(pts.begin(), pts.end());
    yyjson_mut_val* rev = yyjson_mut_arr(doc);
    for (const auto& [u, y] : pts) {
        yyjson_mut_val* pair = yyjson_mut_arr(doc);
        yyjson_mut_arr_add_real(doc, pair, u);
        yyjson_mut_arr_add_real(doc, pair, y);
        yyjson_mut_arr_append(rev, pair);
    }
    yyjson_mut_obj_replace(obj, yyjson_mut_str(doc, key), rev);
}

void mirror_bank_mut(yyjson_mut_val* obj) {
    yyjson_mut_val* bk = yyjson_mut_obj_get(obj, "bank");
    if (!bk) return;
    if (yyjson_mut_is_arr(bk)) {
        negate_point_list_index1(bk);
    } else if (yyjson_mut_is_num(bk)) {
        negate_mut_num(bk);
    }
}

void mirror_piece_mut(yyjson_mut_doc* doc, yyjson_mut_val* pc) {
    if (!pc || !yyjson_mut_is_obj(pc)) return;
    auto flip_key = [&](const char* key) {
        if (yyjson_mut_val* v = yyjson_mut_obj_get(pc, key); v && yyjson_mut_is_str(v)) {
            const std::string flipped = flip_side_str(yyjson_mut_get_str(v));
            yyjson_mut_obj_replace(pc, yyjson_mut_str(doc, key), yyjson_mut_strcpy(doc, flipped.c_str()));
        }
    };
    for (const char* k : {"turn", "exit", "rail_turn", "beam_turn", "railings", "side", "hop"}) {
        flip_key(k);
    }
    if (yyjson_mut_val* elems = yyjson_mut_obj_get(pc, "elements"); elems && yyjson_mut_is_arr(elems)) {
        std::size_t i = 0, m = 0;
        yyjson_mut_val* ev = nullptr;
        yyjson_mut_arr_foreach(elems, i, m, ev) {
            if (yyjson_mut_is_obj(ev)) negate_index1(yyjson_mut_obj_get(ev, "at"));
        }
    }
    if (yyjson_mut_val* blocks = yyjson_mut_obj_get(pc, "blocks"); blocks && yyjson_mut_is_arr(blocks)) {
        negate_point_list_index1(blocks);
    }
    if (yyjson_mut_val* brs = yyjson_mut_obj_get(pc, "branches"); brs && yyjson_mut_is_arr(brs)) {
        std::size_t i = 0, m = 0;
        yyjson_mut_val* br = nullptr;
        yyjson_mut_arr_foreach(brs, i, m, br) {
            if (!yyjson_mut_is_obj(br)) continue;
            if (yyjson_mut_val* sv = yyjson_mut_obj_get(br, "side"); sv && yyjson_mut_is_str(sv)) {
                const std::string fl = flip_side_str(yyjson_mut_get_str(sv));
                yyjson_mut_obj_replace(br, yyjson_mut_str(doc, "side"), yyjson_mut_strcpy(doc, fl.c_str()));
            }
            for (const char* rk : {"route", "pieces"}) {
                if (yyjson_mut_val* rp = yyjson_mut_obj_get(br, rk); rp && yyjson_mut_is_arr(rp)) {
                    std::size_t ri = 0, rm = 0;
                    yyjson_mut_val* bp = nullptr;
                    yyjson_mut_arr_foreach(rp, ri, rm, bp) mirror_piece_mut(doc, bp);
                }
            }
        }
    }
    if (yyjson_mut_val* hx = yyjson_mut_obj_get(pc, "helix"); hx && yyjson_mut_is_obj(hx)) {
        if (yyjson_mut_val* dv = yyjson_mut_obj_get(hx, "direction"); dv && yyjson_mut_is_str(dv)) {
            const std::string fl = flip_side_str(yyjson_mut_get_str(dv));
            yyjson_mut_obj_replace(hx, yyjson_mut_str(doc, "direction"), yyjson_mut_strcpy(doc, fl.c_str()));
        }
    }
    if (yyjson_mut_val* sw = yyjson_mut_obj_get(pc, "switchback"); sw && yyjson_mut_is_obj(sw)) {
        if (yyjson_mut_val* tv = yyjson_mut_obj_get(sw, "turn"); tv && yyjson_mut_is_str(tv)) {
            const std::string fl = flip_side_str(yyjson_mut_get_str(tv));
            yyjson_mut_obj_replace(sw, yyjson_mut_str(doc, "turn"), yyjson_mut_strcpy(doc, fl.c_str()));
        }
    }
    if (yyjson_mut_val* fs = yyjson_mut_obj_get(pc, "fan_shaft"); fs && yyjson_mut_is_obj(fs)) {
        negate_index1(yyjson_mut_obj_get(fs, "fan_at"));
    }
    for (const char* pk : {"floor_path", "rail_path", "beam_path", "connector"}) {
        if (yyjson_mut_val* pv = yyjson_mut_obj_get(pc, pk); pv && yyjson_mut_is_obj(pv)) {
            if (yyjson_mut_val* segs = yyjson_mut_obj_get(pv, "segments"); segs && yyjson_mut_is_arr(segs)) {
                std::size_t si = 0, sm = 0;
                yyjson_mut_val* sg = nullptr;
                yyjson_mut_arr_foreach(segs, si, sm, sg) {
                    if (!yyjson_mut_is_obj(sg)) continue;
                    negate_index1(yyjson_mut_obj_get(sg, "line"));
                    negate_point_list_index1(yyjson_mut_obj_get(sg, "bezier"));
                    negate_point_list_index1(yyjson_mut_obj_get(sg, "spline"));
                    if (yyjson_mut_val* arc = yyjson_mut_obj_get(sg, "arc"); arc && yyjson_mut_is_obj(arc)) {
                        if (yyjson_mut_val* av = yyjson_mut_obj_get(arc, "angle"); av && yyjson_mut_is_num(av)) {
                            negate_mut_num(av);
                        }
                    }
                    if (yyjson_mut_val* wv = yyjson_mut_obj_get(sg, "wave"); wv && yyjson_mut_is_obj(wv)) {
                        if (yyjson_mut_val* amp = yyjson_mut_obj_get(wv, "amplitude"); amp && yyjson_mut_is_num(amp)) {
                            negate_mut_num(amp);
                        } else {
                            yyjson_mut_obj_add_real(doc, wv, "amplitude", -12.0);
                        }
                    }
                    if (yyjson_mut_val* wvv = yyjson_mut_obj_get(sg, "weave"); wvv && yyjson_mut_is_obj(wvv)) {
                        if (yyjson_mut_val* hnd = yyjson_mut_obj_get(wvv, "hand"); hnd && yyjson_mut_is_num(hnd)) {
                            negate_mut_num(hnd);
                        } else {
                            yyjson_mut_obj_add_int(doc, wvv, "hand", -1);
                        }
                    }
                    if (yyjson_mut_val* et = yyjson_mut_obj_get(sg, "eased_turn"); et && yyjson_mut_is_obj(et)) {
                        if (yyjson_mut_val* ang = yyjson_mut_obj_get(et, "angle"); ang && yyjson_mut_is_num(ang)) {
                            negate_mut_num(ang);
                        } else {
                            yyjson_mut_obj_add_real(doc, et, "angle", -90.0);
                        }
                    }
                }
            }
            mirror_bank_mut(pv);
            mirror_section_mut(doc, pv, "section");
            mirror_section_mut(doc, pv, "end_section");
            if (std::string_view(pk) == "connector") {
                if (yyjson_mut_val* ep = yyjson_mut_obj_get(pv, "endpoint"); ep && yyjson_mut_is_obj(ep)) {
                    negate_index1(yyjson_mut_obj_get(ep, "offset"));
                    negate_index1(yyjson_mut_obj_get(ep, "heading"));
                }
                if (yyjson_mut_val* to = yyjson_mut_obj_get(pv, "to"); to && yyjson_mut_is_obj(to)) {
                    mirror_bank_mut(to);
                    mirror_section_mut(doc, to, "section");
                }
            }
        }
    }
    if (yyjson_mut_val* fp = yyjson_mut_obj_get(pc, "floor_polygon"); fp && yyjson_mut_is_obj(fp)) {
        negate_index1(yyjson_mut_obj_get(fp, "slope"));
        negate_point_list_index1(yyjson_mut_obj_get(fp, "outline"));
        negate_point_list_index1(yyjson_mut_obj_get(fp, "path"));
        negate_point_list_index1(yyjson_mut_obj_get(fp, "supports"));
        if (yyjson_mut_val* holes = yyjson_mut_obj_get(fp, "holes"); holes && yyjson_mut_is_arr(holes)) {
            std::size_t hi = 0, hm = 0;
            yyjson_mut_val* h = nullptr;
            yyjson_mut_arr_foreach(holes, hi, hm, h) negate_point_list_index1(h);
        }
        if (yyjson_mut_val* ports = yyjson_mut_obj_get(fp, "ports"); ports && yyjson_mut_is_obj(ports)) {
            std::size_t pi = 0, pm = 0;
            yyjson_mut_val *pk = nullptr, *pv = nullptr;
            yyjson_mut_obj_foreach(ports, pi, pm, pk, pv) {
                if (yyjson_mut_is_obj(pv)) negate_point_list_index1(yyjson_mut_obj_get(pv, "path"));
            }
        }
    }
    if (yyjson_mut_val* rm = yyjson_mut_obj_get(pc, "room"); rm && yyjson_mut_is_obj(rm)) {
        if (yyjson_mut_val* ed = yyjson_mut_obj_get(rm, "exit_dir"); ed && yyjson_mut_is_str(ed)) {
            const std::string fl = flip_room_dir_str(yyjson_mut_get_str(ed));
            yyjson_mut_obj_replace(rm, yyjson_mut_str(doc, "exit_dir"), yyjson_mut_strcpy(doc, fl.c_str()));
        }
        if (yyjson_mut_val* tiles = yyjson_mut_obj_get(rm, "tiles"); tiles && yyjson_mut_is_arr(tiles)) {
            std::size_t ti = 0, tm = 0;
            yyjson_mut_val* t = nullptr;
            yyjson_mut_arr_foreach(tiles, ti, tm, t) {
                if (!yyjson_mut_is_obj(t)) continue;
                negate_mut_num(yyjson_mut_obj_get(t, "gz"));
                for (const char* side_arr_k : {"open_sides", "stopper_sides"}) {
                    if (yyjson_mut_val* os = yyjson_mut_obj_get(t, side_arr_k); os && yyjson_mut_is_arr(os)) {
                        std::size_t si = 0, sm = 0;
                        yyjson_mut_val* sv = nullptr;
                        yyjson_mut_arr_foreach(os, si, sm, sv) {
                            if (yyjson_mut_is_str(sv)) {
                                const std::string fl = flip_room_dir_str(yyjson_mut_get_str(sv));
                                yyjson_mut_val* dup = yyjson_mut_strncpy(doc, fl.data(), fl.size());
                                if (dup) yyjson_mut_set_strn(sv, yyjson_mut_get_str(dup), fl.size());
                            }
                        }
                    }
                }
            }
        }
        if (yyjson_mut_val* links = yyjson_mut_obj_get(rm, "links"); links && yyjson_mut_is_arr(links)) {
            std::size_t li = 0, lm = 0;
            yyjson_mut_val* lk = nullptr;
            yyjson_mut_arr_foreach(links, li, lm, lk) {
                if (!yyjson_mut_is_obj(lk)) continue;
                if (yyjson_mut_val* dv = yyjson_mut_obj_get(lk, "dir"); dv && yyjson_mut_is_str(dv)) {
                    const std::string fl = flip_room_dir_str(yyjson_mut_get_str(dv));
                    yyjson_mut_obj_replace(lk, yyjson_mut_str(doc, "dir"), yyjson_mut_strcpy(doc, fl.c_str()));
                }
            }
        }
        if (yyjson_mut_val* stps = yyjson_mut_obj_get(rm, "stoppers"); stps && yyjson_mut_is_arr(stps)) {
            std::size_t si = 0, sm = 0;
            yyjson_mut_val* st = nullptr;
            yyjson_mut_arr_foreach(stps, si, sm, st) {
                if (!yyjson_mut_is_obj(st)) continue;
                if (yyjson_mut_val* sv = yyjson_mut_obj_get(st, "side"); sv && yyjson_mut_is_str(sv)) {
                    const std::string fl = flip_room_dir_str(yyjson_mut_get_str(sv));
                    yyjson_mut_obj_replace(st, yyjson_mut_str(doc, "side"), yyjson_mut_strcpy(doc, fl.c_str()));
                }
            }
        }
    }
}

const btk::core::JsonDoc& resource_catalog_doc() {
    static const btk::core::JsonDoc doc = btk::core::JsonDoc::parse(
        btk::core::load_asset_text("data/resource_catalog.json").value());
    return doc;
}

yyjson_mut_val* expand_resource_piece_mut(yyjson_mut_doc* doc, yyjson_mut_val* piece) {
    if (!piece || !yyjson_mut_is_obj(piece)) return piece;
    yyjson_val* resources = yyjson_obj_get(resource_catalog_doc().root(), "resources");
    if (!resources || !yyjson_is_obj(resources)) return piece;

    // 1. Expand top-level {"resource": "<Name>", ...} into route/module piece
    if (yyjson_mut_val* res_v = yyjson_mut_obj_get(piece, "resource"); res_v && yyjson_mut_is_str(res_v)) {
        const std::string name(yyjson_mut_get_str(res_v), yyjson_mut_get_len(res_v));
        yyjson_val* spec = yyjson_obj_get(resources, name.c_str());
        yyjson_val* placement = spec ? yyjson_obj_get(spec, "placement") : nullptr;
        yyjson_val* route_def = placement ? yyjson_obj_get(placement, "route") : nullptr;
        yyjson_val* mod_def = placement ? yyjson_obj_get(placement, "module") : nullptr;
        if (!placement || (!route_def && !mod_def)) {
            throw std::invalid_argument(
                name + ": not a route resource; use its element or generated placement entry");
        }
        std::set<std::string> allowed_params{"id"};
        if (yyjson_val* p_arr = yyjson_obj_get(placement, "parameters"); p_arr && yyjson_is_arr(p_arr)) {
            std::size_t ai = 0, am = 0;
            yyjson_val* av = nullptr;
            yyjson_arr_foreach(p_arr, ai, am, av) {
                if (yyjson_is_str(av)) allowed_params.emplace(yyjson_get_str(av), yyjson_get_len(av));
            }
        }
        yyjson_val* count_range = yyjson_obj_get(placement, "count_range");
        yyjson_val* arg_map = yyjson_obj_get(placement, "argument");

        yyjson_mut_val* merged = yyjson_mut_obj(doc);
        if (route_def && yyjson_is_obj(route_def)) {
            std::size_t ri = 0, rm = 0;
            yyjson_val* rk = nullptr;
            yyjson_val* rv = nullptr;
            yyjson_obj_foreach(route_def, ri, rm, rk, rv) {
                yyjson_mut_obj_add(
                    merged,
                    yyjson_mut_strn(doc, yyjson_get_str(rk), yyjson_get_len(rk)),
                    yyjson_val_mut_copy(doc, rv));
            }
        } else if (mod_def) {
            yyjson_mut_obj_add(merged, yyjson_mut_str(doc, "module"), yyjson_val_mut_copy(doc, mod_def));
        }

        std::size_t pi = 0, pm = 0;
        yyjson_mut_val* pk = nullptr;
        yyjson_mut_val* pv = nullptr;
        yyjson_mut_obj_foreach(piece, pi, pm, pk, pv) {
            std::string_view ks(yyjson_mut_get_str(pk), yyjson_mut_get_len(pk));
            if (ks == "resource") continue;
            if (!allowed_params.contains(std::string(ks))) {
                throw std::invalid_argument(name + ": unexpected parameter '" + std::string(ks) + "'");
            }
            if (ks == "count" && count_range && yyjson_is_arr(count_range) && yyjson_arr_size(count_range) >= 2) {
                if (!yyjson_mut_is_int(pv) || yyjson_mut_is_bool(pv)) {
                    throw std::invalid_argument(name + ": count must be an integer");
                }
                const int64_t cnt = yyjson_mut_get_sint(pv);
                const int64_t lo = yyjson_get_sint(yyjson_arr_get(count_range, 0));
                const int64_t hi = yyjson_get_sint(yyjson_arr_get(count_range, 1));
                if (cnt < lo || cnt > hi) {
                    throw std::invalid_argument(
                        name + ": count must be an integer within " + std::to_string(lo) + ".." + std::to_string(hi));
                }
            }
            std::string target_key(ks);
            if (arg_map && yyjson_is_obj(arg_map)) {
                if (yyjson_val* mapped = yyjson_obj_get(arg_map, target_key.c_str());
                    mapped && yyjson_is_str(mapped)) {
                    target_key = yyjson_get_str(mapped);
                }
            }
            yyjson_mut_val* copied_v = yyjson_mut_val_mut_copy(doc, pv);
            if (yyjson_mut_obj_get(merged, target_key.c_str())) {
                yyjson_mut_obj_remove_key(merged, target_key.c_str());
            }
            yyjson_mut_obj_add(
                merged,
                yyjson_mut_strncpy(doc, target_key.data(), target_key.size()),
                copied_v);
        }
        piece = merged;
    }

    // 2. Expand elements: [{"resource": "<Name>", ...}] -> {"kind": "<P_...>", ...}
    if (yyjson_mut_val* elems = yyjson_mut_obj_get(piece, "elements"); elems && yyjson_mut_is_arr(elems)) {
        std::size_t ei = 0, em = 0;
        yyjson_mut_val* el = nullptr;
        yyjson_mut_arr_foreach(elems, ei, em, el) {
            if (!yyjson_mut_is_obj(el)) continue;
            yyjson_mut_val* rv = yyjson_mut_obj_get(el, "resource");
            if (!rv || !yyjson_mut_is_str(rv)) continue;
            const std::string ename(yyjson_mut_get_str(rv), yyjson_mut_get_len(rv));
            yyjson_val* spec = yyjson_obj_get(resources, ename.c_str());
            yyjson_val* placement = spec ? yyjson_obj_get(spec, "placement") : nullptr;
            auto elem_kind = btk::core::json_str(placement, "element");
            if (!elem_kind.has_value() || yyjson_mut_obj_get(el, "kind") != nullptr) {
                throw std::invalid_argument(ename + ": not an element resource or conflicts with kind");
            }
            yyjson_mut_obj_remove_key(el, "resource");
            yyjson_mut_obj_add(
                el,
                yyjson_mut_str(doc, "kind"),
                yyjson_mut_strncpy(doc, elem_kind->data(), elem_kind->size()));
        }
    }

    return piece;
}

void expand_piece_list(
    yyjson_mut_doc* doc,
    yyjson_val* list,
    yyjson_val* defs,
    const std::map<std::string, yyjson_val*>& active_params,
    bool mirrored,
    int depth,
    std::size_t& leaf_count,
    std::vector<btk::core::JsonDoc>& owned_docs,
    yyjson_mut_val* out_arr) {
    if (depth > 32) throw std::invalid_argument("template expansion exceeded max depth (32)");
    if (!list || !yyjson_is_arr(list)) return;

    std::size_t i = 0, m = 0;
    yyjson_val* item = nullptr;
    yyjson_arr_foreach(list, i, m, item) {
        if (!yyjson_is_obj(item)) continue;
        if (yyjson_val* use_v = yyjson_obj_get(item, "use"); use_v && yyjson_is_str(use_v)) {
            const std::string def_name(yyjson_get_str(use_v));
            if (!defs || !yyjson_is_obj(defs)) {
                throw std::invalid_argument("use '" + def_name + "' without definitions map");
            }
            yyjson_val* def_entry = yyjson_obj_get(defs, def_name.c_str());
            if (!def_entry) throw std::invalid_argument("unknown definition: " + def_name);
            const int repeat = static_cast<int>(btk::core::json_int(item, "repeat").value_or(1));
            if (repeat < 1 || repeat > 100) throw std::invalid_argument("use repeat must be in 1..100");
            const bool sub_mirror = mirrored ^ btk::core::json_bool(item, "mirror").value_or(false);

            std::map<std::string, yyjson_val*> next_params = active_params;
            if (yyjson_is_obj(def_entry)) {
                if (yyjson_val* dp = yyjson_obj_get(def_entry, "parameters"); dp && yyjson_is_obj(dp)) {
                    std::size_t pi = 0, pm = 0;
                    yyjson_val* pk = nullptr;
                    yyjson_val* pv = nullptr;
                    yyjson_obj_foreach(dp, pi, pm, pk, pv) {
                        next_params[yyjson_get_str(pk)] = pv;
                    }
                }
            }
            if (yyjson_val* wv = yyjson_obj_get(item, "with"); wv && yyjson_is_obj(wv)) {
                std::size_t pi = 0, pm = 0;
                yyjson_val* pk = nullptr;
                yyjson_val* pv = nullptr;
                yyjson_obj_foreach(wv, pi, pm, pk, pv) {
                    next_params[yyjson_get_str(pk)] = pv;
                }
            }
            yyjson_val* pieces = yyjson_is_obj(def_entry) ? yyjson_obj_get(def_entry, "pieces") : def_entry;
            for (int r = 0; r < repeat; ++r) {
                expand_piece_list(doc, pieces, defs, next_params, sub_mirror, depth + 1, leaf_count, owned_docs, out_arr);
            }
        } else {
            if (++leaf_count > 4096) {
                throw std::invalid_argument("template expansion exceeded 4096 pieces");
            }
            yyjson_mut_val* cloned = clone_with_params(doc, item, active_params);
            cloned = expand_resource_piece_mut(doc, cloned);
            // Recursively expand templates & resources inside `branches` on `cloned`
            // (preserving parameter-substituted fields on `cloned` before mirroring).
            if (yyjson_mut_val* c_branches = yyjson_mut_obj_get(cloned, "branches");
                c_branches && yyjson_mut_is_arr(c_branches)) {
                std::size_t bi = 0, bm = 0;
                yyjson_mut_val* br = nullptr;
                yyjson_mut_arr_foreach(c_branches, bi, bm, br) {
                    if (!yyjson_mut_is_obj(br)) continue;
                    for (const char* rk : {"route", "pieces"}) {
                        yyjson_mut_val* br_pieces = yyjson_mut_obj_get(br, rk);
                        if (!br_pieces || !yyjson_mut_is_arr(br_pieces)) continue;
                        char* raw = yyjson_mut_val_write(br_pieces, 0, nullptr);
                        if (!raw) continue;
                        auto& bp_doc = owned_docs.emplace_back(btk::core::JsonDoc::parse(raw));
                        std::free(raw);
                        yyjson_mut_val* bp_arr = yyjson_mut_arr(doc);
                        expand_piece_list(
                            doc, bp_doc.root(), defs, active_params,
                            /*mirrored=*/false, depth + 1, leaf_count, owned_docs, bp_arr);
                        yyjson_mut_obj_remove_key(br, rk);
                        yyjson_mut_obj_add(br, yyjson_mut_str(doc, rk), bp_arr);
                    }
                }
            }
            if (mirrored) mirror_piece_mut(doc, cloned);
            yyjson_mut_arr_append(out_arr, cloned);
        }
    }
}

double box_overlap_xz(const Box6& a, const Box6& b) noexcept {
    const double dx = std::min(a[1], b[1]) - std::max(a[0], b[0]);
    const double dy = std::min(a[3], b[3]) - std::max(a[2], b[2]);
    const double dz = std::min(a[5], b[5]) - std::max(a[4], b[4]);
    if (dx > 0.0 && dy > 0.0 && dz > 0.0) return std::min(dx, dz);
    return 0.0;
}

double dist_point_to_seg3(btk::core::Vec3d p, btk::core::Vec3d a, btk::core::Vec3d b) noexcept {
    const double vx = b.x - a.x, vy = b.y - a.y, vz = b.z - a.z;
    const double wx = p.x - a.x, wy = p.y - a.y, wz = p.z - a.z;
    const double vv = vx * vx + vy * vy + vz * vz;
    if (vv <= 1e-18) return std::sqrt(wx * wx + wy * wy + wz * wz);
    const double t = std::clamp((wx * vx + wy * vy + wz * vz) / vv, 0.0, 1.0);
    const double dx = p.x - (a.x + t * vx);
    const double dy = p.y - (a.y + t * vy);
    const double dz = p.z - (a.z + t * vz);
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

std::string sanitize_ident(std::string_view raw) {
    std::string out;
    out.reserve(raw.size());
    for (char c : raw) {
        if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
            (c >= '0' && c <= '9') || c == '_') {
            out.push_back(c);
        } else {
            out.push_back('_');
        }
    }
    return out.empty() ? "Prop" : out;
}

void write_simple_box_obj(
    const std::filesystem::path& path,
    double sx, double sy, double sz,
    std::string_view top_mat,
    std::string_view side_mat,
    bool centered_y = false) {
    btk::core::MeshBuilder m;
    const double hx = sx * 0.5, hz = sz * 0.5;
    const double y0 = centered_y ? (-sy * 0.5) : -sy;
    const double y1 = centered_y ? (sy * 0.5) : 0.0;
    constexpr double R = 5.0;
    auto q = [&](std::string_view mat, btk::core::Vec3d a, btk::core::Vec3d b,
                 btk::core::Vec3d c, btk::core::Vec3d d, btk::core::Vec3d n) {
        m.add_quad(mat, n, {a, {a.x / R, a.z / R}, n}, {b, {b.x / R, b.z / R}, n},
                   {c, {c.x / R, c.z / R}, n}, {d, {d.x / R, d.z / R}, n});
    };
    q(top_mat, {-hx, y1, -hz}, {-hx, y1, hz}, {hx, y1, hz}, {hx, y1, -hz}, {0, 1, 0});
    q(side_mat, {-hx, y0, -hz}, {hx, y0, -hz}, {hx, y0, hz}, {-hx, y0, hz}, {0, -1, 0});
    q(side_mat, {-hx, y0, hz}, {-hx, y1, hz}, {-hx, y1, -hz}, {-hx, y0, -hz}, {-1, 0, 0});
    q(side_mat, {hx, y0, -hz}, {hx, y1, -hz}, {hx, y1, hz}, {hx, y0, hz}, {1, 0, 0});
    q(side_mat, {-hx, y0, -hz}, {-hx, y1, -hz}, {hx, y1, -hz}, {hx, y0, -hz}, {0, 0, -1});
    q(side_mat, {hx, y0, hz}, {hx, y1, hz}, {-hx, y1, hz}, {-hx, y0, hz}, {0, 0, 1});
    m.write_obj(path);
}

bool is_decorative_tower_owner(std::string_view owner) {
    static const std::regex kDecorativeRe(R"((?:^|_)(?:Tower|Floor_Columns_Top)(?:_?\d+)?$)");
    return std::regex_search(owner.begin(), owner.end(), kDecorativeRe);
}

bool is_barrier_owner(std::string_view owner) {
    std::string low(owner);
    std::transform(low.begin(), low.end(), low.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return low.find("blocks") != std::string::npos ||
           low.find("railings") != std::string::npos ||
           low.find("block") != std::string::npos ||
           low.find("railing") != std::string::npos ||
           low.find("wall") != std::string::npos ||
           low.find("stopper") != std::string::npos;
}

const btk::core::JsonDoc& script_rules_doc() {
    static const btk::core::JsonDoc doc = btk::core::JsonDoc::parse(
        btk::core::load_asset_text("specs/script_rules.json").value());
    return doc;
}

std::optional<std::pair<std::string, bool>> classify_gltf_anchor(const btk::core::GltfNodeData& nd) {
    if (!nd.extras_ballance_json.empty()) {
        try {
            auto doc = btk::core::JsonDoc::parse(nd.extras_ballance_json);
            if (auto a = btk::core::json_str(doc.root(), "anchor"); a.has_value() && !a->empty()) {
                std::string low(*a);
                std::transform(low.begin(), low.end(), low.begin(),
                               [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                const bool keep = btk::core::json_bool(doc.root(), "keep_mesh").value_or(false);
                return std::make_pair(low, keep);
            }
        } catch (...) {
        }
    }
    static constexpr std::array<std::pair<const char*, const char*>, 14> kPrefixes = {{
        {"CHECKPOINT_", "checkpoint"}, {"BALLOON_", "balloon"},
        {"PASSAGE_", "passage"}, {"STOPPER_", "stopper"},
        {"ANCHOR_", "anchor"}, {"START_", "start"},
        {"RESET_", "reset"}, {"PORT_", "port"},
        {"ELEM_", "element"}, {"PC_", "checkpoint"},
        {"PS_", "start"}, {"PR_", "reset"},
        {"PE_", "balloon"}, {"P_", "element"},
    }};
    for (const auto& [pre, kind] : kPrefixes) {
        if (nd.name.rfind(pre, 0) == 0) return std::make_pair(std::string(kind), false);
    }
    return std::nullopt;
}

} // namespace

std::string expand_route_templates(yyjson_val* route_obj) {
    if (!route_obj || !yyjson_is_obj(route_obj)) {
        throw std::invalid_argument("route must be a JSON object");
    }
    btk::core::JsonMutDoc mdoc;
    yyjson_mut_val* root = yyjson_mut_obj(mdoc.get());
    yyjson_mut_doc_set_root(mdoc.get(), root);

    yyjson_val* defs = yyjson_obj_get(route_obj, "definitions");
    std::size_t leaf_count = 0;
    std::vector<btk::core::JsonDoc> owned_docs;

    std::size_t i = 0, m = 0;
    yyjson_val* k = nullptr;
    yyjson_val* v = nullptr;
    yyjson_obj_foreach(route_obj, i, m, k, v) {
        const std::string_view ks(yyjson_get_str(k), yyjson_get_len(k));
        if (ks == "sectors" && yyjson_is_arr(v)) {
            yyjson_mut_val* new_secs = yyjson_mut_arr(mdoc.get());
            std::size_t si = 0, sm = 0;
            yyjson_val* sec = nullptr;
            yyjson_arr_foreach(v, si, sm, sec) {
                yyjson_mut_val* new_sec = yyjson_mut_arr(mdoc.get());
                expand_piece_list(mdoc.get(), sec, defs, {}, false, 0, leaf_count, owned_docs, new_sec);
                yyjson_mut_arr_append(new_secs, new_sec);
            }
            yyjson_mut_obj_add_val(mdoc.get(), root, "sectors", new_secs);
        } else {
            yyjson_mut_obj_add(root, yyjson_mut_strn(mdoc.get(), ks.data(), ks.size()),
                               yyjson_val_mut_copy(mdoc.get(), v));
        }
    }
    return mdoc.dump(false);
}

std::vector<ClashWarning> detect_clashes(const RouteLayout& layout) {
    struct SolidEntry {
        int sector = 1;
        std::size_t part_idx = 0;
        std::string label;
        Box6 solid;
        Box6 room;
    };
    std::vector<SolidEntry> entries;
    std::size_t pid = 0;

    for (std::size_t si = 0; si < layout.sectors.size(); ++si) {
        const int sec_num = static_cast<int>(si + 1);
        const auto& sec = layout.sectors[si];
        // Grid floor AABBs (one per grid)
        for (std::size_t gi = 0; gi < sec.grids.size(); ++gi) {
            btk::core::MeshBuilder mb;
            sec.grids[gi].build(mb);
            const auto tris = btk::core::read_obj_text(mb.to_obj_text());
            if (tris.empty()) continue;
            Box6 b{1e30, -1e30, 1e30, -1e30, 1e30, -1e30};
            for (const auto& t : tris) {
                for (const auto& p : t.points) {
                    b[0] = std::min(b[0], p.x); b[1] = std::max(b[1], p.x);
                    b[2] = std::min(b[2], p.y); b[3] = std::max(b[3], p.y);
                    b[4] = std::min(b[4], p.z); b[5] = std::max(b[5], p.z);
                }
            }
            Box6 rm = b;
            rm[3] += kClashHeadroom;
            entries.push_back({sec_num, pid++, "sector " + std::to_string(sec_num) + " grid " + std::to_string(gi + 1), b, rm});
        }
        // Rail segments
        for (std::size_t ri = 0; ri < sec.rails.runs.size(); ++ri) {
            const auto& run = sec.rails.runs[ri];
            const double clearance = run.is_beam ? std::max(kClashRailRoom, btk::kit::kRailTube + 2.0 * kBallRadius + 0.15)
                                                 : kClashRailRoom;
            for (std::size_t k = 0; k + 1 < run.rings.size(); ++k) {
                const auto& a = run.rings[k];
                const auto& b = run.rings[k + 1];
                const double reach = std::max(a.gauge * 0.5 + a.radius, b.gauge * 0.5 + b.radius);
                const double rpad = std::max(reach, kBallRadius);
                Box6 sb{
                    std::min(a.x, b.x) - reach, std::max(a.x, b.x) + reach,
                    std::min(a.y, b.y) - a.radius, std::max(a.y, b.y) + a.radius,
                    std::min(a.z, b.z) - reach, std::max(a.z, b.z) + reach};
                Box6 rb{
                    std::min(a.x, b.x) - rpad, std::max(a.x, b.x) + rpad,
                    std::min(a.y, b.y) - a.radius, std::max(a.y, b.y) + clearance,
                    std::min(a.z, b.z) - rpad, std::max(a.z, b.z) + rpad};
                entries.push_back({sec_num, pid++, "sector " + std::to_string(sec_num) + " rail " + std::to_string(ri + 1), sb, rb});
            }
        }
    }

    std::vector<ClashWarning> out;
    for (std::size_t i = 0; i < entries.size(); ++i) {
        for (std::size_t j = i + 2; j < entries.size(); ++j) {
            if (entries[i].label == entries[j].label) continue;
            if (entries[i].sector == entries[j].sector && entries[j].part_idx <= entries[i].part_idx + 1) continue;
            const double ov = std::max(
                box_overlap_xz(entries[i].solid, entries[j].room),
                box_overlap_xz(entries[j].solid, entries[i].room));
            if (ov > kClashOverlapMin) {
                out.push_back(ClashWarning{
                    "geometry clash (" + std::to_string(ov) + "u overlap) between " +
                        entries[i].label + " and " + entries[j].label,
                    "",
                    ov});
            }
        }
    }
    return out;
}

LayeredFallPolicy parse_fall_policy(yyjson_val* route_obj, bool has_vertical_pieces) {
    LayeredFallPolicy p;
    p.enabled = has_vertical_pieces;
    p.tile = kFallTile;
    p.clearance = kFallTop;
    p.depth = kFallBottom - kFallTop;
    p.quantum = kFallStep;
    p.margin = kFallMargin;

    if (!route_obj || !yyjson_is_obj(route_obj)) return p;
    yyjson_val* dz = yyjson_obj_get(route_obj, "death_zones");
    if (!dz || !yyjson_is_obj(dz)) return p;

    p.enabled = false;
    if (auto mode = btk::core::json_str(dz, "mode"); mode.has_value()) {
        p.enabled = (*mode == "layered");
    } else if (auto l = btk::core::json_bool(dz, "layered"); l.has_value()) {
        p.enabled = *l;
    }
    if (!p.enabled) {
        // Explicit non-layered death_zones dict defaults (falls.py:303)
        p.tile = 25.0;
        p.clearance = 18.0;
        p.depth = 35.0;
        p.quantum = 5.0;
        p.margin = 60.0;
    } else {
        // Explicit layered death_zones dict defaults (falls.py:242-246 / measures.py)
        p.tile = kFallTile;
        p.clearance = kFallTop;
        p.depth = kFallBottom - kFallTop;
        p.quantum = kFallStep;
        p.margin = kFallMargin;
    }
    p.tile = btk::core::json_num(dz, "tile").value_or(p.tile);
    p.clearance = btk::core::json_num(dz, "clearance").value_or(p.clearance);
    p.depth = btk::core::json_num(dz, "depth").value_or(p.depth);
    p.quantum = btk::core::json_num(dz, "quantum").value_or(p.quantum);
    p.margin = btk::core::json_num(dz, "margin").value_or(p.margin);
    p.min_layer_gap = btk::core::json_num(dz, "min_layer_gap").value_or(p.min_layer_gap);
    p.upper_ball_clearance = btk::core::json_num(dz, "upper_ball_clearance").value_or(p.upper_ball_clearance);
    p.lower_ball_clearance = btk::core::json_num(dz, "lower_ball_clearance").value_or(p.lower_ball_clearance);
    p.max_horiz_speed = btk::core::json_num(dz, "max_horiz_speed").value_or(p.max_horiz_speed);
    p.gravity_per_frame2 = btk::core::json_num(dz, "gravity_per_frame2").value_or(p.gravity_per_frame2);
    p.safety_frames = static_cast<int>(btk::core::json_int(dz, "safety_frames").value_or(p.safety_frames));
    p.iterator_overhead_frames = static_cast<int>(btk::core::json_int(dz, "iterator_overhead_frames").value_or(p.iterator_overhead_frames));
    p.extra_box_count = static_cast<int>(btk::core::json_int(dz, "extra_box_count").value_or(p.extra_box_count));
    p.slab_order = std::string(btk::core::json_str(dz, "slab_order").value_or(p.slab_order));
    p.strict_budget = btk::core::json_bool(dz, "strict_budget").value_or(p.strict_budget);

    if (yyjson_val* kos = yyjson_obj_get(dz, "keepouts"); kos && yyjson_is_arr(kos)) {
        std::size_t i = 0, m = 0;
        yyjson_val* ko = nullptr;
        yyjson_arr_foreach(kos, i, m, ko) {
            yyjson_val* bv = yyjson_is_obj(ko) ? yyjson_obj_get(ko, "box") : ko;
            if (bv && yyjson_is_arr(bv) && yyjson_arr_size(bv) == 6) {
                p.keepouts.push_back(Box6{
                    yyjson_get_num(yyjson_arr_get(bv, 0)), yyjson_get_num(yyjson_arr_get(bv, 1)),
                    yyjson_get_num(yyjson_arr_get(bv, 2)), yyjson_get_num(yyjson_arr_get(bv, 3)),
                    yyjson_get_num(yyjson_arr_get(bv, 4)), yyjson_get_num(yyjson_arr_get(bv, 5))});
            }
        }
    }
    return p;
}

LayeredFallPolicy parse_fall_policy(
    yyjson_val* route_obj,
    bool has_vertical_pieces,
    const std::optional<MarkerPlacement>& balloon) {
    LayeredFallPolicy p = parse_fall_policy(route_obj, has_vertical_pieces);
    if (balloon.has_value()) {
        auto bal_kos = ball_keepout_boxes(balloon->position, balloon->heading);
        p.keepouts.insert(p.keepouts.end(), bal_kos.begin(), bal_kos.end());
    }
    return p;
}

LayeredFallResult compute_layered_fall_boxes(
    const std::vector<SupportLayerInput>& layers,
    const std::vector<Box6>& legal_corridors,
    const LayeredFallPolicy& policy) {
    LayeredFallResult res;
    res.layered = policy.enabled;

    std::vector<btk::core::Vec3d> all_pts;
    std::vector<btk::core::Triangle> surface_tris;
    struct DeckInfo {
        int id = 0;
        std::string owner;
        int sector = 1;
        bool is_rail = false;
        double y_min = 1e30;
        double y_max = -1e30;
        double y_surface = 0.0;
        double x0 = 1e30, x1 = -1e30, z0 = 1e30, z1 = -1e30;
        std::size_t tri_count = 0;
    };
    std::vector<DeckInfo> decks;

    struct TriSample {
        double x0, x1, y0, y1, z0, z1, cy;
    };
    constexpr double kLayerMergeBand = 2.5;

    for (const auto& li : layers) {
        if (is_decorative_tower_owner(li.owner)) continue;
        for (const auto& t : li.triangles) {
            surface_tris.push_back(t);
            for (const auto& p : t.points) all_pts.push_back(p);
        }
        if (is_barrier_owner(li.owner)) continue;

        std::vector<TriSample> up_samples;
        for (const auto& t : li.triangles) {
            const double x0 = std::min({t.points[0].x, t.points[1].x, t.points[2].x});
            const double x1 = std::max({t.points[0].x, t.points[1].x, t.points[2].x});
            const double y0 = std::min({t.points[0].y, t.points[1].y, t.points[2].y});
            const double y1 = std::max({t.points[0].y, t.points[1].y, t.points[2].y});
            const double z0 = std::min({t.points[0].z, t.points[1].z, t.points[2].z});
            const double z1 = std::max({t.points[0].z, t.points[1].z, t.points[2].z});
            const double cy = (t.points[0].y + t.points[1].y + t.points[2].y) / 3.0;
            if (li.is_rail) {
                up_samples.push_back({x0, x1, y0, y1, z0, z1, (y0 + y1) * 0.5});
            } else {
                const auto& a = t.points[0];
                const auto& b = t.points[1];
                const auto& c = t.points[2];
                const double ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z;
                const double vx = c.x - a.x, vy = c.y - a.y, vz = c.z - a.z;
                const double nx = uy * vz - uz * vy;
                const double ny = uz * vx - ux * vz;
                const double nz = ux * vy - uy * vx;
                const double len = std::sqrt(nx * nx + ny * ny + nz * nz);
                if (len > 1e-9 && (ny / len) > 0.25) {
                    up_samples.push_back({x0, x1, y0, y1, z0, z1, cy});
                }
            }
        }
        if (up_samples.empty()) continue;

        std::sort(up_samples.begin(), up_samples.end(), [](const TriSample& a, const TriSample& b) {
            return a.cy < b.cy;
        });
        std::vector<std::vector<TriSample>> clusters;
        for (const auto& s : up_samples) {
            if (clusters.empty() || (s.cy - clusters.back().back().cy) > kLayerMergeBand) {
                clusters.push_back({s});
            } else {
                clusters.back().push_back(s);
            }
        }
        for (const auto& cl : clusters) {
            DeckInfo d;
            d.id = static_cast<int>(decks.size());
            d.owner = li.owner;
            d.sector = li.sector;
            d.is_rail = li.is_rail;
            d.tri_count = cl.size();
            std::vector<double> ys;
            ys.reserve(cl.size());
            for (const auto& s : cl) {
                d.x0 = std::min(d.x0, s.x0); d.x1 = std::max(d.x1, s.x1);
                d.y_min = std::min(d.y_min, s.y0); d.y_max = std::max(d.y_max, s.y1);
                d.z0 = std::min(d.z0, s.z0); d.z1 = std::max(d.z1, s.z1);
                ys.push_back(s.cy);
            }
            d.y_surface = ys[ys.size() / 2];
            decks.push_back(std::move(d));
        }
    }

    // Under-level fall boxes via surface_cells (±4u triangle-footprint rasterization)
    auto cells = surface_cells(surface_tris, policy.tile);
    auto under = compute_fall_boxes(
        cells.empty() ? all_pts : cells,
        policy.tile, policy.clearance, policy.depth, policy.quantum, policy.margin);
    for (const auto& ko : policy.keepouts) {
        std::vector<Box6> next;
        for (const auto& b : under) {
            for (const auto& piece : subtract_box(b, ko)) next.push_back(piece);
        }
        under = std::move(next);
    }
    res.under_box_count = static_cast<int>(under.size());

    std::vector<Box6> slabs;
    if (policy.enabled && decks.size() >= 2) {
        std::sort(decks.begin(), decks.end(), [](const DeckInfo& a, const DeckInfo& b) {
            return a.y_surface > b.y_surface;
        });
        std::vector<Box6> all_corridors = legal_corridors;
        for (const auto& ko : policy.keepouts) all_corridors.push_back(ko);

        for (std::size_t ui = 0; ui < decks.size(); ++ui) {
            for (std::size_t li = ui + 1; li < decks.size(); ++li) {
                const auto& U = decks[ui];
                const auto& L = decks[li];
                const double gap = U.y_surface - L.y_surface;
                if (gap < policy.min_layer_gap - 1e-6) continue;
                const double g = std::max(1e-6, policy.gravity_per_frame2);
                const double reach = policy.max_horiz_speed * std::sqrt(2.0 * std::max(0.5, gap) / g) + 4.0;
                const double ox0 = std::max(U.x0 - reach, L.x0 - 4.0);
                const double ox1 = std::min(U.x1 + reach, L.x1 + 4.0);
                const double oz0 = std::max(U.z0 - reach, L.z0 - 4.0);
                const double oz1 = std::min(U.z1 + reach, L.z1 + 4.0);
                if (ox1 - ox0 <= 1e-4 || oz1 - oz0 <= 1e-4) continue;

                const double u_ymin = std::max(U.y_min, U.y_surface - 0.8);
                const double l_ymax = std::min(L.y_max, L.y_surface + 0.8);
                const double y_top = u_ymin - policy.upper_ball_clearance;
                const double y_bot = l_ymax + policy.lower_ball_clearance;
                const double thickness = y_top - y_bot;
                const double drop_to_slab = std::max(0.5, U.y_surface - y_top);

                LayerDecision dec;
                dec.upper_layer = U.id;
                dec.upper_owner = U.owner;
                dec.lower_layer = L.id;
                dec.lower_owner = L.owner;
                dec.vertical_gap = gap;
                dec.slab_thickness = thickness;
                dec.drop_to_slab = drop_to_slab;

                // First subtract legal corridors over the full XZ overlap before demanding slab clearance.
                std::vector<Box6> overlap_frags{Box6{ox0, ox1, L.y_surface, U.y_surface, oz0, oz1}};
                for (const auto& cor : all_corridors) {
                    std::vector<Box6> next;
                    for (const auto& f : overlap_frags) {
                        for (const auto& piece : subtract_box(f, cor)) {
                            if ((piece[1] - piece[0]) > 1.0 && (piece[3] - piece[2]) > 0.25 && (piece[5] - piece[4]) > 1.0) {
                                next.push_back(piece);
                            }
                        }
                    }
                    overlap_frags = std::move(next);
                }
                if (overlap_frags.empty()) {
                    dec.decision = "legal_transition_only";
                    res.decisions.push_back(std::move(dec));
                    continue;
                }

                if (thickness <= 0.25) {
                    dec.decision = "rejected";
                    dec.reason = "insufficient vertical gap between decks for death slab";
                    ++res.rejected_count;
                    res.decisions.push_back(std::move(dec));
                    continue;
                }

                std::vector<Box6> frags{Box6{ox0, ox1, y_bot, y_top, oz0, oz1}};
                for (const auto& cor : all_corridors) {
                    std::vector<Box6> next;
                    for (const auto& f : frags) {
                        for (const auto& piece : subtract_box(f, cor)) {
                            if ((piece[1] - piece[0]) > 1.0 && (piece[3] - piece[2]) > 0.25 && (piece[5] - piece[4]) > 1.0) {
                                next.push_back(piece);
                            }
                        }
                    }
                    frags = std::move(next);
                }

                if (frags.empty()) {
                    dec.decision = "legal_transition_only";
                } else {
                    dec.decision = "intercepted_by_death_slab";
                    dec.fragment_count = static_cast<int>(frags.size());
                    for (const auto& f : frags) slabs.push_back(f);
                }
                res.decisions.push_back(std::move(dec));
            }
        }
    }

    res.inter_layer_box_count = static_cast<int>(slabs.size());
    if (policy.slab_order == "first") {
        res.boxes = slabs;
        res.boxes.insert(res.boxes.end(), under.begin(), under.end());
    } else {
        res.boxes = under;
        res.boxes.insert(res.boxes.end(), slabs.begin(), slabs.end());
    }

    // Evaluate death slab timing budget against final box count M
    const int M = std::max(1, static_cast<int>(res.boxes.size()) + policy.extra_box_count);
    const double needed = static_cast<double>(M + policy.iterator_overhead_frames + policy.safety_frames);
    for (auto& dec : res.decisions) {
        if (dec.decision != "intercepted_by_death_slab") continue;
        const double g = std::max(1e-6, policy.gravity_per_frame2);
        const double entry_vy = std::sqrt(2.0 * g * dec.drop_to_slab);
        const double eff_span = dec.slab_thickness + 2.0 * kBallRadius;
        const double exit_vy = std::sqrt(entry_vy * entry_vy + 2.0 * g * eff_span);
        dec.dwell_frames = (exit_vy - entry_vy) / g;
        dec.needed_frames = needed;
        if (dec.dwell_frames <= needed) {
            dec.decision = "rejected";
            dec.reason = "death slab dwell frames (" + std::to_string(dec.dwell_frames) +
                         ") <= needed (" + std::to_string(needed) + ")";
            ++res.rejected_count;
        }
    }

    // Serialize death_zones.json
    btk::core::JsonMutDoc jdoc;
    yyjson_mut_val* root = yyjson_mut_obj(jdoc.get());
    yyjson_mut_doc_set_root(jdoc.get(), root);
    yyjson_mut_obj_add_str(jdoc.get(), root, "mode", policy.enabled ? "layered" : "legacy");
    yyjson_mut_obj_add_strcpy(jdoc.get(), root, "slab_order", policy.slab_order.c_str());
    yyjson_mut_obj_add_int(jdoc.get(), root, "total_boxes", static_cast<int>(res.boxes.size()));
    yyjson_mut_obj_add_int(jdoc.get(), root, "effective_box_count", M);
    yyjson_mut_obj_add_int(jdoc.get(), root, "under_box_count", res.under_box_count);
    yyjson_mut_obj_add_int(jdoc.get(), root, "inter_layer_box_count", res.inter_layer_box_count);
    yyjson_mut_obj_add_int(jdoc.get(), root, "rejected_count", res.rejected_count);

    yyjson_mut_val* darr = yyjson_mut_arr(jdoc.get());
    for (const auto& dec : res.decisions) {
        yyjson_mut_val* o = yyjson_mut_obj(jdoc.get());
        yyjson_mut_obj_add_int(jdoc.get(), o, "upper_layer", dec.upper_layer);
        yyjson_mut_obj_add_strcpy(jdoc.get(), o, "upper_owner", dec.upper_owner.c_str());
        yyjson_mut_obj_add_int(jdoc.get(), o, "lower_layer", dec.lower_layer);
        yyjson_mut_obj_add_strcpy(jdoc.get(), o, "lower_owner", dec.lower_owner.c_str());
        yyjson_mut_obj_add_real(jdoc.get(), o, "vertical_gap", dec.vertical_gap);
        yyjson_mut_obj_add_strcpy(jdoc.get(), o, "decision", dec.decision.c_str());
        if (!dec.reason.empty()) yyjson_mut_obj_add_strcpy(jdoc.get(), o, "reason", dec.reason.c_str());
        yyjson_mut_obj_add_real(jdoc.get(), o, "slab_thickness", dec.slab_thickness);
        yyjson_mut_obj_add_real(jdoc.get(), o, "dwell_frames", dec.dwell_frames);
        yyjson_mut_obj_add_real(jdoc.get(), o, "needed_frames", dec.needed_frames);
        yyjson_mut_arr_append(darr, o);
    }
    yyjson_mut_obj_add_val(jdoc.get(), root, "layer_decisions", darr);

    yyjson_mut_val* barr = yyjson_mut_arr(jdoc.get());
    for (const auto& b : res.boxes) {
        yyjson_mut_val* bo = yyjson_mut_arr(jdoc.get());
        for (double v : b) yyjson_mut_arr_add_real(jdoc.get(), bo, v);
        yyjson_mut_arr_append(barr, bo);
    }
    yyjson_mut_obj_add_val(jdoc.get(), root, "boxes", barr);
    res.death_zones_json = jdoc.dump(true);

    if (policy.strict_budget && res.rejected_count > 0) {
        throw std::invalid_argument("layered death zone budget rejected " + std::to_string(res.rejected_count) + " layer pair(s)");
    }
    return res;
}

ProximityScan scan_proximity_hazards(const RouteLayout& layout, bool fail_on_hazard) {
    ProximityScan scan;
    const double cp_limit = kCpTriggerRadius + kProximitySafetyMargin;
    const double fin_limit = kFinishTriggerRadius + kProximitySafetyMargin;

    if (layout.points3d.size() < 2) return scan;
    auto sector_of_point = [&](std::size_t idx) -> int {
        int sec = 1;
        for (std::size_t s = 0; s < layout.sector_starts.size(); ++s) {
            if (idx >= layout.sector_starts[s].point_index) sec = static_cast<int>(s + 1);
        }
        return sec;
    };

    for (std::size_t i = 0; i + 1 < layout.points3d.size(); ++i) {
        const int sec = sector_of_point(i);
        btk::core::Vec3d a = layout.points3d[i];
        btk::core::Vec3d b = layout.points3d[i + 1];
        a.y += kBallRadius;
        b.y += kBallRadius;
        const double lat_slack = 2.0; // narrow road half-width - 0.5

        for (std::size_t ci = 0; ci < layout.checkpoints.size(); ++ci) {
            const int cp_num = static_cast<int>(ci + 1);
            if (cp_num == sec - 1 || cp_num == sec) continue;
            const double d3 = dist_point_to_seg3(layout.checkpoints[ci].position, a, b);
            const double eff = std::max(0.0, d3 - lat_slack);
            if (eff < cp_limit) {
                scan.hazards.push_back(ProximityHazard{
                    "checkpoint_proximity", "sector_" + std::to_string(sec), sec,
                    "PC_TwoFlames_" + std::to_string(cp_num), d3, eff, cp_limit});
            }
        }
        if (layout.balloon.has_value() && sec < static_cast<int>(layout.sectors.size())) {
            const double d3 = dist_point_to_seg3(layout.balloon->position, a, b);
            const double eff = std::max(0.0, d3 - lat_slack);
            if (eff < fin_limit) {
                scan.hazards.push_back(ProximityHazard{
                    "finish_proximity", "sector_" + std::to_string(sec), sec,
                    "PE_Balloon_01", d3, eff, fin_limit});
            }
        }
    }

    if (fail_on_hazard && !scan.hazards.empty()) {
        const auto& h = scan.hazards.front();
        throw std::invalid_argument(
            "proximity hazard: " + h.owner + " passes within " +
            std::to_string(h.effective_distance) + "u of " + h.target +
            " (threshold " + std::to_string(h.threshold) + "u)");
    }
    return scan;
}

std::string compile_routes_witness_json(const RouteLayout& layout, const ProximityScan& scan) {
    btk::core::JsonMutDoc jdoc;
    yyjson_mut_val* root = yyjson_mut_obj(jdoc.get());
    yyjson_mut_doc_set_root(jdoc.get(), root);
    yyjson_mut_obj_add_int(jdoc.get(), root, "schema_version", 1);
    yyjson_mut_obj_add_strcpy(jdoc.get(), root, "route_name", layout.name.c_str());
    yyjson_mut_obj_add_uint(jdoc.get(), root, "sectors", layout.sectors.size());

    yyjson_mut_val* cps = yyjson_mut_arr(jdoc.get());
    for (std::size_t i = 0; i < layout.checkpoints.size(); ++i) {
        yyjson_mut_val* co = yyjson_mut_obj(jdoc.get());
        yyjson_mut_obj_add_uint(jdoc.get(), co, "index", i + 1);
        char buf[32];
        std::snprintf(buf, sizeof(buf), "PC_TwoFlames_%02zu", i + 1);
        yyjson_mut_obj_add_strcpy(jdoc.get(), co, "name", buf);
        yyjson_mut_val* pa = yyjson_mut_arr(jdoc.get());
        yyjson_mut_arr_add_real(jdoc.get(), pa, layout.checkpoints[i].position.x);
        yyjson_mut_arr_add_real(jdoc.get(), pa, layout.checkpoints[i].position.y);
        yyjson_mut_arr_add_real(jdoc.get(), pa, layout.checkpoints[i].position.z);
        yyjson_mut_obj_add_val(jdoc.get(), co, "position", pa);
        yyjson_mut_arr_append(cps, co);
    }
    yyjson_mut_obj_add_val(jdoc.get(), root, "checkpoints", cps);

    yyjson_mut_val* pscan = yyjson_mut_obj(jdoc.get());
    yyjson_mut_obj_add_real(jdoc.get(), pscan, "cp_trigger_radius", kCpTriggerRadius);
    yyjson_mut_obj_add_real(jdoc.get(), pscan, "finish_trigger_radius", kFinishTriggerRadius);
    yyjson_mut_obj_add_real(jdoc.get(), pscan, "ball_radius", kBallRadius);
    yyjson_mut_obj_add_real(jdoc.get(), pscan, "safety_margin", kProximitySafetyMargin);
    yyjson_mut_val* harr = yyjson_mut_arr(jdoc.get());
    for (const auto& h : scan.hazards) {
        yyjson_mut_val* ho = yyjson_mut_obj(jdoc.get());
        yyjson_mut_obj_add_strcpy(jdoc.get(), ho, "kind", h.kind.c_str());
        yyjson_mut_obj_add_strcpy(jdoc.get(), ho, "owner", h.owner.c_str());
        yyjson_mut_obj_add_int(jdoc.get(), ho, "sector", h.sector);
        yyjson_mut_obj_add_strcpy(jdoc.get(), ho, "target", h.target.c_str());
        yyjson_mut_obj_add_real(jdoc.get(), ho, "distance_3d", h.distance_3d);
        yyjson_mut_obj_add_real(jdoc.get(), ho, "effective_distance", h.effective_distance);
        yyjson_mut_obj_add_real(jdoc.get(), ho, "threshold", h.threshold);
        yyjson_mut_arr_append(harr, ho);
    }
    yyjson_mut_obj_add_val(jdoc.get(), pscan, "hazards", harr);
    yyjson_mut_obj_add_val(jdoc.get(), root, "proximity_scan", pscan);

    yyjson_mut_val* probes = yyjson_mut_arr(jdoc.get());
    for (std::size_t s = 0; s < layout.sectors.size(); ++s) {
        yyjson_mut_val* po = yyjson_mut_obj(jdoc.get());
        std::string pid = "main_s" + std::to_string(s + 1);
        yyjson_mut_obj_add_strcpy(jdoc.get(), po, "probe_id", pid.c_str());
        yyjson_mut_obj_add_str(jdoc.get(), po, "role", "main");
        yyjson_mut_obj_add_uint(jdoc.get(), po, "sector", s + 1);
        yyjson_mut_obj_add_int(jdoc.get(), po, "max_frames", 18000);
        yyjson_mut_obj_add_bool(jdoc.get(), po, "expect_finish", s + 1 == layout.sectors.size());
        yyjson_mut_arr_append(probes, po);
    }
    yyjson_mut_obj_add_val(jdoc.get(), root, "planned_probes", probes);
    yyjson_mut_obj_add_null(jdoc.get(), root, "observed_evidence");
    return jdoc.dump(true);
}

ScriptsCompileResult compile_scripts_and_elevators(
    yyjson_val* route_obj,
    const std::filesystem::path& out_dir) {
    ScriptsCompileResult res;
    if (!route_obj || !yyjson_is_obj(route_obj)) return res;

    std::string dispatcher(btk::core::json_str(route_obj, "script_dispatcher").value_or("Script_Dispatcher"));
    std::vector<yyjson_val*> raw_items;
    if (yyjson_val* sv = yyjson_obj_get(route_obj, "scripts")) {
        if (yyjson_is_arr(sv)) {
            std::size_t i = 0, m = 0;
            yyjson_val* item = nullptr;
            yyjson_arr_foreach(sv, i, m, item) raw_items.push_back(item);
        } else if (yyjson_is_obj(sv)) {
            if (auto dn = btk::core::json_str(sv, "dispatcher_name")) dispatcher = std::string(*dn);
            if (yyjson_val* items = yyjson_obj_get(sv, "items"); items && yyjson_is_arr(items)) {
                std::size_t i = 0, m = 0;
                yyjson_val* item = nullptr;
                yyjson_arr_foreach(items, i, m, item) raw_items.push_back(item);
            }
        }
    }
    std::vector<yyjson_val*> raw_elevators;
    if (yyjson_val* ev = yyjson_obj_get(route_obj, "elevators"); ev && yyjson_is_arr(ev)) {
        std::size_t i = 0, m = 0;
        yyjson_val* item = nullptr;
        yyjson_arr_foreach(ev, i, m, item) raw_elevators.push_back(item);
    }
    if (raw_items.empty() && raw_elevators.empty()) return res;

    res.has_scripts = true;
    btk::core::JsonMutDoc sdoc, kdoc;
    yyjson_mut_val* sroot = yyjson_mut_obj(sdoc.get());
    yyjson_mut_doc_set_root(sdoc.get(), sroot);
    yyjson_mut_obj_add_int(sdoc.get(), sroot, "schema_version", 1);
    yyjson_mut_obj_add_strcpy(sdoc.get(), sroot, "dispatcher_name", dispatcher.c_str());
    yyjson_mut_val* sarr = yyjson_mut_arr(sdoc.get());

    yyjson_mut_val* kroot = yyjson_mut_obj(kdoc.get());
    yyjson_mut_doc_set_root(kdoc.get(), kroot);
    yyjson_mut_obj_add_int(kdoc.get(), kroot, "schema_version", 1);
    yyjson_mut_obj_add_strcpy(kdoc.get(), kroot, "dispatcher_name", dispatcher.c_str());
    yyjson_mut_val* karr = yyjson_mut_arr(kdoc.get());

    int elev_idx = 0;
    bool marker_written = false;
    yyjson_val* elev_defaults = yyjson_obj_get(script_rules_doc().root(), "physics_elevator_defaults");

    auto def_num = [&](const char* k, double fb) -> double {
        return elev_defaults ? btk::core::json_num(elev_defaults, k).value_or(fb) : fb;
    };
    auto def_str = [&](const char* k, const char* fb) -> std::string {
        return elev_defaults ? std::string(btk::core::json_str(elev_defaults, k).value_or(fb)) : std::string(fb);
    };

    auto handle_elevator = [&](yyjson_val* item) {
        ++elev_idx;
        const std::string id(btk::core::json_str(item, "id").value_or("elevator_" + std::to_string(elev_idx)));
        const std::string stem = sanitize_ident(id);
        const std::string pname(btk::core::json_str(item, "platform_name").value_or("Phys_Elevator_" + std::to_string(elev_idx)));
        const std::string sname(btk::core::json_str(item, "script_name").value_or("Elev_" + stem));
        const std::string anc_name = "Elev_" + stem + "_Anchor";
        const std::string ax0_name = "Elev_" + stem + "_Axis0";
        const std::string ax1_name = "Elev_" + stem + "_Axis1";

        btk::core::Vec3d pos{};
        if (yyjson_val* pv = yyjson_obj_get(item, "position"); pv && yyjson_is_arr(pv) && yyjson_arr_size(pv) >= 3) {
            pos = {yyjson_get_num(yyjson_arr_get(pv, 0)),
                   yyjson_get_num(yyjson_arr_get(pv, 1)),
                   yyjson_get_num(yyjson_arr_get(pv, 2))};
        }
        double sx = 5.0, sy = 1.0, sz = 5.0;
        if (yyjson_val* psize = elev_defaults ? yyjson_obj_get(elev_defaults, "platform_size") : nullptr;
            psize && yyjson_is_arr(psize) && yyjson_arr_size(psize) >= 3) {
            sx = yyjson_get_num(yyjson_arr_get(psize, 0));
            sy = yyjson_get_num(yyjson_arr_get(psize, 1));
            sz = yyjson_get_num(yyjson_arr_get(psize, 2));
        }
        if (yyjson_val* szv = yyjson_obj_get(item, "size"); szv && yyjson_is_arr(szv) && yyjson_arr_size(szv) >= 3) {
            sx = yyjson_get_num(yyjson_arr_get(szv, 0));
            sy = yyjson_get_num(yyjson_arr_get(szv, 1));
            sz = yyjson_get_num(yyjson_arr_get(szv, 2));
        }
        if (sx <= 0.0 || sy <= 0.0 || sz <= 0.0) {
            throw std::invalid_argument("physics_elevator size must be positive");
        }
        const double rise = btk::core::json_num(item, "rise").value_or(10.0);
        if (rise <= 0.0) throw std::invalid_argument("physics_elevator rise must be > 0");
        const double mass = btk::core::json_num(item, "mass").value_or(def_num("platform_mass", 100.0));
        if (mass <= 0.0) throw std::invalid_argument("physics_elevator mass must be > 0");
        const double def_mass = def_num("platform_mass", 100.0);
        const double up_force = btk::core::json_num(item, "up_force")
            .value_or(def_num("up_force", 60.0) * (mass / def_mass));
        const double friction = btk::core::json_num(item, "friction").value_or(def_num("platform_friction", 0.8));
        const double elasticity = btk::core::json_num(item, "elasticity").value_or(def_num("platform_elasticity", 0.0));
        const double lin_damp = btk::core::json_num(item, "linear_damping").value_or(def_num("linear_damping", 8.0));
        const double rot_damp = btk::core::json_num(item, "rot_damping").value_or(def_num("rot_damping", 8.0));
        const double bottom_dwell_ms = btk::core::json_num(item, "bottom_dwell_ms").value_or(def_num("bottom_dwell_ms", 2000.0));
        const double top_dwell_ms = btk::core::json_num(item, "top_dwell_ms").value_or(def_num("top_dwell_ms", 2500.0));
        const double ascent_ms = btk::core::json_num(item, "ascent_ms")
            .value_or(std::max(600.0, (rise / def_num("nominal_ascent_speed", 4.4)) * 1000.0 + 400.0));
        const double descent_ms = btk::core::json_num(item, "descent_ms")
            .value_or(std::max(600.0, (rise / def_num("nominal_descent_speed", 4.8)) * 1000.0 + 400.0));
        const double initial_delay_ms = btk::core::json_num(item, "initial_delay_ms").value_or(def_num("initial_delay_ms", 0.0));

        const double yaw_raw = std::fmod(btk::core::json_num(item, "yaw").value_or(0.0), 360.0);
        const double yaw = yaw_raw < 0.0 ? yaw_raw + 360.0 : yaw_raw;
        std::optional<int> sec_opt;
        if (auto sec = btk::core::json_int(item, "sector"); sec.has_value() && *sec > 0) {
            sec_opt = static_cast<int>(*sec);
        }

        const std::string mat(btk::core::json_str(item, "material").value_or(def_str("platform_material", "Floor_Top_Flat")));
        const std::string smat(btk::core::json_str(item, "side_material").value_or(def_str("platform_side_material", "Floor_Side")));
        const std::string wmat(btk::core::json_str(item, "guide_wall_material").value_or(def_str("guide_wall_material", "Rail")));

        const double y_top = pos.y;
        const double y_center = y_top - sy * 0.5;
        const btk::core::Vec3d rest_pos{pos.x, y_center, pos.z};

        const std::string fname = "Elevator_" + sanitize_ident(pname) + ".obj";
        write_simple_box_obj(out_dir / fname, sx, sy, sz, mat, smat, /*centered_y=*/true);

        const std::string marker_obj = "elev_marker.obj";
        if (!marker_written) {
            write_simple_box_obj(out_dir / marker_obj, 1.0, 1.0, 1.0, smat, smat, /*centered_y=*/true);
            marker_written = true;
        }

        // Dynamic platform object uses empty static groups (Physicalize attaches runtime body).
        res.generated_objects.push_back(GeneratedPropObject{pname, fname, rest_pos, yaw, {}, true});
        res.generated_objects.push_back(GeneratedPropObject{anc_name, marker_obj, {pos.x, y_center - sy - 1.0, pos.z}, 0.0, {}, false});
        res.generated_objects.push_back(GeneratedPropObject{ax0_name, marker_obj, rest_pos, 0.0, {}, false});
        res.generated_objects.push_back(GeneratedPropObject{ax1_name, marker_obj, {pos.x, y_center + rise, pos.z}, 0.0, {}, false});

        // Optional static guide walls along shaft sides
        if (yyjson_val* gw = yyjson_obj_get(item, "guide_walls"); gw && yyjson_is_arr(gw)) {
            const double wall_t = btk::core::json_num(item, "guide_wall_thickness").value_or(def_num("guide_wall_thickness", 0.4));
            const double wall_clear = btk::core::json_num(item, "guide_wall_clearance").value_or(def_num("guide_wall_clearance", 0.15));
            const double wall_h = btk::core::json_num(item, "guide_wall_height").value_or(rise + sy + 1.5);
            const double wall_y = (y_top - sy) + wall_h * 0.5;
            const double rad = yaw * (std::numbers::pi / 180.0);
            const double cs = std::cos(rad), sn = std::sin(rad);
            std::size_t wi = 0, wm = 0;
            yyjson_val* wv = nullptr;
            yyjson_arr_foreach(gw, wi, wm, wv) {
                if (!yyjson_is_str(wv)) continue;
                std::string side(yyjson_get_str(wv), yyjson_get_len(wv));
                std::transform(side.begin(), side.end(), side.begin(),
                               [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                if (side == "east" || side == "front") side = "+x";
                else if (side == "west" || side == "back") side = "-x";
                else if (side == "south" || side == "right") side = "+z";
                else if (side == "north" || side == "left") side = "-z";

                double local_dx = 0.0, local_dz = 0.0, wsx = wall_t, wsy = wall_h, wsz = wall_t;
                if (side == "+x" || side == "-x") {
                    const double sign = (side == "+x") ? 1.0 : -1.0;
                    local_dx = sign * (sx * 0.5 + wall_clear + wall_t * 0.5);
                    wsx = wall_t;
                    wsz = sz + 2.0 * (wall_clear + wall_t);
                } else if (side == "+z" || side == "-z") {
                    const double sign = (side == "+z") ? 1.0 : -1.0;
                    local_dz = sign * (sz * 0.5 + wall_clear + wall_t * 0.5);
                    wsx = sx + 2.0 * (wall_clear + wall_t);
                    wsz = wall_t;
                } else {
                    throw std::invalid_argument("unknown elevator guide_wall side: " + side);
                }
                const double wx = pos.x + local_dx * cs + local_dz * sn;
                const double wz = pos.z - local_dx * sn + local_dz * cs;
                const std::string wall_obj = "elev_" + stem + "_wall_" + std::to_string(wi) + ".obj";
                write_simple_box_obj(out_dir / wall_obj, wsx, wsy, wsz, wmat, wmat, /*centered_y=*/true);
                char gname[128];
                std::snprintf(gname, sizeof(gname), "Elev_%s_Guide_%02zu", stem.c_str(), wi + 1);
                res.generated_objects.push_back(GeneratedPropObject{
                    gname, wall_obj, {wx, wall_y, wz}, yaw, {"Phys_FloorRails", "Sound_HitID_03"}, true});
            }
        }

        // Corridor clearance volume covering elevator travel shaft
        const double rad = yaw * (std::numbers::pi / 180.0);
        const double hx_world = 0.5 * (std::abs(sx * std::cos(rad)) + std::abs(sz * std::sin(rad)));
        const double hz_world = 0.5 * (std::abs(sx * std::sin(rad)) + std::abs(sz * std::cos(rad)));
        const double ball_pad = kBallRadius * std::sqrt(3.0) + 0.5;
        const Box6 corridor{
            pos.x - hx_world - ball_pad,
            pos.x + hx_world + ball_pad,
            y_top - sy - 1.0,
            y_top + rise + 2.0 * kBallRadius + 2.0,
            pos.z - hz_world - ball_pad,
            pos.z + hz_world + ball_pad,
        };
        res.vertical_corridors.push_back(corridor);

        ElevatorPlacement ep;
        ep.id = id;
        ep.script_name = sname;
        ep.platform_name = pname;
        ep.anchor = anc_name;
        ep.axis_start = ax0_name;
        ep.axis_end = ax1_name;
        ep.rest_position = rest_pos;
        ep.size = {sx, sy, sz};
        ep.yaw = yaw;
        ep.rise = rise;
        ep.top_surface_bottom_y = y_top;
        ep.top_surface_top_y = y_top + rise;
        ep.sector = sec_opt;
        ep.corridor = corridor;
        ep.mesh_file = fname;
        res.elevators.push_back(std::move(ep));

        yyjson_mut_val* so = yyjson_mut_obj(sdoc.get());
        yyjson_mut_obj_add_str(sdoc.get(), so, "kind", "physics_elevator");
        yyjson_mut_obj_add_strcpy(sdoc.get(), so, "id", id.c_str());
        yyjson_mut_obj_add_strcpy(sdoc.get(), so, "script_name", sname.c_str());
        yyjson_mut_obj_add_strcpy(sdoc.get(), so, "platform", pname.c_str());
        yyjson_mut_obj_add_strcpy(sdoc.get(), so, "platform_name", pname.c_str());
        yyjson_mut_obj_add_strcpy(sdoc.get(), so, "anchor", anc_name.c_str());
        yyjson_mut_obj_add_strcpy(sdoc.get(), so, "axis_start", ax0_name.c_str());
        yyjson_mut_obj_add_strcpy(sdoc.get(), so, "axis_end", ax1_name.c_str());
        yyjson_mut_val* rp_arr = yyjson_mut_arr(sdoc.get());
        yyjson_mut_arr_add_real(sdoc.get(), rp_arr, rest_pos.x);
        yyjson_mut_arr_add_real(sdoc.get(), rp_arr, rest_pos.y);
        yyjson_mut_arr_add_real(sdoc.get(), rp_arr, rest_pos.z);
        yyjson_mut_obj_add_val(sdoc.get(), so, "rest_position", rp_arr);
        yyjson_mut_obj_add_real(sdoc.get(), so, "top_surface_bottom_y", y_top);
        yyjson_mut_obj_add_real(sdoc.get(), so, "top_surface_top_y", y_top + rise);
        yyjson_mut_obj_add_real(sdoc.get(), so, "yaw", yaw);
        if (sec_opt.has_value()) {
            yyjson_mut_obj_add_int(sdoc.get(), so, "sector", *sec_opt);
        } else {
            yyjson_mut_obj_add_null(sdoc.get(), so, "sector");
        }
        yyjson_mut_obj_add_real(sdoc.get(), so, "rise", rise);
        yyjson_mut_obj_add_real(sdoc.get(), so, "mass", mass);
        yyjson_mut_obj_add_real(sdoc.get(), so, "friction", friction);
        yyjson_mut_obj_add_real(sdoc.get(), so, "elasticity", elasticity);
        yyjson_mut_obj_add_real(sdoc.get(), so, "linear_damping", lin_damp);
        yyjson_mut_obj_add_real(sdoc.get(), so, "rot_damping", rot_damp);
        yyjson_mut_obj_add_real(sdoc.get(), so, "up_force", up_force);
        yyjson_mut_obj_add_real(sdoc.get(), so, "bottom_dwell_ms", bottom_dwell_ms);
        yyjson_mut_obj_add_real(sdoc.get(), so, "ascent_ms", ascent_ms);
        yyjson_mut_obj_add_real(sdoc.get(), so, "top_dwell_ms", top_dwell_ms);
        yyjson_mut_obj_add_real(sdoc.get(), so, "descent_ms", descent_ms);
        yyjson_mut_obj_add_real(sdoc.get(), so, "initial_delay_ms", initial_delay_ms);
        yyjson_mut_arr_append(sarr, so);

        yyjson_mut_val* ko = yyjson_mut_obj(kdoc.get());
        yyjson_mut_obj_add_strcpy(kdoc.get(), ko, "script_name", sname.c_str());
        yyjson_mut_obj_add_strcpy(kdoc.get(), ko, "target", pname.c_str());
        yyjson_mut_obj_add_str(kdoc.get(), ko, "kind", "physics_elevator");
        yyjson_mut_arr_append(karr, ko);
    };

    for (yyjson_val* item : raw_items) {
        if (!yyjson_is_obj(item)) continue;
        const std::string kind(btk::core::json_str(item, "kind").value_or(""));
        if (kind == "physics_elevator") {
            handle_elevator(item);
            continue;
        }
        if (kind != "shuttle" && kind != "waypoints" && kind != "bob" && kind != "rotate" && kind != "latch") {
            throw std::invalid_argument("unsupported script kind: " + kind);
        }
        yyjson_mut_arr_append(sarr, yyjson_val_mut_copy(sdoc.get(), item));
        yyjson_mut_val* ko = yyjson_mut_obj(kdoc.get());
        yyjson_mut_obj_add_strcpy(kdoc.get(), ko, "kind", kind.c_str());
        if (auto tgt = btk::core::json_str(item, "target")) {
            yyjson_mut_obj_add_strn(kdoc.get(), ko, "target", tgt->data(), tgt->size());
        } else if (auto id = btk::core::json_str(item, "id")) {
            yyjson_mut_obj_add_strn(kdoc.get(), ko, "id", id->data(), id->size());
        }
        yyjson_mut_arr_append(karr, ko);
    }
    for (yyjson_val* item : raw_elevators) {
        if (yyjson_is_obj(item)) handle_elevator(item);
    }

    yyjson_mut_obj_add_val(sdoc.get(), sroot, "scripts", sarr);
    yyjson_mut_obj_add_val(kdoc.get(), kroot, "schedules", karr);
    res.scripts_json = sdoc.dump(true);
    res.keyframes_json = kdoc.dump(true);
    return res;
}

PropsImportResult import_props_and_gltf(
    yyjson_val* route_obj,
    const std::filesystem::path& route_dir,
    const std::filesystem::path& out_dir) {
    PropsImportResult res;
    if (!route_obj || !yyjson_is_obj(route_obj)) return res;
    yyjson_val* props = yyjson_obj_get(route_obj, "props");
    if (!props || !yyjson_is_arr(props) || yyjson_arr_size(props) == 0) return res;
    yyjson_val* prop_defs = yyjson_obj_get(route_obj, "prop_defs");

    btk::core::JsonMutDoc pdoc;
    yyjson_mut_val* proot = yyjson_mut_obj(pdoc.get());
    yyjson_mut_doc_set_root(pdoc.get(), proot);
    yyjson_mut_val* parr = yyjson_mut_arr(pdoc.get());

    std::size_t pi = 0, pm = 0;
    yyjson_val* pv = nullptr;
    yyjson_arr_foreach(props, pi, pm, pv) {
        if (!yyjson_is_obj(pv)) continue;
        yyjson_val* def_obj = nullptr;
        if (auto dn = btk::core::json_str(pv, "def"); dn.has_value() && prop_defs && yyjson_is_obj(prop_defs)) {
            def_obj = yyjson_obj_get(prop_defs, std::string(*dn).c_str());
        }
        auto get_field = [&](const char* key) -> yyjson_val* {
            if (yyjson_val* v = yyjson_obj_get(pv, key)) return v;
            return def_obj ? yyjson_obj_get(def_obj, key) : nullptr;
        };

        const std::string pname(btk::core::json_str(pv, "name").value_or("Prop_" + std::to_string(pi + 1)));
        btk::core::Vec3d pos{};
        if (yyjson_val* posv = yyjson_obj_get(pv, "position"); posv && yyjson_is_arr(posv) && yyjson_arr_size(posv) >= 3) {
            pos = {yyjson_get_num(yyjson_arr_get(posv, 0)),
                   yyjson_get_num(yyjson_arr_get(posv, 1)),
                   yyjson_get_num(yyjson_arr_get(posv, 2))};
        }
        const double turn = btk::core::json_num(pv, "turn").value_or(0.0);
        const bool visible = btk::core::json_bool(pv, "visible").value_or(true);
        const std::string collision(btk::core::json_str(pv, "collision").value_or("none"));
        const std::string sound(btk::core::json_str(pv, "sound").value_or("auto"));
        const double scale = [&]() {
            if (yyjson_val* sv = get_field("scale"); sv && yyjson_is_num(sv)) return yyjson_get_num(sv);
            return 1.0;
        }();
        std::string shadow_mode = "auto";
        if (yyjson_val* shv = get_field("shadow")) {
            if (yyjson_is_str(shv)) shadow_mode = yyjson_get_str(shv);
            else if (yyjson_is_bool(shv)) shadow_mode = yyjson_get_bool(shv) ? "true" : "false";
        }
        if (shadow_mode == "deck" && !visible) {
            throw std::invalid_argument("A shadow deck must be visible: " + pname);
        }
        if (shadow_mode == "layered" &&
            (!visible || (collision != "floor" && collision != "wood" && collision != "none"))) {
            throw std::invalid_argument("Layered shadows require a visible floor or marking: " + pname);
        }
        const int prop_sector = btk::core::json_int(pv, "sector").value_or(1);
        std::optional<std::set<std::string>> shadow_materials;
        if (yyjson_val* smv = get_field("shadow_materials"); smv && yyjson_is_arr(smv)) {
            std::set<std::string> smset;
            std::size_t si = 0, sm = 0;
            yyjson_val* sv_item = nullptr;
            yyjson_arr_foreach(smv, si, sm, sv_item) {
                if (yyjson_is_str(sv_item)) {
                    smset.emplace(yyjson_get_str(sv_item), yyjson_get_len(sv_item));
                }
            }
            shadow_materials = std::move(smset);
        }

        auto tris_bbox_local = [](const std::vector<btk::core::Triangle>& tris) -> std::optional<Box6> {
            if (tris.empty()) return std::nullopt;
            Box6 bb{
                std::numeric_limits<double>::infinity(),
                -std::numeric_limits<double>::infinity(),
                std::numeric_limits<double>::infinity(),
                -std::numeric_limits<double>::infinity(),
                std::numeric_limits<double>::infinity(),
                -std::numeric_limits<double>::infinity(),
            };
            for (const auto& t : tris) {
                for (const auto& p : t.points) {
                    bb[0] = std::min(bb[0], p.x);
                    bb[1] = std::max(bb[1], p.x);
                    bb[2] = std::min(bb[2], p.y);
                    bb[3] = std::max(bb[3], p.y);
                    bb[4] = std::min(bb[4], p.z);
                    bb[5] = std::max(bb[5], p.z);
                }
            }
            return bb;
        };

        auto mesh_from_tris_local = [](const std::vector<btk::core::Triangle>& tris) {
            btk::core::MeshBuilder out_mb;
            for (const auto& t : tris) {
                const std::string mat = t.material.value_or("Floor_Top_Flat");
                const auto& p0 = t.points[0];
                const auto& p1 = t.points[1];
                const auto& p2 = t.points[2];
                btk::core::Vec3d u{p1.x - p0.x, p1.y - p0.y, p1.z - p0.z};
                btk::core::Vec3d v{p2.x - p0.x, p2.y - p0.y, p2.z - p0.z};
                btk::core::Vec3d n{u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x};
                btk::core::Vec2d uv0 = t.uvs ? (*t.uvs)[0] : btk::core::Vec2d{0, 0};
                btk::core::Vec2d uv1 = t.uvs ? (*t.uvs)[1] : btk::core::Vec2d{0, 0};
                btk::core::Vec2d uv2 = t.uvs ? (*t.uvs)[2] : btk::core::Vec2d{0, 0};
                out_mb.add_triangle(
                    mat, n,
                    {p0, uv0, t.normals ? std::optional<btk::core::Vec3d>((*t.normals)[0]) : std::nullopt},
                    {p1, uv1, t.normals ? std::optional<btk::core::Vec3d>((*t.normals)[1]) : std::nullopt},
                    {p2, uv2, t.normals ? std::optional<btk::core::Vec3d>((*t.normals)[2]) : std::nullopt});
            }
            return out_mb;
        };

        auto groups_for = [&](const std::string& col, bool add_shadow) {
            return btk::game::resolve_collision_groups(col, sound, add_shadow);
        };

        // 1. glTF / GLB prop
        if (yyjson_val* gv = get_field("gltf"); gv && yyjson_is_str(gv)) {
            if (shadow_mode == "layered") {
                throw std::invalid_argument("glTF prop does not support shadow='layered': " + pname);
            }
            const std::filesystem::path src = std::filesystem::path(yyjson_get_str(gv)).is_absolute()
                ? std::filesystem::path(yyjson_get_str(gv))
                : (route_dir / yyjson_get_str(gv));
            const auto asset = btk::core::load_gltf_asset(src);
            btk::core::MeshBuilder mb;
            std::size_t tri_count = 0;

            for (const auto& nd : asset.nodes) {
                if (auto anc = classify_gltf_anchor(nd); anc.has_value()) {
                    const auto wpos = btk::core::transform_point_vt(nd.position_vt, scale, turn, pos);
                    const auto wfwd = btk::core::transform_dir_vt(nd.forward_vt, turn);
                    res.anchors.push_back(GltfAnchor{
                        pname, src.filename().string(), nd.name, anc->first,
                        nd.extras_ballance_json.empty() ? "name_prefix" : "extras.ballance",
                        wpos, wfwd, std::fmod(nd.yaw_deg_vt + turn + 360.0, 360.0)});
                    if (!anc->second) continue;
                }
                for (const auto& prim : nd.primitives) {
                    const std::string mat = prim.material_name.empty() ? "Floor_Top_Flat" : prim.material_name;
                    for (const auto& t : prim.triangles) {
                        btk::core::Vec3d p0 = btk::core::transform_point_vt(t.points[0], scale, turn, pos);
                        btk::core::Vec3d p1 = btk::core::transform_point_vt(t.points[1], scale, turn, pos);
                        btk::core::Vec3d p2 = btk::core::transform_point_vt(t.points[2], scale, turn, pos);
                        btk::core::Vec3d u{p1.x - p0.x, p1.y - p0.y, p1.z - p0.z};
                        btk::core::Vec3d v{p2.x - p0.x, p2.y - p0.y, p2.z - p0.z};
                        btk::core::Vec3d n{u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x};
                        btk::core::Vec2d uv0 = t.uvs ? (*t.uvs)[0] : btk::core::Vec2d{0, 0};
                        btk::core::Vec2d uv1 = t.uvs ? (*t.uvs)[1] : btk::core::Vec2d{0, 0};
                        btk::core::Vec2d uv2 = t.uvs ? (*t.uvs)[2] : btk::core::Vec2d{0, 0};
                        mb.add_triangle(mat, n, {p0, uv0, std::nullopt}, {p1, uv1, std::nullopt}, {p2, uv2, std::nullopt});
                        ++tri_count;
                    }
                }
            }
            if (mb.face_count() > 0) {
                const std::string fname = "Prop_" + sanitize_ident(pname) + ".obj";
                mb.write_obj(out_dir / fname);
                const bool want_shadow = (shadow_mode == "true" || shadow_mode == "deck" ||
                                          (shadow_mode == "auto" && (collision == "floor" || collision == "wood")));
                res.objects.push_back(GeneratedPropObject{
                    pname, fname, {0, 0, 0}, 0.0, groups_for(collision, want_shadow), visible});
                const auto world_tris = btk::core::read_obj_text(mb.to_obj_text());
                if (collision == "floor" || collision == "wood" || collision == "rail" || collision == "railing") {
                    res.support_layers.push_back(SupportLayerInput{
                        pname, prop_sector, collision == "rail" || collision == "railing", world_tris});
                }
                if (want_shadow) {
                    if (auto bb = tris_bbox_local(world_tris); bb.has_value()) {
                        res.shadow_receiver_boxes.push_back(*bb);
                    }
                }
                yyjson_mut_val* po = yyjson_mut_obj(pdoc.get());
                yyjson_mut_obj_add_strcpy(pdoc.get(), po, "name", pname.c_str());
                yyjson_mut_obj_add_strcpy(pdoc.get(), po, "obj", fname.c_str());
                yyjson_mut_obj_add_uint(pdoc.get(), po, "triangles", tri_count);
                yyjson_mut_obj_add_strcpy(pdoc.get(), po, "collision", collision.c_str());
                yyjson_mut_arr_append(parr, po);
            }
            continue;
        }

        // 2. Sculpt parts or external OBJ prop
        btk::core::MeshBuilder mb;
        bool has_mesh = false;
        if (yyjson_val* parts = get_field("parts"); parts && yyjson_is_arr(parts)) {
            mb = btk::kit::build_sculpt_from_spec(parts).mesh();
            has_mesh = mb.face_count() > 0;
        } else if (yyjson_val* ov = get_field("obj"); ov && yyjson_is_str(ov)) {
            const std::filesystem::path src = std::filesystem::path(yyjson_get_str(ov)).is_absolute()
                ? std::filesystem::path(yyjson_get_str(ov))
                : (route_dir / yyjson_get_str(ov));
            for (const auto& t : btk::core::read_obj(src)) {
                const std::string mat = t.material.value_or("Floor_Top_Flat");
                btk::core::Vec3d u{t.points[1].x - t.points[0].x, t.points[1].y - t.points[0].y, t.points[1].z - t.points[0].z};
                btk::core::Vec3d v{t.points[2].x - t.points[0].x, t.points[2].y - t.points[0].y, t.points[2].z - t.points[0].z};
                btk::core::Vec3d n{u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x};
                btk::core::Vec2d uv0 = t.uvs ? (*t.uvs)[0] : btk::core::Vec2d{0, 0};
                btk::core::Vec2d uv1 = t.uvs ? (*t.uvs)[1] : btk::core::Vec2d{0, 0};
                btk::core::Vec2d uv2 = t.uvs ? (*t.uvs)[2] : btk::core::Vec2d{0, 0};
                mb.add_triangle(mat, n, {t.points[0], uv0, std::nullopt}, {t.points[1], uv1, std::nullopt}, {t.points[2], uv2, std::nullopt});
            }
            has_mesh = mb.face_count() > 0;
        }
        if (!has_mesh) continue;

        const std::string fname = "Prop_" + sanitize_ident(pname) + ".obj";
        mb.write_obj(out_dir / fname);
        const auto local_tris = btk::core::read_obj_text(mb.to_obj_text());
        if (collision == "floor" || collision == "wood" || collision == "rail" || collision == "railing") {
            res.support_layers.push_back(SupportLayerInput{
                pname, prop_sector, collision == "rail" || collision == "railing",
                transform_triangles(local_tris, pos, turn)});
        }

        if (shadow_mode == "layered") {
            // Receiver partitioning: base collision object stays intact & invisible;
            // upward receiving faces split into 2.5u Y bands ("Shadow"), and all
            // non-upward / non-receiving faces remain visible in detached views (groups={}).
            res.objects.push_back(GeneratedPropObject{pname, fname, pos, turn, groups_for(collision, false), false});
            std::map<int, std::vector<btk::core::Triangle>> bands;
            std::vector<btk::core::Triangle> non_receiving;
            for (const auto& t : local_tris) {
                const auto& a = t.points[0];
                const auto& b = t.points[1];
                const auto& c = t.points[2];
                const double uy = (b.z - a.z) * (c.x - a.x) - (b.x - a.x) * (c.z - a.z);
                const bool up = (uy > 1e-10);
                const bool mat_ok = !shadow_materials.has_value() ||
                    (t.material.has_value() && shadow_materials->contains(*t.material));
                if (up && mat_ok) {
                    const double min_y = std::min({a.y, b.y, c.y});
                    const int band = static_cast<int>(std::floor(min_y / shadow_rules().vertical_gap));
                    bands[band].push_back(t);
                } else {
                    non_receiving.push_back(t);
                }
            }
            if (bands.empty()) {
                throw std::invalid_argument(pname + ": no upward faces for layered shadows");
            }
            int vidx = 0;
            for (const auto& [_, btris] : bands) {
                for (const auto& split_m : split_shadow_triangles(btris)) {
                    ++vidx;
                    char vbuf[96];
                    std::snprintf(vbuf, sizeof(vbuf), "%s_View%03d", pname.c_str(), vidx);
                    const std::string vfile = "Receiver_" + sanitize_ident(vbuf) + ".obj";
                    split_m.write_obj(out_dir / vfile);
                    res.objects.push_back(GeneratedPropObject{vbuf, vfile, pos, turn, {"Shadow"}, true});
                    const auto wtris = transform_triangles(
                        btk::core::read_obj_text(split_m.to_obj_text()), pos, turn);
                    if (auto bb = tris_bbox_local(wtris); bb.has_value()) {
                        res.shadow_receiver_boxes.push_back(*bb);
                    }
                }
            }
            if (!non_receiving.empty()) {
                auto nr_mesh = mesh_from_tris_local(non_receiving);
                for (const auto& split_m : nr_mesh.split(btk::core::kMaxMeshVertices)) {
                    if (split_m.face_count() == 0) continue;
                    ++vidx;
                    char vbuf[96];
                    std::snprintf(vbuf, sizeof(vbuf), "%s_View%03d", pname.c_str(), vidx);
                    const std::string vfile = "Receiver_" + sanitize_ident(vbuf) + ".obj";
                    split_m.write_obj(out_dir / vfile);
                    res.objects.push_back(GeneratedPropObject{vbuf, vfile, pos, turn, {}, true});
                }
            }
        } else {
            const bool want_shadow = (shadow_mode == "true" || shadow_mode == "deck" ||
                                      (shadow_mode == "auto" && (collision == "floor" || collision == "wood")));
            res.objects.push_back(GeneratedPropObject{
                pname, fname, pos, turn, groups_for(collision, want_shadow), visible});
            if (want_shadow) {
                if (auto bb = tris_bbox_local(transform_triangles(local_tris, pos, turn)); bb.has_value()) {
                    res.shadow_receiver_boxes.push_back(*bb);
                }
            }
        }

        yyjson_mut_val* po = yyjson_mut_obj(pdoc.get());
        yyjson_mut_obj_add_strcpy(pdoc.get(), po, "name", pname.c_str());
        yyjson_mut_obj_add_strcpy(pdoc.get(), po, "obj", fname.c_str());
        yyjson_mut_obj_add_strcpy(pdoc.get(), po, "collision", collision.c_str());
        yyjson_mut_obj_add_uint(pdoc.get(), po, "triangles", mb.face_count());
        yyjson_mut_arr_append(parr, po);
    }

    yyjson_mut_obj_add_val(pdoc.get(), proot, "props", parr);
    if (yyjson_mut_arr_size(parr) > 0) res.props_json = pdoc.dump(true);

    if (!res.anchors.empty()) {
        btk::core::JsonMutDoc adoc;
        yyjson_mut_val* aroot = yyjson_mut_obj(adoc.get());
        yyjson_mut_doc_set_root(adoc.get(), aroot);
        yyjson_mut_obj_add_int(adoc.get(), aroot, "schema_version", 1);
        yyjson_mut_val* aarr = yyjson_mut_arr(adoc.get());
        for (const auto& a : res.anchors) {
            yyjson_mut_val* ao = yyjson_mut_obj(adoc.get());
            yyjson_mut_obj_add_strcpy(adoc.get(), ao, "prop", a.prop.c_str());
            yyjson_mut_obj_add_strcpy(adoc.get(), ao, "source_file", a.source_file.c_str());
            yyjson_mut_obj_add_strcpy(adoc.get(), ao, "node", a.node.c_str());
            yyjson_mut_obj_add_strcpy(adoc.get(), ao, "kind", a.kind.c_str());
            yyjson_mut_obj_add_strcpy(adoc.get(), ao, "source", a.source.c_str());
            yyjson_mut_val* pa = yyjson_mut_arr(adoc.get());
            yyjson_mut_arr_add_real(adoc.get(), pa, a.position.x);
            yyjson_mut_arr_add_real(adoc.get(), pa, a.position.y);
            yyjson_mut_arr_add_real(adoc.get(), pa, a.position.z);
            yyjson_mut_obj_add_val(adoc.get(), ao, "position", pa);
            yyjson_mut_val* fa = yyjson_mut_arr(adoc.get());
            yyjson_mut_arr_add_real(adoc.get(), fa, a.forward.x);
            yyjson_mut_arr_add_real(adoc.get(), fa, a.forward.y);
            yyjson_mut_arr_add_real(adoc.get(), fa, a.forward.z);
            yyjson_mut_obj_add_val(adoc.get(), ao, "forward", fa);
            yyjson_mut_obj_add_real(adoc.get(), ao, "yaw", a.yaw);
            yyjson_mut_arr_append(aarr, ao);
        }
        yyjson_mut_obj_add_val(adoc.get(), aroot, "anchors", aarr);
        res.gltf_anchors_json = adoc.dump(true);
    }
    return res;
}

std::string compile_gameplay_contracts_json(yyjson_val* route_obj, const RouteLayout& layout) {
    btk::core::JsonMutDoc jdoc;
    yyjson_mut_val* root = yyjson_mut_obj(jdoc.get());
    yyjson_mut_doc_set_root(jdoc.get(), root);
    yyjson_mut_obj_add_int(jdoc.get(), root, "schema_version", 1);
    yyjson_mut_val* carr = yyjson_mut_arr(jdoc.get());

    if (route_obj && yyjson_is_obj(route_obj)) {
        if (yyjson_val* gp = yyjson_obj_get(route_obj, "gameplay"); gp && yyjson_is_obj(gp)) {
            if (yyjson_val* contracts = yyjson_obj_get(gp, "contracts"); contracts && yyjson_is_arr(contracts)) {
                std::set<std::string> seen_ids;
                std::size_t i = 0, m = 0;
                yyjson_val* cv = nullptr;
                yyjson_arr_foreach(contracts, i, m, cv) {
                    if (!yyjson_is_obj(cv)) continue;
                    const std::string id(btk::core::json_str(cv, "id").value_or(""));
                    if (id.empty() || !seen_ids.insert(id).second) {
                        throw std::invalid_argument("gameplay contract id missing or duplicated: " + id);
                    }
                    yyjson_mut_val* co = yyjson_val_mut_copy(jdoc.get(), cv);
                    if (yyjson_obj_get(cv, "at")) {
                        yyjson_mut_obj_add_str(jdoc.get(), co, "kind", "passage");
                    } else if (yyjson_obj_get(cv, "event")) {
                        yyjson_mut_obj_add_str(jdoc.get(), co, "kind", "message");
                    } else if (yyjson_obj_get(cv, "action")) {
                        yyjson_mut_obj_add_str(jdoc.get(), co, "kind", "action");
                    } else {
                        throw std::invalid_argument("gameplay contract '" + id + "' must specify at, event, or action");
                    }
                    yyjson_mut_arr_append(carr, co);
                }
            }
        }
    }
    yyjson_mut_obj_add_val(jdoc.get(), root, "contracts", carr);
    yyjson_mut_obj_add_uint(jdoc.get(), root, "sectors", layout.sectors.size());
    return jdoc.dump(true);
}

std::string compile_scenery_placement_json(yyjson_val* route_obj, const RouteLayout& layout) {
    btk::core::JsonMutDoc jdoc;
    yyjson_mut_val* arr = yyjson_mut_arr(jdoc.get());
    yyjson_mut_doc_set_root(jdoc.get(), arr);
    for (std::size_t i = 0; i < layout.pillars.size(); ++i) {
        yyjson_mut_val* o = yyjson_mut_obj(jdoc.get());
        const std::string pid = "pillar/" + std::to_string(i + 1);
        yyjson_mut_obj_add_strcpy(jdoc.get(), o, "id", pid.c_str());
        yyjson_mut_obj_add_str(jdoc.get(), o, "kind", "Pillar");
        yyjson_mut_obj_add_str(jdoc.get(), o, "action", "placed");
        yyjson_mut_val* p = yyjson_mut_arr(jdoc.get());
        yyjson_mut_arr_add_real(jdoc.get(), p, layout.pillars[i].position.x);
        yyjson_mut_arr_add_real(jdoc.get(), p, layout.pillars[i].position.y);
        yyjson_mut_arr_add_real(jdoc.get(), p, layout.pillars[i].position.z);
        yyjson_mut_obj_add_val(jdoc.get(), o, "to", p);
        yyjson_mut_arr_append(arr, o);
    }
    if (route_obj && yyjson_is_obj(route_obj)) {
        if (yyjson_val* sc = yyjson_obj_get(route_obj, "scenery"); sc && yyjson_is_obj(sc)) {
            if (yyjson_val* inst = yyjson_obj_get(sc, "instances"); inst && yyjson_is_arr(inst)) {
                std::size_t i = 0, m = 0;
                yyjson_val* iv = nullptr;
                yyjson_arr_foreach(inst, i, m, iv) {
                    yyjson_mut_val* o = yyjson_mut_obj(jdoc.get());
                    const std::string sid = "scenery/id/" + std::string(btk::core::json_str(iv, "id").value_or("item"));
                    yyjson_mut_obj_add_strcpy(jdoc.get(), o, "id", sid.c_str());
                    yyjson_mut_obj_add_str(jdoc.get(), o, "action", "placed");
                    yyjson_mut_arr_append(arr, o);
                }
            }
        }
    }
    return jdoc.dump(true);
}

std::string compile_spatial_constraints_json(yyjson_val* route_obj, const RouteLayout& layout) {
    btk::core::JsonMutDoc jdoc;
    yyjson_mut_val* root = yyjson_mut_obj(jdoc.get());
    yyjson_mut_doc_set_root(jdoc.get(), root);
    yyjson_mut_obj_add_int(jdoc.get(), root, "schema_version", 1);
    yyjson_mut_obj_add_real(jdoc.get(), root, "margin", 0.5);
    yyjson_mut_val* parr = yyjson_mut_arr(jdoc.get());
    if (route_obj && yyjson_is_obj(route_obj)) {
        if (yyjson_val* ps = yyjson_obj_get(route_obj, "passages"); ps && yyjson_is_arr(ps)) {
            std::size_t i = 0, m = 0;
            yyjson_val* pv = nullptr;
            yyjson_arr_foreach(ps, i, m, pv) {
                yyjson_mut_arr_append(parr, yyjson_val_mut_copy(jdoc.get(), pv));
            }
        }
    }
    yyjson_mut_obj_add_val(jdoc.get(), root, "passages", parr);
    yyjson_mut_obj_add_uint(jdoc.get(), root, "sectors", layout.sectors.size());
    return jdoc.dump(true);
}

std::string compile_source_map_json(const RouteLayout& layout) {
    btk::core::JsonMutDoc jdoc;
    yyjson_mut_val* root = yyjson_mut_obj(jdoc.get());
    yyjson_mut_doc_set_root(jdoc.get(), root);
    yyjson_mut_obj_add_int(jdoc.get(), root, "schema_version", 1);
    yyjson_mut_obj_add_str(jdoc.get(), root, "source", "route.json");
    yyjson_mut_val* ents = yyjson_mut_arr(jdoc.get());
    for (const auto& [name, loc] : layout.named) {
        yyjson_mut_val* eo = yyjson_mut_obj(jdoc.get());
        yyjson_mut_obj_add_strcpy(jdoc.get(), eo, "id", name.c_str());
        yyjson_mut_obj_add_int(jdoc.get(), eo, "sector", loc.sector);
        yyjson_mut_val* end = yyjson_mut_obj(jdoc.get());
        yyjson_mut_val* p = yyjson_mut_arr(jdoc.get());
        yyjson_mut_arr_add_real(jdoc.get(), p, loc.position.x);
        yyjson_mut_arr_add_real(jdoc.get(), p, loc.position.y);
        yyjson_mut_arr_add_real(jdoc.get(), p, loc.position.z);
        yyjson_mut_obj_add_val(jdoc.get(), end, "position", p);
        yyjson_mut_obj_add_val(jdoc.get(), eo, "end", end);
        yyjson_mut_arr_append(ents, eo);
    }
    yyjson_mut_obj_add_val(jdoc.get(), root, "entities", ents);
    return jdoc.dump(true);
}

std::string compile_connections_json(const RouteLayout& layout) {
    btk::core::JsonMutDoc jdoc;
    yyjson_mut_val* root = yyjson_mut_obj(jdoc.get());
    yyjson_mut_doc_set_root(jdoc.get(), root);
    yyjson_mut_obj_add_int(jdoc.get(), root, "schema_version", 1);
    yyjson_mut_val* conns = yyjson_mut_arr(jdoc.get());
    yyjson_mut_val* open_conns = yyjson_mut_arr(jdoc.get());
    for (std::size_t i = 0; i < layout.checkpoints.size(); ++i) {
        yyjson_mut_val* co = yyjson_mut_obj(jdoc.get());
        yyjson_mut_obj_add_str(jdoc.get(), co, "kind", "checkpoint");
        yyjson_mut_obj_add_int(jdoc.get(), co, "from_sector", static_cast<int>(i + 1));
        yyjson_mut_obj_add_int(jdoc.get(), co, "to_sector", static_cast<int>(i + 2));
        yyjson_mut_arr_append(conns, co);
    }
    for (const auto& [name, loc] : layout.named) {
        for (const auto& [pname, port] : loc.ports) {
            yyjson_mut_val* oc = yyjson_mut_obj(jdoc.get());
            yyjson_mut_obj_add_strcpy(jdoc.get(), oc, "platform", name.c_str());
            yyjson_mut_obj_add_strcpy(jdoc.get(), oc, "port", pname.c_str());
            yyjson_mut_obj_add_int(jdoc.get(), oc, "sector", loc.sector);
            yyjson_mut_arr_append(open_conns, oc);
        }
    }
    yyjson_mut_obj_add_val(jdoc.get(), root, "connections", conns);
    yyjson_mut_obj_add_val(jdoc.get(), root, "open_connections", open_conns);
    yyjson_mut_val* plats = yyjson_mut_arr(jdoc.get());
    for (const auto& [name, _] : layout.named) {
        yyjson_mut_arr_add_strcpy(jdoc.get(), plats, name.c_str());
    }
    yyjson_mut_obj_add_val(jdoc.get(), root, "platforms", plats);
    return jdoc.dump(true);
}

std::string compile_resources_json(const RouteLayout& layout, bool native_assets) {
    btk::core::JsonMutDoc jdoc;
    yyjson_mut_val* root = yyjson_mut_obj(jdoc.get());
    yyjson_mut_doc_set_root(jdoc.get(), root);
    yyjson_mut_obj_add_int(jdoc.get(), root, "schema_version", 1);
    yyjson_mut_obj_add_bool(jdoc.get(), root, "native_assets", native_assets);
    yyjson_mut_val* inst = yyjson_mut_arr(jdoc.get());
    for (const auto& el : layout.elements) {
        yyjson_mut_val* o = yyjson_mut_obj(jdoc.get());
        yyjson_mut_obj_add_strcpy(jdoc.get(), o, "kind", el.kind.c_str());
        yyjson_mut_obj_add_int(jdoc.get(), o, "sector", el.sector);
        yyjson_mut_arr_append(inst, o);
    }
    for (const auto& m : layout.modules) {
        yyjson_mut_val* o = yyjson_mut_obj(jdoc.get());
        yyjson_mut_obj_add_strcpy(jdoc.get(), o, "kind", m.kind.c_str());
        yyjson_mut_obj_add_int(jdoc.get(), o, "sector", m.sector);
        yyjson_mut_arr_append(inst, o);
    }
    yyjson_mut_obj_add_val(jdoc.get(), root, "instances", inst);
    return jdoc.dump(true);
}

std::vector<SupportLayerInput> collect_support_layers(
    const RouteLayout& layout,
    const std::filesystem::path& out_dir,
    const std::optional<std::filesystem::path>& elements_dir,
    const std::vector<GeneratedPropObject>& extra_objects) {
    std::vector<SupportLayerInput> out;

    auto resolve_mesh = [&](const std::string& filename) -> std::optional<std::filesystem::path> {
        if (filename.empty()) return std::nullopt;
        std::filesystem::path cand = out_dir / filename;
        if (std::filesystem::exists(cand)) return cand;
        if (elements_dir.has_value()) {
            cand = *elements_dir / filename;
            if (std::filesystem::exists(cand)) return cand;
        }
        cand = out_dir / "elements" / filename;
        if (std::filesystem::exists(cand)) return cand;
        return std::nullopt;
    };

    std::map<std::string, std::vector<btk::core::Triangle>> mesh_cache;
    auto load_tris = [&](const std::string& filename) -> const std::vector<btk::core::Triangle>& {
        auto it = mesh_cache.find(filename);
        if (it != mesh_cache.end()) return it->second;
        std::vector<btk::core::Triangle> loaded;
        if (auto p = resolve_mesh(filename); p.has_value()) {
            loaded = btk::core::read_obj(*p);
        }
        return mesh_cache.emplace(filename, std::move(loaded)).first->second;
    };

    // 1. Sector floors and rails
    for (std::size_t si = 0; si < layout.sectors.size(); ++si) {
        const auto& sec = layout.sectors[si];
        const int sector_num = static_cast<int>(si + 1);
        std::vector<btk::core::Triangle> floor_tris;
        for (const auto& grid : sec.grids) {
            btk::core::MeshBuilder gm;
            grid.build(gm);
            if (gm.face_count() > 0) {
                auto gt = btk::core::read_obj_text(gm.to_obj_text());
                floor_tris.insert(floor_tris.end(), gt.begin(), gt.end());
            }
        }
        if (sec.extras_mesh.face_count() > 0) {
            auto et = btk::core::read_obj_text(sec.extras_mesh.to_obj_text());
            floor_tris.insert(floor_tris.end(), et.begin(), et.end());
        }
        if (!floor_tris.empty()) {
            out.push_back(SupportLayerInput{
                "Sector" + std::to_string(sector_num) + "_Floors",
                sector_num,
                false,
                std::move(floor_tris)});
        }
        btk::core::MeshBuilder rm = sec.rails.build_mesh();
        if (rm.face_count() > 0) {
            auto rail_tris = btk::core::read_obj_text(rm.to_obj_text());
            if (!rail_tris.empty()) {
                out.push_back(SupportLayerInput{
                    "Sector" + std::to_string(sector_num) + "_Rails",
                    sector_num,
                    true,
                    std::move(rail_tris)});
            }
        }
    }

    // 2. Floor_Start and Floor_Checkpoint pads
    auto add_pad = [&](const std::string& owner,
                       const std::string& kind_obj,
                       const std::string& standin,
                       int sector_num,
                       btk::core::Vec3d pos,
                       double turn) {
        if (auto p = resolve_mesh(kind_obj); p.has_value()) {
            auto wtris = transform_triangles(load_tris(kind_obj), pos, turn);
            if (!wtris.empty()) {
                out.push_back(SupportLayerInput{owner, sector_num, false, std::move(wtris)});
            }
        } else if (auto ps = resolve_mesh(standin); ps.has_value()) {
            auto wtris = transform_triangles(load_tris(standin), pos, 0.0);
            if (!wtris.empty()) {
                out.push_back(SupportLayerInput{owner, sector_num, false, std::move(wtris)});
            }
        }
    };
    add_pad(
        "Floor_Start",
        "Floor_Start.obj",
        "start_pad.obj",
        1,
        {layout.start.first, layout.marker_y, layout.start.second},
        btk::core::turn_of(layout.heading));
    for (std::size_t ci = 0; ci < layout.checkpoints.size(); ++ci) {
        const auto& cp = layout.checkpoints[ci];
        add_pad(
            "Floor_Checkpoint_" + std::to_string(ci + 1),
            "Floor_Checkpoint.obj",
            "checkpoint_pad.obj",
            static_cast<int>(ci + 2),
            cp.position,
            btk::core::turn_of(cp.heading));
    }

    // 3. module_floors (resource parts carrying Phys_Floors or Phys_FloorRails)
    struct ModulePartSpec {
        std::string part_name;
        bool is_rail = false;
    };
    std::map<std::string, std::vector<ModulePartSpec>> module_parts;
    if (auto txt = btk::core::load_asset_text("data/resource_catalog.json"); txt.has_value()) {
        try {
            auto doc = btk::core::JsonDoc::parse(*txt);
            yyjson_val* resources = yyjson_obj_get(doc.root(), "resources");
            if (resources && yyjson_is_obj(resources)) {
                std::size_t ri = 0, rm = 0;
                yyjson_val *rk = nullptr, *rv = nullptr;
                yyjson_obj_foreach(resources, ri, rm, rk, rv) {
                    yyjson_val* pl = yyjson_obj_get(rv, "placement");
                    auto mkind = btk::core::json_str(pl, "module_floor");
                    if (!mkind) mkind = btk::core::json_str(pl, "module");
                    if (!mkind) continue;
                    yyjson_val* parts = yyjson_obj_get(rv, "parts");
                    if (!parts || !yyjson_is_arr(parts)) continue;
                    std::size_t pi = 0, pm = 0;
                    yyjson_val* part = nullptr;
                    yyjson_arr_foreach(parts, pi, pm, part) {
                        if (btk::core::json_str(part, "role") == "placement_marker") continue;
                        bool has_floor = false;
                        bool has_rail = false;
                        if (yyjson_val* gs = yyjson_obj_get(part, "groups"); gs && yyjson_is_arr(gs)) {
                            std::size_t gi = 0, gm = 0;
                            yyjson_val* g = nullptr;
                            yyjson_arr_foreach(gs, gi, gm, g) {
                                if (!yyjson_is_str(g)) continue;
                                const std::string_view gv(yyjson_get_str(g), yyjson_get_len(g));
                                if (gv == "Phys_Floors") has_floor = true;
                                else if (gv == "Phys_FloorRails") has_rail = true;
                            }
                        }
                        if (has_floor || has_rail) {
                            if (auto pnm = btk::core::json_str(part, "name"); pnm.has_value()) {
                                module_parts[std::string(*mkind)].push_back(
                                    ModulePartSpec{std::string(*pnm), has_rail && !has_floor});
                            }
                        }
                    }
                }
            }
        } catch (...) {
        }
    }
    for (const auto& mf : layout.module_floors) {
        auto it = module_parts.find(mf.kind);
        if (it == module_parts.end()) continue;
        for (const auto& spec : it->second) {
            const auto& local_tris = load_tris(spec.part_name + ".obj");
            if (local_tris.empty()) continue;
            auto wtris = transform_triangles(local_tris, mf.position, mf.turn);
            if (!wtris.empty()) {
                out.push_back(SupportLayerInput{
                    mf.kind + ":" + spec.part_name, mf.sector, spec.is_rail, std::move(wtris)});
            }
        }
    }

    // 4. Extra objects (Prop_* and Phys_Elevator_*)
    std::set<std::string> seen_elevators;
    for (const auto& obj : extra_objects) {
        bool is_floor = false;
        bool is_rail = false;
        bool is_elev = obj.name.rfind("Phys_Elevator_", 0) == 0;
        for (const auto& g : obj.groups) {
            if (g == "Phys_Floors") is_floor = true;
            else if (g == "Phys_FloorRails") is_rail = true;
            else if (g.rfind("Phys_Elevator_", 0) == 0) is_elev = true;
        }
        if (!is_floor && !is_rail && !is_elev) continue;
        const auto& local_tris = load_tris(obj.mesh_file);
        if (local_tris.empty()) continue;
        auto wtris = transform_triangles(local_tris, obj.position, obj.turn);
        if (!wtris.empty()) {
            out.push_back(SupportLayerInput{obj.name, 1, is_rail && !is_floor, std::move(wtris)});
        }
        if (is_elev) {
            seen_elevators.insert(obj.name);
        }
    }

    // 5. Dynamic elevator platforms from layout.elevators (Phys_Elevator_*)
    for (const auto& ep : layout.elevators) {
        if (seen_elevators.contains(ep.platform_name)) continue;
        const auto& local_tris = load_tris(ep.mesh_file);
        if (local_tris.empty()) continue;
        auto wtris = transform_triangles(local_tris, ep.rest_position, ep.yaw);
        if (!wtris.empty()) {
            out.push_back(SupportLayerInput{
                ep.platform_name, ep.sector.value_or(1), false, std::move(wtris)});
        }
    }

    return out;
}

} // namespace btk::route
