#include "btk/route/schema.hpp"

#include "btk/core/embedded_assets.hpp"
#include "btk/core/json_util.hpp"
#include "btk/route/specs.hpp"

#include <algorithm>
#include <set>
#include <vector>

namespace btk::route {

std::string build_route_schema_json(bool pretty) {
    const auto& catalog = PieceCatalog::instance();
    const auto kinds = catalog.all_kinds();

    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_str(doc.get(), root, "$schema", "https://json-schema.org/draft/2020-12/schema");
    yyjson_mut_obj_add_str(doc.get(), root, "$id", "https://github.com/doyaGu/BallanceToolkit/route.schema.json");
    yyjson_mut_obj_add_str(doc.get(), root, "title", "Ballance route");
    yyjson_mut_obj_add_str(doc.get(), root, "type", "object");

    yyjson_mut_val* req = yyjson_mut_arr(doc.get());
    yyjson_mut_arr_add_str(doc.get(), req, "start");
    yyjson_mut_arr_add_str(doc.get(), req, "sectors");
    yyjson_mut_obj_add_val(doc.get(), root, "required", req);

    yyjson_mut_val* props = yyjson_mut_obj(doc.get());
    {
        yyjson_mut_val* s = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_str(doc.get(), s, "type", "string");
        yyjson_mut_obj_add_val(doc.get(), props, "$schema", s);
    }
    {
        yyjson_mut_val* sv = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_int(doc.get(), sv, "const", 1);
        yyjson_mut_obj_add_val(doc.get(), props, "schema_version", sv);
    }
    for (const char* k : {"name", "description"}) {
        yyjson_mut_val* o = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_str(doc.get(), o, "type", "string");
        yyjson_mut_obj_add_val(doc.get(), props, k, o);
    }
    for (const char* k : {"placements", "mechanisms", "passages", "death_zones", "scenery",
                          "props", "prop_defs", "materials", "progression", "surface_checks",
                          "scripts", "gameplay", "definitions", "sector_names"}) {
        yyjson_mut_obj_add_val(doc.get(), props, k, yyjson_mut_obj(doc.get()));
    }
    {
        yyjson_mut_val* st = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_str(doc.get(), st, "type", "object");
        yyjson_mut_val* sreq = yyjson_mut_arr(doc.get());
        yyjson_mut_arr_add_str(doc.get(), sreq, "x");
        yyjson_mut_arr_add_str(doc.get(), sreq, "z");
        yyjson_mut_obj_add_val(doc.get(), st, "required", sreq);
        yyjson_mut_val* sp = yyjson_mut_obj(doc.get());
        for (const char* axis : {"x", "y", "z"}) {
            yyjson_mut_val* ao = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_str(doc.get(), ao, "type", "number");
            yyjson_mut_obj_add_val(doc.get(), sp, axis, ao);
        }
        yyjson_mut_val* ho = yyjson_mut_obj(doc.get());
        yyjson_mut_val* he = yyjson_mut_arr(doc.get());
        for (const char* h : {"+x", "-x", "+z", "-z"}) yyjson_mut_arr_add_str(doc.get(), he, h);
        yyjson_mut_obj_add_val(doc.get(), ho, "enum", he);
        yyjson_mut_obj_add_val(doc.get(), sp, "heading", ho);
        yyjson_mut_obj_add_val(doc.get(), st, "properties", sp);
        yyjson_mut_obj_add_val(doc.get(), props, "start", st);
    }
    {
        yyjson_mut_val* sec = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_str(doc.get(), sec, "type", "array");
        yyjson_mut_obj_add_int(doc.get(), sec, "minItems", 1);
        yyjson_mut_val* items = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_str(doc.get(), items, "type", "array");
        yyjson_mut_val* pitem = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_str(doc.get(), pitem, "$ref", "#/$defs/piece");
        yyjson_mut_obj_add_val(doc.get(), items, "items", pitem);
        yyjson_mut_obj_add_val(doc.get(), sec, "items", items);
        yyjson_mut_obj_add_val(doc.get(), props, "sectors", sec);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "properties", props);

    yyjson_mut_val* defs = yyjson_mut_obj(doc.get());
    {
        yyjson_mut_val* piece = yyjson_mut_obj(doc.get());
        yyjson_mut_val* anyof = yyjson_mut_arr(doc.get());
        for (const auto& k : kinds) {
            yyjson_mut_val* r = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_strcpy(doc.get(), r, "$ref", ("#/$defs/piece_" + k).c_str());
            yyjson_mut_arr_append(anyof, r);
        }
        for (const char* extra : {"#/$defs/use", "#/$defs/resource"}) {
            yyjson_mut_val* r = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_str(doc.get(), r, "$ref", extra);
            yyjson_mut_arr_append(anyof, r);
        }
        yyjson_mut_obj_add_val(doc.get(), piece, "anyOf", anyof);
        yyjson_mut_obj_add_val(doc.get(), defs, "piece", piece);
    }
    {
        yyjson_mut_val* use = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_str(doc.get(), use, "title", "use");
        yyjson_mut_obj_add_str(doc.get(), use, "type", "object");
        yyjson_mut_obj_add_bool(doc.get(), use, "additionalProperties", false);
        yyjson_mut_val* ureq = yyjson_mut_arr(doc.get());
        yyjson_mut_arr_add_str(doc.get(), ureq, "use");
        yyjson_mut_obj_add_val(doc.get(), use, "required", ureq);
        yyjson_mut_val* uprops = yyjson_mut_obj(doc.get());
        for (const auto& [k, t] : std::vector<std::pair<const char*, const char*>>{
                {"use", "string"}, {"with", "object"}, {"repeat", "integer"},
                {"mirror", "boolean"}, {"id", "string"}}) {
            yyjson_mut_val* o = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_str(doc.get(), o, "type", t);
            yyjson_mut_obj_add_val(doc.get(), uprops, k, o);
        }
        yyjson_mut_obj_add_val(doc.get(), use, "properties", uprops);
        yyjson_mut_obj_add_val(doc.get(), defs, "use", use);
    }

    auto add_common_fields = [&](yyjson_mut_val* pprops) {
        for (const char* cf : {"id", "name", "deck", "branches", "elements"}) {
            if (!yyjson_mut_obj_get(pprops, cf)) {
                yyjson_mut_obj_add_val(doc.get(), pprops, cf, yyjson_mut_obj(doc.get()));
            }
        }
    };

    // resource piece from embedded data/resource_catalog.json
    {
        std::vector<std::string> res_names;
        std::set<std::string> res_params;
        if (auto txt = btk::core::load_asset_text("data/resource_catalog.json"); txt.has_value()) {
            try {
                auto rdoc = btk::core::JsonDoc::parse(*txt);
                yyjson_val* rroot = rdoc.root();
                yyjson_val* entries = yyjson_obj_get(rroot, "resources");
                if (!entries || !yyjson_is_obj(entries)) entries = rroot;
                if (entries && yyjson_is_obj(entries)) {
                    std::size_t ri, rm;
                    yyjson_val *rk, *rv;
                    yyjson_obj_foreach(entries, ri, rm, rk, rv) {
                        if (!yyjson_is_obj(rv)) continue;
                        yyjson_val* pl = yyjson_obj_get(rv, "placement");
                        if (!pl || !yyjson_is_obj(pl)) continue;
                        if (!yyjson_obj_get(pl, "route") && !yyjson_obj_get(pl, "module")) continue;
                        res_names.emplace_back(yyjson_get_str(rk), yyjson_get_len(rk));
                        if (yyjson_val* pa = yyjson_obj_get(pl, "parameters"); pa && yyjson_is_arr(pa)) {
                            std::size_t pi, pm;
                            yyjson_val* pv;
                            yyjson_arr_foreach(pa, pi, pm, pv) {
                                if (yyjson_is_str(pv)) res_params.emplace(yyjson_get_str(pv), yyjson_get_len(pv));
                            }
                        }
                    }
                }
            } catch (...) {
            }
        }
        std::sort(res_names.begin(), res_names.end());
        yyjson_mut_val* rp = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_str(doc.get(), rp, "title", "resource");
        yyjson_mut_obj_add_str(doc.get(), rp, "type", "object");
        yyjson_mut_val* rreq = yyjson_mut_arr(doc.get());
        yyjson_mut_arr_add_str(doc.get(), rreq, "resource");
        yyjson_mut_obj_add_val(doc.get(), rp, "required", rreq);
        yyjson_mut_val* rprops = yyjson_mut_obj(doc.get());
        yyjson_mut_val* renum_obj = yyjson_mut_obj(doc.get());
        yyjson_mut_val* renum = yyjson_mut_arr(doc.get());
        for (const auto& rn : res_names) yyjson_mut_arr_add_strcpy(doc.get(), renum, rn.c_str());
        yyjson_mut_obj_add_val(doc.get(), renum_obj, "enum", renum);
        yyjson_mut_obj_add_val(doc.get(), rprops, "resource", renum_obj);
        for (const auto& param : res_params) {
            yyjson_mut_obj_add(rprops, yyjson_mut_strcpy(doc.get(), param.c_str()), yyjson_mut_obj(doc.get()));
        }
        add_common_fields(rprops);
        yyjson_mut_obj_add_val(doc.get(), rp, "properties", rprops);
        yyjson_mut_obj_add_val(doc.get(), defs, "resource", rp);
    }

    for (const auto& k : kinds) {
        const auto& spec = catalog.require(k);
        yyjson_mut_val* po = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), po, "title", k.c_str());
        yyjson_mut_obj_add_str(doc.get(), po, "type", "object");
        yyjson_mut_val* preq = yyjson_mut_arr(doc.get());
        yyjson_mut_arr_add_strcpy(doc.get(), preq, k.c_str());
        yyjson_mut_obj_add_val(doc.get(), po, "required", preq);
        yyjson_mut_val* pprops = yyjson_mut_obj(doc.get());
        yyjson_mut_val* desc = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_strcpy(doc.get(), desc, "description", (k + " (" + spec.category + " piece)").c_str());
        yyjson_mut_obj_add(pprops, yyjson_mut_strcpy(doc.get(), k.c_str()), desc);
        for (const auto& ef : spec.editable_fields) {
            if (ef != k) {
                yyjson_mut_obj_add(pprops, yyjson_mut_strcpy(doc.get(), ef.c_str()), yyjson_mut_obj(doc.get()));
            }
        }
        add_common_fields(pprops);
        yyjson_mut_obj_add_val(doc.get(), po, "properties", pprops);
        yyjson_mut_obj_add(defs, yyjson_mut_strcpy(doc.get(), ("piece_" + k).c_str()), po);
    }

    yyjson_mut_obj_add_val(doc.get(), root, "$defs", defs);
    return doc.dump(pretty);
}

} // namespace btk::route
