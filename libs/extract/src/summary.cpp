#include "btk/extract/summary.hpp"

#include "btk/core/json_util.hpp"
#include "btk/game/catalog.hpp"

#include <algorithm>
#include <cctype>
#include <iomanip>
#include <set>
#include <sstream>

namespace btk::extract {

namespace {

std::string to_lower(std::string_view s) {
    std::string out(s);
    for (char& c : out) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return out;
}

std::optional<int> parse_sector_number(std::string_view g) {
    constexpr std::string_view kPfx = "Sector_";
    if (!g.starts_with(kPfx) || g.size() <= kPfx.size()) return std::nullopt;
    std::string_view rest = g.substr(kPfx.size());
    for (char c : rest) {
        if (!std::isdigit(static_cast<unsigned char>(c))) return std::nullopt;
    }
    try { return std::stoi(std::string(rest)); } catch (...) { return std::nullopt; }
}

std::string plural(int n, const char* noun) {
    return std::to_string(n) + " " + noun + (n == 1 ? "" : "s");
}

std::string strip_slot_quotes(std::string_view raw) {
    while (!raw.empty() && std::isspace(static_cast<unsigned char>(raw.front()))) raw.remove_prefix(1);
    while (!raw.empty() && std::isspace(static_cast<unsigned char>(raw.back()))) raw.remove_suffix(1);
    if (raw.size() >= 2 && raw.front() == '"' && raw.back() == '"') {
        raw.remove_prefix(1);
        raw.remove_suffix(1);
    }
    return std::string(raw);
}

} // namespace

std::vector<TextureInfo> level_textures(
    const std::filesystem::path& path,
    const btk::core::Nmo& nmo,
    const std::optional<std::filesystem::path>& game) {
    std::optional<std::set<std::string>> available;
    if (game.has_value() && std::filesystem::is_directory(*game / "Textures")) {
        available.emplace();
        std::error_code ec;
        for (const auto& entry : std::filesystem::directory_iterator(*game / "Textures", ec)) {
            available->insert(to_lower(entry.path().filename().string()));
        }
    }

    // Fast in-process path via LibNmoBridge (avoids 1 + N subprocess spawns for external textures)
    if (auto bridge = nmo.native_bridge()) {
        std::vector<TextureInfo> out;
        auto tex_docs = nmo.objects(path, "CKTexture");
        out.reserve(tex_docs.size());
        for (const auto& doc : tex_docs) {
            yyjson_val* root = doc.root();
            if (!root || !yyjson_is_obj(root)) continue;
            TextureInfo ti;
            ti.id = static_cast<uint32_t>(btk::core::json_int(root, "id").value_or(0));
            ti.name = std::string(btk::core::json_str(root, "name").value_or(""));

            std::string save_opts;
            int bitmap_kind = 0;
            bool has_slot_fn = false;
            bool has_pixel_slots = false;
            std::optional<std::string> first_slot;

            if (yyjson_val* fields = yyjson_obj_get(root, "fields"); fields && yyjson_is_arr(fields)) {
                std::size_t fi = 0, fm = 0;
                yyjson_val* f = nullptr;
                yyjson_arr_foreach(fields, fi, fm, f) {
                    auto fname = btk::core::json_str(f, "name").value_or("");
                    yyjson_val* fv = yyjson_obj_get(f, "value");
                    if (fname == "reader_width" && fv && yyjson_is_int(fv)) {
                        ti.width = static_cast<int>(yyjson_get_sint(fv));
                    } else if (fname == "reader_height" && fv && yyjson_is_int(fv)) {
                        ti.height = static_cast<int>(yyjson_get_sint(fv));
                    } else if (fname == "bitmap_kind" && fv && yyjson_is_int(fv)) {
                        bitmap_kind = static_cast<int>(yyjson_get_sint(fv));
                    } else if (fname == "save_options" && fv && yyjson_is_str(fv)) {
                        save_opts.assign(yyjson_get_str(fv), yyjson_get_len(fv));
                    } else if (fname == "has_slot_filenames" && fv && yyjson_is_bool(fv)) {
                        has_slot_fn = yyjson_get_bool(fv);
                    } else if ((fname == "reader_slots" || fname == "raw_slots" || fname == "bitmap2_slots") && fv) {
                        if (yyjson_is_str(fv)) {
                            std::string_view sv(yyjson_get_str(fv), yyjson_get_len(fv));
                            if (!sv.empty() && sv != "null") has_pixel_slots = true;
                        } else if (!yyjson_is_null(fv)) {
                            has_pixel_slots = true;
                        }
                    } else if (fname == "slot_filenames") {
                        yyjson_val* items = yyjson_obj_get(f, "items");
                        if (items && yyjson_is_arr(items)) {
                            std::size_t si = 0, sm = 0;
                            yyjson_val* sv = nullptr;
                            yyjson_arr_foreach(items, si, sm, sv) {
                                if (yyjson_is_str(sv)) {
                                    std::string s = strip_slot_quotes({yyjson_get_str(sv), yyjson_get_len(sv)});
                                    if (!s.empty()) {
                                        first_slot = std::move(s);
                                        break;
                                    }
                                }
                            }
                        }
                    }
                }
            }

            const bool explicit_ext = save_opts.find("EXTERNAL") != std::string::npos;
            const bool explicit_emb = save_opts.find("RAWDATA") != std::string::npos ||
                                      save_opts.find("IMAGEFORMAT") != std::string::npos ||
                                      save_opts.find("INCLUDEORIGINALFILE") != std::string::npos;
            ti.embedded = !explicit_ext && (explicit_emb || has_pixel_slots || bitmap_kind != 0 ||
                                            ti.width > 0 || ti.height > 0 || (!has_slot_fn && !first_slot.has_value()));
            if (!ti.embedded && first_slot.has_value()) {
                ti.file = std::move(first_slot);
                if (available.has_value()) {
                    std::string norm = *ti.file;
                    std::replace(norm.begin(), norm.end(), '\\', '/');
                    auto base = std::filesystem::path(norm).filename().string();
                    ti.in_game = available->count(to_lower(base)) > 0;
                }
            }
            out.push_back(std::move(ti));
        }
        return out;
    }

    auto doc = nmo.run_json({"texture", "list", path.string()});
    yyjson_val* data = yyjson_obj_get(doc.root(), "data");
    yyjson_val* arr = data ? yyjson_obj_get(data, "textures") : nullptr;
    std::vector<TextureInfo> out;
    if (!arr || !yyjson_is_arr(arr)) return out;

    std::size_t idx = 0, max = 0;
    yyjson_val* item = nullptr;
    yyjson_arr_foreach(arr, idx, max, item) {
        TextureInfo ti;
        ti.id = static_cast<uint32_t>(btk::core::json_int(item, "id").value_or(0));
        ti.name = std::string(btk::core::json_str(item, "name").value_or(""));
        ti.embedded = !btk::core::json_bool(item, "is_external").value_or(false);
        ti.width = static_cast<int>(btk::core::json_int(item, "width").value_or(0));
        ti.height = static_cast<int>(btk::core::json_int(item, "height").value_or(0));
        if (!ti.embedded && ti.id != 0) {
            try {
                auto show = nmo.run_json({"texture", "show", std::to_string(ti.id), path.string()});
                yyjson_val* sd = yyjson_obj_get(show.root(), "data");
                yyjson_val* slots = sd ? yyjson_obj_get(sd, "slot_filenames") : nullptr;
                if (slots && yyjson_is_arr(slots)) {
                    std::size_t si = 0, sm = 0;
                    yyjson_val* sv = nullptr;
                    yyjson_arr_foreach(slots, si, sm, sv) {
                        if (yyjson_is_str(sv) && yyjson_get_len(sv) > 0) {
                            ti.file = std::string(yyjson_get_str(sv), yyjson_get_len(sv));
                            break;
                        }
                    }
                }
                if (available.has_value() && ti.file.has_value()) {
                    std::string norm = *ti.file;
                    std::replace(norm.begin(), norm.end(), '\\', '/');
                    auto base = std::filesystem::path(norm).filename().string();
                    ti.in_game = available->count(to_lower(base)) > 0;
                }
            } catch (...) {
            }
        }
        out.push_back(std::move(ti));
    }
    return out;
}

LevelSummary summarize_level(
    const std::filesystem::path& path,
    const btk::core::Nmo& nmo,
    const std::optional<std::filesystem::path>& game) {
    LevelSummary out;
    out.file = path.string();
    std::error_code ec;
    out.size_bytes = static_cast<std::size_t>(std::filesystem::file_size(path, ec));

    const auto groups = nmo.groups(path);
    out.groups = groups.size();

    std::map<std::string, std::vector<std::string>> member_groups;
    for (const auto& [gname, members] : groups) {
        for (const auto& m : members) {
            member_groups[m.name].push_back(gname);
        }
    }

    const std::vector<std::string> empty_groups;
    auto count_kinds = [&](const std::vector<std::string>& names) {
        std::map<std::string, int> counts;
        for (const auto& n : names) {
            auto git = member_groups.find(n);
            const auto& m_groups = (git != member_groups.end()) ? git->second : empty_groups;
            if (auto mech = btk::game::mechanism_of(n, m_groups); mech.has_value()) {
                counts[mech->name]++;
            }
        }
        return counts;
    };

    std::vector<std::pair<int, std::string>> sector_groups;
    for (const auto& [gname, _] : groups) {
        if (auto sn = parse_sector_number(gname); sn.has_value()) {
            sector_groups.emplace_back(*sn, gname);
        }
    }
    std::sort(sector_groups.begin(), sector_groups.end());

    std::set<std::string> in_sectors;
    for (const auto& [sn, gname] : sector_groups) {
        SectorSummary ss;
        ss.sector = sn;
        const auto& mems = groups.at(gname);
        ss.objects = mems.size();
        std::vector<std::string> names;
        names.reserve(mems.size());
        for (const auto& m : mems) {
            names.push_back(m.name);
            in_sectors.insert(m.name);
        }
        ss.holds = count_kinds(names);
        out.sectors.push_back(std::move(ss));
    }

    auto group_size = [&](const std::string& g) -> int {
        auto it = groups.find(g);
        return it == groups.end() ? 0 : static_cast<int>(it->second.size());
    };
    out.markers["start"] = group_size("PS_Levelstart");
    out.markers["checkpoints"] = group_size("PC_Checkpoints");
    out.markers["reset_points"] = group_size("PR_Resetpoints");
    out.markers["balloon"] = group_size("PE_Levelende");

    out.physics["floors"] = group_size("Phys_Floors");
    out.physics["rails"] = group_size("Phys_FloorRails");
    out.physics["stoppers"] = group_size("Phys_FloorStopper");

    std::vector<std::string> every_element;
    for (const auto& [mname, mgroups] : member_groups) {
        if (btk::game::mechanism_of(mname, mgroups).has_value()) {
            every_element.push_back(mname);
        }
    }
    out.elements = count_kinds(every_element);

    const auto texs = level_textures(path, nmo, game);
    out.texture_count = static_cast<int>(texs.size());
    for (const auto& t : texs) {
        if (t.embedded) ++out.texture_embedded;
        if (t.in_game.has_value() && !*t.in_game && t.file.has_value()) {
            out.missing_in_game.push_back(*t.file);
        }
    }

    if (auto bridge = nmo.native_bridge()) {
        try {
            out.objects = static_cast<int>(bridge->file_info(path).object_count);
        } catch (...) {
            out.objects = static_cast<int>(nmo.object_list(path).size());
        }
    } else {
        try {
            auto info = nmo.run_json({"file", "info", path.string()});
            yyjson_val* data = yyjson_obj_get(info.root(), "data");
            out.objects = static_cast<int>(btk::core::json_int(data, "object_count").value_or(0));
        } catch (...) {
            out.objects = static_cast<int>(nmo.object_list(path).size());
        }
    }

    // Standard problems matching ballance.extract.summary.level_summary
    const int scount = static_cast<int>(out.sectors.size());
    bool seq_ok = true;
    for (int i = 0; i < scount; ++i) {
        if (out.sectors[static_cast<std::size_t>(i)].sector != i + 1) { seq_ok = false; break; }
    }
    if (!seq_ok) {
        out.problems.push_back("sector groups are not numbered 1.." + std::to_string(scount));
    }
    if (out.markers["start"] != 1) {
        out.problems.push_back(std::to_string(out.markers["start"]) + " starts (PS_Levelstart holds one)");
    }
    if (out.markers["balloon"] != 1) {
        out.problems.push_back(std::to_string(out.markers["balloon"]) + " balloons (PE_Levelende holds one)");
    }
    if (scount > 0 && out.markers["checkpoints"] != scount - 1) {
        out.problems.push_back(
            std::to_string(out.markers["checkpoints"]) + " checkpoints for " +
            std::to_string(scount) + " sectors (one between each two)");
    }
    if (scount > 0 && out.markers["reset_points"] != scount) {
        out.problems.push_back(
            std::to_string(out.markers["reset_points"]) + " reset points for " +
            std::to_string(scount) + " sectors (one each)");
    }
    std::vector<std::string> loose;
    for (const auto& n : every_element) {
        if (n.rfind("P_", 0) == 0 && !in_sectors.count(n)) loose.push_back(n);
    }
    std::sort(loose.begin(), loose.end());
    if (!loose.empty()) {
        std::ostringstream oss;
        oss << loose.size() << " elements in no sector, so the game never brings them in: ";
        for (std::size_t i = 0; i < std::min<std::size_t>(8, loose.size()); ++i) {
            if (i > 0) oss << ", ";
            oss << loose[i];
        }
        if (loose.size() > 8) oss << " ...";
        out.problems.push_back(oss.str());
    }
    if (!out.missing_in_game.empty()) {
        std::ostringstream oss;
        oss << out.missing_in_game.size() << " textures name files the game lacks, so they show blank: ";
        for (std::size_t i = 0; i < std::min<std::size_t>(8, out.missing_in_game.size()); ++i) {
            if (i > 0) oss << ", ";
            oss << out.missing_in_game[i];
        }
        if (out.missing_in_game.size() > 8) oss << " ...";
        out.problems.push_back(oss.str());
    }

    return out;
}

std::string LevelSummary::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "file", file.c_str());
    yyjson_mut_obj_add_uint(doc.get(), root, "size_bytes", size_bytes);
    yyjson_mut_obj_add_int(doc.get(), root, "objects", objects);
    yyjson_mut_obj_add_uint(doc.get(), root, "groups", groups);

    yyjson_mut_val* sarr = yyjson_mut_arr(doc.get());
    for (const auto& s : sectors) {
        yyjson_mut_val* so = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_int(doc.get(), so, "sector", s.sector);
        yyjson_mut_obj_add_uint(doc.get(), so, "objects", s.objects);
        yyjson_mut_val* ho = yyjson_mut_obj(doc.get());
        std::vector<std::pair<std::string, int>> hsorted(s.holds.begin(), s.holds.end());
        std::sort(hsorted.begin(), hsorted.end(), [](const auto& a, const auto& b) {
            if (a.second != b.second) return a.second > b.second;
            return a.first < b.first;
        });
        for (const auto& [k, v] : hsorted) {
            yyjson_mut_obj_add(ho, yyjson_mut_strcpy(doc.get(), k.c_str()), yyjson_mut_int(doc.get(), v));
        }
        yyjson_mut_obj_add_val(doc.get(), so, "holds", ho);
        yyjson_mut_arr_append(sarr, so);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "sectors", sarr);

    auto add_map = [&](const char* key, const std::map<std::string, int>& mp, bool sort_desc = false) {
        yyjson_mut_val* o = yyjson_mut_obj(doc.get());
        if (sort_desc) {
            std::vector<std::pair<std::string, int>> vs(mp.begin(), mp.end());
            std::sort(vs.begin(), vs.end(), [](const auto& a, const auto& b) {
                if (a.second != b.second) return a.second > b.second;
                return a.first < b.first;
            });
            for (const auto& [k, v] : vs) {
                yyjson_mut_obj_add(o, yyjson_mut_strcpy(doc.get(), k.c_str()), yyjson_mut_int(doc.get(), v));
            }
        } else {
            for (const auto& [k, v] : mp) {
                yyjson_mut_obj_add(o, yyjson_mut_strcpy(doc.get(), k.c_str()), yyjson_mut_int(doc.get(), v));
            }
        }
        yyjson_mut_obj_add_val(doc.get(), root, key, o);
    };
    add_map("markers", markers);
    add_map("elements", elements, true);
    add_map("physics", physics);

    yyjson_mut_val* to = yyjson_mut_obj(doc.get());
    yyjson_mut_obj_add_int(doc.get(), to, "count", texture_count);
    yyjson_mut_obj_add_int(doc.get(), to, "embedded", texture_embedded);
    yyjson_mut_val* ma = yyjson_mut_arr(doc.get());
    for (const auto& m : missing_in_game) yyjson_mut_arr_add_strcpy(doc.get(), ma, m.c_str());
    yyjson_mut_obj_add_val(doc.get(), to, "missing_in_game", ma);
    yyjson_mut_obj_add_val(doc.get(), root, "textures", to);

    yyjson_mut_val* pa = yyjson_mut_arr(doc.get());
    for (const auto& p : problems) yyjson_mut_arr_add_strcpy(doc.get(), pa, p.c_str());
    yyjson_mut_obj_add_val(doc.get(), root, "problems", pa);
    return doc.dump(pretty);
}

std::vector<std::string> LevelSummary::summary_lines(std::optional<std::string_view> start_ball) const {
    std::vector<std::string> lines;
    const std::string fname = std::filesystem::path(file).filename().string();
    lines.push_back(
        fname + "  (" + std::to_string(size_bytes / 1024) + " KB, " +
        std::to_string(objects) + " objects, " + std::to_string(groups) + " groups)");

    auto get_m = [&](const char* k) {
        auto it = markers.find(k);
        return it == markers.end() ? 0 : it->second;
    };
    std::string play = "  ";
    if (start_ball.has_value() && !start_ball->empty()) {
        play += "starts as " + std::string(*start_ball) + ", ";
    }
    play += plural(static_cast<int>(sectors.size()), "sector") + ", " +
            plural(get_m("checkpoints"), "checkpoint");
    lines.push_back(std::move(play));

    for (const auto& s : sectors) {
        std::ostringstream oss;
        oss << "  sector " << std::setw(2) << s.sector << ": ";
        if (s.holds.empty()) {
            oss << "nothing placed";
        } else {
            std::vector<std::pair<std::string, int>> hsorted(s.holds.begin(), s.holds.end());
            std::sort(hsorted.begin(), hsorted.end(), [](const auto& a, const auto& b) {
                if (a.second != b.second) return a.second > b.second;
                return a.first < b.first;
            });
            bool first = true;
            for (const auto& [k, v] : hsorted) {
                if (!first) oss << ", ";
                first = false;
                oss << k;
                if (v > 1) oss << " x" << v;
            }
        }
        lines.push_back(oss.str());
    }

    auto get_p = [&](const char* k) {
        auto it = physics.find(k);
        return it == physics.end() ? 0 : it->second;
    };
    lines.push_back(
        "  physics: " + plural(get_p("floors"), "floor") + ", " +
        plural(get_p("rails"), "rail") + ", " + plural(get_p("stoppers"), "stopper"));
    lines.push_back(
        "  textures: " + std::to_string(texture_count) + " (" +
        std::to_string(texture_embedded) + " inside the file, " +
        std::to_string(texture_count - texture_embedded) + " from the game folder)");

    if (problems.empty()) {
        lines.push_back("  no problems found");
    } else {
        lines.push_back("  problems:");
        for (const auto& p : problems) lines.push_back("    " + p);
    }
    return lines;
}

} // namespace btk::extract
