#include "tas_records.hpp"
#include "cli_common.hpp"

#include <iomanip>
#include <iostream>

namespace btk::cli {

int retail_level_bonus(const core::Nmo& nmo, const std::filesystem::path& game, int level) {
    // The harness mounts every input as Level_01. Use the original level's row.
    auto table = nmo.run_json({"data", "dump", "--name", "AllLevel",
                               (game / "3D Entities" / "Levelinit.nmo").string()});
    auto* data = yyjson_obj_get(table.root(), "data");
    auto* columns = yyjson_obj_get(data, "columns");
    auto* row = yyjson_arr_get(yyjson_obj_get(data, "rows"), static_cast<size_t>(level - 1));
    for (size_t i = 0; i < yyjson_arr_size(columns); ++i) {
        const char* name = yyjson_get_str(yyjson_arr_get(columns, i));
        if (!name || std::string_view(name) != "LevelBonus") continue;
        auto* value = yyjson_arr_get(row, i);
        if (yyjson_is_int(value)) return yyjson_get_int(value);
    }
    throw std::runtime_error("No AllLevel.LevelBonus for level " + std::to_string(level));
}

void add_tas_result(yyjson_mut_doc* doc, yyjson_mut_val* root, const std::string& mode,
                    const runtime::State& state, int bonus) {
    const auto& e = autoplay::require_energy(state);
    yyjson_mut_obj_add_strcpy(doc, root, "mode", mode.c_str());
    yyjson_mut_obj_add_real(doc, root, "elapsed_ms", e.elapsed_ms);
    yyjson_mut_obj_add_int(doc, root, "points", e.points);
    yyjson_mut_obj_add_int(doc, root, "lives", e.lives);
    yyjson_mut_obj_add_int(doc, root, "life_bonus", e.life_bonus);
    yyjson_mut_obj_add_int(doc, root, "level_bonus", bonus);
    yyjson_mut_obj_add_int(doc, root, "score", e.score() + bonus);
}

int cmd_records(const std::vector<std::string>& raw) {
    const auto args = parse_args(raw, {"--json"}, {});
    if (!args.has_value("--work")) throw std::invalid_argument("records requires --work DIR");
    const std::filesystem::path dir = *args.get("--work");
    core::JsonMutDoc doc;
    auto* rows = yyjson_mut_arr(doc.get());
    yyjson_mut_doc_set_root(doc.get(), rows);
    const bool json = args.has_flag("--json");
    if (!json) std::cout << "Level     SR (s)        HR\n";
    for (int level = 1; level <= 13; ++level) {
        const auto key = std::to_string(level);
        auto* row = yyjson_mut_arr_add_obj(doc.get(), rows);
        yyjson_mut_obj_add_int(doc.get(), row, "level", level);
        if (!json) std::cout << std::setw(5) << level;
        for (const std::string mode : {"sr", "hr"}) {
            const auto folder = dir / mode / key;
            const auto file = folder / "best.json";
            if (!std::filesystem::is_regular_file(file) || !std::filesystem::is_regular_file(folder / "route.ctl")) {
                yyjson_mut_obj_add_null(doc.get(), row, mode == "sr" ? "sr" : "hr");
                if (!json) std::cout << std::setw(11) << "-";
                continue;
            }
            auto record = core::JsonDoc::parse_file(file);
            auto* r = record.root();
            if (core::json_str(r, "level") != key || core::json_str(r, "mode") != mode ||
                !core::json_bool(r, "replay_ok").value_or(false) ||
                !core::json_int(r, "score") || !core::json_num(r, "elapsed_ms"))
                throw std::runtime_error("Invalid TAS record: " + file.string());
            yyjson_mut_obj_add_val(doc.get(), row, mode == "sr" ? "sr" : "hr", yyjson_val_mut_copy(doc.get(), r));
            if (!json) {
                std::cout << std::setw(11);
                if (mode == "sr") std::cout << std::fixed << std::setprecision(3) << *core::json_num(r, "elapsed_ms") / 1000.0;
                else std::cout << *core::json_int(r, "score");
            }
        }
        if (!json) std::cout << "\n";
    }
    if (json) std::cout << doc.dump(true) << "\n";
    return 0;
}

} // namespace btk::cli
