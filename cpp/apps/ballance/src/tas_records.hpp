#pragma once

#include "btk/autoplay/tas.hpp"

namespace btk::cli {

int retail_level_bonus(const core::Nmo& nmo, const std::filesystem::path& game, int level);
void add_tas_result(yyjson_mut_doc* doc, yyjson_mut_val* root, const std::string& mode,
                    const runtime::State& state, int bonus);
int cmd_records(const std::vector<std::string>& raw);

} // namespace btk::cli
