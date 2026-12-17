#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/nmo.hpp"

#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace btk::extract {

struct ExportedObject {
    uint32_t id = 0;
    std::string name;
    btk::core::JsonDoc doc;
    std::map<std::string, yyjson_val*> fields;
};

/// Exports all objects of `class_name` from `path`, indexing each object's `fields` array by name.
std::vector<ExportedObject> export_objects_with_fields(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& path,
    std::string_view class_name);

/// Strips outer quotes if JSON-encoded string, else returns raw text.
std::string decode_slot_filename(std::string_view raw);

/// Matches `nmo_project_texture_file_stem` (filename stem after replacing `\` with `/`).
std::string texture_file_stem(std::string_view path);

/// Returns true iff CKTexture `bitmap_kind != 0`.
bool is_embedded_texture(const ExportedObject& tex);

/// Builds a manifest material JSON object (mutated into `doc`) matching `ballance.extract.materials.unpack_material_entry`.
yyjson_mut_val* build_unpack_material_entry(
    yyjson_mut_doc* doc,
    const ExportedObject& material,
    const std::map<uint32_t, const ExportedObject*>& textures,
    const std::map<uint32_t, std::string>& embedded_paths,
    const std::optional<std::string>& name_override = std::nullopt,
    std::vector<std::string>* warnings = nullptr);

/// Extracts deduplicated majority-vote material definitions across retail `levels` as JSON array string.
std::string extract_materials_json(
    const std::vector<std::filesystem::path>& levels,
    const btk::core::Nmo& nmo,
    bool pretty = true);

} // namespace btk::extract
