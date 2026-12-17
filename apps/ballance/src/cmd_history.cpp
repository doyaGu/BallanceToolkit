#include "btk/core/json_util.hpp"
#include "btk/core/process.hpp"
#include "btk/core/project.hpp"
#include "cli_common.hpp"

#include <algorithm>
#include <iostream>
#include <map>
#include <random>
#include <regex>
#include <stdexcept>

namespace btk::cli {
namespace {
namespace fs = std::filesystem;

struct File {
    fs::file_time_type modified;
    std::uintmax_t size;
    std::string digest;
    bool operator==(const File &) const = default;
};
struct Snapshot {
    std::string name;
    std::map<fs::path, File> files;
    bool operator==(const Snapshot &) const = default;
};

File fingerprint(const fs::path &p) {
    if (!fs::is_regular_file(fs::symlink_status(p)))
        throw std::runtime_error("Not a local snapshot file: " + p.string());
    return {fs::last_write_time(p), fs::file_size(p), btk::core::sha256_file(p)};
}

std::vector<Snapshot> inventory(const fs::path &folder, std::vector<std::string> &skipped) {
    auto history = folder / ".history";
    if (fs::is_symlink(folder) || fs::is_symlink(history) ||
        !fs::is_regular_file(folder / btk::core::kBuildRecordFile))
        throw std::invalid_argument("Expected a built project and local .history");
    std::vector<Snapshot> result;
    if (!fs::exists(history))
        return result;
    const std::regex id("[0-9a-f]{32}");
    for (const auto &dir : fs::directory_iterator(history)) {
        const auto path = dir.path();
        Snapshot s{path.filename().string(), {}};
        bool valid = !dir.is_symlink() && dir.is_directory() && std::regex_match(s.name, id) &&
                     fs::is_regular_file(path / btk::core::kBuildRecordFile) &&
                     fs::is_regular_file(path / btk::core::kRouteSnapshotFile) &&
                     fs::is_regular_file(path / "manifest.json");
        if (valid) {
            for (const auto &file : fs::directory_iterator(path)) {
                const auto rel = file.path().lexically_relative(folder);
                // zip reads one path per line; unzip treats its arguments as glob patterns.
                if (file.is_symlink() || !file.is_regular_file() ||
                    rel.generic_string().find_first_of("\r\n*?[]\\") != std::string::npos) {
                    valid = false;
                    break;
                }
                s.files.emplace(rel, fingerprint(file.path()));
            }
        }
        if (valid)
            result.push_back(std::move(s));
        else
            skipped.push_back(s.name);
    }
    std::sort(skipped.begin(), skipped.end());
    auto stamp = [](const Snapshot &s) {
        return s.files.at(fs::path(".history") / s.name / btk::core::kBuildRecordFile).modified;
    };
    std::sort(result.begin(), result.end(), [&](const Snapshot &a, const Snapshot &b) {
        return stamp(a) == stamp(b) ? a.name < b.name : stamp(a) > stamp(b);
    });
    return result;
}

struct DirectoryGuard {
    fs::path path;
    explicit DirectoryGuard(const fs::path &p) : path(p) {
        if (!fs::create_directory(path))
            throw std::runtime_error("Already exists: " + path.string());
    }
    ~DirectoryGuard() {
        std::error_code ec;
        fs::remove(path, ec);
    }
};

void archive_snapshots(const fs::path &folder, const fs::path &archive,
                       const std::vector<Snapshot> &generations, std::size_t keep) {
    DirectoryGuard staging(archive.parent_path() / (".btk-zip-" + std::to_string(std::random_device{}())));
    const auto tmp = staging.path / "history.zip";
    btk::core::ProcessOptions opts;
    opts.cwd = folder;
    opts.env_overrides = {{"ZIPOPT", ""}, {"UNZIP", ""}, {"UNZIPOPT", ""}, {"ZIPINFO", ""}};
    for (auto i = keep; i < generations.size(); ++i)
        for (const auto &[rel, file] : generations[i].files)
            opts.stdin_data += rel.generic_string() + "\n";
    try {
        const auto written = btk::core::run_process({"zip", "-q", "-3", tmp.string(), "-@"}, opts);
        if (written.exit_code)
            throw std::runtime_error("zip failed: " + written.stderr_text);
        auto paths = std::move(opts.stdin_data);
        opts.stdin_data.clear();
        // An exclusive link publishes a new archive without replacing an existing file.
        fs::create_hard_link(tmp, archive);
        auto listing = btk::core::run_process({"unzip", "-Z1", archive.string()}, opts);
        if (listing.exit_code || listing.stdout_text != paths)
            throw std::runtime_error("Archive entry list mismatch");
        for (auto i = keep; i < generations.size(); ++i) {
            for (const auto &[rel, file] : generations[i].files) {
                auto data =
                    btk::core::run_process({"unzip", "-p", archive.string(), rel.generic_string()}, opts);
                if (data.exit_code || data.stdout_text.size() != file.size ||
                    btk::core::sha256_text(data.stdout_text) != file.digest)
                    throw std::runtime_error("Archive content mismatch: " + rel.string());
            }
        }
    } catch (...) {
        std::error_code ec;
        fs::remove(tmp, ec);
        throw;
    }
    fs::remove(tmp);
}
} // namespace

int cmd_history(const std::vector<std::string> &raw) {
    auto args = parse_args(raw, {"--prune", "--json"});
    const auto folder = fs::absolute(args.require_positional(0, "folder")).lexically_normal();
    const int keep = args.get_int("--keep", 2);
    const auto archive = args.get("--archive");
    const bool prune = args.has_flag("--prune");
    if (keep < 0 || (prune && !archive))
        throw std::invalid_argument("keep must be nonnegative and pruning requires a new archive");
    auto base = folder;
    if (base.filename().empty())
        base = base.parent_path();
    auto lock_path = base.parent_path() / ("." + base.filename().string() + ".build-lock");
    std::optional<DirectoryGuard> lock;
    fs::path out;
    if (archive) {
        out = fs::absolute(*archive);
        const auto rel = fs::weakly_canonical(out).lexically_relative(fs::canonical(base));
        if (!std::regex_match(out.extension().string(), std::regex("\\.zip", std::regex::icase)) ||
            (!rel.empty() && *rel.begin() != "..") || fs::exists(out) || fs::is_symlink(out))
            throw std::invalid_argument("Choose a new ZIP outside the project folder");
        lock.emplace(lock_path);
    } else if (fs::exists(lock_path))
        throw std::runtime_error("Active build lock: " + lock_path.string());

    std::vector<std::string> skipped;
    auto snapshots = inventory(base, skipped);
    auto kept = std::min(static_cast<std::size_t>(keep), snapshots.size());
    btk::core::JsonMutDoc doc;
    auto d = doc.get();
    auto root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    auto skip = yyjson_mut_obj_add_arr(d, root, "skipped");
    for (const auto &name : skipped)
        yyjson_mut_arr_add_strcpy(d, skip, name.c_str());
    auto selected = yyjson_mut_obj_add_arr(d, root, "selected");
    std::uintmax_t bytes = 0, files = 0, pruned = 0;
    for (auto i = kept; i < snapshots.size(); ++i) {
        yyjson_mut_arr_add_strcpy(d, selected, snapshots[i].name.c_str());
        for (const auto &[p, file] : snapshots[i].files) {
            bytes += file.size;
            ++files;
        }
    }
    if (archive && files) {
        archive_snapshots(base, out, snapshots, kept);
        yyjson_mut_obj_add_strcpy(d, root, "archive", archive->c_str());
        yyjson_mut_obj_add_uint(d, root, "archive_bytes", fs::file_size(out));
        if (prune) {
            std::vector<std::string> ignored;
            if (inventory(base, ignored) != snapshots)
                throw std::runtime_error("History changed during archiving, retaining originals");
            for (auto i = kept; i < snapshots.size(); ++i) {
                const auto dir = base / ".history" / snapshots[i].name;
                for (const auto &[p, file] : snapshots[i].files) {
                    if (fs::is_symlink(dir) || fs::is_symlink(base / ".history") ||
                        fingerprint(base / p) != file)
                        throw std::runtime_error("Snapshot changed, retaining " + p.string());
                    fs::remove(base / p);
                }
                fs::remove(dir);
                ++pruned;
            }
        }
    }
    yyjson_mut_obj_add_uint(d, root, "kept", kept);
    yyjson_mut_obj_add_uint(d, root, "files", files);
    yyjson_mut_obj_add_uint(d, root, "bytes", bytes);
    yyjson_mut_obj_add_uint(d, root, "pruned", pruned);
    std::cout << doc.dump(YYJSON_WRITE_PRETTY) << "\n";
    return 0;
}
} // namespace btk::cli
