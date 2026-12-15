#include "btk/autoplay/book.hpp"
#include "btk/core/json_util.hpp"

#include <algorithm>
#include <fstream>

namespace btk::autoplay {
namespace {

double family_prior(std::string_view family) noexcept {
    if (family == "go") return 0.6;
    if (family == "rush") return 0.4;
    if (family == "aside") return 0.3;
    if (family == "stop") return 0.25;
    if (family == "runup") return 0.3;
    if (family == "careful") return 0.35;
    return 0.3;
}

std::string make_step_key(std::string_view ball, std::string_view kind_key) {
    std::string s;
    s.reserve(ball.size() + 1 + kind_key.size());
    s.append(ball);
    s.push_back('|');
    s.append(kind_key);
    return s;
}

std::string make_opt_key(
    std::string_view ball, std::string_view ahead_key, std::string_view family) {
    std::string s;
    s.reserve(ball.size() + 2 + ahead_key.size() + family.size());
    s.append(ball);
    s.push_back('|');
    s.append(ahead_key);
    s.push_back('|');
    s.append(family);
    return s;
}

void read_pair_map(yyjson_val* obj, std::map<std::string, std::pair<int, int>>& out) {
    if (!obj || !yyjson_is_obj(obj)) return;
    std::size_t i, mx;
    yyjson_val *k, *v;
    yyjson_obj_foreach(obj, i, mx, k, v) {
        if (yyjson_is_arr(v) && yyjson_arr_size(v) >= 2) {
            out[std::string(yyjson_get_str(k), yyjson_get_len(k))] = {
                static_cast<int>(yyjson_get_sint(yyjson_arr_get(v, 0))),
                static_cast<int>(yyjson_get_sint(yyjson_arr_get(v, 1))),
            };
        }
    }
}

} // namespace

Book::Book(const std::optional<std::filesystem::path>& path) : path_(path) {
    if (path_.has_value()) {
        std::error_code ec;
        if (std::filesystem::is_regular_file(*path_, ec)) {
            auto doc = btk::core::JsonDoc::parse_file(*path_);
            read_pair_map(yyjson_obj_get(doc.root(), "steps"), steps_);
            read_pair_map(yyjson_obj_get(doc.root(), "options"), options_);
        }
    }
}

void Book::save() const {
    if (!path_.has_value()) return;
    std::error_code ec;
    std::filesystem::create_directories(path_->parent_path(), ec);
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);

    auto write_map = [&](const char* name, const std::map<std::string, std::pair<int, int>>& m) {
        yyjson_mut_val* obj = yyjson_mut_obj(doc.get());
        for (const auto& [k, p] : m) {
            yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
            yyjson_mut_arr_add_int(doc.get(), arr, p.first);
            yyjson_mut_arr_add_int(doc.get(), arr, p.second);
            yyjson_mut_obj_add_val(doc.get(), obj, k.c_str(), arr);
        }
        yyjson_mut_obj_add_val(doc.get(), root, name, obj);
    };
    write_map("steps", steps_);
    write_map("options", options_);

    std::ofstream out(*path_, std::ios::binary);
    out << doc.dump(YYJSON_WRITE_PRETTY);
}

void Book::record_step(std::string_view ball, std::string_view kind_key, bool won) {
    auto& count = steps_[make_step_key(ball, kind_key)];
    if (won) ++count.first;
    else ++count.second;
    ++version_;
    if ((won ? count.first : count.second) >= kBookMost) {
        count.first /= 2;
        count.second /= 2;
    }
}

double Book::odds(std::string_view ball, std::string_view kind_key, double doubt) const {
    auto it = steps_.find(make_step_key(ball, kind_key));
    const int wins = it != steps_.end() ? it->second.first : 0;
    const int losses = it != steps_.end() ? it->second.second : 0;
    return (static_cast<double>(losses) + doubt) / (static_cast<double>(wins) + kBookTrust);
}

double Book::price(std::string_view ball, std::string_view kind_key, double doubt) const {
    const double plain = odds(ball, "roll|open", 0.0);
    return std::min(kBookDearest, kBookTryCost * std::max(0.0, odds(ball, kind_key, doubt) - plain));
}

void Book::record_option(
    std::string_view ball, std::string_view ahead_key, std::string_view family, bool won) {
    auto& count = options_[make_opt_key(ball, ahead_key, family)];
    if (won) ++count.first;
    ++count.second;
    if (count.second >= kBookMost) {
        count.first /= 2;
        count.second /= 2;
    }
}

double Book::chance(
    std::string_view ball, std::string_view ahead_key, std::string_view family) const {
    auto it = options_.find(make_opt_key(ball, ahead_key, family));
    const int wins = it != options_.end() ? it->second.first : 0;
    const int tries = it != options_.end() ? it->second.second : 0;
    return (static_cast<double>(wins) + kBookTrust * family_prior(family)) /
           (static_cast<double>(tries) + kBookTrust);
}

} // namespace btk::autoplay
