#include "btk/core/jsonlines.hpp"

#include <algorithm>
#include <charconv>
#include <stdexcept>
#include <vector>

namespace btk::core {

namespace {

std::string escape_pointer_token(std::string_view tok) {
    std::string out;
    out.reserve(tok.size());
    for (char c : tok) {
        if (c == '~') out += "~0";
        else if (c == '/') out += "~1";
        else out.push_back(c);
    }
    return out;
}

std::string unescape_pointer_token(std::string_view tok) {
    std::string out;
    out.reserve(tok.size());
    for (std::size_t i = 0; i < tok.size(); ++i) {
        if (tok[i] == '~' && i + 1 < tok.size()) {
            if (tok[i + 1] == '1') { out.push_back('/'); ++i; continue; }
            if (tok[i + 1] == '0') { out.push_back('~'); ++i; continue; }
        }
        out.push_back(tok[i]);
    }
    return out;
}

struct LineScanner {
    std::string_view text;
    std::vector<std::size_t> line_starts;
    std::size_t pos = 0;
    std::map<std::string, int> lines;

    explicit LineScanner(std::string_view s) : text(s) {
        line_starts.push_back(0);
        for (std::size_t i = 0; i < text.size(); ++i) {
            if (text[i] == '\n') line_starts.push_back(i + 1);
        }
    }

    int line_of(std::size_t offset) const noexcept {
        auto it = std::upper_bound(line_starts.begin(), line_starts.end(), offset);
        return static_cast<int>(it - line_starts.begin());
    }

    void skip_ws() noexcept {
        while (pos < text.size()) {
            char c = text[pos];
            if (c == ' ' || c == '\t' || c == '\r' || c == '\n') ++pos;
            else break;
        }
    }

    std::string parse_string() {
        if (pos >= text.size() || text[pos] != '"') {
            throw std::runtime_error("expected '\"' in JSON");
        }
        const std::size_t start = pos;
        ++pos;
        while (pos < text.size()) {
            char c = text[pos++];
            if (c == '\\') {
                if (pos < text.size()) ++pos;
            } else if (c == '"') {
                // Decode exact string via yyjson to handle all \uXXXX escapes faithfully
                auto sdoc = JsonDoc::parse(text.substr(start, pos - start));
                return std::string(yyjson_get_str(sdoc.root()), yyjson_get_len(sdoc.root()));
            }
        }
        throw std::runtime_error("unterminated JSON string");
    }

    void parse_value(const std::string& ptr) {
        skip_ws();
        if (pos >= text.size()) throw std::runtime_error("unexpected end of JSON");
        lines[ptr] = line_of(pos);
        char c = text[pos];
        if (c == '{') {
            ++pos;
            skip_ws();
            if (pos < text.size() && text[pos] == '}') { ++pos; return; }
            while (pos < text.size()) {
                skip_ws();
                std::string key = parse_string();
                skip_ws();
                if (pos >= text.size() || text[pos] != ':') throw std::runtime_error("expected ':'");
                ++pos;
                parse_value(ptr + "/" + escape_pointer_token(key));
                skip_ws();
                if (pos < text.size() && text[pos] == ',') { ++pos; continue; }
                if (pos < text.size() && text[pos] == '}') { ++pos; return; }
                throw std::runtime_error("expected ',' or '}'");
            }
        } else if (c == '[') {
            ++pos;
            skip_ws();
            if (pos < text.size() && text[pos] == ']') { ++pos; return; }
            std::size_t idx = 0;
            while (pos < text.size()) {
                parse_value(ptr + "/" + std::to_string(idx++));
                skip_ws();
                if (pos < text.size() && text[pos] == ',') { ++pos; continue; }
                if (pos < text.size() && text[pos] == ']') { ++pos; return; }
                throw std::runtime_error("expected ',' or ']'");
            }
        } else if (c == '"') {
            (void)parse_string();
        } else if (text.substr(pos, 4) == "true") {
            pos += 4;
        } else if (text.substr(pos, 5) == "false") {
            pos += 5;
        } else if (text.substr(pos, 4) == "null") {
            pos += 4;
        } else {
            while (pos < text.size()) {
                char ch = text[pos];
                if ((ch >= '0' && ch <= '9') || ch == '-' || ch == '+' ||
                    ch == '.' || ch == 'e' || ch == 'E') {
                    ++pos;
                } else {
                    break;
                }
            }
        }
    }
};

} // namespace

std::map<std::string, int> json_pointer_lines(std::string_view text) {
    // Validate strictly with yyjson first
    (void)JsonDoc::parse(text);
    LineScanner sc(text);
    sc.parse_value("");
    return sc.lines;
}

yyjson_val* json_pointer_value(yyjson_val* root, std::string_view pointer) noexcept {
    if (!root) return nullptr;
    if (pointer.empty()) return root;
    if (pointer.front() != '/') return nullptr;

    yyjson_val* cur = root;
    std::size_t pos = 1;
    while (pos <= pointer.size() && cur != nullptr) {
        std::size_t slash = pointer.find('/', pos);
        std::string_view raw = (slash == std::string_view::npos)
                                   ? pointer.substr(pos)
                                   : pointer.substr(pos, slash - pos);
        std::string tok = unescape_pointer_token(raw);
        if (yyjson_is_arr(cur)) {
            std::size_t idx = 0;
            auto [p, ec] = std::from_chars(tok.data(), tok.data() + tok.size(), idx);
            if (ec != std::errc{} || p != tok.data() + tok.size() || idx >= yyjson_arr_size(cur)) {
                return nullptr;
            }
            cur = yyjson_arr_get(cur, idx);
        } else if (yyjson_is_obj(cur)) {
            cur = yyjson_obj_getn(cur, tok.data(), tok.size());
        } else {
            return nullptr;
        }
        if (slash == std::string_view::npos) break;
        pos = slash + 1;
    }
    return cur;
}

} // namespace btk::core
