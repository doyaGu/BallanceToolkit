#pragma once

#include <yyjson.h>

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

namespace btk::core {

class JsonDoc {
public:
    JsonDoc() = default;
    explicit JsonDoc(yyjson_doc* doc) noexcept : doc_(doc) {}
    ~JsonDoc() { reset(); }

    JsonDoc(const JsonDoc&) = delete;
    JsonDoc& operator=(const JsonDoc&) = delete;

    JsonDoc(JsonDoc&& other) noexcept : doc_(other.doc_) { other.doc_ = nullptr; }
    JsonDoc& operator=(JsonDoc&& other) noexcept {
        if (this != &other) {
            reset();
            doc_ = other.doc_;
            other.doc_ = nullptr;
        }
        return *this;
    }

    void reset() noexcept {
        if (doc_ != nullptr) {
            yyjson_doc_free(doc_);
            doc_ = nullptr;
        }
    }

    explicit operator bool() const noexcept { return doc_ != nullptr; }
    yyjson_doc* get() const noexcept { return doc_; }
    yyjson_val* root() const noexcept { return doc_ ? yyjson_doc_get_root(doc_) : nullptr; }

    static JsonDoc parse(std::string_view text, yyjson_read_flag flg = 0) {
        yyjson_read_err err{};
        yyjson_doc* d = yyjson_read_opts(
            const_cast<char*>(text.data()), text.size(), flg, nullptr, &err);
        if (!d) {
            throw std::runtime_error(
                std::string("JSON parse error at byte ") + std::to_string(err.pos) + ": " +
                (err.msg ? err.msg : "unknown"));
        }
        return JsonDoc(d);
    }

    static JsonDoc parse_file(const std::filesystem::path& path, yyjson_read_flag flg = 0) {
        std::ifstream in(path, std::ios::binary | std::ios::ate);
        if (!in) {
            throw std::runtime_error("Cannot open JSON file: " + path.string());
        }
        const auto sz = in.tellg();
        std::string buf(static_cast<std::size_t>(sz), '\0');
        in.seekg(0, std::ios::beg);
        if (sz > 0) {
            in.read(buf.data(), sz);
        }
        return parse(buf, flg);
    }

private:
    yyjson_doc* doc_ = nullptr;
};

class JsonMutDoc {
public:
    JsonMutDoc() : doc_(yyjson_mut_doc_new(nullptr)) {}
    ~JsonMutDoc() { reset(); }

    JsonMutDoc(const JsonMutDoc&) = delete;
    JsonMutDoc& operator=(const JsonMutDoc&) = delete;

    JsonMutDoc(JsonMutDoc&& other) noexcept : doc_(other.doc_) { other.doc_ = nullptr; }
    JsonMutDoc& operator=(JsonMutDoc&& other) noexcept {
        if (this != &other) {
            reset();
            doc_ = other.doc_;
            other.doc_ = nullptr;
        }
        return *this;
    }

    void reset() noexcept {
        if (doc_ != nullptr) {
            yyjson_mut_doc_free(doc_);
            doc_ = nullptr;
        }
    }

    yyjson_mut_doc* get() const noexcept { return doc_; }

    std::string dump(yyjson_write_flag flg = 0) const {
        std::size_t len = 0;
        char* raw = yyjson_mut_write(doc_, flg, &len);
        if (!raw) {
            throw std::runtime_error("Failed to serialize JSON document");
        }
        std::string out(raw, len);
        std::free(raw);
        return out;
    }

private:
    yyjson_mut_doc* doc_ = nullptr;
};

inline std::optional<std::string_view> json_str(yyjson_val* obj, const char* key) noexcept {
    if (!obj || !yyjson_is_obj(obj)) return std::nullopt;
    yyjson_val* v = yyjson_obj_get(obj, key);
    if (!v || !yyjson_is_str(v)) return std::nullopt;
    return std::string_view(yyjson_get_str(v), yyjson_get_len(v));
}

inline std::optional<double> json_num(yyjson_val* obj, const char* key) noexcept {
    if (!obj || !yyjson_is_obj(obj)) return std::nullopt;
    yyjson_val* v = yyjson_obj_get(obj, key);
    if (!v || !yyjson_is_num(v)) return std::nullopt;
    return yyjson_get_num(v);
}

inline std::optional<int64_t> json_int(yyjson_val* obj, const char* key) noexcept {
    if (!obj || !yyjson_is_obj(obj)) return std::nullopt;
    yyjson_val* v = yyjson_obj_get(obj, key);
    if (!v || !yyjson_is_int(v)) return std::nullopt;
    return yyjson_get_sint(v);
}

inline std::optional<bool> json_bool(yyjson_val* obj, const char* key) noexcept {
    if (!obj || !yyjson_is_obj(obj)) return std::nullopt;
    yyjson_val* v = yyjson_obj_get(obj, key);
    if (!v || !yyjson_is_bool(v)) return std::nullopt;
    return yyjson_get_bool(v);
}

} // namespace btk::core
