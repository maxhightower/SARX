#pragma once

// Minimal JSON value, parser and writer used by the SARX anatomy schema,
// scenario fixtures and machine-readable diagnostics. No external dependency.
// Parsing is strict (RFC 8259 subset: no comments, no trailing commas) and
// reports line/column on error. Object member order is preserved so written
// documents are byte-stable.

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace sarx {

class JsonError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

class Json {
public:
    enum class Type { Null, Bool, Number, String, Array, Object };

    Json() = default;
    Json(std::nullptr_t) {}
    Json(bool v) : type_(Type::Bool), bool_(v) {}
    Json(double v) : type_(Type::Number), number_(v) {}
    Json(int v) : type_(Type::Number), number_(v) {}
    Json(long v) : type_(Type::Number), number_(static_cast<double>(v)) {}
    Json(long long v) : type_(Type::Number), number_(static_cast<double>(v)) {}
    Json(unsigned v) : type_(Type::Number), number_(v) {}
    Json(unsigned long v) : type_(Type::Number), number_(static_cast<double>(v)) {}
    Json(unsigned long long v) : type_(Type::Number), number_(static_cast<double>(v)) {}
    Json(const char* v) : type_(Type::String), string_(v) {}
    Json(std::string v) : type_(Type::String), string_(std::move(v)) {}

    [[nodiscard]] static Json array() { Json j; j.type_ = Type::Array; return j; }
    [[nodiscard]] static Json object() { Json j; j.type_ = Type::Object; return j; }

    [[nodiscard]] static Json parse(const std::string& text);
    [[nodiscard]] static Json parse_file(const std::string& path);

    [[nodiscard]] Type type() const { return type_; }
    [[nodiscard]] bool is_null() const { return type_ == Type::Null; }
    [[nodiscard]] bool is_bool() const { return type_ == Type::Bool; }
    [[nodiscard]] bool is_number() const { return type_ == Type::Number; }
    [[nodiscard]] bool is_string() const { return type_ == Type::String; }
    [[nodiscard]] bool is_array() const { return type_ == Type::Array; }
    [[nodiscard]] bool is_object() const { return type_ == Type::Object; }

    // Typed accessors throw JsonError naming `what` on type mismatch.
    [[nodiscard]] bool as_bool(const char* what = "value") const;
    [[nodiscard]] double as_number(const char* what = "value") const;
    [[nodiscard]] const std::string& as_string(const char* what = "value") const;
    [[nodiscard]] const std::vector<Json>& items(const char* what = "value") const;
    [[nodiscard]] const std::vector<std::pair<std::string, Json>>& members(const char* what = "value") const;

    [[nodiscard]] bool contains(const std::string& key) const;
    // Returns nullptr when absent (or when this is not an object).
    [[nodiscard]] const Json* find(const std::string& key) const;
    // Throws JsonError when absent.
    [[nodiscard]] const Json& at(const std::string& key) const;

    [[nodiscard]] double number_or(const std::string& key, double fallback) const;
    [[nodiscard]] bool bool_or(const std::string& key, bool fallback) const;
    [[nodiscard]] std::string string_or(const std::string& key, const std::string& fallback) const;

    Json& push(Json value);
    Json& set(const std::string& key, Json value);

    [[nodiscard]] std::string dump(int indent = 2) const;

private:
    void dump_to(std::string& out, int indent, int depth) const;

    Type type_{Type::Null};
    bool bool_{false};
    double number_{0.0};
    std::string string_;
    std::vector<Json> array_;
    std::vector<std::pair<std::string, Json>> object_;
};

void write_text_file(const std::string& path, const std::string& text);
[[nodiscard]] std::string read_text_file(const std::string& path);

// FNV-1a 64-bit, used for artifact/import digests.
[[nodiscard]] std::uint64_t fnv1a64(const void* data, std::size_t size, std::uint64_t seed = 1469598103934665603ull);
[[nodiscard]] std::string hex64(std::uint64_t value);

} // namespace sarx
