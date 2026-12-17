#include "sarx/json.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace sarx {
namespace {

struct Parser {
    const std::string& s;
    std::size_t i{0};

    [[noreturn]] void fail(const std::string& msg) const {
        std::size_t line = 1, col = 1;
        for (std::size_t k = 0; k < i && k < s.size(); ++k) {
            if (s[k] == '\n') { ++line; col = 1; } else { ++col; }
        }
        throw JsonError("JSON parse error at line " + std::to_string(line) + ", column "
            + std::to_string(col) + ": " + msg);
    }

    void ws() {
        while (i < s.size() && (s[i] == ' ' || s[i] == '\t' || s[i] == '\n' || s[i] == '\r')) ++i;
    }

    Json value(int depth) {
        if (depth > 64) fail("nesting too deep");
        ws();
        if (i >= s.size()) fail("unexpected end of input");
        const char c = s[i];
        if (c == '{') return object(depth);
        if (c == '[') return array(depth);
        if (c == '"') return Json(string());
        if (c == 't') { expect("true"); return Json(true); }
        if (c == 'f') { expect("false"); return Json(false); }
        if (c == 'n') { expect("null"); return Json(); }
        if (c == '-' || (c >= '0' && c <= '9')) return number();
        fail(std::string("unexpected character '") + c + "'");
    }

    void expect(const char* lit) {
        for (const char* p = lit; *p; ++p) {
            if (i >= s.size() || s[i] != *p) fail(std::string("expected '") + lit + "'");
            ++i;
        }
    }

    Json number() {
        const std::size_t start = i;
        if (s[i] == '-') ++i;
        while (i < s.size() && ((s[i] >= '0' && s[i] <= '9') || s[i] == '.' || s[i] == 'e'
                                || s[i] == 'E' || s[i] == '+' || s[i] == '-')) ++i;
        const std::string tok = s.substr(start, i - start);
        char* end = nullptr;
        const double v = std::strtod(tok.c_str(), &end);
        if (end == tok.c_str() || *end != '\0' || !std::isfinite(v)) {
            i = start;
            fail("invalid number '" + tok + "'");
        }
        return Json(v);
    }

    std::string string() {
        ++i; // opening quote
        std::string out;
        while (true) {
            if (i >= s.size()) fail("unterminated string");
            const char c = s[i++];
            if (c == '"') break;
            if (static_cast<unsigned char>(c) < 0x20) fail("control character in string");
            if (c != '\\') { out.push_back(c); continue; }
            if (i >= s.size()) fail("unterminated escape");
            const char e = s[i++];
            switch (e) {
            case '"': out.push_back('"'); break;
            case '\\': out.push_back('\\'); break;
            case '/': out.push_back('/'); break;
            case 'b': out.push_back('\b'); break;
            case 'f': out.push_back('\f'); break;
            case 'n': out.push_back('\n'); break;
            case 'r': out.push_back('\r'); break;
            case 't': out.push_back('\t'); break;
            case 'u': {
                if (i + 4 > s.size()) fail("short \\u escape");
                unsigned cp = 0;
                for (int k = 0; k < 4; ++k) {
                    const char h = s[i++];
                    cp <<= 4;
                    if (h >= '0' && h <= '9') cp |= static_cast<unsigned>(h - '0');
                    else if (h >= 'a' && h <= 'f') cp |= static_cast<unsigned>(h - 'a' + 10);
                    else if (h >= 'A' && h <= 'F') cp |= static_cast<unsigned>(h - 'A' + 10);
                    else fail("invalid \\u escape");
                }
                if (cp < 0x80) out.push_back(static_cast<char>(cp));
                else if (cp < 0x800) {
                    out.push_back(static_cast<char>(0xC0 | (cp >> 6)));
                    out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
                } else {
                    out.push_back(static_cast<char>(0xE0 | (cp >> 12)));
                    out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
                    out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
                }
                break;
            }
            default: fail("invalid escape");
            }
        }
        return out;
    }

    Json array(int depth) {
        ++i;
        Json out = Json::array();
        ws();
        if (i < s.size() && s[i] == ']') { ++i; return out; }
        while (true) {
            out.push(value(depth + 1));
            ws();
            if (i >= s.size()) fail("unterminated array");
            if (s[i] == ',') { ++i; continue; }
            if (s[i] == ']') { ++i; return out; }
            fail("expected ',' or ']'");
        }
    }

    Json object(int depth) {
        ++i;
        Json out = Json::object();
        ws();
        if (i < s.size() && s[i] == '}') { ++i; return out; }
        while (true) {
            ws();
            if (i >= s.size() || s[i] != '"') fail("expected object key");
            std::string key = string();
            if (out.contains(key)) fail("duplicate key '" + key + "'");
            ws();
            if (i >= s.size() || s[i] != ':') fail("expected ':'");
            ++i;
            out.set(key, value(depth + 1));
            ws();
            if (i >= s.size()) fail("unterminated object");
            if (s[i] == ',') { ++i; continue; }
            if (s[i] == '}') { ++i; return out; }
            fail("expected ',' or '}'");
        }
    }
};

void escape_to(std::string& out, const std::string& s) {
    out.push_back('"');
    for (const char c : s) {
        switch (c) {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
            if (static_cast<unsigned char>(c) < 0x20) {
                char buf[8];
                std::snprintf(buf, sizeof buf, "\\u%04x", static_cast<unsigned>(c));
                out += buf;
            } else {
                out.push_back(c);
            }
        }
    }
    out.push_back('"');
}

} // namespace

Json Json::parse(const std::string& text) {
    Parser p{text};
    Json v = p.value(0);
    p.ws();
    if (p.i != text.size()) p.fail("trailing content after document");
    return v;
}

Json Json::parse_file(const std::string& path) {
    try {
        return parse(read_text_file(path));
    } catch (const JsonError& e) {
        throw JsonError(path + ": " + e.what());
    }
}

bool Json::as_bool(const char* what) const {
    if (type_ != Type::Bool) throw JsonError(std::string(what) + " must be a boolean");
    return bool_;
}
double Json::as_number(const char* what) const {
    if (type_ != Type::Number) throw JsonError(std::string(what) + " must be a number");
    return number_;
}
const std::string& Json::as_string(const char* what) const {
    if (type_ != Type::String) throw JsonError(std::string(what) + " must be a string");
    return string_;
}
const std::vector<Json>& Json::items(const char* what) const {
    if (type_ != Type::Array) throw JsonError(std::string(what) + " must be an array");
    return array_;
}
const std::vector<std::pair<std::string, Json>>& Json::members(const char* what) const {
    if (type_ != Type::Object) throw JsonError(std::string(what) + " must be an object");
    return object_;
}

bool Json::contains(const std::string& key) const { return find(key) != nullptr; }

const Json* Json::find(const std::string& key) const {
    if (type_ != Type::Object) return nullptr;
    for (const auto& kv : object_)
        if (kv.first == key) return &kv.second;
    return nullptr;
}

const Json& Json::at(const std::string& key) const {
    const Json* v = find(key);
    if (!v) throw JsonError("missing required key '" + key + "'");
    return *v;
}

double Json::number_or(const std::string& key, double fallback) const {
    const Json* v = find(key);
    return v ? v->as_number(key.c_str()) : fallback;
}
bool Json::bool_or(const std::string& key, bool fallback) const {
    const Json* v = find(key);
    return v ? v->as_bool(key.c_str()) : fallback;
}
std::string Json::string_or(const std::string& key, const std::string& fallback) const {
    const Json* v = find(key);
    return v ? v->as_string(key.c_str()) : fallback;
}

Json& Json::push(Json value) {
    if (type_ == Type::Null) type_ = Type::Array;
    if (type_ != Type::Array) throw JsonError("push on non-array");
    array_.push_back(std::move(value));
    return *this;
}

Json& Json::set(const std::string& key, Json value) {
    if (type_ == Type::Null) type_ = Type::Object;
    if (type_ != Type::Object) throw JsonError("set on non-object");
    for (auto& kv : object_) {
        if (kv.first == key) { kv.second = std::move(value); return *this; }
    }
    object_.emplace_back(key, std::move(value));
    return *this;
}

void Json::dump_to(std::string& out, int indent, int depth) const {
    auto newline = [&](int d) {
        if (indent <= 0) return;
        out.push_back('\n');
        out.append(static_cast<std::size_t>(indent * d), ' ');
    };
    switch (type_) {
    case Type::Null: out += "null"; break;
    case Type::Bool: out += bool_ ? "true" : "false"; break;
    case Type::Number: {
        char buf[40];
        if (number_ == std::floor(number_) && std::fabs(number_) < 1e15)
            std::snprintf(buf, sizeof buf, "%.0f", number_);
        else
            std::snprintf(buf, sizeof buf, "%.9g", number_);
        out += buf;
        break;
    }
    case Type::String: escape_to(out, string_); break;
    case Type::Array: {
        out.push_back('[');
        bool scalar = true;
        for (const auto& v : array_) scalar = scalar && !v.is_array() && !v.is_object();
        for (std::size_t k = 0; k < array_.size(); ++k) {
            if (k) out += scalar ? ", " : ",";
            if (!scalar) newline(depth + 1);
            array_[k].dump_to(out, indent, depth + 1);
        }
        if (!scalar && !array_.empty()) newline(depth);
        out.push_back(']');
        break;
    }
    case Type::Object: {
        out.push_back('{');
        for (std::size_t k = 0; k < object_.size(); ++k) {
            if (k) out.push_back(',');
            newline(depth + 1);
            escape_to(out, object_[k].first);
            out += indent > 0 ? ": " : ":";
            object_[k].second.dump_to(out, indent, depth + 1);
        }
        if (!object_.empty()) newline(depth);
        out.push_back('}');
        break;
    }
    }
}

std::string Json::dump(int indent) const {
    std::string out;
    dump_to(out, indent, 0);
    if (indent > 0) out.push_back('\n');
    return out;
}

void write_text_file(const std::string& path, const std::string& text) {
    std::ofstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot write " + path);
    f << text;
}

std::string read_text_file(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw JsonError("cannot open " + path);
    std::ostringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

std::uint64_t fnv1a64(const void* data, std::size_t size, std::uint64_t seed) {
    const auto* p = static_cast<const unsigned char*>(data);
    std::uint64_t h = seed;
    for (std::size_t i = 0; i < size; ++i) {
        h ^= p[i];
        h *= 1099511628211ull;
    }
    return h;
}

std::string hex64(std::uint64_t value) {
    char buf[20];
    std::snprintf(buf, sizeof buf, "%016llx", static_cast<unsigned long long>(value));
    return buf;
}

} // namespace sarx
