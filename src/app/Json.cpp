// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Json.cpp
//  Layer:  Application (files from outside)
//
//  What this file does
//  -------------------
//  Implements app::Json (see Json.h): a recursive-descent reader whose depth
//  is capped (kMaxDepth), counting every value against kMaxValues, and a
//  writer.  Strings are checked as UTF-8 and \u escapes become UTF-8
//  (surrogate pairs joined; a lone surrogate refuses the text).
// ============================================================================
#include "Json.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace app {

const std::size_t Json::kMaxText;
const int Json::kMaxDepth;
const std::size_t Json::kMaxValues;
const std::size_t Json::kMaxString;

namespace {

const Json& nullJson() {
    static const Json n;
    return n;
}

const std::string& emptyText() {
    static const std::string e;
    return e;
}

void putUtf8(std::string& out, unsigned cp) {
    if (cp < 0x80) {
        out += static_cast<char>(cp);
    } else if (cp < 0x800) {
        out += static_cast<char>(0xC0 | (cp >> 6));
        out += static_cast<char>(0x80 | (cp & 0x3F));
    } else if (cp < 0x10000) {
        out += static_cast<char>(0xE0 | (cp >> 12));
        out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
        out += static_cast<char>(0x80 | (cp & 0x3F));
    } else {
        out += static_cast<char>(0xF0 | (cp >> 18));
        out += static_cast<char>(0x80 | ((cp >> 12) & 0x3F));
        out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
        out += static_cast<char>(0x80 | (cp & 0x3F));
    }
}

}  // namespace

// ---------------------------------------------------------------- reader --

struct Json::Parser {
    const std::string& s;
    std::size_t pos;
    std::size_t values;
    std::string error;

    explicit Parser(const std::string& text) : s(text), pos(0), values(0) {}

    bool fail(const char* what) {
        if (error.empty()) {
            char at[48];
            std::snprintf(at, sizeof at, " at byte %lu", static_cast<unsigned long>(pos));
            error = std::string(what) + at;
        }
        return false;
    }
    void space() {
        while (pos < s.size() && (s[pos] == ' ' || s[pos] == '\t' || s[pos] == '\n' || s[pos] == '\r')) ++pos;
    }
    bool literal(const char* word) {
        const std::size_t n = std::strlen(word);
        if (s.compare(pos, n, word) != 0) return fail("unexpected text");
        pos += n;
        return true;
    }

    bool value(Json& out, int depth) {
        if (depth > kMaxDepth) return fail("nested too deeply");
        if (++values > kMaxValues) return fail("too many values");
        space();
        if (pos >= s.size()) return fail("unexpected end");
        const char c = s[pos];
        if (c == '{') return object(out, depth);
        if (c == '[') return array(out, depth);
        if (c == '"') {
            out.type_ = String;
            return string(out.string_);
        }
        if (c == 't') {
            out = Json::boolean(true);
            return literal("true");
        }
        if (c == 'f') {
            out = Json::boolean(false);
            return literal("false");
        }
        if (c == 'n') {
            out = Json();
            return literal("null");
        }
        return number(out);
    }

    bool object(Json& out, int depth) {
        out = Json::object();
        ++pos;  // {
        space();
        if (pos < s.size() && s[pos] == '}') {
            ++pos;
            return true;
        }
        for (;;) {
            space();
            if (pos >= s.size() || s[pos] != '"') return fail("expected a key");
            std::string key;
            if (!string(key)) return false;
            space();
            if (pos >= s.size() || s[pos] != ':') return fail("expected ':'");
            ++pos;
            out.items_.push_back(std::make_pair(key, Json()));
            if (!value(out.items_.back().second, depth + 1)) return false;
            space();
            if (pos < s.size() && s[pos] == ',') {
                ++pos;
                continue;
            }
            if (pos < s.size() && s[pos] == '}') {
                ++pos;
                return true;
            }
            return fail("expected ',' or '}'");
        }
    }

    bool array(Json& out, int depth) {
        out = Json::array();
        ++pos;  // [
        space();
        if (pos < s.size() && s[pos] == ']') {
            ++pos;
            return true;
        }
        for (;;) {
            out.items_.push_back(std::make_pair(std::string(), Json()));
            if (!value(out.items_.back().second, depth + 1)) return false;
            space();
            if (pos < s.size() && s[pos] == ',') {
                ++pos;
                continue;
            }
            if (pos < s.size() && s[pos] == ']') {
                ++pos;
                return true;
            }
            return fail("expected ',' or ']'");
        }
    }

    bool hex4(unsigned& v) {
        if (s.size() - pos < 4) return fail("short \\u escape");
        v = 0;
        for (int i = 0; i < 4; ++i) {
            const char c = s[pos++];
            v <<= 4;
            if (c >= '0' && c <= '9') v |= static_cast<unsigned>(c - '0');
            else if (c >= 'a' && c <= 'f') v |= static_cast<unsigned>(c - 'a' + 10);
            else if (c >= 'A' && c <= 'F') v |= static_cast<unsigned>(c - 'A' + 10);
            else return fail("bad \\u escape");
        }
        return true;
    }

    // One UTF-8 sequence starting at pos (copied to out); strict: no
    // overlong forms, no surrogates, nothing above U+10FFFF.
    bool utf8(std::string& out) {
        const unsigned char c = static_cast<unsigned char>(s[pos]);
        int n = 0;
        unsigned cp = 0, min = 0;
        if (c >= 0xC2 && c <= 0xDF) n = 1, cp = c & 0x1F, min = 0x80;
        else if (c >= 0xE0 && c <= 0xEF) n = 2, cp = c & 0x0F, min = 0x800;
        else if (c >= 0xF0 && c <= 0xF4) n = 3, cp = c & 0x07, min = 0x10000;
        else return fail("invalid UTF-8");
        if (s.size() - pos <= static_cast<std::size_t>(n)) return fail("cut UTF-8");
        for (int i = 1; i <= n; ++i) {
            const unsigned char d = static_cast<unsigned char>(s[pos + i]);
            if ((d & 0xC0) != 0x80) return fail("invalid UTF-8");
            cp = (cp << 6) | (d & 0x3F);
        }
        if (cp < min || cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF)) return fail("invalid UTF-8");
        out.append(s, pos, static_cast<std::size_t>(n) + 1);
        pos += static_cast<std::size_t>(n) + 1;
        return true;
    }

    bool string(std::string& out) {
        ++pos;  // "
        out.clear();
        for (;;) {
            if (pos >= s.size()) return fail("unterminated string");
            if (out.size() > kMaxString) return fail("string too long");
            const unsigned char c = static_cast<unsigned char>(s[pos]);
            if (c == '"') {
                ++pos;
                return true;
            }
            if (c < 0x20) return fail("control character in a string");
            if (c >= 0x80) {
                if (!utf8(out)) return false;
                continue;
            }
            if (c != '\\') {
                out += static_cast<char>(c);
                ++pos;
                continue;
            }
            if (++pos >= s.size()) return fail("unterminated escape");
            const char e = s[pos++];
            switch (e) {
                case '"': out += '"'; break;
                case '\\': out += '\\'; break;
                case '/': out += '/'; break;
                case 'b': out += '\b'; break;
                case 'f': out += '\f'; break;
                case 'n': out += '\n'; break;
                case 'r': out += '\r'; break;
                case 't': out += '\t'; break;
                case 'u': {
                    unsigned cp = 0;
                    if (!hex4(cp)) return false;
                    if (cp >= 0xDC00 && cp <= 0xDFFF) return fail("lone surrogate");
                    if (cp >= 0xD800 && cp <= 0xDBFF) {
                        unsigned low = 0;
                        if (s.compare(pos, 2, "\\u") != 0) return fail("lone surrogate");
                        pos += 2;
                        if (!hex4(low)) return false;
                        if (low < 0xDC00 || low > 0xDFFF) return fail("lone surrogate");
                        cp = 0x10000 + ((cp - 0xD800) << 10) + (low - 0xDC00);
                    }
                    putUtf8(out, cp);
                    break;
                }
                default: return fail("bad escape");
            }
        }
    }

    // RFC 8259's grammar exactly, then strtod on the matched text.
    bool number(Json& out) {
        const std::size_t start = pos;
        if (pos < s.size() && s[pos] == '-') ++pos;
        if (pos >= s.size()) return fail("expected a value");
        if (s[pos] == '0') {
            ++pos;
        } else if (s[pos] >= '1' && s[pos] <= '9') {
            while (pos < s.size() && s[pos] >= '0' && s[pos] <= '9') ++pos;
        } else {
            return fail("expected a value");
        }
        if (pos < s.size() && s[pos] == '.') {
            ++pos;
            if (pos >= s.size() || s[pos] < '0' || s[pos] > '9') return fail("bad number");
            while (pos < s.size() && s[pos] >= '0' && s[pos] <= '9') ++pos;
        }
        if (pos < s.size() && (s[pos] == 'e' || s[pos] == 'E')) {
            ++pos;
            if (pos < s.size() && (s[pos] == '+' || s[pos] == '-')) ++pos;
            if (pos >= s.size() || s[pos] < '0' || s[pos] > '9') return fail("bad number");
            while (pos < s.size() && s[pos] >= '0' && s[pos] <= '9') ++pos;
        }
        const std::string text = s.substr(start, pos - start);
        const double v = std::strtod(text.c_str(), 0);
        if (!std::isfinite(v)) return fail("number out of range");
        out = Json::number(v);
        return true;
    }
};

bool Json::parse(const std::string& text, Json& out, std::string& error) {
    out = Json();
    if (text.size() > kMaxText) {
        error = "JSON text too big (more than 4 MB)";
        return false;
    }
    Parser p(text);
    Json v;
    if (!p.value(v, 0)) {
        error = p.error;
        return false;
    }
    p.space();
    if (p.pos != text.size()) {
        p.fail("text after the end");
        error = p.error;
        return false;
    }
    out = v;
    error.clear();
    return true;
}

// ---------------------------------------------------------------- values --

Json Json::boolean(bool b) {
    Json j;
    j.type_ = Bool;
    j.bool_ = b;
    return j;
}

Json Json::number(double v) {
    Json j;
    j.type_ = Number;
    j.number_ = std::isfinite(v) ? v : 0;
    return j;
}

Json Json::string(const std::string& s) {
    Json j;
    j.type_ = String;
    j.string_ = s;
    return j;
}

Json Json::array() {
    Json j;
    j.type_ = Array;
    return j;
}

Json Json::object() {
    Json j;
    j.type_ = Object;
    return j;
}

const std::string& Json::text() const { return type_ == String ? string_ : emptyText(); }

const Json& Json::operator[](std::size_t i) const { return i < size() ? items_[i].second : nullJson(); }

const Json& Json::operator[](const std::string& key) const {
    if (type_ != Object) return nullJson();
    for (std::size_t i = 0; i < items_.size(); ++i)
        if (items_[i].first == key) return items_[i].second;
    return nullJson();
}

const std::string& Json::keyAt(std::size_t i) const {
    return type_ == Object && i < items_.size() ? items_[i].first : emptyText();
}

void Json::push(const Json& v) {
    if (type_ == Array) items_.push_back(std::make_pair(std::string(), v));
}

void Json::set(const std::string& key, const Json& v) {
    if (type_ != Object) return;
    for (std::size_t i = 0; i < items_.size(); ++i)
        if (items_[i].first == key) {
            items_[i].second = v;
            return;
        }
    items_.push_back(std::make_pair(key, v));
}

// ---------------------------------------------------------------- writer --

namespace {

void dumpString(const std::string& s, std::string& out) {
    out += '"';
    for (std::size_t i = 0; i < s.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(s[i]);
        if (c == '"') out += "\\\"";
        else if (c == '\\') out += "\\\\";
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else if (c == '\t') out += "\\t";
        else if (c < 0x20 || c == 0x7F) {
            char u[8];
            std::snprintf(u, sizeof u, "\\u%04x", static_cast<unsigned>(c));
            out += u;
        } else {
            out += static_cast<char>(c);
        }
    }
    out += '"';
}

}  // namespace

void Json::dumpTo(std::string& out) const {
    switch (type_) {
        case Null: out += "null"; break;
        case Bool: out += bool_ ? "true" : "false"; break;
        case Number: {
            char b[32];
            std::snprintf(b, sizeof b, "%.17g", number_);
            out += b;
            break;
        }
        case String: dumpString(string_, out); break;
        case Array:
        case Object: {
            out += type_ == Array ? '[' : '{';
            for (std::size_t i = 0; i < items_.size(); ++i) {
                if (i) out += ',';
                if (type_ == Object) {
                    dumpString(items_[i].first, out);
                    out += ':';
                }
                items_[i].second.dumpTo(out);
            }
            out += type_ == Array ? ']' : '}';
            break;
        }
    }
}

std::string Json::dump() const {
    std::string out;
    dumpTo(out);
    return out;
}

}  // namespace app
