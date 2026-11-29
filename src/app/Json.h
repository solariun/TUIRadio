// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Json.h
//  Layer:  Application (files from outside)
//
//  What this file does
//  -------------------
//  app::Json: a strict JSON reader (RFC 8259) and writer for the files other
//  programs make: SDR++'s band plans and bookmark lists (D38).
//
//      app::Json doc;
//      std::string error;
//      if (!app::Json::parse(text, doc, error)) { ... }
//      const app::Json& bands = doc["bands"];          // Null if missing
//      for (size_t i = 0; i < bands.size(); ++i) bands[i]["name"].text();
//
//  Bounded: at most kMaxText bytes of text, kMaxDepth levels, kMaxValues
//  values and kMaxString bytes per string; anything else (a trailing comma,
//  a comment, NaN, a lone surrogate, bytes after the end) refuses the whole
//  text.  Never throws, never recurses deeper than kMaxDepth.  Text is kept
//  as the file had it (valid UTF-8): clean it before showing or saving it.
// ============================================================================
#ifndef TUIRADIO_APP_JSON_H
#define TUIRADIO_APP_JSON_H

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace app {

class Json {
public:
    enum Type { Null, Bool, Number, String, Array, Object };

    static const std::size_t kMaxText = 4 * 1024 * 1024;
    static const int kMaxDepth = 64;
    static const std::size_t kMaxValues = 200000;
    static const std::size_t kMaxString = 64 * 1024;

    Json() : type_(Null), bool_(false), number_(0) {}
    static Json boolean(bool b);
    static Json number(double v);
    static Json string(const std::string& s);
    static Json array();
    static Json object();

    // The whole text as one value; false + error (and out Null) otherwise.
    static bool parse(const std::string& text, Json& out, std::string& error);
    // Compact text (strings escaped; numbers with 17 significant digits).
    std::string dump() const;

    Type type() const { return type_; }
    bool isNull() const { return type_ == Null; }
    bool isNumber() const { return type_ == Number; }
    bool isString() const { return type_ == String; }
    bool isArray() const { return type_ == Array; }
    bool isObject() const { return type_ == Object; }

    bool flag(bool fallback = false) const { return type_ == Bool ? bool_ : fallback; }
    double num(double fallback = 0) const { return type_ == Number ? number_ : fallback; }
    const std::string& text() const;  // "" unless a string

    // Arrays and objects: items in file order.
    std::size_t size() const { return type_ == Array || type_ == Object ? items_.size() : 0; }
    const Json& operator[](std::size_t i) const;           // Null past the end
    const Json& operator[](const std::string& key) const;  // the first with that key, else Null
    const Json& operator[](const char* key) const { return (*this)[std::string(key)]; }
    const std::string& keyAt(std::size_t i) const;         // objects: the i-th key

    // Building (export).
    void push(const Json& v);                         // arrays
    void set(const std::string& key, const Json& v);  // objects: replaces the key's value

private:
    struct Parser;
    Type type_;
    bool bool_;
    double number_;
    std::string string_;
    std::vector<std::pair<std::string, Json> > items_;  // arrays: empty keys
    void dumpTo(std::string& out) const;
};

}  // namespace app

#endif
