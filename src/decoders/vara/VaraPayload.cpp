// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraPayload.cpp
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  What a frame carries (VaraPayload.h): describe, broadcasts, connected
//  transmissions, chat messages, carried files, saving them.
//
//  How it fits in
//  --------------
//  C++11 port of the corresponding parts of vara_turbo_decode.py
//  (vara-by-ear, MIT).  The original reads text with Python regular
//  expressions; here each one is a small hand-written matcher that accepts
//  exactly what the expression accepts (its comment quotes the
//  expression).  Python's idea of whitespace (str.isspace on Latin-1) is
//  kept where the expressions use \s or strip().
//
//  Contributing
//  ------------
//  A matcher changed here must still match exactly what its quoted
//  expression matches: the scratch comparison feeds both the same frames
//  and messages.  Files are written only through writeFile(), which refuses
//  to follow a link and, for carried files, to replace anything.
// ============================================================================
#include "VaraPayload.h"

#include <algorithm>
#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include "VaraCore.h"
#include "VaraPhrases.h"

namespace dec {
namespace vara {

namespace {

// ----------------------------------------------------------- small helpers --

std::string format(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
std::string format(const char* fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    return buf;
}

std::string hexOf(const std::uint8_t* p, std::size_t n) {
    static const char digits[] = "0123456789abcdef";
    std::string out;
    out.reserve(2 * n);
    for (std::size_t i = 0; i < n; ++i) {
        out.push_back(digits[p[i] >> 4]);
        out.push_back(digits[p[i] & 15]);
    }
    return out;
}

std::string bytesOf(const std::vector<std::uint8_t>& v) { return std::string(v.begin(), v.end()); }

// Python's str.isspace for one Latin-1 character.
bool pySpace(unsigned char c) { return (c >= 9 && c <= 13) || (c >= 28 && c <= 32) || c == 0x85 || c == 0xA0; }
bool pySpace(char c) { return pySpace(static_cast<unsigned char>(c)); }
bool isDigit(char c) { return c >= '0' && c <= '9'; }
bool isUpper(char c) { return c >= 'A' && c <= 'Z'; }
bool isHex(char c) { return isDigit(c) || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'); }
// Python's str.isalpha for one Latin-1 character.
bool pyAlpha(unsigned char c) {
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == 0xAA || c == 0xB5 || c == 0xBA || (c >= 0xC0 && c != 0xD7 && c != 0xF7);
}

std::string pyStrip(const std::string& s) {
    std::size_t a = 0, b = s.size();
    while (a < b && pySpace(s[a])) ++a;
    while (b > a && pySpace(s[b - 1])) --b;
    return s.substr(a, b - a);
}
std::string pyRstrip(const std::string& s) {
    std::size_t b = s.size();
    while (b > 0 && pySpace(s[b - 1])) --b;
    return s.substr(0, b);
}
bool startsWithAt(const std::string& s, std::size_t at, const char* lit) {
    const std::size_t n = std::strlen(lit);
    return at <= s.size() && s.size() - at >= n && s.compare(at, n, lit) == 0;
}
bool endsWith(const std::string& s, const std::string& tail) {
    return s.size() >= tail.size() && s.compare(s.size() - tail.size(), tail.size(), tail) == 0;
}
std::string firstLine(const std::string& text) { return text.substr(0, text.find('\n')); }

// ---------------------------------------------------------------- frames --

struct Layout {
    unsigned control;
    std::size_t fieldLen;  // field = frame[0, fieldLen)
    bool full, hasNext, compressed;
    std::vector<std::uint8_t> payload;
};

bool layout(const std::vector<std::uint8_t>& frame, Layout& l) {
    if (frame.size() < 3) return false;
    l.control = frame[frame.size() - 3];
    l.fieldLen = frame.size() - 3;
    l.full = (l.control & 1) != 0;
    l.hasNext = (l.control & 2) != 0;
    l.compressed = (l.control & 0x20) != 0;
    std::size_t limit = l.fieldLen - (l.hasNext && l.fieldLen > 0 ? 1 : 0);
    if (!l.full) {  // the payload ends at the field's last 0x14 (none: no payload)
        std::size_t end = limit;
        while (end > 0 && frame[end - 1] != 0x14) --end;
        limit = end ? end - 1 : 0;
    }
    l.payload.assign(frame.begin(), frame.begin() + static_cast<std::ptrdiff_t>(limit));
    return true;
}

// Six bytes -> eight 6-bit codes, the first in the top bits.
void sixBitCodes(const std::uint8_t* p, int codes[8]) {
    std::uint64_t bits = 0;
    for (int i = 0; i < 6; ++i) bits = (bits << 8) | p[i];
    for (int i = 0; i < 8; ++i) codes[i] = static_cast<int>((bits >> (42 - 6 * i)) & 0x3F);
}

std::string callsignText(const int codes[8]) {
    std::string s;
    for (int i = 0; i < 7; ++i) {
        const int c = codes[i];
        if (c >= 1 && c <= 26) s.push_back(static_cast<char>('A' + c - 1));
        else if (c >= 27 && c <= 36) s.push_back(static_cast<char>('0' + c - 27));
    }
    return s;
}

}  // namespace

std::vector<std::uint8_t> payloadOf(const std::vector<std::uint8_t>& frame) {
    Layout l;
    return layout(frame, l) ? l.payload : std::vector<std::uint8_t>();
}

std::pair<std::string, int> unpackCallsign(const std::uint8_t* six) {
    int codes[8];
    sixBitCodes(six, codes);
    std::string call = callsignText(codes);
    const int ssid = codes[7] & 15, band = codes[7] >> 4;
    if (ssid) call += format("-%d", ssid);
    return std::make_pair(call, band == 1 ? 500 : band == 2 ? 2300 : band == 3 ? 2750 : 0);
}

std::string withNote(const std::string& text, const std::string& note) {
    const std::size_t nl = text.find('\n');
    if (nl == std::string::npos) return text + note;
    return text.substr(0, nl) + note + text.substr(nl);
}

double controlSpan(const std::string& text) {
    // r"format (\d)": the first "format " followed by a digit.
    int fmt = 0;
    for (std::size_t at = text.find("format "); at != std::string::npos; at = text.find("format ", at + 1))
        if (at + 7 < text.size() && isDigit(text[at + 7])) {
            fmt = text[at + 7] - '0';
            break;
        }
    const int symbols = fmt == 1 ? 15 : fmt == 2 ? 7 : 31;
    return symbols * 2048 / 48000.0;
}

std::string describe(const std::vector<std::uint8_t>& frame, const Phrases* phrases, bool show, bool raw) {
    Layout l;
    if (!layout(frame, l)) return format("%lu bytes, too short to be a data frame", static_cast<unsigned long>(frame.size()));
    std::string text = format("%lu bytes, checksum valid; control 0x%02x", static_cast<unsigned long>(frame.size()), l.control);
    if (l.compressed) text += " compressed";
    if (l.full) text += " full";
    const std::vector<std::uint8_t>& payload = l.payload;
    const unsigned nextLevel = l.fieldLen ? frame[l.fieldLen - 1] : 0;
    // The first data frame of a connection is a header: the caller's packed
    // callsign, a zero byte and a flags byte whose top bit is always set.
    if (payload.size() == 8 && l.hasNext && !l.compressed && payload[6] == 0 && (payload[7] & 0x80)) {
        int codes[8];
        sixBitCodes(&payload[0], codes);
        std::string call = callsignText(codes);
        const int ssid = codes[7] & 0x1F;
        call += ssid == 0 ? "" : ssid == 16 ? "-T" : ssid == 17 ? "-R" : ssid == 18 ? "-X" : ssid == 19 ? "-L" : format("-%d", ssid);
        const unsigned flags = payload[7];
        const unsigned c = (flags >> 1) & 3;
        text += "; connection header from " + call + format(", offering level %u; ", nextLevel) +
                ((flags & 1) ? "registered" : "not registered") + ", compression " +
                (c == 0 ? "off" : c == 1 ? "text" : c == 2 ? "files" : "unknown");
        if ((flags >> 4) & 3) text += format(", encryption setting %u", (flags >> 4) & 3);
    }
    if (raw) text += format("\n        raw frame (%lu bytes): ", static_cast<unsigned long>(frame.size())) + hexOf(&frame[0], frame.size());
    if (!show) return text;
    std::string shown;
    for (std::size_t i = 0; i < payload.size(); ++i) shown.push_back(payload[i] >= 0x20 && payload[i] < 0x7F ? static_cast<char>(payload[i]) : '.');
    text += format("\n        payload %lu bytes", static_cast<unsigned long>(payload.size())) +
            (l.compressed ? " (text-compressed, shown as sent)" : "") + ": " + hexOf(payload.empty() ? 0 : &payload[0], payload.size()) +
            "\n        as text: " + shown;
    if (l.compressed) {
        std::string expanded;
        bool whole = false;
        if (phrases && phrases->expand(payload.empty() ? 0 : &payload[0], payload.size(), expanded, whole)) {
            text += whole ? format("\n        expanded to %lu bytes: ", static_cast<unsigned long>(expanded.size()))
                          : format("\n        ONLY PARTLY EXPANDED (the phrase list lacks a code met after %lu bytes): ",
                                   static_cast<unsigned long>(expanded.size()));
            for (std::size_t i = 0; i < expanded.size(); ++i) {
                const unsigned char ch = static_cast<unsigned char>(expanded[i]);
                if (ch >= 0x20 && ch < 0x7F) text.push_back(static_cast<char>(ch));
                else if (ch == 13) text += "\\r";
                else if (ch == 10) text += "\\n";
                else text.push_back('.');
            }
        } else if (!phrases) {
            text += "\n        (no phrase list: learn it from lessons.flac first)";
        }
    }
    if (l.hasNext && l.fieldLen) text += format("\n        next level offered: %u", nextLevel);
    return text;
}

// ------------------------------------------------------------ broadcasts --

namespace {

struct NotBroadcast {};  // thrown where the original's unpacker meets ValueError / IndexError

// The body of a broadcast object, read most significant bit first.
class Bits {
public:
    explicit Bits(const std::uint8_t* p, std::size_t n) : at(0) {
        bits.reserve(8 * n);
        for (std::size_t i = 0; i < n; ++i)
            for (int k = 7; k >= 0; --k) bits.push_back(static_cast<std::uint8_t>((p[i] >> k) & 1));
        end = bits.size();
    }
    std::vector<std::uint8_t> bits;
    std::size_t at, end;

    std::uint32_t take(std::size_t width) {
        if (width > left() || width == 0) throw NotBroadcast();
        std::uint32_t v = 0;
        for (std::size_t i = 0; i < width; ++i) v = (v << 1) | bits[at + i];
        at += width;
        return v;
    }
    // Removes the trailing run of equal bits that fills the last byte.
    void stripPadding() {
        if (!end) return;
        const std::uint8_t pad = bits[end - 1];
        while (end > 0 && bits[end - 1] == pad) --end;
    }
    // Bits still to read (none once the padding stripped reaches back past them).
    std::size_t left() const { return end > at ? end - at : 0; }
};

std::string digits(std::uint32_t v, int width, std::size_t keep) { return format("%0*u", width, v).substr(0, keep); }

// One compact address of a broadcast object.
std::string address(Bits& b, std::size_t width) {
    static const std::string first = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789!:#$%&'()*+,-./;";
    const std::size_t general = 37;  // first[:37]: space, letters, digits
    const std::uint32_t code = b.take(6);
    if (code >= first.size()) throw NotBroadcast();
    const char c = first[code];
    const char* roots = "!:#$%";
    if (std::strchr(roots, c)) {
        static const char* names[] = {"WIDE", "PNW", "MW", "OR", "WA"};
        const std::string root = names[std::strchr(roots, c) - roots];
        const std::uint32_t digit = b.take(1) + 1;
        std::uint32_t suffix = b.take(1);
        if (c == '!') suffix = suffix * 10 + b.take(1);
        return suffix ? format("%s%u-%u", root.c_str(), digit, suffix) : format("%s%u", root.c_str(), digit);
    }
    if (c == '&') return "ALL";
    if (c == '\'') return "CQ";
    if (c == '(') return format("APIN%02u", b.take(4) + 20);
    if (c == ')') return format("APWW%02u", b.take(3) + 11);
    if (c == '*') return format("APDR%02u", b.take(5) + 16);
    if (c == '+') return "APBPQ1";
    if (c == ',') return "APJYC1";
    if (c == '-') return "APOPYT";
    if (c == '.') return "APU25N";
    if (c == '/') return "APVARA";
    std::string out = c == ';' ? std::string("AP") : std::string(1, c);
    while (out.size() < width) {
        const std::uint32_t g = b.take(6);
        if (g >= general) throw NotBroadcast();
        if (first[g] == ' ') break;
        out.push_back(first[g]);
    }
    if (c == ';') return out;
    const std::uint32_t ssid = b.take(4);
    return ssid ? out + format("-%u", ssid) : out;
}

// Seven-bit text, in which codes below 10 stand for whole words.
std::string sevenBitText(Bits& b, int kind) {
    static const char* words[] = {"", "/A=00", "VARA", "PinPoint", "HF ", "ack", "APRS", "ping{", "Digi", "Gate"};
    std::string out;
    while (b.left() >= 7) {
        const std::uint32_t v = b.take(7);
        if (v >= 32) {
            out.push_back(static_cast<char>(v));
        } else if (v < 10) {
            out += words[v];
            if (v == 1 && (kind == 2 || kind == 3)) out += digits(b.take(14), 4, 4);  // an altitude follows
        }
    }
    return out;
}

// APRS position (kinds 2 and 3), message (kind 4), then text.
std::string special(Bits& b, int kind, std::size_t width) {
    std::string out;
    if (kind == 2 || kind == 3) {
        out = kind == 2 ? std::string("!") : "@" + digits(b.take(20), 6, 6) + "h";
        const std::string lat = digits(b.take(20), 6, 6);
        out += lat.substr(0, 4) + "." + lat.substr(4);
        out += b.take(1) ? "N" : "S";
        if (b.take(1)) out.push_back("/\\IRVTDS"[b.take(3)]);
        else out.push_back(static_cast<char>(b.take(7)));
        const std::string lon = digits(b.take(21), 7, 7);
        out += lon.substr(0, 5) + "." + lon.substr(5);
        out += b.take(1) ? "W" : "E";
        out.push_back(static_cast<char>(b.take(7)));
    } else if (kind == 4) {
        std::string to = address(b, width);
        if (to.size() < 9) to.resize(9, ' ');
        out = ":" + to + ":";
    }
    return out + sevenBitText(b, kind);
}

std::string chars(Bits& b, std::size_t width) {
    std::string out;
    const std::size_t n = b.left() / width;
    for (std::size_t i = 0; i < n; ++i) out.push_back(static_cast<char>(b.take(width)));
    return out;
}

// r"[A-Z0-9]{1,3}[0-9][A-Z0-9]{0,3}[A-Z](-\d{1,2})?" over the whole name.
bool callsignLike(const std::string& name) {
    std::string base = name;
    const std::size_t dash = name.find('-');
    if (dash != std::string::npos) {
        const std::string ssid = name.substr(dash + 1);
        if (ssid.empty() || ssid.size() > 2 || !isDigit(ssid[0]) || (ssid.size() == 2 && !isDigit(ssid[1]))) return false;
        base = name.substr(0, dash);
    }
    const std::size_t n = base.size();
    for (std::size_t i = 0; i < n; ++i)
        if (!isUpper(base[i]) && !isDigit(base[i])) return false;
    if (n < 3 || !isUpper(base[n - 1])) return false;
    for (std::size_t lead = 1; lead <= 3; ++lead) {  // [A-Z0-9]{lead}, a digit, [A-Z0-9]{n - lead - 2}, a letter
        if (lead + 2 > n || n - lead - 2 > 3) continue;
        if (isDigit(base[lead])) return true;
    }
    return false;
}

// Python's str.upper for what beaconTag compares (ASCII; the sharp s grows to "SS").
std::string pyUpper(const std::string& s) {
    std::string out;
    for (std::size_t i = 0; i < s.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(s[i]);
        if (c >= 'a' && c <= 'z') out.push_back(static_cast<char>(c - 32));
        else if (c == 0xDF) out += "SS";
        else out.push_back(static_cast<char>(c));  // other letters stay outside ASCII, which is all that matters here
    }
    return out;
}

}  // namespace

bool unpackBroadcast(const std::vector<std::uint8_t>& obj, int command, Broadcast& out) {
    out = Broadcast();
    if (obj.empty()) return false;
    try {
        Bits b(obj.data() + 1, obj.size() - 1);
        if (command == 2) {  // a raw payload: seven-bit or eight-bit characters
            if (obj[0] & 1) {
                b.stripPadding();
                out.text = chars(b, 7);
            } else {
                out.text.assign(obj.begin() + 1, obj.end());
            }
            return true;
        }
        const std::size_t width = command == 1 ? 7 : 6;
        const int count = (obj[0] & 8) ? (obj[0] & 7) + 1 : 0;
        std::vector<bool> repeated;
        for (int i = 0; i < count; ++i) repeated.push_back(b.take(1) != 0);
        out.addressed = true;
        out.to = address(b, width);
        out.source = address(b, width);
        const bool ap = out.to.compare(0, 2, "AP") == 0;
        if (count && ap && b.take(1)) {  // a standard path: WIDEn-1 and the like
            const std::uint32_t region = b.take(3);
            if (!region) return false;
            static const char* roots[] = {"WIDE", "PNW", "MW", "OR", "WA", "", ""};
            for (int i = 0; i < count; ++i) out.via.push_back(format("%s%d-1", roots[region - 1], i + 1));
        } else {
            for (int i = 0; i < count; ++i) out.via.push_back(address(b, width));
        }
        for (int i = 0; i < count; ++i)
            if (repeated[static_cast<std::size_t>(i)]) out.via[static_cast<std::size_t>(i)] += "*";
        const std::uint32_t kind = b.take(ap ? 3 : 1);
        if (kind == 5) return false;
        if (kind == 6) {  // third party
            std::string text = "}" + address(b, width);
            text += ">" + address(b, width);
            text += ",TCPIP," + address(b, width) + "*:";
            const std::uint32_t k = b.take(2);
            out.text = text + special(b, k == 3 ? 0 : static_cast<int>(k) + 2, width);
            return true;
        }
        if (kind == 2 || kind == 3 || kind == 4) {
            out.text = special(b, static_cast<int>(kind), width);
            return true;
        }
        if (kind == 0 || kind == 7) {
            b.stripPadding();
            out.text = chars(b, 7);
            return true;
        }
        out.text = chars(b, 8);
        return true;
    } catch (const NotBroadcast&) {
        out = Broadcast();
        return false;
    }
}

std::vector<std::string> beaconTag(const std::string& tagIn) {
    std::string tag = pyUpper(tagIn);
    if (tag.size() < 2) tag.resize(2, ' ');
    const char t0 = tag[0], t1 = tag[1];
    const int bits = (t1 >= 'A' && t1 <= 'P') ? t1 - 'A' : 0;
    const int rank = (t0 >= '0' && t0 <= '3') ? t0 - '0' : (t0 >= 'A' && t0 <= 'D') ? t0 - 'A' : 0;
    std::vector<std::string> words;
    if (bits & 1) words.push_back("EmComm");
    if (bits & 2) words.push_back("email gateway");
    if (bits & 4) words.push_back("AI gateway");
    if (bits & 8) words.push_back("BBS");
    if ((t0 >= 'A' && t0 <= 'D') || t0 == 'Z') words.push_back("scanning bands");
    static const char* ranks[] = {"", "Master", "Elite", "Elite and EmComm Specialist"};
    if (rank) words.push_back(ranks[rank]);
    return words;
}

bool describeBroadcast(const Broadcast& bc, std::string& line) {
    const std::string& text = bc.text;
    std::size_t plain = 0;
    for (std::size_t i = 0; i < text.size(); ++i) plain += (static_cast<unsigned char>(text[i]) >= 32 && static_cast<unsigned char>(text[i]) < 127);
    const bool readable = static_cast<double>(plain) >= 0.9 * static_cast<double>(text.size() > 1 ? text.size() : 1);
    if (!bc.addressed) {
        // A chat program's fixed 20-character records: kind, two characters,
        // locator, callsign, four more.
        // r"([12])(..)([A-R]{2}[0-9]{2}[A-Xa-x ]{2})(.{7})(.{4})"
        bool record = text.size() == 20 && text.find('\n') == std::string::npos && (text[0] == '1' || text[0] == '2');
        if (record) {
            for (int i = 3; i < 5; ++i) record = record && text[i] >= 'A' && text[i] <= 'R';
            for (int i = 5; i < 7; ++i) record = record && isDigit(text[i]);
            for (int i = 7; i < 9; ++i)
                record = record && ((text[i] >= 'A' && text[i] <= 'X') || (text[i] >= 'a' && text[i] <= 'x') || text[i] == ' ');
        }
        if (record && callsignLike(pyStrip(text.substr(9, 7)))) {
            const std::string tag = text.substr(1, 2), grid = text.substr(3, 6), call = text.substr(9, 7), extra = text.substr(16, 4);
            std::string about;
            if (text[0] == '1') {
                if (!pyStrip(tag).empty()) about = ", slot " + pyStrip(tag);
            } else {
                const std::vector<std::string> words = beaconTag(tag);
                for (std::size_t i = 0; i < words.size(); ++i) about += ", " + words[i];
            }
            line = std::string(text[0] == '1' ? "CQ" : "beacon") + " from " + pyStrip(call) + " in " + pyStrip(grid) + about;
            if (!pyStrip(extra).empty()) line += " [" + pyStrip(extra) + "]";
            line = printable(line);
            return true;
        }
        bool alpha = false;
        for (std::size_t i = 0; i < text.size() && !alpha; ++i) alpha = pyAlpha(static_cast<unsigned char>(text[i]));
        if (readable && pyStrip(text).size() >= 4 && alpha) {
            line = printable("broadcast: " + pyRstrip(text));
            return true;
        }
        return false;
    }
    std::string source = bc.source;
    while (!source.empty() && source[source.size() - 1] == '*') source.erase(source.size() - 1);
    if (!(readable && callsignLike(source))) return false;
    line = bc.source + " to " + bc.to;
    if (!bc.via.empty()) {
        line += " via ";
        for (std::size_t i = 0; i < bc.via.size(); ++i) line += (i ? "," : "") + bc.via[i];
    }
    line = printable(line + ": " + pyRstrip(text));
    return true;
}

std::vector<Event> readBroadcasts(const std::vector<Event>& events) {
    std::vector<Event> out;
    out.reserve(events.size());
    bool holding = false;
    std::vector<std::uint8_t> held;
    unsigned nibble = 0;
    int lastCommand = 2;
    for (std::size_t i = 0; i < events.size(); ++i) {
        const Event& e = events[i];
        if (e.kind == "control") holding = false;  // an announcement starts a new object
        if (e.kind != "data" || e.bandwidth != 500 || (e.level != 1 && e.level != 2 && e.level != 4) || e.bytes.size() < 3) {
            out.push_back(e);
            continue;
        }
        const std::vector<std::uint8_t>& frame = e.bytes;
        const std::size_t fieldLen = frame.size() - 3;
        std::size_t blockLen = fieldLen;
        if (!(frame[frame.size() - 3] & 1)) {  // up to the field's last 0x14 (here the "next level" byte stays in)
            std::size_t end = fieldLen;
            while (end > 0 && frame[end - 1] != 0x14) --end;
            blockLen = end ? end - 1 : 0;
        }
        const std::vector<std::uint8_t> block(frame.begin(), frame.begin() + static_cast<std::ptrdiff_t>(blockLen));
        std::string note;
        bool noted = false;
        if (!block.empty()) {
            Broadcast got;
            if (holding) {
                held.insert(held.end(), block.begin() + 1, block.end());
                if (!(block[0] & 0x80)) {  // the last block: its header byte heads the object
                    std::vector<std::uint8_t> obj(1, block[0]);
                    obj.insert(obj.end(), held.begin() + 1, held.end());
                    holding = false;
                    if ((crc16(obj.data(), obj.size()) >> 12) == nibble) {
                        int command = (obj[0] >> 4) & 3;
                        command = command == 3 ? lastCommand : command;
                        noted = unpackBroadcast(obj, command, got) && describeBroadcast(got, note);
                        lastCommand = command;
                    }
                }
            } else if ((block[0] & 0x80) && block.size() > 2) {
                // The first of several blocks: its second byte carries the top
                // nibble of the whole object's checksum.
                holding = true;
                held.assign(1, block[0]);
                held.insert(held.end(), block.begin() + 2, block.end());
                nibble = block[1] >> 4;
                note = "first block of a longer broadcast";
                noted = true;
            } else {
                int command = (block[0] >> 4) & 3;
                command = command == 3 ? lastCommand : command;
                noted = unpackBroadcast(block, command, got) && describeBroadcast(got, note);
                if (noted) lastCommand = command;
            }
        }
        out.push_back(e);
        if (noted) out.back().text = withNote(e.text, "; " + note);
    }
    return out;
}

// --------------------------------------------------------- transmissions --

namespace {

// r"control frame  WORD\b"
bool controlSays(const std::string& line, const char* word) {
    const std::string lit = std::string("control frame  ") + word;
    for (std::size_t at = line.find(lit); at != std::string::npos; at = line.find(lit, at + 1)) {
        const std::size_t after = at + lit.size();
        if (after >= line.size()) return true;
        const char c = line[after];
        if (!(isDigit(c) || isUpper(c) || (c >= 'a' && c <= 'z') || c == '_' || static_cast<unsigned char>(c) >= 0x80)) return true;
    }
    return false;
}

// re.sub(r"  \[[^\]]+\]", "", line): the bracketed receiver notes.
std::string withoutBracketNotes(const std::string& s) {
    std::string out;
    std::size_t i = 0;
    while (i < s.size()) {
        if (startsWithAt(s, i, "  [")) {
            const std::size_t close = s.find(']', i + 3);
            if (close != std::string::npos && close > i + 3) {
                i = close + 1;
                continue;
            }
        }
        out.push_back(s[i++]);
    }
    return out;
}

// r"; ((?:CQ|beacon) from .*|\S+ to \S+.*: .*|broadcast: .*)$": what a
// broadcast's note says, from the first "; " that starts one.
bool broadcastSaid(const std::string& s, std::string& said) {
    for (std::size_t at = s.find("; "); at != std::string::npos; at = s.find("; ", at + 1)) {
        const std::string r = s.substr(at + 2);
        bool ok = startsWithAt(r, 0, "CQ from ") || startsWithAt(r, 0, "beacon from ") || startsWithAt(r, 0, "broadcast: ");
        if (!ok) {
            std::size_t k = 0;
            while (k < r.size() && !pySpace(r[k])) ++k;
            if (k > 0 && startsWithAt(r, k, " to ") && k + 4 < r.size() && !pySpace(r[k + 4]))
                ok = r.find(": ", k + 5) != std::string::npos;
        }
        if (ok && r.find('\n') == std::string::npos) {
            said = r;
            return true;
        }
    }
    return false;
}

// r"connection header from (\S+?),"
bool headerCaller(const std::string& s, std::string& caller) {
    static const char lit[] = "connection header from ";
    for (std::size_t at = s.find(lit); at != std::string::npos; at = s.find(lit, at + 1)) {
        const std::size_t j = at + sizeof lit - 1;
        if (j >= s.size() || pySpace(s[j])) continue;
        for (std::size_t k = j + 1; k < s.size(); ++k) {
            if (s[k] == ',') {
                caller = s.substr(j, k - j);
                return true;
            }
            if (pySpace(s[k])) break;
        }
    }
    return false;
}

}  // namespace

void transmissions(const std::vector<Event>& events, const Phrases* phrases, std::vector<Transmission>& runsOut,
                   std::vector<HeardBroadcast>& broadcasts) {
    std::vector<Transmission> runs;
    broadcasts.clear();
    bool haveLastEnd = false, haveLastPayload = false;
    double lastEnd = 0;
    std::vector<std::uint8_t> lastPayload;
    bool acknowledged = false, refused = false;  // an ACK, or a NACK, was heard since the last data frame
    for (std::size_t i = 0; i < events.size(); ++i) {
        const Event& e = events[i];
        const std::string first = firstLine(e.text);
        if (e.kind == "control" && controlSays(first, "ACK")) acknowledged = true;
        if (e.kind == "control" && controlSays(first, "NACK")) refused = true;
        if (e.kind != "data") continue;
        std::string said;
        if (broadcastSaid(withoutBracketNotes(first), said)) {
            HeardBroadcast h;
            h.when = e.when;
            h.text = said;
            broadcasts.push_back(h);
            continue;
        }
        if (first.find("first block of a longer broadcast") != std::string::npos) continue;
        Layout l;
        if (!layout(e.bytes, l)) continue;
        std::string caller;
        const bool header = headerCaller(first, caller);
        if (header || runs.empty() || e.when - lastEnd > 30.0) {
            Transmission t;
            t.start = e.when;
            t.caller = header ? caller : std::string();
            runs.push_back(t);
            haveLastPayload = false;
        }
        Transmission& current = runs.back();
        // Frames carry no number.  A frame is sent again only in a later turn,
        // after the other station did not acknowledge it.  So the same bytes
        // straight after, or after an acknowledgement, are new data; after a
        // refusal they are a repeat.  After a pause in which neither was heard
        // it cannot be told: the frame is left out, and remembered as one that
        // may belong in, so that a file's checksum can settle it.
        const bool same = haveLastPayload && l.payload == lastPayload && haveLastEnd && e.when - lastEnd > 1.0 && !acknowledged;
        const bool unsure = same && !refused;
        lastEnd = e.when + e.span;
        haveLastEnd = true;
        acknowledged = refused = false;
        if (header || l.payload.empty()) continue;
        std::string piece = bytesOf(l.payload);
        if (l.compressed && phrases) {
            std::string expanded;
            bool whole = false;
            if (phrases->expand(&l.payload[0], l.payload.size(), expanded, whole) && whole) piece = expanded;
        }
        if (same) {
            if (unsure) current.unsure.push_back(std::make_pair(current.data.size(), piece));
            continue;
        }
        lastPayload = l.payload;
        haveLastPayload = true;
        current.data += piece;
        current.frames += 1;
    }
    runsOut.clear();
    for (std::size_t i = 0; i < runs.size(); ++i)
        if (!runs[i].data.empty()) runsOut.push_back(runs[i]);
}

void readings(const Transmission& run, const std::function<bool(const std::string&)>& use, std::size_t limit) {
    if (!use(run.data)) return;
    const std::size_t m = run.unsure.size();
    std::size_t tried = 1;
    for (std::size_t count = 1; count <= m; ++count) {
        std::vector<std::size_t> chosen(count);  // combinations in lexicographic order
        for (std::size_t i = 0; i < count; ++i) chosen[i] = i;
        for (;;) {
            if (tried >= limit) return;
            std::string data = run.data;
            for (std::size_t k = count; k-- > 0;) {  // from the end, so earlier places stay right
                const std::pair<std::size_t, std::string>& u = run.unsure[chosen[k]];
                data.insert(std::min(u.first, data.size()), u.second);
            }
            ++tried;
            if (!use(data)) return;
            std::size_t i = count;
            while (i > 0 && chosen[i - 1] == m - count + i - 1) --i;
            if (i == 0) break;
            ++chosen[i - 1];
            for (std::size_t j = i; j < count; ++j) chosen[j] = chosen[j - 1] + 1;
        }
    }
}

// ------------------------------------------------------------------ chat --

std::vector<std::string> chatMessages(const std::string& text) {
    std::vector<std::string> out;
    std::size_t at = 0;
    while (at < text.size()) {
        // r"(\d{1,8}) " at the start of text[at:at + 10]
        std::size_t k = at;
        while (k < text.size() && k < at + 10 && isDigit(text[k])) ++k;
        const std::size_t count = k - at;
        if (count < 1 || count > 8 || k >= text.size() || k >= at + 10 || text[k] != ' ') break;
        const std::size_t size = static_cast<std::size_t>(std::strtoul(text.substr(at, count).c_str(), 0, 10));
        const std::size_t begin = k + 1;
        out.push_back(begin < text.size() ? text.substr(begin, size) : std::string());
        at = begin + size;
    }
    if (at < text.size() && !pyStrip(text.substr(at)).empty()) out.push_back(text.substr(at));  // not framed, or the framing was lost
    return out;
}

namespace {

struct Tag {
    const char* name;
    const char* meaning;
};
const Tag kChatTags[] = {{"Q", "asks to move off the calling frequency"},
                         {"QSYR", "accepted the move"},
                         {"QSYJ", "declined the move"},
                         {"QJO", "declined the move"},
                         {"TL", "has moved; talk now"},
                         {"QSYU", "asks to move up 750 Hz"},
                         {"QSYD", "asks to move down 750 Hz"},
                         {"SR", "asks for a signal report"},
                         {"SNRR", "asks for a signal report"},
                         {"VER", "asks for the software version"},
                         {"INFO", "asks for station info"},
                         {"INFOJ", "declined to send info"},
                         {"SQ", "asks which services are offered"},
                         {"IE", "is idle and will disconnect"},
                         {"AE", "is away and will disconnect"},
                         {"AWAY", "is away"},
                         {"AWQ", "is away"},
                         {"DISC", "will disconnect"},
                         {"VW", "has mail waiting"},
                         {"SFRD", "is ready for the file"},
                         {"SFAB", "stopped the file transfer"},
                         {"BL", "file list"}};
const Tag kChatValues[] = {{"S", "services: "}, {"FC", "full callsign "}, {"NAME", "name "}, {"QTH", "location "}, {"LOC", "locator "}};

bool isBase64Char(char c) {
    return isUpper(c) || (c >= 'a' && c <= 'z') || isDigit(c) || c == '+' || c == '/' || c == '=';
}

// One tag of a chat message at text[i] (the alternatives of the original's
// expression, in its order).  Returns its end, or 0 when none matches;
// the meaning goes to notes.
std::size_t chatTag(const std::string& t, std::size_t i, std::vector<std::string>& notes) {
    const std::size_t n = t.size();
    // <SF:(?P<file>[^<>|]+\|\d+\|[0-9A-Fa-f]{32})>
    if (startsWithAt(t, i, "<SF:")) {
        std::size_t k = i + 4;
        while (k < n && t[k] != '<' && t[k] != '>' && t[k] != '|') ++k;
        const std::size_t nameEnd = k;
        if (k > i + 4 && k < n && t[k] == '|') {
            std::size_t d = k + 1;
            while (d < n && isDigit(t[d])) ++d;
            if (d > k + 1 && d < n && t[d] == '|' && n - (d + 1) >= 33) {
                bool hex = true;
                for (std::size_t h = d + 1; h < d + 33 && hex; ++h) hex = isHex(t[h]);
                if (hex && t[d + 33] == '>') {
                    std::string name = t.substr(i + 4, nameEnd - i - 4);
                    if (endsWith(name, ".VarAC_gzip")) name.resize(name.size() - 11);
                    notes.push_back("sends a file: " + name + ", " + t.substr(k + 1, d - k - 1) + " bytes packed");
                    return d + 34;
                }
            }
        }
    }
    // <SFB>(?P<body>[A-Za-z0-9+/=\s]*)
    if (startsWithAt(t, i, "<SFB>")) {
        std::size_t k = i + 5;
        while (k < n && (isBase64Char(t[k]) || pySpace(t[k]))) ++k;
        notes.push_back(format("file contents (%lu characters)", static_cast<unsigned long>(k - i - 5)));
        return k;
    }
    // <QSYF>(?P<freq>\d+)</QSYF>
    if (startsWithAt(t, i, "<QSYF>")) {
        std::size_t k = i + 6;
        while (k < n && isDigit(t[k])) ++k;
        if (k > i + 6 && startsWithAt(t, k, "</QSYF>")) {
            const double hz = std::strtod(t.substr(i + 6, k - i - 6).c_str(), 0);
            notes.push_back(format("asks to move to %.4f MHz", hz / 1e6));
            return k + 7;
        }
    }
    // <R(?P<report>[+-]?\d{1,2})>
    if (startsWithAt(t, i, "<R")) {
        std::size_t k = i + 2;
        if (k < n && (t[k] == '+' || t[k] == '-')) ++k;
        std::size_t d = k;
        while (d < n && d < k + 3 && isDigit(t[d])) ++d;
        if (d > k && d - k <= 2 && d < n && t[d] == '>') {
            notes.push_back("signal report " + t.substr(i + 2, d - i - 2) + " dB");
            return d + 1;
        }
    }
    // <(?P<name>[A-Z]{1,6})(?::(?P<value>[^>]*))?>
    if (i < n && t[i] == '<') {
        std::size_t k = i + 1;
        while (k < n && isUpper(t[k])) ++k;
        const std::size_t len = k - i - 1;
        if (len >= 1 && len <= 6 && k < n) {
            const std::string name = t.substr(i + 1, len);
            std::string value;
            std::size_t end = 0;
            if (t[k] == ':') {
                const std::size_t close = t.find('>', k + 1);
                if (close != std::string::npos) {
                    value = t.substr(k + 1, close - k - 1);
                    end = close + 1;
                }
            } else if (t[k] == '>') {
                end = k + 1;
            }
            if (end) {
                std::string note;
                bool known = false;
                for (std::size_t v = 0; v < sizeof kChatValues / sizeof kChatValues[0] && !known; ++v)
                    if (name == kChatValues[v].name) {
                        note = kChatValues[v].meaning + (value.empty() ? std::string("none") : value);
                        known = true;
                    }
                for (std::size_t v = 0; v < sizeof kChatTags / sizeof kChatTags[0] && !known; ++v)
                    if (name == kChatTags[v].name) {
                        note = kChatTags[v].meaning;
                        known = true;
                    }
                if (!known) note = "<" + name + (value.empty() ? std::string() : ":" + value) + ">";
                if (!value.empty() && name == "BL") note += ": " + value;
                notes.push_back(note);
                return end;
            }
        }
    }
    return 0;
}

}  // namespace

void readChat(const std::string& message, std::vector<std::string>& notes, std::string& text) {
    notes.clear();
    if (message.find("&IT&") != std::string::npos) notes.push_back("is typing");
    // message.replace("&IT&", "") then re.sub(r"&L[^&\s]*&?", "", ...)
    std::string m;
    for (std::size_t i = 0; i < message.size();) {
        if (startsWithAt(message, i, "&IT&")) i += 4;
        else m.push_back(message[i++]);
    }
    std::string s;
    for (std::size_t i = 0; i < m.size();) {
        if (startsWithAt(m, i, "&L")) {
            std::size_t k = i + 2;
            while (k < m.size() && m[k] != '&' && !pySpace(m[k])) ++k;
            if (k < m.size() && m[k] == '&') ++k;
            i = k;
            continue;
        }
        s.push_back(m[i++]);
    }
    std::string left;
    for (std::size_t i = 0; i < s.size();) {
        const std::size_t end = s[i] == '<' ? chatTag(s, i, notes) : 0;
        if (end) i = end;
        else left.push_back(s[i++]);
    }
    text = pyStrip(left);
}

std::vector<ConversationLine> conversation(const Transmission& run, std::size_t limit) {
    std::vector<ConversationLine> lines;
    const std::vector<std::string> messages = chatMessages(run.data);
    for (std::size_t i = 0; i < messages.size(); ++i) {
        std::vector<std::string> notes;
        std::string text;
        readChat(messages[i], notes, text);
        std::string shown;
        for (std::size_t k = 0; k < text.size(); ++k) {
            const unsigned char c = static_cast<unsigned char>(text[k]);
            if (c == '\r' && k + 1 < text.size() && text[k + 1] == '\n') {
                shown += " / ";
                ++k;
            } else if (c == '\r' || c == '\n') {
                shown += " / ";
            } else {
                shown.push_back(c >= 32 && c < 127 ? static_cast<char>(c) : '.');
            }
        }
        for (std::size_t k = 0; k < notes.size(); ++k) {
            ConversationLine l;
            l.note = true;
            l.line = printable(notes[k]);
            lines.push_back(l);
        }
        if (!shown.empty()) {
            ConversationLine l;
            l.note = false;
            l.line = shown.size() > limit ? shown.substr(0, limit) + "\xE2\x80\xA6" : shown;
            lines.push_back(l);
        }
    }
    return lines;
}

// ------------------------------------------------------------------ files --

namespace {

// MD5 (RFC 1321), for the checksum a carried file's header gives.
std::string md5Hex(const std::string& msg) {
    static const std::uint32_t K[64] = {
        0xd76aa478, 0xe8c7b756, 0x242070db, 0xc1bdceee, 0xf57c0faf, 0x4787c62a, 0xa8304613, 0xfd469501, 0x698098d8, 0x8b44f7af, 0xffff5bb1,
        0x895cd7be, 0x6b901122, 0xfd987193, 0xa679438e, 0x49b40821, 0xf61e2562, 0xc040b340, 0x265e5a51, 0xe9b6c7aa, 0xd62f105d, 0x02441453,
        0xd8a1e681, 0xe7d3fbc8, 0x21e1cde6, 0xc33707d6, 0xf4d50d87, 0x455a14ed, 0xa9e3e905, 0xfcefa3f8, 0x676f02d9, 0x8d2a4c8a, 0xfffa3942,
        0x8771f681, 0x6d9d6122, 0xfde5380c, 0xa4beea44, 0x4bdecfa9, 0xf6bb4b60, 0xbebfbc70, 0x289b7ec6, 0xeaa127fa, 0xd4ef3085, 0x04881d05,
        0xd9d4d039, 0xe6db99e5, 0x1fa27cf8, 0xc4ac5665, 0xf4292244, 0x432aff97, 0xab9423a7, 0xfc93a039, 0x655b59c3, 0x8f0ccc92, 0xffeff47d,
        0x85845dd1, 0x6fa87e4f, 0xfe2ce6e0, 0xa3014314, 0x4e0811a1, 0xf7537e82, 0xbd3af235, 0x2ad7d2bb, 0xeb86d391};
    static const int R[64] = {7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 5, 9,  14, 20, 5, 9,  14, 20, 5, 9,  14, 20, 5, 9,  14, 20,
                              4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21};
    std::uint32_t h[4] = {0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476};
    std::string m = msg;
    const std::uint64_t bitLen = static_cast<std::uint64_t>(msg.size()) * 8;
    m.push_back(static_cast<char>(0x80));
    while (m.size() % 64 != 56) m.push_back(0);
    for (int i = 0; i < 8; ++i) m.push_back(static_cast<char>((bitLen >> (8 * i)) & 0xFF));
    for (std::size_t off = 0; off < m.size(); off += 64) {
        std::uint32_t w[16];
        for (int i = 0; i < 16; ++i) {
            const unsigned char* p = reinterpret_cast<const unsigned char*>(m.data()) + off + 4 * i;
            w[i] = p[0] | (p[1] << 8) | (p[2] << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
        }
        std::uint32_t a = h[0], b = h[1], c = h[2], d = h[3];
        for (int i = 0; i < 64; ++i) {
            std::uint32_t f;
            int g;
            if (i < 16) f = (b & c) | (~b & d), g = i;
            else if (i < 32) f = (d & b) | (~d & c), g = (5 * i + 1) % 16;
            else if (i < 48) f = b ^ c ^ d, g = (3 * i + 5) % 16;
            else f = c ^ (b | ~d), g = (7 * i) % 16;
            const std::uint32_t tmp = d;
            d = c;
            c = b;
            const std::uint32_t x = a + f + K[i] + w[g];
            b = b + ((x << R[i]) | (x >> (32 - R[i])));
            a = tmp;
        }
        h[0] += a, h[1] += b, h[2] += c, h[3] += d;
    }
    std::string out;
    for (int i = 0; i < 4; ++i) out += format("%02X%02X%02X%02X", h[i] & 0xFF, (h[i] >> 8) & 0xFF, (h[i] >> 16) & 0xFF, h[i] >> 24);
    return out;
}

int base64Value(unsigned char c) {
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '+') return 62;
    if (c == '/') return 63;
    return -1;
}

// base64.b64decode as Python 3.9's binascii reads it (not strict): letters
// outside the alphabet are skipped, '=' ends the data once a quad is
// complete enough, a lone leftover character is an error.  Non-ASCII input
// is an error too (the original passes a str).
bool base64Decode(const std::string& s, std::string& out) {
    out.clear();
    for (std::size_t i = 0; i < s.size(); ++i)
        if (static_cast<unsigned char>(s[i]) > 0x7F) return false;
    int quad = 0, leftbits = 0;
    std::uint32_t leftchar = 0;
    for (std::size_t i = 0; i < s.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(s[i]);
        if (c == '\r' || c == '\n' || c == ' ') continue;
        if (c == '=') {
            // The next character binascii counts as valid ('=' among them).
            int next = -1;
            for (std::size_t j = i + 1; j < s.size(); ++j) {
                const unsigned char d = static_cast<unsigned char>(s[j]);
                if (base64Value(d) >= 0 || d == '=') {
                    next = d;
                    break;
                }
            }
            if (quad < 2 || (quad == 2 && next != '=')) continue;
            leftbits = 0;
            break;
        }
        const int v = base64Value(c);
        if (v < 0) continue;
        quad = (quad + 1) & 3;
        leftchar = (leftchar << 6) | static_cast<std::uint32_t>(v);
        leftbits += 6;
        if (leftbits >= 8) {
            leftbits -= 8;
            out.push_back(static_cast<char>((leftchar >> leftbits) & 0xFF));
            leftchar &= (1u << leftbits) - 1;
        }
    }
    return leftbits == 0;
}

// The original's cleaning of a sent name: the last path part, without
// <>:"/\|?* and control characters, without leading or trailing dots and
// spaces, and without the chat program's ".VarAC_gzip".
std::string cleanSentName(const std::string& raw) {
    std::size_t cut = raw.find_last_of("/\\");
    const std::string last = cut == std::string::npos ? raw : raw.substr(cut + 1);
    std::string name;
    for (std::size_t i = 0; i < last.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(last[i]);
        if (c < 0x20 || c == 0x7F || std::strchr("<>:\"/\\|?*", c)) continue;
        name.push_back(static_cast<char>(c));
    }
    std::size_t a = 0, b = name.size();
    while (a < b && (name[a] == '.' || name[a] == ' ')) ++a;
    while (b > a && (name[b - 1] == '.' || name[b - 1] == ' ')) --b;
    name = name.substr(a, b - a);
    if (name.empty()) name = "file";
    std::string lower = name;
    for (std::size_t i = 0; i < lower.size(); ++i)
        if (lower[i] >= 'A' && lower[i] <= 'Z') lower[i] = static_cast<char>(lower[i] + 32);
    if (endsWith(lower, ".varac_gzip")) {
        name.resize(name.size() - 11);
        if (name.empty()) name = "file";
    }
    return name;
}

}  // namespace

std::vector<CarriedFile> filesIn(const std::string& text) {
    std::vector<CarriedFile> out;
    const std::size_t n = text.size();
    // r"<SF:([^|<>]{1,255})\|(\d{1,9})\|([0-9A-Fa-f]{32})>", each in turn
    std::size_t from = 0;
    for (;;) {
        const std::size_t at = text.find("<SF:", from);
        if (at == std::string::npos) break;
        from = at + 1;
        std::size_t k = at + 4;
        while (k < n && text[k] != '|' && text[k] != '<' && text[k] != '>') ++k;
        if (k == at + 4 || k - at - 4 > 255 || k >= n || text[k] != '|') continue;
        std::size_t d = k + 1;
        while (d < n && isDigit(text[d])) ++d;
        if (d == k + 1 || d - k - 1 > 9 || d >= n || text[d] != '|' || n - (d + 1) < 33) continue;
        bool hex = true;
        for (std::size_t h = d + 1; h < d + 33 && hex; ++h) hex = isHex(text[h]);
        if (!hex || text[d + 33] != '>') continue;
        const std::size_t headerEnd = d + 34;
        from = headerEnd;
        CarriedFile f;
        f.name = cleanSentName(text.substr(at + 4, k - at - 4));
        const unsigned long size = std::strtoul(text.substr(k + 1, d - k - 1).c_str(), 0, 10);
        std::string md5 = text.substr(d + 1, 32);
        for (std::size_t i = 0; i < md5.size(); ++i)
            if (md5[i] >= 'a' && md5[i] <= 'f') md5[i] = static_cast<char>(md5[i] - 32);
        // r"(?:(\d{1,8}) )?<SFB>" in what follows: the first place it matches.
        const std::string rest = text.substr(headerEnd);
        std::size_t bodyEnd = std::string::npos, counted = 0;
        bool hasCount = false;
        for (std::size_t i = 0; i < rest.size() && bodyEnd == std::string::npos; ++i) {
            if (isDigit(rest[i])) {
                std::size_t e = i;
                while (e < rest.size() && isDigit(rest[e])) ++e;
                if (e - i <= 8 && startsWithAt(rest, e, " <SFB>")) {
                    hasCount = true;
                    counted = static_cast<std::size_t>(std::strtoul(rest.substr(i, e - i).c_str(), 0, 10));
                    bodyEnd = e + 6;
                    break;
                }
            }
            if (startsWithAt(rest, i, "<SFB>")) bodyEnd = i + 5;
        }
        if (bodyEnd == std::string::npos) {
            f.note = "its header was heard, but not the file itself";
            out.push_back(f);
            continue;
        }
        // The file is one message; the number in front of it says how long,
        // so the next message is not taken for part of it.
        std::string packed;
        if (hasCount) {
            const std::size_t stop = bodyEnd + counted >= 5 ? bodyEnd + counted - 5 : 0;
            if (stop > bodyEnd) packed = rest.substr(bodyEnd, stop - bodyEnd);
        } else {
            std::size_t e = bodyEnd;
            while (e < rest.size() && (isBase64Char(rest[e]) || pySpace(rest[e]))) ++e;
            packed = rest.substr(bodyEnd, e - bodyEnd);
        }
        std::string squeezed;
        for (std::size_t i = 0; i < packed.size(); ++i)
            if (!pySpace(packed[i])) squeezed.push_back(packed[i]);
        squeezed.append((4 - squeezed.size() % 4) % 4, '=');
        std::string raw;
        if (!base64Decode(squeezed, raw)) raw.clear();
        if (md5Hex(raw) != md5) {
            f.note = format("incomplete: %lu of %lu bytes arrived, so the checksum does not match", static_cast<unsigned long>(raw.size()), size);
            out.push_back(f);
            continue;
        }
        if (gunzip(raw, f.contents, 256u << 20)) {
            f.complete = true;
            f.note = "complete, checksum matches";
        } else {
            f.contents.clear();
            f.note = "the checksum matches but it does not unpack";
        }
        out.push_back(f);
    }
    return out;
}

// ------------------------------------------------------------------- text --

std::string printable(const std::string& latin1) {
    std::string out;
    out.reserve(latin1.size());
    for (std::size_t i = 0; i < latin1.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(latin1[i]);
        if (c < 0x20 || c == 0x7F || (c >= 0x80 && c < 0xA0)) {
            out.push_back('?');
        } else if (c < 0x80) {
            out.push_back(static_cast<char>(c));
        } else {
            out.push_back(static_cast<char>(0xC0 | (c >> 6)));
            out.push_back(static_cast<char>(0x80 | (c & 0x3F)));
        }
    }
    return out;
}

std::string safeFileName(const std::string& name) {
    std::string out;
    for (std::size_t i = 0; i < name.size() && out.size() < 120; ++i) {
        const char c = name[i];
        const bool ok = isUpper(c) || (c >= 'a' && c <= 'z') || isDigit(c) || c == '.' || c == '_' || c == '-';
        out.push_back(ok ? c : '_');
    }
    std::size_t lead = 0;
    while (lead < out.size() && out[lead] == '.') ++lead;
    out.erase(0, lead);
    return out.empty() ? "file" : out;
}

// ------------------------------------------------------------------- save --

namespace {

std::string joinPath(const std::string& folder, const std::string& name) {
    if (folder.empty()) return name;
    return folder[folder.size() - 1] == '/' ? folder + name : folder + "/" + name;
}

// mkdir -p
bool makeFolder(const std::string& folder, std::string& error) {
    std::string path;
    for (std::size_t i = 0; i <= folder.size(); ++i) {
        if (i == folder.size() || folder[i] == '/') {
            if (!path.empty() && ::mkdir(path.c_str(), 0777) != 0 && errno != EEXIST) {
                error = "cannot make the folder " + path + ": " + std::strerror(errno);
                return false;
            }
        }
        if (i < folder.size()) path.push_back(folder[i]);
    }
    struct stat st;
    if (::stat(folder.c_str(), &st) != 0 || !S_ISDIR(st.st_mode)) {
        error = folder + " is not a folder";
        return false;
    }
    return true;
}

// Writes a whole file, never through a link; `fresh`: never over anything
// already there (then `taken` says the name was in use).
bool writeFile(const std::string& path, const std::string& data, bool fresh, std::string& error, bool* taken = 0) {
    const int flags = O_WRONLY | O_CREAT | O_NOFOLLOW | (fresh ? O_EXCL : O_TRUNC);
    const int fd = ::open(path.c_str(), flags, 0666);
    if (fd < 0) {
        if (taken) *taken = errno == EEXIST;
        error = "cannot write " + path + ": " + std::strerror(errno);
        return false;
    }
    std::size_t done = 0;
    while (done < data.size()) {
        const ssize_t w = ::write(fd, data.data() + done, data.size() - done);
        if (w < 0) {
            if (errno == EINTR) continue;
            error = "cannot write " + path + ": " + std::strerror(errno);
            ::close(fd);
            return false;
        }
        done += static_cast<std::size_t>(w);
    }
    if (::close(fd) != 0) {
        error = "cannot write " + path + ": " + std::strerror(errno);
        return false;
    }
    return true;
}

bool exists(const std::string& path) {
    struct stat st;
    return ::lstat(path.c_str(), &st) == 0;
}

}  // namespace

bool saveTransmissions(const std::vector<Event>& events, const Phrases* phrases, const std::string& folder,
                       const std::string& recordingName, std::vector<SavedFile>& saved, std::string& error) {
    saved.clear();
    if (!makeFolder(folder, error)) return false;
    // The recording's name without folder and extension (os.path.splitext:
    // leading dots are not an extension).
    std::string stem = recordingName.substr(recordingName.find_last_of('/') == std::string::npos ? 0 : recordingName.find_last_of('/') + 1);
    std::size_t lead = 0;
    while (lead < stem.size() && stem[lead] == '.') ++lead;
    const std::size_t dot = stem.find_last_of('.');
    if (dot != std::string::npos && dot >= lead && dot > lead) stem.resize(dot);
    stem = safeFileName(stem);
    std::vector<Transmission> runs;
    std::vector<HeardBroadcast> heard;
    transmissions(events, phrases, runs, heard);
    for (std::size_t r = 0; r < runs.size(); ++r) {
        const Transmission& run = runs[r];
        const std::string who = run.caller.empty() ? std::string() : "-" + run.caller;
        const std::string path =
            joinPath(folder, safeFileName(stem + format("-%05ds", static_cast<int>(run.start)) + who) + ".bin");
        if (!writeFile(path, run.data, false, error)) return false;
        SavedFile s;
        s.path = path;
        s.what = format("%lu bytes from %d data frame(s)", static_cast<unsigned long>(run.data.size()), run.frames);
        if (!run.unsure.empty())
            s.what += format("; %lu more frame(s) carried the same bytes as the one before with no acknowledgement heard between:"
                             " taken as repeats and left out, which cannot be told from the signal",
                             static_cast<unsigned long>(run.unsure.size()));
        saved.push_back(s);
        // A file's checksum settles what the signal cannot: the reading in
        // which it matches is the right one.
        std::vector<std::string> order;  // names in the order first met
        std::map<std::string, CarriedFile> found;
        readings(run, [&](const std::string& data) {
            const std::vector<CarriedFile> files = filesIn(data);
            for (std::size_t i = 0; i < files.size(); ++i) {
                std::map<std::string, CarriedFile>::iterator it = found.find(files[i].name);
                if (it == found.end()) {
                    order.push_back(files[i].name);
                    found[files[i].name] = files[i];
                } else if (files[i].complete) {
                    it->second = files[i];
                }
            }
            if (found.empty()) return true;
            for (std::map<std::string, CarriedFile>::const_iterator it = found.begin(); it != found.end(); ++it)
                if (!it->second.complete) return true;
            return false;
        });
        for (std::size_t i = 0; i < order.size(); ++i) {
            const CarriedFile& f = found[order[i]];
            SavedFile s;
            if (!f.complete) {
                s.path = "(file " + printable(f.name) + ")";
                s.what = f.note;
                saved.push_back(s);
                continue;
            }
            // Only a safe name, inside the folder, and never over an existing file.
            const std::string name = safeFileName(f.name);
            const std::size_t dotAt = name.find_last_of('.');
            const std::string root = dotAt == std::string::npos ? name : name.substr(0, dotAt);
            const std::string ext = dotAt == std::string::npos ? std::string() : name.substr(dotAt);
            std::string target = joinPath(folder, name);
            bool written = false;
            for (int k = 1; k < 10000 && !written; ++k) {
                if (k > 1) target = joinPath(folder, root + format("-%d", k) + ext);
                if (exists(target)) continue;
                std::string why;
                bool taken = false;
                if (writeFile(target, f.contents, true, why, &taken)) written = true;
                else if (!taken) {
                    error = why;
                    return false;
                }
            }
            if (!written) {
                error = "no free name for " + name + " in " + folder;
                return false;
            }
            s.path = target;
            s.what = format("file sent in that transmission: %lu bytes, ", static_cast<unsigned long>(f.contents.size())) + f.note;
            saved.push_back(s);
        }
    }
    if (!heard.empty()) {
        std::string lines;
        for (std::size_t i = 0; i < heard.size(); ++i) lines += format("%9.2f s  ", heard[i].when) + heard[i].text + "\n";
        const std::string path = joinPath(folder, stem + "-broadcasts.txt");
        if (!writeFile(path, lines, false, error)) return false;
        SavedFile s;
        s.path = path;
        s.what = format("%lu broadcast(s)", static_cast<unsigned long>(heard.size()));
        saved.push_back(s);
    }
    return true;
}

}  // namespace vara
}  // namespace dec
