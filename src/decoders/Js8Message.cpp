// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Js8Message.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The JS8 message layer of Js8Message.h: a port of JS8Call (Jordan Sherer
//  KN4CRD and contributors, GPL-3.0-or-later; ported from js8call master,
//  a7ff1be, December 2025).  Where each part comes from:
//
//    varicode.cpp   the tables (directed_cmds, allowed / autoreply /
//                   buffered / snr / checksum_cmds, hufftable, basecalls,
//                   cqs, hbs, dbm2mw), the regular expressions (directed_re,
//                   heartbeat_re, compound_re, the callsign and grid
//                   patterns: hand-written matchers below, see "Patterns"),
//                   rstrip, lstrip, cqString, hbString, startsWithCQ / HB,
//                   formatSNR, checksum16 / 32 (+Valid), parseCallsigns,
//                   parseGrids, huffEncode, huffDecode, intToBits,
//                   bitsToInt, pack / unpack 16, 32, 64 and 72 bits,
//                   pack / unpackAlphaNumeric22 and 50, pack / unpackCallsign,
//                   deg2grid, grid2deg, pack / unpackGrid, packNum, packCmd,
//                   unpackCmd, isSNRCommand, isCommandAllowed / Buffered /
//                   Checksumed / Autoreply, isValidCompoundCallsign,
//                   isValidCallsign, isCompoundCallsign, isGroupAllowed,
//                   pack / unpackHeartbeatMessage, pack / unpackCompound-
//                   Message, pack / unpackCompoundFrame, pack / unpack-
//                   DirectedMessage, packHuffMessage, packCompressedMessage,
//                   pack / unpackDataMessage, pack / unpackFastDataMessage
//                   (JS8_FAST_DATA_CAN_USE_HUFF 0), buildMessageFrames
//                   (ALLOW_SEND_COMPOUND, ALLOW_SEND_COMPOUND_DIRECTED,
//                   AUTO_PREPEND_DIRECTED, AUTO_REMOVE_MYCALL,
//                   AUTO_PREPEND_DIRECTED_ALLOW_TEXT_CALLSIGNS and
//                   ALLOW_FORCE_IDENTIFY on, JS8_NO_MULTILINE and
//                   AUTO_RSTRIP_WHITESPACE off, as there).
//    jsc.cpp        JSC::codeword, compress, decompress, exists, lookup (the
//                   tables: Js8JscData.h, from jsc_map.cpp / jsc_list.cpp).
//    decodedtext.cpp  DecodedText's constructor and tryUnpackFastData,
//                   tryUnpackData, tryUnpackHeartbeat, tryUnpackCompound,
//                   tryUnpackDirected, buildCompound (unpackFrame).
//    CRCpp          CRC_16_KERMIT and CRC_32_BZIP2 (JS8Call's vendored CRC
//                   library): written out below as plain bit loops.
//
//  Deviations (each marked "Deviation" where it is):
//    - Qt's QString is UTF-16; here text is Latin-1 inside (what JSC and
//      QString::toLatin1 use) and UTF-8 at the interface: characters past
//      Latin-1 become '?' before packing (JS8Call: '?' for JSC, but they
//      make huffman refuse the text); checksums are over the UTF-8 bytes
//      (toLocal8Bit on a UTF-8 system).
//    - JS8Call reads past the end of a table or string in a few corrupt or
//      edge cases (JSC::decompress with 8+ continuation bytes indexes
//      base[8]; packCallsign reads callsign.at(2) of a 2-character "3X";
//      unpack72bits takes a character outside the alphabet as index -1):
//      these stop / are refused here.
//    - buildMessageFrames loops for ever on text no frame can take (a word
//      neither huffman nor JSC can code); buildFrames returns nothing.
//    - DecodedText's FrameData is FrameType::DataCompressed here when the
//      frame is JSC-coded.
//
//  How it fits in
//  --------------
//  The JS8 modem (Js8Modem) decodes 12-character frames and their bits3;
//  unpackFrame() gives what JS8Call would show for each.  buildFrames()
//  makes frames for the demo station and the tests.
//
//  Contributing
//  ------------
//  Keep names parallel to varicode.cpp / jsc.cpp and mark deviations; keep
//  the credit.  JS8Call's QMap iteration order (sorted keys) matters in
//  several places (directed_cmds.key(), basecalls): the tables below are
//  kept in that order.
// ============================================================================
#include "Js8Message.h"

#include "Js8JscData.h"

#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace dec {
namespace js8 {

namespace {

// ---- Tables (varicode.cpp) --------------------------------------------------

const char kAlphabet[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ+-./?";  // nalphabet = 41
const int kNAlphabet = 41;
const char kAlphabet72[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz-+/?.";
const char kAlphanumeric[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ /@";

const std::uint32_t nbasecall = 37u * 36u * 10u * 27u * 27u * 27u;
const std::uint16_t nbasegrid = 180 * 180;
const std::uint16_t nusergrid = nbasegrid + 10;
const std::uint16_t nmaxgrid = (1 << 15) - 1;

enum {
    kFrameHeartbeat = 0,
    kFrameCompound = 1,
    kFrameCompoundDirected = 2,
    kFrameDirected = 3,
    kFrameData = 4,
    kFrameDataCompressed = 6,
    kFrameUnknown = 255
};

struct Cmd {
    const char* key;
    int value;
};

// directed_cmds, in QMap (sorted key) order: key(value) is the first match.
const Cmd kDirectedCmds[] = {
    {" ", 31},
    {"  ", 31},
    {" 73", 28},
    {" ACK", 14},
    {" AGN?", 30},
    {" CMD", 24},
    {" CQ", -1},
    {" DIT DIT", 1},
    {" FB", 18},
    {" GRID", 15},
    {" GRID?", 4},
    {" HB", -1},
    {" HEARING", 8},
    {" HEARING?", 3},
    {" HEARTBEAT", -1},
    {" HEARTBEAT SNR", 29},
    {" HW CPY?", 19},
    {" INFO", 17},
    {" INFO?", 16},
    {" MSG", 9},
    {" MSG TO:", 10},
    {" NACK", 2},
    {" NO", 26},
    {" QSL", 23},
    {" QSL?", 22},
    {" QUERY", 11},
    {" QUERY CALL", 13},
    {" QUERY MSGS", 12},
    {" QUERY MSGS?", 12},
    {" RR", 21},
    {" SK", 20},
    {" SNR", 25},
    {" SNR?", 0},
    {" STATUS", 7},
    {" STATUS?", 6},
    {" YES", 27},
    {">", 5},
    {"?", 0},
};
const int kDirectedCmdCount = static_cast<int>(sizeof kDirectedCmds / sizeof kDirectedCmds[0]);

bool inSet(int v, const int* set, int n) {
    for (int i = 0; i < n; ++i)
        if (set[i] == v) return true;
    return false;
}
// allowed_cmds is every value -1..31 (checked as such below).
const int kAutoreplyCmds[] = {0, 2, 3, 4, 6, 9, 10, 11, 12, 13, 14, 16, 30};
const int kBufferedCmds[] = {5, 9, 10, 11, 12, 13, 15, 24};
const int kSnrCmds[] = {25, 29};
struct ChecksumCmd {
    int cmd, bits;
};
const ChecksumCmd kChecksumCmds[] = {{5, 16}, {9, 16}, {10, 16}, {11, 16}, {12, 16}, {13, 16}, {15, 0}, {24, 16}};

struct HuffCode {
    char ch;
    const char* code;
};
// hufftable, in QMap (sorted key) order: huffDecode tries the keys so.
const HuffCode kHuffTable[] = {
    {' ', "01"},       {'!', "1011000"},  {'"', "1010101"},  {'+', "1100000"},  {'-', "1100001"},
    {'.', "1110100"},  {'/', "11101010"}, {'0', "0010101"},  {'1', "0010001"},  {'2', "0001001"},
    {'3', "0000101"},  {'4', "11110101"}, {'5', "0000100"},  {'6', "11110000"}, {'7', "11101011"},
    {'8', "11110001"}, {'9', "11110100"}, {'?', "1011001"},  {'A', "0011"},     {'B', "1111001"},
    {'C', "110001"},   {'D', "111011"},   {'E', "100"},      {'F', "001001"},   {'G', "000101"},
    {'H', "00011"},    {'I', "11100"},    {'J', "0010100"},  {'K', "1100100"},  {'L', "110011"},
    {'M', "101011"},   {'N', "10111"},    {'O', "11111"},    {'P', "1111011"},  {'Q', "0010000"},
    {'R', "00000"},    {'S', "10100"},    {'T', "1101"},     {'U', "101101"},   {'V', "1100101"},
    {'W', "001011"},   {'X', "1010100"},  {'Y', "000011"},   {'Z', "0001000"},
};
const int kHuffCount = static_cast<int>(sizeof kHuffTable / sizeof kHuffTable[0]);

struct BaseCall {
    const char* key;
    std::uint32_t offset;  // value - nbasecall
};
// basecalls, in QMap (sorted key) order.
const BaseCall kBaseCalls[] = {
    {"<....>", 1},     {"@ALLCALL", 2},   {"@AMRRON", 39},   {"@APRSIS", 33},    {"@ARES", 37},
    {"@CONTEST", 48},  {"@CONTROL", 25},  {"@COMMAND", 24},  {"@CQ", 44},        {"@DX/AF", 8},
    {"@DX/AN", 10},    {"@DX/AS", 7},     {"@DX/EU", 6},     {"@DX/NA", 4},      {"@DX/OC", 9},
    {"@DX/SA", 5},     {"@EMCOMM", 36},   {"@FIELDDAY", 49}, {"@GROUP/0", 14},   {"@GROUP/1", 15},
    {"@GROUP/2", 16},  {"@GROUP/3", 17},  {"@GROUP/4", 18},  {"@GROUP/5", 19},   {"@GROUP/6", 20},
    {"@GROUP/7", 21},  {"@GROUP/8", 22},  {"@GROUP/9", 23},  {"@HB", 45},        {"@IOTA", 51},
    {"@JS8", 35},      {"@JS8NET", 3},    {"@MARS", 38},     {"@NET", 26},       {"@NTS", 27},
    {"@POTA", 52},     {"@QRO", 54},      {"@QRP", 53},      {"@QSO", 46},       {"@QSOPARTY", 47},
    {"@RACES", 40},    {"@RADAR", 42},    {"@RAGCHEW", 34},  {"@RAYNET", 41},    {"@REGION/1", 11},
    {"@REGION/2", 12}, {"@REGION/3", 13}, {"@RESERVE/0", 28}, {"@RESERVE/1", 29}, {"@RESERVE/2", 30},
    {"@RESERVE/3", 31}, {"@RESERVE/4", 32}, {"@SKYWARN", 43}, {"@SOTA", 50},
};
const int kBaseCallCount = static_cast<int>(sizeof kBaseCalls / sizeof kBaseCalls[0]);

const char* const kCqs[] = {"CQ CQ CQ", "CQ DX", "CQ QRP", "CQ CONTEST", "CQ FIELD", "CQ FD", "CQ CQ", "CQ"};
const char* const kHbs[] = {"HB", "HB", "HB", "HB", "HB", "HB", "HB", "HB"};

// ---- Small helpers ------------------------------------------------------------

typedef std::vector<bool> Bits;

bool startsWith(const std::string& s, const std::string& p) {
    return s.size() >= p.size() && s.compare(0, p.size(), p) == 0;
}

std::string mid(const std::string& s, std::size_t pos) { return pos >= s.size() ? std::string() : s.substr(pos); }

bool baseCallValue(const std::string& key, std::uint32_t* value) {
    for (int i = 0; i < kBaseCallCount; ++i)
        if (key == kBaseCalls[i].key) {
            if (value) *value = nbasecall + kBaseCalls[i].offset;
            return true;
        }
    return false;
}

// QChar::isSpace for Latin-1 (trimmed, lstrip, rstrip).
bool qIsSpace(unsigned char c) { return (c >= 9 && c <= 13) || c == 32 || c == 0x85 || c == 0xA0; }
// \s without PCRE's UCP (QRegularExpression's default).
bool reSpace(unsigned char c) { return (c >= 9 && c <= 13) || c == 32; }
// \w without UCP.
bool reWord(unsigned char c) {
    return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '_';
}
bool isDigit(unsigned char c) { return c >= '0' && c <= '9'; }
bool isUpper(unsigned char c) { return c >= 'A' && c <= 'Z'; }

std::string trimmed(const std::string& s) {
    std::size_t a = 0, b = s.size();
    while (a < b && qIsSpace(static_cast<unsigned char>(s[a]))) ++a;
    while (b > a && qIsSpace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

std::string lstrip(const std::string& s) {
    for (std::size_t n = 0; n < s.size(); ++n)
        if (!qIsSpace(static_cast<unsigned char>(s[n]))) return s.substr(n);
    return std::string();
}

// QChar::toUpper over Latin-1, ASCII and the Latin-1 letters that stay in
// Latin-1 (enough here: only table and callsign characters matter).
unsigned char upper1(unsigned char c) {
    if (c >= 'a' && c <= 'z') return static_cast<unsigned char>(c - 32);
    if (c >= 0xE0 && c <= 0xFE && c != 0xF7) return static_cast<unsigned char>(c - 32);
    return c;
}
std::string toUpper(const std::string& s) {
    std::string out(s);
    for (std::size_t i = 0; i < out.size(); ++i) out[i] = static_cast<char>(upper1(static_cast<unsigned char>(out[i])));
    return out;
}

int indexOf(const char* table, char c) {
    const char* p = std::strchr(table, c);
    return (c == '\0' || !p) ? -1 : static_cast<int>(p - table);
}

// UTF-8 <-> Latin-1 (Deviation: see the file header).
std::string utf8ToLatin1(const std::string& in) {
    std::string out;
    out.reserve(in.size());
    std::size_t i = 0;
    while (i < in.size()) {
        const unsigned char c = static_cast<unsigned char>(in[i]);
        if (c < 0x80) {
            out += static_cast<char>(c);
            ++i;
            continue;
        }
        int len = 0;
        std::uint32_t cp = 0;
        if ((c & 0xE0) == 0xC0) {
            len = 2;
            cp = c & 0x1F;
        } else if ((c & 0xF0) == 0xE0) {
            len = 3;
            cp = c & 0x0F;
        } else if ((c & 0xF8) == 0xF0) {
            len = 4;
            cp = c & 0x07;
        }
        bool ok = len > 0 && i + static_cast<std::size_t>(len) <= in.size();
        for (int k = 1; ok && k < len; ++k) {
            const unsigned char d = static_cast<unsigned char>(in[i + static_cast<std::size_t>(k)]);
            if ((d & 0xC0) != 0x80) ok = false;
            cp = (cp << 6) | (d & 0x3F);
        }
        if (!ok) {
            out += '?';
            ++i;
            continue;
        }
        out += cp <= 0xFF ? static_cast<char>(cp) : '?';
        i += static_cast<std::size_t>(len);
    }
    return out;
}

std::string latin1ToUtf8(const std::string& in) {
    std::string out;
    out.reserve(in.size());
    for (std::size_t i = 0; i < in.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(in[i]);
        if (c < 0x80) {
            out += static_cast<char>(c);
        } else {
            out += static_cast<char>(0xC0 | (c >> 6));
            out += static_cast<char>(0x80 | (c & 0x3F));
        }
    }
    return out;
}

// Varicode::intToBits / bitsToInt.
Bits intToBits(std::uint64_t value, int expected) {
    Bits bits;
    while (value) {
        bits.insert(bits.begin(), (value & 1) != 0);
        value >>= 1;
    }
    while (static_cast<int>(bits.size()) < expected) bits.insert(bits.begin(), false);
    return bits;
}

std::uint64_t bitsToInt(const Bits& bits, std::size_t start, std::size_t n) {
    std::uint64_t v = 0;
    for (std::size_t i = 0; i < n && start + i < bits.size(); ++i) v = (v << 1) + (bits[start + i] ? 1u : 0u);
    return v;
}

void append(Bits& a, const Bits& b) { a.insert(a.end(), b.begin(), b.end()); }

// QVector::mid(pos, len) for len >= -1 and Qt's clamping of other negatives.
Bits midBits(const Bits& b, std::size_t pos, long len) {
    if (pos >= b.size()) return Bits();
    std::size_t n = b.size() - pos;
    if (len >= 0 && static_cast<std::size_t>(len) < n) n = static_cast<std::size_t>(len);
    return Bits(b.begin() + static_cast<std::ptrdiff_t>(pos), b.begin() + static_cast<std::ptrdiff_t>(pos + n));
}

long lastIndexOfZero(const Bits& b) {
    for (long i = static_cast<long>(b.size()) - 1; i >= 0; --i)
        if (!b[static_cast<std::size_t>(i)]) return i;
    return -1;
}

std::string numberString(int v) {
    char buf[16];
    std::snprintf(buf, sizeof buf, "%d", v);
    return buf;
}

// QString::toInt(&ok, 10): optional sign, digits; surrounding blanks allowed.
int toInt(const std::string& s, bool* ok) {
    const std::string t = trimmed(s);
    std::size_t i = 0;
    if (i < t.size() && (t[i] == '+' || t[i] == '-')) ++i;
    if (i == t.size()) {
        if (ok) *ok = false;
        return 0;
    }
    for (std::size_t k = i; k < t.size(); ++k)
        if (!isDigit(static_cast<unsigned char>(t[k])) || k - i > 9) {
            if (ok) *ok = false;
            return 0;
        }
    if (ok) *ok = true;
    return static_cast<int>(std::strtol(t.c_str(), 0, 10));
}

// ---- Patterns (varicode.cpp's QRegularExpressions, by hand) -------------------
//
// Each follows PCRE's backtracking order (greedy quantifiers longest first,
// alternatives left to right), so the first match is the one Qt returns.

bool boundary(const std::string& s, std::size_t pos) {  // \b
    const bool before = pos > 0 && reWord(static_cast<unsigned char>(s[pos - 1]));
    const bool after = pos < s.size() && reWord(static_cast<unsigned char>(s[pos]));
    return before != after;
}

bool dollar(const std::string& s, std::size_t pos) {  // $ (no multiline)
    return pos == s.size() || (pos + 1 == s.size() && s[pos] == '\n');
}

bool literalAt(const std::string& s, std::size_t pos, const char* lit) {
    const std::size_t n = std::strlen(lit);
    return pos + n <= s.size() && s.compare(pos, n, lit) == 0;
}

// optional_cmd_pattern's body (without \s?): end of the command or npos.
std::size_t cmdAlternatives(const std::string& s, std::size_t p) {
    static const char* const plain[] = {"AGN?", "QSL?", "HW CPY?", "MSG TO:", "SNR?",
                                        "INFO?", "GRID?", "STATUS?", "QUERY MSGS?", "HEARING?"};
    for (std::size_t i = 0; i < sizeof plain / sizeof plain[0]; ++i)
        if (literalAt(s, p, plain[i])) return p + std::strlen(plain[i]);
    static const char* const words[] = {"STATUS", "HEARING", "QUERY CALL", "QUERY MSGS", "QUERY", "CMD", "MSG",
                                        "NACK",   "ACK",     "73",         "YES",        "NO",    "HEARTBEAT SNR",
                                        "SNR",    "QSL",     "RR",         "SK",         "FB",    "INFO",
                                        "GRID",   "DIT DIT"};
    for (std::size_t i = 0; i < sizeof words / sizeof words[0]; ++i) {
        if (!literalAt(s, p, words[i])) continue;
        const std::size_t e = p + std::strlen(words[i]);
        if ((e < s.size() && s[e] == ' ') || dollar(s, e)) return e;  // (?=[ ]|$)
    }
    if (p < s.size() && (s[p] == '?' || s[p] == '>' || s[p] == ' ')) return p + 1;
    return std::string::npos;
}

// (?<cmd>\s?(...))?  : end of the command (== p when there is none).
std::size_t matchCmd(const std::string& s, std::size_t p) {
    if (p < s.size() && reSpace(static_cast<unsigned char>(s[p]))) {
        const std::size_t e = cmdAlternatives(s, p + 1);
        if (e != std::string::npos) return e;
    }
    const std::size_t e = cmdAlternatives(s, p);
    return e == std::string::npos ? p : e;
}

// (?<num>(?<=SNR)\s?[-+]?(?:3[01]|[0-2]?[0-9]))?  : end (== p when none).
std::size_t matchNum(const std::string& s, std::size_t p) {
    if (p < 3 || s.compare(p - 3, 3, "SNR") != 0) return p;
    for (int sp = 1; sp >= 0; --sp) {
        if (sp && !(p < s.size() && reSpace(static_cast<unsigned char>(s[p])))) continue;
        const std::size_t q = p + static_cast<std::size_t>(sp);
        for (int sg = 1; sg >= 0; --sg) {
            if (sg && !(q < s.size() && (s[q] == '-' || s[q] == '+'))) continue;
            const std::size_t r = q + static_cast<std::size_t>(sg);
            if (r + 1 < s.size() && s[r] == '3' && (s[r + 1] == '0' || s[r + 1] == '1')) return r + 2;
            for (int o = 1; o >= 0; --o) {
                if (o && !(r < s.size() && s[r] >= '0' && s[r] <= '2')) continue;
                const std::size_t t = r + static_cast<std::size_t>(o);
                if (t < s.size() && isDigit(static_cast<unsigned char>(s[t]))) return t + 1;
            }
        }
    }
    return p;
}

bool callChar(unsigned char c) { return isUpper(c) || isDigit(c) || c == '/'; }

// callsign_pattern "[@]?[A-Z0-9/]+" at p: end or npos.
std::size_t matchCallsignToken(const std::string& s, std::size_t p) {
    std::size_t q = p;
    if (q < s.size() && s[q] == '@') ++q;
    const std::size_t start = q;
    while (q < s.size() && callChar(static_cast<unsigned char>(s[q]))) ++q;
    return q == start ? std::string::npos : q;
}

struct DirectedMatch {
    std::string callsign, cmd, num;
    std::size_t length;
};

// directed_re.
bool matchDirected(const std::string& s, DirectedMatch& m) {
    const std::size_t c = matchCallsignToken(s, 0);
    if (c == std::string::npos) return false;
    const std::size_t d = matchCmd(s, c);
    const std::size_t e = matchNum(s, d);
    m.callsign = s.substr(0, c);
    m.cmd = s.substr(c, d - c);
    m.num = s.substr(d, e - d);
    m.length = e;
    return true;
}

struct CompoundMatch {
    std::string callsign, grid, cmd, num;
    std::size_t length;
};

bool gridAt(const std::string& s, std::size_t p) {  // [A-R]{2}[0-9]{2}
    return p + 4 <= s.size() && s[p] >= 'A' && s[p] <= 'R' && s[p + 1] >= 'A' && s[p + 1] <= 'R' &&
           isDigit(static_cast<unsigned char>(s[p + 2])) && isDigit(static_cast<unsigned char>(s[p + 3]));
}

// compound_re.
bool matchCompound(const std::string& s, CompoundMatch& m) {
    std::size_t p = 0;
    while (p < s.size() && reSpace(static_cast<unsigned char>(s[p]))) ++p;
    if (p >= s.size() || s[p] != '`') return false;
    ++p;
    const std::size_t c = matchCallsignToken(s, p);
    if (c == std::string::npos) return false;
    std::size_t g = c;
    if (c < s.size() && reSpace(static_cast<unsigned char>(s[c])) && gridAt(s, c + 1))
        g = c + 5;
    else if (gridAt(s, c))
        g = c + 4;
    const std::size_t d = matchCmd(s, g);
    const std::size_t e = matchNum(s, d);
    m.callsign = s.substr(p, c - p);
    m.grid = s.substr(c, g - c);
    m.cmd = s.substr(g, d - g);
    m.num = s.substr(d, e - d);
    m.length = e;
    return true;
}

struct HeartbeatMatch {
    std::string type, grid;
    std::size_t length;
};

// heartbeat_re.
bool matchHeartbeat(const std::string& s, HeartbeatMatch& m) {
    std::size_t p0 = 0;
    while (p0 < s.size() && reSpace(static_cast<unsigned char>(s[p0]))) ++p0;
    static const char* const types[] = {"CQ CQ CQ", "CQ DX", "CQ QRP", "CQ CONTEST", "CQ FIELD",
                                        "CQ FD",    "CQ CQ", "CQ",     "HB",         "HEARTBEAT"};
    for (int withCall = 1; withCall >= 0; --withCall) {
        std::size_t p = p0;
        if (withCall) {
            if (literalAt(s, p, "@ALLCALL"))
                p += 8;
            else if (literalAt(s, p, "@HB"))
                p += 3;
            else
                continue;
            const std::size_t sp = p;
            while (p < s.size() && reSpace(static_cast<unsigned char>(s[p]))) ++p;
            if (p == sp) continue;
        }
        for (std::size_t t = 0; t < sizeof types / sizeof types[0]; ++t) {
            if (!literalAt(s, p, types[t])) continue;
            const std::size_t q = p + std::strlen(types[t]);
            if (t == 9) {  // HEARTBEAT(?!\s+SNR)
                std::size_t r = q;
                while (r < s.size() && reSpace(static_cast<unsigned char>(s[r]))) ++r;
                if (r > q && literalAt(s, r, "SNR")) continue;
            }
            for (int withGrid = 1; withGrid >= 0; --withGrid) {
                std::size_t e = q;
                if (withGrid) {
                    if (!(q < s.size() && reSpace(static_cast<unsigned char>(s[q])) && gridAt(s, q + 1))) continue;
                    e = q + 5;
                }
                if (!boundary(s, e)) continue;
                m.type = types[t];
                m.grid = withGrid ? s.substr(q + 1, 4) : std::string();
                m.length = e;
                return true;
            }
        }
    }
    return false;
}

// A run of quantified character classes, matched in PCRE order, then \b.
struct Quant {
    bool (*cls)(unsigned char);
    int min, max;
};

std::size_t quantMatch(const std::string& s, const Quant* q, int n, int k, std::size_t pos) {
    if (k == n) return boundary(s, pos) ? pos : std::string::npos;
    int run = 0;
    while (run < q[k].max && pos + static_cast<std::size_t>(run) < s.size() &&
           q[k].cls(static_cast<unsigned char>(s[pos + static_cast<std::size_t>(run)])))
        ++run;
    for (int c = run; c >= q[k].min; --c) {
        const std::size_t r = quantMatch(s, q, n, k + 1, pos + static_cast<std::size_t>(c));
        if (r != std::string::npos) return r;
    }
    return std::string::npos;
}

bool clsAt(unsigned char c) { return c == '@'; }
bool clsSlash(unsigned char c) { return c == '/'; }
bool clsExtFirst(unsigned char c) { return callChar(c) || c == '@'; }
bool clsCall(unsigned char c) { return callChar(c); }
bool clsAlnum(unsigned char c) { return isUpper(c) || isDigit(c); }
bool clsDigit(unsigned char c) { return isDigit(c); }
bool clsUpper(unsigned char c) { return isUpper(c); }

// compound_callsign_pattern at pos: end or npos.  The "\b" alternative of
// (?:[@]?|\b) never matches more than "[@]?" with nothing does.
std::size_t matchCompoundCallsignAt(const std::string& s, std::size_t pos) {
    static const Quant q[] = {{clsAt, 0, 1},   {clsExtFirst, 1, 1}, {clsCall, 0, 2}, {clsSlash, 0, 1},
                              {clsCall, 0, 3}, {clsSlash, 0, 1},    {clsCall, 0, 3}};
    return quantMatch(s, q, 7, 0, pos);
}

// base_callsign_pattern: does its first match cover the whole string?
std::size_t baseCallsignFrom(const std::string& s, int k, std::size_t pos) {
    static const Quant q[] = {{clsAlnum, 0, 1}, {clsAlnum, 1, 1}, {clsDigit, 1, 1},
                              {clsUpper, 0, 1}, {clsUpper, 0, 1}, {clsUpper, 0, 1}};
    if (k == 6) {
        if (literalAt(s, pos, "/P") && boundary(s, pos + 2)) return pos + 2;  // (?<portable>[/][P])?
        return boundary(s, pos) ? pos : std::string::npos;
    }
    int run = 0;
    while (run < q[k].max && pos + static_cast<std::size_t>(run) < s.size() &&
           q[k].cls(static_cast<unsigned char>(s[pos + static_cast<std::size_t>(run)])))
        ++run;
    for (int c = run; c >= q[k].min; --c) {
        const std::size_t r = baseCallsignFrom(s, k + 1, pos + static_cast<std::size_t>(c));
        if (r != std::string::npos) return r;
    }
    return std::string::npos;
}

bool baseCallsignWhole(const std::string& s) {
    if (s.empty() || !boundary(s, 0)) return false;
    return baseCallsignFrom(s, 0, 0) == s.size();
}

// [0-9][A-Z]|[A-Z][0-9] anywhere.
bool hasDigitLetterPair(const std::string& s) {
    for (std::size_t i = 0; i + 1 < s.size(); ++i) {
        const unsigned char a = static_cast<unsigned char>(s[i]), b = static_cast<unsigned char>(s[i + 1]);
        if ((isDigit(a) && isUpper(b)) || (isUpper(a) && isDigit(b))) return true;
    }
    return false;
}

bool gridLetterX(unsigned char c) { return c >= 'A' && c <= 'X'; }

// grid_pattern at pos: end or npos.
std::size_t gridPatternAt(const std::string& s, std::size_t pos) {
    std::size_t p = pos;
    bool any = false;
    for (;;) {
        if (!(p + 4 <= s.size() && gridLetterX(static_cast<unsigned char>(s[p])) &&
              gridLetterX(static_cast<unsigned char>(s[p + 1])) && isDigit(static_cast<unsigned char>(s[p + 2])) &&
              isDigit(static_cast<unsigned char>(s[p + 3]))))
            break;
        p += 4;
        any = true;
        while (p + 2 <= s.size() && gridLetterX(static_cast<unsigned char>(s[p])) &&
               gridLetterX(static_cast<unsigned char>(s[p + 1]))) {
            p += 2;
            if (p + 2 <= s.size() && isDigit(static_cast<unsigned char>(s[p])) &&
                isDigit(static_cast<unsigned char>(s[p + 1])))
                p += 2;
        }
    }
    return any ? p : std::string::npos;
}

// ---- CRCs (CRCpp's CRC_16_KERMIT, CRC_32_BZIP2) --------------------------------

std::uint16_t crc16Kermit(const std::string& b) {
    std::uint16_t crc = 0;
    for (std::size_t i = 0; i < b.size(); ++i) {
        crc = static_cast<std::uint16_t>(crc ^ static_cast<unsigned char>(b[i]));
        for (int k = 0; k < 8; ++k)
            crc = static_cast<std::uint16_t>((crc & 1) ? (crc >> 1) ^ 0x8408 : (crc >> 1));
    }
    return crc;
}

std::uint32_t crc32Bzip2(const std::string& b) {
    std::uint32_t crc = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < b.size(); ++i) {
        crc ^= static_cast<std::uint32_t>(static_cast<unsigned char>(b[i])) << 24;
        for (int k = 0; k < 8; ++k) crc = (crc & 0x80000000u) ? (crc << 1) ^ 0x04C11DB7u : (crc << 1);
    }
    return crc ^ 0xFFFFFFFFu;
}

// ---- JSC (jsc.cpp) ----------------------------------------------------------------

struct Jsc {
    std::vector<const char*> word;
    std::vector<std::uint32_t> mapSize, listSize;  // JSC::map[i].size, JSC::list[i].size
    Jsc() {
        const std::uint32_t n = jscdata::kWordCount;
        word.resize(n, "");
        mapSize.resize(n, 0);
        std::size_t at = 0;
        for (std::uint32_t i = 0; i < n && at < jscdata::kWordsBytes; ++i) {
            word[i] = reinterpret_cast<const char*>(jscdata::kWords + at);
            const std::size_t len = std::strlen(word[i]);
            mapSize[i] = static_cast<std::uint32_t>(len);
            at += len + 1;
        }
        std::vector<std::uint32_t> byIndex(mapSize);
        for (std::uint32_t k = 0; k < jscdata::kMapSizeCount; ++k)
            if (jscdata::kMapSize[k].index < n) mapSize[jscdata::kMapSize[k].index] = jscdata::kMapSize[k].size;
        for (std::uint32_t k = 0; k < jscdata::kListSizeCount; ++k)
            if (jscdata::kListSize[k].index < n) byIndex[jscdata::kListSize[k].index] = jscdata::kListSize[k].size;
        listSize.resize(n);
        for (std::uint32_t i = 0; i < n; ++i) listSize[i] = byIndex[jscdata::kList[i] < n ? jscdata::kList[i] : 0];
    }
};

const Jsc& jsc() {
    static const Jsc table;
    return table;
}

// JSC::lookup walks a prefix's range of JSC::list and takes the first entry
// whose first listSize characters start the text.  The same answer, faster:
// every list entry's key (those characters) sorted, so each prefix of the text
// is a binary search; the smallest list position in the range wins.  (JS8Call
// keeps a cache of answers instead.)
struct JscKeys {
    std::vector<std::uint32_t> byKey;  // list positions, by key
    std::size_t maxKey;                // the longest key
    static int cmp(const char* a, std::size_t na, const char* b, std::size_t nb) {
        const int c = std::memcmp(a, b, std::min(na, nb));
        return c != 0 ? c : (na < nb ? -1 : na > nb ? 1 : 0);
    }
    struct Less {
        const Jsc* t;
        bool operator()(std::uint32_t a, std::uint32_t b) const {
            return cmp(t->word[jscdata::kList[a]], t->listSize[a], t->word[jscdata::kList[b]], t->listSize[b]) < 0;
        }
    };
    JscKeys() {
        const Jsc& t = jsc();
        byKey.resize(jscdata::kWordCount);
        for (std::uint32_t i = 0; i < jscdata::kWordCount; ++i) byKey[i] = i;
        Less less = {&t};
        std::sort(byKey.begin(), byKey.end(), less);
        maxKey = 0;
        for (std::uint32_t i = 0; i < jscdata::kWordCount; ++i) maxKey = std::max<std::size_t>(maxKey, t.listSize[i]);
    }
    // First list position in [lo, hi) whose key is b[0..n), or hi.
    std::uint32_t find(const char* b, std::size_t n, std::uint32_t lo, std::uint32_t hi) const {
        const Jsc& t = jsc();
        std::size_t a = 0, z = byKey.size();
        while (a < z) {  // lower bound
            const std::size_t m = (a + z) / 2;
            const std::uint32_t p = byKey[m];
            if (cmp(t.word[jscdata::kList[p]], t.listSize[p], b, n) < 0)
                a = m + 1;
            else
                z = m;
        }
        std::uint32_t best = hi;
        for (; a < byKey.size(); ++a) {
            const std::uint32_t p = byKey[a];
            if (cmp(t.word[jscdata::kList[p]], t.listSize[p], b, n) != 0) break;
            if (p >= lo && p < best) best = p;
        }
        return best;
    }
};

const JscKeys& jscKeys() {
    static const JscKeys keys;
    return keys;
}

// JSC::lookup(char const*): prefix or whole match.
std::uint32_t jscLookupC(const char* b, bool* ok) {
    std::uint32_t index = 0, count = 0;
    bool found = false;
    for (std::uint32_t i = 0; i < jscdata::kPrefixCount; ++i) {
        if (static_cast<unsigned char>(b[0]) != jscdata::kPrefix[i].ch) continue;
        if (jscdata::kPrefix[i].count == 1) {
            if (ok) *ok = true;
            return jscdata::kList[jscdata::kPrefix[i].index];
        }
        index = jscdata::kPrefix[i].index;
        count = jscdata::kPrefix[i].count;
        found = true;
        break;
    }
    if (!found) {
        if (ok) *ok = false;
        return 0;
    }
    const std::uint32_t hi = std::min<std::uint32_t>(index + count, jscdata::kWordCount);
    std::uint32_t best = hi;
    const std::size_t len = std::min(std::strlen(b), jscKeys().maxKey);
    for (std::size_t n = 1; n <= len; ++n) best = std::min(best, jscKeys().find(b, n, index, hi));
    if (best < hi) {
        if (ok) *ok = true;
        return jscdata::kList[best];
    }
    if (ok) *ok = false;
    return 0;
}

const std::uint32_t kJscB = 4, kJscS = 7, kJscC = 16 - 7;

// JSC::codeword(index, separate, 4, 7, 9).
Bits codeword(std::uint32_t index, bool separate) {
    std::vector<Bits> out;
    const std::uint32_t v = ((index % kJscS) << 1) + (separate ? 1u : 0u);
    out.insert(out.begin(), intToBits(v, static_cast<int>(kJscB + 1)));
    std::uint32_t x = index / kJscS;
    while (x > 0) {
        x -= 1;
        out.insert(out.begin(), intToBits((x % kJscC) + kJscS, static_cast<int>(kJscB)));
        x /= kJscC;
    }
    Bits word;
    for (std::size_t i = 0; i < out.size(); ++i) append(word, out[i]);
    return word;
}

// JSC::compress, on Latin-1 text.
std::vector<JscCodeword> compressL(const std::string& text) {
    std::vector<JscCodeword> out;
    std::vector<std::string> words;
    std::size_t start = 0;
    for (;;) {  // QString::split(" ", Qt::KeepEmptyParts)
        const std::size_t at = text.find(' ', start);
        if (at == std::string::npos) {
            words.push_back(text.substr(start));
            break;
        }
        words.push_back(text.substr(start, at - start));
        start = at + 1;
    }
    const Jsc& t = jsc();
    for (std::size_t i = 0, len = words.size(); i < len; ++i) {
        std::string w = words[i];
        const bool isLastWord = (i == len - 1);
        bool isSpaceCharacter = false;
        if (w.empty() && !isLastWord) {
            w = " ";
            isSpaceCharacter = true;
        }
        while (!w.empty()) {
            bool ok = false;
            const std::uint32_t index = jscLookupC(w.c_str(), &ok);
            if (!ok) break;
            const std::uint32_t size = t.mapSize[index];
            w = mid(w, size);
            const bool isLast = w.empty();
            const bool shouldAppendSpace = isLast && !isSpaceCharacter && !isLastWord;
            JscCodeword cw;
            cw.bits = codeword(index, shouldAppendSpace);
            cw.chars = size + (shouldAppendSpace ? 1 : 0);
            out.push_back(cw);
        }
    }
    return out;
}

// JSC::decompress: Latin-1 text.
std::string decompressL(const Bits& bitvec) {
    const std::uint32_t s = kJscS, c = kJscC;
    std::uint32_t base[8];
    base[0] = 0;
    base[1] = s;
    base[2] = base[1] + s * c;
    base[3] = base[2] + s * c * c;
    base[4] = base[3] + s * c * c * c;
    base[5] = base[4] + s * c * c * c * c;
    base[6] = base[5] + s * c * c * c * c * c;
    base[7] = base[6] + s * c * c * c * c * c * c;

    std::vector<std::uint64_t> bytes;
    std::vector<std::uint32_t> separators;
    std::size_t i = 0;
    const std::size_t count = bitvec.size();
    while (i < count) {
        if (count - i < 4) break;
        const std::uint64_t byte = bitsToInt(bitvec, i, 4);
        bytes.push_back(byte);
        i += 4;
        if (byte < s) {
            if (count > i && bitvec[i]) separators.push_back(static_cast<std::uint32_t>(bytes.size() - 1));
            i += 1;
        }
    }

    const Jsc& t = jsc();
    std::string out;
    std::size_t sep = 0;
    std::uint32_t start = 0;
    while (start < bytes.size()) {
        std::uint32_t k = 0, j = 0;
        while (start + k < bytes.size() && bytes[start + k] >= s) {
            j = j * c + static_cast<std::uint32_t>(bytes[start + k] - s);
            k++;
            if (k > 7) break;  // Deviation: JS8Call goes on and reads base[8+]
        }
        if (k > 7) break;
        if (j >= jscdata::kWordCount) break;
        if (start + k >= bytes.size()) break;
        j = j * s + static_cast<std::uint32_t>(bytes[start + k]) + base[k];
        if (j >= jscdata::kWordCount) break;
        out += t.word[j];
        if (sep < separators.size() && separators[sep] == start + k) {
            out += ' ';
            ++sep;
        }
        start = start + (k + 1);
    }
    return out;
}

// ---- Huffman (varicode.cpp) ----------------------------------------------------------

Bits strToBits(const char* s) {
    Bits b;
    for (; *s; ++s) b.push_back(*s == '1');
    return b;
}

const HuffCode* huffFor(char ch) {
    for (int i = 0; i < kHuffCount; ++i)
        if (kHuffTable[i].ch == ch) return &kHuffTable[i];
    return 0;
}

std::vector<std::pair<int, Bits> > huffEncodeL(const std::string& text) {
    std::vector<std::pair<int, Bits> > out;
    for (std::size_t i = 0; i < text.size(); ++i) {
        const HuffCode* h = huffFor(text[i]);
        if (h) out.push_back(std::make_pair(1, strToBits(h->code)));
    }
    return out;
}

std::string huffDecodeL(const Bits& bitvec) {
    std::string text;
    std::size_t at = 0;  // bits.mid(at) is what is left
    while (at < bitvec.size()) {
        bool found = false;
        for (int k = 0; k < kHuffCount; ++k) {
            const char* code = kHuffTable[k].code;
            const std::size_t len = std::strlen(code);
            if (bitvec.size() - at < len) continue;
            bool match = true;
            for (std::size_t b = 0; b < len && match; ++b) match = bitvec[at + b] == (code[b] == '1');
            if (!match) continue;
            text += kHuffTable[k].ch;
            at += len;
            found = true;
        }
        if (!found) break;
    }
    return text;
}

// ---- Frames ---------------------------------------------------------------------------

std::string pack72(std::uint64_t value, std::uint8_t rem) {
    char packed[12];
    const std::uint8_t mask4 = (1 << 4) - 1, mask6 = (1 << 6) - 1;
    const std::uint8_t remHigh = static_cast<std::uint8_t>(((value & mask4) << 2) | (rem >> 6));
    const std::uint8_t remLow = rem & mask6;
    value >>= 4;
    packed[11] = kAlphabet72[remLow];
    packed[10] = kAlphabet72[remHigh];
    for (int i = 0; i < 10; ++i) {
        packed[9 - i] = kAlphabet72[value & mask6];
        value >>= 6;
    }
    return std::string(packed, 12);
}

// Frame characters: the 64 a 6-bit value can give.
int frameIndex(char ch) {
    const int k = indexOf(kAlphabet72, ch);
    return k >= 64 ? -1 : k;
}

bool unpack72(const std::string& text, std::uint64_t& value, std::uint8_t& rem) {
    if (text.size() < 12) return false;
    value = 0;
    for (int i = 0; i < 10; ++i) {
        const int k = frameIndex(text[static_cast<std::size_t>(i)]);
        if (k < 0) return false;  // Deviation: JS8Call ORs in indexOf() == -1
        value |= static_cast<std::uint64_t>(k) << (58 - 6 * i);
    }
    const int hi = frameIndex(text[10]), lo = frameIndex(text[11]);
    if (hi < 0 || lo < 0) return false;
    value |= static_cast<std::uint64_t>(hi) >> 2;
    rem = static_cast<std::uint8_t>(((hi & 3) << 6) | lo);
    return true;
}

bool frameOk(const std::string& text) {
    return text.size() >= 12 && text.find(' ') == std::string::npos;
}

std::string padAndPack(Bits frameBits) {
    const int frameSize = 72;
    const int pad = frameSize - static_cast<int>(frameBits.size());
    for (int i = 0; i < pad; ++i) frameBits.push_back(i != 0);
    const std::uint64_t value = bitsToInt(frameBits, 0, 64);
    const std::uint8_t rem = static_cast<std::uint8_t>(bitsToInt(frameBits, 64, 8));
    return pack72(value, rem);
}

std::string packHuffMessageL(const std::string& input, const Bits& prefix, int* n) {
    const int frameSize = 72;
    Bits frameBits(prefix);
    int i = 0;
    for (std::size_t k = 0; k < input.size(); ++k) {
        const unsigned char up = upper1(static_cast<unsigned char>(input[k]));
        if (up >= 0x80 || !huffFor(static_cast<char>(up))) {
            if (n) *n = 0;
            return std::string();
        }
    }
    const std::vector<std::pair<int, Bits> > codes = huffEncodeL(input);
    for (std::size_t k = 0; k < codes.size(); ++k) {
        if (static_cast<int>(frameBits.size() + codes[k].second.size()) < frameSize) {
            append(frameBits, codes[k].second);
            i += codes[k].first;
            continue;
        }
        break;
    }
    if (n) *n = i;
    return padAndPack(frameBits);
}

std::string packCompressedMessageL(const std::string& input, const Bits& prefix, int* n) {
    const int frameSize = 72;
    Bits frameBits(prefix);
    int i = 0;
    const std::vector<JscCodeword> words = compressL(input);
    for (std::size_t k = 0; k < words.size(); ++k) {
        if (static_cast<int>(frameBits.size() + words[k].bits.size()) < frameSize) {
            append(frameBits, words[k].bits);
            i += static_cast<int>(words[k].chars);
            continue;
        }
        break;
    }
    if (n) *n = i;
    return padAndPack(frameBits);
}

std::string packDataMessageL(const std::string& input, int* n) {
    Bits huffPrefix, jscPrefix;
    huffPrefix.push_back(true);
    huffPrefix.push_back(false);
    jscPrefix.push_back(true);
    jscPrefix.push_back(true);
    int huffChars = 0, compressedChars = 0;
    const std::string huffFrame = packHuffMessageL(input, huffPrefix, &huffChars);
    const std::string compressedFrame = packCompressedMessageL(input, jscPrefix, &compressedChars);
    if (huffChars > compressedChars) {
        if (n) *n = huffChars;
        return huffFrame;
    }
    if (n) *n = compressedChars;
    return compressedFrame;
}

std::string packFastDataMessageL(const std::string& input, int* n) {
    return packCompressedMessageL(input, Bits(), n);
}

// unpackDataMessage: Latin-1 text; *compressed says which code it was.
std::string unpackDataMessageL(const std::string& text, bool* compressed) {
    if (!frameOk(text)) return std::string();
    std::uint64_t value = 0;
    std::uint8_t rem = 0;
    if (!unpack72(text, value, rem)) return std::string();
    Bits bits = intToBits(value, 64);
    append(bits, intToBits(rem, 8));
    if (!bits[0]) return std::string();
    bits = midBits(bits, 1, -1);
    const bool isCompressed = bits[0];
    const long n = lastIndexOfZero(bits);
    bits = midBits(bits, 1, n - 1 >= 0 ? n - 1 : -1);  // QVector::mid(1, n-1); n-1 < 0: the rest
    if (compressed) *compressed = isCompressed;
    return isCompressed ? decompressL(bits) : huffDecodeL(bits);
}

std::string unpackFastDataMessageL(const std::string& text) {
    if (!frameOk(text)) return std::string();
    std::uint64_t value = 0;
    std::uint8_t rem = 0;
    if (!unpack72(text, value, rem)) return std::string();
    Bits bits = intToBits(value, 64);
    append(bits, intToBits(rem, 8));
    const long n = lastIndexOfZero(bits);
    bits = midBits(bits, 0, n);  // mid(0, -1) is everything
    return decompressL(bits);
}

std::vector<std::string> unpackCompoundFrameImpl(const std::string& text, std::uint8_t* pType, std::uint16_t* pNum,
                                                 std::uint8_t* pBits3) {
    std::vector<std::string> unpacked;
    if (!frameOk(text)) return unpacked;
    std::uint64_t value = 0;
    std::uint8_t packed_8 = 0;
    if (!unpack72(text, value, packed_8)) return unpacked;
    const std::uint8_t packed_5 = packed_8 >> 3;
    const std::uint8_t packed_3 = packed_8 & 7;
    const std::uint8_t packed_flag = static_cast<std::uint8_t>(value >> 61);
    if (packed_flag == kFrameData || packed_flag == kFrameDirected) return unpacked;
    const std::uint64_t packed_callsign = (value >> 11) & ((static_cast<std::uint64_t>(1) << 50) - 1);
    const std::uint16_t packed_11 = static_cast<std::uint16_t>(value & ((1 << 11) - 1));
    const std::string callsign = unpackAlphaNumeric50(packed_callsign);
    const std::uint16_t num = static_cast<std::uint16_t>((packed_11 << 5) | packed_5);
    if (pType) *pType = packed_flag;
    if (pNum) *pNum = num;
    if (pBits3) *pBits3 = packed_3;
    unpacked.push_back(callsign);
    unpacked.push_back(std::string());
    return unpacked;
}

std::string packHeartbeatMessageL(const std::string& text, const std::string& callsign, int* n) {
    HeartbeatMatch m;
    if (!matchHeartbeat(text, m)) {
        if (n) *n = 0;
        return std::string();
    }
    const std::string extra = m.grid;
    const bool isAlt = startsWith(m.type, "CQ");
    if (callsign.empty()) {
        if (n) *n = 0;
        return std::string();
    }
    std::uint16_t packed_extra = nmaxgrid;
    if (extra.size() == 4 && gridPatternAt(extra, 0) != std::string::npos) packed_extra = packGrid(extra);
    std::uint8_t cqNumber = 0;  // hbs.key(type, 0)
    for (int k = 0; k < 8; ++k)
        if (m.type == kHbs[k]) {
            cqNumber = static_cast<std::uint8_t>(k);
            break;
        }
    if (isAlt) {
        packed_extra = static_cast<std::uint16_t>(packed_extra | (1 << 15));
        cqNumber = 0;  // cqs.key(type, 0)
        for (int k = 0; k < 8; ++k)
            if (m.type == kCqs[k]) {
                cqNumber = static_cast<std::uint8_t>(k);
                break;
            }
    }
    const std::string frame = packCompoundFrame(callsign, kFrameHeartbeat, packed_extra, cqNumber);
    if (frame.empty()) {
        if (n) *n = 0;
        return frame;
    }
    if (n) *n = static_cast<int>(m.length);
    return frame;
}

std::string packCompoundMessageL(const std::string& text, int* n) {
    CompoundMatch m;
    if (!matchCompound(text, m)) {
        if (n) *n = 0;
        return std::string();
    }
    const std::string num = trimmed(m.num);
    if (m.callsign.empty()) {
        if (n) *n = 0;
        return std::string();
    }
    std::uint8_t type = kFrameCompound;
    std::uint16_t extra = nmaxgrid;
    if (!m.cmd.empty() && commandValue(m.cmd) != -2 && isCommandAllowed(m.cmd)) {
        bool packedNum = false;
        const std::uint8_t inum = packNum(num, 0);
        extra = static_cast<std::uint16_t>(
            nusergrid + packCmd(static_cast<std::uint8_t>(commandValue(m.cmd)), inum, &packedNum));
        type = kFrameCompoundDirected;
    } else if (!m.grid.empty()) {
        extra = packGrid(m.grid);
    }
    const std::string frame = packCompoundFrame(m.callsign, type, extra, 0);
    if (n) *n = static_cast<int>(m.length);
    return frame;
}

std::string packDirectedMessageL(const std::string& text, const std::string& mycall, std::string* pTo,
                                 bool* pToCompound, std::string* pCmd, std::string* pNum, int* n) {
    DirectedMatch m;
    if (!matchDirected(text, m)) {
        if (n) *n = 0;
        return std::string();
    }
    std::string from = mycall;
    if (isCompoundCallsign(from)) from = "<....>";
    std::string to = m.callsign;
    const std::string cmd = m.cmd;
    const std::string num = m.num;
    if (cmd.empty()) {
        if (n) *n = 0;
        return std::string();
    }
    bool isToCompound = false;
    const bool validToCallsign = (to != mycall) && isValidCallsign(to, &isToCompound);
    if (!validToCallsign) {
        if (n) *n = 0;
        return std::string();
    }
    if (pTo) *pTo = to;
    if (pToCompound) *pToCompound = isToCompound;
    if (isToCompound) to = "<....>";
    if (!isCommandAllowed(cmd) && !isCommandAllowed(trimmed(cmd))) {
        if (n) *n = 0;
        return std::string();
    }
    bool numOK = false;
    const std::uint8_t inum = packNum(trimmed(num), &numOK);
    if (numOK && pNum) *pNum = num;

    bool portable_from = false, portable_to = false;
    const std::uint32_t packed_from = packCallsign(from, &portable_from);
    const std::uint32_t packed_to = packCallsign(to, &portable_to);
    if (packed_from == 0 || packed_to == 0) {
        if (n) *n = 0;
        return std::string();
    }
    std::string cmdOut;
    std::uint8_t packed_cmd = 0;
    if (commandValue(cmd) != -2) {
        cmdOut = cmd;
        packed_cmd = static_cast<std::uint8_t>(commandValue(cmdOut));
    }
    if (commandValue(trimmed(cmd)) != -2) {
        cmdOut = trimmed(cmd);
        packed_cmd = static_cast<std::uint8_t>(commandValue(cmdOut));
    }
    const std::uint8_t packed_flag = kFrameDirected;
    const std::uint8_t packed_extra =
        static_cast<std::uint8_t>(((portable_from ? 1 : 0) << 7) + ((portable_to ? 1 : 0) << 6) + inum);
    // [3][28][28][5],[2][6] = 72
    Bits bits = intToBits(packed_flag, 3);
    append(bits, intToBits(packed_from, 28));
    append(bits, intToBits(packed_to, 28));
    append(bits, intToBits(packed_cmd % 32, 5));
    if (pCmd) *pCmd = cmdOut;
    if (n) *n = static_cast<int>(m.length);
    return pack72(bitsToInt(bits, 0, bits.size()), packed_extra);
}

// DecodedText's buildCompound: parts 0 and 1, empty ones dropped, joined by '/'.
std::string buildCompound(const std::vector<std::string>& parts) {
    std::string out;
    for (std::size_t i = 0; i < 2 && i < parts.size(); ++i) {
        if (parts[i].empty()) continue;
        if (!out.empty()) out += '/';
        out += parts[i];
    }
    return out;
}

std::string join(const std::vector<std::string>& parts, std::size_t from, const std::string& sep) {
    std::string out;
    for (std::size_t i = from; i < parts.size(); ++i) {
        if (i > from) out += sep;
        out += parts[i];
    }
    return out;
}

}  // namespace

// ---- Public: Varicode ---------------------------------------------------------------

Frame::Frame() : type(FrameType::Unknown), isHeartbeat(false), isCq(false), isData(false), bits3(0) {}

bool unpack72bits(const std::string& text, std::uint64_t& value, std::uint8_t& rem) {
    return unpack72(text, value, rem);
}

std::string pack72bits(std::uint64_t value, std::uint8_t rem) { return pack72(value, rem); }

std::uint16_t unpack16bits(const std::string& value) {
    if (value.size() < 3) return 0;
    const int a = indexOf(kAlphabet, value[0]);
    const int b = indexOf(kAlphabet, value[1]);
    const int c = indexOf(kAlphabet, value[2]);
    const int unpacked = (kNAlphabet * kNAlphabet) * a + kNAlphabet * b + c;
    if (unpacked > (1 << 16) - 1) return 0;
    return static_cast<std::uint16_t>(unpacked & ((1 << 16) - 1));
}

std::string pack16bits(std::uint16_t packed) {
    std::string out;
    int tmp = packed / (kNAlphabet * kNAlphabet);
    out += kAlphabet[tmp];
    tmp = (packed - (tmp * (kNAlphabet * kNAlphabet))) / kNAlphabet;
    out += kAlphabet[tmp];
    tmp = packed % kNAlphabet;
    out += kAlphabet[tmp];
    return out;
}

std::uint32_t unpack32bits(const std::string& value) {
    if (value.size() < 6) return 0;
    return static_cast<std::uint32_t>(unpack16bits(value.substr(0, 3))) << 16 |
           unpack16bits(value.substr(value.size() - 3));
}

std::string pack32bits(std::uint32_t packed) {
    return pack16bits(static_cast<std::uint16_t>((packed & 0xFFFF0000u) >> 16)) +
           pack16bits(static_cast<std::uint16_t>(packed & 0xFFFF));
}

std::uint64_t unpack64bits(const std::string& value) {
    if (value.size() < 12) return 0;
    return static_cast<std::uint64_t>(unpack32bits(value.substr(0, 6))) << 32 |
           unpack32bits(value.substr(value.size() - 6));
}

std::string pack64bits(std::uint64_t packed) {
    return pack32bits(static_cast<std::uint32_t>(packed >> 32)) +
           pack32bits(static_cast<std::uint32_t>(packed & 0xFFFFFFFFu));
}

std::uint32_t packAlphaNumeric22(const std::string& value, bool isFlag) {
    std::string word;
    for (std::size_t i = 0; i < value.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(value[i]);
        if (isUpper(c) || isDigit(c) || c == '/' || c == ' ') word += static_cast<char>(c);
    }
    if (word.size() < 4) word += std::string(4 - word.size(), ' ');
    const std::uint32_t a = 38 * 38 * 38 * static_cast<std::uint32_t>(indexOf(kAlphanumeric, word[0]));
    const std::uint32_t b = 38 * 38 * static_cast<std::uint32_t>(indexOf(kAlphanumeric, word[1]));
    const std::uint32_t c = 38 * static_cast<std::uint32_t>(indexOf(kAlphanumeric, word[2]));
    const std::uint32_t d = static_cast<std::uint32_t>(indexOf(kAlphanumeric, word[3]));
    std::uint32_t packed = a + b + c + d;
    packed = (packed << 1) + (isFlag ? 1u : 0u);
    return packed;
}

std::string unpackAlphaNumeric22(std::uint32_t packed, bool* isFlag) {
    char word[4];
    if (isFlag) *isFlag = (packed & 1) != 0;
    packed >>= 1;
    for (int i = 3; i >= 0; --i) {
        word[i] = kAlphanumeric[packed % 38];
        packed /= 38;
    }
    return std::string(word, 4);
}

std::uint64_t packAlphaNumeric50(const std::string& value) {
    std::string word;
    for (std::size_t i = 0; i < value.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(value[i]);
        if (isUpper(c) || isDigit(c) || c == ' ' || c == '/' || c == '@') word += static_cast<char>(c);
    }
    if (word.size() > 3 && word[3] != '/') word.insert(3, 1, ' ');
    if (word.size() > 7 && word[7] != '/') word.insert(7, 1, ' ');
    if (word.size() < 11) word += std::string(11 - word.size(), ' ');
    typedef std::uint64_t U;
    const U a = U(38) * 38 * 38 * 2 * 38 * 38 * 38 * 2 * 38 * 38 * U(indexOf(kAlphanumeric, word[0]));
    const U b = U(38) * 38 * 38 * 2 * 38 * 38 * 38 * 2 * 38 * U(indexOf(kAlphanumeric, word[1]));
    const U c = U(38) * 38 * 38 * 2 * 38 * 38 * 38 * 2 * U(indexOf(kAlphanumeric, word[2]));
    const U d = U(38) * 38 * 38 * 2 * 38 * 38 * 38 * U(word[3] == '/' ? 1 : 0);
    const U e = U(38) * 38 * 38 * 2 * 38 * 38 * U(indexOf(kAlphanumeric, word[4]));
    const U f = U(38) * 38 * 38 * 2 * 38 * U(indexOf(kAlphanumeric, word[5]));
    const U g = U(38) * 38 * 38 * 2 * U(indexOf(kAlphanumeric, word[6]));
    const U h = U(38) * 38 * 38 * U(word[7] == '/' ? 1 : 0);
    const U i = U(38) * 38 * U(indexOf(kAlphanumeric, word[8]));
    const U j = U(38) * U(indexOf(kAlphanumeric, word[9]));
    const U k = U(indexOf(kAlphanumeric, word[10]));
    return a + b + c + d + e + f + g + h + i + j + k;
}

std::string unpackAlphaNumeric50(std::uint64_t packed) {
    char word[11];
    word[10] = kAlphanumeric[packed % 38];
    packed /= 38;
    word[9] = kAlphanumeric[packed % 38];
    packed /= 38;
    word[8] = kAlphanumeric[packed % 38];
    packed /= 38;
    word[7] = (packed % 2) ? '/' : ' ';
    packed /= 2;
    word[6] = kAlphanumeric[packed % 38];
    packed /= 38;
    word[5] = kAlphanumeric[packed % 38];
    packed /= 38;
    word[4] = kAlphanumeric[packed % 38];
    packed /= 38;
    word[3] = (packed % 2) ? '/' : ' ';
    packed /= 2;
    word[2] = kAlphanumeric[packed % 38];
    packed /= 38;
    word[1] = kAlphanumeric[packed % 38];
    packed /= 38;
    word[0] = kAlphanumeric[packed % 39];
    std::string value;
    for (int n = 0; n < 11; ++n)
        if (word[n] != ' ') value += word[n];
    return value;
}

std::uint32_t packCallsign(const std::string& value, bool* pPortable) {
    std::uint32_t packed = 0;
    std::string callsign = trimmed(toUpper(value));
    std::uint32_t base = 0;
    if (baseCallValue(callsign, &base)) return base;
    if (callsign.size() >= 2 && callsign.compare(callsign.size() - 2, 2, "/P") == 0) {
        callsign = callsign.substr(0, callsign.size() - 2);
        if (pPortable) *pPortable = true;
    }
    if (startsWith(callsign, "3DA0")) callsign = "3D0" + mid(callsign, 4);  // swaziland
    // guinea (Deviation: JS8Call reads at(2) of a 2-character "3X")
    if (startsWith(callsign, "3X") && callsign.size() > 2 && isUpper(static_cast<unsigned char>(callsign[2])))
        callsign = "Q" + mid(callsign, 2);
    const std::size_t slen = callsign.size();
    if (slen < 2 || slen > 6) return packed;
    std::vector<std::string> permutations(1, callsign);
    if (slen == 2) permutations.push_back(" " + callsign + "   ");
    if (slen == 3) {
        permutations.push_back(" " + callsign + "  ");
        permutations.push_back(callsign + "   ");
    }
    if (slen == 4) {
        permutations.push_back(" " + callsign + " ");
        permutations.push_back(callsign + "  ");
    }
    if (slen == 5) {
        permutations.push_back(" " + callsign);
        permutations.push_back(callsign + " ");
    }
    // pack_callsign_pattern; the last permutation that matches wins.
    std::string matched;
    for (std::size_t p = 0; p < permutations.size(); ++p) {
        const std::string& s = permutations[p];
        for (std::size_t at = 0; at + 6 <= s.size(); ++at) {
            const unsigned char c0 = static_cast<unsigned char>(s[at]), c1 = static_cast<unsigned char>(s[at + 1]),
                                c2 = static_cast<unsigned char>(s[at + 2]);
            bool ok = (isDigit(c0) || isUpper(c0) || c0 == ' ') && (isDigit(c1) || isUpper(c1)) && isDigit(c2);
            for (int k = 3; k < 6 && ok; ++k) {
                const unsigned char ck = static_cast<unsigned char>(s[at + static_cast<std::size_t>(k)]);
                ok = isUpper(ck) || ck == ' ';
            }
            if (ok) {
                matched = s.substr(at, 6);
                break;
            }
        }
    }
    if (matched.size() < 6) return packed;
    packed = static_cast<std::uint32_t>(indexOf(kAlphanumeric, matched[0]));
    packed = 36 * packed + static_cast<std::uint32_t>(indexOf(kAlphanumeric, matched[1]));
    packed = 10 * packed + static_cast<std::uint32_t>(indexOf(kAlphanumeric, matched[2]));
    packed = 27 * packed + static_cast<std::uint32_t>(indexOf(kAlphanumeric, matched[3])) - 10;
    packed = 27 * packed + static_cast<std::uint32_t>(indexOf(kAlphanumeric, matched[4])) - 10;
    packed = 27 * packed + static_cast<std::uint32_t>(indexOf(kAlphanumeric, matched[5])) - 10;
    return packed;
}

std::string unpackCallsign(std::uint32_t value, bool portable) {
    for (int i = 0; i < kBaseCallCount; ++i)
        if (nbasecall + kBaseCalls[i].offset == value) return kBaseCalls[i].key;
    char word[6];
    word[5] = kAlphanumeric[value % 27 + 10];
    value /= 27;
    word[4] = kAlphanumeric[value % 27 + 10];
    value /= 27;
    word[3] = kAlphanumeric[value % 27 + 10];
    value /= 27;
    word[2] = kAlphanumeric[value % 10];
    value /= 10;
    word[1] = kAlphanumeric[value % 36];
    value /= 36;
    word[0] = value < 39 ? kAlphanumeric[value] : ' ';  // value < 38 for 28 bits
    std::string callsign(word, 6);
    if (startsWith(callsign, "3D0")) callsign = "3DA0" + mid(callsign, 3);
    if (startsWith(callsign, "Q") && callsign.size() > 1 && isUpper(static_cast<unsigned char>(callsign[1])))
        callsign = "3X" + mid(callsign, 1);
    if (portable) callsign = trimmed(callsign) + "/P";
    return trimmed(callsign);
}

std::string deg2grid(float dlong, float dlat) {
    char grid[6];
    if (dlong < -180) dlong += 360;
    if (dlong > 180) dlong -= 360;
    const int nlong = int(60.0 * (180.0 - dlong) / 5);
    int n1 = nlong / 240;
    int n2 = (nlong - 240 * n1) / 24;
    int n3 = (nlong - 240 * n1 - 24 * n2);
    grid[0] = static_cast<char>('A' + n1);
    grid[2] = static_cast<char>('0' + n2);
    grid[4] = static_cast<char>('a' + n3);
    const int nlat = int(60.0 * (dlat + 90) / 2.5);
    n1 = nlat / 240;
    n2 = (nlat - 240 * n1) / 24;
    n3 = (nlat - 240 * n1 - 24 * n2);
    grid[1] = static_cast<char>('A' + n1);
    grid[3] = static_cast<char>('0' + n2);
    grid[5] = static_cast<char>('a' + n3);
    return std::string(grid, 6);
}

void grid2deg(const std::string& grid, float& dlong, float& dlat) {
    std::string g = grid;
    if (g.size() < 6) g = grid.substr(0, 4) + "mm";
    std::string head = toUpper(g.substr(0, 4)), tail = g.substr(g.size() - 2);
    for (std::size_t i = 0; i < tail.size(); ++i)
        if (isUpper(static_cast<unsigned char>(tail[i]))) tail[i] = static_cast<char>(tail[i] + 32);
    g = head + tail;
    if (g.size() < 6) g += std::string(6 - g.size(), 'm');  // only for a grid under 4 characters
    const int nlong = 180 - 20 * (g[0] - 'A');
    const int n20d = 2 * (g[2] - '0');
    const float xminlong = static_cast<float>(5 * (g[4] - 'a' + 0.5));
    dlong = static_cast<float>(nlong - n20d - xminlong / 60.0);
    const int nlat = -90 + 10 * (g[1] - 'A') + g[3] - '0';
    const float xminlat = static_cast<float>(2.5 * (g[5] - 'a' + 0.5));
    dlat = static_cast<float>(nlat + xminlat / 60.0);
}

std::uint16_t packGrid(const std::string& value) {
    const std::string grid = trimmed(value);
    if (grid.size() < 4) return (1 << 15) - 1;
    float dlong = 0, dlat = 0;
    grid2deg(grid.substr(0, 4), dlong, dlat);
    const int ilong = static_cast<int>(dlong);
    const int ilat = static_cast<int>(dlat + 90);
    return static_cast<std::uint16_t>(((ilong + 180) / 2) * 180 + ilat);
}

std::string unpackGrid(std::uint16_t value) {
    if (value > nbasegrid) return std::string();
    const float dlat = static_cast<float>(value % 180 - 90);
    const float dlong = static_cast<float>(value / 180 * 2 - 180 + 2);
    return deg2grid(dlong, dlat).substr(0, 4);
}

std::uint8_t packNum(const std::string& num, bool* ok) {
    if (num.empty()) {
        if (ok) *ok = false;
        return 0;
    }
    const int inum = std::max(-30, std::min(toInt(num, ok), 31));
    return static_cast<std::uint8_t>(inum + 30 + 1);
}

std::uint8_t packCmd(std::uint8_t cmd, std::uint8_t num, bool* pPackedNum) {
    const std::string cmdStr = commandName(cmd);
    std::uint8_t value = 0;
    if (isSNRCommand(cmdStr)) {
        // [1][X][6]: X = 0 SNR, 1 HEARTBEAT SNR
        value = static_cast<std::uint8_t>(((1 << 1) | (cmdStr == " HEARTBEAT SNR" ? 1 : 0)) << 6);
        value = static_cast<std::uint8_t>(value + (num & ((1 << 6) - 1)));
        if (pPackedNum) *pPackedNum = true;
    } else {
        value = cmd & ((1 << 7) - 1);
        if (pPackedNum) *pPackedNum = false;
    }
    return value;
}

std::uint8_t unpackCmd(std::uint8_t value, std::uint8_t* pNum) {
    if (value & (1 << 7)) {
        if (pNum) *pNum = value & ((1 << 6) - 1);
        int cmd = commandValue(" SNR");
        if (value & (1 << 6)) cmd = commandValue(" HEARTBEAT SNR");
        return static_cast<std::uint8_t>(cmd);
    }
    if (pNum) *pNum = 0;
    return value & ((1 << 7) - 1);
}

std::string formatSNR(int snr) {
    if (snr < -60 || snr > 60) return std::string();
    // QString("%1%2").arg(sign).arg(snr, width, 10, '0'): zero padded after the sign.
    char buf[16];
    if (snr < 0)
        std::snprintf(buf, sizeof buf, "-%02d", -snr);
    else
        std::snprintf(buf, sizeof buf, "+%02d", snr);
    return buf;
}

int commandValue(const std::string& cmd) {
    for (int i = 0; i < kDirectedCmdCount; ++i)
        if (cmd == kDirectedCmds[i].key) return kDirectedCmds[i].value;
    return -2;
}

std::string commandName(int value) {
    for (int i = 0; i < kDirectedCmdCount; ++i)
        if (kDirectedCmds[i].value == value) return kDirectedCmds[i].key;
    return std::string();
}

bool isSNRCommand(const std::string& cmd) {
    const int v = commandValue(cmd);
    return v != -2 && inSet(v, kSnrCmds, 2);
}

bool isCommandAllowed(const std::string& cmd) {
    const int v = commandValue(cmd);
    return v >= -1 && v <= 31;  // allowed_cmds = {-1, 0..31}
}

bool isCommandBuffered(const std::string& cmd) {
    const int v = commandValue(cmd);
    return v != -2 && (cmd.find(' ') != std::string::npos ||
                       inSet(v, kBufferedCmds, static_cast<int>(sizeof kBufferedCmds / sizeof kBufferedCmds[0])));
}

int isCommandChecksumed(const std::string& cmd) {
    const int v = commandValue(cmd);
    if (v == -2) return 0;
    for (std::size_t i = 0; i < sizeof kChecksumCmds / sizeof kChecksumCmds[0]; ++i)
        if (kChecksumCmds[i].cmd == v) return kChecksumCmds[i].bits;
    return 0;
}

bool isCommandAutoreply(const std::string& cmd) {
    const int v = commandValue(cmd);
    return v != -2 && inSet(v, kAutoreplyCmds, static_cast<int>(sizeof kAutoreplyCmds / sizeof kAutoreplyCmds[0]));
}

namespace {

bool isValidCompoundCallsign(const std::string& callsign) {
    if (callsign.size() - static_cast<std::size_t>(std::count(callsign.begin(), callsign.end(), '/')) > 9)
        return false;
    const std::size_t index = callsign.find('/');
    if (index != std::string::npos) return !baseCallValue(callsign.substr(0, index), 0);
    if (startsWith(callsign, "@")) return true;
    return callsign.size() > 2 && hasDigitLetterPair(callsign);
}

bool compoundWhole(const std::string& callsign) {
    // "^" + compound_callsign_pattern, capturedLength() == length()
    return !callsign.empty() && matchCompoundCallsignAt(callsign, 0) == callsign.size();
}

}  // namespace

bool isValidCallsign(const std::string& callsign, bool* pIsCompound) {
    if (baseCallValue(callsign, 0)) {
        if (pIsCompound) *pIsCompound = false;
        return true;
    }
    if (baseCallsignWhole(callsign)) {
        if (pIsCompound) *pIsCompound = false;
        return callsign.size() > 2 && hasDigitLetterPair(callsign);
    }
    if (compoundWhole(callsign)) {
        const bool isValid = isValidCompoundCallsign(callsign);
        if (pIsCompound) *pIsCompound = isValid;
        return isValid;
    }
    if (pIsCompound) *pIsCompound = false;
    return false;
}

bool isCompoundCallsign(const std::string& callsign) {
    if (baseCallValue(callsign, 0) && !startsWith(callsign, "@")) return false;
    if (baseCallsignWhole(callsign)) return false;
    if (!compoundWhole(callsign)) return false;
    return isValidCompoundCallsign(callsign);
}

bool isGroupAllowed(const std::string& group) { return group != "@APRSIS" && group != "@JS8NET"; }

std::vector<std::string> parseCallsigns(const std::string& input) {
    std::vector<std::string> callsigns;
    std::size_t pos = 0;
    while (pos < input.size()) {
        const std::size_t end = matchCompoundCallsignAt(input, pos);
        if (end == std::string::npos) {
            ++pos;
            continue;
        }
        const std::string callsign = trimmed(input.substr(pos, end - pos));
        pos = end > pos ? end : pos + 1;
        if (!isValidCallsign(callsign, 0)) continue;
        bool hasGrid = false;
        for (std::size_t k = 0; k < callsign.size() && !hasGrid; ++k)
            hasGrid = gridPatternAt(callsign, k) != std::string::npos;
        if (hasGrid) continue;
        callsigns.push_back(callsign);
    }
    return callsigns;
}

std::vector<std::string> parseGrids(const std::string& input) {
    std::vector<std::string> grids;
    std::size_t pos = 0;
    while (pos < input.size()) {
        const std::size_t end = gridPatternAt(input, pos);
        if (end == std::string::npos) {
            ++pos;
            continue;
        }
        const std::string grid = input.substr(pos, end - pos);
        pos = end;
        if (grid == "RR73") continue;
        grids.push_back(grid);
    }
    return grids;
}

std::string cqString(int number) { return number >= 0 && number < 8 ? kCqs[number] : std::string(); }
std::string hbString(int number) { return number >= 0 && number < 8 ? kHbs[number] : std::string(); }

bool startsWithCQ(const std::string& text) {
    for (int i = 0; i < 8; ++i)
        if (startsWith(text, kCqs[i])) return true;
    return false;
}

bool startsWithHB(const std::string& text) {
    for (int i = 0; i < 8; ++i)
        if (startsWith(text, kHbs[i])) return true;
    return false;
}

std::string checksum16(const std::string& input) {
    std::string checksum = pack16bits(crc16Kermit(input));
    if (checksum.size() < 3) checksum += std::string(3 - checksum.size(), ' ');
    return checksum;
}

bool checksum16Valid(const std::string& checksum, const std::string& input) {
    return pack16bits(crc16Kermit(input)) == checksum;
}

std::string checksum32(const std::string& input) {
    std::string checksum = pack32bits(crc32Bzip2(input));
    if (checksum.size() < 6) checksum += std::string(6 - checksum.size(), ' ');
    return checksum;
}

bool checksum32Valid(const std::string& checksum, const std::string& input) {
    return pack32bits(crc32Bzip2(input)) == checksum;
}

std::string packHeartbeatMessage(const std::string& text, const std::string& callsign, int* n) {
    return packHeartbeatMessageL(utf8ToLatin1(text), callsign, n);
}

std::vector<std::string> unpackHeartbeatMessage(const std::string& frame, std::uint8_t* pType, bool* isAlt,
                                                std::uint8_t* pBits3) {
    std::uint8_t type = kFrameHeartbeat, bits3 = 0;
    std::uint16_t num = nmaxgrid;
    std::vector<std::string> unpacked = unpackCompoundFrameImpl(frame, &type, &num, &bits3);
    if (unpacked.empty() || type != kFrameHeartbeat) return std::vector<std::string>();
    unpacked.push_back(unpackGrid(static_cast<std::uint16_t>(num & ((1 << 15) - 1))));
    if (isAlt) *isAlt = (num & (1 << 15)) != 0;
    if (pType) *pType = type;
    if (pBits3) *pBits3 = bits3;
    return unpacked;
}

std::string packCompoundMessage(const std::string& text, int* n) { return packCompoundMessageL(utf8ToLatin1(text), n); }

std::vector<std::string> unpackCompoundMessage(const std::string& frame, std::uint8_t* pType, std::uint8_t* pBits3) {
    std::uint8_t type = kFrameCompound, bits3 = 0;
    std::uint16_t extra = nmaxgrid;
    std::vector<std::string> unpacked = unpackCompoundFrameImpl(frame, &type, &extra, &bits3);
    if (unpacked.empty() || (type != kFrameCompound && type != kFrameCompoundDirected))
        return std::vector<std::string>();
    if (extra <= nbasegrid) {
        unpacked.push_back(" " + unpackGrid(extra));
    } else if (nusergrid <= extra && extra < nmaxgrid) {
        std::uint8_t num = 0;
        const std::uint8_t cmd = unpackCmd(static_cast<std::uint8_t>(extra - nusergrid), &num);
        const std::string cmdStr = commandName(cmd);
        unpacked.push_back(cmdStr);
        if (isSNRCommand(cmdStr)) unpacked.push_back(formatSNR(num - 31));
    }
    if (pType) *pType = type;
    if (pBits3) *pBits3 = bits3;
    return unpacked;
}

std::string packCompoundFrame(const std::string& callsign, std::uint8_t type, std::uint16_t num, std::uint8_t bits3) {
    if (type == kFrameData || type == kFrameDirected) return std::string();
    const std::uint8_t packed_flag = type;
    const std::uint64_t packed_callsign = packAlphaNumeric50(callsign);
    if (packed_callsign == 0) return std::string();
    const std::uint16_t mask11 = ((1 << 11) - 1) << 5;
    const std::uint8_t mask5 = (1 << 5) - 1;
    const std::uint16_t packed_11 = static_cast<std::uint16_t>((num & mask11) >> 5);
    const std::uint8_t packed_5 = num & mask5;
    const std::uint8_t packed_8 = static_cast<std::uint8_t>((packed_5 << 3) | bits3);
    // [3][50][11],[5][3] = 72
    Bits bits = intToBits(packed_flag, 3);
    append(bits, intToBits(packed_callsign, 50));
    append(bits, intToBits(packed_11, 11));
    return pack72(bitsToInt(bits, 0, bits.size()), packed_8);
}

std::vector<std::string> unpackCompoundFrame(const std::string& frame, std::uint8_t* pType, std::uint16_t* pNum,
                                             std::uint8_t* pBits3) {
    return unpackCompoundFrameImpl(frame, pType, pNum, pBits3);
}

std::string packDirectedMessage(const std::string& text, const std::string& mycall, std::string* pTo,
                                bool* pToCompound, std::string* pCmd, std::string* pNum, int* n) {
    return packDirectedMessageL(utf8ToLatin1(text), mycall, pTo, pToCompound, pCmd, pNum, n);
}

std::vector<std::string> unpackDirectedMessage(const std::string& frame, std::uint8_t* pType) {
    std::vector<std::string> unpacked;
    if (!frameOk(frame)) return unpacked;
    std::uint64_t value = 0;
    std::uint8_t extra = 0;
    if (!unpack72(frame, value, extra)) return unpacked;
    // [3][28][28][5],[2][6] = 72
    const std::uint8_t packed_flag = static_cast<std::uint8_t>(value >> 61);
    if (packed_flag != kFrameDirected) return unpacked;
    const std::uint32_t packed_from = static_cast<std::uint32_t>((value >> 33) & ((1u << 28) - 1));
    const std::uint32_t packed_to = static_cast<std::uint32_t>((value >> 5) & ((1u << 28) - 1));
    const std::uint8_t packed_cmd = static_cast<std::uint8_t>(value & 31);
    const bool portable_from = ((extra >> 7) & 1) == 1;
    const bool portable_to = ((extra >> 6) & 1) == 1;
    extra = extra % 64;
    unpacked.push_back(unpackCallsign(packed_from, portable_from));
    unpacked.push_back(unpackCallsign(packed_to, portable_to));
    const std::string cmd = commandName(packed_cmd % 32);
    unpacked.push_back(cmd);
    if (extra != 0) {
        if (isSNRCommand(cmd))
            unpacked.push_back(formatSNR(static_cast<int>(extra) - 31));
        else
            unpacked.push_back(numberString(extra - 31));
    }
    if (pType) *pType = packed_flag;
    return unpacked;
}

std::string packDataMessage(const std::string& text, int* n) { return packDataMessageL(utf8ToLatin1(text), n); }

std::string unpackDataMessage(const std::string& frame) { return latin1ToUtf8(unpackDataMessageL(frame, 0)); }

std::string packFastDataMessage(const std::string& text, int* n) {
    return packFastDataMessageL(utf8ToLatin1(text), n);
}

std::string unpackFastDataMessage(const std::string& frame) { return latin1ToUtf8(unpackFastDataMessageL(frame)); }

std::vector<std::pair<int, std::vector<bool> > > huffEncode(const std::string& text) {
    return huffEncodeL(utf8ToLatin1(text));
}

std::string huffDecode(const std::vector<bool>& bits) { return huffDecodeL(bits); }

std::vector<JscCodeword> jscCompress(const std::string& text) { return compressL(utf8ToLatin1(text)); }

std::string jscDecompress(const std::vector<bool>& bits) { return latin1ToUtf8(decompressL(bits)); }

std::vector<bool> jscCodeword(std::uint32_t index, bool separate) { return codeword(index, separate); }

bool jscLookup(const std::string& word, std::uint32_t* index) {
    bool ok = false;
    const std::string w = utf8ToLatin1(word);
    const std::uint32_t i = jscLookupC(w.c_str(), &ok);
    if (index) *index = i;
    return ok;
}

bool jscExists(const std::string& word, std::uint32_t* index) {
    bool found = false;
    const std::string w = utf8ToLatin1(word);
    const std::uint32_t i = jscLookupC(w.c_str(), &found);
    if (index) *index = i;
    return found && jsc().mapSize[i] == w.size();
}

std::uint32_t jscSize() { return jscdata::kWordCount; }

std::string jscWord(std::uint32_t index) {
    return index < jscdata::kWordCount ? latin1ToUtf8(jsc().word[index]) : std::string();
}

// ---- Public: DecodedText ---------------------------------------------------------------

bool unpackFrame(const std::string& frame12, int bits3, Frame& out) {
    out = Frame();
    out.frame = frame12;
    out.bits3 = bits3;
    out.text = frame12;
    const std::string m = trimmed(frame12);
    if (m.size() < 12 || m.find(' ') != std::string::npos) return false;
    // Deviation: a frame is exactly 12 characters of the frame alphabet.
    std::uint64_t value = 0;
    std::uint8_t rem = 0;
    if (m.size() != 12 || !unpack72(m, value, rem)) return false;
    const bool dataFlag = (bits3 & TxData) == TxData;

    // tryUnpackFastData
    if (dataFlag) {
        const std::string data = latin1ToUtf8(unpackFastDataMessageL(m));
        if (data.empty()) return false;  // the other strategies refuse TxData frames
        out.text = data;
        out.type = FrameType::DataCompressed;
        out.isData = true;
        return true;
    }

    // tryUnpackData
    {
        bool compressed = false;
        const std::string data = latin1ToUtf8(unpackDataMessageL(m, &compressed));
        if (!data.empty()) {
            out.text = data;
            out.type = compressed ? FrameType::DataCompressed : FrameType::Data;
            out.isData = true;
            return true;
        }
    }

    // tryUnpackHeartbeat
    {
        bool isAlt = false;
        std::uint8_t type = kFrameUnknown, hb3 = 0;
        const std::vector<std::string> parts = unpackHeartbeatMessage(m, &type, &isAlt, &hb3);
        if (parts.size() >= 2) {
            out.type = static_cast<FrameType>(type);
            out.isHeartbeat = true;
            out.isCq = isAlt;
            out.extra = parts.size() > 2 ? parts[2] : std::string();
            out.grid = out.extra;
            out.from = buildCompound(parts);
            std::string message = out.from + ": ";
            if (isAlt) {
                out.to = "@ALLCALL";
                out.cmd = cqString(hb3);
                message += "@ALLCALL " + out.cmd;
            } else {
                const std::string sbits3 = hbString(hb3);
                out.to = "@HB";
                out.cmd = sbits3 == "HB" ? "HEARTBEAT" : sbits3;
                message += "@HB " + out.cmd;
            }
            message += " " + out.extra + " ";
            out.text = message;
            return true;
        }
    }

    // tryUnpackCompound
    {
        std::uint8_t type = kFrameUnknown, cb3 = 0;
        const std::vector<std::string> parts = unpackCompoundMessage(m, &type, &cb3);
        if (parts.size() >= 2) {
            out.type = static_cast<FrameType>(type);
            out.extra = join(parts, 2, " ");
            const std::string compound = buildCompound(parts);
            if (type == kFrameCompound) {
                out.from = compound;
                out.text = compound + ": ";
                if (parts.size() > 2) out.grid = trimmed(parts[2]);
            } else if (type == kFrameCompoundDirected) {
                out.from = "<....>";
                out.to = compound;
                out.text = compound + out.extra + " ";
                if (parts.size() > 2) out.cmd = trimmed(parts[2]);
                if (parts.size() > 3) out.num = parts[3];
            }
            return true;
        }
    }

    // tryUnpackDirected
    {
        std::uint8_t type = kFrameUnknown;
        const std::vector<std::string> parts = unpackDirectedMessage(m, &type);
        if (!parts.empty()) {
            if (parts.size() == 3 || parts.size() == 4)
                out.text = parts[0] + ": " + parts[1] + join(parts, 2, " ") + " ";
            else
                out.text = join(parts, 0, "");
            out.type = static_cast<FrameType>(type);
            out.from = parts[0];
            out.to = parts.size() > 1 ? parts[1] : std::string();
            out.cmd = parts.size() > 2 ? trimmed(parts[2]) : std::string();
            out.num = parts.size() > 3 ? parts[3] : std::string();
            return true;
        }
    }
    return false;
}

// ---- Public: buildMessageFrames ---------------------------------------------------------

std::vector<std::pair<std::string, int> > buildFrames(const std::string& mycall, const std::string& mygrid,
                                                      const std::string& text, const std::string& selectedCall,
                                                      bool forceIdentify, bool forceData, int submode,
                                                      MessageInfo* info) {
    const bool mycallCompound = isCompoundCallsign(mycall);
    std::vector<std::pair<std::string, int> > lineFrames;
    std::string line = utf8ToLatin1(text);

    bool hasDirected = false;  // once we find a directed call, data encode the rest of the line
    bool hasData = false;      // the same once data was sent
    if (forceData) {
        forceIdentify = false;
        hasData = true;
    }

    // AUTO_REMOVE_MYCALL
    if (startsWith(line, mycall + ":") || startsWith(line, mycall + " "))
        line = lstrip(mid(line, mycall.size() + 1));

    // AUTO_PREPEND_DIRECTED (+ _ALLOW_TEXT_CALLSIGNS)
    if (!selectedCall.empty() && !startsWith(line, selectedCall) && !startsWith(line, "`") && !forceData) {
        const bool lineStartsWithBaseCall = startsWith(line, "@ALLCALL") || startsWithCQ(line) || startsWithHB(line);
        const std::vector<std::string> calls = parseCallsigns(line);
        const bool lineStartsWithStandardCall =
            !calls.empty() && startsWith(line, calls.front()) && calls.front().size() > 3;
        if (!lineStartsWithBaseCall && !lineStartsWithStandardCall) {
            const std::string sep = startsWith(line, " ") ? "" : " ";
            line = selectedCall + sep + line;
        }
    }

    while (!line.empty()) {
        std::string frame;
        bool useBcn = false, useCmp = false, useDir = false, useDat = false;

        int l = 0;
        const std::string bcnFrame = packHeartbeatMessageL(line, mycall, &l);
        int o = 0;
        const std::string cmpFrame = packCompoundMessageL(line, &o);
        int n = 0;
        std::string dirCmd, dirTo, dirNum;
        bool dirToCompound = false;
        const std::string dirFrame = packDirectedMessageL(line, mycall, &dirTo, &dirToCompound, &dirCmd, &dirNum, &n);

        // ALLOW_FORCE_IDENTIFY
        const bool isLikelyDataFrame = lineFrames.empty() && selectedCall.empty() && dirTo.empty() && l == 0 && o == 0;
        if (forceIdentify && isLikelyDataFrame && line.find(mycall) == std::string::npos)
            line = mycall + ": " + line;

        int m = 0;
        bool fastDataFrame = false;
        std::string datFrame;
        if (submode == SubmodeNormal) {
            datFrame = packDataMessageL(line, &m);
            fastDataFrame = false;
        } else {
            datFrame = packFastDataMessageL(line, &m);
            fastDataFrame = true;
        }

        if (!hasDirected && !hasData && l > 0) {
            useBcn = true;
            hasDirected = false;
            frame = bcnFrame;
        } else if (!hasDirected && !hasData && o > 0) {
            useCmp = true;
            hasDirected = false;
            frame = cmpFrame;
        } else if (!hasDirected && !hasData && n > 0) {
            useDir = true;
            hasDirected = true;
            frame = dirFrame;
        } else if (m > 0) {
            useDat = true;
            hasData = true;
            frame = datFrame;
        }

        if (!useBcn && !useCmp && !useDir && !useDat) return std::vector<std::pair<std::string, int> >();  // Deviation

        if (useBcn) {
            lineFrames.push_back(std::make_pair(frame, static_cast<int>(TxNormal)));
            line = mid(line, static_cast<std::size_t>(l));
        }
        if (useCmp) {
            lineFrames.push_back(std::make_pair(frame, static_cast<int>(TxNormal)));
            line = mid(line, static_cast<std::size_t>(o));
        }
        if (useDir) {
            bool shouldUseStandardFrame = true;
            // ALLOW_SEND_COMPOUND_DIRECTED: a compound from and / or to goes as
            // <MYCALL GRID> then <TO CMD> compound frames.
            if (mycallCompound || dirToCompound) {
                const std::string deCompoundFrame = packCompoundMessageL("`" + mycall + " " + mygrid, 0);
                if (!deCompoundFrame.empty()) lineFrames.push_back(std::make_pair(deCompoundFrame, static_cast<int>(TxNormal)));
                const std::string dirCompoundFrame = packCompoundMessageL("`" + dirTo + dirCmd + dirNum, 0);
                if (!dirCompoundFrame.empty())
                    lineFrames.push_back(std::make_pair(dirCompoundFrame, static_cast<int>(TxNormal)));
                shouldUseStandardFrame = false;
            }
            if (shouldUseStandardFrame) lineFrames.push_back(std::make_pair(frame, static_cast<int>(TxNormal)));
            line = mid(line, static_cast<std::size_t>(n));

            // a checksum for buffered commands with line data
            if (isCommandBuffered(dirCmd) && !line.empty()) {
                line = lstrip(line);
                const int checksumSize = isCommandChecksumed(dirCmd);
                if (checksumSize == 32)
                    line = line + " " + checksum32(latin1ToUtf8(line));
                else if (checksumSize == 16)
                    line = line + " " + checksum16(latin1ToUtf8(line));
            }
            if (info) {
                info->dirCmd = dirCmd;
                info->dirTo = dirTo;
                info->dirNum = dirNum;
            }
        }
        if (useDat) {
            lineFrames.push_back(std::make_pair(frame, static_cast<int>(fastDataFrame ? TxData : TxNormal)));
            line = mid(line, static_cast<std::size_t>(m));
        }
    }

    if (!lineFrames.empty()) {
        lineFrames.front().second |= TxFirst;
        lineFrames.back().second |= TxLast;
    }
    return lineFrames;
}

}  // namespace js8
}  // namespace dec
