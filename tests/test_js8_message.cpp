// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_js8_message.cpp
//  Layer:  Tests (library libtuiradio-decoders)
//
//  What this file does
//  -------------------
//  Self-checking test of the JS8 message layer (Js8Message.h, a port of
//  JS8Call's varicode.cpp / jsc.cpp / decodedtext.cpp).  Prints PASS/FAIL
//  per check and returns nonzero if anything failed.
//    - CRC-16/KERMIT and CRC-32/BZIP2 against the CRC catalogue's check
//      values; base-41 packing; the 72-bit frame packing;
//    - callsigns, groups, /P, the 3DA0 / 3X workarounds; every 4-character
//      locator AA00..RR99 packs and unpacks to itself; commands, numbers,
//      SNR formatting; callsign validity (standard, compound, groups);
//    - known frames worked out by hand from varicode.cpp's bit layouts (see
//      knownVectors(): the arithmetic is written out there);
//    - buildFrames -> unpackFrame round trips for every frame kind:
//      heartbeat, CQ, directed with and without numbers, groups, compound
//      from / to, checksummed (MSG) data, multi-frame free text (normal and
//      fast submodes), huffman and JSC data, forceIdentify, selectedCall;
//    - JSC: every dictionary word decodes from its codeword; lookup finds
//      every word but the two JS8Call's own tables cannot reach; English
//      text compresses and decompresses to itself;
//    - fuzz: random frames (alphabet and arbitrary bytes) with random bits3
//      and random text to send: nothing crashes, the text is valid UTF-8,
//      whatever buildFrames makes unpacks.
//
//  How it fits in
//  --------------
//  make UPDATE=0 bin/test_js8_message (the dictionary is generated data:
//  build/gen/Js8JscData.cpp).  Sanitizers, from the repository root after
//  that make:
//    c++ -std=c++11 -g -O1 -fsanitize=address,undefined -Isrc \
//        src/decoders/Js8Message.cpp build/gen/Js8JscData.cpp \
//        tests/test_js8_message.cpp -o js8_san
//
//  Contributing
//  ------------
//  Add a check per new feature; say where each known vector comes from.
// ============================================================================
#include "decoders/Js8Message.h"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace dec;
using namespace dec::js8;

namespace {

int failures = 0, passes = 0;

void check(bool ok, const std::string& what) {
    std::printf("%s  %s\n", ok ? "PASS" : "FAIL", what.c_str());
    if (ok)
        ++passes;
    else
        ++failures;
}

// Counted silently (for the big loops); one line at the end.
struct Tally {
    long ok, bad;
    std::string firstBad;
    Tally() : ok(0), bad(0) {}
    void add(bool good, const std::string& what) {
        if (good) {
            ++ok;
        } else {
            if (bad == 0) firstBad = what;
            ++bad;
        }
    }
    void report(const std::string& what) {
        char buf[64];
        std::snprintf(buf, sizeof buf, " (%ld cases)", ok + bad);
        check(bad == 0, what + buf + (bad ? ", first failure: " + firstBad : std::string()));
    }
};

// a small deterministic generator (the same numbers on every platform)
struct Rng {
    unsigned long long s;
    explicit Rng(unsigned long long seed) : s(seed * 2862933555777941757ULL + 3037000493ULL) {}
    unsigned next() {
        s = s * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<unsigned>(s >> 33);
    }
};

bool validUtf8(const std::string& s) {
    std::size_t i = 0;
    while (i < s.size()) {
        const unsigned char c = static_cast<unsigned char>(s[i]);
        int len = c < 0x80 ? 1 : (c & 0xE0) == 0xC0 ? 2 : (c & 0xF0) == 0xE0 ? 3 : (c & 0xF8) == 0xF0 ? 4 : 0;
        if (len == 0 || i + static_cast<std::size_t>(len) > s.size()) return false;
        if (len == 2 && c < 0xC2) return false;  // overlong
        for (int k = 1; k < len; ++k)
            if ((static_cast<unsigned char>(s[i + static_cast<std::size_t>(k)]) & 0xC0) != 0x80) return false;
        i += static_cast<std::size_t>(len);
    }
    return true;
}

typedef std::vector<std::pair<std::string, int> > Frames;

// The frames' display texts, concatenated (as JS8Call's window shows them).
std::string decodeAll(const Frames& frames, std::vector<Frame>* out = 0) {
    std::string text;
    for (std::size_t i = 0; i < frames.size(); ++i) {
        Frame f;
        unpackFrame(frames[i].first, frames[i].second, f);
        text += f.text;
        if (out) out->push_back(f);
    }
    return text;
}

std::string q(const std::string& s) { return "\"" + s + "\""; }

// ------------------------------------------------------------ primitives
void testPrimitives() {
    std::printf("-- primitives\n");
    // CRC catalogue (reveng) check values over "123456789":
    // CRC-16/KERMIT 0x2189, CRC-32/BZIP2 0xFC891918.
    check(checksum16("123456789") == pack16bits(0x2189), "checksum16 = CRC-16/KERMIT check value 0x2189");
    check(checksum32("123456789") == pack32bits(0xFC891918u), "checksum32 = CRC-32/BZIP2 check value 0xFC891918");
    check(checksum16Valid(checksum16("HELLO THERE"), "HELLO THERE") && !checksum16Valid("000", "HELLO THERE"),
          "checksum16Valid");
    check(checksum32Valid(checksum32("HELLO"), "HELLO") && !checksum32Valid(checksum32("HELLO"), "HELL0"),
          "checksum32Valid");
    // base 41: 0x2189 = 8585 = 5*1681 + 4*41 + 16 -> "54G"
    check(pack16bits(0x2189) == "54G" && unpack16bits("54G") == 0x2189, "pack16bits 0x2189 = \"54G\" (by hand)");
    check(unpack16bits("???") == 0, "unpack16bits over 16 bits (\"???\" = 70643) is 0");
    Tally t16;
    for (unsigned v = 0; v < 65536; v += 7) t16.add(unpack16bits(pack16bits(static_cast<std::uint16_t>(v))) == v, "16");
    t16.report("pack16bits / unpack16bits round trip");
    check(unpack32bits(pack32bits(0xDEADBEEFu)) == 0xDEADBEEFu, "pack32bits / unpack32bits");
    check(unpack64bits(pack64bits(0x0123456789ABCDEFull)) == 0x0123456789ABCDEFull, "pack64bits / unpack64bits");

    Rng rng(1);
    Tally t72;
    for (int i = 0; i < 20000; ++i) {
        const std::uint64_t v = (static_cast<std::uint64_t>(rng.next()) << 32) ^ rng.next();
        const std::uint8_t r = static_cast<std::uint8_t>(rng.next());
        std::uint64_t v2 = 0;
        std::uint8_t r2 = 0;
        const std::string f = pack72bits(v, r);
        t72.add(f.size() == 12 && unpack72bits(f, v2, r2) && v2 == v && r2 == r, f);
    }
    t72.report("pack72bits / unpack72bits round trip");
    std::uint64_t v = 0;
    std::uint8_t r = 0;
    check(!unpack72bits("ABCDEFGHIJK", v, r) && !unpack72bits("ABCDEFGHIJK/", v, r) &&
              !unpack72bits("ABCDEF HIJKL", v, r),
          "unpack72bits refuses short frames and characters outside the alphabet");
    check(pack72bits(0, 0) == "000000000000" && pack72bits(~0ull, 255) == "++++++++++++", "pack72bits extremes");

    bool flag = false;
    check(unpackAlphaNumeric22(packAlphaNumeric22("AB1/", true), &flag) == "AB1/" && flag, "alphanumeric22");
    check(unpackAlphaNumeric50(packAlphaNumeric50("KN4CRD/QRP")) == "KN4CRD/QRP" &&
              unpackAlphaNumeric50(packAlphaNumeric50("VE3/LB9YHX")) == "VE3/LB9YHX" &&
              unpackAlphaNumeric50(packAlphaNumeric50("@RACES")) == "@RACES",
          "alphanumeric50 (varicode.cpp's comment examples)");
}

// ------------------------------------------------------------ callsigns, grids
void testCallsignsGrids() {
    std::printf("-- callsigns, grids, commands\n");
    bool p = false;
    // packCallsign by hand: " K1ABC" -> ((((36*36+20)*10+1)*27+0)*27+1)*27+2
    check(packCallsign("K1ABC", &p) == 259047992u && !p, "packCallsign K1ABC = 259047992 (by hand)");
    const char* calls[] = {"K1ABC", "W1AW", "KN4CRD", "J1Y", "AB1CD", "3DA0XY", "3XY1AB", "G4OGR", "VK2TIM"};
    Tally tc;
    for (std::size_t i = 0; i < sizeof calls / sizeof calls[0]; ++i) {
        bool port = false;
        const std::uint32_t v = packCallsign(calls[i], &port);
        tc.add(v != 0 && unpackCallsign(v, port) == calls[i], calls[i]);
    }
    tc.report("packCallsign / unpackCallsign round trips (3DA0, 3X workarounds too)");
    p = false;
    const std::uint32_t pv = packCallsign("KN4CRD/P", &p);
    check(p && unpackCallsign(pv, p) == "KN4CRD/P", "portable /P");
    check(unpackCallsign(packCallsign("@ALLCALL", 0), false) == "@ALLCALL" &&
              unpackCallsign(packCallsign("@GROUP/7", 0), false) == "@GROUP/7" &&
              packCallsign("@ALLCALL", 0) == 37u * 36 * 10 * 27 * 27 * 27 + 2,
          "groups are nbasecall + n (@ALLCALL = +2)");
    check(packCallsign("TOOLONGCALL", 0) == 0 && packCallsign("X", 0) == 0 && packCallsign("3X", 0) == 0 &&
              packCallsign("ABCDEF", 0) == 0,
          "callsigns that do not pack give 0");

    // FN42 by hand: grid2deg("FN42mm") = (70.958, 42.521) -> ((70+180)/2)*180 + 132
    check(packGrid("FN42") == 22632 && unpackGrid(22632) == "FN42", "packGrid FN42 = 22632 (by hand)");
    Tally tg;
    for (char a = 'A'; a <= 'R'; ++a)
        for (char b = 'A'; b <= 'R'; ++b)
            for (char c = '0'; c <= '9'; ++c)
                for (char d = '0'; d <= '9'; ++d) {
                    const std::string g = std::string(1, a) + b + c + d;
                    tg.add(unpackGrid(packGrid(g)) == g, g);
                }
    tg.report("every locator AA00..RR99 round trips");
    check(packGrid("") == 32767 && unpackGrid(32767).empty() && unpackGrid(32401).empty(),
          "no grid: 32767 and values past 180*180 unpack empty");
    check(deg2grid(72, 44).substr(0, 4) == "FN44", "deg2grid");

    check(formatSNR(-12) == "-12" && formatSNR(-5) == "-05" && formatSNR(5) == "+05" && formatSNR(0) == "+00" &&
              formatSNR(61).empty(),
          "formatSNR (Qt's zero padding after the sign)");
    bool ok = false;
    check(packNum("-12", &ok) == 19 && ok && packNum("", &ok) == 0 && !ok && packNum("99", &ok) == 62,
          "packNum: -12 -> 19, empty -> 0, clamped to 31");
    std::uint8_t num = 0;
    check(unpackCmd(packCmd(25, 19, 0), &num) == 25 && num == 19 && unpackCmd(packCmd(29, 1, 0), &num) == 29 &&
              unpackCmd(packCmd(14, 0, 0), &num) == 14 && num == 0,
          "packCmd / unpackCmd (SNR, HEARTBEAT SNR, ACK)");
    check(commandValue(" SNR?") == 0 && commandValue("?") == 0 && commandValue(" ") == 31 &&
              commandValue("SNR") == -2 && commandName(0) == " SNR?" && commandName(12) == " QUERY MSGS" &&
              commandName(31) == " " && commandName(99).empty(),
          "directed_cmds and key() in QMap order");
    check(isSNRCommand(" SNR") && isSNRCommand(" HEARTBEAT SNR") && !isSNRCommand(" SNR?") &&
              isCommandBuffered(" MSG") && isCommandBuffered(">") && !isCommandBuffered("?") &&
              isCommandChecksumed(" MSG") == 16 && isCommandChecksumed(" GRID") == 0 && isCommandAutoreply(" SNR?") &&
              !isCommandAutoreply(" SNR") && isCommandAllowed(" HB") && !isCommandAllowed("NOPE"),
          "command classes");

    bool cmp = true;
    check(isValidCallsign("K1ABC", &cmp) && !cmp, "K1ABC is a valid standard callsign");
    check(isValidCallsign("@ALLCALL", &cmp) && !cmp, "@ALLCALL is valid");
    check(isValidCallsign("VE3/W2XYZ", &cmp) && cmp, "VE3/W2XYZ is a valid compound callsign");
    check(isValidCallsign("KN4CRD/P", &cmp) && !cmp && !isCompoundCallsign("KN4CRD/P"),
          "KN4CRD/P is standard (portable)");
    check(isCompoundCallsign("PJ4/K1ABC") && isCompoundCallsign("@RAGCHEW") && isCompoundCallsign("@ALLCALL") &&
              !isCompoundCallsign("K1ABC"),
          "isCompoundCallsign (JS8Call counts @groups as compound)");
    check(!isValidCallsign("HELLO", 0) && !isValidCallsign("@ALLCALL/X", 0) && !isValidCallsign("", 0),
          "words and group/suffix are not callsigns");
    check(!isGroupAllowed("@APRSIS") && isGroupAllowed("@RAGCHEW"), "isGroupAllowed");
    const std::vector<std::string> cs = parseCallsigns("HELLO K1ABC DE VE3/W2XYZ FN42 73");
    check(cs.size() == 2 && cs[0] == "K1ABC" && cs[1] == "VE3/W2XYZ", "parseCallsigns");
    const std::vector<std::string> gs = parseGrids("FN42 RR73 EM73XX");
    check(gs.size() == 2 && gs[0] == "FN42" && gs[1] == "EM73XX", "parseGrids (RR73 is not a grid)");
    check(startsWithCQ("CQ DX") && startsWithHB("HB FN42") && !startsWithCQ("HI") && cqString(1) == "CQ DX" &&
              hbString(3) == "HB" && cqString(8).empty(),
          "cqs / hbs");
}

// ------------------------------------------------------------ known frames
// Worked out by hand from varicode.cpp's layouts (arithmetic on a calculator):
//   alphabet72 = "0-9A-Za-z-+" (index = 6-bit value); pack72bits puts the
//   top 60 of the 64-bit value in characters 0-9, its low 4 bits and the
//   top 2 of the 8-bit remainder in character 10, the low 6 in character 11.
void knownVectors() {
    std::printf("-- known frames (by hand)\n");
    Frame f;

    // 1. Directed K1ABC -> W2XYZ " SNR" -12  ([3][28][28][5],[2][6]):
    //    flag 3, from 259047992, to 261447046 (packCallsign by hand: " W2XYZ"
    //    = ((((36*36+32)*10+2)*27+23)*27+24)*27+25), cmd " SNR" = 25,
    //    extra = packNum("-12") = 19 -> value 3<<61 | from<<33 | to<<5 | 25.
    int n = 0;
    std::string to, cmd, num;
    bool toc = false;
    check(packDirectedMessage("W2XYZ SNR -12", "K1ABC", &to, &toc, &cmd, &num, &n) == "Vk64SVAhiDaJ" && n == 13 &&
              to == "W2XYZ" && cmd == " SNR" && num == " -12",
          "directed K1ABC -> W2XYZ SNR -12 packs to Vk64SVAhiDaJ");
    check(unpackFrame("Vk64SVAhiDaJ", TxFirst | TxLast, f) && f.type == FrameType::Directed &&
              f.text == "K1ABC: W2XYZ SNR -12 " && f.from == "K1ABC" && f.to == "W2XYZ" && f.cmd == "SNR" &&
              f.num == "-12",
          "Vk64SVAhiDaJ unpacks to " + q(f.text));
    std::uint8_t type = 0;
    const std::vector<std::string> dparts = unpackDirectedMessage("Vk64SVAhiDaJ", &type);
    check(dparts.size() == 4 && dparts[2] == " SNR" && dparts[3] == "-12" && type == 3, "unpackDirectedMessage parts");

    // 2. CQ CQ CQ FN42 from K1ABC ([3][50][11],[5][3]): flag 0, callsign
    //    packAlphaNumeric50("K1A BC     "), num = 22632 | 0x8000 (the CQ
    //    flag) = 55400 -> 11 high bits in the value, 5 low in the remainder
    //    with cqs number 0 ("CQ CQ CQ") in its low 3 bits.
    n = 0;
    check(packHeartbeatMessage("CQ CQ CQ FN42", "K1ABC", &n) == "2URtg4DOPiD0" && n == 13,
          "heartbeat CQ CQ CQ FN42 from K1ABC packs to 2URtg4DOPiD0");
    check(unpackFrame("2URtg4DOPiD0", TxFirst | TxLast, f) && f.type == FrameType::Heartbeat && f.isHeartbeat &&
              f.isCq && f.text == "K1ABC: @ALLCALL CQ CQ CQ FN42 " && f.grid == "FN42" && f.cmd == "CQ CQ CQ",
          "2URtg4DOPiD0 unpacks to " + q(f.text));
    bool alt = true;
    std::uint8_t b3 = 9;
    const std::vector<std::string> hparts = unpackHeartbeatMessage("2URtg4DOPiD0", &type, &alt, &b3);
    check(hparts.size() == 3 && hparts[0] == "K1ABC" && hparts[2] == "FN42" && alt && b3 == 0 && type == 0,
          "unpackHeartbeatMessage parts");

    // 3. Compound KN4CRD/P EM73: flag 1, packAlphaNumeric50("KN4 CRD/P  "),
    //    EM73 = ((84+180)/2)*180 + 123 = 23883 by hand.
    n = 0;
    check(packGrid("EM73") == 23883 && packCompoundMessage("`KN4CRD/P EM73", &n) == "AY-pe+BnGkfO" && n == 14,
          "compound `KN4CRD/P EM73 packs to AY-pe+BnGkfO");
    check(unpackFrame("AY-pe+BnGkfO", TxFirst, f) && f.type == FrameType::Compound && f.text == "KN4CRD/P: " &&
              f.from == "KN4CRD/P" && f.grid == "EM73" && f.extra == " EM73",
          "AY-pe+BnGkfO unpacks to " + q(f.text) + " grid EM73");

    // 4. Huffman data "HELLO" (normal data frame, [1][0] + hufftable codes:
    //    H 00011, E 100, L 110011, L 110011, O 11111 = 27 bits, then a 0 and
    //    1s to 72 bits).
    check(unpackDataMessage("XpFFx+++++++") == "HELLO", "huffman data frame XpFFx+++++++ is HELLO");
    check(unpackFrame("XpFFx+++++++", TxLast, f) && f.type == FrameType::Data && f.isData && f.text == "HELLO",
          "unpackFrame: huffman data frame");

    // 5. JSC "HELLO WORLD": jsc_words.txt has HELLO at index 6571 and WORLD
    //    at 907.  JSC::codeword (s = 7, c = 9): last 5 bits = (i % 7) << 1 |
    //    space; x = i / 7, then while x > 0: x -= 1, prepend x % 9 + 7 in 4
    //    bits, x /= 9.  HELLO + space: 6571 % 7 = 5 -> 01011; x = 938 ->
    //    937 % 9 + 7 = 8, 103 % 9 + 7 = 11, 10 % 9 + 7 = 8, 0 + 7 = 7 ->
    //    0111 1000 1011 1000 01011.  WORLD: 907 % 7 = 4 -> 01000; x = 129 ->
    //    9, 11, 7 -> 0111 1011 1001 01000.  38 bits; fast data frames carry
    //    them bare, normal ones after [1][1].
    check(jscWord(6571) == "HELLO" && jscWord(907) == "WORLD", "jsc_words.txt: HELLO = 6571, WORLD = 907");
    std::vector<bool> cw = jscCodeword(6571, true), cw2 = jscCodeword(907, false);
    std::string bits;
    for (std::size_t i = 0; i < cw.size(); ++i) bits += cw[i] ? '1' : '0';
    bits += '|';
    for (std::size_t i = 0; i < cw2.size(); ++i) bits += cw2[i] ? '1' : '0';
    check(bits == "011110001011100001011|01111011100101000", "JSC codewords by hand: " + bits);
    n = 0;
    check(packFastDataMessage("HELLO WORLD", &n) == "UBXRtA7+++++" && n == 11, "fast data HELLO WORLD packs to UBXRtA7+++++");
    check(unpackFrame("UBXRtA7+++++", TxFirst | TxLast | TxData, f) && f.type == FrameType::DataCompressed &&
              f.text == "HELLO WORLD",
          "UBXRtA7+++++ with TxData unpacks to " + q(f.text));
    n = 0;
    check(packDataMessage("HELLO WORLD", &n) == "tYuMzoX+++++" && n == 11,
          "normal data HELLO WORLD packs to tYuMzoX+++++ (JSC wins the tie with huffman)");
    check(unpackDataMessage("tYuMzoX+++++") == "HELLO WORLD", "tYuMzoX+++++ unpacks to HELLO WORLD");
    // Without TxData the first 3 bits are a frame type: 'U' = 30 = 011110,
    // so the same characters read as a directed frame.
    check(unpackFrame("UBXRtA7+++++", 0, f) && f.type == FrameType::Directed && !f.isData,
          "the same characters without TxData are a directed frame: " + q(f.text));
}

// ------------------------------------------------------------ buildFrames round trips
void roundTrip(const char* mycall, const char* mygrid, const char* text, const std::string& expect,
               std::size_t frames, const std::string& sel = std::string(), int submode = SubmodeNormal,
               bool forceIdentify = false) {
    const Frames f = buildFrames(mycall, mygrid, text, sel, forceIdentify, false, submode);
    std::vector<Frame> out;
    const std::string got = decodeAll(f, &out);
    bool flags = !f.empty() && (f.front().second & TxFirst) && (f.back().second & TxLast);
    for (std::size_t i = 1; i + 1 < f.size(); ++i) flags = flags && !(f[i].second & (TxFirst | TxLast));
    char buf[32];
    std::snprintf(buf, sizeof buf, " (%u frames)", static_cast<unsigned>(f.size()));
    check(flags && got == expect && f.size() == frames,
          std::string("[") + mycall + "] " + q(text) + " -> " + q(got) + buf);
}

void testBuildFrames() {
    std::printf("-- buildFrames -> unpackFrame\n");
    roundTrip("K1ABC", "FN42", "CQ CQ CQ FN42", "K1ABC: @ALLCALL CQ CQ CQ FN42 ", 1);
    roundTrip("K1ABC", "FN42", "CQ DX FN42", "K1ABC: @ALLCALL CQ DX FN42 ", 1);
    roundTrip("K1ABC", "FN42", "CQ CONTEST", "K1ABC: @ALLCALL CQ CONTEST  ", 1);
    roundTrip("K1ABC", "FN42", "@HB HEARTBEAT FN42", "K1ABC: @HB HEARTBEAT FN42 ", 1);
    roundTrip("K1ABC", "FN42", "HB FN42", "K1ABC: @HB HEARTBEAT FN42 ", 1);
    roundTrip("K1ABC", "FN42", "W2XYZ SNR?", "K1ABC: W2XYZ SNR? ", 1);
    roundTrip("K1ABC", "FN42", "W2XYZ SNR -12", "K1ABC: W2XYZ SNR -12 ", 1);
    roundTrip("K1ABC", "FN42", "W2XYZ SNR +05", "K1ABC: W2XYZ SNR +05 ", 1);
    // "?" is command 0, which directed_cmds.key(0) names " SNR?".
    roundTrip("K1ABC", "FN42", "W2XYZ?", "K1ABC: W2XYZ SNR? ", 1);
    roundTrip("K1ABC", "FN42", "W2XYZ HEARING?", "K1ABC: W2XYZ HEARING? ", 1);
    roundTrip("K1ABC", "FN42", "W2XYZ QUERY MSGS?", "K1ABC: W2XYZ QUERY MSGS ", 1);
    roundTrip("K1ABC", "FN42", "K1ABC: W2XYZ ACK", "K1ABC: W2XYZ ACK ", 1);
    roundTrip("K1ABC", "FN42", "@ALLCALL QSL?", "K1ABC: @ALLCALL QSL? ", 1);
    roundTrip("K1ABC", "FN42", "@RAGCHEW 73", "K1ABC: @RAGCHEW 73 ", 1);
    // "W2XYZ:" is not a directed command (directed_re has no ':'): JS8Call sends it as data.
    roundTrip("K1ABC", "FN42", "W2XYZ: HELLO", "W2XYZ: HELLO", 2);
    roundTrip("K1ABC", "FN42", "W2XYZ HELLO WORLD", "K1ABC: W2XYZ  HELLO WORLD", 2);
    roundTrip("K1ABC", "FN42", "@GROUP/1 HELLO", "K1ABC: @GROUP/1  HELLO", 2);
    // Compound to: <K1ABC FN42> then <VE3/W2XYZ SNR?>.
    roundTrip("K1ABC", "FN42", "VE3/W2XYZ SNR?", "K1ABC: VE3/W2XYZ SNR? ", 2);
    // Compound from: <PJ4/K1ABC FK52> then <W2XYZ ACK>.
    roundTrip("PJ4/K1ABC", "FK52", "W2XYZ ACK", "PJ4/K1ABC: W2XYZ ACK ", 2);
    roundTrip("PJ4/K1ABC", "FK52", "W2XYZ SNR -07", "PJ4/K1ABC: W2XYZ SNR -07 ", 2);
    // Compound both ways.
    roundTrip("PJ4/K1ABC", "FK52", "VE3/W2XYZ GRID?", "PJ4/K1ABC: VE3/W2XYZ GRID? ", 2);
    // A raw compound frame ("`...").
    roundTrip("K1ABC", "FN42", "`KN4CRD/P EM73", "KN4CRD/P: ", 1);
    // selectedCall prepended; forceIdentify.
    roundTrip("K1ABC", "FN42", "HELLO", "K1ABC: W2XYZ  HELLO", 2, "W2XYZ");
    roundTrip("K1ABC", "FN42", "HELLO WORLD", "K1ABC: HELLO WORLD", 2, "", SubmodeNormal, true);

    // Multi-frame free text, normal and fast.
    const std::string fox = "THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG 73";
    for (int sub = 0; sub < 2; ++sub) {
        const Frames f = buildFrames("K1ABC", "FN42", "W2XYZ " + fox, "", false, false, sub ? SubmodeTurbo : 0);
        std::vector<Frame> out;
        decodeAll(f, &out);
        std::string data;
        bool kinds = !out.empty() && out[0].type == FrameType::Directed;
        for (std::size_t i = 1; i < out.size(); ++i) {
            data += out[i].text;
            kinds = kinds && out[i].isData && ((f[i].second & TxData) != 0) == (sub == 1);
        }
        check(kinds && f.size() >= 3 && data == fox,
              std::string(sub ? "fast" : "normal") + " multi-frame text: " + q(data));
    }

    // Huffman wins where JSC codes each digit in 9 bits.
    {
        const Frames f = buildFrames("K1ABC", "FN42", "1234567890?!?!-+");
        std::vector<Frame> out;
        const std::string got = decodeAll(f, &out);
        check(got == "1234567890?!?!-+" && !out.empty() && out[0].type == FrameType::Data &&
                  out.back().type == FrameType::DataCompressed,
              "huffman then JSC data frames: " + q(got));
    }

    // A checksummed command (MSG: CRC-16 of the text after it).
    {
        MessageInfo info;
        const Frames f = buildFrames("K1ABC", "FN42", "W2XYZ MSG HELLO THERE", "", false, false, 0, &info);
        std::vector<Frame> out;
        const std::string got = decodeAll(f, &out);
        std::string data;
        for (std::size_t i = 1; i < out.size(); ++i) data += out[i].text;
        const std::string body = "HELLO THERE";
        check(info.dirTo == "W2XYZ" && info.dirCmd == " MSG" && out.size() >= 2 && out[0].cmd == "MSG" &&
                  data == body + " " + checksum16(body) && checksum16Valid(data.substr(body.size() + 1), body),
              "MSG carries a valid checksum16: " + q(got));
    }

    // Text no frame can take: JS8Call would loop for ever.
    check(buildFrames("K1ABC", "FN42", "hello").empty(), "lowercase-only text cannot be sent (empty, no hang)");
    check(buildFrames("K1ABC", "FN42", "").empty(), "empty text: no frames");

    // Latin-1 text through JSC (UTF-8 in, UTF-8 out).
    {
        const std::string text = "OL\xC3\x81 S\xC3\x83O PAULO";  // OLÁ SÃO PAULO
        const Frames f = buildFrames("K1ABC", "FN42", text);
        check(decodeAll(f) == text, "Latin-1 letters through JSC: " + q(decodeAll(f)));
    }
}

// ------------------------------------------------------------ JSC
void testJsc() {
    std::printf("-- JSC dictionary\n");
    check(jscSize() == 262144 && jscWord(0) == "E" && jscWord(262143) == "ROSIDS" && jscWord(262144).empty(),
          "262144 words; E first, ROSIDS last");
    Tally dec, look;
    int unreachable = 0;
    for (std::uint32_t i = 0; i < jscSize(); ++i) {
        const std::string w = jscWord(i);
        dec.add(jscDecompress(jscCodeword(i, false)) == w && jscDecompress(jscCodeword(i, true)) == w + " ", w);
        std::uint32_t idx = 0;
        if (!jscExists(w, &idx) || idx != i) ++unreachable;
    }
    dec.report("every word decodes from its codeword (with and without the space)");
    // JS8Call's own tables: @ALLCALL (81) sits inside the 'A' range of
    // JSC::list, so "@" finds the single '@' instead; ROSIDS (262143) has
    // size 1 in JSC::map.  Every other word is found whole.
    std::uint32_t at = 0, ros = 0;
    check(unreachable == 2 && jscLookup("@ALLCALL", &at) && at == 54 && !jscExists("ROSIDS", &ros) && ros == 262143,
          "lookup finds every word but @ALLCALL and ROSIDS (as in JS8Call)");

    const char* texts[] = {
        "THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG",
        "WE THE PEOPLE OF THE UNITED STATES, IN ORDER TO FORM A MORE PERFECT UNION, ESTABLISH JUSTICE",
        "HELLO WORLD, THIS IS A TEST OF THE JS8 COMPRESSION. HOW ARE YOU TODAY?",
        "NAME IS BOB, QTH IS BOSTON. RIG IS 100W TO A DIPOLE. WX IS SUNNY AND 72F. 73 ES GL",
        "  TWO  SPACES  AND TRAILING ",
        "ANTIDISESTABLISHMENTARIANISM SUPERCALIFRAGILISTIC",
        "1234567890 !\"#$%&'()*+,-./:;<=>?@[\\]^_`{|}~",
    };
    Tally rt;
    for (std::size_t t = 0; t < sizeof texts / sizeof texts[0]; ++t) {
        const std::vector<JscCodeword> cws = jscCompress(texts[t]);
        std::vector<bool> all;
        unsigned chars = 0;
        for (std::size_t i = 0; i < cws.size(); ++i) {
            all.insert(all.end(), cws[i].bits.begin(), cws[i].bits.end());
            chars += cws[i].chars;
        }
        rt.add(jscDecompress(all) == texts[t] && chars == std::strlen(texts[t]), texts[t]);
    }
    rt.report("English text: compress -> decompress gives it back, characters counted");

    // Through frames: every text, normal and fast.
    Tally ft;
    for (std::size_t t = 0; t < sizeof texts / sizeof texts[0]; ++t)
        for (int sub = 0; sub < 2; ++sub) {
            const Frames f = buildFrames("K1ABC", "FN42", texts[t], "", false, true, sub ? SubmodeFast : 0);
            ft.add(!f.empty() && decodeAll(f) == texts[t], texts[t]);
        }
    ft.report("forceData: texts as data frames and back");

    std::vector<bool> bits;
    const std::vector<std::pair<int, std::vector<bool> > > h = huffEncode("CQ TEST 73");
    for (std::size_t i = 0; i < h.size(); ++i) bits.insert(bits.end(), h[i].second.begin(), h[i].second.end());
    check(huffDecode(bits) == "CQ TEST 73", "huffEncode / huffDecode");
}

// ------------------------------------------------------------ fuzz
void testFuzz() {
    std::printf("-- fuzz\n");
    const char alpha[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz-+";
    Rng rng(42);
    Tally utf, kinds;
    long decoded = 0;
    for (int i = 0; i < 200000; ++i) {
        std::string frame(12, '0');
        for (int k = 0; k < 12; ++k) frame[static_cast<std::size_t>(k)] = alpha[rng.next() % 64];
        const int bits3 = static_cast<int>(rng.next() % 8);
        Frame f;
        const bool ok = unpackFrame(frame, bits3, f);
        decoded += ok;
        utf.add(validUtf8(f.text) && validUtf8(f.from) && validUtf8(f.to) && validUtf8(f.extra), frame);
        kinds.add(ok == (f.type != FrameType::Unknown) && (ok || f.text == frame), frame);
    }
    utf.report("random frames, random bits3: text always valid UTF-8");
    kinds.report("random frames: Unknown exactly when unpackFrame is false");
    char buf[64];
    std::snprintf(buf, sizeof buf, "random frames decode to something (%ld of 200000)", decoded);
    check(decoded > 100000, buf);

    Tally junk;
    for (int i = 0; i < 50000; ++i) {
        std::string frame(rng.next() % 16, '\0');
        for (std::size_t k = 0; k < frame.size(); ++k) frame[k] = static_cast<char>(rng.next() & 0xFF);
        Frame f;
        const bool ok = unpackFrame(frame, static_cast<int>(rng.next()), f);
        junk.add(!ok && f.type == FrameType::Unknown, "bytes");
    }
    junk.report("arbitrary bytes (any length, any bits3) are refused");

    // Random text to send: whatever buildFrames makes unpacks.
    const char chars[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789 .,?!-+/@:'\"`";
    Tally tx;
    for (int i = 0; i < 3000; ++i) {
        std::string text(1 + rng.next() % 40, ' ');
        for (std::size_t k = 0; k < text.size(); ++k) text[k] = chars[rng.next() % (sizeof chars - 1)];
        const Frames f = buildFrames("K1ABC", "FN42", text, (rng.next() & 3) == 0 ? "W2XYZ" : "",
                                     (rng.next() & 3) == 0, (rng.next() & 3) == 0, static_cast<int>(rng.next() % 3));
        bool good = true;
        for (std::size_t k = 0; k < f.size(); ++k) {
            Frame fr;
            good = good && f[k].first.size() == 12 && unpackFrame(f[k].first, f[k].second, fr) && validUtf8(fr.text);
        }
        tx.add(good, text);
    }
    tx.report("random text: every frame built unpacks");
}

}  // namespace

int main() {
    testPrimitives();
    testCallsignsGrids();
    knownVectors();
    testBuildFrames();
    testJsc();
    testFuzz();
    std::printf("\n%d passed, %d failed\n", passes, failures);
    return failures ? 1 : 0;
}
