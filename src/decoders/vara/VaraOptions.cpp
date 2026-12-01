// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraOptions.cpp
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  VaraOptions' defaults, and the parsing and checking of VaraOptions.h.
//  Text comes from the command line and the settings file: every number is
//  range-checked before use, nothing is assumed.
// ============================================================================
#include "VaraOptions.h"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>

#include "VaraCore.h"

namespace dec {
namespace vara {

VaraOptions::VaraOptions()
    : haveSeeds(false), tableSeed(0), whiteSeed(0), receiver("loop"), control(true), window(8), raw(false), brief(false), threads(0) {
    for (int i = 1; i <= 17; ++i) levels.push_back(i);
    bandwidths.push_back(500);
    bandwidths.push_back(2300);
    bandwidths.push_back(2750);
}

bool VaraOptions::wants(int bandwidth, int level) const {
    return std::find(bandwidths.begin(), bandwidths.end(), bandwidth) != bandwidths.end() &&
           std::find(levels.begin(), levels.end(), level) != levels.end();
}

namespace {

// A whole number from text[i..]: digits only, at most 9 of them.
bool number(const std::string& t, std::size_t& i, long& v) {
    std::size_t start = i;
    v = 0;
    while (i < t.size() && t[i] >= '0' && t[i] <= '9' && i - start < 9) v = v * 10 + (t[i++] - '0');
    return i > start;
}

// The text without spaces or tabs ("1, 2, 5 - 9" reads as "1,2,5-9").
std::string squeeze(const std::string& s) {
    std::string out;
    for (std::size_t i = 0; i < s.size(); ++i)
        if (s[i] != ' ' && s[i] != '\t') out += s[i];
    return out;
}

std::string trim(const std::string& s) {
    std::size_t a = 0, b = s.size();
    while (a < b && (s[a] == ' ' || s[a] == '\t')) ++a;
    while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t')) --b;
    return s.substr(a, b - a);
}

}  // namespace

bool parseLevels(const std::string& textIn, std::vector<int>& out, std::string& error) {
    const std::string t = squeeze(textIn);
    std::vector<int> v;
    std::size_t i = 0;
    while (i < t.size()) {
        long a, b;
        if (!number(t, i, a)) {
            error = "levels: numbers from 1 to 17, separated by commas (ranges like 4-9 too): " + t;
            return false;
        }
        b = a;
        if (i < t.size() && t[i] == '-') {
            ++i;
            if (!number(t, i, b)) {
                error = "levels: a range needs two ends (4-9): " + t;
                return false;
            }
        }
        if (a < 1 || b > 17 || a > b) {
            error = "levels: from 1 to 17: " + t;
            return false;
        }
        for (long k = a; k <= b; ++k) v.push_back(static_cast<int>(k));
        if (i < t.size() && t[i] != ',') {
            error = "levels: separate them with commas: " + t;
            return false;
        }
        if (i < t.size()) ++i;
    }
    if (v.empty()) {
        error = "levels: none given";
        return false;
    }
    std::sort(v.begin(), v.end());
    v.erase(std::unique(v.begin(), v.end()), v.end());
    out = v;
    return true;
}

bool parseBandwidths(const std::string& textIn, std::vector<int>& out, std::string& error) {
    const std::string t = squeeze(textIn);
    std::vector<int> v;
    std::size_t i = 0;
    while (i < t.size()) {
        long b;
        if (!number(t, i, b) || (b != 500 && b != 2300 && b != 2750)) {
            error = "bandwidths: 500, 2300 and 2750 (Hz), separated by commas: " + t;
            return false;
        }
        v.push_back(static_cast<int>(b));
        if (i < t.size() && t[i] != ',') {
            error = "bandwidths: separate them with commas: " + t;
            return false;
        }
        if (i < t.size()) ++i;
    }
    if (v.empty()) {
        error = "bandwidths: none given";
        return false;
    }
    std::sort(v.begin(), v.end());
    v.erase(std::unique(v.begin(), v.end()), v.end());
    out = v;
    return true;
}

bool parseSeeds(const std::string& textIn, std::uint32_t& table, std::uint32_t& white, std::string& error) {
    const std::string t = trim(textIn);
    const std::size_t comma = t.find(',');
    if (comma == std::string::npos) {
        error = "seeds: TABLE,WHITENING generator states in hex (as an earlier decode printed them), e.g. c04586,007286";
        return false;
    }
    std::uint32_t v[2];
    const std::string part[2] = {trim(t.substr(0, comma)), trim(t.substr(comma + 1))};
    for (int k = 0; k < 2; ++k) {
        std::string p = part[k];
        if (p.size() > 2 && p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) p = p.substr(2);
        if (p.empty() || p.size() > 6 || p.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos) {
            error = "seeds: each a generator state of up to 6 hex digits: " + t;
            return false;
        }
        v[k] = static_cast<std::uint32_t>(std::strtoul(p.c_str(), 0, 16));
        if ((v[k] & 0xFF) != Rnd::kResetLowByte) {
            error = "seeds: a seeded state always ends in 86 (its low byte): " + t;
            return false;
        }
    }
    table = v[0];
    white = v[1];
    return true;
}

bool parseReceiver(const std::string& textIn, std::string& out, std::string& error) {
    const std::string t = trim(textIn);
    if (t == "plain" || t == "trellis" || t == "loop") {
        out = t;
        return true;
    }
    error = "receiver: plain, trellis or loop: " + t;
    return false;
}

std::string formatLevels(const std::vector<int>& levels) {
    std::string out;
    std::size_t i = 0;
    while (i < levels.size()) {
        std::size_t j = i;
        while (j + 1 < levels.size() && levels[j + 1] == levels[j] + 1) ++j;
        char buf[24];
        if (j > i + 1) std::snprintf(buf, sizeof buf, "%d-%d", levels[i], levels[j]);
        else if (j == i + 1) std::snprintf(buf, sizeof buf, "%d,%d", levels[i], levels[j]);
        else std::snprintf(buf, sizeof buf, "%d", levels[i]);
        if (!out.empty()) out += ',';
        out += buf;
        i = j + 1;
    }
    return out;
}

std::string formatBandwidths(const std::vector<int>& bandwidths) {
    std::string out;
    for (std::size_t i = 0; i < bandwidths.size(); ++i) {
        char buf[16];
        std::snprintf(buf, sizeof buf, "%s%d", i ? "," : "", bandwidths[i]);
        out += buf;
    }
    return out;
}

std::string formatSeeds(std::uint32_t table, std::uint32_t white) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%06x,%06x", table & 0xFFFFFF, white & 0xFFFFFF);
    return buf;
}

bool checkOptions(const VaraOptions& o, std::string& error) {
    if (o.bandwidths.empty() || o.levels.empty()) {
        error = "VARA: no bandwidth or no level to look for";
        return false;
    }
    if (!(o.window >= 6 && o.window <= 60)) {
        error = "VARA: the window is from 6 to 60 seconds (a frame lasts up to 5.3 s)";
        return false;
    }
    if (o.receiver != "plain" && o.receiver != "trellis" && o.receiver != "loop") {
        error = "VARA: the receiver is plain, trellis or loop";
        return false;
    }
    if (o.threads < 0 || o.threads > 256) {
        error = "VARA: threads from 0 (all) to 256";
        return false;
    }
    if (!o.control) {
        bool any = false;
        for (std::size_t b = 0; b < o.bandwidths.size(); ++b)
            for (std::size_t l = 0; l < o.levels.size(); ++l) any = any || o.levels[l] <= ladder(o.bandwidths[b]);
        if (!any) {
            error = "VARA: none of the levels asked for exists at the bandwidths asked for (500 Hz has 1-13, 2300 Hz 1-16, 2750 Hz 1-17)";
            return false;
        }
    }
    return true;
}

}  // namespace vara
}  // namespace dec
