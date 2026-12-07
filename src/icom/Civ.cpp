// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/icom/Civ.cpp
//  Layer:  Library libtuiradio-icom
//
//  What this file does
//  -------------------
//  CI-V frames, BCD numbers and the model table (Civ.h).
// ============================================================================
#include "Civ.h"

#include <cctype>
#include <algorithm>
#include <cmath>

namespace icom {

const char* modeName(unsigned char mode) {
    switch (mode) {
        case ModeLsb: return "LSB";
        case ModeUsb: return "USB";
        case ModeAm: return "AM";
        case ModeCw: return "CW";
        case ModeRtty: return "RTTY";
        case ModeFm: return "FM";
        case ModeWfm: return "WFM";
        case ModeCwR: return "CW-R";
        case ModeRttyR: return "RTTY-R";
        case ModeDv: return "DV";
        default: return "?";
    }
}

std::vector<unsigned char> civFrame(unsigned char to, unsigned char from, unsigned char cmd, const std::vector<unsigned char>& data) {
    std::vector<unsigned char> f;
    f.reserve(6 + data.size());
    f.push_back(0xFE);
    f.push_back(0xFE);
    f.push_back(to);
    f.push_back(from);
    f.push_back(cmd);
    f.insert(f.end(), data.begin(), data.end());
    f.push_back(0xFD);
    return f;
}

void CivParser::feed(const unsigned char* bytes, std::size_t n, std::vector<CivFrame>& out) {
    for (std::size_t i = 0; i < n; ++i) {
        const unsigned char b = bytes[i];
        if (buf_.empty()) {
            if (b == 0xFE) buf_.push_back(b);
            continue;
        }
        if (buf_.size() == 1) {
            if (b == 0xFE) buf_.push_back(b);
            else buf_.clear();
            continue;
        }
        if (b == 0xFE && buf_.size() == 2) continue;  // (a third FE: still the preamble)
        if (b == 0xFC) {                               // a collision on the bus: the frame is lost
            buf_.clear();
            continue;
        }
        if (b == 0xFD) {
            if (buf_.size() >= 5) {  // FE FE to from cmd
                CivFrame f;
                f.to = buf_[2];
                f.from = buf_[3];
                f.cmd = buf_[4];
                f.data.assign(buf_.begin() + 5, buf_.end());
                out.push_back(f);
            }
            buf_.clear();
            continue;
        }
        buf_.push_back(b);
        if (buf_.size() > 512) buf_.clear();  // not CI-V
    }
}

std::vector<unsigned char> freqToBcd(double hz, int bytes) {
    if (bytes < 1) bytes = 1;
    if (bytes > 6) bytes = 6;
    std::vector<unsigned char> out(static_cast<std::size_t>(bytes), 0);
    if (!(hz > 0)) return out;
    double v = std::floor(hz + 0.5);
    for (int i = 0; i < bytes; ++i) {
        const int lo = static_cast<int>(std::fmod(v, 10.0));
        v = std::floor(v / 10);
        const int hi = static_cast<int>(std::fmod(v, 10.0));
        v = std::floor(v / 10);
        out[static_cast<std::size_t>(i)] = static_cast<unsigned char>(hi << 4 | lo);
    }
    return out;
}

bool bcdToFreq(const unsigned char* bcd, std::size_t n, double& hz) {
    if (!bcd || n == 0 || n > 6) return false;
    double v = 0, scale = 1;
    for (std::size_t i = 0; i < n; ++i) {
        const int lo = bcd[i] & 0x0F, hi = bcd[i] >> 4;
        if (lo > 9 || hi > 9) return false;
        v += lo * scale + hi * scale * 10;
        scale *= 100;
    }
    hz = v;
    return true;
}

int bcdToInt(const unsigned char* bcd, std::size_t n) {
    if (!bcd || n == 0 || n > 4) return -1;
    int v = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const int hi = bcd[i] >> 4, lo = bcd[i] & 0x0F;
        if (lo > 9 || hi > 9) return -1;
        v = v * 100 + hi * 10 + lo;
    }
    return v;
}

std::vector<unsigned char> intToBcd2(int v) {
    if (v < 0) v = 0;
    if (v > 9999) v = 9999;
    std::vector<unsigned char> out(2);
    out[0] = static_cast<unsigned char>((v / 1000) << 4 | (v / 100) % 10);
    out[1] = static_cast<unsigned char>(((v / 10) % 10) << 4 | v % 10);
    return out;
}

double meterToSwr(int r) {
    const double x[] = {0, 48, 80, 120}, y[] = {1.0, 1.5, 2.0, 3.0};
    if (r <= 0) return 1.0;
    for (int i = 1; i < 4; ++i)
        if (r <= x[i]) return y[i - 1] + (y[i] - y[i - 1]) * (r - x[i - 1]) / (x[i] - x[i - 1]);
    return 3.0 + (std::min(r, 255) - 120) * (1.0 / 40);
}

double meterToDbm(int r) {
    if (r < 0) r = 0;
    if (r > 255) r = 255;
    if (r <= 120) return -127.0 + 54.0 * r / 120.0;  // S0 .. S9 (6 dB a unit)
    return -73.0 + 60.0 * (r - 120) / 121.0;          // S9 .. S9+60 dB
}

const std::vector<Model>& models() {
    // Default addresses from ICOM's CI-V reference guides.
    static const Model kModels[] = {
        {0xB6, "IC-7300MK2", 74.8e6, true}, {0x94, "IC-7300", 74.8e6, false},  {0xA4, "IC-705", 470e6, true},     {0xA2, "IC-9700", 1.32e9, true},
        {0x98, "IC-7610", 74.8e6, true},   {0x96, "IC-R8600", 3.0e9, true},   {0xAC, "IC-905", 10.5e9, true},
        {0x8E, "IC-7851", 74.8e6, true},   {0x88, "IC-7100", 470e6, false},   {0x7A, "IC-7600", 60e6, false},
        {0x80, "IC-7410", 60e6, false},    {0x7C, "IC-9100", 1.32e9, false},  {0x76, "IC-7200", 60e6, false},
        {0x74, "IC-7700", 60e6, false},    {0x6A, "IC-7800", 60e6, false},    {0x70, "IC-7000", 470e6, false},
        {0x5E, "IC-718", 30e6, false},     {0x5A, "IC-R75", 60e6, false},     {0x9C, "IC-R30", 3.3e9, false},
        {0x60, "IC-910H", 1.3e9, false},
    };
    static const std::vector<Model> v(kModels, kModels + sizeof(kModels) / sizeof(kModels[0]));
    return v;
}

const Model* modelByAddress(unsigned char address) {
    const std::vector<Model>& m = models();
    for (std::size_t i = 0; i < m.size(); ++i)
        if (m[i].address == address) return &m[i];
    return 0;
}

const Model* modelByName(const std::string& name) {
    std::string want;
    for (std::size_t i = 0; i < name.size(); ++i)
        if (std::isalnum(static_cast<unsigned char>(name[i]))) want += static_cast<char>(std::toupper(static_cast<unsigned char>(name[i])));
    // "MKII" as ICOM writes it on the front panel, "MK2" as the radio names itself
    const std::size_t mk = want.find("MKII");
    if (mk != std::string::npos) want.replace(mk, 4, "MK2");
    const std::vector<Model>& m = models();  // (longer names first: IC-7300MK2 before IC-7300)
    for (std::size_t i = 0; i < m.size(); ++i) {
        std::string have;
        for (const char* c = m[i].name; *c; ++c)
            if (std::isalnum(static_cast<unsigned char>(*c))) have += *c;
        if (!want.empty() && want.compare(0, have.size(), have) == 0) return &m[i];  // ("IC705 #2" too)
    }
    return 0;
}

}  // namespace icom
