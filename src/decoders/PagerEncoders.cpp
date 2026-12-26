// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/PagerEncoders.cpp
//  Layer:  Library libtuiradio-decoders (tests and the demo)
//
//  See PagerEncoders.h.
// ============================================================================
#include "PagerEncoders.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>

#include "Pager.h"

namespace dec {

namespace {

const double kRate = 48000, kPi = 3.14159265358979323846;

struct Symbols {  // level and length of each
    std::vector<float> level;
    std::vector<double> seconds;
    void add(float v, double s) {
        level.push_back(v);
        seconds.push_back(s);
    }
};

std::vector<std::complex<float> > modulate(const Symbols& y, const PagerRadio& r) {
    std::mt19937 random(r.seed);
    std::normal_distribution<float> g(0.f, 1.f);
    std::vector<std::complex<float> > out;
    const int kQuiet = 4800;
    for (int i = 0; i < kQuiet; ++i) out.push_back(std::complex<float>(g(random), g(random)) * r.noise);
    double phase = 0, end = 0;
    long long n = 0;
    for (std::size_t s = 0; s < y.level.size(); ++s) {
        end += y.seconds[s] * kRate;
        for (; static_cast<double>(n) < end; ++n) {
            phase += 2 * kPi * (r.offsetHz + r.deviationHz * (r.inverted ? -y.level[s] : y.level[s])) / kRate;
            out.push_back(std::polar(1.f, static_cast<float>(std::fmod(phase, 2 * kPi))) + std::complex<float>(g(random), g(random)) * r.noise);
        }
    }
    for (int i = 0; i < 12 * kQuiet; ++i) out.push_back(std::complex<float>(g(random), g(random)) * r.noise);
    return out;
}

uint32_t mirrored(uint32_t v) {
    uint32_t r = 0;
    for (int i = 0; i < 32; ++i) r = r << 1 | (v >> i & 1);
    return r;
}
uint32_t flexWord(uint32_t data) { return mirrored(pagerWord(mirrored(data) >> 11)); }

}  // namespace

std::vector<std::complex<float> > pocsagIq(const std::vector<PagerCall>& calls, int bitRate, const PagerRadio& r) {
    const uint32_t kSync = 0x7CD215D8, kIdle = 0x7A89C197;
    std::vector<uint32_t> words;
    for (std::size_t c = 0; c < calls.size(); ++c) {
        while (static_cast<long long>(words.size() % 16 / 2) != (calls[c].address & 7) || words.size() % 2) words.push_back(kIdle);
        words.push_back(pagerWord(static_cast<uint32_t>(calls[c].address >> 3) << 2 | static_cast<uint32_t>(calls[c].function)));
        std::vector<int> bits;
        const std::string kDigits = "0123456789*U -][";
        for (std::size_t i = 0; i < calls[c].text.size(); ++i) {
            const int v = calls[c].numeric ? static_cast<int>(kDigits.find(calls[c].text[i])) : calls[c].text[i];
            for (int b = 0; b < (calls[c].numeric ? 4 : 7); ++b) bits.push_back(v >> b & 1);
        }
        while (bits.size() % 20)
            for (int b = 0; b < (calls[c].numeric ? 4 : 1); ++b) bits.push_back(calls[c].numeric ? 0xC >> b & 1 : 0);
        for (std::size_t i = 0; i < bits.size(); i += 20) {
            uint32_t v = 1;
            for (int b = 0; b < 20; ++b) v = v << 1 | static_cast<uint32_t>(bits[i + b]);
            words.push_back(pagerWord(v));
        }
        words.push_back(kIdle);
    }
    while (words.size() % 16) words.push_back(kIdle);
    Symbols y;
    const double t = 1.0 / bitRate;
    for (int i = 0; i < 576; ++i) y.add(i % 2 ? 1.f : -1.f, t);  // (a 1 is the lower frequency)
    for (std::size_t w = 0; w < words.size(); ++w) {
        if (w % 16 == 0)
            for (int b = 31; b >= 0; --b) y.add(kSync >> b & 1 ? -1.f : 1.f, t);
        for (int b = 31; b >= 0; --b) y.add(words[w] >> b & 1 ? -1.f : 1.f, t);
    }
    return modulate(y, r);
}

std::vector<std::complex<float> > flexIq(const std::vector<PagerCall>& calls, int bitRate, int levels, const PagerRadio& r) {
    const int symbolRate = bitRate / (levels == 4 ? 2 : 1);
    const unsigned code = bitRate == 1600 ? 0x870C : bitRate == 3200 ? (levels == 4 ? 0xB068 : 0x7B18) : 0xDEA0;
    Symbols y;
    const double t = 1.0 / 1600;
    for (int i = 0; i < 960; ++i) y.add(i % 2 ? 1.f : -1.f, t);
    // sync 1: here a 1 is the lower tone
    for (int b = 15; b >= 0; --b) y.add(code >> b & 1 ? -1.f : 1.f, t);
    for (int b = 31; b >= 0; --b) y.add(0xA6C6AAAAu >> b & 1 ? -1.f : 1.f, t);
    for (int b = 15; b >= 0; --b) y.add(code >> b & 1 ? 1.f : -1.f, t);
    for (int i = 0; i < 16; ++i) y.add(i % 2 ? 1.f : -1.f, t);
    uint32_t fiw = 5u << 4 | 77u << 8;  // cycle 5, frame 77
    unsigned sum = 0;
    for (int i = 4; i < 24; i += 4) sum += fiw >> i & 0xF;
    fiw |= 0xF - (sum & 0xF);
    const uint32_t fw = flexWord(fiw & 0x1FFFFF);
    for (int b = 0; b < 32; ++b) y.add(fw >> b & 1 ? 1.f : -1.f, t);
    for (int i = 0; i < 40; ++i) y.add(i % 2 ? 1.f : -1.f, t);  // sync 2's 25 ms

    std::vector<uint32_t> w(88, 0);
    const int n = static_cast<int>(calls.size());
    int at = 1 + 2 * n;
    w[0] = static_cast<uint32_t>(1 + n) << 10;
    for (int c = 0; c < n && at < 88; ++c) {
        w[1 + c] = static_cast<uint32_t>(calls[c].address + 0x8000);
        std::vector<uint32_t> m;
        const std::string& s = calls[c].text;
        if (calls[c].numeric) {
            std::vector<int> bits(2, 0);
            const std::string kDigits = "0123456789 U -][";
            for (std::size_t i = 0; i < s.size(); ++i)
                for (int b = 0; b < 4; ++b) bits.push_back(static_cast<int>(kDigits.find(s[i])) >> b & 1);
            while (bits.size() % 21)
                for (int b = 0; b < 4; ++b) bits.push_back(0xC >> b & 1);
            for (std::size_t i = 0; i < bits.size(); i += 21) {
                uint32_t v = 0;
                for (int b = 0; b < 21; ++b) v |= static_cast<uint32_t>(bits[i + b]) << b;
                m.push_back(v);
            }
        } else {
            m.push_back(3u << 11);  // the only fragment
            for (std::size_t i = 0; i < s.size() + 1; i += 3) {
                uint32_t v = 0;
                for (std::size_t k = 0; k < 3; ++k) {
                    const std::size_t p = i + k;  // (the first character is the signature)
                    const uint32_t ch = p == 0 ? 0x55u : p - 1 < s.size() ? static_cast<uint32_t>(s[p - 1]) : 3u;
                    v |= ch << (7 * k);
                }
                m.push_back(v);
            }
        }
        const uint32_t length = static_cast<uint32_t>(calls[c].numeric ? m.size() - 1 : m.size());
        w[1 + n + c] = (calls[c].numeric ? 3u : 5u) << 4 | static_cast<uint32_t>(at) << 7 | length << 14;
        for (std::size_t i = 0; i < m.size() && at < 88; ++i) w[at++] = m[i];
    }
    for (int i = 0; i < 88; ++i) w[i] = i < at ? flexWord(w[i]) : i % 2 ? 0xFFFFFFFFu : 0;
    // (the other phases idle)
    const int phasesInTime = symbolRate == 3200 ? 2 : 1;
    for (int b = 0; b < 88 * 32; ++b) {
        const int word = b / 256 * 8 + b % 8, bit = b / 8 % 32;
        for (int p = 0; p < phasesInTime; ++p) {
            const uint32_t v = p ? (word % 2 ? 0xFFFFFFFFu : 0) : w[word];
            const uint32_t second = word % 2 ? 0xFFFFFFFFu : 0;  // the four-level pair's other bit
            const float sign = v >> bit & 1 ? 1.f : -1.f;
            y.add(levels == 4 && (second >> bit & 1) ? sign / 3 : sign, 1.0 / symbolRate);
        }
    }
    return modulate(y, r);
}

}  // namespace dec
