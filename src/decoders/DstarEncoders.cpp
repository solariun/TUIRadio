// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/DstarEncoders.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The D-STAR transmitter of DstarEncoders.h (tests): the frame built bit by
//  bit, written independently of the receiver (Dstar.cpp) except dstarCrc().
// ============================================================================
#include "DstarEncoders.h"

#include "Dstar.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace dec {

namespace {

const double kPi = 3.14159265358979323846;
const unsigned char kAmbeSilence[9] = {0x9E, 0x8D, 0x32, 0x88, 0x26, 0x1A, 0x3F, 0x61, 0xE8};
const unsigned char kSync[3] = {0x55, 0x2D, 0x16};
const unsigned char kScr[3] = {0x70, 0x4F, 0x93};
const unsigned char kEnd[6] = {0x55, 0x55, 0x55, 0x55, 0xC8, 0x7A};

void putByte(std::vector<unsigned char>& bits, unsigned char b) {
    for (int k = 0; k < 8; ++k) bits.push_back(static_cast<unsigned char>((b >> k) & 1));   // LSB first
}

void putPadded(std::vector<unsigned char>& h, const std::string& s, std::size_t n) {
    for (std::size_t i = 0; i < n; ++i) h.push_back(static_cast<unsigned char>(i < s.size() ? s[i] : ' '));
}

}  // namespace

std::vector<unsigned char> dstarHeaderBytes(const DstarTx& tx) {
    if (tx.headerBytes.size() == 41) return tx.headerBytes;
    std::vector<unsigned char> h;
    h.push_back(tx.flags[0]);
    h.push_back(tx.flags[1]);
    h.push_back(tx.flags[2]);
    putPadded(h, tx.rpt2, 8);
    putPadded(h, tx.rpt1, 8);
    putPadded(h, tx.ur, 8);
    putPadded(h, tx.my, 8);
    putPadded(h, tx.suffix, 4);
    const unsigned crc = dstarCrc(&h[0], 39);
    h.push_back(static_cast<unsigned char>(crc & 0xFF));
    h.push_back(static_cast<unsigned char>(crc >> 8));
    return h;
}

std::vector<unsigned char> dstarHeaderAirBits(const unsigned char* header41) {
    // 328 bits + 2 tail zeros, least significant bit of each byte first
    std::vector<unsigned char> in;
    for (int i = 0; i < 41; ++i) putByte(in, header41[i]);
    in.push_back(0);
    in.push_back(0);
    // convolutional code K = 3: g0 = 1 + D + D², g1 = 1 + D²
    std::vector<unsigned char> enc;
    unsigned s1 = 0, s2 = 0;
    for (std::size_t i = 0; i < in.size(); ++i) {
        const unsigned b = in[i];
        enc.push_back(static_cast<unsigned char>(b ^ s1 ^ s2));
        enc.push_back(static_cast<unsigned char>(b ^ s2));
        s2 = s1;
        s1 = b;
    }
    // interleave: 24 columns, the first 12 of 28 rows, the rest of 27
    std::vector<unsigned char> air(660);
    int k = 0;
    for (int i = 0; i < 660; ++i) {
        air[i] = enc[k];
        k += 24;
        if (k >= 672)
            k -= 671;
        else if (k >= 660)
            k -= 647;
    }
    // scramble: x^7 + x^4 + 1, all ones
    unsigned r = 0x7F;
    for (int i = 0; i < 660; ++i) {
        const unsigned fb = ((r >> 6) ^ (r >> 3)) & 1;
        r = ((r << 1) | fb) & 0x7F;
        air[i] = static_cast<unsigned char>(air[i] ^ fb);
    }
    return air;
}

std::vector<unsigned char> dstarSlowBlocks(const DstarTx& tx) {
    std::vector<unsigned char> b;
    if (!tx.message.empty()) {
        std::string m = tx.message.substr(0, 20);
        m.resize(20, ' ');
        for (int p = 0; p < 4; ++p) {
            b.push_back(static_cast<unsigned char>(0x40 + p));
            for (int i = 0; i < 5; ++i) b.push_back(static_cast<unsigned char>(m[p * 5 + i]));
        }
    }
    std::string g;
    for (std::size_t i = 0; i < tx.gps.size(); ++i) g += tx.gps[i] + "\r";
    for (std::size_t i = 0; i < g.size(); i += 5) {
        const std::size_t n = std::min<std::size_t>(5, g.size() - i);
        b.push_back(static_cast<unsigned char>(0x30 + n));
        for (std::size_t j = 0; j < 5; ++j) b.push_back(static_cast<unsigned char>(j < n ? g[i + j] : 0x66));
    }
    if (tx.headerRepeat && tx.header) {
        const std::vector<unsigned char> h = dstarHeaderBytes(tx);
        for (std::size_t i = 0; i < h.size(); i += 5) {
            const std::size_t n = std::min<std::size_t>(5, h.size() - i);
            b.push_back(static_cast<unsigned char>(0x50 + n));
            for (std::size_t j = 0; j < 5; ++j) b.push_back(j < n ? h[i + j] : 0x66);
        }
    }
    while (b.empty() || (b.size() / 6) % 10 != 0) b.insert(b.end(), 6, 0x66);
    return b;
}

std::size_t dstarFrameStart(const DstarTx& tx, int k) {
    return static_cast<std::size_t>(tx.preambleBits) + (tx.header ? 15 + 660 : 0) + static_cast<std::size_t>(k) * 96;
}

std::vector<unsigned char> dstarBits(const DstarTx& tx) {
    std::vector<unsigned char> bits;
    for (int i = 0; i < tx.preambleBits; ++i) bits.push_back(static_cast<unsigned char>((i & 1) ? 0 : 1));
    if (tx.header) {
        const char* fs = "111011001010000";
        for (const char* c = fs; *c; ++c) bits.push_back(static_cast<unsigned char>(*c - '0'));
        const std::vector<unsigned char> h = dstarHeaderBytes(tx);
        const std::vector<unsigned char> a = dstarHeaderAirBits(&h[0]);
        bits.insert(bits.end(), a.begin(), a.end());
    }
    const std::vector<unsigned char> blocks = dstarSlowBlocks(tx);
    const std::size_t nb = blocks.size() / 6;
    for (int f = 0; f < tx.frames; ++f) {
        for (int i = 0; i < 9; ++i) putByte(bits, kAmbeSilence[i]);
        const int fi = f % 21, sf = f / 21;
        if (fi == 0) {
            for (int i = 0; i < 3; ++i) putByte(bits, kSync[i]);
        } else {
            const std::size_t blk = (static_cast<std::size_t>(sf) * 10 + (fi - 1) / 2) % nb;
            const int half = (fi - 1) & 1;
            for (int i = 0; i < 3; ++i) putByte(bits, static_cast<unsigned char>(blocks[blk * 6 + half * 3 + i] ^ kScr[i]));
        }
    }
    if (tx.end)
        for (int i = 0; i < 6; ++i) putByte(bits, kEnd[i]);
    return bits;
}

std::vector<std::complex<float> > dstarModulate(const std::vector<unsigned char>& bits, double rate, double offsetHz,
                                                bool invert, double leadSec, double tailSec) {
    std::vector<std::complex<float> > out;
    if (!(rate > 0)) return out;
    const double T = 1.0 / 4800, sigma = std::sqrt(std::log(2.0)) / (2 * kPi * 0.5 / T);
    // the frequency pulse (a 1-bit rectangle through the Gaussian), -2T..2T
    const int kTab = 4096;
    std::vector<double> tab(kTab + 1);
    for (int i = 0; i <= kTab; ++i) {
        const double t = (i / static_cast<double>(kTab) * 4 - 2) * T;
        tab[i] = 0.5 * (std::erf((t + T / 2) / (sigma * std::sqrt(2.0))) - std::erf((t - T / 2) / (sigma * std::sqrt(2.0))));
    }
    const std::size_t lead = static_cast<std::size_t>(leadSec * rate), tail = static_cast<std::size_t>(tailSec * rate);
    const std::size_t n = static_cast<std::size_t>(bits.size() * rate / 4800);
    out.reserve(lead + n + tail);
    out.resize(lead);
    double phase = 0;
    const long nbits = static_cast<long>(bits.size());
    for (std::size_t j = 0; j < n; ++j) {
        const double t = j / rate;
        const long k0 = static_cast<long>(std::floor(t * 4800));
        double f = 0;
        for (long k = k0 - 2; k <= k0 + 2; ++k) {
            if (k < 0 || k >= nbits) continue;
            const double tau = t - (k + 0.5) * T;
            const double x = (tau / T + 2) / 4 * kTab;
            if (x < 0 || x >= kTab) continue;
            const int i = static_cast<int>(x);
            const double p = tab[i] + (tab[i + 1] - tab[i]) * (x - i);
            const double a = (bits[k] ? 1.0 : -1.0) * (invert ? -1 : 1);
            f += a * p;
        }
        phase += 2 * kPi * (1200 * f + offsetHz) / rate;
        if (phase > kPi) phase -= 2 * kPi;
        if (phase < -kPi) phase += 2 * kPi;
        out.push_back(std::complex<float>(static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase))));
    }
    out.resize(out.size() + tail);
    return out;
}

std::string dstarNmea(const std::string& body) {
    unsigned c = 0;
    for (std::size_t i = 0; i < body.size(); ++i) c ^= static_cast<unsigned char>(body[i]);
    char b[8];
    std::snprintf(b, sizeof b, "*%02X", c);
    return "$" + body + b;
}

std::string dstarDprs(const std::string& tnc2) {
    const std::string s = tnc2 + "\r";
    char b[16];
    std::snprintf(b, sizeof b, "$$CRC%04X,", dstarCrc(reinterpret_cast<const unsigned char*>(s.data()), s.size()));
    return b + tnc2;
}

}  // namespace dec
