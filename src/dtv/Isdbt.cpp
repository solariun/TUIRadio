// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/Isdbt.cpp
//  Layer:  Library libtuiradio-dtv
//
//  The ISDB-T definitions both ends share (see Isdbt.h).  Conventions as
//  ARIB STD-B31; gr-isdbt (GPL-3.0-or-later) confirmed the bit orders.
// ============================================================================
#include "Isdbt.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace dtv {
namespace isdbt {

const char* modulationName(Modulation m) {
    switch (m) {
    case Modulation::Dqpsk: return "DQPSK";
    case Modulation::Qpsk: return "QPSK";
    case Modulation::Qam16: return "16QAM";
    case Modulation::Qam64: return "64QAM";
    default: return "-";
    }
}

int bitsPerSymbol(Modulation m) {
    switch (m) {
    case Modulation::Dqpsk:
    case Modulation::Qpsk: return 2;
    case Modulation::Qam16: return 4;
    case Modulation::Qam64: return 6;
    default: return 0;
    }
}

int interleaveLength(int mode, int code) {
    if (code <= 0 || code > 3) return 0;
    return (2 << code) >> (mode - 1);  // 4 / 8 / 16 in mode 1, halved per mode
}

// ---------------------------------------------------------------------------
// TMCC: B0 reference, B1-16 sync, B17-19 segment type, B20-121 information,
// B122-203 parity of the shortened (184,102) difference-set cyclic code.
namespace {

const int kParityBits = 82;

void tmccParity(const unsigned char bits[204], unsigned char parity[82]) {
    static const int gPowers[] = {77, 76, 71, 67, 66, 56, 52, 48, 40, 36, 34, 24, 22, 18, 10, 4, 0};
    unsigned char g[kParityBits] = {0};
    for (std::size_t i = 0; i < sizeof gPowers / sizeof gPowers[0]; ++i) g[gPowers[i]] = 1;
    unsigned char reg[kParityBits] = {0};
    for (int i = 20; i <= 121; ++i) {  // B20 is the highest power
        const unsigned char fb = static_cast<unsigned char>((bits[i] & 1) ^ reg[kParityBits - 1]);
        for (int j = kParityBits - 1; j > 0; --j) reg[j] = static_cast<unsigned char>(reg[j - 1] ^ (fb & g[j]));
        reg[0] = static_cast<unsigned char>(fb & g[0]);
    }
    for (int j = 122; j <= 203; ++j) parity[j - 122] = reg[203 - j];
}

void putBits(unsigned char* b, int at, int n, unsigned v) {
    for (int i = 0; i < n; ++i) b[at + i] = static_cast<unsigned char>((v >> (n - 1 - i)) & 1u);
}

unsigned getBits(const unsigned char* b, int at, int n) {
    unsigned v = 0;
    for (int i = 0; i < n; ++i) v = v << 1 | (b[at + i] & 1u);
    return v;
}

void putLayer(unsigned char* b, int at, const Layer& l) {
    if (!l.used) {
        putBits(b, at, 13, 0x1fff);
        return;
    }
    putBits(b, at, 3, static_cast<unsigned>(l.mod));
    putBits(b, at + 3, 3, static_cast<unsigned>(l.rate));
    putBits(b, at + 6, 3, static_cast<unsigned>(l.interleave));
    putBits(b, at + 9, 4, static_cast<unsigned>(l.segments));
}

Layer getLayer(const unsigned char* b, int at) {
    Layer l;
    const unsigned mod = getBits(b, at, 3), rate = getBits(b, at + 3, 3), il = getBits(b, at + 6, 3), seg = getBits(b, at + 9, 4);
    if (mod > 3 || rate > 4 || il > 3 || seg == 0 || seg > 13) return l;  // unused (all ones) or nonsense
    l.used = true;
    l.mod = static_cast<Modulation>(mod);
    l.rate = static_cast<CodeRate>(rate);
    l.interleave = static_cast<int>(il);
    l.segments = static_cast<int>(seg);
    return l;
}

}  // namespace

void tmccEncode(const Tmcc& t, bool oddFrame, unsigned char bits[204]) {
    std::fill(bits, bits + 204, 1);
    bits[0] = 0;
    putBits(bits, 1, 16, oddFrame ? (~kTmccSync & 0xffffu) : kTmccSync);
    putBits(bits, 17, 3, static_cast<unsigned>(t.segmentType));
    putBits(bits, 20, 2, 0);    // ISDB-T
    putBits(bits, 22, 4, 0xf);  // no parameter change coming
    bits[26] = t.emergency ? 1 : 0;
    for (int set = 0; set < 2; ++set) {  // current, then next (the same)
        const int at = set == 0 ? 27 : 67;
        bits[at] = t.partialReception ? 1 : 0;
        for (int l = 0; l < 3; ++l) putLayer(bits, at + 1 + 13 * l, t.layer[l]);
    }
    putBits(bits, 107, 3, 7);  // phase-shift correction: none
    tmccParity(bits, bits + 122);
}

bool tmccDecode(const unsigned char bits[204], Tmcc& t) {
    const unsigned sync = getBits(bits, 1, 16);
    if (sync != kTmccSync && sync != (~kTmccSync & 0xffffu)) return false;
    unsigned char parity[kParityBits];
    tmccParity(bits, parity);
    for (int j = 0; j < kParityBits; ++j)
        if (parity[j] != (bits[122 + j] & 1)) return false;
    Tmcc r;
    r.segmentType = static_cast<int>(getBits(bits, 17, 3));
    r.emergency = bits[26] != 0;
    r.partialReception = bits[27] != 0;
    for (int l = 0; l < 3; ++l) r.layer[l] = getLayer(bits, 28 + 13 * l);
    t = r;
    return true;
}

std::string describe(const Tmcc& t, int mode) {
    std::string s;
    for (int l = 0; l < 3; ++l) {
        const Layer& y = t.layer[l];
        if (!y.used) continue;
        char buf[80];
        std::snprintf(buf, sizeof buf, "%s%c: %s %s %s%d, %d seg", s.empty() ? "" : "; ", 'A' + l, modulationName(y.mod),
                      codeRateName(y.rate), mode ? "I=" : "interleave code ", mode ? interleaveLength(mode, y.interleave) : y.interleave,
                      y.segments);
        s += buf;
    }
    if (t.partialReception) s += " (one-seg)";
    return s;
}

// ---------------------------------------------------------------------------
const std::vector<unsigned char>& pilotPrbs(int mode) {
    static std::vector<unsigned char> cache[3];
    std::vector<unsigned char>& w = cache[mode - 1];
    if (w.empty()) {
        const int total = 13 * segmentCarriers(mode) + 1;
        w.resize(static_cast<std::size_t>(total));
        unsigned reg = 0x7ff;  // x^11 + x^2 + 1, all ones
        for (int k = 0; k < total; ++k) {
            w[static_cast<std::size_t>(k)] = static_cast<unsigned char>(reg & 1u);
            const unsigned nb = ((reg >> 2) ^ reg) & 1u;
            reg = (reg >> 1) | (nb << 10);
        }
    }
    return w;
}

const SegmentLayout& segment0(int mode) {
    static SegmentLayout cache[3];
    SegmentLayout& s = cache[mode - 1];
    if (s.data.empty()) {
        const int N = segmentCarriers(mode), base = 6 * N;
        s.mode = mode;
        int n = 0;
        const short* t = tmccCarriers(mode, n);
        for (int i = 0; i < n; ++i)
            if (t[i] >= base && t[i] < base + N) s.tmcc.push_back(t[i] - base);
        const short* a = acCarriers(mode, n);
        for (int i = 0; i < n; ++i)
            if (a[i] >= base && a[i] < base + N) s.ac.push_back(a[i] - base);
        const std::vector<unsigned char>& w = pilotPrbs(mode);
        s.w.assign(w.begin() + base, w.begin() + base + N);
        s.data.resize(4);
        s.sp.resize(4);
        for (int p = 0; p < 4; ++p) {
            for (int k = 0; k < N; ++k) {
                if (k % 12 == 3 * p) s.sp[p].push_back(k);
                else if (std::find(s.tmcc.begin(), s.tmcc.end(), k) == s.tmcc.end() &&
                         std::find(s.ac.begin(), s.ac.end(), k) == s.ac.end())
                    s.data[p].push_back(k);
            }
        }
    }
    return s;
}

// ---------------------------------------------------------------------------
namespace {
const float kNorm[4] = {0.70710678f, 0.70710678f, 0.31622777f, 0.15430335f};  // 1/sqrt(2, 2, 10, 42)
inline float amp16(unsigned b) { return b ? 1.0f : 3.0f; }
inline float amp64(unsigned hi, unsigned lo) { return hi ? (lo ? 3.0f : 1.0f) : (lo ? 5.0f : 7.0f); }
inline float sliceAxis(float x, int levels) {  // to the nearest odd integer within +-(levels-1)
    float v = 2.0f * std::floor(x / 2.0f) + 1.0f;
    const float lim = static_cast<float>(levels - 1);
    return std::max(-lim, std::min(lim, v));
}
}  // namespace

cf mapSymbol(Modulation m, unsigned w) {
    switch (m) {
    case Modulation::Qam16: {
        const float i = (w & 8u ? -1.0f : 1.0f) * amp16(w & 2u), q = (w & 4u ? -1.0f : 1.0f) * amp16(w & 1u);
        return cf(i, q) * kNorm[2];
    }
    case Modulation::Qam64: {
        const float i = (w & 32u ? -1.0f : 1.0f) * amp64(w & 8u, w & 2u);
        const float q = (w & 16u ? -1.0f : 1.0f) * amp64(w & 4u, w & 1u);
        return cf(i, q) * kNorm[3];
    }
    default:
        return cf(w & 2u ? -1.0f : 1.0f, w & 1u ? -1.0f : 1.0f) * kNorm[1];
    }
}

void demapSoft(Modulation m, cf z, float csi, float* soft) {
    switch (m) {
    case Modulation::Qam16: {
        const float x = z.real() / kNorm[2], y = z.imag() / kNorm[2];
        soft[0] = -x * csi;
        soft[1] = -y * csi;
        soft[2] = (2.0f - std::fabs(x)) * csi;
        soft[3] = (2.0f - std::fabs(y)) * csi;
        return;
    }
    case Modulation::Qam64: {
        const float x = z.real() / kNorm[3], y = z.imag() / kNorm[3];
        soft[0] = -x * csi;
        soft[1] = -y * csi;
        soft[2] = (4.0f - std::fabs(x)) * csi;
        soft[3] = (4.0f - std::fabs(y)) * csi;
        soft[4] = (2.0f - std::fabs(std::fabs(x) - 4.0f)) * csi;
        soft[5] = (2.0f - std::fabs(std::fabs(y) - 4.0f)) * csi;
        return;
    }
    default:
        soft[0] = -z.real() / kNorm[1] * csi;
        soft[1] = -z.imag() / kNorm[1] * csi;
        return;
    }
}

cf slice(Modulation m, cf z) {
    const int idx = m == Modulation::Qam16 ? 2 : m == Modulation::Qam64 ? 3 : 1;
    const int levels = m == Modulation::Qam16 ? 4 : m == Modulation::Qam64 ? 8 : 2;
    const float n = kNorm[idx];
    return cf(sliceAxis(z.real() / n, levels), sliceAxis(z.imag() / n, levels)) * n;
}

int packetsPerFrame(int mode, Modulation m, CodeRate r) {
    int k = 1, n = 2;
    codeRateFraction(r, k, n);
    return dataCarriers(mode) * bitsPerSymbol(m) * k / (8 * n);
}

std::vector<unsigned char> dispersalTable(int packets) {
    std::vector<unsigned char> t(static_cast<std::size_t>(packets) * 203);
    EnergyDispersal e;
    for (int p = 0; p < packets; ++p) {
        for (int i = 0; i < 203; ++i) t[static_cast<std::size_t>(p) * 203 + static_cast<std::size_t>(i)] = e.next();
        e.next();  // the sync byte's 8 bits: not applied
    }
    return t;
}

}  // namespace isdbt
}  // namespace dtv
