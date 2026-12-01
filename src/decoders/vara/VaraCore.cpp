// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraCore.cpp
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  The generator, level tables, interleavers, whitening, checksum and turbo
//  code of VaraCore.h.
//
//  How it fits in
//  --------------
//  C++11 port of the corresponding parts of vara-by-ear's
//  vara_turbo_decode.py (MIT, github.com/whatthebaud/vara-by-ear).
//
//  Contributing
//  ------------
//  tests/test_vara.cpp checks the generator, the tables drawn from the
//  seeds sample.flac teaches, and the code against values the original
//  produces.  Any change here must keep them exact.
// ============================================================================
#include "VaraCore.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <mutex>
#include <utility>

namespace dec {
namespace vara {

const std::uint32_t Rnd::kMul;
const std::uint32_t Rnd::kAdd;
const std::uint32_t Rnd::kResetLowByte;

const int kGray[16] = {0, 1, 3, 2, 7, 6, 4, 5, 15, 14, 12, 13, 8, 9, 11, 10};

// ------------------------------------------------------------- generator --

Rnd& Rnd::seeded(double n) {
    state = 0x395886;  // the reset value
    std::uint64_t bits;
    std::memcpy(&bits, &n, sizeof bits);
    const std::uint32_t hi = static_cast<std::uint32_t>(bits >> 32);
    const std::uint32_t mix = ((hi & 0xFFFF) ^ (hi >> 16)) & 0xFFFF;
    state = (state & 0xFF) | (mix << 8);
    return *this;
}

Rnd& Rnd::reseed(std::uint64_t x) {
    seeded(static_cast<double>(x % 32768));
    for (std::uint64_t i = 0; i < x / 32768 + 1; ++i) step();
    return *this;
}

std::uint32_t drawFrom(std::uint32_t& state, std::uint32_t m) {
    state = (state * Rnd::kMul + Rnd::kAdd) & 0xFFFFFF;
    const std::uint64_t product = static_cast<std::uint64_t>(state) * m;
    int shift = 0;
    while ((product >> shift) >= (1ull << 24)) ++shift;  // to 24 significant bits (a float32's)
    std::uint64_t rounded = product >> shift;
    if (shift > 0) {
        const std::uint64_t rest = product & ((1ull << shift) - 1), half = 1ull << (shift - 1);
        if (rest > half || (rest == half && (rounded & 1))) ++rounded;  // to nearest, ties to even
    }
    return static_cast<std::uint32_t>((rounded << shift) >> 24);
}

std::uint32_t Rnd::draw(std::uint32_t m) { return drawFrom(state, m); }

std::vector<int> Rnd::permutation(int n) {
    std::vector<int> out;
    if (n <= 0) return out;
    out.reserve(static_cast<std::size_t>(n));
    std::vector<std::uint8_t> seen(static_cast<std::size_t>(n), 0);
    while (static_cast<int>(out.size()) < n) {
        const std::uint32_t v = draw(static_cast<std::uint32_t>(n));
        if (!seen[v]) {
            seen[v] = 1;
            out.push_back(static_cast<int>(v));
        }
    }
    return out;
}

std::uint32_t Rnd::stepBack(std::uint32_t state, int count) {
    // The multiplier's inverse modulo 2^24 (it is odd): Newton's iteration.
    std::uint32_t inv = kMul;
    for (int i = 0; i < 5; ++i) inv *= 2u - kMul * inv;
    inv &= 0xFFFFFF;
    for (int i = 0; i < count; ++i) state = ((state - kAdd) * inv) & 0xFFFFFF;
    return state;
}

// ---------------------------------------------------------------- tables --

namespace {

Row fsk(int symbols, int sps, int first, int last, int step, int bps, int rate) {
    Row r;
    r.kind = Modulation::Fsk;
    r.symbols = symbols;
    r.sps = sps;
    r.first = first;
    r.last = last;
    r.step = step;
    r.bps = bps;
    r.rate = rate;
    r.carriers = r.markers = 0;
    r.span = 0;
    r.qam = false;
    r.coded = 0;
    r.firstBin = 0;
    return r;
}

Row psk(int symbols, int carriers, int markers, int bps, int rate, std::initializer_list<int> freqs, double span) {
    Row r = fsk(symbols, 0, 0, 0, 0, bps, rate);
    r.kind = Modulation::Psk;
    r.carriers = carriers;
    r.markers = markers;
    r.freqs.assign(freqs.begin(), freqs.end());
    r.span = span;
    return r;
}

Row ofdm(int symbols, int carriers, int markers, int bps, int rate, bool qam, int coded, int first) {
    Row r = fsk(symbols, 0, 0, 0, 0, bps, rate);
    r.kind = Modulation::Ofdm;
    r.carriers = carriers;
    r.markers = markers;
    r.qam = qam;
    r.coded = coded;
    r.firstBin = first;
    return r;
}

std::vector<Row> make500() {
    std::vector<Row> v;
    v.push_back(fsk(125, 128, 54, 74, 2, 3, 2));
    v.push_back(fsk(229, 64, 27, 37, 1, 3, 2));
    v.push_back(fsk(227, 64, 27, 37, 1, 3, 3));
    v.push_back(psk(394, 2, 18, 1, 3, {1350, 1650}, 0.5));
    v.push_back(psk(395, 2, 18, 2, 3, {1350, 1650}, 0.5));
    v.push_back(psk(376, 3, 12, 2, 3, {1320, 1500, 1680}, 2));
    v.push_back(ofdm(150, 11, 4, 2, 3, false, 3168, 27));
    v.push_back(ofdm(150, 11, 4, 2, 4, false, 3168, 27));
    v.push_back(ofdm(150, 11, 4, 2, 6, false, 3168, 27));
    v.push_back(ofdm(150, 11, 4, 3, 4, false, 4752, 27));
    v.push_back(ofdm(150, 11, 4, 3, 6, false, 4752, 27));
    v.push_back(ofdm(155, 11, 4, 4, 7, true, 5720, 27));
    v.push_back(ofdm(155, 11, 4, 5, 6, true, 7150, 27));
    v.push_back(psk(451, 2, 18, 2, 3, {1350, 1650}, 0.5));
    v.push_back(fsk(93, 128, 54, 74, 2, 3, 2));
    v.push_back(ofdm(51, 11, 4, 5, 6, true, 2145, 27));
    v.push_back(ofdm(51, 11, 4, 5, 6, true, 2145, 27));
    return v;
}

std::vector<Row> make2300() {
    std::vector<Row> v;
    v.push_back(fsk(125, 128, 33, 96, 2, 3, 2));
    v.push_back(fsk(229, 64, 17, 48, 2, 3, 2));
    v.push_back(fsk(229, 64, 17, 48, 2, 4, 3));
    v.push_back(fsk(396, 32, 9, 24, 1, 4, 3));
    v.push_back(psk(376, 3, 12, 2, 3, {900, 1500, 2100}, 0.5));
    v.push_back(psk(365, 4, 9, 2, 3, {750, 1250, 1750, 2250}, 0.5));
    v.push_back(psk(355, 6, 6, 2, 3, {700, 1020, 1340, 1660, 1980, 2300}, 2));
    v.push_back(psk(352, 8, 5, 2, 3, {702, 930, 1158, 1386, 1614, 1842, 2070, 2298}, 2));
    v.push_back(psk(349, 10, 4, 2, 3, {555, 765, 975, 1185, 1395, 1605, 1815, 2025, 2235, 2445}, 1));
    v.push_back(ofdm(150, 49, 1, 2, 3, false, 14406, 8));
    v.push_back(ofdm(150, 49, 1, 2, 4, false, 14406, 8));
    v.push_back(ofdm(150, 49, 1, 2, 6, false, 14406, 8));
    v.push_back(ofdm(150, 49, 1, 3, 4, false, 21609, 8));
    v.push_back(ofdm(150, 49, 1, 3, 6, false, 21609, 8));
    v.push_back(ofdm(155, 49, 1, 4, 7, true, 26068, 8));
    v.push_back(ofdm(155, 49, 1, 5, 6, true, 32585, 8));
    v.push_back(ofdm(51, 11, 4, 5, 6, true, 2145, 27));
    return v;
}

std::vector<Row> make2750() {
    std::vector<Row> v;
    v.push_back(fsk(125, 128, 24, 103, 2, 3, 2));
    v.push_back(fsk(229, 64, 12, 51, 2, 3, 2));
    v.push_back(fsk(229, 64, 12, 51, 2, 4, 3));
    v.push_back(fsk(396, 32, 6, 25, 1, 4, 3));
    v.push_back(psk(376, 3, 12, 2, 3, {600, 1500, 2400}, 0.5));
    v.push_back(psk(365, 4, 9, 2, 3, {510, 1170, 1830, 2490}, 0.5));
    v.push_back(psk(355, 6, 6, 2, 3, {450, 870, 1290, 1710, 2130, 2550}, 2));
    v.push_back(psk(352, 8, 5, 2, 3, {380, 700, 1020, 1340, 1660, 1980, 2300, 2620}, 2));
    v.push_back(psk(349, 10, 4, 2, 3, {375, 625, 875, 1125, 1375, 1625, 1875, 2125, 2375, 2625}, 1));
    v.push_back(psk(349, 13, 3, 2, 3, {240, 450, 660, 870, 1080, 1290, 1500, 1710, 1920, 2130, 2340, 2550, 2760}, 1));
    v.push_back(ofdm(150, 59, 1, 2, 3, false, 17346, 3));
    v.push_back(ofdm(150, 59, 1, 2, 4, false, 17346, 3));
    v.push_back(ofdm(150, 59, 1, 2, 6, false, 17346, 3));
    v.push_back(ofdm(150, 59, 1, 3, 4, false, 26019, 3));
    v.push_back(ofdm(150, 59, 1, 3, 6, false, 26019, 3));
    v.push_back(ofdm(155, 59, 1, 4, 7, true, 31388, 3));
    v.push_back(ofdm(155, 59, 1, 5, 6, true, 39235, 3));
    return v;
}

}  // namespace

const std::vector<Row>& rows(int bandwidth) {
    static const std::vector<Row> r500 = make500(), r2300 = make2300(), r2750 = make2750(), none;
    return bandwidth == 500 ? r500 : bandwidth == 2300 ? r2300 : bandwidth == 2750 ? r2750 : none;
}

int ladder(int bandwidth) { return bandwidth == 500 ? 13 : bandwidth == 2300 ? 16 : bandwidth == 2750 ? 17 : 0; }

int puncturePeriod(int r) { return r == 2 ? 1 : r == 3 ? 2 : r == 4 ? 4 : r == 6 ? 8 : r == 7 ? 10 : 1; }

void codeRate(int r, int& num, int& den) {
    switch (r) {
        case 2: num = 1; den = 3; break;
        case 3: num = 1; den = 2; break;
        case 4: num = 2; den = 3; break;
        case 6: num = 4; den = 5; break;
        case 7: num = 5; den = 6; break;
        default: num = 1; den = 3; break;
    }
}

int codedBits(const Row& row) {
    switch (row.kind) {
        case Modulation::Fsk: return (row.symbols - 1 - 24) * row.bps;
        case Modulation::Psk: return row.carriers * (row.symbols - 2 - row.markers) * row.bps;
        default: return row.coded;
    }
}

int infoBits(const Row& row) {
    int num, den;
    codeRate(row.rate, num, den);
    return (codedBits(row) - 12) / den * num;
}

namespace {

// fsk_other(): the hop pattern, the pilots' places and values.
void fskOther(Rnd& rnd, const Row& row, Level& lv) {
    const int bins = row.last - row.first + 1;
    const int choices = row.step > 1 ? bins / row.step + 1 : bins;
    lv.hops.resize(static_cast<std::size_t>(row.symbols - 1));
    for (int i = 0; i < row.symbols - 1; ++i)
        lv.hops[static_cast<std::size_t>(i)] =
            row.first + ((row.step > 1 && i % 2 == 0) ? 1 : 0) + row.step * static_cast<int>(rnd.draw(static_cast<std::uint32_t>(choices)));
    // The pilots' places: 24 even steps over the frame, in single precision.
    const float inc = static_cast<float>((row.symbols - 2) / 24.0);
    float acc = 1.0f;
    lv.pilotAt.clear();
    for (int i = 0; i < 24; ++i) {
        acc = static_cast<float>(acc + inc);
        lv.pilotAt.push_back(static_cast<int>(acc) - 2);
    }
    lv.pilotValue.clear();
    for (int i = 0; i < 24; ++i) lv.pilotValue.push_back(((1 << row.bps) / 8) * static_cast<int>(rnd.draw(8)));
}

// marker_other(): the symbol positions of each carrier that carry no data.
void markerOther(Rnd& rnd, const Row& row, Level& lv) {
    const bool qam = row.kind == Modulation::Ofdm && row.qam;
    const int first = row.kind == Modulation::Ofdm ? row.firstBin : 0;
    lv.markers.assign(static_cast<std::size_t>(row.carriers), std::vector<int>());
    for (int c = 0; c < row.carriers; ++c) {
        std::vector<int>& seen = lv.markers[static_cast<std::size_t>(c)];
        while (static_cast<int>(seen.size()) < row.markers) {
            const int v = qam ? 3 + (first + c) % 2 + 8 * static_cast<int>(rnd.draw(static_cast<std::uint32_t>((row.symbols - 3) / 8)))
                              : 5 + static_cast<int>(rnd.draw(static_cast<std::uint32_t>(row.symbols - 8)));
            if (std::find(seen.begin(), seen.end(), v) == seen.end()) seen.push_back(v);
        }
    }
}

std::mutex gCacheMutex;
std::map<std::pair<std::pair<int, int>, std::uint32_t>, std::shared_ptr<const std::vector<Level> > > gCache;

}  // namespace

std::shared_ptr<const std::vector<Level> > buildLevels(int upto, std::uint32_t tableState, int bandwidth) {
    const std::vector<Row>& all = rows(bandwidth);
    upto = std::max(0, std::min(upto, static_cast<int>(all.size())));
    const std::pair<std::pair<int, int>, std::uint32_t> key(std::make_pair(upto, bandwidth), tableState);
    {
        std::lock_guard<std::mutex> lock(gCacheMutex);
        std::map<std::pair<std::pair<int, int>, std::uint32_t>, std::shared_ptr<const std::vector<Level> > >::const_iterator it = gCache.find(key);
        if (it != gCache.end()) return it->second;
    }
    std::shared_ptr<std::vector<Level> > out(new std::vector<Level>());
    Rnd rnd;
    rnd.at(tableState);
    for (int i = 0; i < upto; ++i) {
        const Row& row = all[static_cast<std::size_t>(i)];
        Level lv;
        lv.number = i + 1;
        lv.bandwidth = bandwidth;
        lv.row = row;
        lv.n = codedBits(row);
        lv.k = infoBits(row);
        lv.frameBytes = lv.k / 8;
        lv.period = puncturePeriod(row.rate);
        lv.channel = rnd.permutation(lv.n);
        lv.turbo = rnd.permutation(lv.k);
        if (row.kind == Modulation::Fsk) fskOther(rnd, row, lv);
        else markerOther(rnd, row, lv);
        out->push_back(lv);
    }
    std::lock_guard<std::mutex> lock(gCacheMutex);
    if (gCache.size() > 32) gCache.clear();  // (a few seeds at most in practice)
    gCache[key] = out;
    return out;
}

std::vector<std::uint8_t> whitening(std::size_t count, std::uint32_t state) {
    Rnd rnd;
    rnd.at(state);
    std::vector<std::uint8_t> out(count);
    for (std::size_t i = 0; i < count; ++i) out[i] = static_cast<std::uint8_t>(rnd.draw(2));
    return out;
}

std::vector<int> seedingNumbers(std::uint32_t state, int limit) {
    std::vector<int> out;
    Rnd rnd;
    for (int n = 0; n < limit; ++n)
        if (rnd.seeded(n).state == state) out.push_back(n);
    return out;
}

// -------------------------------------------------------------- checksum --

std::uint16_t crc16(const std::uint8_t* data, std::size_t n) {
    std::uint32_t crc = 0xFFFF;
    for (std::size_t i = 0; i < n; ++i) {
        crc ^= static_cast<std::uint32_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) & 0xFFFF : (crc << 1) & 0xFFFF;
    }
    return static_cast<std::uint16_t>(crc ^ 0xFFFF);
}

bool crcOk(const std::vector<std::uint8_t>& frame) {
    if (frame.size() < 3) return false;
    const std::size_t n = frame.size() - 2;
    return crc16(&frame[0], n) == ((static_cast<std::uint16_t>(frame[n]) << 8) | frame[n + 1]);
}

std::vector<std::uint8_t> packBits(const std::vector<std::uint8_t>& bits, std::size_t count) {
    count = std::min(count, bits.size());
    std::vector<std::uint8_t> out(count / 8, 0);
    for (std::size_t i = 0; i < out.size() * 8; ++i)
        if (bits[i] & 1) out[i / 8] = static_cast<std::uint8_t>(out[i / 8] | (0x80 >> (i % 8)));
    return out;
}

// ------------------------------------------------------------ turbo code --

namespace {

const double kNeg = -1.0e30;

struct Trellis {
    int next[8][2], parity[8][2];
    Trellis() {
        for (int s = 0; s < 8; ++s) {
            const int r0 = s & 1, r1 = (s >> 1) & 1, r2 = (s >> 2) & 1;
            for (int u = 0; u < 2; ++u) {
                const int fb = u ^ r0 ^ r1;
                parity[s][u] = fb ^ r2 ^ r0;
                next[s][u] = r1 | (r2 << 1) | (fb << 2);
            }
        }
    }
};

const Trellis& trellis() {
    static const Trellis t;
    return t;
}

// Max-log BCJR for one terminated 8-state constituent code: per step, the
// full value of the input bit (and of its parity bit).
void siso(const std::vector<double>& sys, const std::vector<double>& par, const std::vector<double>& prior,
          std::vector<double>& out, std::vector<double>* outParity) {
    const Trellis& tr = trellis();
    const std::size_t steps = sys.size();
    std::vector<double> alpha((steps + 1) * 8, kNeg);
    alpha[0] = 0.0;
    for (std::size_t t = 0; t < steps; ++t) {
        const double one = sys[t] + prior[t];
        const double* a = &alpha[t * 8];
        double* an = &alpha[(t + 1) * 8];
        for (int s = 0; s < 8; ++s) {
            if (a[s] <= kNeg) continue;
            for (int u = 0; u < 2; ++u) {
                const double value = a[s] + u * one + tr.parity[s][u] * par[t];
                const int n = tr.next[s][u];
                if (value > an[n]) an[n] = value;
            }
        }
    }
    double beta[8];
    for (int s = 0; s < 8; ++s) beta[s] = kNeg;
    beta[0] = 0.0;
    out.assign(steps, 0.0);
    if (outParity) outParity->assign(steps, 0.0);
    for (std::size_t tt = steps; tt-- > 0;) {
        const double one = sys[tt] + prior[tt];
        double fresh[8], best[2] = {kNeg, kNeg}, bestParity[2] = {kNeg, kNeg};
        for (int s = 0; s < 8; ++s) fresh[s] = kNeg;
        const double* a = &alpha[tt * 8];
        for (int s = 0; s < 8; ++s)
            for (int u = 0; u < 2; ++u) {
                const int p = tr.parity[s][u];
                const double through = u * one + p * par[tt] + beta[tr.next[s][u]];
                if (through > fresh[s]) fresh[s] = through;
                const double total = a[s] + through;
                if (total > best[u]) best[u] = total;
                if (total > bestParity[p]) bestParity[p] = total;
            }
        for (int s = 0; s < 8; ++s) beta[s] = fresh[s];
        out[tt] = best[1] - best[0];
        if (outParity) (*outParity)[tt] = bestParity[1] - bestParity[0];
    }
}

std::vector<std::uint8_t> decodeImpl(const std::vector<double>& coded, const Level& level, int iterations,
                                     std::vector<double>* belief) {
    const int k = level.k, p = level.period;
    const std::size_t K = static_cast<std::size_t>(k);
    std::vector<double> sys(K + 3, 0.0), par1(K + 3, 0.0), par2(K + 3, 0.0), sys2Tail(3, 0.0);
    std::vector<int> whereSys(K + 3, -1), whereP1(K + 3, -1), whereP2(K + 3, -1);
    std::size_t at = 0;
    const std::size_t n = coded.size();
    for (int t = 0; t < k; ++t) {
        const std::size_t T = static_cast<std::size_t>(t);
        if (at < n) sys[T] = coded[at];
        whereSys[T] = static_cast<int>(at++);
        if (p == 1 || t % p == 0) {
            if (at < n) par1[T] = coded[at];
            whereP1[T] = static_cast<int>(at++);
        }
        if (p == 1 || t % p == p / 2) {
            if (at < n) par2[T] = coded[at];
            whereP2[T] = static_cast<int>(at++);
        }
    }
    for (int j = 0; j < 3; ++j) {
        const std::size_t J = K + static_cast<std::size_t>(j);
        sys[J] = at < n ? coded[at] : 0;
        par1[J] = at + 1 < n ? coded[at + 1] : 0;
        sys2Tail[static_cast<std::size_t>(j)] = at + 2 < n ? coded[at + 2] : 0;
        par2[J] = at + 3 < n ? coded[at + 3] : 0;
        whereSys[J] = static_cast<int>(at);
        whereP1[J] = static_cast<int>(at + 1);
        whereP2[J] = static_cast<int>(at + 3);
        at += 4;
    }
    const std::vector<int>& perm = level.turbo;
    std::vector<double> sys2(K + 3, 0.0);
    for (std::size_t i = 0; i < K; ++i) sys2[i] = sys[static_cast<std::size_t>(perm[i])];
    for (int j = 0; j < 3; ++j) sys2[K + static_cast<std::size_t>(j)] = sys2Tail[static_cast<std::size_t>(j)];
    std::vector<double> extrinsic(K, 0.0), full(K, 0.0), prior(K + 3, 0.0), prior2(K + 3, 0.0), full1, full2,
        handed(K), back(K);
    for (int it = 0; it < iterations; ++it) {
        for (std::size_t i = 0; i < K; ++i) prior[i] = extrinsic[i];
        prior[K] = prior[K + 1] = prior[K + 2] = 0.0;
        siso(sys, par1, prior, full1, 0);
        for (std::size_t i = 0; i < K; ++i) handed[i] = 0.75 * (full1[i] - sys[i] - extrinsic[i]);
        for (std::size_t i = 0; i < K; ++i) prior2[i] = handed[static_cast<std::size_t>(perm[i])];
        prior2[K] = prior2[K + 1] = prior2[K + 2] = 0.0;
        siso(sys2, par2, prior2, full2, 0);
        for (std::size_t i = 0; i < K; ++i) back[i] = 0.75 * (full2[i] - sys2[i] - prior2[i]);
        for (std::size_t i = 0; i < K; ++i) {
            extrinsic[static_cast<std::size_t>(perm[i])] = back[i];
            full[static_cast<std::size_t>(perm[i])] = full2[i];
        }
    }
    std::vector<std::uint8_t> bits(K);
    for (std::size_t i = 0; i < K; ++i) bits[i] = full[i] > 0 ? 1 : 0;
    if (!belief) return bits;
    for (std::size_t i = 0; i < K; ++i) prior[i] = extrinsic[i];
    prior[K] = prior[K + 1] = prior[K + 2] = 0.0;
    std::vector<double> post1, post2, again;
    siso(sys, par1, prior, again, &post1);
    for (std::size_t i = 0; i < K; ++i) handed[i] = 0.75 * (again[i] - sys[i] - extrinsic[i]);
    for (std::size_t i = 0; i < K; ++i) prior2[i] = handed[static_cast<std::size_t>(perm[i])];
    prior2[K] = prior2[K + 1] = prior2[K + 2] = 0.0;
    siso(sys2, par2, prior2, again, &post2);
    belief->assign(coded.size(), 0.0);
    for (std::size_t i = 0; i < K; ++i)
        if (whereSys[i] >= 0 && static_cast<std::size_t>(whereSys[i]) < belief->size()) (*belief)[static_cast<std::size_t>(whereSys[i])] = full[i] - sys[i];
    for (std::size_t i = 0; i < K + 3; ++i) {
        if (whereP1[i] >= 0 && static_cast<std::size_t>(whereP1[i]) < belief->size()) (*belief)[static_cast<std::size_t>(whereP1[i])] = post1[i] - par1[i];
        if (whereP2[i] >= 0 && static_cast<std::size_t>(whereP2[i]) < belief->size()) (*belief)[static_cast<std::size_t>(whereP2[i])] = post2[i] - par2[i];
    }
    return bits;
}

}  // namespace

std::vector<std::uint8_t> turboDecode(const std::vector<double>& coded, const Level& level, int iterations) {
    return decodeImpl(coded, level, iterations, 0);
}

std::vector<std::uint8_t> turboDecode(const std::vector<double>& coded, const Level& level, int iterations,
                                      std::vector<double>& belief) {
    return decodeImpl(coded, level, iterations, &belief);
}

std::vector<std::uint8_t> turboEncode(const std::vector<std::uint8_t>& infoIn, const Level& level) {
    const std::size_t K = static_cast<std::size_t>(level.k);
    std::vector<std::uint8_t> info(K, 0);
    for (std::size_t i = 0; i < K && i < infoIn.size(); ++i) info[i] = infoIn[i] & 1;
    // One constituent encoder, driven back to zero by three tail steps.
    struct Constituent {
        static void run(const std::vector<std::uint8_t>& in, std::vector<std::uint8_t>& s, std::vector<std::uint8_t>& p) {
            int r0 = 0, r1 = 0, r2 = 0;
            s.clear();
            p.clear();
            for (std::size_t i = 0; i < in.size() + 3; ++i) {
                const int u = i < in.size() ? in[i] : (r0 ^ r1);
                const int fb = u ^ r0 ^ r1;
                s.push_back(static_cast<std::uint8_t>(u));
                p.push_back(static_cast<std::uint8_t>(fb ^ r2 ^ r0));
                r0 = r1;
                r1 = r2;
                r2 = fb;
            }
        }
    };
    std::vector<std::uint8_t> permuted(K), s1, p1, s2, p2;
    for (std::size_t i = 0; i < K; ++i) permuted[i] = info[static_cast<std::size_t>(level.turbo[i])];
    Constituent::run(info, s1, p1);
    Constituent::run(permuted, s2, p2);
    std::vector<std::uint8_t> out;
    const int p = level.period;
    for (int t = 0; t < level.k; ++t) {
        const std::size_t T = static_cast<std::size_t>(t);
        out.push_back(s1[T]);
        if (p == 1 || t % p == 0) out.push_back(p1[T]);
        if (p == 1 || t % p == p / 2) out.push_back(p2[T]);
    }
    for (int j = 0; j < 3; ++j) {
        const std::size_t J = K + static_cast<std::size_t>(j);
        out.push_back(s1[J]);
        out.push_back(p1[J]);
        out.push_back(s2[J]);
        out.push_back(p2[J]);
    }
    out.resize(static_cast<std::size_t>(level.n), 0);
    std::vector<std::uint8_t> onAir(static_cast<std::size_t>(level.n));
    for (int i = 0; i < level.n; ++i) onAir[static_cast<std::size_t>(i)] = out[static_cast<std::size_t>(level.channel[static_cast<std::size_t>(i)])];
    return onAir;
}

}  // namespace vara
}  // namespace dec
