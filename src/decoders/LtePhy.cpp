// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/decoders/LtePhy.cpp
//  Layer:  Library libtuiradio-decoders (internal to the LTE decoder)
//
//  See LtePhy.h.  Section numbers in the comments are 3GPP's.
// ============================================================================
#include "LtePhy.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <set>

namespace dec {
namespace lte {

namespace {

const double kPi = 3.14159265358979323846;
const int kGoldSkip = 1600;
const int kConvStates = 64, kConvWraps = 3;
const int kConvPoly[3] = {0133, 0171, 0165};
const int kInterleaverColumns = 32;
const int kTurboStates = 8, kTurboTail = 3;
const float kFar = -1e20f;

const int kConvColumn[32] = {1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31, 0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30};
const int kTurboColumn[32] = {0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30, 1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31};

// TS 36.212 table 5.1.3-3, the sizes system information uses.
const int kQpp[][3] = {{56, 19, 42},   {80, 11, 20},   {96, 11, 24},   {112, 41, 84},  {128, 15, 32},  {144, 17, 108}, {160, 21, 120},
                       {168, 101, 84}, {200, 13, 50},  {232, 85, 58},  {248, 33, 62},  {280, 103, 210}, {304, 37, 76}, {320, 21, 120},
                       {352, 21, 44},  {360, 133, 90}, {400, 151, 40}, {416, 25, 52},  {464, 247, 58}, {480, 89, 180}, {512, 31, 64},
                       {528, 17, 66},  {576, 65, 96},  {608, 37, 76},  {624, 41, 234}, {656, 185, 82}, {704, 155, 44}, {720, 79, 120},
                       {768, 217, 48}, {800, 17, 80},  {864, 17, 48},  {928, 15, 58},  {992, 65, 124}, {1024, 31, 64}, {1088, 171, 204}};
// TS 36.213 table 7.1.7.2.1-1, columns N_PRB = 2 and 3.
const int kTbs2[27] = {32, 56, 72, 104, 120, 144, 176, 224, 256, 296, 328, 376, 440, 488, 552, 600, 632, 696, 776, 840, 904, 1000, 1064, 1128, 1192, 1256, 1480};
const int kTbs3[27] = {56, 88, 144, 176, 208, 224, 256, 328, 392, 456, 504, 584, 680, 744, 840, 904, 968, 1064, 1160, 1288, 1384, 1480, 1608, 1736, 1800, 1864, 2216};

int parity(int v) {
    int p = 0;
    for (; v; v &= v - 1) p ^= 1;
    return p;
}

float maxStar(float a, float b) {
    const float d = std::fabs(a - b), m = std::max(a, b);
    return d > 8 ? m : m + std::log1p(std::exp(-d));
}

struct TurboTrellis {
    int next[kTurboStates][2], parityBit[kTurboStates][2], tail[kTurboStates];
    TurboTrellis() {
        for (int s = 0; s < kTurboStates; ++s) {
            const int d1 = s >> 2 & 1, d2 = s >> 1 & 1, d3 = s & 1;
            tail[s] = d2 ^ d3;
            for (int u = 0; u < 2; ++u) {
                const int f = u ^ d2 ^ d3;
                parityBit[s][u] = f ^ d1 ^ d3;
                next[s][u] = f << 2 | d1 << 1 | d2;
            }
        }
    }
};
const TurboTrellis& trellis() {
    static const TurboTrellis t;
    return t;
}

// One constituent decoder (log-MAP): systematic + a priori, parity, K + 3
// values each, the trellis ends in state 0; out: a posteriori.
void bcjr(const std::vector<float>& sys, const std::vector<float>& par, int k, std::vector<float>& out, std::vector<float>& alpha) {
    const TurboTrellis& t = trellis();
    const int n = k + kTurboTail;
    alpha.assign(static_cast<std::size_t>(kTurboStates) * (n + 1), kFar);
    alpha[0] = 0;
    for (int i = 0; i < n; ++i) {
        const float* a = &alpha[kTurboStates * i];
        float* b = &alpha[kTurboStates * (i + 1)];
        for (int s = 0; s < kTurboStates; ++s)
            for (int u = 0; u < 2; ++u) {
                if (i >= k && u != t.tail[s]) continue;
                const float g = a[s] + 0.5f * ((u ? -sys[i] : sys[i]) + (t.parityBit[s][u] ? -par[i] : par[i]));
                float& to = b[t.next[s][u]];
                to = to <= kFar / 2 ? g : maxStar(to, g);
            }
        const float m = *std::max_element(b, b + kTurboStates);
        for (int s = 0; s < kTurboStates; ++s) b[s] = std::max(kFar, b[s] - m);
    }
    float beta[kTurboStates], c[kTurboStates];
    std::fill(beta, beta + kTurboStates, kFar);
    beta[0] = 0;
    for (int i = n - 1; i >= 0; --i) {
        const float* a = &alpha[kTurboStates * i];
        float z[2] = {kFar, kFar};
        for (int s = 0; s < kTurboStates; ++s) {
            c[s] = kFar;
            for (int u = 0; u < 2; ++u) {
                if (i >= k && u != t.tail[s]) continue;
                const float g = beta[t.next[s][u]] + 0.5f * ((u ? -sys[i] : sys[i]) + (t.parityBit[s][u] ? -par[i] : par[i]));
                c[s] = c[s] <= kFar / 2 ? g : maxStar(c[s], g);
                const float q = g + a[s];
                z[u] = z[u] <= kFar / 2 ? q : maxStar(z[u], q);
            }
        }
        if (i < k) out[i] = z[0] - z[1];
        const float m = *std::max_element(c, c + kTurboStates);
        for (int s = 0; s < kTurboStates; ++s) beta[s] = std::max(kFar, c[s] - m);
    }
}

// The REs reference signals take in a control symbol: with one antenna port
// the grid is laid out as if there were two (6.2.4).
bool controlReference(const CellShape& c, int l, int k) {
    if (l == 0) return k % 3 == c.cell % 3;
    if (l == 1) return c.ports == 4 && k % 3 == c.cell % 3;
    if (l == 3) return c.symbols == 6 && k % 3 == c.cell % 3;
    return false;
}
int quadWidth(const CellShape& c, int l) { return l == 0 || (l == 1 && c.ports == 4) || (l == 3 && c.symbols == 6) ? 6 : 4; }

}  // namespace

// ------------------------------------------------------------ sequences --

void gold(uint32_t init, int n, Bits& c) {
    c.resize(n);
    uint32_t a = 1, b = init;
    for (int i = 0; i < kGoldSkip + n; ++i) {
        if (i >= kGoldSkip) c[i - kGoldSkip] = static_cast<unsigned char>((a ^ b) & 1);
        const uint32_t na = ((a >> 3) ^ a) & 1, nb = ((b >> 3) ^ (b >> 2) ^ (b >> 1) ^ b) & 1;
        a = a >> 1 | na << 30;
        b = b >> 1 | nb << 30;
    }
}

void pss(int id2, std::vector<Cf>& d) {
    static const int kRoot[3] = {25, 29, 34};
    d.resize(kSyncCarriers);
    for (int i = 0; i < kSyncCarriers; ++i) {
        const int n = i < 31 ? i : i + 1;
        const double a = -kPi * kRoot[id2] * n * (n + 1) / 63.0;
        d[i] = Cf(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
    }
}

void sss(int id1, int id2, int half, std::vector<float>& d) {
    int s[31] = {0, 0, 0, 0, 1}, c[31] = {0, 0, 0, 0, 1}, z[31] = {0, 0, 0, 0, 1};
    for (int i = 0; i < 26; ++i) {
        s[i + 5] = (s[i + 2] + s[i]) & 1;
        c[i + 5] = (c[i + 3] + c[i]) & 1;
        z[i + 5] = (z[i + 4] + z[i + 2] + z[i + 1] + z[i]) & 1;
    }
    const int qp = id1 / 30, q = (id1 + qp * (qp + 1) / 2) / 30, mp = id1 + q * (q + 1) / 2;
    const int m0 = mp % 31, m1 = (m0 + mp / 31 + 1) % 31;
    d.resize(kSyncCarriers);
    for (int n = 0; n < 31; ++n) {
        const int c0 = 1 - 2 * c[(n + id2) % 31], c1 = 1 - 2 * c[(n + id2 + 3) % 31];
        const int z0 = 1 - 2 * z[(n + m0 % 8) % 31], z1 = 1 - 2 * z[(n + m1 % 8) % 31];
        const int s0 = 1 - 2 * s[(n + m0) % 31], s1 = 1 - 2 * s[(n + m1) % 31];
        d[2 * n] = static_cast<float>(half == 0 ? s0 * c0 : s1 * c0);
        d[2 * n + 1] = static_cast<float>(half == 0 ? s1 * c1 * z0 : s0 * c1 * z1);
    }
}

void referenceSymbols(int cell, int ns, int l, int prb, bool normalPrefix, std::vector<Cf>& r) {
    Bits c;
    gold(1024u * (7 * (ns + 1) + l + 1) * (2 * cell + 1) + 2 * cell + (normalPrefix ? 1 : 0), 4 * kMaxPrb, c);
    const float a = static_cast<float>(std::sqrt(0.5));
    r.resize(2 * prb);
    for (int m = 0; m < 2 * prb; ++m) {
        const int at = 2 * (m + kMaxPrb - prb);
        r[m] = Cf(c[at] ? -a : a, c[at + 1] ? -a : a);
    }
}

int referenceOffset(int cell, int port, int ns, int l, int symbols) {
    int v;
    if (port < 2) {
        if (l != 0 && l != symbols - 3) return -1;
        v = (l == 0) == (port == 0) ? 0 : 3;
    } else {
        if (l != 1) return -1;
        v = port == 2 ? 3 * (ns % 2) : 3 + 3 * (ns % 2);
    }
    return (v + cell) % 6;
}

// --------------------------------------------------------------- coding --

unsigned crcBits(const Bits& b, std::size_t n, unsigned poly, int width) {
    const unsigned top = 1u << (width - 1), mask = (top << 1) - 1;
    unsigned r = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const bool f = ((r & top) != 0) != (b[i] != 0);
        r = r << 1 & mask;
        if (f) r ^= poly;
    }
    return r;
}

void convEncode(const Bits& b, Bits& d) {
    const int k = static_cast<int>(b.size());
    d.resize(3 * k);
    for (int i = 0; i < k; ++i) {
        int reg = 0;
        for (int q = 0; q < 7; ++q) reg |= b[(i - q + 7 * k) % k] << (6 - q);
        for (int j = 0; j < 3; ++j) d[3 * i + j] = static_cast<unsigned char>(parity(reg & kConvPoly[j]));
    }
}

void convDecode(const std::vector<float>& soft, Bits& b) {
    const int k = static_cast<int>(soft.size() / 3);
    static const std::vector<float> sign = [] {
        std::vector<float> s(3 * 2 * kConvStates);
        for (int r = 0; r < 2 * kConvStates; ++r)
            for (int j = 0; j < 3; ++j) s[3 * r + j] = parity(r & kConvPoly[j]) ? -1.f : 1.f;
        return s;
    }();
    float m[kConvStates] = {0}, n[kConvStates];
    std::vector<unsigned char> from(static_cast<std::size_t>(kConvWraps) * k * kConvStates);
    for (int t = 0; t < kConvWraps * k; ++t) {
        const float* l = &soft[3 * (t % k)];
        for (int s = 0; s < kConvStates; ++s) {
            const int r0 = s << 1, r1 = r0 | 1;
            const float a = m[r0 % kConvStates] + sign[3 * r0] * l[0] + sign[3 * r0 + 1] * l[1] + sign[3 * r0 + 2] * l[2];
            const float c = m[r1 % kConvStates] + sign[3 * r1] * l[0] + sign[3 * r1 + 1] * l[1] + sign[3 * r1 + 2] * l[2];
            n[s] = std::max(a, c);
            from[kConvStates * t + s] = a < c;
        }
        const float top = *std::max_element(n, n + kConvStates);
        for (int s = 0; s < kConvStates; ++s) m[s] = n[s] - top;
    }
    int s = static_cast<int>(std::max_element(m, m + kConvStates) - m);
    b.resize(k);
    for (int t = kConvWraps * k - 1; t >= 0; --t) {
        if (t >= k && t < 2 * k) b[t - k] = static_cast<unsigned char>(s >> 5);
        s = (s << 1 | from[kConvStates * t + s]) % kConvStates;
    }
}

void convCircle(int bits, std::vector<int>& map) {
    const int rows = (bits + kInterleaverColumns - 1) / kInterleaverColumns, nulls = rows * kInterleaverColumns - bits;
    map.clear();
    for (int j = 0; j < 3; ++j)
        for (int c = 0; c < kInterleaverColumns; ++c)
            for (int r = 0; r < rows; ++r) {
                const int i = r * kInterleaverColumns + kConvColumn[c] - nulls;
                if (i >= 0) map.push_back(3 * i + j);
            }
}

bool turboInterleaver(int k, int& f1, int& f2) {
    for (std::size_t i = 0; i < sizeof kQpp / sizeof kQpp[0]; ++i)
        if (kQpp[i][0] == k) {
            f1 = kQpp[i][1];
            f2 = kQpp[i][2];
            return true;
        }
    return false;
}

void turboEncode(const Bits& b, Bits& d) {
    const int k = static_cast<int>(b.size()), w = k + 4;
    int f1 = 0, f2 = 0;
    d.assign(3 * w, 0);
    if (!turboInterleaver(k, f1, f2)) return;
    const TurboTrellis& t = trellis();
    int s1 = 0, s2 = 0;
    for (int i = 0; i < k; ++i) {
        const int p = static_cast<int>((static_cast<long long>(f1) * i + static_cast<long long>(f2) * i % k * i) % k);
        d[i] = b[i];
        d[w + i] = static_cast<unsigned char>(t.parityBit[s1][b[i]]);
        d[2 * w + i] = static_cast<unsigned char>(t.parityBit[s2][b[p]]);
        s1 = t.next[s1][b[i]];
        s2 = t.next[s2][b[p]];
    }
    unsigned char x[2][3], z[2][3];
    int* st[2] = {&s1, &s2};
    for (int e = 0; e < 2; ++e)
        for (int j = 0; j < kTurboTail; ++j) {
            const int u = t.tail[*st[e]];
            x[e][j] = static_cast<unsigned char>(u);
            z[e][j] = static_cast<unsigned char>(t.parityBit[*st[e]][u]);
            *st[e] = t.next[*st[e]][u];
        }
    for (int e = 0; e < 2; ++e) {  // 5.1.3.2.2
        const int at = k + 2 * e;
        d[at] = x[e][0];
        d[w + at] = z[e][0];
        d[2 * w + at] = x[e][1];
        d[at + 1] = z[e][1];
        d[w + at + 1] = x[e][2];
        d[2 * w + at + 1] = z[e][2];
    }
}

bool turboDecode(const std::vector<float>& d, int k, int iterations, Bits& b) {
    int f1 = 0, f2 = 0;
    const int w = k + 4;
    if (!turboInterleaver(k, f1, f2) || d.size() != static_cast<std::size_t>(3 * w)) return false;
    const int n = k + kTurboTail;
    std::vector<int> p(k);
    for (int i = 0; i < k; ++i) p[i] = static_cast<int>((static_cast<long long>(f1) * i + static_cast<long long>(f2) * i % k * i) % k);
    std::vector<float> sys[2], par[2], ext1(k), ext2(k, 0.f), out(n), alpha;
    for (int e = 0; e < 2; ++e) {
        sys[e].resize(n);
        par[e].assign(d.begin() + (e + 1) * w, d.begin() + (e + 1) * w + k);
        par[e].resize(n);
        const int at = k + 2 * e;
        sys[e][k] = d[at];
        par[e][k] = d[w + at];
        sys[e][k + 1] = d[2 * w + at];
        par[e][k + 1] = d[at + 1];
        sys[e][k + 2] = d[w + at + 1];
        par[e][k + 2] = d[2 * w + at + 1];
    }
    b.resize(k);
    for (int it = 0; it < iterations; ++it) {
        for (int i = 0; i < k; ++i) sys[0][i] = d[i] + ext2[i];
        bcjr(sys[0], par[0], k, out, alpha);
        for (int i = 0; i < k; ++i) ext1[i] = out[i] - sys[0][i];
        for (int i = 0; i < k; ++i) sys[1][i] = d[p[i]] + ext1[p[i]];
        bcjr(sys[1], par[1], k, out, alpha);
        bool any = false;
        for (int i = 0; i < k; ++i) {
            ext2[p[i]] = out[i] - sys[1][i];
            b[p[i]] = out[i] < 0;
            any |= out[i] < 0;
        }
        if (any && crcBits(b, b.size(), kCrc24a, 24) == 0) return true;
    }
    return false;
}

void turboCircle(int k, std::vector<int>& map, int& rows) {
    const int w = k + 4;
    rows = (w + kInterleaverColumns - 1) / kInterleaverColumns;
    const int size = rows * kInterleaverColumns, nulls = size - w;
    map.assign(3 * size, -1);
    for (int i = 0; i < size; ++i) {
        const int c = kTurboColumn[i / rows], r = i % rows;
        const int a = r * kInterleaverColumns + c - nulls;
        const int s = (c + kInterleaverColumns * r + 1) % size - nulls;
        if (a >= 0) {
            map[i] = a;
            map[size + 2 * i] = w + a;
        }
        if (s >= 0) map[size + 2 * i + 1] = 2 * w + s;
    }
}

int turboStart(int circle, int rows, int rv) { return rows * (2 * ((circle + 8 * rows - 1) / (8 * rows)) * rv + 2); }

// ------------------------------------------------------------- the grid --

int controlSymbolsFor(int prb, int cfi) { return prb <= 10 ? cfi + 1 : cfi; }

void pcfichRes(const CellShape& c, std::vector<Re>& res) {
    const int sc = 12 * c.prb, first = 6 * (c.cell % (2 * c.prb));
    res.clear();
    for (int i = 0; i < 4; ++i) {
        const int k0 = (first + i * c.prb / 2 * 6) % sc;
        for (int k = k0; k < k0 + 6; ++k)
            if (!controlReference(c, 0, k)) {
                const Re e = {0, static_cast<short>(k)};
                res.push_back(e);
            }
    }
}

void pdcchQuads(const CellShape& c, int cfi, std::vector<Re>& res) {
    const int sc = 12 * c.prb;
    // The quadruplets of each symbol not used by the PCFICH, by first carrier.
    std::vector<std::vector<int> > freeQuads(4);
    std::set<int> pcfich;
    for (int i = 0; i < 4; ++i) pcfich.insert((6 * (c.cell % (2 * c.prb)) + i * c.prb / 2 * 6) % sc);
    for (int l = 0; l < 4; ++l)
        for (int k = 0; k < sc; k += quadWidth(c, l))
            if (l > 0 || !pcfich.count(k)) freeQuads[l].push_back(k);
    // The PHICH's (6.9.3).
    std::set<std::pair<int, int> > taken;
    int units = (c.phichSixths * c.prb + 47) / 48;  // ceil(Ng x prb / 8)
    units *= c.phichUnits;
    for (int m = 0; m < units; ++m)
        for (int i = 0; i < 3; ++i) {
            const int l = c.phichExtended ? i : 0;
            const long long nl = static_cast<long long>(freeQuads[l].size()), n0 = static_cast<long long>(freeQuads[0].size());
            const int at = static_cast<int>((c.cell * nl / n0 + m + i * nl / 3) % nl);
            taken.insert(std::make_pair(l, freeQuads[l][at]));
        }
    std::vector<std::pair<int, int> > quads;  // (carrier, symbol), in frequency then time
    for (int l = 0; l < cfi; ++l)
        for (std::size_t i = 0; i < freeQuads[l].size(); ++i)
            if (!taken.count(std::make_pair(l, freeQuads[l][i]))) quads.push_back(std::make_pair(freeQuads[l][i], l));
    std::sort(quads.begin(), quads.end());
    // Sub-block interleaving of quadruplets and the cell's cyclic shift.
    const int n = static_cast<int>(quads.size()), rows = (n + kInterleaverColumns - 1) / kInterleaverColumns, nulls = rows * kInterleaverColumns - n;
    std::vector<int> w;
    for (int col = 0; col < kInterleaverColumns; ++col)
        for (int r = 0; r < rows; ++r) {
            const int i = r * kInterleaverColumns + kConvColumn[col] - nulls;
            if (i >= 0) w.push_back(i);
        }
    std::vector<int> where(n);  // where logical quadruplet w is sent
    for (int i = 0; i < n; ++i) where[w[(i + c.cell) % n]] = i;
    res.clear();
    for (int q = 0; q < n; ++q) {
        const std::pair<int, int>& at = quads[where[q]];
        for (int k = at.first; k < at.first + quadWidth(c, at.second); ++k)
            if (!controlReference(c, at.second, k)) {
                const Re e = {static_cast<short>(at.second), static_cast<short>(k)};
                res.push_back(e);
            }
    }
}

void pbchRes(const CellShape& c, std::vector<Re>& res) {
    res.clear();
    for (int l = 0; l < 4; ++l)
        for (int k = 0; k < kCenterCarriers; ++k) {
            // (room for the reference signals of four ports, whatever there are)
            const bool reference = l < 2 || (c.symbols == 6 && l == 3);
            if (reference && k % 3 == c.cell % 3) continue;
            const Re e = {static_cast<short>(l), static_cast<short>(k)};
            res.push_back(e);
        }
}

void pdschRes(const CellShape& c, int firstSymbol, const std::vector<int> prbs[2], std::vector<Re>& res) {
    const int middle = 6 * c.prb;
    res.clear();
    for (int sym = firstSymbol; sym < 2 * c.symbols; ++sym) {
        const int slot = sym / c.symbols, l = sym % c.symbols, ns = 10 + slot;
        // subframe 5: PSS and SSS (FDD: the first slot's last two; TDD: SSS last)
        const bool sync = c.tdd ? sym == 2 * c.symbols - 1 : slot == 0 && l >= c.symbols - 2;
        int comb[4];
        for (int p = 0; p < 4; ++p) comb[p] = p < c.ports ? referenceOffset(c.cell, p, ns, l, c.symbols) : -1;
        for (std::size_t i = 0; i < prbs[slot].size(); ++i)
            for (int k = 12 * prbs[slot][i]; k < 12 * prbs[slot][i] + 12; ++k) {
                if (sync && k >= middle - kCenterCarriers / 2 && k < middle + kCenterCarriers / 2) continue;
                bool pilot = false;
                for (int p = 0; p < 4; ++p) pilot |= comb[p] >= 0 && k % 6 == comb[p];
                if (pilot) continue;
                const Re e = {static_cast<short>(sym), static_cast<short>(k)};
                res.push_back(e);
            }
    }
}

int rivBits(int prb) {
    int n = 0;
    while ((1 << n) < prb * (prb + 1) / 2) ++n;
    return n;
}

int dci1aBits(const CellShape& c) {
    static const int kAmbiguous[10] = {12, 14, 16, 20, 24, 26, 32, 40, 44, 56};
    int n = rivBits(c.prb) + (c.tdd ? 18 : 15);
    if (std::find(kAmbiguous, kAmbiguous + 10, n) != kAmbiguous + 10) ++n;
    return n;
}

int broadcastTbs(int mcs, bool three) { return mcs < 0 || mcs > 26 ? 0 : three ? kTbs3[mcs] : kTbs2[mcs]; }

bool allocation(int prb, bool distributed, bool gap2, int riv, std::vector<int> prbs[2]) {
    prbs[0].clear();
    prbs[1].clear();
    int gap = 0, vrbs = prb;
    if (distributed) {  // 6.2.3.2
        gap = prb <= 10 ? (prb + 1) / 2 : prb == 11 ? 4 : prb <= 19 ? 8 : prb <= 26 ? 12 : prb <= 44 ? 18 : prb <= 63 ? 27 : prb <= 79 ? 32 : 48;
        if (gap2) {
            if (prb < 50) return false;
            gap = prb <= 63 ? 9 : 16;
            vrbs = prb / (2 * gap) * 2 * gap;
        } else
            vrbs = 2 * std::min(gap, prb - gap);
    }
    int len = riv / prb + 1, start = riv % prb;
    if (start + len > prb) {
        len = prb - len + 2;
        start = prb - 1 - start;
    }
    if (len < 1 || start < 0 || start + len > vrbs) return false;
    for (int v = start; v < start + len; ++v) {
        if (!distributed) {
            prbs[0].push_back(v);
            prbs[1].push_back(v);
            continue;
        }
        const int size = gap2 ? 2 * gap : vrbs, block = v / size * size, in = v % size;
        const int p = prb <= 10 ? 1 : prb <= 26 ? 2 : prb <= 63 ? 3 : 4;
        const int rows = (size + 4 * p - 1) / (4 * p) * p, nulls = 4 * rows - size;
        const int a = 2 * rows * (in % 2) + in / 2, b = rows * (in % 4) + in / 4;
        int even;
        if (nulls && in >= size - nulls) even = in % 2 ? a - rows : a - rows + nulls / 2;
        else even = nulls && in % 4 >= 2 ? b - nulls / 2 : b;
        const int odd = (even + size / 2) % size;
        const int e[2] = {even, odd};
        for (int s = 0; s < 2; ++s) prbs[s].push_back(block + (e[s] < size / 2 ? e[s] : e[s] + gap - size / 2));
    }
    for (int s = 0; s < 2; ++s) {
        std::sort(prbs[s].begin(), prbs[s].end());
        if (prbs[s].front() < 0 || prbs[s].back() >= prb) return false;
    }
    return true;
}

}  // namespace lte
}  // namespace dec
