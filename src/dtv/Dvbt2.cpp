// Dvbt2.cpp - see Dvbt2.h.  ETSI EN 302 755 (T2-base, SISO).  The tables
// (pilot positions, interleaver permutations, puncturing orders) are in
// Dvbt2Tables, extracted from GNU Radio gr-dtv (GPL-3.0-or-later) by
// tools/dvbt2-tables.py; the code here is written from the standard.

#include "Dvbt2.h"
#include "Dvbt2Tables.h"

#include "dsp/Fft.h"

#include <algorithm>
#include <cmath>
#include <mutex>

namespace dtv {
namespace t2 {

using namespace t2tab;

namespace {

const float kPi = 3.14159265358979f;

int fftIndex(int fft) {
    switch (fft) {
    case 1024: return 0;
    case 2048: return 1;
    case 4096: return 2;
    case 8192: return 3;
    case 16384: return 4;
    case 32768: return 5;
    default: return -1;
    }
}

// C_DATA, N_FC, C_FC (no TR reservation), by FFT size, carrier mode and
// pilot pattern (ETSI EN 302 755 tables 42 and 43).  0: not allowed.
const int kCells[6][2][8][3] = {
    {{{764, 568, 402}, {768, 710, 654}, {798, 710, 490}, {804, 780, 707}, {818, 780, 544}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}},
     {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}}},
    {{{1522, 1136, 804}, {1532, 1420, 1309}, {1596, 1420, 980}, {1602, 1562, 1415}, {1632, 1562, 1088}, {0, 0, 0}, {1646, 1632, 1396}, {0, 0, 0}},
     {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}}},
    {{{3084, 2272, 1609}, {3092, 2840, 2619}, {3228, 2840, 1961}, {3234, 3124, 2831}, {3298, 3124, 2177}, {0, 0, 0}, {3328, 3266, 2792}, {0, 0, 0}},
     {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}}},
    {{{6208, 4544, 3218}, {6214, 5680, 5238}, {6494, 5680, 3922}, {6498, 6248, 5662}, {6634, 6248, 4354}, {0, 0, 0}, {6698, 6532, 5585}, {6698, 0, 0}},
     {{6296, 4608, 3264}, {6298, 5760, 5312}, {6584, 5760, 3978}, {6588, 6336, 5742}, {6728, 6336, 4416}, {0, 0, 0}, {6788, 6624, 5664}, {6788, 0, 0}}},
    {{{12418, 9088, 6437}, {12436, 11360, 10476}, {12988, 11360, 7845}, {13002, 12496, 11324}, {13272, 12496, 8709}, {13288, 13064, 11801}, {13416, 13064, 11170}, {13406, 0, 0}},
     {{12678, 9280, 6573}, {12698, 11600, 10697}, {13262, 11600, 8011}, {13276, 12760, 11563}, {13552, 12760, 8893}, {13568, 13340, 12051}, {13698, 13340, 11406}, {13688, 0, 0}}},
    {{{0, 0, 0}, {24886, 22720, 20952}, {0, 0, 0}, {26022, 24992, 22649}, {0, 0, 0}, {26592, 26128, 23603}, {26836, 0, 0}, {26812, 0, 0}},
     {{0, 0, 0}, {25412, 23200, 21395}, {0, 0, 0}, {26572, 25520, 23127}, {0, 0, 0}, {27152, 26680, 24102}, {27404, 0, 0}, {27376, 0, 0}}},
};
const int kCps[6][2] = {{853, 0}, {1705, 0}, {3409, 0}, {6817, 6913}, {13633, 13921}, {27265, 27841}};
const int kKext[6] = {0, 0, 0, 48, 144, 288};
const int kNp2[6] = {16, 8, 4, 2, 1, 1};
const int kCp2[6] = {558, 1118, 2236, 4472, 8944, 22432};
const int kTr[6] = {10, 18, 36, 72, 144, 288};
const int kDx[8] = {3, 6, 6, 12, 12, 24, 24, 6};
const int kDy[8] = {4, 2, 4, 2, 4, 2, 4, 16};

struct IntList {
    const int* p;
    int n;
};
#define L(a) IntList{a, static_cast<int>(sizeof(a) / sizeof(a[0]))}

// The continual pilots of FFT size i and pattern pp (1..8): the normal-mode
// groups (taken modulo `mod` when not 0) and the extended-mode extras.
void cpGroups(int fi, int pp, std::vector<IntList>& g, std::vector<IntList>& ext, int& mod) {
    static const int none[1] = {0};
    (void)none;
    g.clear();
    ext.clear();
    const int mods[6] = {1632, 1632, 3264, 6528, 13056, 0};
    mod = mods[fi];
    // Groups by size: 1k cp1; 2k cp1-2; 4k cp1-3; 8k cp1-4; 16k cp1-5; 32k cp1-6
    // (those a pattern has).
    const int maxGroup[6] = {1, 2, 3, 4, 5, 6};
    std::vector<IntList> all;  // cp1..cp6 of this pattern (n = 0: none)
    all.resize(6, IntList{nullptr, 0});
    switch (pp) {
    case 1: all[0] = L(pp1_cp1); all[1] = L(pp1_cp2); all[4] = L(pp1_cp5);
        if (fi == 4) ext.push_back(L(pp1_16k));
        break;
    case 2: all[0] = L(pp2_cp1); all[1] = L(pp2_cp2); all[2] = L(pp2_cp3); all[3] = L(pp2_cp4);
        all[4] = L(pp2_cp5); all[5] = L(pp2_cp6);
        if (fi == 3) ext.push_back(L(pp2_8k));
        if (fi == 4) ext.push_back(L(pp2_16k));
        if (fi == 5) ext.push_back(L(pp2_32k));
        break;
    case 3: all[0] = L(pp3_cp1); all[1] = L(pp3_cp2); all[2] = L(pp3_cp3); all[4] = L(pp3_cp5);
        all[5] = L(pp3_cp6);
        if (fi == 3) ext.push_back(L(pp3_8k));
        if (fi == 4) ext.push_back(L(pp3_16k));
        break;
    case 4: all[0] = L(pp4_cp1); all[1] = L(pp4_cp2); all[2] = L(pp4_cp3); all[3] = L(pp4_cp4);
        all[4] = L(pp4_cp5); all[5] = L(pp4_cp6);
        if (fi == 3) ext.push_back(L(pp4_8k));
        if (fi == 4) ext.push_back(L(pp4_16k));
        if (fi == 5) ext.push_back(L(pp4_32k));
        break;
    case 5: all[0] = L(pp5_cp1); all[1] = L(pp5_cp2); all[2] = L(pp5_cp3); all[3] = L(pp5_cp4);
        all[4] = L(pp5_cp5);
        if (fi == 4) ext.push_back(L(pp5_16k));
        break;
    case 6: all[4] = L(pp6_cp5); all[5] = L(pp6_cp6);
        if (fi == 4) ext.push_back(L(pp6_16k));
        if (fi == 5) ext.push_back(L(pp6_32k));
        break;
    case 7: all[0] = L(pp7_cp1); all[1] = L(pp7_cp2); all[2] = L(pp7_cp3); all[3] = L(pp7_cp4);
        all[4] = L(pp7_cp5); all[5] = L(pp7_cp6);
        if (fi == 3) ext.push_back(L(pp7_8k));
        if (fi == 4) ext.push_back(L(pp7_16k));
        if (fi == 5) ext.push_back(L(pp7_32k));
        break;
    case 8: all[3] = L(pp8_cp4); all[4] = L(pp8_cp5); all[5] = L(pp8_cp6);
        if (fi == 3) ext.push_back(L(pp8_8k));
        if (fi == 4) ext.push_back(L(pp8_16k));
        if (fi == 5) ext.push_back(L(pp8_32k));
        break;
    }
    for (int i = 0; i < maxGroup[fi]; ++i)
        if (all[i].n) g.push_back(all[i]);
}

IntList p2PaprMap(int fi) {
    switch (fi) {
    case 0: return L(p2_papr_map_1k);
    case 1: return L(p2_papr_map_2k);
    case 2: return L(p2_papr_map_4k);
    case 3: return L(p2_papr_map_8k);
    case 4: return L(p2_papr_map_16k);
    default: return L(p2_papr_map_32k);
    }
}
IntList trPaprMap(int fi) {
    switch (fi) {
    case 0: return L(tr_papr_map_1k);
    case 1: return L(tr_papr_map_2k);
    case 2: return L(tr_papr_map_4k);
    case 3: return L(tr_papr_map_8k);
    case 4: return L(tr_papr_map_16k);
    default: return L(tr_papr_map_32k);
    }
}

struct Sequences {
    std::vector<std::uint8_t> prbs, pn;
    Sequences() {
        prbs.resize(32768 + 512);
        int sr = 0x7ff;
        for (std::size_t i = 0; i < prbs.size(); ++i) {
            const int b = (sr ^ (sr >> 2)) & 1;
            prbs[i] = static_cast<std::uint8_t>(sr & 1);
            sr >>= 1;
            if (b) sr |= 0x400;
        }
        for (std::size_t i = 0; i < sizeof(pn_sequence_table); ++i)
            for (int k = 7; k >= 0; --k) pn.push_back(static_cast<std::uint8_t>((pn_sequence_table[i] >> k) & 1));
    }
};
const Sequences& seq() {
    static const Sequences s;
    return s;
}

bool usesTr(int papr) { return papr == PaprTr || papr == PaprBoth; }

// MSB-first field writer / reader.
struct BitWriter {
    std::vector<std::uint8_t>& b;
    explicit BitWriter(std::vector<std::uint8_t>& v) : b(v) {}
    void put(std::uint64_t v, int n) {
        for (int i = n - 1; i >= 0; --i) b.push_back(static_cast<std::uint8_t>((v >> i) & 1));
    }
};
struct BitReader {
    const std::uint8_t* b;
    int len, pos = 0;
    bool overrun = false;
    BitReader(const std::uint8_t* p, int n) : b(p), len(n) {}
    std::uint32_t get(int n) {
        std::uint32_t v = 0;
        for (int i = 0; i < n; ++i) {
            v <<= 1;
            if (pos < len) v |= b[pos] & 1;
            else overrun = true;
            ++pos;
        }
        return v;
    }
};

std::uint32_t crc32Bits(const std::uint8_t* bits, int n) {
    std::uint32_t crc = 0xffffffffu;
    for (int i = 0; i < n; ++i) {
        const std::uint32_t top = (crc >> 31) ^ (bits[i] & 1u);
        crc <<= 1;
        if (top) crc ^= 0x04C11DB7u;
    }
    return crc;
}
void appendCrc(std::vector<std::uint8_t>& bits) {
    const std::uint32_t c = crc32Bits(bits.data(), static_cast<int>(bits.size()));
    BitWriter w(bits);
    w.put(c, 32);
}

const float kKnown = 64.0f;  // the LLR of a bit known to be 0 (shortening)

}  // namespace

// ---------------------------------------------------------------- frame

const char* guardName(int g) {
    static const char* n[] = {"1/32", "1/16", "1/8", "1/4", "1/128", "19/128", "19/256"};
    return g >= 0 && g < 7 ? n[g] : "?";
}

int guardSamples(int fft, int g) {
    switch (g) {
    case G1_32: return fft / 32;
    case G1_16: return fft / 16;
    case G1_8: return fft / 8;
    case G1_4: return fft / 4;
    case G1_128: return fft / 128;
    case G19_128: return fft * 19 / 128;
    case G19_256: return fft * 19 / 256;
    default: return 0;
    }
}

bool derive(FrameShape& f) {
    f.valid = false;
    const int fi = fftIndex(f.fft);
    if (fi < 0) { f.why = "FFT size"; return false; }
    if (f.pp < 1 || f.pp > 8) { f.why = "pilot pattern"; return false; }
    if (f.guard < 0 || f.guard > 6) { f.why = "guard interval"; return false; }
    if (f.extended && fi < 3) { f.why = "extended carriers need 8K or more"; return false; }
    const int e = f.extended ? 1 : 0;
    f.cps = kCps[fi][e];
    f.kext = f.extended ? kKext[fi] : 0;
    f.koffset = f.extended ? 0 : kKext[fi];
    f.dx = kDx[f.pp - 1];
    f.dy = kDy[f.pp - 1];
    f.np2 = kNp2[fi];
    f.cp2 = kCp2[fi];
    f.gi = guardSamples(f.fft, f.guard);
    const float spb[8] = {4.f / 3, 4.f / 3, 7.f / 4, 7.f / 4, 7.f / 3, 7.f / 3, 7.f / 3, 7.f / 3};
    f.spBoost = spb[f.pp - 1];
    f.cpBoost = fi < 2 ? 4.f / 3 : fi == 2 ? 4.f * std::sqrt(2.f) / 3 : 8.f / 3;
    f.p2Boost = fi == 5 ? std::sqrt(37.f) / 5 : std::sqrt(31.f) / 5;
    const int* c = kCells[fi][e][f.pp - 1];
    if (c[0] == 0) { f.why = "pilot pattern not allowed with this FFT size"; return false; }
    f.cdata = c[0];
    f.nfc = c[1];
    f.cfc = c[2];
    if (usesTr(f.papr)) {
        f.cdata -= kTr[fi];
        if (f.nfc) f.nfc -= kTr[fi];
        if (f.cfc) f.cfc -= kTr[fi];
    }
    if ((f.guard == G1_128 && f.pp == 7) || (f.guard == G1_32 && f.pp == 4) ||
        (f.guard == G1_16 && f.pp == 2) || (f.guard == G19_256 && f.pp == 2)) {
        f.nfc = 0;
        f.cfc = 0;
    }
    if (f.dataSymbols < (f.hasFc() ? 2 : 1) || f.dataSymbols > 4095) { f.why = "data symbols"; return false; }
    f.why.clear();
    f.valid = true;
    return true;
}

void carrierMap(const FrameShape& f, int l, std::vector<std::uint8_t>& map) {
    map.assign(static_cast<std::size_t>(f.cps), CData);
    const int fi = fftIndex(f.fft);
    if (fi < 0 || !f.valid) return;
    const int last = f.cps - 1;
    if (l < f.np2) {
        const int step = fi == 5 ? 6 : 3;
        for (int k = 0; k < f.cps; k += step) map[k] = CP2Pilot;
        if (f.extended)
            for (int k = 0; k < f.kext; ++k) {
                map[k] = CP2Pilot;
                map[k + f.cps - f.kext] = CP2Pilot;
            }
        const IntList r = p2PaprMap(fi);
        for (int i = 0; i < r.n; ++i) map[r.p[i] + f.kext] = CReserved;
        return;
    }
    if (f.hasFc() && l == f.symbols() - 1) {
        for (int k = 0; k < f.cps; k += f.dx) map[k] = CScattered;
        if ((fi == 0 && (f.pp == 4 || f.pp == 5)) || (fi == 1 && f.pp == 7)) map[f.cps - 2] = CScattered;
        map[0] = CScattered;
        map[last] = CScattered;
        if (usesTr(f.papr)) {
            const IntList r = p2PaprMap(fi);
            for (int i = 0; i < r.n; ++i) map[r.p[i] + f.kext] = CReserved;
        }
        return;
    }
    std::vector<IntList> g, ext;
    int mod = 0;
    cpGroups(fi, f.pp, g, ext, mod);
    const int cpShift = f.cpShiftExt && f.extended ? f.kext : 0;
    for (std::size_t j = 0; j < g.size(); ++j)
        for (int i = 0; i < g[j].n; ++i) {
            const int k = (mod ? g[j].p[i] % mod : g[j].p[i]) + cpShift;
            if (k >= 0 && k < f.cps) map[k] = CContinual;
        }
    if (f.extended)
        for (std::size_t j = 0; j < ext.size(); ++j)
            for (int i = 0; i < ext[j].n; ++i)
                if (ext[j].p[i] < f.cps) map[ext[j].p[i]] = CContinual;
    const int period = f.dx * f.dy, want = f.dx * (l % f.dy);
    for (int k = 0; k < f.cps; ++k) {
        int r = (k - f.kext) % period;
        if (r < 0) r += period;
        if (r == want) map[k] = CScattered;
    }
    map[0] = CScattered;
    map[last] = CScattered;
    if (usesTr(f.papr)) {
        const int shift = f.extended ? f.dx * ((l + f.kext / f.dx) % f.dy) : f.dx * (l % f.dy);
        const IntList r = trPaprMap(fi);
        for (int i = 0; i < r.n; ++i)
            if (r.p[i] + shift < f.cps) map[r.p[i] + shift] = CReserved;
    }
}

int prbsBit(int k) {
    const Sequences& s = seq();
    return k >= 0 && k < static_cast<int>(s.prbs.size()) ? s.prbs[k] : 0;
}
int pnChip(int l) {
    const Sequences& s = seq();
    return l >= 0 && l < static_cast<int>(s.pn.size()) ? s.pn[l] : 0;
}

float pilotValue(const FrameShape& f, int l, int k, std::uint8_t kind) {
    float a;
    switch (kind) {
    case CScattered: a = f.spBoost; break;
    case CContinual: a = f.cpBoost; break;
    case CP2Pilot: a = f.p2Boost; break;
    default: return 0.f;
    }
    return (prbsBit(k + f.koffset) ^ pnChip(l)) ? -a : a;
}

// ---------------------------------------------------------------- P1

int P1Info::fft() const {
    static const int f[8] = {2048, 8192, 4096, 1024, 16384, 32768, 8192, 32768};
    return f[(s2 >> 1) & 7];
}

void p1Bits(int s1, int s2, std::vector<int>& bits) {
    bits.clear();
    s1 &= 7;
    s2 &= 15;
    for (int i = 0; i < 8; ++i)
        for (int j = 7; j >= 0; --j) bits.push_back((p1_s1_modulation_patterns[s1][i] >> j) & 1);
    for (int i = 0; i < 32; ++i)
        for (int j = 7; j >= 0; --j) bits.push_back((p1_s2_modulation_patterns[s2][i] >> j) & 1);
    for (int i = 0; i < 8; ++i)
        for (int j = 7; j >= 0; --j) bits.push_back((p1_s1_modulation_patterns[s1][i] >> j) & 1);
}

const std::vector<int>& p1Carriers() {
    static const std::vector<int> c = [] {
        std::vector<int> v(384);
        for (int i = 0; i < 384; ++i) v[i] = p1_active_carriers[i] + 86 - 512;
        return v;
    }();
    return c;
}

void p1Chips(int s1, int s2, std::vector<int>& chips) {
    std::vector<int> bits;
    p1Bits(s1, s2, bits);
    chips.resize(384);
    int d = 1, sr = 0x4e46;
    for (int i = 0; i < 384; ++i) {
        if (bits[i]) d = -d;
        const int b = (sr ^ (sr >> 1)) & 1;
        sr >>= 1;
        if (b) sr |= 0x4000;
        chips[i] = b ? -d : d;
    }
}

void p1Symbol(int s1, int s2, std::vector<Cf>& out) {
    std::vector<int> chips;
    p1Chips(s1, s2, chips);
    const std::vector<int>& car = p1Carriers();
    std::vector<Cf> a(1024, Cf(0, 0));
    for (int i = 0; i < 384; ++i) a[(car[i] + 1024) & 1023] = Cf(static_cast<float>(chips[i]), 0);
    // Inverse transform by conjugation around the forward one.
    for (std::size_t i = 0; i < a.size(); ++i) a[i] = std::conj(a[i]);
    dsp::detail::Fft fft(1024);
    fft.forward(&a[0]);
    const float s = 1.f / std::sqrt(384.f);
    for (std::size_t i = 0; i < a.size(); ++i) a[i] = std::conj(a[i]) * s;
    out.resize(2048);
    for (int n = 0; n < 1024; ++n) {
        const float ph = 2 * kPi * n / 1024;
        const Cf sh = a[n] * Cf(std::cos(ph), std::sin(ph));
        if (n < 542) out[n] = sh;
        else out[1024 + n] = sh;
        out[542 + n] = a[n];
    }
}

// ---------------------------------------------------------------- interleavers

void freqPermutation(int fft, int cells, bool odd, std::vector<int>& h) {
    h.clear();
    const int fi = fftIndex(fft);
    if (fi < 0 || cells <= 0) return;
    static const int taps[6][6] = {{0, 4}, {0, 3}, {0, 2}, {0, 1, 4, 6}, {0, 1, 4, 5, 9, 11}, {0, 1, 2, 12}};
    static const int ntaps[6] = {2, 2, 2, 4, 6, 4};
    const int* perm;
    switch (fi) {
    case 0: perm = odd ? fi_bitperm1kodd : fi_bitperm1keven; break;
    case 1: perm = odd ? fi_bitperm2kodd : fi_bitperm2keven; break;
    case 2: perm = odd ? fi_bitperm4kodd : fi_bitperm4keven; break;
    case 3: perm = odd ? fi_bitperm8kodd : fi_bitperm8keven; break;
    case 4: perm = odd ? fi_bitperm16kodd : fi_bitperm16keven; break;
    default: perm = fi_bitperm32k; break;
    }
    const int deg = 9 + fi, mask = (1 << deg) - 1, states = 1 << (deg + 1);
    std::vector<int> hp;
    hp.reserve(static_cast<std::size_t>(cells));
    int lfsr = 0;
    for (int i = 0; i < states; ++i) {
        if (i < 2) lfsr = 0;
        else if (i == 2) lfsr = 1;
        else {
            int r = 0;
            for (int k = 0; k < ntaps[fi]; ++k) r ^= (lfsr >> taps[fi][k]) & 1;
            lfsr &= mask;
            lfsr >>= 1;
            lfsr |= r << (deg - 1);
        }
        int v = 0;
        for (int n = 0; n < deg; ++n) v |= ((lfsr >> n) & 1) << perm[n];
        v += (i % 2) * (states / 2);
        if (v < cells) hp.push_back(v);
    }
    if (fi == 5 && !odd) {  // 32K: the even symbols use the inverse
        h.assign(hp.size(), 0);
        for (std::size_t j = 0; j < hp.size(); ++j) h[static_cast<std::size_t>(hp[j])] = static_cast<int>(j);
    } else {
        h.swap(hp);
    }
}

int bitsPerCell(int mod) {
    switch (mod) {
    case Qpsk: return 2;
    case Qam16: return 4;
    case Qam64: return 6;
    case Qam256: return 8;
    default: return 0;
    }
}

const char* modName(int mod) {
    static const char* n[] = {"QPSK", "16QAM", "64QAM", "256QAM"};
    return mod >= 0 && mod < 4 ? n[mod] : "?";
}

namespace {
void cellLfsr(FecSize size, int mod, int& cells, int& deg, int& ntap, const int*& taps) {
    static const int t11[2] = {0, 3}, t12[2] = {0, 2}, t13[4] = {0, 1, 4, 6}, t14[6] = {0, 1, 4, 5, 9, 11},
                     t15[4] = {0, 1, 2, 12};
    const int n = size == FecSize::Normal ? 64800 : 16200;
    cells = n / std::max(1, bitsPerCell(mod));
    int d;
    if (size == FecSize::Normal) d = mod == Qpsk ? 15 : mod == Qam256 ? 13 : 14;
    else d = mod == Qpsk ? 13 : mod == Qam256 ? 11 : 12;
    deg = d;
    switch (d) {
    case 11: taps = t11; ntap = 2; break;
    case 12: taps = t12; ntap = 2; break;
    case 13: taps = t13; ntap = 4; break;
    case 14: taps = t14; ntap = 6; break;
    default: taps = t15; ntap = 4; break;
    }
}
}  // namespace

void cellPermutation(FecSize size, int mod, std::vector<int>& l0) {
    int cells, deg, ntap;
    const int* taps;
    cellLfsr(size, mod, cells, deg, ntap, taps);
    l0.clear();
    l0.reserve(static_cast<std::size_t>(cells));
    const int mask = (1 << (deg - 1)) - 1, states = 1 << deg;
    int lfsr = 0;
    for (int i = 0; i < states; ++i) {
        if (i < 2) lfsr = 0;
        else if (i == 2) lfsr = 1;
        else {
            int r = 0;
            for (int k = 0; k < ntap; ++k) r ^= (lfsr >> taps[k]) & 1;
            lfsr &= mask;
            lfsr >>= 1;
            lfsr |= r << (deg - 2);
        }
        lfsr |= (i % 2) << (deg - 1);
        if (lfsr < cells) l0.push_back(lfsr);
    }
}

int cellShift(FecSize size, int mod, int r) {
    int cells, deg, ntap;
    const int* taps;
    cellLfsr(size, mod, cells, deg, ntap, taps);
    int n = 0, shift = 0;
    for (int b = 0; b <= r; ++b) {
        shift = cells;
        while (shift >= cells) {
            int t = n;
            shift = 0;
            for (int p = 0; p < deg; ++p) {
                shift |= t & 1;
                shift <<= 1;
                t >>= 1;
            }
            ++n;
        }
    }
    return shift;
}

void bitPermutation(FecSize size, CodeRate rate, int mod, std::vector<int>& perm) {
    const FecParams fp = fecParams(size, rate);
    perm.clear();
    if (!fp.valid) return;
    const int n = fp.nldpc, k = fp.kldpc, q = (n - k) / 360;
    // Parity interleaving: u[k + 360 t + s] = lambda[k + q s + t].
    std::vector<int> u(static_cast<std::size_t>(n));
    for (int i = 0; i < k; ++i) u[i] = i;
    for (int t = 0; t < q; ++t)
        for (int s = 0; s < 360; ++s) u[k + 360 * t + s] = k + q * s + t;
    perm.resize(static_cast<std::size_t>(n));
    const bool shortFrame = size == FecSize::Short;
    if (mod == Qpsk) {
        if (rate == CodeRate::R1_3 || rate == CodeRate::R2_5) perm = u;
        else
            for (int i = 0; i < n; ++i) perm[i] = i;
        return;
    }
    const int eta = bitsPerCell(mod);
    const int* twist;
    const int* mux;
    int cols;
    switch (mod) {
    case Qam16:
        twist = shortFrame ? bil_twist16s : bil_twist16n;
        mux = (!shortFrame && rate == CodeRate::R3_5) ? bil_mux16_35
              : (shortFrame && rate == CodeRate::R1_3) ? bil_mux16_13
              : (shortFrame && rate == CodeRate::R2_5) ? bil_mux16_25 : bil_mux16;
        cols = 8;
        break;
    case Qam64:
        twist = shortFrame ? bil_twist64s : bil_twist64n;
        mux = (!shortFrame && rate == CodeRate::R3_5) ? bil_mux64_35
              : (shortFrame && rate == CodeRate::R1_3) ? bil_mux64_13
              : (shortFrame && rate == CodeRate::R2_5) ? bil_mux64_25 : bil_mux64;
        cols = 12;
        break;
    default:
        if (!shortFrame) {
            twist = bil_twist256n;
            mux = rate == CodeRate::R3_5 ? bil_mux256_35 : rate == CodeRate::R2_3 ? bil_mux256_23 : bil_mux256;
            cols = 16;
        } else {
            twist = bil_twist256s;
            mux = rate == CodeRate::R1_3 ? bil_mux256s_13 : rate == CodeRate::R2_5 ? bil_mux256s_25 : bil_mux256s;
            cols = 8;
        }
        break;
    }
    const int rows = n / cols;
    std::vector<int> v(static_cast<std::size_t>(n));
    int idx = 0;
    for (int c = 0; c < cols; ++c) {
        int off = twist[c];
        for (int r = 0; r < rows; ++r) {
            v[off + rows * c] = u[idx++];
            if (++off == rows) off = 0;
        }
    }
    std::vector<int> look(static_cast<std::size_t>(n));
    idx = 0;
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c) look[idx++] = v[rows * c + r];
    const int word = cols;  // 2 cells (or one 256QAM short cell)
    (void)eta;
    for (int d = 0; d < n / word; ++d)
        for (int e = 0; e < word; ++e) perm[d * word + mux[e]] = look[d * word + e];
}

void constellation(int mod, bool rotated, std::vector<Cf>& points) {
    const int eta = bitsPerCell(mod);
    points.clear();
    if (!eta) return;
    static const float l2[2] = {1, -1};
    static const float l4[4] = {3, 1, -3, -1};
    static const float l8[8] = {7, 5, 1, 3, -7, -5, -1, -3};
    static const float l16[16] = {15, 13, 9, 11, 1, 3, 7, 5, -15, -13, -9, -11, -1, -3, -7, -5};
    const float* lut = mod == Qpsk ? l2 : mod == Qam16 ? l4 : mod == Qam64 ? l8 : l16;
    const float norm = mod == Qpsk ? std::sqrt(2.f) : mod == Qam16 ? std::sqrt(10.f) : mod == Qam64 ? std::sqrt(42.f) : std::sqrt(170.f);
    const int half = eta / 2;
    const float a = rotated ? rotationAngle(mod) : 0.f;
    const Cf rot(std::cos(a), std::sin(a));
    points.resize(static_cast<std::size_t>(1) << eta);
    for (int i = 0; i < (1 << eta); ++i) {
        int re = 0, im = 0;
        for (int b = 0; b < half; ++b) {
            re = (re << 1) | ((i >> (eta - 1 - 2 * b)) & 1);
            im = (im << 1) | ((i >> (eta - 2 - 2 * b)) & 1);
        }
        points[i] = Cf(lut[re] / norm, lut[im] / norm) * rot;
    }
}

float rotationAngle(int mod) {
    const float deg = mod == Qpsk ? 29.f : mod == Qam16 ? 16.8f : mod == Qam64 ? 8.6f : 3.576334375f;
    return deg * kPi / 180.f;
}

// ---------------------------------------------------------------- L1 fields

void l1PreBits(const L1Pre& p, std::vector<std::uint8_t>& bits) {
    bits.clear();
    BitWriter w(bits);
    w.put(p.type, 8);
    w.put(p.bwtExt, 1);
    w.put(p.s1, 3);
    w.put(p.s2, 4);
    w.put(p.repetition, 1);
    w.put(p.guard, 3);
    w.put(p.papr, 4);
    w.put(p.l1Mod, 4);
    w.put(p.l1Cod, 2);
    w.put(p.l1FecType, 2);
    w.put(p.l1PostSize, 18);
    w.put(p.l1PostInfoSize, 18);
    w.put(p.pilotPattern, 4);
    w.put(p.txId, 8);
    w.put(p.cellId, 16);
    w.put(p.networkId, 16);
    w.put(p.t2SystemId, 16);
    w.put(p.numT2Frames, 8);
    w.put(p.numDataSymbols, 12);
    w.put(p.regen, 3);
    w.put(p.postExtension, 1);
    w.put(p.numRf, 3);
    w.put(p.currentRf, 3);
    w.put(p.t2Version, 4);
    w.put(p.postScrambled, 1);
    w.put(p.baseLite, 1);
    w.put(0, 4);
    appendCrc(bits);
}

bool parseL1Pre(const std::uint8_t* bits, L1Pre& p) {
    BitReader r(bits, 200);
    p.type = r.get(8);
    p.bwtExt = r.get(1) != 0;
    p.s1 = r.get(3);
    p.s2 = r.get(4);
    p.repetition = r.get(1) != 0;
    p.guard = r.get(3);
    p.papr = r.get(4);
    p.l1Mod = r.get(4);
    p.l1Cod = r.get(2);
    p.l1FecType = r.get(2);
    p.l1PostSize = r.get(18);
    p.l1PostInfoSize = r.get(18);
    p.pilotPattern = r.get(4);
    p.txId = r.get(8);
    p.cellId = r.get(16);
    p.networkId = r.get(16);
    p.t2SystemId = r.get(16);
    p.numT2Frames = r.get(8);
    p.numDataSymbols = r.get(12);
    p.regen = r.get(3);
    p.postExtension = r.get(1) != 0;
    p.numRf = r.get(3);
    p.currentRf = r.get(3);
    p.t2Version = r.get(4);
    p.postScrambled = r.get(1) != 0;
    p.baseLite = r.get(1) != 0;
    r.get(4);
    const std::uint32_t crc = r.get(32);
    return crc == crc32Bits(bits, 168);
}

void l1PostBits(const L1Post& p, int numRf, bool fef, std::vector<std::uint8_t>& bits) {
    bits.clear();
    BitWriter w(bits);
    w.put(p.subSlicesPerFrame, 15);
    w.put(p.plps.size(), 8);
    w.put(p.numAux, 4);
    w.put(0, 8);
    for (int i = 0; i < numRf; ++i) {
        const bool have = i < static_cast<int>(p.rf.size());
        w.put(have ? p.rf[i].first : i, 3);
        w.put(have ? p.rf[i].second : 0, 32);
    }
    if (fef) {
        w.put(p.fefType, 4);
        w.put(p.fefLength & 0x3fffff, 22);
        w.put(p.fefInterval, 8);
    }
    for (std::size_t i = 0; i < p.plps.size(); ++i) {
        const PlpInfo& q = p.plps[i];
        w.put(q.id, 8);
        w.put(q.type, 3);
        w.put(q.payload, 5);
        w.put(q.ffFlag, 1);
        w.put(q.firstRf, 3);
        w.put(q.firstFrame, 8);
        w.put(q.groupId, 8);
        w.put(q.cod, 3);
        w.put(q.mod, 3);
        w.put(q.rotation, 1);
        w.put(q.fecType, 2);
        w.put(q.numBlocksMax, 10);
        w.put(q.frameInterval, 8);
        w.put(q.tiLength, 8);
        w.put(q.tiType, 1);
        w.put(q.inBandA, 1);
        w.put(q.inBandB, 1);
        w.put(0, 11);
        w.put(q.plpMode, 2);
        w.put(q.staticFlag, 1);
        w.put(q.staticPadding, 1);
    }
    w.put(0, 2);   // FEF_LENGTH_MSB
    w.put(0, 30);  // RESERVED_2
    for (int i = 0; i < p.numAux; ++i) w.put(0, 32);
    // dynamic
    w.put(p.frameIdx, 8);
    w.put(p.subSliceInterval, 22);
    w.put(p.type2Start, 22);
    w.put(p.changeCounter, 8);
    w.put(0, 3);
    w.put(0, 8);
    for (std::size_t i = 0; i < p.plps.size(); ++i) {
        w.put(p.plps[i].id, 8);
        w.put(p.plps[i].start, 22);
        w.put(p.plps[i].numBlocks, 10);
        w.put(0, 8);
    }
    w.put(0, 8);
    for (int i = 0; i < p.numAux; ++i) w.put(0, 48);
    appendCrc(bits);
}

bool parseL1Post(const std::uint8_t* bits, int len, int numRf, bool fef, L1Post& p) {
    if (len < 64 + 32) return false;
    const std::uint32_t crc = crc32Bits(bits, len - 32);
    BitReader c(bits + len - 32, 32);
    if (c.get(32) != crc) return false;
    BitReader r(bits, len - 32);
    p = L1Post();
    p.subSlicesPerFrame = r.get(15);
    p.numPlp = r.get(8);
    p.numAux = r.get(4);
    r.get(8);
    for (int i = 0; i < numRf; ++i) {
        const int idx = r.get(3);
        const std::uint32_t f = r.get(32);
        p.rf.push_back(std::make_pair(idx, f));
    }
    if (fef) {
        p.fefType = r.get(4);
        p.fefLength = r.get(22);
        p.fefInterval = r.get(8);
    }
    for (int i = 0; i < p.numPlp && !r.overrun; ++i) {
        PlpInfo q;
        q.id = r.get(8);
        q.type = r.get(3);
        q.payload = r.get(5);
        q.ffFlag = r.get(1) != 0;
        q.firstRf = r.get(3);
        q.firstFrame = r.get(8);
        q.groupId = r.get(8);
        q.cod = r.get(3);
        q.mod = r.get(3);
        q.rotation = r.get(1) != 0;
        q.fecType = r.get(2);
        q.numBlocksMax = r.get(10);
        q.frameInterval = r.get(8);
        q.tiLength = r.get(8);
        q.tiType = r.get(1) != 0;
        q.inBandA = r.get(1) != 0;
        q.inBandB = r.get(1) != 0;
        r.get(11);
        q.plpMode = r.get(2);
        q.staticFlag = r.get(1) != 0;
        q.staticPadding = r.get(1) != 0;
        p.plps.push_back(q);
    }
    const int fefMsb = r.get(2);
    p.fefLength |= fefMsb << 22;
    r.get(30);
    for (int i = 0; i < p.numAux; ++i) r.get(32);
    p.frameIdx = r.get(8);
    p.subSliceInterval = r.get(22);
    p.type2Start = r.get(22);
    p.changeCounter = r.get(8);
    r.get(3);
    r.get(8);
    for (int i = 0; i < p.numPlp && !r.overrun; ++i) {
        const int id = r.get(8);
        const int start = r.get(22);
        const int blocks = r.get(10);
        r.get(8);
        for (std::size_t j = 0; j < p.plps.size(); ++j)
            if (p.plps[j].id == id) {
                p.plps[j].start = start;
                p.plps[j].numBlocks = blocks;
            }
    }
    return !r.overrun;
}

void l1Scramble(std::vector<std::uint8_t>& bits) {
    int sr = 0x4A80;
    for (std::size_t i = 0; i < bits.size(); ++i) {
        const int b = (sr ^ (sr >> 1)) & 1;
        bits[i] ^= static_cast<std::uint8_t>(b);
        sr >>= 1;
        if (b) sr |= 0x4000;
    }
}

// ---------------------------------------------------------------- L1 coding

namespace {

const int kKbchPre = 3072, kNbchPre = 3240, kPreInfo = 200;
const int kKbchPost = 7032, kNbchPost = 7200;

bool prePunctured(int p) {  // parity index p (0 .. 12959)
    static const std::vector<std::uint8_t> m = [] {
        std::vector<std::uint8_t> v(12960, 0);
        for (int c = 0; c < 32; ++c) {
            const int g = l1_pre_puncture[c], cnt = c < 31 ? 360 : 328;
            for (int c2 = 0; c2 < cnt; ++c2) v[c2 * 36 + g] = 1;
        }
        return v;
    }();
    return m[p] != 0;
}

int etaOf(int l1Mod) { return l1Mod == 0 ? 1 : l1Mod == 1 ? 2 : l1Mod == 2 ? 4 : l1Mod == 3 ? 6 : 0; }

struct PostLayout {
    int ksig = 0, npost = 0, npunc = 0;
    std::vector<std::uint8_t> pad;   // 7032: 1 = padding (known 0)
    std::vector<std::uint8_t> punc;  // 9000: 1 = punctured
    bool ok = false;
};

PostLayout postLayout(int ksig, int l1Mod, int np2) {
    PostLayout L;
    const int eta = etaOf(l1Mod);
    if (eta == 0 || ksig <= 0 || ksig > kKbchPost || np2 <= 0) return L;
    L.ksig = ksig;
    const int nPuncTemp = 6 * (kKbchPost - ksig) / 5;
    const int nPostTemp = ksig + 168 + 9000 - nPuncTemp;
    if (np2 == 1) L.npost = (nPostTemp + 2 * eta - 1) / (2 * eta) * 2 * eta;
    else L.npost = (nPostTemp + eta * np2 - 1) / (eta * np2) * eta * np2;
    L.npunc = nPuncTemp - (L.npost - nPostTemp);
    if (L.npunc < 0 || L.npunc > 9000) return L;
    const int* padding = l1Mod == 2 ? l1_post_padding_16qam : l1Mod == 3 ? l1_post_padding_64qam : l1_post_padding_bqpsk;
    const int* puncture = l1Mod == 2 ? l1_post_puncture_16qam : l1Mod == 3 ? l1_post_puncture_64qam : l1_post_puncture_bqpsk;
    L.pad.assign(kKbchPost, 0);
    int m, last;
    if (ksig <= 360) {
        m = 19;
        last = 360 - ksig;
    } else {
        m = (kKbchPost - ksig) / 360;
        last = kKbchPost - ksig - 360 * m;
    }
    for (int n = 0; n < m; ++n) {
        const int g = padding[n], cnt = g == 19 ? 192 : 360;
        for (int w = 0; w < cnt; ++w) L.pad[g * 360 + w] = 1;
    }
    if (m < 20) {
        const int g = padding[m];
        const int start = g * 360 + (g == 19 ? 192 : 360) - last;
        for (int w = 0; w < last; ++w)
            if (start + w >= 0 && start + w < kKbchPost) L.pad[start + w] = 1;
    }
    L.punc.assign(9000, 0);
    const int full = L.npunc / 360;
    for (int c = 0; c < full; ++c)
        for (int c2 = 0; c2 < 360; ++c2) L.punc[c2 * 25 + puncture[c]] = 1;
    if (full < 25)
        for (int c2 = 0; c2 < L.npunc - full * 360; ++c2) L.punc[c2 * 25 + puncture[full]] = 1;
    L.ok = true;
    return L;
}

const int* l1Mux(int l1Mod) { return l1Mod == 2 ? l1_mux16 : l1_mux64; }

// The cell-order position of stream bit s for 16/64QAM L1-post (the
// column interleaver then the demux); identity for BPSK / QPSK.
void postBitOrder(int l1Mod, int npost, std::vector<int>& cellPos) {
    cellPos.resize(static_cast<std::size_t>(npost));
    for (int i = 0; i < npost; ++i) cellPos[i] = i;
    if (l1Mod != 2 && l1Mod != 3) return;
    const int cols = l1Mod == 2 ? 8 : 12, rows = npost / cols;
    // t[k * cols + w] = stream[rows * w + k]; cell bit (d * cols + e) = t[d * cols + mux[e]].
    std::vector<int> tOf(static_cast<std::size_t>(npost));  // stream index of t[i]
    for (int k = 0; k < rows; ++k)
        for (int w = 0; w < cols; ++w) tOf[k * cols + w] = rows * w + k;
    const int* mux = l1Mux(l1Mod);
    for (int d = 0; d < npost / cols; ++d)
        for (int e = 0; e < cols; ++e) cellPos[tOf[d * cols + mux[e]]] = d * cols + e;
}

void mapBits(const std::vector<std::uint8_t>& cb, int l1Mod, std::vector<Cf>& cells) {
    const int eta = etaOf(l1Mod);
    cells.clear();
    if (l1Mod == 0) {
        for (std::size_t i = 0; i < cb.size(); ++i) cells.push_back(Cf(cb[i] ? -1.f : 1.f, 0));
        return;
    }
    std::vector<Cf> pts;
    constellation(l1Mod == 1 ? Qpsk : l1Mod == 2 ? Qam16 : Qam64, false, pts);
    for (std::size_t c = 0; c + eta <= cb.size(); c += eta) {
        int v = 0;
        for (int i = 0; i < eta; ++i) v = (v << 1) | cb[c + i];
        cells.push_back(pts[v]);
    }
}

}  // namespace

void encodeL1Pre(const std::vector<std::uint8_t>& bits, std::vector<Cf>& cells) {
    std::vector<std::uint8_t> info(kKbchPre, 0), bch(kNbchPre), cw(16200);
    for (int i = 0; i < kPreInfo && i < static_cast<int>(bits.size()); ++i) info[i] = bits[i] & 1;
    bchCode(FecSize::Short, CodeRate::R1_4).encode(info.data(), bch.data());
    ldpcCode(FecSize::Short, CodeRate::R1_4).encode(bch.data(), cw.data());
    std::vector<std::uint8_t> out;
    for (int i = 0; i < kPreInfo; ++i) out.push_back(cw[i]);
    for (int i = kKbchPre; i < kNbchPre; ++i) out.push_back(cw[i]);
    for (int p = 0; p < 12960; ++p)
        if (!prePunctured(p)) out.push_back(cw[kNbchPre + p]);
    mapBits(out, 0, cells);
}

bool decodeL1Pre(const float* llr, std::vector<std::uint8_t>& bits) {
    std::vector<float> l(16200, 0.f);
    int s = 0;
    for (int i = 0; i < kPreInfo; ++i) l[i] = llr[s++];
    for (int i = kPreInfo; i < kKbchPre; ++i) l[i] = kKnown;
    for (int i = kKbchPre; i < kNbchPre; ++i) l[i] = llr[s++];
    for (int p = 0; p < 12960; ++p)
        if (!prePunctured(p)) l[kNbchPre + p] = llr[s++];
    std::vector<std::uint8_t> hard(16200);
    LdpcCode::Work w;
    const int it = ldpcCode(FecSize::Short, CodeRate::R1_4).decode(l.data(), hard.data(), 60, w);
    for (int i = kPreInfo; i < kKbchPre; ++i) hard[i] = 0;
    const int corr = bchCode(FecSize::Short, CodeRate::R1_4).decode(hard.data());
    bits.assign(hard.begin(), hard.begin() + kPreInfo);
    return it > 0 || corr >= 0;
}

int l1PostCells(int ksig, int l1Mod, int np2) {
    const PostLayout L = postLayout(ksig, l1Mod, np2);
    return L.ok ? L.npost / etaOf(l1Mod) : 0;
}

void encodeL1Post(const std::vector<std::uint8_t>& bits, int l1Mod, int np2, std::vector<Cf>& cells) {
    cells.clear();
    const PostLayout L = postLayout(static_cast<int>(bits.size()), l1Mod, np2);
    if (!L.ok) return;
    std::vector<std::uint8_t> info(kKbchPost, 0), bch(kNbchPost), cw(16200);
    int s = 0;
    for (int i = 0; i < kKbchPost; ++i)
        if (!L.pad[i]) info[i] = bits[s++] & 1;
    bchCode(FecSize::Short, CodeRate::R1_2).encode(info.data(), bch.data());
    ldpcCode(FecSize::Short, CodeRate::R1_2).encode(bch.data(), cw.data());
    std::vector<std::uint8_t> stream;
    for (int i = 0; i < kKbchPost; ++i)
        if (!L.pad[i]) stream.push_back(cw[i]);
    for (int i = kKbchPost; i < kNbchPost; ++i) stream.push_back(cw[i]);
    for (int p = 0; p < 9000; ++p)
        if (!L.punc[p]) stream.push_back(cw[kNbchPost + p]);
    std::vector<int> pos;
    postBitOrder(l1Mod, L.npost, pos);
    std::vector<std::uint8_t> cb(stream.size());
    for (std::size_t i = 0; i < stream.size(); ++i) cb[pos[i]] = stream[i];
    mapBits(cb, l1Mod, cells);
}

void l1PostDeinterleave(const std::vector<float>& cellLlr, int l1Mod, int nPost, std::vector<float>& llr) {
    llr.assign(static_cast<std::size_t>(nPost), 0.f);
    if (static_cast<int>(cellLlr.size()) < nPost) return;
    std::vector<int> pos;
    postBitOrder(l1Mod, nPost, pos);
    for (int i = 0; i < nPost; ++i) llr[i] = cellLlr[pos[i]];
}

bool decodeL1Post(const float* llrBits, int ksig, int l1Mod, int np2, std::vector<std::uint8_t>& bits) {
    bits.clear();
    const PostLayout L = postLayout(ksig, l1Mod, np2);
    if (!L.ok) return false;
    std::vector<float> l(16200, 0.f);
    int s = 0;
    for (int i = 0; i < kKbchPost; ++i) l[i] = L.pad[i] ? kKnown : llrBits[s++];
    for (int i = kKbchPost; i < kNbchPost; ++i) l[i] = llrBits[s++];
    for (int p = 0; p < 9000; ++p)
        if (!L.punc[p]) l[kNbchPost + p] = llrBits[s++];
    std::vector<std::uint8_t> hard(16200);
    LdpcCode::Work w;
    const int it = ldpcCode(FecSize::Short, CodeRate::R1_2).decode(l.data(), hard.data(), 60, w);
    for (int i = 0; i < kKbchPost; ++i)
        if (L.pad[i]) hard[i] = 0;
    const int corr = bchCode(FecSize::Short, CodeRate::R1_2).decode(hard.data());
    for (int i = 0; i < kKbchPost; ++i)
        if (!L.pad[i]) bits.push_back(hard[i]);
    return it > 0 || corr >= 0;
}

// ---------------------------------------------------------------- frame cells

int symbolCells(const FrameShape& f, int l) {
    if (l < f.np2) return f.cp2;
    if (f.hasFc() && l == f.symbols() - 1) return f.nfc;
    return f.cdata;
}

int symbolFirstCell(const FrameShape& f, int l) {
    if (l <= f.np2) return l * f.cp2;
    return f.np2 * f.cp2 + (l - f.np2) * f.cdata;
}

void cellLayout(const FrameShape& f, int postCells, CellLayout& out) {
    out.l1pre.clear();
    out.l1post.clear();
    out.data.clear();
    const int np2 = f.np2;
    if (np2 <= 0) return;
    const int pre = 1840 / np2, post = postCells / np2;
    out.l1pre.resize(1840);
    out.l1post.resize(static_cast<std::size_t>(postCells));
    // L1 cells are spread across the P2 symbols: stream cell i of L1-pre
    // goes to symbol i % np2, position i / np2.
    for (int i = 0; i < 1840; ++i) out.l1pre[i] = (i % np2) * f.cp2 + i / np2;
    for (int i = 0; i < postCells; ++i) out.l1post[i] = (i % np2) * f.cp2 + pre + i / np2;
    for (int n = 0; n < np2; ++n)
        for (int j = pre + post; j < f.cp2; ++j) out.data.push_back(n * f.cp2 + j);
    const int first = np2 * f.cp2;
    const int total = f.frameCells() - (f.hasFc() ? f.nfc - f.cfc : 0);
    for (int c = first; c < total; ++c) out.data.push_back(c);
}

// ---------------------------------------------------------------- BB frames

std::uint8_t crc8Bits(const std::uint8_t* bits, int n) {
    unsigned crc = 0;
    for (int i = 0; i < n; ++i) {
        const unsigned top = ((crc >> 7) ^ bits[i]) & 1u;
        crc = (crc << 1) & 0xff;
        if (top) crc ^= 0xD5;
    }
    return static_cast<std::uint8_t>(crc);
}

void bbHeaderBits(const BbHeader& h, std::uint8_t* bits80) {
    std::vector<std::uint8_t> b;
    BitWriter w(b);
    w.put(h.tsGs, 2);
    w.put(h.sisMis, 1);
    w.put(h.ccmAcm, 1);
    w.put(h.issyi, 1);
    w.put(h.npd, 1);
    w.put(h.ext, 2);
    w.put(h.isi, 8);
    w.put(h.upl, 16);
    w.put(h.dfl, 16);
    w.put(h.sync, 8);
    w.put(h.syncd, 16);
    w.put(crc8Bits(b.data(), 72) ^ (h.hem ? 1 : 0), 8);
    std::copy(b.begin(), b.end(), bits80);
}

bool parseBbHeader(const std::uint8_t* bits80, BbHeader& h) {
    BitReader r(bits80, 80);
    h.tsGs = r.get(2);
    h.sisMis = r.get(1) != 0;
    h.ccmAcm = r.get(1) != 0;
    h.issyi = r.get(1) != 0;
    h.npd = r.get(1) != 0;
    h.ext = r.get(2);
    h.isi = r.get(8);
    h.upl = r.get(16);
    h.dfl = r.get(16);
    h.sync = r.get(8);
    h.syncd = r.get(16);
    const int c = r.get(8), want = crc8Bits(bits80, 72);
    if (c == want) h.hem = false;
    else if (c == (want ^ 1)) h.hem = true;
    else return false;
    return true;
}

void bbScramble(std::uint8_t* bits, int n) {
    // The sequence restarts at every BB frame: made once, as long as the
    // longest (K_bch 58192), and XORed in (the receiver does this for every
    // FEC block).
    static const std::vector<std::uint8_t> seq = [] {
        std::vector<std::uint8_t> v(58192);
        int sr = 0x4A80;
        for (std::size_t i = 0; i < v.size(); ++i) {
            const int b = (sr ^ (sr >> 1)) & 1;
            v[i] = static_cast<std::uint8_t>(b);
            sr >>= 1;
            if (b) sr |= 0x4000;
        }
        return v;
    }();
    const int m = std::min(n, static_cast<int>(seq.size()));
    for (int i = 0; i < m; ++i) bits[i] ^= seq[static_cast<std::size_t>(i)];
    for (int i = m, sr = 0; i < n; ++i) {  // (longer than any BB frame: the sequence continued)
        if (i == m) {
            sr = 0x4A80;
            for (int j = 0; j < m; ++j) {
                const int b = (sr ^ (sr >> 1)) & 1;
                sr >>= 1;
                if (b) sr |= 0x4000;
            }
        }
        const int b = (sr ^ (sr >> 1)) & 1;
        bits[i] ^= static_cast<std::uint8_t>(b);
        sr >>= 1;
        if (b) sr |= 0x4000;
    }
}

}  // namespace t2
}  // namespace dtv
