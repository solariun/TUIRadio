// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/Datv.cpp
//  Layer:  Library libtuiradio-dtv
//
//  The DVB-S / DVB-S2 model (see Datv.h), written from ETSI EN 300 421 and
//  EN 302 307-1.  The LDPC tables are the standard's, in Dvbt2Tables.cpp
//  (the rates DVB-T2 shares) and Dvbs2Tables.cpp (the others), both taken by
//  a script out of GNU Radio's gr-dtv (GPL-3.0-or-later).
// ============================================================================
#include "Datv.h"
#include "Dvbs2Tables.h"
#include "Dvbt2Tables.h"

#include <cmath>
#include <map>
#include <memory>
#include <mutex>

namespace dtv {
namespace datv {

namespace {

const double kPi = 3.14159265358979323846;
const float kInvSqrt2 = 0.70710678f;
const int kRates = 11;  // S2Rate values
const int kRmBits = 32;  // the (32,6) Reed-Muller word
const int kPlsBits = 64;
const std::uint64_t kPlsScrambling = 0x719D83C953422DFAULL;  // 5.5.2.4
const int kGoldPeriod = (1 << 18) - 1;
const int kGoldHalf = 131072;  // the second component's offset (5.5.4)

std::mutex& tablesMutex() {
    static std::mutex m;
    return m;
}

}  // namespace

const char* standardLabel(Standard s) {
    switch (s) {
        case Standard::DvbS: return "DVB-S";
        case Standard::DvbS2: return "DVB-S2";
        case Standard::Auto: return "auto";
    }
    return "?";
}

Cf dvbsSymbol(int bitI, int bitQ) {
    return Cf(bitI ? -kInvSqrt2 : kInvSqrt2, bitQ ? -kInvSqrt2 : kInvSqrt2);
}

const char* modulationName(Modulation m) {
    switch (m) {
        case Modulation::Qpsk: return "QPSK";
        case Modulation::Psk8: return "8PSK";
        case Modulation::Apsk16: return "16APSK";
        case Modulation::Apsk32: return "32APSK";
    }
    return "?";
}

int bitsPerSymbol(Modulation m) { return static_cast<int>(m) + 2; }

const char* s2RateName(S2Rate r) {
    static const char* const names[kRates] = {"1/4", "1/3", "2/5", "1/2", "3/5", "2/3",
                                              "3/4", "4/5", "5/6", "8/9", "9/10"};
    const int i = static_cast<int>(r);
    return i >= 0 && i < kRates ? names[i] : "?";
}

namespace {

// EN 302 307-1 Table 12: MODCOD 1 ... 28.
struct ModcodRow {
    Modulation mod;
    S2Rate rate;
};
const ModcodRow kModcods[kModcodLast] = {
    {Modulation::Qpsk, S2Rate::R1_4},   {Modulation::Qpsk, S2Rate::R1_3},   {Modulation::Qpsk, S2Rate::R2_5},
    {Modulation::Qpsk, S2Rate::R1_2},   {Modulation::Qpsk, S2Rate::R3_5},   {Modulation::Qpsk, S2Rate::R2_3},
    {Modulation::Qpsk, S2Rate::R3_4},   {Modulation::Qpsk, S2Rate::R4_5},   {Modulation::Qpsk, S2Rate::R5_6},
    {Modulation::Qpsk, S2Rate::R8_9},   {Modulation::Qpsk, S2Rate::R9_10},  {Modulation::Psk8, S2Rate::R3_5},
    {Modulation::Psk8, S2Rate::R2_3},   {Modulation::Psk8, S2Rate::R3_4},   {Modulation::Psk8, S2Rate::R5_6},
    {Modulation::Psk8, S2Rate::R8_9},   {Modulation::Psk8, S2Rate::R9_10},  {Modulation::Apsk16, S2Rate::R2_3},
    {Modulation::Apsk16, S2Rate::R3_4}, {Modulation::Apsk16, S2Rate::R4_5}, {Modulation::Apsk16, S2Rate::R5_6},
    {Modulation::Apsk16, S2Rate::R8_9}, {Modulation::Apsk16, S2Rate::R9_10}, {Modulation::Apsk32, S2Rate::R3_4},
    {Modulation::Apsk32, S2Rate::R4_5}, {Modulation::Apsk32, S2Rate::R5_6}, {Modulation::Apsk32, S2Rate::R8_9},
    {Modulation::Apsk32, S2Rate::R9_10}};

}  // namespace

bool modcodInfo(int modcod, ModCod& out) {
    if (modcod < 1 || modcod > kModcodLast) return false;
    out.index = modcod;
    out.mod = kModcods[modcod - 1].mod;
    out.rate = kModcods[modcod - 1].rate;
    return true;
}

int modcodOf(Modulation m, S2Rate r) {
    for (int i = 0; i < kModcodLast; ++i)
        if (kModcods[i].mod == m && kModcods[i].rate == r) return i + 1;
    return 0;
}

// ------------------------------------------------------------------- FEC

S2Fec s2Fec(bool shortFrame, S2Rate r) {
    // Tables 5a (normal) and 5b (short): K_bch, N_bch (= K_ldpc), t.
    static const int kNormal[kRates][3] = {{16008, 16200, 12}, {21408, 21600, 12}, {25728, 25920, 12},
                                           {32208, 32400, 12}, {38688, 38880, 12}, {43040, 43200, 10},
                                           {48408, 48600, 12}, {51648, 51840, 12}, {53840, 54000, 10},
                                           {57472, 57600, 8},  {58192, 58320, 8}};
    static const int kShort[kRates][3] = {{3072, 3240, 12},   {5232, 5400, 12},   {6312, 6480, 12},
                                          {7032, 7200, 12},   {9552, 9720, 12},   {10632, 10800, 12},
                                          {11712, 11880, 12}, {12432, 12600, 12}, {13152, 13320, 12},
                                          {14232, 14400, 12}, {0, 0, 0}};
    const int kNormalBits = 64800, kShortBits = 16200;
    S2Fec f;
    const int i = static_cast<int>(r);
    if (i < 0 || i >= kRates) return f;
    const int* row = shortFrame ? kShort[i] : kNormal[i];
    if (!row[0]) return f;
    f.nldpc = shortFrame ? kShortBits : kNormalBits;
    f.kbch = row[0];
    f.kldpc = row[1];
    f.t = row[2];
    f.valid = true;
    return f;
}

namespace {

struct TableRef {
    const std::uint16_t* data;
    int rows, cols;
};

template <int R, int C>
TableRef ref(const std::uint16_t (&t)[R][C]) {
    TableRef x = {&t[0][0], R, C};
    return x;
}

// Which table each rate uses: S2's own where it differs from T2's.
bool s2Table(bool shortFrame, S2Rate r, TableRef& t) {
    if (!shortFrame) {
        switch (r) {
            case S2Rate::R1_4: t = ref(s2tab::ldpc_tab_1_4N); return true;
            case S2Rate::R1_3: t = ref(s2tab::ldpc_tab_1_3N); return true;
            case S2Rate::R2_5: t = ref(s2tab::ldpc_tab_2_5N); return true;
            case S2Rate::R1_2: t = ref(t2tab::ldpc_tab_1_2N); return true;
            case S2Rate::R3_5: t = ref(t2tab::ldpc_tab_3_5N); return true;
            case S2Rate::R2_3: t = ref(s2tab::ldpc_tab_2_3N_DVBS2); return true;
            case S2Rate::R3_4: t = ref(t2tab::ldpc_tab_3_4N); return true;
            case S2Rate::R4_5: t = ref(t2tab::ldpc_tab_4_5N); return true;
            case S2Rate::R5_6: t = ref(t2tab::ldpc_tab_5_6N); return true;
            case S2Rate::R8_9: t = ref(s2tab::ldpc_tab_8_9N); return true;
            case S2Rate::R9_10: t = ref(s2tab::ldpc_tab_9_10N); return true;
        }
        return false;
    }
    switch (r) {
        case S2Rate::R1_4: t = ref(t2tab::ldpc_tab_1_4S); return true;
        case S2Rate::R1_3: t = ref(t2tab::ldpc_tab_1_3S); return true;
        case S2Rate::R2_5: t = ref(t2tab::ldpc_tab_2_5S); return true;
        case S2Rate::R1_2: t = ref(t2tab::ldpc_tab_1_2S); return true;
        case S2Rate::R3_5: t = ref(s2tab::ldpc_tab_3_5S_DVBS2); return true;
        case S2Rate::R2_3: t = ref(t2tab::ldpc_tab_2_3S); return true;
        case S2Rate::R3_4: t = ref(t2tab::ldpc_tab_3_4S); return true;
        case S2Rate::R4_5: t = ref(t2tab::ldpc_tab_4_5S); return true;
        case S2Rate::R5_6: t = ref(t2tab::ldpc_tab_5_6S); return true;
        case S2Rate::R8_9: t = ref(s2tab::ldpc_tab_8_9S); return true;
        case S2Rate::R9_10: return false;
    }
    return false;
}

int codeIndex(bool shortFrame, S2Rate r) { return (shortFrame ? kRates : 0) + static_cast<int>(r); }

}  // namespace

const t2::LdpcCode& s2Ldpc(bool shortFrame, S2Rate r) {
    static std::unique_ptr<t2::LdpcCode> codes[2 * kRates];
    std::lock_guard<std::mutex> lock(tablesMutex());
    std::unique_ptr<t2::LdpcCode>& c = codes[codeIndex(shortFrame, r)];
    if (!c) {
        const S2Fec f = s2Fec(shortFrame, r);
        TableRef t = {nullptr, 0, 0};
        if (f.valid && s2Table(shortFrame, r, t))
            c.reset(new t2::LdpcCode(f.nldpc, f.kldpc, t.data, t.rows, t.cols));
        else
            c.reset(new t2::LdpcCode(0, 0, nullptr, 0, 0));  // (invalid: valid() is false)
    }
    return *c;
}

const t2::Bch& s2Bch(bool shortFrame, S2Rate r) {
    static std::unique_ptr<t2::Bch> codes[2 * kRates];
    std::lock_guard<std::mutex> lock(tablesMutex());
    std::unique_ptr<t2::Bch>& c = codes[codeIndex(shortFrame, r)];
    if (!c) {
        S2Fec f = s2Fec(shortFrame, r);
        if (!f.valid) f = s2Fec(shortFrame, S2Rate::R1_2);  // (never asked for by the receiver)
        c.reset(new t2::Bch(shortFrame ? t2::FecSize::Short : t2::FecSize::Normal, f.kbch));
    }
    return *c;
}

// --------------------------------------------------------- constellations

void s2Constellation(Modulation m, S2Rate r, std::vector<Cf>& p) {
    p.clear();
    auto polar = [&](double radius, double angle) {
        p.push_back(Cf(static_cast<float>(radius * std::cos(angle)), static_cast<float>(radius * std::sin(angle))));
    };
    const double q = kPi / 4;
    switch (m) {
        case Modulation::Qpsk:
            // Fig. 9: I = 1 - 2 b0, Q = 1 - 2 b1.
            for (int l = 0; l < 4; ++l)
                p.push_back(Cf((l & 2) ? -kInvSqrt2 : kInvSqrt2, (l & 1) ? -kInvSqrt2 : kInvSqrt2));
            return;
        case Modulation::Psk8: {
            // Fig. 10 (labels 000 ... 111).
            static const int kAngle[8] = {1, 0, 4, 5, 2, 7, 3, 6};  // multiples of pi / 4
            for (int l = 0; l < 8; ++l) polar(1.0, kAngle[l] * q);
            return;
        }
        case Modulation::Apsk16: {
            // Fig. 11: 12 points on the outer ring, 4 inside; gamma = R2 / R1
            // by the rate (Table 9).
            double g = 2.57;
            switch (r) {
                case S2Rate::R2_3: g = 3.15; break;
                case S2Rate::R3_4: g = 2.85; break;
                case S2Rate::R4_5: g = 2.75; break;
                case S2Rate::R5_6: g = 2.70; break;
                case S2Rate::R8_9: g = 2.60; break;
                default: break;
            }
            const double r1 = 4.0 / std::sqrt(4.0 + 12.0 * g * g), r2 = g * r1;
            const double t = kPi / 12;
            // label: ring and angle
            const double outer[12] = {3 * t, -3 * t, 9 * t, -9 * t, t, -t, 11 * t, -11 * t, 5 * t, -5 * t, 7 * t, -7 * t};
            const double inner[4] = {3 * t, -3 * t, 9 * t, -9 * t};
            for (int l = 0; l < 12; ++l) polar(r2, outer[l]);
            for (int l = 0; l < 4; ++l) polar(r1, inner[l]);
            return;
        }
        case Modulation::Apsk32: {
            // Fig. 12: rings of 4, 12 and 16 points; gamma1 = R2 / R1,
            // gamma2 = R3 / R1 (Table 10).
            double g1 = 2.53, g2 = 4.30;
            switch (r) {
                case S2Rate::R3_4: g1 = 2.84; g2 = 5.27; break;
                case S2Rate::R4_5: g1 = 2.72; g2 = 4.87; break;
                case S2Rate::R5_6: g1 = 2.64; g2 = 4.64; break;
                case S2Rate::R8_9: g1 = 2.54; g2 = 4.33; break;
                default: break;
            }
            const double r1 = std::sqrt(32.0 / (4.0 + 12.0 * g1 * g1 + 16.0 * g2 * g2)), r2 = g1 * r1, r3 = g2 * r1;
            const double t = kPi / 12, e = kPi / 8;
            // (ring: 1 inner, 2 middle, 3 outer; angle) for labels 0 ... 31
            struct P {
                int ring;
                double a;
            };
            const P pts[32] = {{2, 3 * t},  {2, 5 * t},  {2, -3 * t}, {2, -5 * t}, {2, 9 * t},  {2, 7 * t},
                               {2, -9 * t}, {2, -7 * t}, {3, e},      {3, 3 * e},  {3, -2 * e}, {3, -4 * e},
                               {3, 6 * e},  {3, 4 * e},  {3, -7 * e}, {3, -5 * e}, {2, t},      {1, 3 * t},
                               {2, -t},     {1, -3 * t}, {2, 11 * t}, {1, 9 * t},  {2, -11 * t}, {1, -9 * t},
                               {3, 0},      {3, 2 * e},  {3, -e},     {3, -3 * e}, {3, 7 * e},  {3, 5 * e},
                               {3, 8 * e},  {3, -6 * e}};
            for (int l = 0; l < 32; ++l) polar(pts[l].ring == 1 ? r1 : pts[l].ring == 2 ? r2 : r3, pts[l].a);
            return;
        }
    }
}

void s2BitPositions(Modulation m, S2Rate r, int nldpc, std::vector<int>& position) {
    const int bps = bitsPerSymbol(m), rows = nldpc / bps;
    position.resize(static_cast<std::size_t>(nldpc));
    if (m == Modulation::Qpsk) {
        for (int i = 0; i < nldpc; ++i) position[i] = i;
        return;
    }
    int order[5];
    for (int i = 0; i < bps; ++i) order[i] = i;
    if (m == Modulation::Psk8 && r == S2Rate::R3_5)
        for (int i = 0; i < bps; ++i) order[i] = bps - 1 - i;
    for (int s = 0; s < rows; ++s)
        for (int i = 0; i < bps; ++i) position[static_cast<std::size_t>(s * bps + i)] = order[i] * rows + s;
}

// ------------------------------------------------------------ PL framing

int plsCode(const Pls& p) { return (p.modcod & 31) << 2 | (p.shortFrame ? 2 : 0) | (p.pilots ? 1 : 0); }

Pls plsFromCode(int code) {
    Pls p;
    p.modcod = (code >> 2) & 31;
    p.shortFrame = (code & 2) != 0;
    p.pilots = (code & 1) != 0;
    return p;
}

bool plsUsable(int code) {
    const Pls p = plsFromCode(code);
    if (p.modcod == kModcodDummy) return true;
    ModCod mc;
    if (!modcodInfo(p.modcod, mc)) return false;
    return s2Fec(p.shortFrame, mc.rate).valid;
}

int frameSlots(const Pls& p) {
    ModCod mc;
    if (!modcodInfo(p.modcod, mc)) return kDummySlots;
    const int bits = p.shortFrame ? 16200 : 64800;
    return bits / bitsPerSymbol(mc.mod) / kSlotSymbols;
}

int pilotBlocks(const Pls& p) {
    ModCod mc;
    if (!p.pilots || !modcodInfo(p.modcod, mc)) return 0;
    return (frameSlots(p) - 1) / kPilotPeriodSlots;
}

int frameSymbols(const Pls& p) {
    return kPlHeaderSymbols + frameSlots(p) * kSlotSymbols + pilotBlocks(p) * kPilotBlockSymbols;
}

Cf plHeaderBase(int k) { return (k & 1) ? Cf(-kInvSqrt2, kInvSqrt2) : Cf(kInvSqrt2, kInvSqrt2); }

void plHeader(int code, Cf* out) {
    int bits[kPlHeaderSymbols];
    for (int k = 0; k < kSofSymbols; ++k) bits[k] = static_cast<int>((kSof >> (kSofSymbols - 1 - k)) & 1u);
    // b1 ... b7: b1 the code's MSB.  The (32,6) word: y_j = b1 j0 + b2 j1 +
    // b3 j2 + b4 j3 + b5 j4 + b6 (j0 the lowest bit of j; the rows of G are
    // 0x55555555, 0x33333333, 0x0F0F0F0F, 0x00FF00FF, 0x0000FFFF, ~0).
    const int b7 = code & 1;
    int a = 0;  // b1 .. b5 as the bits of j they select
    for (int i = 0; i < 5; ++i) a |= ((code >> (6 - i)) & 1) << i;
    const int b6 = (code >> 1) & 1;
    for (int j = 0; j < kRmBits; ++j) {
        int y = b6;
        for (int i = 0; i < 5; ++i) y ^= (a >> i) & (j >> i) & 1;
        const int k = kSofSymbols + 2 * j;
        const int s0 = static_cast<int>((kPlsScrambling >> (kPlsBits - 1 - 2 * j)) & 1u);
        const int s1 = static_cast<int>((kPlsScrambling >> (kPlsBits - 2 - 2 * j)) & 1u);
        bits[k] = y ^ s0;
        bits[k + 1] = y ^ b7 ^ s1;
    }
    for (int k = 0; k < kPlHeaderSymbols; ++k) out[k] = plHeaderBase(k) * (bits[k] ? -1.f : 1.f);
}

Cf pilotSymbol() { return Cf(kInvSqrt2, kInvSqrt2); }

const std::vector<std::uint8_t>& plScrambling(int goldN) {
    // The two m-sequences of 5.5.4, over their whole period, made once.
    static std::vector<std::uint8_t> x, y;
    static std::map<int, std::vector<std::uint8_t> > cache;
    std::lock_guard<std::mutex> lock(tablesMutex());
    if (goldN < 0 || goldN > kMaxGoldN) goldN = 0;
    std::map<int, std::vector<std::uint8_t> >::iterator it = cache.find(goldN);
    if (it != cache.end()) return it->second;
    if (x.empty()) {
        const int kReg = 18;
        x.assign(static_cast<std::size_t>(kGoldPeriod) + kReg, 0);
        y.assign(x.size(), 0);
        x[0] = 1;
        for (int i = 0; i < kReg; ++i) y[i] = 1;
        for (int i = 0; i + kReg < static_cast<int>(x.size()); ++i) {
            x[i + kReg] = x[i + 7] ^ x[i];
            y[i + kReg] = y[i + 10] ^ y[i + 7] ^ y[i + 5] ^ y[i];
        }
    }
    // The longest payload: QPSK, normal, pilots.
    Pls longest;
    longest.modcod = 1;
    longest.pilots = true;
    const int len = frameSymbols(longest) - kPlHeaderSymbols;
    std::vector<std::uint8_t> r(static_cast<std::size_t>(len));
    auto z = [&](int i) { return x[static_cast<std::size_t>((i + goldN) % kGoldPeriod)] ^ y[static_cast<std::size_t>(i % kGoldPeriod)]; };
    for (int i = 0; i < len; ++i) r[i] = static_cast<std::uint8_t>(2 * z((i + kGoldHalf) % kGoldPeriod) + z(i));
    return cache[goldN] = r;
}

// --------------------------------------------------------------- shaping

double rrc(double t, double a) {
    const double eps = 1e-7;
    if (std::fabs(t) < eps) return 1.0 - a + 4.0 * a / kPi;
    if (a > 0 && std::fabs(std::fabs(t) - 1.0 / (4.0 * a)) < eps)
        return a / std::sqrt(2.0) * ((1 + 2 / kPi) * std::sin(kPi / (4 * a)) + (1 - 2 / kPi) * std::cos(kPi / (4 * a)));
    const double num = std::sin(kPi * t * (1 - a)) + 4 * a * t * std::cos(kPi * t * (1 + a));
    const double den = kPi * t * (1 - (4 * a * t) * (4 * a * t));
    return num / den;
}

}  // namespace datv
}  // namespace dtv
