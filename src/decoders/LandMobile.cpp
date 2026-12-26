// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/LandMobile.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The parts shared by the TETRA, P25 and DMR decoders (LandMobile.h has the
//  overview): the journal of calls and events, the block codes, and the two
//  receivers.
//
//  Four-level FSK:
//    IQ 48 kS/s -> NCO -> channel filter (wide until a carrier is followed)
//      -> the phase step of each sample (the frequency; the NCO's added
//         back, so it stays absolute)
//      -> P25: summed over one symbol, which equals the phase change from
//         symbol to symbol, so C4FM and CQPSK read alike;
//         DMR: root raised cosine 0.2
//      -> sync words by normalised correlation, which gives clock, carrier
//         and deviation at once; the symbols of a frame read off its sync.
//  A frame lasts at most 180 ms: a clock 100 ppm off moves its last symbol
//  by under a tenth of a symbol, so no clock loop is needed.
//
//  pi/4-DQPSK: see Pi4Rx::burst().
// ============================================================================
#include "LandMobile.h"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>

namespace dec {
namespace lmr {

namespace {

typedef std::complex<float> cf;
const double kPi = 3.14159265358979323846;

const double kKeepEndedSeconds = 60;    // an ended call stays in the list
const std::size_t kMaxText = 65536;     // text nobody took is dropped past this
const std::size_t kMaxLine = 256;

const int kSps = 10;                    // 48000 / 4800
const int kChannelTaps = 61;
const double kWideHz = 6300;            // the channel plus +-2 kHz of offset
const double kNarrowHz = 5000;
const double kDmrRolloff = 0.2;
const int kDmrPulseSymbols = 8;
const double kMinLevel = 0.55, kMaxLevel = 1.6;   // the deviation accepted, of nominal
const double kMaxOffsetHz = 3000;
const int kPeakGuard = 6;               // samples: a sync is the best within this
const int kFitPasses = 2;
const float kTurn = 8;                  // a whole turn in one symbol, in inner deviations
const float kSlipped = 4.6;               // further out than this a symbol is a turn off
const std::size_t kMaxFourLevel = 4 * 48000;      // samples kept at most

const double kTetraRolloff = 0.35;
const int kTetraPulseSymbols = 12;
const int kTimingMargin = 4;            // symbols beyond a burst used for the interpolation
const std::size_t kMaxPi4 = 2 * 72000;

int weight(std::uint64_t v) {
    int n = 0;
    for (; v; v &= v - 1) ++n;
    return n;
}

// A root raised cosine at `sps` samples a symbol.
std::vector<float> rootRaisedCosine(double rolloff, int sps, int span_symbols) {
    const int taps = sps * span_symbols + 1;
    std::vector<float> h(static_cast<std::size_t>(taps));
    double sum = 0;
    for (int i = 0; i < taps; ++i) {
        const double t = static_cast<double>(i - taps / 2) / sps;
        const double edge = 1 - 16 * rolloff * rolloff * t * t;
        double v;
        if (i == taps / 2) v = 1 - rolloff + 4 * rolloff / kPi;
        else if (std::fabs(edge) < 1e-9)
            v = rolloff / std::sqrt(2.0) *
                ((1 + 2 / kPi) * std::sin(kPi / (4 * rolloff)) + (1 - 2 / kPi) * std::cos(kPi / (4 * rolloff)));
        else
            v = (std::sin(kPi * t * (1 - rolloff)) + 4 * rolloff * t * std::cos(kPi * t * (1 + rolloff))) / (kPi * t * edge);
        h[static_cast<std::size_t>(i)] = static_cast<float>(v);
        sum += v;
    }
    for (std::size_t i = 0; i < h.size(); ++i) h[i] = static_cast<float>(h[i] / sum);
    return h;
}

// A Hamming-windowed low-pass.
std::vector<float> lowPass(int taps, double cutoff, double rate) {
    std::vector<float> h(static_cast<std::size_t>(taps));
    double sum = 0;
    for (int i = 0; i < taps; ++i) {
        const double t = i - (taps - 1) / 2.0, x = 2 * cutoff / rate;
        const double v = (std::fabs(t) < 1e-9 ? x : std::sin(kPi * x * t) / (kPi * t)) *
                         (0.54 - 0.46 * std::cos(2 * kPi * i / (taps - 1)));
        h[static_cast<std::size_t>(i)] = static_cast<float>(v);
        sum += v;
    }
    for (std::size_t i = 0; i < h.size(); ++i) h[i] = static_cast<float>(h[i] / sum);
    return h;
}

// The four points around a position between samples (Catmull-Rom).
template <class T> T between(const T* p, float f) {
    return p[1] + (p[2] - p[0]) * (0.5f * f) + (p[0] * 2.0f - p[1] * 5.0f + p[2] * 4.0f - p[3]) * (0.5f * f * f) +
           (p[1] * 3.0f - p[0] - p[2] * 3.0f + p[3]) * (0.5f * f * f * f);
}

float unslipped(float y, float middle) {
    const float d = y - middle;
    return std::fabs(d) > kSlipped ? y - (d > 0 ? kTurn : -kTurn) : y;
}

// Neither NaN nor so large that its fourth power would not fit a float.
bool usable(const cf& v) {
    const float kLargest = 1e6f;
    return std::fabs(v.real()) <= kLargest && std::fabs(v.imag()) <= kLargest;
}

std::string party(const Call& c) {
    std::string s;
    if (c.group) s = format("%s %u", c.groupCall ? "group" : "unit", c.group);
    else s = "group unknown";
    if (c.source) s += format(" from %u", c.source);
    return s;
}

std::string place(const Call& c) {
    std::string s;
    if (c.slot) s += format(" slot %d", c.slot);
    if (c.channelHz > 0) s += format(" on %.5f MHz", c.channelHz / 1e6);
    return s;
}

std::string marks(const Call& c) {
    std::string s;
    if (c.emergency) s += " EMERGENCY";
    if (c.encrypted) s += " encrypted";
    if (!c.detail.empty()) s += " (" + c.detail + ")";
    return s;
}

}  // namespace

// ---- Text ------------------------------------------------------------------------

std::string format(const char* fmt, ...) {
    char line[kMaxLine];
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(line, sizeof line, fmt, args);
    va_end(args);
    return line;
}

std::string rateNeeded(double need, double got) { return format("needs %.0f S/s, got %.0f S/s", need, got); }

double qualityOf(double ber) {
    const double kWorst = 0.1;
    return std::max(0.0, 1 - std::max(0.0, ber) / kWorst);
}

// ---- Journal ---------------------------------------------------------------------

Journal::Journal() { reset(); }

void Journal::reset() {
    clock_ = 0;
    clock_sample_ = 0;
    tag_.clear();
    text_.clear();
    characters_ = 0;
    calls_.clear();
    events_.clear();
}

void Journal::event(double time, const std::string& text, bool emergency, bool network) {
    Event e;
    e.network = network;
    e.time = time;
    e.text = tag_.empty() ? text : tag_ + ": " + text;
    e.emergency = emergency;
    if (events_.size() >= kMaxEvents) events_.erase(events_.begin());
    events_.push_back(e);
    if (text_.size() < kMaxText) text_ += e.text + "\n";
    characters_ += static_cast<unsigned>(e.text.size());
}

void Journal::heard(double time, const Call& c) {
    for (std::size_t i = 0; i < calls_.size(); ++i) {
        Call& k = calls_[i];
        if (!k.active || k.slot != c.slot || k.groupCall != c.groupCall || k.group != c.group) continue;
        k.lastHeard = time;
        if (c.channelHz > 0) k.channelHz = c.channelHz;
        const bool talker = c.source && c.source != k.source, alarm = c.emergency && !k.emergency,
                   cipher = c.encrypted && !k.encrypted;
        if (c.source) k.source = c.source;
        k.emergency = k.emergency || c.emergency;
        k.encrypted = k.encrypted || c.encrypted;
        if (!c.detail.empty()) k.detail = c.detail;
        if (talker || alarm || cipher)
            event(time, std::string(alarm ? "emergency" : talker ? "talker" : "encryption") + ", " + party(k) + place(k) + marks(k),
                  k.emergency);
        std::rotate(calls_.begin(), calls_.begin() + static_cast<std::ptrdiff_t>(i),
                    calls_.begin() + static_cast<std::ptrdiff_t>(i) + 1);
        return;
    }
    Call k = c;
    k.active = true;
    k.start = k.lastHeard = time;
    if (calls_.size() >= kMaxCalls) calls_.pop_back();
    calls_.insert(calls_.begin(), k);
    event(time, "call, " + party(k) + place(k) + marks(k), k.emergency);
}

void Journal::close(double time, Call& c) {
    c.active = false;
    event(time, "end of call, " + party(c) + place(c) + format(", %.1f s", std::max(0.0, c.lastHeard - c.start)));
}

void Journal::ended(double time, int slot, unsigned group, bool any_group) {
    for (std::size_t i = 0; i < calls_.size(); ++i)
        if (calls_[i].active && calls_[i].slot == slot && (any_group || calls_[i].group == group)) {
            calls_[i].lastHeard = time;
            close(time, calls_[i]);
        }
}

void Journal::expire(double time, double timeout) {
    for (std::size_t i = calls_.size(); i-- > 0;) {
        if (calls_[i].active && time - calls_[i].lastHeard > timeout) close(time, calls_[i]);
        if (!calls_[i].active && time - calls_[i].lastHeard > kKeepEndedSeconds)
            calls_.erase(calls_.begin() + static_cast<std::ptrdiff_t>(i));
    }
}

std::size_t Journal::activeCalls() const {
    std::size_t n = 0;
    for (std::size_t i = 0; i < calls_.size(); ++i) n += calls_[i].active;
    return n;
}

void Journal::takeText(std::string& out) {
    out += text_;
    text_.clear();
}

// ---- Bits, CRC, block codes ------------------------------------------------------

unsigned bitsValue(const Bits& b, std::size_t at, int n) {
    if (n < 0 || n > 32 || at > b.size() || static_cast<std::size_t>(n) > b.size() - at) return 0;
    unsigned v = 0;
    for (int i = 0; i < n; ++i) v = (v << 1) | (b[at + static_cast<std::size_t>(i)] & 1u);
    return v;
}

void putBits(Bits& b, std::uint64_t value, int n) {
    for (int i = n; i-- > 0;) b.push_back(static_cast<unsigned char>((value >> i) & 1));
}

unsigned crcCcitt(const Bits& b, std::size_t at, std::size_t n, unsigned init) {
    const unsigned kPoly = 0x1021, kMask = 0xFFFF;
    unsigned c = init;
    for (std::size_t i = at; i < at + n && i < b.size(); ++i) {
        const unsigned top = ((c >> 15) ^ b[i]) & 1u;
        c = ((c << 1) ^ (top ? kPoly : 0)) & kMask;
    }
    return c;
}

BlockCode::BlockCode(int n, int k, std::uint64_t poly, bool overall) : n_(n), k_(k) {
    const int parity = n - k - (overall ? 1 : 0);
    std::uint64_t r = 1;   // x^(parity + i) mod poly
    for (int i = 0; i < parity; ++i) {
        r <<= 1;
        if (r >> parity & 1) r ^= poly;
    }
    for (int i = 0; i < k; ++i) {
        std::uint64_t row = (std::uint64_t(1) << (parity + i)) | r;
        if (overall) row = row << 1 | static_cast<std::uint64_t>(weight(row) & 1);
        rows_.push_back(row);
        r <<= 1;
        if (r >> parity & 1) r ^= poly;
    }
}

BlockCode::BlockCode(int n, int k, const unsigned* parity_rows) : n_(n), k_(k) {
    for (int i = 0; i < k; ++i) rows_.push_back((std::uint64_t(1) << (n - k + i)) | parity_rows[k - 1 - i]);
}

std::uint64_t BlockCode::encode(unsigned data) const {
    std::uint64_t w = 0;
    for (int i = 0; i < k_; ++i)
        if (data >> i & 1) w ^= rows_[static_cast<std::size_t>(i)];
    return w;
}

int BlockCode::nearest(std::uint64_t word, int max_errors, unsigned& data) const {
    // Every codeword in Gray code order: one row changes at a time.
    std::uint64_t w = word;
    unsigned gray = 0;
    int best = weight(w);
    unsigned best_data = 0;
    const unsigned total = 1u << k_;
    for (unsigned i = 1; i < total && best > 0; ++i) {
        int bit = 0;
        while (!(i >> bit & 1)) ++bit;
        gray ^= 1u << bit;
        w ^= rows_[static_cast<std::size_t>(bit)];
        const int d = weight(w);
        if (d < best) {
            best = d;
            best_data = gray;
        }
    }
    if (best > max_errors) return -1;
    data = best_data;
    return best;
}

int BlockCode::fixOne(std::uint64_t& word) const {
    const int parity = n_ - k_;
    const std::uint64_t mask = (std::uint64_t(1) << parity) - 1;
    const std::uint64_t s = (encode(static_cast<unsigned>(word >> parity)) ^ word) & mask;
    if (!s) return 0;
    if (weight(s) == 1) {
        word ^= s;
        return 1;
    }
    for (int i = 0; i < k_; ++i)
        if ((rows_[static_cast<std::size_t>(i)] & mask) == s) {
            word ^= std::uint64_t(1) << (parity + i);
            return 1;
        }
    return -1;
}

namespace {
const std::uint64_t kGolayPoly = 0xC75;            // x^11+x^10+x^6+x^5+x^4+x^2+1
const std::uint64_t kBchPoly = 0xCD930BDD3B2BULL;  // octal 6331141367235453
const std::uint64_t kResiduePoly = 0x139;          // x^8+x^5+x^4+x^3+1
const std::uint64_t kHammingPoly = 0x13;           // x^4+x+1
const std::uint64_t kHamming7Poly = 0xB;           // x^3+x+1
const unsigned kHamming10Rows[6] = {0xE, 0xD, 0xB, 0x7, 0x3, 0xC};
// EN 300 392-2, 8.2.3.2: the 16 check bits of each of the 14 bits.
const unsigned kReedMullerRows[14] = {0x9B60, 0x2DE0, 0xFC20, 0xE03C, 0x983A, 0x5436, 0x2C2E,
                                      0xFFDF, 0x8339, 0x42B5, 0x21AD, 0x1273, 0x096B, 0x04E7};
}  // namespace

const BlockCode& golay24() { static const BlockCode c(24, 12, kGolayPoly, true); return c; }
const BlockCode& golay20() { static const BlockCode c(20, 8, kGolayPoly, true); return c; }
const BlockCode& golay18() { static const BlockCode c(18, 6, kGolayPoly, true); return c; }
const BlockCode& bch63() { static const BlockCode c(63, 16, kBchPoly, false); return c; }
const BlockCode& residue16() { static const BlockCode c(16, 7, kResiduePoly, true); return c; }
const BlockCode& hamming15() { static const BlockCode c(15, 11, kHammingPoly, false); return c; }
const BlockCode& hamming13() { static const BlockCode c(13, 9, kHammingPoly, false); return c; }
const BlockCode& hamming16() { static const BlockCode c(16, 11, kHammingPoly, true); return c; }
const BlockCode& hamming7() { static const BlockCode c(7, 4, kHamming7Poly, false); return c; }
const BlockCode& hamming10() { static const BlockCode c(10, 6, kHamming10Rows); return c; }
const BlockCode& reedMuller30() { static const BlockCode c(30, 14, kReedMullerRows); return c; }

// ---- Reed-Solomon ------------------------------------------------------------------

ReedSolomon::ReedSolomon(int bits, unsigned poly, int n, int k) : n_(n), k_(k), order_((1 << bits) - 1) {
    exp_.assign(static_cast<std::size_t>(2 * order_), 0);
    log_.assign(static_cast<std::size_t>(order_ + 1), 0);
    unsigned v = 1;
    for (int i = 0; i < order_; ++i) {
        exp_[i] = exp_[i + order_] = static_cast<int>(v);
        log_[v] = i;
        v <<= 1;
        if (v >> bits & 1) v ^= poly;
    }
    gen_.assign(1, 1);   // highest power first
    for (int r = 1; r <= n - k; ++r) {
        std::vector<int> next(gen_);
        next.push_back(0);
        for (std::size_t i = 0; i < gen_.size(); ++i) next[i + 1] ^= mul(gen_[i], exp_[r]);
        gen_.swap(next);
    }
}

void ReedSolomon::encode(std::vector<int>& data) const {
    std::vector<int> rem(data);
    rem.resize(static_cast<std::size_t>(n_), 0);
    for (int i = 0; i < k_; ++i) {
        const int lead = rem[i];
        for (std::size_t j = 0; lead && j < gen_.size(); ++j) rem[i + j] ^= mul(gen_[j], lead);
    }
    data.insert(data.end(), rem.begin() + k_, rem.end());
}

int ReedSolomon::decode(std::vector<int>& word) const {
    const int checks = n_ - k_;
    if (word.size() != static_cast<std::size_t>(n_)) return -1;
    std::vector<int> syn(static_cast<std::size_t>(checks));
    bool clean = true;
    for (int r = 0; r < checks; ++r) {
        int s = 0;
        for (int i = 0; i < n_; ++i) s = mul(s, exp_[r + 1]) ^ word[i];
        syn[r] = s;
        clean = clean && s == 0;
    }
    if (clean) return 0;
    // Berlekamp-Massey: the error locator, lowest power first.
    std::vector<int> loc(1, 1), prev(1, 1);
    int errors = 0, shift = 1, prev_disc = 1;
    for (int r = 0; r < checks; ++r) {
        int d = syn[r];
        for (int i = 1; i <= errors && i < static_cast<int>(loc.size()); ++i) d ^= mul(loc[i], syn[r - i]);
        if (!d) {
            ++shift;
            continue;
        }
        const std::vector<int> old(loc);
        const int scale = mul(d, exp_[order_ - log_[prev_disc]]);
        if (loc.size() < prev.size() + shift) loc.resize(prev.size() + shift, 0);
        for (std::size_t i = 0; i < prev.size(); ++i) loc[i + shift] ^= mul(scale, prev[i]);
        if (2 * errors <= r) {
            errors = r + 1 - errors;
            prev = old;
            prev_disc = d;
            shift = 1;
        } else {
            ++shift;
        }
    }
    if (errors > checks / 2) return -1;
    // Chien and Forney, over the positions of the shortened code only.
    std::vector<int> omega(static_cast<std::size_t>(checks), 0);
    for (int i = 0; i < checks; ++i)
        for (int j = 0; j <= i && j < static_cast<int>(loc.size()); ++j) omega[i] ^= mul(loc[j], syn[i - j]);
    std::vector<int> fixed(word);
    int found = 0;
    for (int i = 0; i < n_; ++i) {
        const int inv = (order_ - (n_ - 1 - i) % order_) % order_;   // log of the locator's root
        int value = 0, slope = 0, top = 0;
        for (std::size_t j = 0; j < loc.size(); ++j) {
            const int term = mul(loc[j], exp_[(static_cast<int>(j) * inv) % order_]);
            value ^= term;
            if (j & 1) slope ^= term;   // x times the derivative
        }
        if (value) continue;
        if (!slope) return -1;
        for (std::size_t j = 0; j < omega.size(); ++j) top ^= mul(omega[j], exp_[(static_cast<int>(j) * inv) % order_]);
        // magnitude = omega(1/X) / locator'(1/X); slope = locator'(1/X) / X
        fixed[i] ^= mul(mul(top, exp_[(order_ - log_[slope]) % order_]), exp_[inv]);
        ++found;
    }
    if (found != errors) return -1;
    for (int r = 0; r < checks; ++r) {
        int s = 0;
        for (int i = 0; i < n_; ++i) s = mul(s, exp_[r + 1]) ^ fixed[i];
        if (s) return -1;
    }
    word.swap(fixed);
    return found;
}

namespace {
const unsigned kGf64Poly = 0x43;     // x^6+x+1
const unsigned kGf256Poly = 0x11D;   // x^8+x^4+x^3+x^2+1
}
const ReedSolomon& rs36() { static const ReedSolomon c(6, kGf64Poly, 36, 20); return c; }
const ReedSolomon& rs24_12() { static const ReedSolomon c(6, kGf64Poly, 24, 12); return c; }
const ReedSolomon& rs24_16() { static const ReedSolomon c(6, kGf64Poly, 24, 16); return c; }
const ReedSolomon& rs12() { static const ReedSolomon c(8, kGf256Poly, 12, 9); return c; }

// ---- The P25 trellis -----------------------------------------------------------------

namespace {
const int kTrellisStates = 4;
const int kTrellisInputs = 49;   // 48 dibits and the flushing one
// Two dibits sent for [the last dibit][this dibit].
const unsigned kTrellisPairs[4][4] = {{0x2, 0xC, 0x1, 0xF}, {0xE, 0x0, 0xD, 0x3}, {0x9, 0x7, 0xA, 0x4}, {0x5, 0xB, 0x6, 0x8}};

// Pairs of dibits written into 4 columns, read column by column: the place
// of dibit i on the air.
int trellisPlace(int i) {
    const int pair = i / 2, column = pair % 4, row = pair / 4;
    const int kFirstColumn = 13, kColumn = 12;
    return 2 * ((column ? kFirstColumn + (column - 1) * kColumn : 0) + row) + i % 2;
}
}  // namespace

Bits trellisEncode(const Bits& data) {
    std::vector<unsigned> air(kTrellisDibits, 0);
    unsigned state = 0;
    for (int i = 0; i < kTrellisInputs; ++i) {
        const unsigned in = bitsValue(data, static_cast<std::size_t>(2 * i), 2);
        const unsigned pair = kTrellisPairs[state][in];
        air[trellisPlace(2 * i)] = pair >> 2;
        air[trellisPlace(2 * i + 1)] = pair & 3;
        state = in;
    }
    Bits out;
    for (std::size_t i = 0; i < air.size(); ++i) putBits(out, air[i], 2);
    return out;
}

Bits trellisDecode(const float* soft) {
    const float kFar = 1e9f;
    float cost[kTrellisStates] = {0, kFar, kFar, kFar};
    unsigned char from[kTrellisInputs][kTrellisStates];
    for (int i = 0; i < kTrellisInputs; ++i) {
        const float a = soft[trellisPlace(2 * i)], b = soft[trellisPlace(2 * i + 1)];
        float next[kTrellisStates] = {kFar * 2, kFar * 2, kFar * 2, kFar * 2};
        for (int s = 0; s < kTrellisStates; ++s)
            for (int in = 0; in < kTrellisStates; ++in) {
                const unsigned pair = kTrellisPairs[s][in];
                const float da = a - levelOf(pair >> 2), db = b - levelOf(pair & 3), c = cost[s] + da * da + db * db;
                if (c < next[in]) {
                    next[in] = c;
                    from[i][in] = static_cast<unsigned char>(s);
                }
            }
        std::copy(next, next + kTrellisStates, cost);
    }
    // The flushing dibit leaves state 0.
    Bits out(2 * kTrellisInputs);
    int state = 0;
    for (int i = kTrellisInputs; i-- > 0;) {
        out[2 * i] = static_cast<unsigned char>(state >> 1);
        out[2 * i + 1] = static_cast<unsigned char>(state & 1);
        state = from[i][state];
    }
    out.resize(2 * (kTrellisInputs - 1));
    return out;
}

int levelOf(unsigned dibit) {
    const int kLevels[4] = {1, 3, -1, -3};
    return kLevels[dibit & 3];
}

unsigned dibitOf(float v) { return v >= 2 ? 1u : v >= 0 ? 0u : v >= -2 ? 2u : 3u; }

// ---- FourLevelRx ---------------------------------------------------------------------

FourLevelRx::FourLevelRx(Pulse pulse, double inner_hz, const std::vector<std::uint64_t>& sync48) : inner_hz_(inner_hz), whole_turns_(pulse == IntegrateSymbol) {
    for (std::size_t s = 0; s < sync48.size(); ++s) {
        std::vector<float> v(kSyncSymbols);
        for (int i = 0; i < kSyncSymbols; ++i)
            v[i] = static_cast<float>(levelOf(static_cast<unsigned>(sync48[s] >> (2 * (kSyncSymbols - 1 - i)) & 3)));
        syncs_.push_back(v);
    }
    wide_ = lowPass(kChannelTaps, kWideHz, kFourLevelRate);
    narrow_ = lowPass(kChannelTaps, kNarrowHz, kFourLevelRate);
    pulse_ = pulse == IntegrateSymbol ? std::vector<float>(kSps, 1.0f / kSps)
                                      : rootRaisedCosine(kDmrRolloff, kSps, kDmrPulseSymbols);
    reset();
}

void FourLevelRx::reset() {
    following_ = false;
    nco_hz_ = phase_ = 0;
    line_.assign(2 * kChannelTaps, cf());
    nco_line_.assign(kChannelTaps / 2 + 1, 0.0f);
    pulse_line_.assign(2 * pulse_.size(), 0.0f);
    line_at_ = nco_at_ = pulse_at_ = 0;
    last_ = cf();
    base_ = 0;
    y_.clear();
    power_.clear();
}

void FourLevelRx::push(const cf* iq, std::size_t n) {
    const std::vector<float>& h = following_ ? narrow_ : wide_;
    const float to_units = static_cast<float>(kFourLevelRate / (2 * kPi * inner_hz_));
    const double step = -2 * kPi * nco_hz_ / kFourLevelRate;
    for (std::size_t i = 0; i < n; ++i) {
        const cf in = usable(iq[i]) ? iq[i] : cf();
        phase_ = std::fmod(phase_ + step, 2 * kPi);
        const cf x = in * cf(static_cast<float>(std::cos(phase_)), static_cast<float>(std::sin(phase_)));
        line_[line_at_] = line_[line_at_ + kChannelTaps] = x;
        line_at_ = (line_at_ + 1) % kChannelTaps;
        cf v;
        for (int k = 0; k < kChannelTaps; ++k) v += line_[line_at_ + k] * h[k];
        // The NCO as it was when the filter's middle sample came in.
        nco_line_[nco_at_] = static_cast<float>(nco_hz_ / inner_hz_);
        nco_at_ = (nco_at_ + 1) % nco_line_.size();
        const cf turn = v * std::conj(last_);
        last_ = v;
        const float f = std::arg(turn) * to_units + nco_line_[nco_at_];
        pulse_line_[pulse_at_] = pulse_line_[pulse_at_ + pulse_.size()] = std::isfinite(f) ? f : 0;
        pulse_at_ = (pulse_at_ + 1) % pulse_.size();
        float y = 0;
        for (std::size_t k = 0; k < pulse_.size(); ++k) y += pulse_line_[pulse_at_ + k] * pulse_[k];
        // Where noise takes the carrier through zero the sum is a turn off.
        if (whole_turns_ && following_) {
            const float middle = static_cast<float>(nco_hz_ / inner_hz_);
            y = unslipped(y, middle);
        }
        y_.push_back(y);
        power_.push_back(std::norm(v));
    }
    if (y_.size() > kMaxFourLevel) discard(end() - static_cast<long long>(kMaxFourLevel / 2));
}

void FourLevelRx::discard(long long before) {
    const long long n = std::min(std::max(0LL, before - base_), static_cast<long long>(y_.size()));
    y_.erase(y_.begin(), y_.begin() + static_cast<std::ptrdiff_t>(n));
    power_.erase(power_.begin(), power_.begin() + static_cast<std::ptrdiff_t>(n));
    base_ += n;
}

double FourLevelRx::correlate(long long last, int sync, double* mean, double* level) const {
    const long long first = last - (kSyncSymbols - 1) * kSps - base_;
    if (first < 0 || last >= end()) return -1;
    const std::vector<float>& s = syncs_[static_cast<std::size_t>(sync)];
    float sy = 0, ss = 0, sum_y = 0, yy = 0, sum_s = 0;
    for (int i = 0; i < kSyncSymbols; ++i) {
        const float y = y_[static_cast<std::size_t>(first + i * kSps)];
        sy += s[i] * y;
        ss += s[i] * s[i];
        yy += y * y;
        sum_y += y;
        sum_s += s[i];
    }
    const double my = sum_y / kSyncSymbols, ms = sum_s / kSyncSymbols;
    const double cov = sy - kSyncSymbols * my * ms, vs = ss - kSyncSymbols * ms * ms, vy = yy - kSyncSymbols * my * my;
    if (vy <= 1e-9) return -1;
    if (level) *level = cov / vs;
    if (mean) *mean = my - cov / vs * ms;
    return cov / std::sqrt(vs * vy);
}

bool FourLevelRx::near(double position, int window, double min_corr, Hit& hit) const {
    const long long middle = static_cast<long long>(std::floor(position + 0.5));
    double best = min_corr;
    long long where = 0;
    int sync = -1;
    for (std::size_t s = 0; s < syncs_.size(); ++s)
        for (long long p = middle - window; p <= middle + window; ++p) {
            const double c = correlate(p, static_cast<int>(s), 0, 0);
            if (c > best) {
                best = c;
                where = p;
                sync = static_cast<int>(s);
            }
        }
    if (sync < 0) return false;
    double mean = 0, level = 1;
    correlate(where, sync, &mean, &level);
    if (level < kMinLevel || level > kMaxLevel || std::fabs(mean * inner_hz_) > kMaxOffsetHz) return false;
    // Between the samples: a parabola through the three highest.
    const double a = correlate(where - 1, sync, 0, 0), c = correlate(where + 1, sync, 0, 0), bend = a - 2 * best + c;
    double shift = a > -1 && c > -1 && bend < -1e-9 ? 0.5 * (a - c) / bend : 0;
    shift = std::max(-0.5, std::min(0.5, shift));
    hit.sync = sync;
    hit.position = where + shift;
    hit.level = level;
    hit.offset = mean;
    hit.correlation = best;
    return true;
}

bool FourLevelRx::find(long long from, double min_corr, Hit& hit) const {
    const long long first = std::max(from, base_ + (kSyncSymbols - 1) * kSps);
    for (long long p = first; p + kPeakGuard + 1 < end(); ++p)
        for (std::size_t s = 0; s < syncs_.size(); ++s)
            if (correlate(p, static_cast<int>(s), 0, 0) >= min_corr && near(static_cast<double>(p + kPeakGuard / 2), kPeakGuard / 2, min_corr, hit))
                return true;
    return false;
}

double FourLevelRx::at(double position) const {
    const double p = position - static_cast<double>(base_);
    const long long i = static_cast<long long>(std::floor(p));
    if (i < 1 || i + 2 >= static_cast<long long>(y_.size())) return 0;
    return between(&y_[static_cast<std::size_t>(i - 1)], static_cast<float>(p - i));
}

bool FourLevelRx::symbols(double position, int count, Hit& h, std::vector<float>& out) const {
    if (position < base_ + 1 || position + (count - 1) * kSps + 2 >= end() || h.level <= 0) return false;
    std::vector<float> raw(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) raw[i] = static_cast<float>(at(position + i * kSps));
    double level = h.level, offset = h.offset;
    for (int i = 0; whole_turns_ && i < count; ++i)
        raw[i] = unslipped(raw[i], static_cast<float>(offset));
    for (int pass = 0; pass < kFitPasses; ++pass) {
        double sd = 0, sr = 0, dd = 0, dr = 0;
        for (int i = 0; i < count; ++i) {
            const double d = levelOf(dibitOf(static_cast<float>((raw[i] - offset) / level)));
            sd += d;
            sr += raw[i];
            dd += d * d;
            dr += d * raw[i];
        }
        const double var = dd - sd * sd / count;
        if (var < count) break;   // nearly all symbols alike: nothing to fit
        const double l = (dr - sd * sr / count) / var;
        if (l < kMinLevel || l > kMaxLevel) break;
        level = l;
        offset = (sr - l * sd) / count;
    }
    out.resize(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) out[i] = static_cast<float>((raw[i] - offset) / level);
    h.level = level;
    h.offset = offset;
    return true;
}

void FourLevelRx::follow(double offset_hz) {
    following_ = true;
    nco_hz_ = std::max(-kMaxOffsetHz, std::min(kMaxOffsetHz, offset_hz));
}

void FourLevelRx::unfollow() {
    following_ = false;
    nco_hz_ = 0;
}

double FourLevelRx::snrDb(long long from, long long to) const {
    const long long a = std::max(from, base_), b = std::min(to, end());
    if (b - a < kSyncSymbols) return 0;
    // Moments: E|x|^2 = S + N, E|x|^4 = S^2 + 4 S N + 2 N^2.
    double m2 = 0, m4 = 0;
    for (long long i = a; i < b; ++i) {
        const double p = power_[static_cast<std::size_t>(i - base_)];
        m2 += p;
        m4 += p * p;
    }
    m2 /= static_cast<double>(b - a);
    m4 /= static_cast<double>(b - a);
    const double s = std::sqrt(std::max(0.0, 2 * m2 * m2 - m4)), noise = std::max(m2 - s, m2 * 1e-5);
    return s > 0 ? 10 * std::log10(s / noise) : 0;
}

// ---- Pi4Rx ---------------------------------------------------------------------------

namespace {
// 00: +45, 01: +135, 10: -45, 11: -135 degrees.
cf phaseOf(unsigned dibit) {
    const float r = static_cast<float>(std::sqrt(0.5));
    return cf(dibit & 1 ? -r : r, dibit & 2 ? -r : r);
}
}  // namespace

Pi4Rx::Pi4Rx(const Bits& training) : filter_(rootRaisedCosine(kTetraRolloff, kPi4Sps, kTetraPulseSymbols)) {
    for (std::size_t i = 0; i + 1 < training.size(); i += 2) reference_.push_back(phaseOf(bitsValue(training, i, 2)));
    reset();
}

void Pi4Rx::reset() {
    base_ = 0;
    x_.clear();
    z_.clear();
}

int Pi4Rx::margin() { return kPi4Sps * (kTetraPulseSymbols / 2 + kTimingMargin + 2); }

void Pi4Rx::push(const cf* iq, std::size_t n) {
    for (std::size_t i = 0; i < n; ++i) x_.push_back(usable(iq[i]) ? iq[i] : cf());
    if (x_.size() > kMaxPi4) discard(end() - static_cast<long long>(kMaxPi4 / 2));
    // z_[i] is centred on x_[i]; it lags by half the filter.
    const std::size_t half = filter_.size() / 2;
    while (z_.size() + half < x_.size()) {
        const std::size_t c = z_.size();
        cf v;
        if (c >= half)
            for (std::size_t k = 0; k < filter_.size(); ++k) v += x_[c - half + k] * filter_[k];
        z_.push_back(v);
    }
}

void Pi4Rx::discard(long long before) {
    const long long n = std::min(std::max(0LL, before - base_), static_cast<long long>(z_.size()));
    x_.erase(x_.begin(), x_.begin() + static_cast<std::ptrdiff_t>(n));
    z_.erase(z_.begin(), z_.begin() + static_cast<std::ptrdiff_t>(n));
    base_ += n;
}

bool Pi4Rx::find(long long& from, double min_corr, Hit& hit) const {
    const long long span = static_cast<long long>(reference_.size()) * kPi4Sps, ready = base_ + static_cast<long long>(z_.size());
    from = std::max(from, base_ + span);
    const int kGuard = 3;
    double best = 0;
    long long where = -1;
    for (; from + kGuard < ready; ++from) {
        cf sum;
        float all = 0;
        const cf* z = &z_[static_cast<std::size_t>(from - span - base_)];
        for (std::size_t k = 0; k < reference_.size(); ++k) {
            const cf d = z[(k + 1) * kPi4Sps] * std::conj(z[k * kPi4Sps]);
            sum += d * std::conj(reference_[k]);
            all += std::abs(d);
        }
        const double c = all > 0 ? std::abs(sum) / all : 0;
        if (c >= min_corr && c > best) {
            best = c;
            where = from;
            hit.position = static_cast<double>(from);
            hit.offsetHz = std::arg(sum) / (2 * kPi) * kPi4Baud;
            hit.correlation = c;
        }
        if (where >= 0 && from - where >= kGuard) {
            ++from;
            return true;
        }
    }
    if (where >= 0) from = where;   // its neighbourhood is not in yet
    return false;
}

// The burst at `position`: the carrier turned out, filtered at every
// sample, the symbol clock from the squared envelope's line at the symbol
// rate, the rest of the carrier offset from the fourth power of the phase
// changes (all of them give -1).
bool Pi4Rx::burst(double position, double offset_hz, int symbols, Burst& b) const {
    const int half = static_cast<int>(filter_.size()) / 2, extra = kTimingMargin * kPi4Sps;
    const long long first = static_cast<long long>(std::floor(position + 0.5)) - kPi4Sps - extra;
    const int count = (symbols + 1) * kPi4Sps + 2 * extra;
    if (first - half < base_ || first + count + half >= end()) return false;
    std::vector<cf> in(static_cast<std::size_t>(count + 2 * half)), z(static_cast<std::size_t>(count));
    const double step = -2 * kPi * offset_hz / kPi4Rate;
    for (std::size_t i = 0; i < in.size(); ++i) {
        const double a = std::fmod(step * static_cast<double>(i), 2 * kPi);
        in[i] = x_[static_cast<std::size_t>(first - half - base_) + i] * cf(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
    }
    for (int i = 0; i < count; ++i) {
        cf v;
        for (std::size_t k = 0; k < filter_.size(); ++k) v += in[static_cast<std::size_t>(i) + k] * filter_[k];
        z[static_cast<std::size_t>(i)] = v;
    }
    float quarter[kPi4Sps] = {0, 0, 0, 0};
    for (int i = extra; i < count - extra; ++i) quarter[i % kPi4Sps] += std::norm(z[static_cast<std::size_t>(i)]);
    const cf line(quarter[0] - quarter[2], -(quarter[1] - quarter[3]));
    const double wanted = position - static_cast<double>(first);
    double shift = std::fmod(-std::arg(line) / (2 * kPi) * kPi4Sps - wanted, static_cast<double>(kPi4Sps));
    if (!std::isfinite(shift)) return false;
    if (shift > kPi4Sps / 2.0) shift -= kPi4Sps;
    if (shift < -kPi4Sps / 2.0) shift += kPi4Sps;

    b.position = position + shift;
    b.points.resize(static_cast<std::size_t>(symbols));
    cf last, fourth;
    double radius = 0;
    for (int s = 0; s <= symbols; ++s) {
        const double p = wanted + shift + (s - 1) * kPi4Sps;
        const int i = static_cast<int>(std::floor(p));
        const cf v = between(&z[static_cast<std::size_t>(i - 1)], static_cast<float>(p - i));
        if (s) {
            const cf d = v * std::conj(last);
            const float m = std::abs(d);
            b.points[static_cast<std::size_t>(s - 1)] = d;
            radius += m;
            if (m > 0) {
                const cf u = d / m;
                fourth += u * u * u * u * m;
            }
        }
        last = v;
    }
    if (radius <= 0) return false;
    const float rest = std::arg(-fourth) / 4;
    b.offsetHz = offset_hz + rest / (2 * kPi) * kPi4Baud;
    const cf turn = std::polar(static_cast<float>(symbols / radius), -rest);
    double spread = 0;
    b.soft.resize(static_cast<std::size_t>(2 * symbols));
    for (int s = 0; s < symbols; ++s) {
        cf& d = b.points[static_cast<std::size_t>(s)];
        d *= turn;
        b.soft[static_cast<std::size_t>(2 * s)] = d.imag();
        b.soft[static_cast<std::size_t>(2 * s + 1)] = d.real();
        const double off = std::atan2(std::fabs(d.imag()), std::fabs(d.real())) - kPi / 4;
        spread += off * off;   // two symbols' phase noise: 1 / SNR
    }
    spread /= symbols;
    b.snrDb = 10 * std::log10(1 / std::max(spread, 1e-5));
    return true;
}

}  // namespace lmr
}  // namespace dec
