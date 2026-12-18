// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Lnav.cpp
//  Layer:  Library libtuiradio-gnss
//
//  What this file does
//  -------------------
//  LNAV parity, the subframe finder, the field decoders with their range
//  checks, and the encoders (Lnav.h).
//
//  How it fits in
//  --------------
//  Tracking channels push bits; the receiver takes subframes.
//
//  Contributing
//  ------------
//  One table of field positions per subframe would be shorter but harder
//  to check against IS-GPS-200's figures; the fields are written out in the
//  figures' order instead.  Every decode path refuses out-of-range values
//  before they are stored (D31).
// ============================================================================
#include "gnss/Lnav.h"

#include <cmath>
#include <cstdlib>

namespace gnss {

namespace {

const int kDataBits = 24;
const std::uint32_t kData24Mask = 0xFFFFFFu;
const int kTowBits = 17;
const long kTowCountLimit = 100800;  // 604800 / 6
const int kMaxMisses = 2;
const double kTimeScale16 = 16.0;     // toe, toc
const double kTimeScale4096 = 4096.0; // toa, tot
// Range checks (D31): values a real satellite never sends.
const double kMinSqrtA = 2500.0, kMaxSqrtA = 8200.0;  // about 6,000 to 67,000 km
const double kMaxEccentricity = 0.1;
const double kMaxOmegaDot = 1e-5;  // rad/s
const int kMinLeap = -50, kMaxLeap = 100;
const int kSubframeTotal = 5;

// The six parity equations (IS-GPS-200 Table 20-XIV): data bits used.
const int kParityBits[6][16] = {
    {1, 2, 3, 5, 6, 10, 11, 12, 13, 14, 17, 18, 20, 23, 0},
    {2, 3, 4, 6, 7, 11, 12, 13, 14, 15, 18, 19, 21, 24, 0},
    {1, 3, 4, 5, 7, 8, 12, 13, 14, 15, 16, 19, 20, 22, 0},
    {2, 4, 5, 6, 8, 9, 13, 14, 15, 16, 17, 20, 21, 23, 0},
    {1, 3, 5, 6, 7, 9, 10, 14, 15, 16, 17, 18, 21, 22, 24, 0},
    {3, 5, 6, 8, 9, 10, 11, 13, 15, 19, 22, 23, 24, 0},
};
// D25, D27, D30 start from D29*; D26, D28, D29 from D30*.
const bool kParityFromD29[6] = {true, false, true, false, false, true};

std::uint32_t parityOf(std::uint32_t data24, bool d29Star, bool d30Star) {
    std::uint32_t p = 0;
    for (int k = 0; k < 6; ++k) {
        unsigned v = kParityFromD29[k] ? d29Star : d30Star;
        for (int j = 0; kParityBits[k][j]; ++j) v ^= (data24 >> (kDataBits - kParityBits[k][j])) & 1u;
        p = (p << 1) | (v & 1u);
    }
    return p;
}

// ---- fields of a 10-word subframe (w = 1..10, bit = 1..24)
std::uint32_t getU(const std::uint32_t* d, int w, int bit, int len) {
    return (d[w - 1] >> (kDataBits - bit - len + 1)) & ((1u << len) - 1u);
}

long long signExtend(std::uint64_t v, int len) {
    std::uint64_t sign = 1ull << (len - 1);
    return static_cast<long long>((v ^ sign)) - static_cast<long long>(sign);
}

long long getS(const std::uint32_t* d, int w, int bit, int len) { return signExtend(getU(d, w, bit, len), len); }

// A field split across two words: msbLen bits at (w1, b1), then 24 bits of w1 + 1.
std::uint32_t getSplitU(const std::uint32_t* d, int w1, int b1, int msbLen) {
    return (getU(d, w1, b1, msbLen) << kDataBits) | getU(d, w1 + 1, 1, kDataBits);
}
long long getSplitS(const std::uint32_t* d, int w1, int b1, int msbLen) {
    return signExtend(getSplitU(d, w1, b1, msbLen), msbLen + kDataBits);
}

void putU(std::uint32_t* d, int w, int bit, int len, std::uint64_t v) {
    std::uint32_t mask = ((1u << len) - 1u) << (kDataBits - bit - len + 1);
    d[w - 1] = (d[w - 1] & ~mask) | ((static_cast<std::uint32_t>(v) << (kDataBits - bit - len + 1)) & mask);
}

// Quantises value / scale into a signed or unsigned field; false if it does not fit.
bool quantS(double value, double scale, int len, std::uint64_t& out) {
    double q = std::floor(value / scale + 0.5);
    double lim = std::ldexp(1.0, len - 1);
    if (!(q >= -lim && q < lim)) return false;
    long long qi = static_cast<long long>(q);
    out = static_cast<std::uint64_t>(qi) & ((len == 64) ? ~0ull : ((1ull << len) - 1));
    return true;
}
bool quantU(double value, double scale, int len, std::uint64_t& out) {
    double q = std::floor(value / scale + 0.5);
    if (!(q >= 0 && q < std::ldexp(1.0, len))) return false;
    out = static_cast<std::uint64_t>(q);
    return true;
}
bool putS(std::uint32_t* d, int w, int bit, int len, double value, double scale) {
    std::uint64_t q;
    if (!quantS(value, scale, len, q)) return false;
    putU(d, w, bit, len, q);
    return true;
}
bool putUnsigned(std::uint32_t* d, int w, int bit, int len, double value, double scale) {
    std::uint64_t q;
    if (!quantU(value, scale, len, q)) return false;
    putU(d, w, bit, len, q);
    return true;
}
bool putSplit(std::uint32_t* d, int w1, int b1, int msbLen, double value, double scale, bool isSigned) {
    std::uint64_t q;
    int len = msbLen + kDataBits;
    if (!(isSigned ? quantS(value, scale, len, q) : quantU(value, scale, len, q))) return false;
    putU(d, w1, b1, msbLen, q >> kDataBits);
    putU(d, w1 + 1, 1, kDataBits, q & kData24Mask);
    return true;
}

double p2(int e) { return std::ldexp(1.0, e); }

void copyIn(const std::uint32_t words3to10[8], std::uint32_t d[kWordsPerSubframe]) {
    d[0] = d[1] = 0;
    for (int i = 0; i < 8; ++i) d[i + 2] = words3to10[i] & kData24Mask;
}
void copyOut(const std::uint32_t d[kWordsPerSubframe], std::uint32_t words3to10[8]) {
    for (int i = 0; i < 8; ++i) words3to10[i] = d[i + 2];
}

}  // namespace

bool lnavParity(std::uint32_t word, bool d29Star, bool d30Star, std::uint32_t& data24) {
    std::uint32_t raw = (word >> 6) & kData24Mask;
    std::uint32_t d = d30Star ? (raw ^ kData24Mask) : raw;
    if (parityOf(d, d29Star, d30Star) != (word & 0x3Fu)) return false;
    data24 = d;
    return true;
}

std::uint32_t lnavEncodeWord(std::uint32_t data24, bool d29Star, bool d30Star) {
    data24 &= kData24Mask;
    std::uint32_t raw = d30Star ? (data24 ^ kData24Mask) : data24;
    return (raw << 6) | parityOf(data24, d29Star, d30Star);
}

std::uint32_t lnavEncodeWordZeroTail(std::uint32_t data24, bool d29Star, bool d30Star) {
    std::uint32_t w = 0;
    for (std::uint32_t t = 0; t < 4; ++t) {
        w = lnavEncodeWord((data24 & ~3u) | t, d29Star, d30Star);
        if ((w & 3u) == 0) break;
    }
    return w;
}

LnavSubframe::LnavSubframe() : id(0), towCount(0), msStart(0) {
    for (int i = 0; i < kWordsPerSubframe; ++i) data[i] = 0;
}

int lnavSvId(const LnavSubframe& sf) { return static_cast<int>(getU(sf.data, 3, 3, 6)); }

// ---- the subframe finder
LnavDecoder::LnavDecoder() { reset(); }

void LnavDecoder::reset() {
    bits_.clear();
    ms_.clear();
    out_.clear();
    synced_ = false;
    next_ = 0;
    misses_ = 0;
    parityFailures_ = subframes_ = 0;
}

// No polarity search: the PLL's 180 degree ambiguity inverts every bit, the
// previous word's D29* D30* included, and the parity equations give the same
// data and pass for the inverted word (IS-GPS-200 20.3.5.2).
bool LnavDecoder::tryAt(std::size_t start, LnavSubframe& sf) const {
    if (start < 2 || start + kSubframeBits > bits_.size()) return false;
    bool d29 = bits_[start - 2] != 0, d30 = bits_[start - 1] != 0;
    for (int w = 0; w < kWordsPerSubframe; ++w) {
        std::uint32_t word = 0;
        for (int b = 0; b < kWordBits; ++b) word = (word << 1) | bits_[start + w * kWordBits + b];
        std::uint32_t data;
        if (!lnavParity(word, d29, d30, data)) return false;
        sf.data[w] = data;
        d29 = ((word >> 1) & 1u) != 0;
        d30 = (word & 1u) != 0;
    }
    if ((sf.data[0] >> (kDataBits - 8)) != kLnavPreamble) return false;
    sf.id = static_cast<int>(getU(sf.data, 2, 20, 3));
    sf.towCount = static_cast<long>(getU(sf.data, 2, 1, kTowBits));
    if (sf.id < 1 || sf.id > kSubframeTotal || sf.towCount >= kTowCountLimit) return false;
    sf.msStart = ms_[start];
    return true;
}

void LnavDecoder::push(bool bit, long long msIndex) {
    bits_.push_back(bit ? 1 : 0);
    ms_.push_back(msIndex);
    LnavSubframe sf;
    if (!synced_) {
        while (bits_.size() > static_cast<std::size_t>(kSubframeBits + 2)) {
            bits_.pop_front();
            ms_.pop_front();
        }
        if (bits_.size() < static_cast<std::size_t>(kSubframeBits + 2)) return;
        std::size_t s = bits_.size() - kSubframeBits;
        if (tryAt(s, sf)) {
            synced_ = true;
            misses_ = 0;
            out_.push_back(sf);
            ++subframes_;
            next_ = s + kSubframeBits;
        }
    } else if (bits_.size() >= next_ + kSubframeBits) {
        if (tryAt(next_, sf)) {
            out_.push_back(sf);
            ++subframes_;
            misses_ = 0;
        } else {
            ++parityFailures_;
            if (++misses_ >= kMaxMisses) synced_ = false;
        }
        next_ += kSubframeBits;
    }
    if (synced_ && next_ > 2) {
        std::size_t drop = next_ - 2;
        for (std::size_t i = 0; i < drop; ++i) {
            bits_.pop_front();
            ms_.pop_front();
        }
        next_ = 2;
    }
}

bool LnavDecoder::take(LnavSubframe& sf) {
    if (out_.empty()) return false;
    sf = out_.front();
    out_.pop_front();
    return true;
}

// ---- fields
int lnavWeek(const LnavSubframe& sf1) { return static_cast<int>(getU(sf1.data, 3, 1, 10)); }

int resolveWeek(int truncated, int modulus, int weekHint) {
    if (weekHint <= 0) return truncated;
    double k = std::floor((weekHint - truncated) / static_cast<double>(modulus) + 0.5);
    return truncated + static_cast<int>(k) * modulus;
}

bool decodeEphemeris(int prn, const LnavSubframe sf[3], int weekHint, Ephemeris& eph) {
    if (sf[0].id != 1 || sf[1].id != 2 || sf[2].id != 3) return false;
    const std::uint32_t* a = sf[0].data;
    const std::uint32_t* b = sf[1].data;
    const std::uint32_t* c = sf[2].data;
    Ephemeris e;
    e.prn = prn;
    e.week = resolveWeek(static_cast<int>(getU(a, 3, 1, 10)), kWeekRollover, weekHint);
    e.ura = static_cast<int>(getU(a, 3, 13, 4));
    e.health = static_cast<int>(getU(a, 3, 17, 6));
    e.iodc = static_cast<int>((getU(a, 3, 23, 2) << 8) | getU(a, 8, 1, 8));
    e.tgd = getS(a, 7, 17, 8) * p2(-31);
    e.toc = getU(a, 8, 9, 16) * kTimeScale16;
    e.af2 = getS(a, 9, 1, 8) * p2(-55);
    e.af1 = getS(a, 9, 9, 16) * p2(-43);
    e.af0 = getS(a, 10, 1, 22) * p2(-31);

    e.iode = static_cast<int>(getU(b, 3, 1, 8));
    e.crs = getS(b, 3, 9, 16) * p2(-5);
    e.deltaN = getS(b, 4, 1, 16) * p2(-43) * kGpsPi;
    e.m0 = getSplitS(b, 4, 17, 8) * p2(-31) * kGpsPi;
    e.cuc = getS(b, 6, 1, 16) * p2(-29);
    e.e = getSplitU(b, 6, 17, 8) * p2(-33);
    e.cus = getS(b, 8, 1, 16) * p2(-29);
    e.sqrtA = getSplitU(b, 8, 17, 8) * p2(-19);
    e.toe = getU(b, 10, 1, 16) * kTimeScale16;
    e.fitFlag = getU(b, 10, 17, 1) != 0;

    e.cic = getS(c, 3, 1, 16) * p2(-29);
    e.omega0 = getSplitS(c, 3, 17, 8) * p2(-31) * kGpsPi;
    e.cis = getS(c, 5, 1, 16) * p2(-29);
    e.i0 = getSplitS(c, 5, 17, 8) * p2(-31) * kGpsPi;
    e.crc = getS(c, 7, 1, 16) * p2(-5);
    e.omega = getSplitS(c, 7, 17, 8) * p2(-31) * kGpsPi;
    e.omegaDot = getS(c, 9, 1, 24) * p2(-43) * kGpsPi;
    int iode3 = static_cast<int>(getU(c, 10, 1, 8));
    e.idot = getS(c, 10, 9, 14) * p2(-43) * kGpsPi;

    if (e.iode != iode3 || (e.iodc & 0xFF) != e.iode) return false;
    if (!(e.sqrtA >= kMinSqrtA && e.sqrtA <= kMaxSqrtA)) return false;
    if (!(e.e < kMaxEccentricity)) return false;
    if (!(e.toe < kWeekSeconds && e.toc < kWeekSeconds)) return false;
    if (!(std::fabs(e.omegaDot) < kMaxOmegaDot)) return false;
    if (!(e.i0 > 0)) return false;  // every GNSS orbit here is prograde, inclined
    e.valid = true;
    eph = e;
    return true;
}

bool decodeAlmanac(const LnavSubframe& sf, int weekHint, Almanac& alm) {
    if (sf.id != 4 && sf.id != 5) return false;
    const std::uint32_t* d = sf.data;
    int sv = lnavSvId(sf);
    if (sv < kGpsFirst || sv > kGpsLast) return false;
    Almanac a;
    a.prn = sv;
    a.e = getU(d, 3, 9, 16) * p2(-21);
    a.toa = getU(d, 4, 1, 8) * kTimeScale4096;
    a.inclination = (0.30 + getS(d, 4, 9, 16) * p2(-19)) * kGpsPi;
    a.omegaDot = getS(d, 5, 1, 16) * p2(-38) * kGpsPi;
    a.health = static_cast<int>(getU(d, 5, 17, 8));
    a.sqrtA = getU(d, 6, 1, 24) * p2(-11);
    a.omega0 = getS(d, 7, 1, 24) * p2(-23) * kGpsPi;
    a.omega = getS(d, 8, 1, 24) * p2(-23) * kGpsPi;
    a.m0 = getS(d, 9, 1, 24) * p2(-23) * kGpsPi;
    std::uint32_t af0 = (getU(d, 10, 1, 8) << 3) | getU(d, 10, 20, 3);
    a.af0 = signExtend(af0, 11) * p2(-20);
    a.af1 = getS(d, 10, 9, 11) * p2(-38);
    a.week = weekHint;
    if (!(a.sqrtA >= kMinSqrtA && a.sqrtA <= kMaxSqrtA) || !(a.e < kMaxEccentricity) || !(a.toa < kWeekSeconds))
        return false;
    if (!(std::fabs(a.omegaDot) < kMaxOmegaDot)) return false;
    a.valid = true;
    alm = a;
    return true;
}

bool decodeIonoUtc(const LnavSubframe& sf, Iono& iono, Utc& utc) {
    if (sf.id != 4 || lnavSvId(sf) != kSvIdIonoUtc) return false;
    const std::uint32_t* d = sf.data;
    Iono io;
    io.alpha[0] = getS(d, 3, 9, 8) * p2(-30);
    io.alpha[1] = getS(d, 3, 17, 8) * p2(-27);
    io.alpha[2] = getS(d, 4, 1, 8) * p2(-24);
    io.alpha[3] = getS(d, 4, 9, 8) * p2(-24);
    io.beta[0] = getS(d, 4, 17, 8) * p2(11);
    io.beta[1] = getS(d, 5, 1, 8) * p2(14);
    io.beta[2] = getS(d, 5, 9, 8) * p2(16);
    io.beta[3] = getS(d, 5, 17, 8) * p2(16);
    io.valid = true;
    Utc u;
    u.a1 = getS(d, 6, 1, 24) * p2(-50);
    u.a0 = static_cast<double>(signExtend((static_cast<std::uint64_t>(getU(d, 7, 1, 24)) << 8) | getU(d, 8, 1, 8), 32)) * p2(-30);
    u.tot = getU(d, 8, 9, 8) * kTimeScale4096;
    u.wnt = static_cast<int>(getU(d, 8, 17, 8));
    u.leap = static_cast<int>(getS(d, 9, 1, 8));
    u.wnlsf = static_cast<int>(getU(d, 9, 9, 8));
    u.dn = static_cast<int>(getU(d, 9, 17, 8));
    u.leapFuture = static_cast<int>(getS(d, 10, 1, 8));
    if (u.leap < kMinLeap || u.leap > kMaxLeap || u.leapFuture < kMinLeap || u.leapFuture > kMaxLeap) return false;
    u.valid = true;
    iono = io;
    utc = u;
    return true;
}

EphemerisAssembler::EphemerisAssembler() : refused_(0) { reset(); }

void EphemerisAssembler::reset() {
    for (int i = 0; i < 3; ++i) have_[i] = false;
}

bool EphemerisAssembler::add(int prn, const LnavSubframe& sf, int weekHint, Ephemeris& eph) {
    if (sf.id < 1 || sf.id > 3) return false;
    sf_[sf.id - 1] = sf;
    have_[sf.id - 1] = true;
    if (!(have_[0] && have_[1] && have_[2])) return false;
    // The three must come from one upload: within 30 s of each other.
    long t0 = sf_[0].towCount;
    for (int i = 1; i < 3; ++i) {
        long d = std::labs(sf_[i].towCount - t0);
        if (d > kSubframeTotal) return false;
    }
    if (!decodeEphemeris(prn, sf_, weekHint, eph)) {
        ++refused_;
        return false;
    }
    return true;
}

// ---- encoders
void lnavFrame(int id, long towCount, const std::uint32_t words3to10[8], LnavSubframe& sf) {
    copyIn(words3to10, sf.data);
    putU(sf.data, 1, 1, 8, kLnavPreamble);
    putU(sf.data, 2, 1, kTowBits, static_cast<std::uint32_t>(towCount));
    putU(sf.data, 2, 20, 3, static_cast<std::uint32_t>(id));
    sf.id = id;
    sf.towCount = towCount;
}

bool encodeEphemeris(const Ephemeris& e, std::uint32_t sf1[8], std::uint32_t sf2[8], std::uint32_t sf3[8]) {
    std::uint32_t a[kWordsPerSubframe] = {0}, b[kWordsPerSubframe] = {0}, c[kWordsPerSubframe] = {0};
    bool ok = true;
    putU(a, 3, 1, 10, static_cast<std::uint32_t>(e.week % kWeekRollover));
    putU(a, 3, 13, 4, static_cast<std::uint32_t>(e.ura));
    putU(a, 3, 17, 6, static_cast<std::uint32_t>(e.health));
    putU(a, 3, 23, 2, static_cast<std::uint32_t>(e.iodc >> 8));
    ok = ok && putS(a, 7, 17, 8, e.tgd, p2(-31));
    putU(a, 8, 1, 8, static_cast<std::uint32_t>(e.iodc & 0xFF));
    ok = ok && putUnsigned(a, 8, 9, 16, e.toc, kTimeScale16);
    ok = ok && putS(a, 9, 1, 8, e.af2, p2(-55));
    ok = ok && putS(a, 9, 9, 16, e.af1, p2(-43));
    ok = ok && putS(a, 10, 1, 22, e.af0, p2(-31));

    putU(b, 3, 1, 8, static_cast<std::uint32_t>(e.iode));
    ok = ok && putS(b, 3, 9, 16, e.crs, p2(-5));
    ok = ok && putS(b, 4, 1, 16, e.deltaN / kGpsPi, p2(-43));
    ok = ok && putSplit(b, 4, 17, 8, e.m0 / kGpsPi, p2(-31), true);
    ok = ok && putS(b, 6, 1, 16, e.cuc, p2(-29));
    ok = ok && putSplit(b, 6, 17, 8, e.e, p2(-33), false);
    ok = ok && putS(b, 8, 1, 16, e.cus, p2(-29));
    ok = ok && putSplit(b, 8, 17, 8, e.sqrtA, p2(-19), false);
    ok = ok && putUnsigned(b, 10, 1, 16, e.toe, kTimeScale16);
    putU(b, 10, 17, 1, e.fitFlag ? 1 : 0);

    ok = ok && putS(c, 3, 1, 16, e.cic, p2(-29));
    ok = ok && putSplit(c, 3, 17, 8, e.omega0 / kGpsPi, p2(-31), true);
    ok = ok && putS(c, 5, 1, 16, e.cis, p2(-29));
    ok = ok && putSplit(c, 5, 17, 8, e.i0 / kGpsPi, p2(-31), true);
    ok = ok && putS(c, 7, 1, 16, e.crc, p2(-5));
    ok = ok && putSplit(c, 7, 17, 8, e.omega / kGpsPi, p2(-31), true);
    ok = ok && putS(c, 9, 1, 24, e.omegaDot / kGpsPi, p2(-43));
    putU(c, 10, 1, 8, static_cast<std::uint32_t>(e.iode));
    ok = ok && putS(c, 10, 9, 14, e.idot / kGpsPi, p2(-43));
    copyOut(a, sf1);
    copyOut(b, sf2);
    copyOut(c, sf3);
    return ok;
}

bool encodeAlmanac(const Almanac& a, std::uint32_t words[8]) {
    std::uint32_t d[kWordsPerSubframe] = {0};
    bool ok = true;
    putU(d, 3, 1, 2, 1);
    putU(d, 3, 3, 6, static_cast<std::uint32_t>(a.prn));
    ok = ok && putUnsigned(d, 3, 9, 16, a.e, p2(-21));
    ok = ok && putUnsigned(d, 4, 1, 8, a.toa, kTimeScale4096);
    ok = ok && putS(d, 4, 9, 16, a.inclination / kGpsPi - 0.30, p2(-19));
    ok = ok && putS(d, 5, 1, 16, a.omegaDot / kGpsPi, p2(-38));
    putU(d, 5, 17, 8, static_cast<std::uint32_t>(a.health));
    ok = ok && putUnsigned(d, 6, 1, 24, a.sqrtA, p2(-11));
    ok = ok && putS(d, 7, 1, 24, a.omega0 / kGpsPi, p2(-23));
    ok = ok && putS(d, 8, 1, 24, a.omega / kGpsPi, p2(-23));
    ok = ok && putS(d, 9, 1, 24, a.m0 / kGpsPi, p2(-23));
    std::uint64_t af0 = 0;
    ok = ok && quantS(a.af0, p2(-20), 11, af0);
    putU(d, 10, 1, 8, af0 >> 3);
    putU(d, 10, 20, 3, af0 & 7u);
    ok = ok && putS(d, 10, 9, 11, a.af1, p2(-38));
    copyOut(d, words);
    return ok;
}

bool encodeIonoUtc(const Iono& io, const Utc& u, std::uint32_t words[8]) {
    std::uint32_t d[kWordsPerSubframe] = {0};
    bool ok = true;
    putU(d, 3, 1, 2, 1);
    putU(d, 3, 3, 6, kSvIdIonoUtc);
    ok = ok && putS(d, 3, 9, 8, io.alpha[0], p2(-30));
    ok = ok && putS(d, 3, 17, 8, io.alpha[1], p2(-27));
    ok = ok && putS(d, 4, 1, 8, io.alpha[2], p2(-24));
    ok = ok && putS(d, 4, 9, 8, io.alpha[3], p2(-24));
    ok = ok && putS(d, 4, 17, 8, io.beta[0], p2(11));
    ok = ok && putS(d, 5, 1, 8, io.beta[1], p2(14));
    ok = ok && putS(d, 5, 9, 8, io.beta[2], p2(16));
    ok = ok && putS(d, 5, 17, 8, io.beta[3], p2(16));
    ok = ok && putS(d, 6, 1, 24, u.a1, p2(-50));
    std::uint64_t a0 = 0;
    ok = ok && quantS(u.a0, p2(-30), 32, a0);
    putU(d, 7, 1, 24, a0 >> 8);
    putU(d, 8, 1, 8, a0 & 0xFFu);
    ok = ok && putUnsigned(d, 8, 9, 8, u.tot, kTimeScale4096);
    putU(d, 8, 17, 8, static_cast<std::uint32_t>(u.wnt & 0xFF));
    ok = ok && putS(d, 9, 1, 8, u.leap, 1);
    putU(d, 9, 9, 8, static_cast<std::uint32_t>(u.wnlsf & 0xFF));
    putU(d, 9, 17, 8, static_cast<std::uint32_t>(u.dn & 0xFF));
    ok = ok && putS(d, 10, 1, 8, u.leapFuture, 1);
    copyOut(d, words);
    return ok;
}

void encodeDummyPage(std::uint32_t words[8]) {
    std::uint32_t d[kWordsPerSubframe] = {0};
    for (int w = 3; w <= 10; ++w) d[w - 1] = 0xAAAAAAu;
    putU(d, 3, 1, 2, 1);
    putU(d, 3, 3, 6, kSvIdDummy);
    copyOut(d, words);
}

void lnavSubframeBits(const LnavSubframe& sf, std::uint8_t bits[kSubframeBits]) {
    bool d29 = false, d30 = false;
    for (int w = 0; w < kWordsPerSubframe; ++w) {
        std::uint32_t word = (w == 1 || w == 9) ? lnavEncodeWordZeroTail(sf.data[w], d29, d30)
                                                : lnavEncodeWord(sf.data[w], d29, d30);
        for (int b = 0; b < kWordBits; ++b) bits[w * kWordBits + b] = (word >> (kWordBits - 1 - b)) & 1u;
        d29 = ((word >> 1) & 1u) != 0;
        d30 = (word & 1u) != 0;
    }
}

}  // namespace gnss
