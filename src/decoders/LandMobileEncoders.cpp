// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/LandMobileEncoders.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  Transmitters for tests (LandMobileEncoders.h).  They share the codes'
//  definitions with the decoders; what stands on its own feet is checked in
//  tests/test_landmobile.cpp against published vectors.
// ============================================================================
#include "LandMobileEncoders.h"

#include <algorithm>
#include <cmath>

#include "Dmr.h"
#include "P25.h"
#include "Tetra.h"

namespace dec {
namespace lmr {

namespace {

const double kPi = 3.14159265358979323846;
const double kRolloff = 0.2, kTetraRolloff = 0.35;
const int kReach = 8;          // symbols a pulse extends to each side
const int kFine = 32;          // table steps a symbol
const int kLead = 4;           // symbols of carrier before the first and after the last
const int kOversample = 4;     // the frequency is integrated this much finer
const int kIntegralSteps = 400;

typedef std::complex<float> cf;

enum Shape { kRaised, kRootRaised, kRaisedInverseSinc };

// The spectrum of a pulse, f in symbol rates.
double spectrum(Shape shape, double rolloff, double f) {
    const double low = (1 - rolloff) / 2, high = (1 + rolloff) / 2;
    if (f >= high) return 0;
    const double h = f <= low ? 1 : 0.5 * (1 + std::cos(kPi * (f - low) / rolloff));
    if (shape == kRootRaised) return std::sqrt(h);
    if (shape == kRaisedInverseSinc && f > 0) return h * kPi * f / std::sin(kPi * f);
    return h;
}

// A pulse in time, by its Fourier integral, tabulated.
class Pulse {
public:
    Pulse(Shape shape, double rolloff) : table_(static_cast<std::size_t>(2 * kReach * kFine + 2)) {
        const double top = (1 + rolloff) / 2, df = top / kIntegralSteps;
        for (std::size_t i = 0; i < table_.size(); ++i) {
            const double t = static_cast<double>(i) / kFine - kReach;
            double sum = 0;
            for (int k = 0; k < kIntegralSteps; ++k) {
                const double f = (k + 0.5) * df;
                sum += spectrum(shape, rolloff, f) * std::cos(2 * kPi * f * t);
            }
            table_[i] = 2 * sum * df;
        }
    }
    double at(double t) const {
        const double x = (t + kReach) * kFine;
        if (x < 0 || x >= 2 * kReach * kFine) return 0;
        const std::size_t i = static_cast<std::size_t>(x);
        return table_[i] + (table_[i + 1] - table_[i]) * (x - static_cast<double>(i));
    }

private:
    std::vector<double> table_;
};

// The sum of the pulses at time t (symbols).
template <class T> T shaped(const std::vector<T>& symbols, const Pulse& pulse, double t) {
    T v = T();
    const long long middle = static_cast<long long>(std::floor(t));
    for (long long k = std::max(0LL, middle - kReach + 1); k <= middle + kReach && k < static_cast<long long>(symbols.size()); ++k)
        v += symbols[static_cast<std::size_t>(k)] * pulse.at(t - static_cast<double>(k));
    return v;
}

typedef std::complex<double> cd;

std::vector<cf> linear(const std::vector<cd>& symbols, const Pulse& pulse, double sps, double offset, double rate) {
    const std::size_t n = static_cast<std::size_t>(static_cast<double>(symbols.size() + 2 * kLead) * sps);
    std::vector<cf> out(n);
    for (std::size_t i = 0; i < n; ++i) {
        const cd v = shaped(symbols, pulse, static_cast<double>(i) / sps - kLead) *
                     std::polar(1.0, std::fmod(2 * kPi * offset * static_cast<double>(i) / rate, 2 * kPi));
        out[i] = cf(static_cast<float>(v.real()), static_cast<float>(v.imag()));
    }
    return out;
}

unsigned dibit(const Bits& b, std::size_t i) { return bitsValue(b, 2 * i, 2); }

// Filling that is neither constant nor a sync.
Bits pattern(int n, unsigned seed) {
    Bits b;
    std::uint32_t r = 0x1ACE5u + seed * 2654435761u;
    for (int i = 0; i < n; ++i) {
        r ^= r << 13;
        r ^= r >> 17;
        r ^= r << 5;
        b.push_back(r >> 16 & 1);
    }
    return b;
}

void append(Bits& to, const Bits& b) { to.insert(to.end(), b.begin(), b.end()); }
void place(Bits& to, int at, const Bits& b) { std::copy(b.begin(), b.end(), to.begin() + at); }

}  // namespace

std::vector<cf> modulateFourLevel(const Bits& bits, FourLevelKind kind, double offset, double ppm) {
    static const Pulse kC4fmPulse(kRaisedInverseSinc, kRolloff), kCqpskPulse(kRaised, kRolloff), kDmrPulse(kRootRaised, kRolloff);
    const double sps = kFourLevelRate / kFourLevelBaud / (1 + ppm * 1e-6);
    const std::size_t n = bits.size() / 2;
    if (kind == kCqpsk) {
        std::vector<cd> symbols(n);
        double phase = 0;
        for (std::size_t i = 0; i < n; ++i) {
            phase += levelOf(dibit(bits, i)) * kPi / 4;
            symbols[i] = std::polar(1.0, phase);
        }
        return linear(symbols, kCqpskPulse, sps, offset, kFourLevelRate);
    }
    const double kP25Inner = 600, kDmrInner = 648;
    const double inner = kind == kC4fm ? kP25Inner : kDmrInner;
    const Pulse& pulse = kind == kC4fm ? kC4fmPulse : kDmrPulse;
    std::vector<double> levels(n);
    for (std::size_t i = 0; i < n; ++i) levels[i] = levelOf(dibit(bits, i));
    std::vector<cf> out(static_cast<std::size_t>(static_cast<double>(n + 2 * kLead) * sps));
    double phase = 0;
    for (std::size_t i = 0; i < out.size(); ++i) {
        out[i] = cf(static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase)));
        for (int k = 0; k < kOversample; ++k) {
            const double t = (static_cast<double>(i) + (k + 0.5) / kOversample) / sps - kLead;
            phase += 2 * kPi * (offset + inner * shaped(levels, pulse, t)) / (kFourLevelRate * kOversample);
        }
        phase = std::fmod(phase, 2 * kPi);
    }
    return out;
}

std::vector<cf> modulatePi4(const Bits& bits, double offset, double ppm) {
    static const Pulse kPulse(kRootRaised, kTetraRolloff);
    const int kTurns[4] = {1, 3, -1, -3};   // eighths of a circle: 00, 01, 10, 11
    std::vector<cd> symbols(bits.size() / 2);
    int phase = 0;
    for (std::size_t i = 0; i < symbols.size(); ++i) {
        phase = (phase + kTurns[dibit(bits, i)] + 8) % 8;
        symbols[i] = std::polar(1.0, phase * kPi / 4);
    }
    return linear(symbols, kPulse, kPi4Sps / (1 + ppm * 1e-6), offset, kPi4Rate);
}

Bits bitsOf(const std::vector<unsigned char>& bytes) {
    Bits b;
    for (std::size_t i = 0; i < bytes.size(); ++i) putBits(b, bytes[i], 8);
    return b;
}

// ---- P25 -------------------------------------------------------------------------

Bits p25Nid(unsigned nac, unsigned duid) {
    Bits b;
    putBits(b, bch63().encode((nac & 0xFFF) << 4 | (duid & 0xF)), 63);
    // The 64th bit is 1 for the LDUs and 0 otherwise.
    putBits(b, duid == p25::kLdu1 || duid == p25::kLdu2, 1);
    return b;
}

namespace {

// Sync, NID, payload; filled to `length` bits on the air, status symbols in.
Bits unit(unsigned nac, unsigned duid, const Bits& payload, int length, unsigned status) {
    Bits data;
    putBits(data, p25::kFrameSync, 48);
    append(data, p25Nid(nac, duid));
    append(data, payload);
    Bits air;
    std::size_t next = 0;
    for (int i = 0; i < length / 2; ++i) {
        const bool mark = (i + 1) % p25::kStatusEvery == 0;
        putBits(air, mark ? status : next < data.size() ? bitsValue(data, next, 2) : 0, 2);
        if (!mark) next += 2;
    }
    return air;
}

const unsigned kFromBase = 1;

std::vector<int> hexbits(const Bits& b) {
    std::vector<int> v;
    for (std::size_t i = 0; i + 6 <= b.size(); i += 6) v.push_back(static_cast<int>(bitsValue(b, i, 6)));
    return v;
}

Bits voiceUnit(unsigned nac, unsigned duid, const std::vector<int>& word) {
    Bits data = pattern(p25::kLduBits - 112, duid);
    for (int p = 0; p < p25::kLduPieces; ++p) {
        Bits piece;
        for (int i = 0; i < 4; ++i)
            putBits(piece, hamming10().encode(static_cast<unsigned>(word[static_cast<std::size_t>(4 * p + i)])), 10);
        place(data, p25::kLduPieceAt[p] - 112, piece);
    }
    return unit(nac, duid, data, 1728, kFromBase);
}

}  // namespace

Bits p25Header(unsigned nac, unsigned algorithm, unsigned key, unsigned group) {
    Bits info(72, 0);   // the message indicator, left empty
    putBits(info, 0, 8);
    putBits(info, algorithm, 8);
    putBits(info, key, 16);
    putBits(info, group, 16);
    std::vector<int> word = hexbits(info);
    rs36().encode(word);
    Bits data;
    for (std::size_t i = 0; i < word.size(); ++i) putBits(data, golay18().encode(static_cast<unsigned>(word[i])), 18);
    return unit(nac, p25::kHdu, data, 792, kFromBase);
}

Bits p25Ldu1(unsigned nac, const Bits& lc) {
    std::vector<int> word = hexbits(lc);
    rs24_12().encode(word);
    return voiceUnit(nac, p25::kLdu1, word);
}

Bits p25Ldu2(unsigned nac, unsigned algorithm, unsigned key) {
    Bits info(72, 0);
    putBits(info, algorithm, 8);
    putBits(info, key, 16);
    std::vector<int> word = hexbits(info);
    rs24_16().encode(word);
    return voiceUnit(nac, p25::kLdu2, word);
}

Bits p25Terminator(unsigned nac) { return unit(nac, p25::kTdu, Bits(), 144, kFromBase); }

Bits p25TerminatorLink(unsigned nac, const Bits& lc) {
    std::vector<int> word = hexbits(lc);
    rs24_12().encode(word);
    Bits data;
    for (std::size_t i = 0; i < word.size(); i += 2) putBits(data, golay24().encode(static_cast<unsigned>(word[i] << 6 | word[i + 1])), 24);
    return unit(nac, p25::kTdulc, data, 432, kFromBase);
}

Bits p25Trunking(unsigned nac, const std::vector<Bits>& blocks, unsigned status) {
    const int kLengths[3] = {360, 576, 720};
    Bits data;
    const std::size_t n = std::min<std::size_t>(blocks.size(), 3);
    for (std::size_t i = 0; i < n; ++i) {
        Bits b(blocks[i]);
        b.resize(80, 0);
        b[0] = i + 1 == n;
        putBits(b, p25::blockCrc(b), 16);
        append(data, trellisEncode(b));
    }
    return unit(nac, p25::kTsdu, data, n ? kLengths[n - 1] : kLengths[0], status);
}

Bits p25GroupLink(unsigned options, unsigned group, unsigned source) {
    Bits b;
    putBits(b, 0, 16);
    putBits(b, options, 8);
    putBits(b, 0, 8);
    putBits(b, group, 16);
    putBits(b, source, 24);
    return b;
}

Bits p25UnitLink(unsigned options, unsigned to, unsigned from) {
    Bits b;
    putBits(b, 3, 8);
    putBits(b, 0, 8);
    putBits(b, options, 8);
    putBits(b, to, 24);
    putBits(b, from, 24);
    return b;
}

// ---- DMR -------------------------------------------------------------------------

Bits dmrLink(unsigned op, unsigned options, unsigned to, unsigned from) {
    Bits b;
    putBits(b, op, 8);
    putBits(b, 0, 8);
    putBits(b, options, 8);
    putBits(b, to, 24);
    putBits(b, from, 24);
    return b;
}

Bits dmrDataBurst(int sync, unsigned colour, unsigned type, const Bits& block) {
    const Bits air = dmr::bptcEncode(block);
    const std::uint64_t slot = golay20().encode(colour << 4 | type);
    Bits b(air.begin(), air.begin() + dmr::kHalfInfo);
    putBits(b, slot >> dmr::kHalfSlotType, dmr::kHalfSlotType);
    putBits(b, dmr::kSyncWords[sync], 48);
    putBits(b, slot & 0x3FF, dmr::kHalfSlotType);
    b.insert(b.end(), air.begin() + dmr::kHalfInfo, air.end());
    return b;
}

Bits dmrLinkBurst(int sync, unsigned colour, bool terminator, const Bits& link) {
    return dmrDataBurst(sync, colour, terminator ? dmr::kTerminator : dmr::kVoiceHeader,
                        dmr::linkControlEncode(link, terminator ? dmr::kTerminatorMask : dmr::kHeaderMask));
}

Bits dmrControlBurst(int sync, unsigned colour, const Bits& block) {
    return dmrDataBurst(sync, colour, dmr::kControlBlock, dmr::controlEncode(block, dmr::kControlMask));
}

Bits dmrIdleBurst(int sync, unsigned colour) { return dmrDataBurst(sync, colour, dmr::kIdle, pattern(96, 9)); }

std::vector<Bits> dmrSuperframe(int sync, unsigned colour, bool privacy, const Bits& link) {
    const unsigned kParts[5] = {1, 3, 3, 2, 0};
    const Bits embedded = dmr::embeddedEncode(link);
    std::vector<Bits> out;
    for (int f = 0; f < 6; ++f) {
        Bits b = pattern(dmr::kBurstBits, static_cast<unsigned>(f));
        Bits middle;
        if (!f) putBits(middle, dmr::kSyncWords[sync], 48);
        else {
            const std::uint64_t emb = residue16().encode(colour << 3 | (privacy ? 4u : 0u) | kParts[f - 1]);
            putBits(middle, emb >> 8, 8);
            if (f < 5) middle.insert(middle.end(), embedded.begin() + (f - 1) * 32, embedded.begin() + f * 32);
            else putBits(middle, 0, 32);
            putBits(middle, emb & 0xFF, 8);
        }
        place(b, dmr::kSyncAt, middle);
        out.push_back(b);
    }
    return out;
}

Bits dmrRepeater(const std::vector<Bits>& slot1, const std::vector<Bits>& slot2, unsigned colour) {
    Bits out;
    for (std::size_t i = 0; i < 2 * std::max(slot1.size(), slot2.size()); ++i) {
        const std::vector<Bits>& from = i % 2 ? slot2 : slot1;
        const Bits burst = i / 2 < from.size() ? from[i / 2] : dmrIdleBurst(dmr::kBaseData, colour);
        Bits cach = pattern(dmr::kCachBits, static_cast<unsigned>(i));
        const std::uint64_t tact = hamming7().encode(0x8 | (i % 2 ? 0x4u : 0u));   // access type 1, the slot, first fragment
        for (int k = 0; k < 7; ++k) cach[static_cast<std::size_t>(dmr::kTactAt[k])] = tact >> (6 - k) & 1;
        append(out, cach);
        append(out, burst);
    }
    return out;
}

// ---- TETRA -----------------------------------------------------------------------

Bits tetraSync(const TetraCell& c, int slot, int frame, int multiframe) {
    Bits b;
    putBits(b, 0, 4);              // system code
    putBits(b, c.colour, 6);
    putBits(b, static_cast<std::uint64_t>(slot - 1), 2);
    putBits(b, static_cast<std::uint64_t>(frame), 5);
    putBits(b, static_cast<std::uint64_t>(multiframe), 6);
    putBits(b, 0, 2 + 3 + 1 + 1 + 1);   // sharing, reserved frames, DTX, extension, reserved
    putBits(b, c.mcc, 10);
    putBits(b, c.mnc, 14);
    putBits(b, 0, 5);              // neighbour broadcast, service level, late entry
    return b;
}

Bits tetraSysinfo(const TetraCell& c) {
    Bits b;
    putBits(b, 2, 2);              // broadcast
    putBits(b, 0, 2);              // SYSINFO
    putBits(b, c.carrier, 12);
    putBits(b, c.band, 4);
    putBits(b, c.offset, 2);
    putBits(b, 0, 3 + 1 + 2 + 3 + 4 + 4 + 4 + 1 + 16);
    putBits(b, 0, 2);              // optional field: even multiframes
    putBits(b, 0, 20);
    putBits(b, c.location, 14);
    putBits(b, 0xFFFF, 16);        // subscriber classes
    const unsigned kServices = 0xC20, kAirEncryption = 0x002;   // registration, deregistration, voice
    putBits(b, kServices | (c.encrypted ? kAirEncryption : 0u), 12);
    return b;
}

Bits tetraResource(unsigned ssi, unsigned mode, unsigned marker, const Bits& message) {
    const unsigned kSsi = 1, kSsiUsage = 6;
    Bits b;
    const std::size_t used = 16 + 24 + (marker ? 6 : 0) + 3 + message.size();
    const std::size_t octets = (used + 7) / 8;
    putBits(b, 0, 2);
    putBits(b, used % 8 != 0, 1);  // fill bits
    putBits(b, 0, 1);
    putBits(b, mode, 2);
    putBits(b, 0, 1);
    putBits(b, octets, 6);
    putBits(b, marker ? kSsiUsage : kSsi, 3);
    putBits(b, ssi, 24);
    if (marker) putBits(b, marker, 6);
    putBits(b, 0, 3);              // no power control, slot granting, channel allocation
    append(b, message);
    if (b.size() < octets * 8) b.push_back(1);
    b.resize(octets * 8, 0);
    return b;
}

namespace {
Bits cmce(unsigned type, unsigned call) {
    Bits b;
    putBits(b, 2, 4);              // BL-UDATA
    putBits(b, 2, 3);              // CMCE
    putBits(b, type, 5);
    putBits(b, call, 14);
    return b;
}
// The optional elements up to the talking party.
void talker(Bits& b, unsigned source, int absent) {
    putBits(b, source != 0, 1);
    if (!source) return;
    putBits(b, 0, absent);
    putBits(b, 1, 1);
    putBits(b, 1, 2);              // an SSI
    putBits(b, source, 24);
    putBits(b, 0, 1);              // no more
}
// `b` filled up with a null PDU.
Bits filled(const Bits& b, int n) {
    Bits out(b);
    if (out.size() + 16 <= static_cast<std::size_t>(n)) {
        putBits(out, 0, 2);
        putBits(out, 1, 1);
        putBits(out, 0, 4);
        putBits(out, 2, 6);
        putBits(out, 0, 3);
        if (out.size() < static_cast<std::size_t>(n)) out.push_back(1);
    }
    out.resize(static_cast<std::size_t>(n), 0);
    return out;
}
Bits ends(const Bits& middle) {
    const Bits& q = tetra::normalTraining3();
    Bits b(q.begin() + 10, q.end());
    append(b, middle);
    b.insert(b.end(), q.begin(), q.begin() + 10);
    return b;
}
Bits assignBits(const TetraCell& c, unsigned assign) {
    Bits b;
    putBits(b, reedMuller30().encode(assign), tetra::kAssignBits);
    const Bits mask = tetra::scrambling(tetra::colourCode(c.mcc, c.mnc, c.colour), tetra::kAssignBits);
    for (std::size_t i = 0; i < b.size(); ++i) b[i] ^= mask[i];
    return b;
}
Bits normal(const TetraCell& c, unsigned assign, const Bits& training, const Bits& coded) {
    const Bits a = assignBits(c, assign);
    Bits m(2, 0);                  // the phase adjustment
    m.insert(m.end(), coded.begin(), coded.begin() + tetra::kBlockBits);
    m.insert(m.end(), a.begin(), a.begin() + tetra::kAssign1Bits);
    append(m, training);
    m.insert(m.end(), a.begin() + tetra::kAssign1Bits, a.end());
    m.insert(m.end(), coded.begin() + tetra::kBlockBits, coded.end());
    putBits(m, 0, 2);
    return ends(m);
}
}  // namespace

Bits tetraSetup(unsigned call, unsigned priority, bool encrypted, unsigned source) {
    Bits b = cmce(7, call);
    putBits(b, 0, 4 + 1 + 1);      // time-out, hook, simplex
    putBits(b, 0, 3);              // speech
    putBits(b, encrypted, 1);
    putBits(b, 1, 2);              // a group call
    putBits(b, 0, 2 + 2 + 1);
    putBits(b, priority, 4);
    talker(b, source, 2);
    return b;
}

Bits tetraGranted(unsigned call, bool encrypted, unsigned source) {
    Bits b = cmce(11, call);
    putBits(b, 3, 2);              // granted to another
    putBits(b, 0, 1);
    putBits(b, encrypted, 1);
    putBits(b, 0, 1);
    talker(b, source, 1);
    return b;
}

Bits tetraRelease(unsigned call) {
    Bits b = cmce(6, call);
    putBits(b, 0, 5 + 1);
    return b;
}

unsigned tetraAssign(unsigned marker) { return 3u << 12 | (marker & 0x3F) << 6 | (marker & 0x3F); }

Bits tetraSyncBurst(const TetraCell& c, const Bits& sync, unsigned assign, const Bits& half) {
    const unsigned code = tetra::colourCode(c.mcc, c.mnc, c.colour);
    Bits m(2, 0);
    putBits(m, 0xFF, 8);           // the frequency correction field
    putBits(m, 0, 64);
    putBits(m, 0xFF, 8);
    append(m, tetra::encodeBlock(sync, tetra::kSyncChannel, 0));
    append(m, tetra::syncTraining());
    append(m, assignBits(c, assign));
    append(m, tetra::encodeBlock(filled(half, 124), tetra::kHalfChannel, code));
    putBits(m, 0, 2);
    return ends(m);
}

Bits tetraHalvesBurst(const TetraCell& c, unsigned assign, const Bits& first, const Bits& second) {
    const unsigned code = tetra::colourCode(c.mcc, c.mnc, c.colour);
    Bits coded = tetra::encodeBlock(filled(first, 124), tetra::kHalfChannel, code);
    append(coded, tetra::encodeBlock(filled(second, 124), tetra::kHalfChannel, code));
    return normal(c, assign, tetra::normalTraining2(), coded);
}

Bits tetraWholeBurst(const TetraCell& c, unsigned assign, const Bits& whole) {
    return normal(c, assign, tetra::normalTraining1(),
                  tetra::encodeBlock(filled(whole, 268), tetra::kFullChannel, tetra::colourCode(c.mcc, c.mnc, c.colour)));
}

Bits tetraTrafficBurst(const TetraCell& c, unsigned assign) {
    return normal(c, assign, tetra::normalTraining1(), pattern(2 * tetra::kBlockBits, 3));
}

}  // namespace lmr
}  // namespace dec
