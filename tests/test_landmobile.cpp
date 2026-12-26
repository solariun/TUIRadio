// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_landmobile.cpp
//  Layer:  Tests (Library libtuiradio-decoders)
//
//  What this file does
//  -------------------
//  Self-checking test of the TETRA, P25 and DMR signalling monitors (Tetra.h,
//  P25.h, Dmr.h) and what they share (LandMobile.h).  Prints PASS/FAIL per
//  check, returns nonzero on failure:
//    - published vectors, which do not depend on our own encoders: CRC check
//      values, the P25 BCH, Reed-Solomon, trellis and message layouts, DMR's
//      idle burst and Reed-Solomon generator; the codes' distances;
//    - loopbacks through noise with carrier offsets and clock errors: every
//      field shown, emergency and encryption marks;
//    - how many frames pass at several SNRs;
//    - noise alone yields nothing; broken frames are rejected; chunked input
//      gives what the whole gives; wrong rates; reset(); timestamps;
//    - hostile input: NaN, huge values, random and truncated bursts, floods of
//      valid messages with random contents.
//
//  All signals are made here (LandMobileEncoders.h); the networks, groups and
//  units are invented.
//
//  How it fits in
//  --------------
//  Built by the Makefile as bin/test_landmobile.
//
//  Contributing
//  ------------
//  Keep it deterministic (own noise generator, fixed seeds).
// ============================================================================
#include "decoders/Dmr.h"
#include "decoders/LandMobile.h"
#include "decoders/LandMobileEncoders.h"
#include "decoders/P25.h"
#include "decoders/Tetra.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <ctime>
#include <limits>
#include <string>
#include <unistd.h>
#include <vector>

namespace {

using dec::lmr::Bits;
using dec::lmr::View;
typedef std::complex<float> cf;
typedef std::shared_ptr<const View> Shown;

int g_failures = 0, g_checks = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

bool has(const std::string& s, const std::string& what) { return s.find(what) != std::string::npos; }

// Deterministic Gaussian noise (xorshift + Box-Muller).
class Noise {
public:
    explicit Noise(unsigned long long seed) : s_(seed ? seed : 1) {}
    unsigned long long next() {
        s_ ^= s_ << 13;
        s_ ^= s_ >> 7;
        s_ ^= s_ << 17;
        return s_ >> 11;
    }
    double uniform() { return (static_cast<double>(next()) + 0.5) / 9007199254740992.0; }
    cf gauss(double sigma) {
        const double r = sigma * std::sqrt(-2 * std::log(uniform())), a = 6.283185307179586 * uniform();
        return cf(static_cast<float>(r * std::cos(a)), static_cast<float>(r * std::sin(a)));
    }

private:
    unsigned long long s_;
};

// The bandwidths the SNRs below refer to.
const double kFourLevelBand = 12500, kTetraBand = 18000;

std::vector<cf> noisy(std::vector<cf> iq, double snr_db, double band, double rate, unsigned long long seed) {
    double power = 0;
    for (std::size_t i = 0; i < iq.size(); ++i) power += std::norm(iq[i]);
    power /= std::max<std::size_t>(1, iq.size());
    iq.resize(iq.size() + 1000);   // the receivers look a little past a frame
    Noise nz(seed);
    const double sigma = std::sqrt(power * rate / band / std::pow(10, snr_db / 10) / 2);
    for (std::size_t i = 0; i < iq.size(); ++i) iq[i] += nz.gauss(sigma);
    return iq;
}

double rateOf(const dec::Decoder& d) { return d.kind() == dec::Kind::Tetra ? dec::lmr::kPi4Rate : dec::lmr::kFourLevelRate; }

template <class D> void feed(D& d, const std::vector<cf>& iq, std::size_t chunk = 4096) {
    for (std::size_t i = 0; i < iq.size(); i += chunk) d.processIq(&iq[i], std::min(chunk, iq.size() - i), rateOf(d), 0, 0);
}

std::vector<cf> silence(double seconds, double rate) { return std::vector<cf>(static_cast<std::size_t>(seconds * rate)); }
void add(Bits& to, const Bits& b) { to.insert(to.end(), b.begin(), b.end()); }

const dec::lmr::Call* findCall(const Shown& v, unsigned group) {
    for (std::size_t i = 0; i < v->calls.size(); ++i)
        if (v->calls[i].group == group) return &v->calls[i];
    return 0;
}

int popcount(std::uint64_t v) {
    int n = 0;
    for (; v; v &= v - 1) ++n;
    return n;
}

int distanceOf(const dec::lmr::BlockCode& c) {
    int best = 64;
    for (unsigned i = 1; i < 1u << c.k(); ++i) best = std::min(best, popcount(c.encode(i)));
    return best;
}

Bits bytes(const unsigned char* p, std::size_t n) { return dec::lmr::bitsOf(std::vector<unsigned char>(p, p + n)); }

// ---- Published vectors -------------------------------------------------------------

void testCodes() {
    using namespace dec::lmr;
    const Bits digits = bytes(reinterpret_cast<const unsigned char*>("123456789"), 9);
    check((~crcCcitt(digits, 0, 72, 0) & 0xFFFF) == 0xCE3C, "CRC-CCITT from 0, inverted (P25, DMR): check value CE3C");
    check((~crcCcitt(digits, 0, 72, 0xFFFF) & 0xFFFF) == 0xD64E, "CRC-CCITT from FFFF, inverted (TETRA): check value D64E");

    // p25.rs, coding/bch.rs: encode(0b1111111100000000), the 64th bit removed.
    check(bch63().encode(0xFF00) == 0xFF009310C2306868ULL >> 1, "BCH(63,16): published codeword");
    // The generator vanishes on a^1 .. a^22 in GF(64), a^6 = a + 1.
    bool roots = true;
    for (int r = 1; r <= 22; ++r) {
        unsigned sum = 0, x = 1;
        const std::uint64_t g = bch63().encode(1);
        for (int i = 0; i < 63; ++i) {
            if (g >> i & 1) sum ^= x;
            for (int k = 0; k < r; ++k) x = x << 1 ^ (x & 32 ? 0x43 : 0);
        }
        roots = roots && !sum;
    }
    check(roots, "BCH(63,16): the 22 consecutive roots of an 11-error code");

    // p25.rs, coding/reed_solomon.rs: the first column of each generator.
    const int kShort[12] = {062, 044, 003, 025, 014, 016, 027, 003, 053, 004, 036, 047};
    const int kMedium[8] = {051, 045, 067, 015, 064, 067, 052, 012};
    const int kLong[16] = {074, 037, 034, 006, 002, 007, 044, 064, 026, 014, 026, 044, 054, 013, 077, 005};
    std::vector<int> a(12, 0), b(16, 0), c(20, 0), d(9, 0);
    a[0] = b[0] = c[0] = d[8] = 1;
    rs24_12().encode(a);
    rs24_16().encode(b);
    rs36().encode(c);
    rs12().encode(d);
    check(std::equal(kShort, kShort + 12, a.begin() + 12), "RS(24,12): published parity");
    check(std::equal(kMedium, kMedium + 8, b.begin() + 16), "RS(24,16): published parity");
    check(std::equal(kLong, kLong + 16, c.begin() + 20), "RS(36,20): published parity");
    check(d[9] == 14 && d[10] == 56 && d[11] == 64, "RS(12,9): the generator x^3 + 14 x^2 + 56 x + 64");

    check(distanceOf(golay24()) == 8 && distanceOf(golay18()) == 8 && distanceOf(golay20()) >= 7, "Golay codes: distances 8, 8, 7+");
    check(distanceOf(reedMuller30()) == 8, "TETRA (30,14): distance 8");
    check(distanceOf(residue16()) == 6, "quadratic residue (16,7): distance 6");
    check(distanceOf(hamming15()) == 3 && distanceOf(hamming13()) == 3 && distanceOf(hamming16()) == 4 && distanceOf(hamming7()) == 3 &&
              distanceOf(hamming10()) == 3,
          "Hamming codes: distances 3, 3, 4, 3, 3");
    check(golay24().encode(0x800) == 0x800C75, "Golay (24,12): the first generator row C75");

    // p25.rs, coding/trellis.rs: 0 0 1 1 2 2 3 3 -> these pairs.
    Bits in;
    for (unsigned i = 0; i < 8; ++i) putBits(in, i / 2, 2);
    in.resize(96, 0);
    const Bits air = trellisEncode(in);
    const unsigned kPairs[8] = {0x2, 0x2, 0xC, 0x0, 0xD, 0xA, 0x4, 0x8};
    const std::size_t kPlaces[8] = {0, 26, 50, 74, 2, 28, 52, 76};   // its interleaver table
    bool same = true;
    for (int i = 0; i < 8; ++i) same = same && bitsValue(air, 2 * kPlaces[i], 4) == kPairs[i];
    check(same, "P25 trellis and interleaver: published pairs in their places");

    // Correction up to the limit, refusal past it.
    Noise nz(5);
    int right = 0, wrong = 0;
    const int kTries = 300;
    for (int t = 0; t < kTries; ++t) {
        std::vector<int> w(20);
        for (std::size_t i = 0; i < w.size(); ++i) w[i] = static_cast<int>(nz.next() % 64);
        rs36().encode(w);
        std::vector<int> r(w), many(w);
        for (int e = 0; e < 8; ++e) r[(static_cast<std::size_t>(e) * 4 + t) % 36] ^= 1 + static_cast<int>(nz.next() % 63);
        for (int e = 0; e < 14; ++e) many[(static_cast<std::size_t>(e) * 2 + t) % 36] ^= 1 + static_cast<int>(nz.next() % 63);
        right += rs36().decode(r) == 8 && r == w;
        wrong += rs36().decode(many) >= 0;
    }
    check(right == kTries, "RS(36,20): 8 wrong symbols mended", std::to_string(right));
    check(wrong <= 1, "RS(36,20): 14 wrong symbols refused", std::to_string(wrong));
}

void testDmrVector() {
    // The idle burst as published in MMDVMHost (DMRDefines.h): colour code
    // and data type are left empty there, the rest is TS 102 361-1's idle message.
    const unsigned char kIdle[33] = {0x53, 0xC2, 0x5E, 0xAB, 0xA8, 0x67, 0x1D, 0xC7, 0x38, 0x3B, 0xD9, 0x36, 0x00, 0x0D, 0xFF, 0x57, 0xD7,
                                     0x5D, 0xF5, 0xD0, 0x03, 0xF6, 0xE4, 0x65, 0x17, 0x1B, 0x48, 0xCA, 0x6D, 0x4F, 0xC6, 0x10, 0xB4};
    const Bits b = bytes(kIdle, sizeof kIdle);
    std::uint64_t sync = 0;
    for (int i = 0; i < 48; ++i) sync = sync << 1 | b[static_cast<std::size_t>(dec::dmr::kSyncAt + i)];
    check(sync == dec::dmr::kSyncWords[dec::dmr::kBaseData], "DMR idle burst: the data sync in its place");
    Bits air(b.begin(), b.begin() + dec::dmr::kHalfInfo), data;
    air.insert(air.end(), b.end() - dec::dmr::kHalfInfo, b.end());
    int fixed = -1;
    check(dec::dmr::bptcDecode(air, data, fixed) && !fixed, "DMR idle burst: every row and column of the BPTC agrees");
    check(dec::dmr::bptcEncode(data) == air, "DMR idle burst: encoded again, the same bits");
    air[7] ^= 1;
    air[100] ^= 1;
    Bits again;
    check(dec::dmr::bptcDecode(air, again, fixed) && again == data && fixed == 2, "DMR idle burst: 2 wrong bits mended");
}

// ---- P25 -----------------------------------------------------------------------------

const unsigned kNac = 0x5A3, kGroup = 1234, kUnit = 567890;
const unsigned kAes = 0x84;

Bits p25Call(bool emergency, bool encrypted, int superframes) {
    using namespace dec::lmr;
    const unsigned options = (emergency ? 0x80u : 0u) | (encrypted ? 0x40u : 0u), algorithm = encrypted ? kAes : 0x80u;
    Bits b = p25Header(kNac, algorithm, encrypted ? 77 : 0, kGroup);
    for (int i = 0; i < superframes; ++i) {
        add(b, p25Ldu1(kNac, p25GroupLink(options, kGroup, kUnit)));
        add(b, p25Ldu2(kNac, algorithm, encrypted ? 77 : 0));
    }
    add(b, p25Terminator(kNac));
    add(b, p25Terminator(kNac));
    return b;
}

void p25Loop(const std::string& tag, dec::lmr::FourLevelKind kind, double offset, double ppm, double snr, bool emergency, bool encrypted) {
    dec::P25Decoder d;
    std::vector<cf> iq = silence(0.2, 48000);
    const std::vector<cf> on = dec::lmr::modulateFourLevel(p25Call(emergency, encrypted, 4), kind, offset, ppm);
    iq.insert(iq.end(), on.begin(), on.end());
    iq.resize(iq.size() + 2400);
    const std::vector<cf> rx = noisy(iq, snr, kFourLevelBand, 48000, 11);
    feed(d, rx);
    const Shown v = d.view();
    const dec::P25Counters n = d.counters();
    std::string text;
    d.takeText(text);
    const dec::lmr::Call* c = findCall(v, kGroup);
    check(v->network.known && v->network.nac == kNac, tag + ": NAC", v->network.name);
    check(c && c->source == kUnit && c->groupCall && c->emergency == emergency && c->encrypted == encrypted, tag + ": call, source, marks",
          text.substr(0, text.find('\n', 30)));
    check(!encrypted || (c && has(c->detail, "AES-256") && has(c->detail, "77")), tag + ": algorithm and key number");
    // (CQPSK's first unit may be lost: see P25.h.)
    check((n.headers == 1 || kind == dec::lmr::kCqpsk) && n.linkControls == 4 && n.encryptionSyncs == 4 && n.terminators == 2 && v->framesBad == 0, tag + ": every unit read",
          dec::lmr::format("HDU %u LC %u ES %u TDU %u bad %u", n.headers, n.linkControls, n.encryptionSyncs, n.terminators, v->framesBad));
    check(c && !c->active && has(text, "end of call, group 1234"), tag + ": ended by the terminator");
    check(std::fabs(v->offsetHz - offset) < 60, tag + ": carrier offset", dec::lmr::format("%.0f Hz", v->offsetHz));
    check(emergency == has(text, "EMERGENCY"), tag + ": emergency in the text");
}

Bits blockOf(const unsigned char* p) { return bytes(p, 10); }

void testP25Trunking() {
    using namespace dec::lmr;
    // The bytes and their meaning are p25.rs's own tests (trunking/tsbk.rs).
    const unsigned char kIdentifier[10] = {0x3D, 0x00, 0x63, 0x22, 0xD0, 0x32, 0x0A, 0x25, 0x10, 0xA2};
    const unsigned char kNetwork[10] = {0x3B, 0x00, 0xCA, 0xFC, 0x2B, 0xCF, 0x5B, 0xDC, 0xE7, 0x51};
    const unsigned char kRfss[10] = {0x3A, 0x00, 0xCC, 0x10, 0xAA, 0xE7, 0x18, 0xD5, 0x73, 0x51};
    const unsigned char kGrant[10] = {0x00, 0x00, 0xA3, 0x60, 0x09, 0x18, 0xE7, 0xF0, 0x78, 0x3C};   // (its channel changed to 6-9)
    const unsigned char kUnits[10] = {0x04, 0x00, 0xCE, 0xAA, 0xE7, 0x18, 0xF9, 0x06, 0xE7, 0xCA};
    const unsigned char kUpdate[10] = {0x02, 0x00, 0x6F, 0x55, 0x12, 0x34, 0x9A, 0xAA, 0x33, 0xCC};
    std::vector<Bits> one, two;
    one.push_back(blockOf(kIdentifier));
    one.push_back(blockOf(kNetwork));
    one.push_back(blockOf(kRfss));
    two.push_back(blockOf(kGrant));
    two.push_back(blockOf(kUnits));
    two.push_back(blockOf(kUpdate));
    Bits b;
    for (int i = 0; i < 3; ++i) {
        add(b, p25Trunking(kNac, one, 1));
        add(b, p25Trunking(kNac, two, 3));
    }
    dec::P25Decoder d;
    feed(d, noisy(modulateFourLevel(b, kC4fm, -900, 40), 18, kFourLevelBand, 48000, 3));
    const Shown v = d.view();
    check(d.counters().trunkingBlocks == 18 && !v->framesBad, "P25 trunking: every block", std::to_string(d.counters().trunkingBlocks));
    check(v->network.wacn == 0xFC2BC && v->network.systemId == 0x0AA && v->network.rfss == 0xE7 && v->network.site == 0x18,
          "P25 trunking: network and RFSS status fields");
    const Call* c = findCall(v, 0x18E7);
    check(c && c->source == 0xF0783C && c->emergency && !c->encrypted, "P25 trunking: group grant fields, emergency");
    check(c && std::fabs(c->channelHz - 851062500) < 1, "P25 trunking: channel 6-9 is 851.0625 MHz by its identifier",
          c ? format("%.5f MHz", c->channelHz / 1e6) : "");
    const Call* u = findCall(v, 0xE718F9);
    check(u && !u->groupCall && u->source == 0x06E7CA, "P25 trunking: unit to unit grant fields");
    check(findCall(v, 0x1234) && findCall(v, 0x33CC), "P25 trunking: both groups of a grant update");

    // 0x27 from a radio is the alarm, from the network a denial.
    std::vector<Bits> alarm(1);
    putBits(alarm[0], 0x27, 8);
    putBits(alarm[0], 0, 32);
    putBits(alarm[0], kGroup, 16);
    putBits(alarm[0], kUnit, 24);
    const unsigned kRadio = 2, kBase = 3;
    for (int radio = 0; radio < 2; ++radio) {
        Bits t;
        for (int i = 0; i < 2; ++i) add(t, p25Trunking(kNac, alarm, radio ? kRadio : kBase));
        t.resize(t.size() + 40, 0);
        dec::P25Decoder e;
        feed(e, noisy(modulateFourLevel(t, kC4fm, 200, 0), 20, kFourLevelBand, 48000, 8));
        std::string text;
        e.takeText(text);
        const bool shown = has(text, "EMERGENCY ALARM from 567890, group 1234");
        check(shown == (radio == 1) && e.counters().trunkingBlocks == 2, radio ? "P25: emergency alarm from a radio" : "P25: a denial is no alarm");
    }

    Bits t;
    add(t, p25Ldu1(kNac, p25UnitLink(0, 1111111, 2222222)));
    add(t, p25TerminatorLink(kNac, p25GroupLink(0, 5, 6)));
    t.resize(t.size() + 40, 0);
    dec::P25Decoder e;
    feed(e, noisy(modulateFourLevel(t, kC4fm, 0, 0), 20, kFourLevelBand, 48000, 9));
    const Call* w = findCall(e.view(), 1111111);
    check(w && !w->groupCall && w->source == 2222222, "P25: unit to unit call");
    check(e.counters().linkControls == 2 && e.counters().terminators == 1, "P25: terminator with link control");
}

// ---- DMR -----------------------------------------------------------------------------

const unsigned kColour = 7;

std::vector<Bits> dmrCall(int data_sync, int voice_sync, unsigned options, unsigned group, unsigned unit, int superframes, bool header) {
    using namespace dec::lmr;
    const Bits link = dmrLink(0, options, group, unit);
    std::vector<Bits> b;
    if (header)
        for (int i = 0; i < 2; ++i) b.push_back(dmrLinkBurst(data_sync, kColour, false, link));
    for (int i = 0; i < superframes; ++i) {
        const std::vector<Bits> s = dmrSuperframe(voice_sync, kColour, (options & 0x40) != 0, link);
        b.insert(b.end(), s.begin(), s.end());
    }
    b.push_back(dmrLinkBurst(data_sync, kColour, true, link));
    return b;
}

std::vector<cf> dmrTwoSlots(double offset, double ppm) {
    using dec::dmr::kBaseData;
    using dec::dmr::kBaseVoice;
    return dec::lmr::modulateFourLevel(dec::lmr::dmrRepeater(dmrCall(kBaseData, kBaseVoice, 0x80, 91, 9000001, 4, true),
                                                             dmrCall(kBaseData, kBaseVoice, 0x40, 204, 9000002, 4, true), kColour),
                                       dec::lmr::kDmrFsk, offset, ppm);
}

void dmrLoop(const std::string& tag, double offset, double ppm, double snr) {
    dec::DmrDecoder d;
    feed(d, noisy(dmrTwoSlots(offset, ppm), snr, kFourLevelBand, 48000, 21));
    const Shown v = d.view();
    const dec::DmrCounters n = d.counters();
    std::string text;
    d.takeText(text);
    const dec::lmr::Call *a = findCall(v, 91), *b = findCall(v, 204);
    check(v->network.known && v->network.colourCode == kColour, tag + ": colour code", v->network.name);
    check(a && a->source == 9000001 && a->emergency && !a->encrypted, tag + ": slot 1's call, emergency");
    check(b && b->source == 9000002 && !b->emergency && b->encrypted, tag + ": slot 2's call, encrypted");
    check(a && b && a->slot == 1 && b->slot == 2, tag + ": the slots' numbers from the CACH");
    check(n.headers >= 3 && n.embedded == 8 && n.terminators == 2 && !v->framesBad, tag + ": every message read",
          dec::lmr::format("headers %u embedded %u terminators %u bad %u", n.headers, n.embedded, n.terminators, v->framesBad));
    check(std::fabs(v->offsetHz - offset) < 60, tag + ": carrier offset", dec::lmr::format("%.0f Hz", v->offsetHz));
}

// A radio in every second slot, silence between.
std::vector<cf> dmrSingle(const std::vector<Bits>& bursts, double offset) {
    std::vector<cf> out = silence(0.1, 48000);
    for (std::size_t i = 0; i < bursts.size(); ++i) {
        const std::vector<cf> on = dec::lmr::modulateFourLevel(bursts[i], dec::lmr::kDmrFsk, offset, 0);
        out.insert(out.end(), on.begin(), on.end());
        out.resize(out.size() + 2880 - on.size());
    }
    return out;
}

void testDmrOthers() {
    using namespace dec::lmr;
    {
        dec::DmrDecoder d;
        std::vector<cf> iq = dmrSingle(dmrCall(dec::dmr::kMobileData, dec::dmr::kMobileVoice, 0, 9, 12345, 3, true), 1200);
        iq.resize(iq.size() + 48000);
        feed(d, noisy(iq, 18, kFourLevelBand, 48000, 4));
        const Call* c = findCall(d.view(), 9);
        check(c && c->source == 12345 && c->slot == 0 && !c->active, "DMR mobile: call, slot not known");
    }
    {
        dec::DmrDecoder d;
        std::vector<Bits> late = dmrCall(dec::dmr::kDirect2Data, dec::dmr::kDirect2Voice, 0, 777, 4242, 3, false);
        late.erase(late.begin(), late.begin() + 2);   // joined in the middle of a superframe
        feed(d, noisy(dmrSingle(late, -700), 18, kFourLevelBand, 48000, 5));
        const Call* c = findCall(d.view(), 777);
        check(c && c->source == 4242 && c->slot == 2, "DMR direct mode, joined late: call from the embedded link control, slot 2");
    }
    std::vector<Bits> blocks;
    Bits preamble, aloha, grant;
    putBits(preamble, 0x3D, 8);
    putBits(preamble, 0, 8);
    putBits(preamble, 0x40, 8);   // CSBKs follow, a group
    putBits(preamble, 3, 8);
    putBits(preamble, 88, 24);
    putBits(preamble, 99, 24);
    putBits(aloha, 0x19, 8);
    putBits(aloha, 0, 8);
    putBits(aloha, 0, 24);
    putBits(aloha, 0x1234, 16);
    putBits(aloha, 0, 24);
    putBits(grant, 0x31, 8);
    putBits(grant, 0, 8);
    putBits(grant, 100, 12);
    putBits(grant, 0xA, 4);       // slot 2, emergency
    putBits(grant, 555, 24);
    putBits(grant, 666, 24);
    blocks.push_back(dmrControlBurst(dec::dmr::kBaseData, kColour, preamble));
    blocks.push_back(dmrControlBurst(dec::dmr::kBaseData, kColour, preamble));
    blocks.push_back(dmrControlBurst(dec::dmr::kBaseData, kColour, aloha));
    blocks.push_back(dmrControlBurst(dec::dmr::kBaseData, kColour, grant));
    blocks.push_back(dmrIdleBurst(dec::dmr::kBaseData, kColour));
    dec::DmrDecoder d;
    feed(d, noisy(modulateFourLevel(dmrRepeater(blocks, std::vector<Bits>(), kColour), kDmrFsk, 0, 0), 18, kFourLevelBand, 48000, 6));
    std::string text;
    d.takeText(text);
    const Call* c = findCall(d.view(), 555);
    check(has(text, "preamble") && has(text, "group 88 from 99") && text.find("preamble") == text.rfind("preamble"), "DMR: a preamble, told once");
    check(d.view()->network.systemId == 0x1234, "DMR: Tier III system identity");
    check(c && c->source == 666 && c->slot == 2 && c->emergency, "DMR: a voice grant");
    check(d.counters().idles >= 3, "DMR: idle bursts counted");
}

// ---- TETRA ---------------------------------------------------------------------------

dec::lmr::TetraCell cellOf(bool encrypted) {
    dec::lmr::TetraCell c;
    c.mcc = 901;
    c.mnc = 4321;
    c.colour = 21;
    c.carrier = 1111;
    c.band = 4;
    c.offset = 3;
    c.location = 2468;
    c.encrypted = encrypted;
    return c;
}

// `frames` TDMA frames: slot 1 the control channel (the SYNC and SYSINFO in
// frame 18 and every 6th), a call set up in it on slot 2 after 10 frames.
Bits tetraDownlink(const dec::lmr::TetraCell& cell, int frames, bool clear_calls) {
    using namespace dec::lmr;
    const unsigned kCall = 100, kMarker = 9, kEmergencyPriority = 15;
    Bits b;
    int frame = 13, multi = 5;
    for (int f = 0; f < frames; ++f) {
        const bool talk = f >= 10 && f < frames - 20;
        for (int slot = 1; slot <= 4; ++slot) {
            const unsigned common = 0, idle = tetraAssign(0);
            if (slot == 1 && (frame == 18 || f % 6 == 0)) {
                add(b, tetraSyncBurst(cell, tetraSync(cell, slot, frame, multi), common, tetraSysinfo(cell)));
            } else if (slot == 1) {
                Bits m;
                if (clear_calls && f == 10) m = tetraResource(kGroup, 0, kMarker, tetraSetup(kCall, kEmergencyPriority, false, kUnit));
                else if (clear_calls && f == 20) m = tetraResource(kGroup, 0, kMarker, tetraGranted(kCall, true, kUnit + 1));
                else if (clear_calls && f == frames - 20) m = tetraResource(kGroup, 0, 0, tetraRelease(kCall));
                else if (!clear_calls && f == 10) m = tetraResource(987654, 2, 0, Bits(40, 1));
                if (f % 2) add(b, tetraHalvesBurst(cell, common, m, Bits()));
                else add(b, tetraWholeBurst(cell, common, m));
            } else if (slot == 2 && talk && frame != 18) {
                add(b, tetraTrafficBurst(cell, tetraAssign(kMarker)));
            } else {
                add(b, tetraHalvesBurst(cell, idle, Bits(), tetraSysinfo(cell)));
            }
        }
        if (++frame > 18) {
            frame = 1;
            ++multi;
        }
    }
    return b;
}

void tetraLoop(const std::string& tag, double offset, double ppm, double snr) {
    dec::TetraDecoder d;
    const dec::lmr::TetraCell cell = cellOf(false);
    feed(d, noisy(dec::lmr::modulatePi4(tetraDownlink(cell, 60, true), offset, ppm), snr, kTetraBand, 72000, 31));
    const Shown v = d.view();
    const dec::lmr::Network& w = v->network;
    std::string text;
    d.takeText(text);
    check(w.known && w.mcc == 901 && w.mnc == 4321 && w.colourCode == 21, tag + ": network and colour code", w.name);
    check(w.locationArea == 2468 && std::fabs(w.controlHz - 427787500) < 1 && !w.airEncryption, tag + ": SYSINFO",
          dec::lmr::format("main carrier %.5f MHz", w.controlHz / 1e6));
    bool setup = false, granted = false;
    for (std::size_t i = 0; i < v->events.size(); ++i) {
        const std::string& t = v->events[i].text;
        setup = setup || (has(t, "call, group 1234 from 567890") && has(t, "EMERGENCY") && !has(t, "encrypted") && v->events[i].emergency);
        granted = granted || (has(t, "group 1234 from 567891") && has(t, "encrypted"));
    }
    check(setup, tag + ": D-SETUP, group, source, emergency");
    check(granted, tag + ": D-TX-GRANTED, the new talker, end-to-end encryption");
    check(has(text, "end of call, group 1234"), tag + ": D-RELEASE");
    bool slot2 = false;
    for (std::size_t i = 0; i < v->calls.size(); ++i) slot2 = slot2 || (v->calls[i].slot == 2 && v->calls[i].group == kGroup);
    check(slot2, tag + ": the traffic on slot 2 is the group's, by its usage marker");
    check(d.counters().encryptionMode[0] >= 3 && !d.counters().encryptionMode[2] && d.counters().addressType[6] >= 2, tag + ": address types counted");
    check(v->framesBad * 100 <= v->framesGood, tag + ": at most 1% of the blocks lost",
          dec::lmr::format("good %u bad %u, SNR %.1f dB", v->framesGood, v->framesBad, d.status().snrDb));
    check(std::fabs(v->offsetHz - offset) < 60, tag + ": carrier offset", dec::lmr::format("%.0f Hz", v->offsetHz));
    check(v->symbols.size() == dec::lmr::kMaxPoints && !v->fourLevel, tag + ": constellation");
}

void testTetraEncrypted() {
    dec::TetraDecoder d;
    const std::vector<cf> iq = noisy(dec::lmr::modulatePi4(tetraDownlink(cellOf(true), 40, false), 300, 0), 20, kTetraBand, 72000, 32);
    feed(d, std::vector<cf>(iq.begin(), iq.begin() + 72000));
    const Shown v = d.view();
    std::string text;
    d.takeText(text);
    check(v->network.airEncryption && has(d.status().info, "encrypted"), "TETRA encrypted cell: said so", d.status().info);
    check(d.counters().encryptionMode[2] == 1 && !has(text, "987654"), "TETRA encrypted cell: an encrypted header is counted, its address not shown");
    check(!v->calls.empty() && v->calls[0].encrypted && !v->calls[0].group && v->calls[0].slot == 2, "TETRA encrypted cell: slot 2 busy, encrypted",
          has(text, "group unknown") ? "group unknown" : text);
    check(v->slots.size() == 4 && v->slots[1].traffic && !v->slots[2].traffic, "TETRA encrypted cell: slot use from the access assignment");
}

// ---- Sensitivity -----------------------------------------------------------------------

void sensitivity() {
    std::printf("---- SNR (P25, DMR: in 12.5 kHz; TETRA: in 18 kHz), share of the messages read; offset 1500 Hz, 50 ppm ----\n");
    const double kSnrs[5] = {6, 8, 10, 13, 16};
    const int kSuperframes = 12;
    const std::vector<cf> p = dec::lmr::modulateFourLevel(p25Call(false, false, kSuperframes), dec::lmr::kC4fm, 1500, 50);
    const std::vector<cf> q = dec::lmr::modulateFourLevel(p25Call(false, false, kSuperframes), dec::lmr::kCqpsk, 1500, 50);
    const std::vector<Bits> call = dmrCall(dec::dmr::kBaseData, dec::dmr::kBaseVoice, 0, 91, 1, kSuperframes, true);
    const std::vector<cf> m = dec::lmr::modulateFourLevel(dec::lmr::dmrRepeater(call, call, kColour), dec::lmr::kDmrFsk, 1500, 50);
    const std::vector<cf> t = dec::lmr::modulatePi4(tetraDownlink(cellOf(false), 60, true), 1500, 50);
    for (int i = 0; i < 5; ++i) {
        const double snr = kSnrs[i];
        dec::P25Decoder a, b;
        dec::DmrDecoder c;
        dec::TetraDecoder e;
        feed(a, noisy(p, snr, kFourLevelBand, 48000, 50 + i));
        feed(b, noisy(q, snr, kFourLevelBand, 48000, 60 + i));
        feed(c, noisy(m, snr, kFourLevelBand, 48000, 70 + i));
        feed(e, noisy(t, snr, kTetraBand, 72000, 80 + i));
        const double pa = 100.0 * (a.counters().linkControls + a.counters().encryptionSyncs) / (2 * kSuperframes),
                     pb = 100.0 * (b.counters().linkControls + b.counters().encryptionSyncs) / (2 * kSuperframes),
                     pc = 100.0 * c.counters().embedded / (2 * kSuperframes);
        const Shown v = e.view();
        const double pe = 100.0 * v->framesGood / std::max(1u, v->framesGood + v->framesBad);
        std::printf("      %4.0f dB: P25 C4FM %3.0f%%  P25 CQPSK %3.0f%%  DMR %3.0f%%  TETRA %3.0f%% of %u blocks\n", snr, pa, pb, pc, pe,
                    v->framesGood + v->framesBad);
        if (snr >= 13) {
            check(pa >= 95 && pb >= 95 && pc >= 95 && pe >= 95, dec::lmr::format("at %.0f dB all four read 95%% or more", snr));
            check(std::fabs(a.status().snrDb - snr) < 3 && std::fabs(e.status().snrDb - snr) < 3,
                  dec::lmr::format("at %.0f dB the estimate is within 3 dB", snr),
                  dec::lmr::format("P25 %.1f, DMR %.1f, TETRA %.1f", a.status().snrDb, c.status().snrDb, e.status().snrDb));
        }
    }
}

// ---- What must hold for each decoder -----------------------------------------------------

bool sane(const Shown& v, const std::string& text) {
    bool ok = v->calls.size() <= dec::lmr::kMaxCalls && v->events.size() <= dec::lmr::kMaxEvents && v->symbols.size() <= dec::lmr::kMaxPoints;
    for (std::size_t i = 0; i < text.size(); ++i) ok = ok && (text[i] == '\n' || (text[i] >= 32 && text[i] < 127));
    for (std::size_t i = 0; i < v->symbols.size(); ++i) ok = ok && std::isfinite(v->symbols[i].real()) && std::isfinite(v->symbols[i].imag());
    return ok;
}

bool alike(const Shown& a, const Shown& b) {
    if (a->network.name != b->network.name || a->calls.size() != b->calls.size() || a->events.size() != b->events.size() ||
        a->framesGood != b->framesGood || a->framesBad != b->framesBad || a->symbols != b->symbols)
        return false;
    for (std::size_t i = 0; i < a->events.size(); ++i)
        if (a->events[i].text != b->events[i].text || a->events[i].time != b->events[i].time) return false;
    return true;
}

template <class D> void common(const std::string& tag, const std::vector<cf>& iq) {
    const double rate = rateOf(D());
    {
        D d;
        const double kSeconds = 60;
        Noise nz(77);
        std::vector<cf> block(4800);
        const std::clock_t t0 = std::clock();
        for (std::size_t i = 0; i < static_cast<std::size_t>(kSeconds * rate); i += block.size()) {
            for (std::size_t k = 0; k < block.size(); ++k) block[k] = nz.gauss(0.5);
            d.processIq(&block[0], block.size(), rate, 0, 0);
        }
        const double cpu = 100.0 * static_cast<double>(std::clock() - t0) / CLOCKS_PER_SEC / kSeconds;
        std::string text;
        d.takeText(text);
        const Shown v = d.view();
        check(text.empty() && !d.status().locked && v->calls.empty() && !v->network.known && v->events.empty(), tag + ": 60 s of noise yield nothing",
              text + dec::lmr::format("%.1f%% of a core, noise generator included", cpu));
    }
    D whole;
    whole.setTimestamp(1000);
    feed(whole, iq, iq.size());
    const std::size_t kChunks[3] = {1, 333, 5000};
    for (int i = 0; i < 3; ++i) {
        D d;
        d.setTimestamp(1000);
        feed(d, iq, kChunks[i]);
        check(alike(whole.view(), d.view()), tag + ": chunks of " + std::to_string(kChunks[i]) + " like the whole");
    }
    std::string text, again;
    whole.takeText(text);
    whole.takeText(again);
    check(!text.empty() && again.empty(), tag + ": text given once");
    const Shown v = whole.view();
    check(!v->events.empty() && v->events[0].time >= 1000 && v->events.back().time <= 1000 + static_cast<double>(iq.size()) / rate + 0.1,
          tag + ": events on setTimestamp()'s clock");
    check(static_cast<std::size_t>(std::count(text.begin(), text.end(), '\n')) == v->events.size(), tag + ": one line an event");
    whole.reset();
    check(whole.view()->events.empty() && !whole.view()->network.known && !whole.status().locked && !whole.view()->framesGood, tag + ": reset() forgets");
    feed(whole, iq);
    check(whole.view()->events.size() == v->events.size(), tag + ": reads again after reset()");

    D other;
    const double kWrong[3] = {rate * 2, rate + 100, 44100};
    for (int i = 0; i < 3; ++i) {
        other.processIq(&iq[0], iq.size(), kWrong[i], 0, 0);
        check(!other.status().locked && other.view()->events.empty() && has(other.status().info, "needs"), tag + ": wrong rate", other.status().info);
    }
    feed(other, iq);
    check(other.view()->network.known, tag + ": reads once the rate is right");

    // Samples from hell.
    D bad;
    std::vector<cf> evil(iq);
    const float kNan = std::numeric_limits<float>::quiet_NaN(), kInf = std::numeric_limits<float>::infinity();
    for (std::size_t i = 100; i < evil.size() / 2; i += 997) evil[i] = i % 3 == 0 ? cf(kNan, 0) : i % 3 == 1 ? cf(0, kInf) : cf(1e30f, -1e30f);
    feed(bad, evil);
    text.clear();
    bad.takeText(text);
    check(sane(bad.view(), text), tag + ": NaN, infinite and huge samples");
    feed(bad, silence(1, rate));
    feed(bad, iq);
    check(bad.view()->network.known, tag + ": recovers from them");

    // Pieces of the signal cut anywhere, joined.
    D cut;
    Noise nz(99);
    for (int i = 0; i < 200; ++i) {
        const std::size_t from = nz.next() % iq.size(), n = std::min<std::size_t>(iq.size() - from, 1 + nz.next() % 9000);
        cut.processIq(&iq[from], n, rate, 0, 0);
    }
    text.clear();
    cut.takeText(text);
    check(sane(cut.view(), text), tag + ": 200 pieces cut at random");
}

// ---- Broken and hostile frames -----------------------------------------------------------

Bits randomBits(Noise& nz, int n) {
    Bits b;
    for (int i = 0; i < n; ++i) b.push_back(nz.next() >> 20 & 1);
    return b;
}

// Changes one bit in `every` between two places.
void spoil(Bits& b, std::size_t from, std::size_t to, int every, Noise& nz) {
    for (std::size_t i = from; i < to && i < b.size(); ++i)
        if (nz.next() % static_cast<unsigned>(every) == 0) b[i] ^= 1;
}

void testBroken() {
    using namespace dec::lmr;
    Noise nz(1234);
    const int kSpoil = 4;   // one bit in four: past every code
    {
        Bits b;
        for (int i = 0; i < 20; ++i) {
            Bits u = p25Ldu1(kNac, p25GroupLink(0x80, kGroup, kUnit));
            spoil(u, 116, u.size(), kSpoil, nz);
            add(b, u);
            std::vector<Bits> t(1, p25GroupLink(0, 1, 2));
            u = p25Trunking(kNac, t, 1);
            spoil(u, 116, u.size(), kSpoil, nz);
            add(b, u);
        }
        b.resize(b.size() + 200, 0);
        dec::P25Decoder d;
        feed(d, modulateFourLevel(b, kC4fm, 0, 0));
        check(d.counters().networkIds >= 39 && !d.counters().linkControls && !d.counters().trunkingBlocks && d.view()->calls.empty() &&
                  d.view()->framesBad >= 39 && d.view()->framesBad <= 42,
              "P25: broken link controls and trunking blocks refused", format("bad %u", d.view()->framesBad));
    }
    {
        std::vector<Bits> s;
        const Bits link = dmrLink(0, 0x80, kGroup, kUnit);
        for (int i = 0; i < 20; ++i) {
            Bits u = i % 2 ? dmrLinkBurst(dec::dmr::kBaseData, kColour, false, link) : dmrControlBurst(dec::dmr::kBaseData, kColour, Bits(80, 1));
            spoil(u, 0, 98, kSpoil, nz);
            spoil(u, 166, 264, kSpoil, nz);
            s.push_back(u);
        }
        dec::DmrDecoder d;
        feed(d, modulateFourLevel(dmrRepeater(s, std::vector<Bits>(), kColour), kDmrFsk, 0, 0));
        check(!d.counters().headers && !d.counters().controlBlocks && d.view()->calls.empty() && d.view()->framesBad >= 19,
              "DMR: broken headers and control blocks refused", format("bad %u", d.view()->framesBad));
    }
    {
        const TetraCell cell = cellOf(false);
        Bits b;
        for (int i = 0; i < 20; ++i) {
            Bits u = tetraSyncBurst(cell, tetraSync(cell, 1, 18, 1), 0, tetraSysinfo(cell));
            spoil(u, 94, 214, kSpoil, nz);
            spoil(u, 252, 498, kSpoil, nz);
            add(b, u);
        }
        b.resize(b.size() + 200, 0);
        dec::TetraDecoder d;
        feed(d, modulatePi4(b, 0, 0));
        check(!d.view()->network.known && !d.counters().sync && d.view()->events.empty(), "TETRA: broken synchronisation blocks refused");
    }
}

// Every check passes, the contents are random.
void testHostile() {
    using namespace dec::lmr;
    Noise nz(4321);
    const int kUnits = 400;
    std::string text;
    {
        Bits b;
        const unsigned kOps[9] = {0x00, 0x02, 0x03, 0x04, 0x27, 0x34, 0x3A, 0x3B, 0x3D};
        for (int i = 0; i < kUnits; ++i) {
            std::vector<Bits> t;
            for (int k = 0; k < 3; ++k) {
                Bits x = randomBits(nz, 80);
                if (k) {
                    Bits head;
                    putBits(head, kOps[nz.next() % 9], 8);
                    putBits(head, 0, 8);
                    std::copy(head.begin(), head.end(), x.begin());
                }
                t.push_back(x);
            }
            add(b, p25Trunking(kNac, t, static_cast<unsigned>(nz.next() % 4)));
            Bits lc = randomBits(nz, 72);
            if (i % 2)
                for (int k = 0; k < 16; ++k) lc[static_cast<std::size_t>(k)] = k >= 6 && k < 8 && i % 4 == 1;
            add(b, i % 3 ? p25TerminatorLink(kNac, lc) : p25Ldu1(kNac, lc));
        }
        dec::P25Decoder d;
        feed(d, modulateFourLevel(b, kC4fm, 0, 0));
        text.clear();
        d.takeText(text);
        check(sane(d.view(), text) && d.counters().trunkingBlocks > 1000, "P25: a flood of random messages stays within the limits",
              format("%u blocks, %u calls, %u events", d.counters().trunkingBlocks, static_cast<unsigned>(d.view()->calls.size()),
                     static_cast<unsigned>(d.view()->events.size())));
    }
    {
        std::vector<Bits> s[2];
        for (int i = 0; i < kUnits; ++i) {
            Bits lc = randomBits(nz, 72), cb = randomBits(nz, 80);
            if (i % 2) {
                std::fill(lc.begin(), lc.begin() + 8, 0);
                std::fill(cb.begin() + 8, cb.begin() + 16, 0);
                cb[1] = 0;
            }
            s[i % 2].push_back(dmrLinkBurst(dec::dmr::kBaseData, kColour, i % 7 == 0, lc));
            s[i % 2].push_back(dmrControlBurst(dec::dmr::kBaseData, kColour, cb));
            s[i % 2].push_back(dmrDataBurst(dec::dmr::kBaseData, kColour, static_cast<unsigned>(nz.next() % 16), randomBits(nz, 96)));
            const std::vector<Bits> f = dmrSuperframe(dec::dmr::kBaseVoice, kColour, i % 3 == 0, lc);
            s[i % 2].insert(s[i % 2].end(), f.begin(), f.begin() + static_cast<std::ptrdiff_t>(1 + nz.next() % 6));
        }
        dec::DmrDecoder d;
        feed(d, modulateFourLevel(dmrRepeater(s[0], s[1], kColour), kDmrFsk, 0, 0));
        text.clear();
        d.takeText(text);
        check(sane(d.view(), text) && d.counters().headers > 100, "DMR: a flood of random messages stays within the limits",
              format("%u headers, %u CSBK, %u calls", d.counters().headers, d.counters().controlBlocks, static_cast<unsigned>(d.view()->calls.size())));
    }
    {
        const TetraCell cell = cellOf(false);
        Bits b;
        for (int i = 0; i < kUnits; ++i) {
            if (i % 40 == 0) add(b, tetraSyncBurst(cell, tetraSync(cell, 1 + i % 4, 1 + i % 18, 1), 0, randomBits(nz, 124)));
            Bits whole = randomBits(nz, 268), first = randomBits(nz, 124);
            whole[0] = whole[1] = first[0] = first[1] = 0;
            if (i % 2) {   // in the clear, a group address, a random CMCE message
                Bits m = randomBits(nz, 60), head;
                putBits(head, 2, 4);
                putBits(head, 2, 3);
                const unsigned kTypes[4] = {6, 7, 9, 11};
                putBits(head, kTypes[nz.next() % 4], 5);
                std::copy(head.begin(), head.end(), m.begin());
                whole = tetraResource(static_cast<unsigned>(nz.next() & 0xFFFFFF), 0, static_cast<unsigned>(nz.next() % 64), m);
            }
            const unsigned assign = static_cast<unsigned>(nz.next() & 0x3FF);   // common control: the blocks are read
            add(b, i % 3 ? tetraWholeBurst(cell, assign, whole) : tetraHalvesBurst(cell, assign, first, randomBits(nz, 124)));
        }
        dec::TetraDecoder d;
        feed(d, modulatePi4(b, 0, 0));
        text.clear();
        d.takeText(text);
        check(sane(d.view(), text) && d.counters().signalling > 300, "TETRA: a flood of random messages stays within the limits",
              format("%u blocks, %u resources, %u calls", d.counters().signalling, d.counters().resources, static_cast<unsigned>(d.view()->calls.size())));
    }
    // Lengths that do not fit.
    Bits lc;
    int n = 0;
    check(!dec::dmr::bptcDecode(Bits(10), lc, n) && !dec::dmr::linkControlDecode(Bits(95), 0, lc) && !dec::dmr::embeddedDecode(Bits(127), lc) &&
              !dec::dmr::controlCheck(Bits(3), 0) && !dec::tetra::decodeBlock(std::vector<float>(5), dec::tetra::kHalfChannel, 0, lc, n) &&
              bitsValue(Bits(4, 1), 2, 3) == 0 && bitsValue(Bits(4, 1), 5, 1) == 0 && bitsValue(Bits(4, 1), 1, 3) == 7,
          "blocks of the wrong length refused");
}

// A decoder may start anywhere in a burst (the Observatory starts them all
// the time).  Found by a security review: a P25 sync on the first samples
// read past an empty unit (a crash); a TETRA sync burst that began just
// before the first sample kept was found again for ever (a hang).
void testCutStarts() {
    const unsigned kLimitSeconds = 60;
    alarm(kLimitSeconds);  // (a hang ends the test)
    const std::vector<cf> p25 = dec::lmr::modulateFourLevel(p25Call(true, true, 1), dec::lmr::kC4fm, 300, 0);
    for (std::size_t cut = 0; cut < 200; ++cut) {
        dec::P25Decoder d;
        feed(d, std::vector<cf>(p25.begin() + static_cast<long>(cut), p25.begin() + static_cast<long>(cut) + 6000));
    }
    check(true, "P25: begun at any of the first 200 samples");
    std::vector<cf> x(80);
    const std::vector<cf> on = dec::lmr::modulatePi4(tetraDownlink(cellOf(false), 2, true), 300, 0);
    x.insert(x.end(), on.begin(), on.end());
    const int kHalf = 12;
    for (int step = 0; step < 24; ++step) {
        const double late = 0.35 + 0.3 * ((step * 7919) % 1000) / 1000.0;
        std::vector<cf> y(5000);
        for (std::size_t i = 0; i < y.size(); ++i)
            for (int k = -kHalf; k <= kHalf; ++k) {
                const long at = static_cast<long>(i) + k;
                if (at < 0 || at >= static_cast<long>(x.size())) continue;
                const double a = 3.14159265358979323846 * (k + late);
                y[i] += x[static_cast<std::size_t>(at)] * static_cast<float>(std::sin(a) / a * (0.5 + 0.5 * std::cos(a / (kHalf + 1))));
            }
        y = noisy(y, 6 + step % 12, kTetraBand, 72000, 3 + static_cast<unsigned long long>(step));
        for (std::size_t cut = 0; cut < 90; ++cut) {
            dec::TetraDecoder d;
            feed(d, std::vector<cf>(y.begin() + static_cast<long>(cut), y.end()));
        }
    }
    alarm(0);
    check(true, "TETRA: begun anywhere around a sync burst");
}

}  // namespace

int main() {
    using namespace dec::lmr;
    testCodes();
    testDmrVector();

    p25Loop("P25 C4FM, 0 Hz, 25 dB", kC4fm, 0, 0, 25, false, false);
    p25Loop("P25 C4FM, +2000 Hz, +100 ppm, 14 dB", kC4fm, 2000, 100, 14, true, false);
    p25Loop("P25 C4FM, -2000 Hz, -100 ppm, 14 dB", kC4fm, -2000, -100, 14, false, true);
    p25Loop("P25 CQPSK, +1000 Hz, 50 ppm, 16 dB", kCqpsk, 1000, 50, 16, true, true);
    testP25Trunking();

    dmrLoop("DMR repeater, 0 Hz, 25 dB", 0, 0, 25);
    dmrLoop("DMR repeater, +2000 Hz, +100 ppm, 15 dB", 2000, 100, 15);
    dmrLoop("DMR repeater, -2000 Hz, -100 ppm, 15 dB", -2000, -100, 15);
    testDmrOthers();

    tetraLoop("TETRA, 0 Hz, 25 dB", 0, 0, 25);
    tetraLoop("TETRA, +2000 Hz, +100 ppm, 14 dB", 2000, 100, 14);
    tetraLoop("TETRA, -2000 Hz, -100 ppm, 14 dB", -2000, -100, 14);
    testTetraEncrypted();

    sensitivity();

    common<dec::P25Decoder>("P25", noisy(modulateFourLevel(p25Call(true, true, 3), kC4fm, 500, 20), 18, kFourLevelBand, 48000, 41));
    common<dec::DmrDecoder>("DMR", noisy(dmrTwoSlots(-500, 20), 18, kFourLevelBand, 48000, 42));
    common<dec::TetraDecoder>("TETRA", noisy(modulatePi4(tetraDownlink(cellOf(false), 45, true), 500, 20), 18, kTetraBand, 72000, 43));

    testBroken();
    testHostile();
    testCutStarts();

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
