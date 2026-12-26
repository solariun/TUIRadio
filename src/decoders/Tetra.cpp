// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Tetra.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The TETRA downlink monitor (Tetra.h has the overview): the channel coding
//  (EN 300 392-2 clause 8), the slot clock, and the PDUs (clauses 14, 18, 21).
//
//  Everything between the air and a printed number passes a CRC first; the
//  one exception, the access assignment, has a (30,14) block code of
//  distance 8, trusted with up to 3 bits wrong and only shown once the same
//  slot said the same a few times.
// ============================================================================
#include "Tetra.h"

#include <algorithm>
#include <cmath>

namespace dec {

namespace tetra {

namespace {

const int kTailBits = 4, kCrcBits = 16;
const unsigned kCrcInit = 0xFFFF, kCrcResidue = 0x1D0F;
const int kStates = 16, kMother = 4;
// The mother code (K = 5, rate 1/4): taps on 1, D, D^2, D^3, D^4 (bit 0 = 1).
const unsigned kGenerators[kMother] = {0x13, 0x1D, 0x17, 0x1B};
// Rate 2/3: of every 8 mother bits the 1st, 2nd and 5th are sent.
const int kPeriod = 8, kKept = 3;
const int kKeep[kKept] = {0, 1, 4};
// 1 + x + x^2 + x^4 + x^5 + x^7 + x^8 + x^10 + x^11 + x^12 + x^16 + x^22 + x^23 + x^26 + x^32
const int kScrambleTaps[14] = {1, 2, 4, 5, 7, 8, 10, 11, 12, 16, 22, 23, 26, 32};

lmr::Bits fromText(const char* s) {
    lmr::Bits b;
    for (; *s; ++s) b.push_back(*s == '1');
    return b;
}

unsigned parity(unsigned v) {
    unsigned p = 0;
    for (; v; v &= v - 1) p ^= 1;
    return p;
}

int motherIndex(int sent) { return kPeriod * (sent / kKept) + kKeep[sent % kKept]; }

}  // namespace

const lmr::Bits& syncTraining() {
    static const lmr::Bits b = fromText("11000001100111001110100111000001100111");
    return b;
}
const lmr::Bits& normalTraining1() {
    static const lmr::Bits b = fromText("1101000011101001110100");
    return b;
}
const lmr::Bits& normalTraining2() {
    static const lmr::Bits b = fromText("0111101001000011011110");
    return b;
}
const lmr::Bits& normalTraining3() {
    static const lmr::Bits b = fromText("1011011100000110101101");
    return b;
}

unsigned colourCode(unsigned mcc, unsigned mnc, unsigned colour) {
    return (mcc & 0x3FF) << 20 | (mnc & 0x3FFF) << 6 | (colour & 0x3F);
}

lmr::Bits scrambling(unsigned code, int n) {
    // reg bit i holds p(k - 1 - i): the colour code's first bit is p(0).
    std::uint32_t reg = 3u << 30;
    for (int i = 0; i < 30; ++i)
        if (code >> (29 - i) & 1) reg |= 1u << i;
    lmr::Bits out(static_cast<std::size_t>(n));
    for (int k = 0; k < n; ++k) {
        unsigned bit = 0;
        for (std::size_t t = 0; t < sizeof kScrambleTaps / sizeof kScrambleTaps[0]; ++t) bit ^= reg >> (kScrambleTaps[t] - 1) & 1;
        out[static_cast<std::size_t>(k)] = static_cast<unsigned char>(bit);
        reg = reg << 1 | bit;
    }
    return out;
}

lmr::Bits encodeBlock(const lmr::Bits& info, const Channel& ch, unsigned code) {
    lmr::Bits b(info);
    b.resize(static_cast<std::size_t>(ch.info), 0);
    lmr::putBits(b, ~lmr::crcCcitt(b, 0, b.size(), kCrcInit) & 0xFFFF, kCrcBits);
    lmr::putBits(b, 0, kTailBits);
    lmr::Bits mother;
    unsigned reg = 0;
    for (std::size_t i = 0; i < b.size(); ++i) {
        reg = (reg << 1 | b[i]) & 0x1F;
        for (int g = 0; g < kMother; ++g) mother.push_back(static_cast<unsigned char>(parity(reg & kGenerators[g])));
    }
    const lmr::Bits mask = scrambling(code, ch.coded);
    lmr::Bits out(static_cast<std::size_t>(ch.coded));
    for (int i = 0; i < ch.coded; ++i) {
        const std::size_t to = static_cast<std::size_t>((ch.step * (i + 1)) % ch.coded);   // k - 1 of the standard's k
        out[to] = mother[static_cast<std::size_t>(motherIndex(i))] ^ mask[to];
    }
    return out;
}

bool decodeBlock(const std::vector<float>& soft, const Channel& ch, unsigned code, lmr::Bits& info, int& errors) {
    errors = ch.coded;
    if (soft.size() != static_cast<std::size_t>(ch.coded)) return false;
    const lmr::Bits mask = scrambling(code, ch.coded);
    const int steps = ch.info + kCrcBits + kTailBits;
    std::vector<float> mother(static_cast<std::size_t>(steps * kMother), 0.0f), sent(soft.size());
    for (int i = 0; i < ch.coded; ++i) {
        const std::size_t at = static_cast<std::size_t>((ch.step * (i + 1)) % ch.coded);
        sent[static_cast<std::size_t>(i)] = mask[at] ? -soft[at] : soft[at];
        mother[static_cast<std::size_t>(motherIndex(i))] = sent[static_cast<std::size_t>(i)];
    }
    const float kFar = -1e9f;
    std::vector<float> score(kStates, kFar), next(kStates);
    score[0] = 0;
    std::vector<unsigned char> from(static_cast<std::size_t>(steps * kStates));
    for (int t = 0; t < steps; ++t) {
        const float* m = &mother[static_cast<std::size_t>(t * kMother)];
        std::fill(next.begin(), next.end(), 2 * kFar);
        for (unsigned s = 0; s < static_cast<unsigned>(kStates); ++s)
            for (unsigned in = 0; in < 2; ++in) {
                const unsigned reg = s << 1 | in, to = reg & (kStates - 1);
                float v = score[s];
                for (int g = 0; g < kMother; ++g) v += parity(reg & kGenerators[g]) ? -m[g] : m[g];
                if (v > next[to]) {
                    next[to] = v;
                    from[static_cast<std::size_t>(t * kStates) + to] = static_cast<unsigned char>(s);
                }
            }
        score.swap(next);
    }
    info.assign(static_cast<std::size_t>(steps), 0);
    unsigned s = 0;   // the tail leads back to state 0
    for (int t = steps; t-- > 0;) {
        info[static_cast<std::size_t>(t)] = static_cast<unsigned char>(s & 1);
        s = from[static_cast<std::size_t>(t * kStates) + s];
    }
    if (lmr::crcCcitt(info, 0, static_cast<std::size_t>(ch.info + kCrcBits), kCrcInit) != kCrcResidue) return false;
    info.resize(static_cast<std::size_t>(ch.info));
    const lmr::Bits again = encodeBlock(info, ch, code);
    errors = 0;
    for (std::size_t i = 0; i < again.size(); ++i) errors += (soft[i] < 0) != (again[i] != 0);
    return true;
}

}  // namespace tetra

// ---- The receiver ----------------------------------------------------------------

using namespace tetra;
using lmr::Bits;
using lmr::bitsValue;
using lmr::format;

namespace {

const std::size_t kBlock = 720;              // samples handled at a time (10 ms), whatever the caller's chunks
const int kSlotSamples = kSlotSymbols * lmr::kPi4Sps;
const double kFindCorrelation = 0.72;
const int kSyncEndSymbol = (kSyncTrainingAt + 38) / 2 - 1;   // the training sequence's last symbol
const int kMaxSyncErrorsPercent = 14;        // of a BSCH's coded bits, before it is believed
const int kMaxNormalTrainingErrors = 4, kMaxSyncTrainingErrors = 7;
const int kLostSlots = 70;                   // slots without a training sequence: about a second
const double kTrack = 0.3;                   // how much of a slot's timing and carrier error is followed
const double kMaxCarrierHz = 3000;
const int kMaxAssignErrors = 3;
const int kFrames = 18, kMultiframes = 60, kSlots = 4;
const int kTrafficSeen = 3;                  // the same usage marker this often before a call is shown
const double kCallTimeout = 3.0;
const unsigned kFirstTrafficMarker = 4;
const unsigned kEmergencyPriority = 15;
const double kQualityStep = 0.05;
const int kConfirmBlocks = 2;
const std::size_t kMaxResources = 16;        // MAC PDUs in one block
const std::size_t kKnownCalls = 32;

// 21.4.3.1: the length in octets, 0 = to the end of the block or reserved.
unsigned resourceBits(unsigned length) {
    const unsigned kLongest = 34;
    return length >= 1 && length <= kLongest ? length * 8 : 0;
}

double carrierHz(unsigned band, unsigned carrier, unsigned offset) {
    const double kOffsets[4] = {0, 6250, -6250, 12500};
    return band * 100e6 + carrier * 25e3 + kOffsets[offset & 3];
}

}  // namespace

struct TetraDecoder::Impl {
    Impl() : rx(syncTraining()), rate(0), centre(0) { clear(); }

    lmr::Pi4Rx rx;
    lmr::Journal journal;
    double rate, centre;
    std::vector<std::complex<float> > in;   // less than one block
    long long taken;                        // samples given since reset()

    bool locked, announced;
    int confirmed, lost;
    long long search_from;
    double next, carrier;                   // the next slot's first symbol; Hz
    int tn, fn, mn;                         // 1..4, 1..18, 1..60 of the next slot
    unsigned code;
    double snr, quality;
    unsigned good, bad;
    TetraCounters count;
    lmr::Network net;
    std::vector<std::complex<float> > points;
    lmr::SlotUse use[kSlots];
    unsigned marker[kSlots];
    int marker_seen[kSlots];
    unsigned marker_group[64];              // the group a usage marker was given to, in the clear
    struct KnownCall {
        unsigned id, group;
        bool encrypted, emergency;
        int slot;
        double channel;
    };
    std::vector<KnownCall> known;
    mutable std::shared_ptr<const lmr::View> shown;

    void clear() {
        rx.reset();
        journal.reset();
        in.clear();
        taken = 0;
        count = TetraCounters();
        good = bad = 0;
        points.clear();
        snr = quality = 0;
        search_from = 0;
        carrier = 0;
        unlock();
    }

    void unlock() {
        locked = announced = false;
        confirmed = lost = 0;
        next = 0;
        tn = fn = mn = 1;
        code = 0;
        net = lmr::Network();
        known.clear();
        for (int i = 0; i < kSlots; ++i) {
            use[i] = lmr::SlotUse();
            use[i].slot = i + 1;
            marker[i] = 0;
            marker_seen[i] = 0;
        }
        std::fill(marker_group, marker_group + 64, 0u);
        shown.reset();
    }

    double timeOf(double sample) const { return journal.timeOf(sample, lmr::kPi4Rate); }

    void run(const std::complex<float>* iq) {
        rx.push(iq, kBlock);
        shown.reset();
        for (;;) {
            if (locked ? !slot() : !hunt()) break;
        }
        journal.expire(timeOf(static_cast<double>(rx.end())), kCallTimeout);
        // What a burst before the present place still needs.
        const long long keep = locked ? static_cast<long long>(next) : search_from - kSlotSamples;
        rx.discard(keep - 2 * lmr::Pi4Rx::margin());
    }

    std::vector<float> part(const lmr::Pi4Rx::Burst& b, int at, int n) const {
        return std::vector<float>(b.soft.begin() + at, b.soft.begin() + at + n);
    }

    static int trainingErrors(const lmr::Pi4Rx::Burst& b, int at, const Bits& want) {
        int e = 0;
        for (std::size_t i = 0; i < want.size(); ++i) e += (b.soft[static_cast<std::size_t>(at) + i] < 0) != (want[i] != 0);
        return e;
    }

    void rate_quality(double ber) { quality += kQualityStep * (lmr::qualityOf(ber) - quality); }

    // Looks for a synchronisation burst.  False: more samples needed.
    bool hunt() {
        lmr::Pi4Rx::Hit hit;
        const long long before = search_from;
        if (!rx.find(search_from, kFindCorrelation, hit)) return false;
        const double start = hit.position - kSyncEndSymbol * lmr::kPi4Sps;
        if (start + kSlotSamples + lmr::Pi4Rx::margin() >= rx.end()) {
            search_from = before;   // the rest of the burst is not in yet
            return false;
        }
        lmr::Pi4Rx::Burst b;
        if (std::fabs(hit.offsetHz) > kMaxCarrierHz || !rx.burst(start, hit.offsetHz, kSlotSymbols, b)) return true;
        Bits info;
        int errors;
        if (!decodeBlock(part(b, kSyncBlockAt, kSyncBlockBits), kSyncChannel, 0, info, errors) ||
            errors * 100 > kMaxSyncErrorsPercent * kSyncBlockBits || !takeSync(info))
            return true;
        locked = true;
        lost = 0;
        next = b.position;
        carrier = b.offsetHz;
        snr = b.snrDb;
        quality = lmr::qualityOf(static_cast<double>(errors) / kSyncBlockBits);
        return true;   // slot() reads this burst again, with its other blocks
    }

    // One slot at `next`.  False: not all of it is there.
    bool slot() {
        if (next + kSlotSamples + lmr::Pi4Rx::margin() >= rx.end()) return false;
        lmr::Pi4Rx::Burst b;
        if (!rx.burst(next, carrier, kSlotSymbols, b)) {
            // Past this burst's sync: from the first sample kept, hunt()
            // would find the same one again for ever.
            search_from = static_cast<long long>(next) + (kSyncEndSymbol + 1) * lmr::kPi4Sps;
            unlock();
            return true;
        }
        const double when = timeOf(next);
        const int sync = trainingErrors(b, kSyncTrainingAt, syncTraining());
        const int one = trainingErrors(b, kNormalTrainingAt, normalTraining1());
        const int two = trainingErrors(b, kNormalTrainingAt, normalTraining2());
        const bool is_sync = sync <= kMaxSyncTrainingErrors, is_normal = std::min(one, two) <= kMaxNormalTrainingErrors;
        if (!is_sync && !is_normal) {
            if (++lost > kLostSlots) {
                journal.event(when, "signal lost", false, true);
                search_from = static_cast<long long>(next);
                unlock();
                return true;
            }
        } else {
            lost = 0;
            const double kSnrStep = 0.1;
            snr += kSnrStep * (b.snrDb - snr);
            next += kTrack * (b.position - next);
            carrier = std::max(-kMaxCarrierHz, std::min(kMaxCarrierHz, carrier + kTrack * (b.offsetHz - carrier)));
            points.insert(points.end(), b.points.begin(), b.points.end());
            if (points.size() > lmr::kMaxPoints)
                points.erase(points.begin(), points.end() - static_cast<std::ptrdiff_t>(lmr::kMaxPoints));
            if (is_sync) syncBurst(b, when);
            else normalBurst(b, one <= two, when);
        }
        next += kSlotSamples;
        if (++tn > kSlots) {
            tn = 1;
            if (++fn > kFrames) {
                fn = 1;
                if (++mn > kMultiframes) mn = 1;
            }
        }
        return true;
    }

    bool block(const std::vector<float>& soft, const Channel& ch, unsigned with, Bits& info) {
        int errors;
        if (!decodeBlock(soft, ch, with, info, errors)) {
            rate_quality(1);
            return false;
        }
        ++good;
        rate_quality(static_cast<double>(errors) / ch.coded);
        return true;
    }

    void syncBurst(const lmr::Pi4Rx::Burst& b, double when) {
        Bits info;
        if (block(part(b, kSyncBlockAt, kSyncBlockBits), kSyncChannel, 0, info)) takeSync(info);
        else ++bad;
        assignment(part(b, kSyncAssignAt, kAssignBits), when);
        if (block(part(b, kBlock2At, kBlockBits), kHalfChannel, code, info)) signalling(info, when);
        else ++bad;
    }

    void normalBurst(const lmr::Pi4Rx::Burst& b, bool whole, double when) {
        std::vector<float> a = part(b, kAssign1At, kAssign1Bits);
        const std::vector<float> a2 = part(b, kAssign2At, kAssign2Bits);
        a.insert(a.end(), a2.begin(), a2.end());
        const bool traffic = assignment(a, when) && fn != kFrames;
        std::vector<float> first = part(b, kBlock1At, kBlockBits), second = part(b, kBlock2At, kBlockBits);
        Bits info;
        if (whole) {
            if (traffic) return;   // speech or data: not decoded
            first.insert(first.end(), second.begin(), second.end());
            if (block(first, kFullChannel, code, info)) signalling(info, when);
            else ++bad;
            return;
        }
        if (block(first, kHalfChannel, code, info)) signalling(info, when);
        else ++bad;
        // The second half of a stolen slot may still be speech.
        if (block(second, kHalfChannel, code, info)) signalling(info, when);
        else if (!traffic) ++bad;
    }

    void confirm(double when) {
        if (announced || ++confirmed < kConfirmBlocks) return;
        announced = true;
        net.known = true;
        net.name = format("TETRA %u-%u CC %u", net.mcc, net.mnc, net.colourCode);
        journal.setTag(net.name);
        journal.event(when, "network found", false, true);
    }

    // SYNC (21.4.4.2) with the MLE's D-MLE-SYNC (18.4.2.1).
    bool takeSync(const Bits& b) {
        const unsigned colour = bitsValue(b, 4, 6), slot = bitsValue(b, 10, 2) + 1, frame = bitsValue(b, 12, 5),
                       multi = bitsValue(b, 17, 6), mcc = bitsValue(b, 31, 10), mnc = bitsValue(b, 41, 14);
        if (frame < 1 || frame > static_cast<unsigned>(kFrames) || multi < 1 || multi > static_cast<unsigned>(kMultiframes))
            return false;
        const unsigned now = colourCode(mcc, mnc, colour);
        if (now != code && locked) {
            // Another cell on the carrier: start again with it.
            const int stay = lost;
            unlock();
            locked = true;
            lost = stay;
        }
        code = now;
        tn = static_cast<int>(slot);
        fn = static_cast<int>(frame);
        mn = static_cast<int>(multi);
        net.mcc = mcc;
        net.mnc = mnc;
        net.colourCode = colour;
        if (locked) ++count.sync;
        return true;
    }

    // ACCESS-ASSIGN (21.4.7.2).  True when the slot carries traffic.
    bool assignment(const std::vector<float>& soft, double when) {
        const Bits mask = scrambling(code, kAssignBits);
        std::uint64_t word = 0;
        for (int i = 0; i < kAssignBits; ++i)
            word = word << 1 | static_cast<std::uint64_t>((soft[static_cast<std::size_t>(i)] < 0) != (mask[static_cast<std::size_t>(i)] != 0));
        unsigned data = 0;
        lmr::SlotUse& u = use[tn - 1];
        const int errors = lmr::reedMuller30().nearest(word, kMaxAssignErrors, data);
        if (errors < 0) {
            ++bad;
            rate_quality(1);
            return u.traffic;
        }
        ++good;
        ++count.assignments;
        rate_quality(static_cast<double>(errors) / kAssignBits);
        if (fn == kFrames) return false;   // the control frame: no downlink usage in it
        const unsigned header = data >> 12, field = data >> 6 & 0x3F;
        const unsigned now = header ? field : 2;   // header 0: common control
        if (now != marker[tn - 1]) {
            marker[tn - 1] = now;
            marker_seen[tn - 1] = 0;
        }
        if (marker_seen[tn - 1] < kTrafficSeen) {
            if (++marker_seen[tn - 1] < kTrafficSeen) return now >= kFirstTrafficMarker;
        }
        u.traffic = now >= kFirstTrafficMarker;
        const char* const kUses[kFirstTrafficMarker] = {"unallocated", "assigned control", "common control", "reserved"};
        u.use = u.traffic ? format("traffic, usage marker %u", now) : kUses[now];
        if (u.traffic && announced) {
            lmr::Call c;
            c.slot = tn;
            c.group = marker_group[now];
            c.encrypted = net.airEncryption && !c.group;
            c.detail = format("usage marker %u", now);
            // A call its set-up named already is the same call.
            for (std::size_t i = 0; i < journal.calls().size(); ++i) {
                const lmr::Call& k = journal.calls()[i];
                if (k.active && k.slot == tn && k.group && !c.group) c.group = k.group;
            }
            journal.heard(when, c);
        }
        return u.traffic;
    }

    void signalling(const Bits& b, double when) {
        confirm(when);
        const unsigned type = bitsValue(b, 0, 2);
        const unsigned kResource = 0, kBroadcast = 2;
        if (type == kBroadcast && bitsValue(b, 2, 2) == 0 && b.size() == static_cast<std::size_t>(kHalfChannel.info)) sysinfo(b, when);
        else {
            ++count.signalling;
            if (type == kResource) resources(b, when);
        }
    }

    // SYSINFO (21.4.4.1) with D-MLE-SYSINFO (18.4.2.2).
    void sysinfo(const Bits& b, double when) {
        const std::size_t kMleAt = 82;
        const char* const kServices[12] = {"registration", "deregistration", "priority cell",  "minimum mode",
                                           "migration",    "system-wide",    "voice",          "circuit data",
                                           "",             "packet data",    "air encryption", "advanced link"};
        const int kEncryptionService = 10;
        const unsigned kExtendedServices = 3;
        ++count.sysinfo;
        const bool first = !net.locationArea && net.details.empty();
        net.controlHz = carrierHz(bitsValue(b, 16, 4), bitsValue(b, 4, 12), bitsValue(b, 20, 2));
        net.locationArea = bitsValue(b, kMleAt, 14);
        const unsigned services = bitsValue(b, kMleAt + 30, 12);
        std::string list;
        for (int i = 0; i < 12; ++i)
            if ((services >> (11 - i) & 1) && kServices[i][0]) list += (list.empty() ? "" : ", ") + std::string(kServices[i]);
        net.airEncryption = services >> (11 - kEncryptionService) & 1;
        std::vector<std::string> d;
        d.push_back("services: " + (list.empty() ? std::string("none") : list));
        d.push_back(format("secondary control channels: %u", bitsValue(b, 26, 2)));
        if (bitsValue(b, 60, 2) == kExtendedServices) {
            security = std::string("authentication ") + (bitsValue(b, 62, 1) ? "required" : "not required") +
                       (bitsValue(b, 63, 1) ? ", clear terminals admitted" : ", clear terminals not admitted") +
                       (net.airEncryption ? bitsValue(b, 64, 1) ? ", security class 3" : ", security class 2" : "");
        }
        if (!security.empty()) d.push_back(security);
        net.details.swap(d);
        if (first)
            journal.event(when, format("cell, location area %u, main carrier %.5f MHz, air interface encryption %s", net.locationArea,
                                       net.controlHz / 1e6, net.airEncryption ? "on" : "off"), false, true);
    }
    std::string security;

    // The MAC-RESOURCE PDUs of a block, one after the other (21.4.3.1).
    void resources(const Bits& b, double when) {
        const std::size_t kHeader = 16;
        const int kAddressBits[8] = {0, 24, 10, 24, 24, 34, 30, 34};
        const unsigned kNull = 0, kSsi = 1, kUssi = 3, kSsiEvent = 5, kSsiUsage = 6;
        std::size_t at = 0;
        for (std::size_t n = 0; n < kMaxResources && at + kHeader <= b.size(); ++n) {
            if (bitsValue(b, at, 2)) return;
            const unsigned mode = bitsValue(b, at + 4, 2), length = bitsValue(b, at + 7, 6), type = bitsValue(b, at + 13, 3);
            if (type == kNull) return;   // the rest is filling
            ++count.resources;
            ++count.addressType[type];
            ++count.encryptionMode[mode];
            const unsigned size = resourceBits(length);
            const std::size_t end = size ? std::min(b.size(), at + size) : b.size();
            // With the encryption on the address may be an alias and the
            // rest is unreadable: only counted.
            if (!mode && (type == kSsi || type == kUssi || type == kSsiEvent || type == kSsiUsage)) {
                const unsigned ssi = bitsValue(b, at + kHeader, 24);
                std::size_t p = at + kHeader + static_cast<std::size_t>(kAddressBits[type]);
                if (type == kSsiUsage) marker_group[bitsValue(b, at + kHeader + 24, 6)] = ssi;
                if (bitsValue(b, p++, 1)) p += 4;   // power control
                if (bitsValue(b, p++, 1)) p += 8;   // slot granting
                double channel = 0;
                int slot = 0;
                bool ok = true;
                if (bitsValue(b, p++, 1)) ok = allocation(b, p, channel, slot);
                if (ok && p < end) message(Bits(b.begin() + static_cast<std::ptrdiff_t>(p), b.begin() + static_cast<std::ptrdiff_t>(end)), ssi, channel, slot, when);
            }
            if (!size) return;
            at += size;
        }
    }

    // Channel allocation (21.5.2); p moves past it.
    bool allocation(const Bits& b, std::size_t& p, double& channel, int& slot) {
        const unsigned slots = bitsValue(b, p + 2, 4), up_down = bitsValue(b, p + 6, 2), carrier_no = bitsValue(b, p + 10, 12);
        unsigned band = static_cast<unsigned>(net.controlHz / 100e6), offset = 0;
        const double rest = net.controlHz - std::floor(net.controlHz / 25e3) * 25e3;
        if (rest > 0) offset = rest < 9e3 ? 1 : rest < 15e3 ? 3 : 2;
        p += 22;
        if (bitsValue(b, p++, 1)) {
            band = bitsValue(b, p, 4);
            offset = bitsValue(b, p + 4, 2);
            p += 10;
        }
        const unsigned pattern = bitsValue(b, p, 2);
        p += 2;
        if (!pattern) p += 2;
        for (int i = 0; i < kSlots; ++i)
            if (slots == 8u >> i) slot = i + 1;
        if (band) channel = carrierHz(band, carrier_no, offset);
        return up_down != 0;   // 0: an augmented allocation follows, not read
    }

    // LLC (basic link) -> MLE -> CMCE: the calls (14.7.1).
    void message(const Bits& b, unsigned ssi, double channel, int slot, double when) {
        const unsigned kCmce = 2;
        const unsigned kSetup = 7, kRelease = 6, kCeased = 9, kGranted = 11;
        const unsigned link = bitsValue(b, 0, 4);
        const std::size_t kLinkBits[4] = {2, 1, 0, 1};   // BL-ADATA, BL-DATA, BL-UDATA, BL-ACK
        if (link > 7) return;                            // (4-7: the same with a check sequence)
        std::size_t p = 4 + kLinkBits[link & 3];
        if (bitsValue(b, p, 3) != kCmce || b.size() < p + 3 + 5 + 14) return;
        p += 3;
        const unsigned type = bitsValue(b, p, 5), id = bitsValue(b, p + 5, 14);
        p += 19;
        const unsigned kUnitType = 1;                    // an SSI follows; 2: with its network
        if (type == kSetup) {
            if (b.size() < p + 22) return;
            const bool cipher = bitsValue(b, p + 9, 1), group = bitsValue(b, p + 10, 2) != 0;
            const unsigned priority = bitsValue(b, p + 17, 4);
            KnownCall k = {id, ssi, cipher, priority == kEmergencyPriority, slot, channel};
            remember(k);
            lmr::Call c;
            c.group = ssi;
            c.groupCall = group;
            c.slot = slot;
            c.channelHz = elsewhere(channel);
            c.encrypted = cipher;
            c.emergency = k.emergency;
            p += 21;
            if (bitsValue(b, p++, 1)) {
                if (bitsValue(b, p++, 1)) p += 6;     // notification
                if (bitsValue(b, p++, 1)) p += 24;    // temporary address
                if (bitsValue(b, p++, 1)) {
                    const unsigned kind_of = bitsValue(b, p, 2);
                    if (kind_of == kUnitType || kind_of == kUnitType + 1) c.source = bitsValue(b, p + 2, 24);
                }
            }
            journal.heard(when, c);
        } else if (type == kGranted) {
            if (b.size() < p + 6) return;
            lmr::Call c;
            c.group = ssi;
            c.slot = slot;
            c.channelHz = elsewhere(channel);
            const KnownCall* k = recall(id);
            if (k) {
                c.emergency = k->emergency;
                if (!slot) c.slot = k->slot;
                if (!channel) c.channelHz = elsewhere(k->channel);
            }
            c.encrypted = bitsValue(b, p + 3, 1) || (k && k->encrypted);
            p += 5;
            if (bitsValue(b, p++, 1)) {
                if (bitsValue(b, p++, 1)) p += 6;
                if (bitsValue(b, p++, 1)) {
                    const unsigned kind_of = bitsValue(b, p, 2);
                    if (kind_of == kUnitType || kind_of == kUnitType + 1) c.source = bitsValue(b, p + 2, 24);
                }
            }
            journal.heard(when, c);
        } else if (type == kRelease || type == kCeased) {
            const KnownCall* k = recall(id);
            journal.ended(when, k ? k->slot : slot, k ? k->group : ssi, false);
        }
    }

    double elsewhere(double channel) const { return std::fabs(channel - centre) < 5e3 ? 0 : channel; }

    void remember(const KnownCall& k) {
        for (std::size_t i = 0; i < known.size(); ++i)
            if (known[i].id == k.id) {
                known[i] = k;
                return;
            }
        if (known.size() >= kKnownCalls) known.erase(known.begin());
        known.push_back(k);
    }
    const KnownCall* recall(unsigned id) const {
        for (std::size_t i = 0; i < known.size(); ++i)
            if (known[i].id == id) return &known[i];
        return 0;
    }
};

TetraDecoder::TetraDecoder() : impl_(new Impl) {}
TetraDecoder::~TetraDecoder() {}

void TetraDecoder::reset() {
    impl_->clear();
    impl_->security.clear();
    impl_->rate = impl_->centre = 0;
}

void TetraDecoder::process(const float* audio, std::size_t n, double rate) {
    (void)audio;
    (void)n;
    (void)rate;
}

void TetraDecoder::setTimestamp(double unixSeconds) { impl_->journal.setClock(unixSeconds, impl_->taken); }

void TetraDecoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz) {
    (void)dialHz;
    Impl& m = *impl_;
    if (rate != m.rate || centerHz != m.centre) {
        if (m.rate != 0) reset();
        m.rate = rate;
        m.centre = centerHz;
    }
    if (rate != lmr::kPi4Rate) return;
    for (std::size_t i = 0; i < n;) {
        const std::size_t step = std::min(n - i, kBlock - m.in.size());
        m.in.insert(m.in.end(), iq + i, iq + i + step);
        i += step;
        m.taken += static_cast<long long>(step);
        if (m.in.size() == kBlock) {
            m.run(&m.in[0]);
            m.in.clear();
        }
    }
}

void TetraDecoder::takeText(std::string& out) { impl_->journal.takeText(out); }

Status TetraDecoder::status() const {
    const Impl& m = *impl_;
    Status s;
    s.mode = "TETRA";
    s.baud = lmr::kPi4Baud;
    s.characters = m.journal.characters();
    if (m.rate != 0 && m.rate != lmr::kPi4Rate) {
        s.info = lmr::rateNeeded(lmr::kPi4Rate, m.rate);
        return s;
    }
    s.signal = m.locked;
    s.locked = m.locked && m.announced;
    if (!s.locked) {
        s.info = "looking for a TETRA downlink";
        return s;
    }
    s.snrDb = m.snr;
    s.quality = m.quality;
    int busy = 0;
    for (int i = 0; i < kSlots; ++i) busy += m.use[i].traffic;
    s.info = m.net.name + (m.net.locationArea ? format(" LA %u", m.net.locationArea) : std::string()) +
             format("  %d of %d slots busy", busy, kSlots) + (m.net.airEncryption ? "  encrypted" : "") + "  voice not decoded";
    return s;
}

std::shared_ptr<const lmr::View> TetraDecoder::view() const {
    const Impl& m = *impl_;
    if (!m.shown) {
        std::shared_ptr<lmr::View> v(new lmr::View);
        v->kind = Kind::Tetra;
        if (m.announced) {
            v->network = m.net;
            v->slots.assign(m.use, m.use + kSlots);
        }
        v->calls = m.journal.calls();
        v->events = m.journal.events();
        v->fourLevel = false;
        v->symbols = m.points;
        v->offsetHz = m.carrier;
        v->framesGood = m.good;
        v->framesBad = m.bad;
        m.shown = v;
    }
    return m.shown;
}

TetraCounters TetraDecoder::counters() const { return impl_->count; }

}  // namespace dec
