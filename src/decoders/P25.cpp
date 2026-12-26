// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/P25.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The P25 phase 1 monitor (P25.h has the overview): the data units framed by
//  lmr::FourLevelRx, their codes, and the link control and trunking messages
//  (TIA-102.AABF, AABC) read from them.
// ============================================================================
#include "P25.h"

#include <algorithm>
#include <cmath>

namespace dec {

namespace p25 {

const int kLduPieceAt[kLduPieces] = {400, 584, 768, 952, 1136, 1320};

std::string algorithmName(unsigned id) {
    switch (id) {
        case 0x80: return "clear";
        case 0x81: return "DES-OFB";
        case 0x83: return "3DES";
        case 0x84: return "AES-256";
        case 0x85: return "AES-128";
        case 0x9F: return "DES-XL";
        case 0xAA: return "ADP";
        default: return lmr::format("algorithm 0x%02X", id & 0xFF);
    }
}

unsigned blockCrc(const lmr::Bits& block) { return ~lmr::crcCcitt(block, 0, 80, 0) & 0xFFFF; }

}  // namespace p25

using namespace p25;
using lmr::Bits;
using lmr::bitsValue;
using lmr::format;

namespace {

const double kInnerHz = 600;
const int kSps = static_cast<int>(lmr::kFourLevelRate / lmr::kFourLevelBaud);
const std::size_t kBlock = 480;             // samples handled at a time (10 ms)
const double kFindCorrelation = 0.88;
const int kGuard = 4 * kSps;                // samples after a unit's last symbol
const int kNidAt = 48, kPayloadAt = 112;    // bits, without status symbols
const int kMaxNidErrors = 8;                // of the 11 the code could mend
const int kSureNidErrors = 5;               // noise gets this near once in 10^7 syncs
const int kTrellisBits = 2 * lmr::kTrellisDibits;
const int kMaxBlocks = 3;
const int kTrunkingBits[kMaxBlocks] = {360, 576, 720};   // a unit of 1, 2, 3 blocks on the air
const int kNextWindow = 3;                  // samples
const int kHeaderWords = 36, kHeaderWordBits = 18, kGolayErrors = 3;
const int kTerminatorWords = 12, kTerminatorWordBits = 24;
const int kLinkWordBits = 10;
const double kUnlockSeconds = 2.0;
const double kCallTimeout = 1.5;
const unsigned kIdentifiers = 16;
const double kQualityStep = 0.1;
const unsigned kEmergency = 0x80, kProtected = 0x40;   // service options

struct Identifier {
    Identifier() : base(0), spacing(0) {}
    double base, spacing;   // Hz
};

// Dibits a stretch of `bits` data bits takes from the sync on, with the
// status symbols in it.
int dibitsFor(int bits) {
    const int data = bits / 2;
    return data + (data - 1) / (kStatusEvery - 1);
}

}  // namespace

struct P25Decoder::Impl {
    Impl()
        : rx(lmr::FourLevelRx::IntegrateSymbol, kInnerHz, std::vector<std::uint64_t>(1, kFrameSync)), rate(0), centre(0) {
        clear();
    }

    lmr::FourLevelRx rx;
    lmr::Journal journal;
    double rate, centre;
    std::vector<std::complex<float> > in;
    long long taken;

    long long search_from;
    bool in_unit;                  // a sync found, its unit not yet read
    lmr::FourLevelRx::Hit sync;
    int unit, blocks;              // the data unit (-1: NID not read), blocks read
    bool doubt;                    // a trunking block failed: its last-block flag is not known
    bool locked;
    double last_nid;
    unsigned pending_nac;
    bool have_pending;
    double carrier, snr, quality;
    unsigned good, bad;
    P25Counters count;
    lmr::Network net;
    std::vector<std::complex<float> > points;
    // The conventional (or traffic channel) call in progress.
    unsigned group, algorithm, key;
    bool have_algorithm;
    lmr::Call talk;
    bool have_talk;
    Identifier identifiers[kIdentifiers];
    mutable std::shared_ptr<const lmr::View> shown;

    void clear() {
        rx.reset();
        journal.reset();
        in.clear();
        taken = 0;
        search_from = 0;
        in_unit = false;
        unit = -1;
        blocks = 0;
        doubt = false;
        locked = false;
        last_nid = 0;
        have_pending = false;
        pending_nac = 0;
        carrier = snr = quality = 0;
        good = bad = 0;
        count = P25Counters();
        net = lmr::Network();
        points.clear();
        for (unsigned i = 0; i < kIdentifiers; ++i) identifiers[i] = Identifier();
        endTalk();
        shown.reset();
    }

    void endTalk() {
        group = algorithm = key = 0;
        have_algorithm = have_talk = false;
        talk = lmr::Call();
    }

    double timeOf(double sample) const { return journal.timeOf(sample, lmr::kFourLevelRate); }
    double now() const { return static_cast<double>(rx.end()) / lmr::kFourLevelRate; }

    void run(const std::complex<float>* iq) {
        rx.push(iq, kBlock);
        shown.reset();
        while (in_unit ? readUnit() : findSync()) {}
        if (locked && now() - last_nid > kUnlockSeconds) {
            locked = false;
            have_pending = false;
            endTalk();
            rx.unfollow();
        }
        journal.expire(timeOf(static_cast<double>(rx.end())), kCallTimeout);
        const long long keep = in_unit ? static_cast<long long>(sync.position) : search_from;
        rx.discard(keep - (lmr::kSyncSymbols + 2) * kSps);
    }

    bool findSync() {
        if (!rx.find(search_from, kFindCorrelation, sync)) {
            search_from = std::max(search_from, rx.end() - kSps);
            return false;
        }
        in_unit = true;
        unit = -1;
        blocks = 0;
        doubt = false;
        return true;
    }

    double start() const { return sync.position - (lmr::kSyncSymbols - 1) * kSps; }

    // The first `bits` data bits of the unit (soft symbols, status symbols
    // taken out into `status`).  False: not all there yet.
    bool read(int bits, std::vector<float>& soft, std::vector<unsigned>& status) {
        const int dibits = dibitsFor(bits);
        if (start() + dibits * kSps + kGuard >= rx.end()) return false;
        lmr::FourLevelRx::Hit h = sync;
        std::vector<float> all;
        soft.clear();
        status.clear();
        if (!rx.symbols(start(), dibits, h, all)) return true;   // (too old: read as nothing)
        for (int i = 0; i < dibits; ++i) {
            if ((i + 1) % kStatusEvery == 0) status.push_back(lmr::dibitOf(all[static_cast<std::size_t>(i)]));
            else soft.push_back(all[static_cast<std::size_t>(i)]);
        }
        fitted = h;
        return true;
    }
    lmr::FourLevelRx::Hit fitted;

    static Bits hard(const std::vector<float>& soft) {
        Bits b;
        b.reserve(soft.size() * 2);
        for (std::size_t i = 0; i < soft.size(); ++i) lmr::putBits(b, lmr::dibitOf(soft[i]), 2);
        return b;
    }

    void rate_quality(double ber) { quality += kQualityStep * (lmr::qualityOf(ber) - quality); }

    void leave(int bits) {
        in_unit = false;
        // The next sync may follow at once; look from a little before.
        search_from = static_cast<long long>(start()) + dibitsFor(bits) * kSps;
    }

    // A unit in steps: its NID, then as much as that says.  False: wait.
    bool readUnit() {
        std::vector<float> soft;
        std::vector<unsigned> status;
        if (unit < 0) {
            if (!read(kPayloadAt, soft, status)) return false;
            // (empty: the unit began before the first sample kept, no NID to read)
            if (soft.empty() || !networkId(hard(soft))) {
                in_unit = false;
                search_from = static_cast<long long>(sync.position) + kSps;
            }
            return true;
        }
        const double when = timeOf(sync.position);
        int bits = kPayloadAt;
        if (unit == kHdu) bits += kHeaderWords * kHeaderWordBits;
        else if (unit == kLdu1 || unit == kLdu2) bits = kLduBits;
        else if (unit == kTdulc) bits += kTerminatorWords * kTerminatorWordBits;
        else if (unit == kTsdu) bits += (blocks + 1) * kTrellisBits;
        if (!read(bits, soft, status)) return false;
        if (unit == kTsdu && doubt && blocks) {
            // The unit may have ended: is the next one's sync already here?
            lmr::FourLevelRx::Hit h;
            const int length = kTrunkingBits[blocks - 1] / 2;
            if (rx.near(start() + (length + lmr::kSyncSymbols - 1) * kSps, kNextWindow, kFindCorrelation, h)) {
                in_unit = false;
                search_from = static_cast<long long>(h.position) - kNextWindow;
                return true;
            }
        }
        const Bits data = hard(soft);
        if (data.size() < static_cast<std::size_t>(bits)) {
            leave(kPayloadAt);
            return true;
        }
        show(soft);
        switch (unit) {
            case kHdu: header(data); break;
            case kLdu1: linkControl(linkWords(data), when); break;
            case kLdu2: encryptionSync(linkWords(data), when); break;
            case kTdulc:
                terminatorControl(data, when);
                finish(when);
                break;
            case kTdu: finish(when); break;
            case kPdu: ++count.packets; break;
            default: {
                const bool more = trunking(&soft[static_cast<std::size_t>((kPayloadAt + blocks * kTrellisBits) / 2)], status, when);
                if (more && ++blocks < kMaxBlocks) return true;
            }
        }
        leave(bits);
        return true;
    }

    void show(const std::vector<float>& soft) {
        const std::size_t n = std::min(soft.size(), lmr::kMaxPoints);
        points.clear();
        for (std::size_t i = soft.size() - n; i < soft.size(); ++i) points.push_back(std::complex<float>(soft[i], 0));
    }

    bool networkId(const Bits& data) {
        std::uint64_t word = 0;
        for (int i = 0; i < 63; ++i) word = word << 1 | data[static_cast<std::size_t>(kNidAt + i)];
        unsigned id = 0;
        const int errors = lmr::bch63().nearest(word, kMaxNidErrors, id);
        const unsigned duid = id & 0xF, nac = id >> 4;
        const bool known = duid == kHdu || duid == kTdu || duid == kLdu1 || duid == kTsdu || duid == kLdu2 || duid == kPdu || duid == kTdulc;
        if (errors < 0 || !known) {
            if (locked) {
                ++bad;
                rate_quality(1);
            }
            return false;
        }
        // A new code is believed when it came nearly clean or twice.
        if (!locked || nac != net.nac) {
            const bool sure = (have_pending && pending_nac == nac) || errors <= kSureNidErrors;
            pending_nac = nac;
            have_pending = true;
            if (!sure) return false;
        }
        unit = static_cast<int>(duid);
        ++good;
        ++count.networkIds;
        rate_quality(static_cast<double>(errors) / 63);
        last_nid = static_cast<double>(rx.end()) / lmr::kFourLevelRate;
        const double kStep = locked ? 0.3 : 1.0;
        carrier += kStep * (fitted.offset * kInnerHz - carrier);
        const double s = rx.snrDb(static_cast<long long>(start()), static_cast<long long>(start()) + dibitsFor(kPayloadAt) * kSps);
        snr += kStep * (s - snr);
        rx.follow(carrier);
        if (!locked || nac != net.nac) {
            const bool fresh = !net.known || nac != net.nac;
            if (fresh) {
                net = lmr::Network();
                for (unsigned i = 0; i < kIdentifiers; ++i) identifiers[i] = Identifier();
            }
            locked = true;
            net.known = true;
            net.nac = nac;
            net.name = format("P25 NAC %03X", nac);
            journal.setTag(net.name);
            if (fresh) journal.event(timeOf(sync.position), "network found", false, true);
        }
        return true;
    }

    // Reed-Solomon symbols from words of an inner code.
    bool outer(const lmr::ReedSolomon& code, std::vector<int>& word) {
        if (code.decode(word) < 0) {
            ++bad;
            rate_quality(1);
            return false;
        }
        ++good;
        return true;
    }

    static Bits joined(const std::vector<int>& word, int symbols) {
        Bits b;
        for (int i = 0; i < symbols; ++i) lmr::putBits(b, static_cast<std::uint64_t>(word[static_cast<std::size_t>(i)]), 6);
        return b;
    }

    void header(const Bits& data) {
        std::vector<int> word;
        for (int i = 0; i < kHeaderWords; ++i) {
            const unsigned w = bitsValue(data, static_cast<std::size_t>(kPayloadAt + i * kHeaderWordBits), kHeaderWordBits);
            unsigned v = 0;
            if (lmr::golay18().nearest(w, kGolayErrors, v) < 0) v = w >> 12;   // left to the outer code
            word.push_back(static_cast<int>(v));
        }
        if (!outer(lmr::rs36(), word)) return;
        ++count.headers;
        const Bits b = joined(word, 20);   // message indicator (72, dropped), MFID, ALGID, KID, TGID
        endTalk();
        algorithm = bitsValue(b, 80, 8);
        key = bitsValue(b, 88, 16);
        group = bitsValue(b, 104, 16);
        have_algorithm = true;
    }

    std::vector<int> linkWords(const Bits& data) const {
        std::vector<int> word;
        for (int p = 0; p < kLduPieces; ++p)
            for (int i = 0; i < kLduPieceBits / kLinkWordBits; ++i) {
                std::uint64_t w = bitsValue(data, static_cast<std::size_t>(kLduPieceAt[p] + i * kLinkWordBits), kLinkWordBits);
                lmr::hamming10().fixOne(w);
                word.push_back(static_cast<int>(w >> 4));
            }
        return word;
    }

    void talking(double when) {
        if (have_algorithm) {
            talk.encrypted = algorithm != kClearAlgorithm;
            if (talk.encrypted) talk.detail = algorithmName(algorithm) + format(", key number %u", key);
        }
        have_talk = true;
        journal.heard(when, talk);
    }

    void linkControl(std::vector<int> word, double when) {
        if (!outer(lmr::rs24_12(), word)) return;
        ++count.linkControls;
        control(joined(word, 12), when, true);
    }

    void terminatorControl(const Bits& data, double when) {
        std::vector<int> word;
        for (int i = 0; i < kTerminatorWords; ++i) {
            const unsigned w = bitsValue(data, static_cast<std::size_t>(kPayloadAt + i * kTerminatorWordBits), kTerminatorWordBits);
            unsigned v = 0;
            if (lmr::golay24().nearest(w, kGolayErrors, v) < 0) v = w >> 12;
            word.push_back(static_cast<int>(v >> 6));
            word.push_back(static_cast<int>(v & 0x3F));
        }
        if (!outer(lmr::rs24_12(), word)) return;
        ++count.linkControls;
        control(joined(word, 12), when, false);
    }

    // A link control word (72 bits, TIA-102.AABF).
    void control(const Bits& b, double when, bool voice) {
        const unsigned kSealed = 0x80, kImplicitMaker = 0x40;
        const unsigned kGroupVoice = 0x00, kGroupUpdate = 0x02, kUnitVoice = 0x03, kIdentifierUpdate = 0x18, kRfssStatus = 0x23,
                       kNetworkStatus = 0x24;
        const unsigned format_byte = bitsValue(b, 0, 8), maker = bitsValue(b, 8, 8), op = format_byte & 0x3F;
        if (format_byte & kSealed) {
            if (!voice) return;
            talk.group = group;
            talk.encrypted = true;
            talking(when);
            return;
        }
        if ((op == kGroupVoice || op == kUnitVoice) && !(format_byte & kImplicitMaker)) {
            if (maker > 1 || !voice) return;
            const unsigned options = bitsValue(b, 16, 8);
            lmr::Call c;
            c.groupCall = op == kGroupVoice;
            c.group = c.groupCall ? bitsValue(b, 32, 16) : bitsValue(b, 24, 24);
            c.source = bitsValue(b, 48, 24);
            c.emergency = (options & kEmergency) != 0;
            c.encrypted = (options & kProtected) != 0;
            const bool sealed = c.encrypted;
            talk = c;
            if (sealed && have_algorithm && algorithm == kClearAlgorithm) have_algorithm = false;   // the older of the two
            talking(when);
            return;
        }
        if (op == kGroupUpdate) {
            grant(bitsValue(b, 8, 16), bitsValue(b, 24, 16), 0, 0, true, when);
            grant(bitsValue(b, 40, 16), bitsValue(b, 56, 16), 0, 0, true, when);
        } else if (op == kIdentifierUpdate) {
            identifier(b, 8);
        } else if (op == kRfssStatus) {
            rfss(b, 8, when);
        } else if (op == kNetworkStatus) {
            network(b, 8, when);
        }
    }

    void encryptionSync(std::vector<int> word, double when) {
        if (!outer(lmr::rs24_16(), word)) return;
        ++count.encryptionSyncs;
        const Bits b = joined(word, 16);   // message indicator (72, dropped), ALGID, KID
        algorithm = bitsValue(b, 72, 8);
        key = bitsValue(b, 80, 16);
        have_algorithm = true;
        if (!have_talk) talk.group = group;
        talking(when);
    }

    void finish(double when) {
        ++count.terminators;
        journal.ended(when, 0, talk.group, !have_talk);
        endTalk();
    }

    // One trunking block.  True: another follows.
    bool trunking(const float* soft, const std::vector<unsigned>& status, double when) {
        const unsigned kSealed = 0x40;
        const Bits b = lmr::trellisDecode(soft);
        if (bitsValue(b, 80, 16) != blockCrc(b)) {
            ++bad;
            rate_quality(1);
            doubt = true;
            return true;
        }
        ++good;
        ++count.trunkingBlocks;
        const unsigned head = bitsValue(b, 0, 8), maker = bitsValue(b, 8, 8);
        if (!(head & kSealed) && maker <= 1) message(b, head & 0x3F, status, when);
        return !(head & 0x80);
    }

    void message(const Bits& b, unsigned op, const std::vector<unsigned>& status, double when) {
        const unsigned kGroupGrant = 0x00, kGroupUpdate = 0x02, kGroupExplicit = 0x03, kUnitGrant = 0x04, kAlarm = 0x27,
                       kIdentifierVhf = 0x34, kRfssStatus = 0x3A, kNetworkStatus = 0x3B, kIdentifier = 0x3D;
        const bool base = fromBase(status);
        if (op == kAlarm) {
            if (base) return;
            lmr::Call c;
            c.group = bitsValue(b, 40, 16);
            c.source = bitsValue(b, 56, 24);
            journal.event(when, format("EMERGENCY ALARM from %u, group %u", c.source, c.group), true);
            return;
        }
        // The other opcodes mean something else when a radio sends them.
        if (!base) return;
        if (op == kGroupGrant) grant(bitsValue(b, 24, 16), bitsValue(b, 40, 16), bitsValue(b, 56, 24), bitsValue(b, 16, 8), true, when);
        else if (op == kGroupUpdate) {
            grant(bitsValue(b, 16, 16), bitsValue(b, 32, 16), 0, 0, true, when);
            grant(bitsValue(b, 48, 16), bitsValue(b, 64, 16), 0, 0, true, when);
        } else if (op == kGroupExplicit) grant(bitsValue(b, 32, 16), bitsValue(b, 64, 16), 0, bitsValue(b, 16, 8), true, when);
        else if (op == kUnitGrant) grant(bitsValue(b, 16, 16), bitsValue(b, 32, 24), bitsValue(b, 56, 24), 0, false, when);
        else if (op == kIdentifier || op == kIdentifierVhf) identifier(b, 16);
        else if (op == kRfssStatus) rfss(b, 16, when);
        else if (op == kNetworkStatus) network(b, 16, when);
    }

    // Only a base station marks its inbound channel busy (01) or idle (11).
    static bool fromBase(const std::vector<unsigned>& status) {
        std::size_t marks = 0;
        for (std::size_t i = 0; i < status.size(); ++i) marks += status[i] & 1;
        return 2 * marks > status.size();
    }

    double channelHz(unsigned channel) const {
        const Identifier& id = identifiers[channel >> 12 & 0xF];
        return id.base > 0 ? id.base + id.spacing * (channel & 0xFFF) : 0;
    }

    void grant(unsigned channel, unsigned called, unsigned source, unsigned options, bool is_group, double when) {
        const unsigned kNoChannel = 0xFFFF;
        if (!called || channel == kNoChannel) return;
        lmr::Call c;
        c.group = called;
        c.source = source;
        c.groupCall = is_group;
        c.emergency = (options & kEmergency) != 0;
        c.encrypted = (options & kProtected) != 0;
        c.channelHz = channelHz(channel);
        c.detail = format("channel %u-%u", channel >> 12, channel & 0xFFF);
        journal.heard(when, c);
    }

    // Identifier update; `at` is where the identifier's 4 bits are.  (The VHF
    // one lays out bandwidth and offset otherwise, spacing and base alike.)
    void identifier(const Bits& b, std::size_t at) {
        const double kSpacingHz = 125, kBaseHz = 5;
        Identifier& id = identifiers[bitsValue(b, at, 4)];
        id.spacing = kSpacingHz * bitsValue(b, at + 22, 10);
        id.base = kBaseHz * bitsValue(b, at + 32, 32);
    }

    void told(double when, const std::string& line) {
        for (std::size_t i = 0; i < net.details.size(); ++i)
            if (net.details[i] == line) return;
        const std::size_t kMaxDetails = 8;
        if (net.details.size() >= kMaxDetails) net.details.erase(net.details.begin());
        net.details.push_back(line);
        journal.event(when, line);
    }

    // Status broadcasts; `at` is where the location area's 8 bits are.
    void rfss(const Bits& b, std::size_t at, double when) {
        net.systemId = bitsValue(b, at + 12, 12);
        net.rfss = bitsValue(b, at + 24, 8);
        net.site = bitsValue(b, at + 32, 8);
        const double hz = channelHz(bitsValue(b, at + 40, 16));
        if (hz > 0) net.controlHz = hz;
        told(when, format("system %03X, RFSS %u, site %u", net.systemId, net.rfss, net.site));
    }

    void network(const Bits& b, std::size_t at, double when) {
        net.wacn = bitsValue(b, at + 8, 20);
        net.systemId = bitsValue(b, at + 28, 12);
        const double hz = channelHz(bitsValue(b, at + 40, 16));
        if (hz > 0) net.controlHz = hz;
        told(when, format("network WACN %05X, system %03X", net.wacn, net.systemId));
    }
};

P25Decoder::P25Decoder() : impl_(new Impl) {}
P25Decoder::~P25Decoder() {}

void P25Decoder::reset() {
    impl_->clear();
    impl_->rate = impl_->centre = 0;
}

void P25Decoder::process(const float* audio, std::size_t n, double rate) {
    (void)audio;
    (void)n;
    (void)rate;
}

void P25Decoder::setTimestamp(double unixSeconds) { impl_->journal.setClock(unixSeconds, impl_->taken); }

void P25Decoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz) {
    (void)dialHz;
    Impl& m = *impl_;
    if (rate != m.rate || centerHz != m.centre) {
        if (m.rate != 0) reset();
        m.rate = rate;
        m.centre = centerHz;
    }
    if (rate != lmr::kFourLevelRate) return;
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

void P25Decoder::takeText(std::string& out) { impl_->journal.takeText(out); }

Status P25Decoder::status() const {
    const Impl& m = *impl_;
    Status s;
    s.mode = "P25";
    s.baud = lmr::kFourLevelBaud;
    s.characters = m.journal.characters();
    if (m.rate != 0 && m.rate != lmr::kFourLevelRate) {
        s.info = lmr::rateNeeded(lmr::kFourLevelRate, m.rate);
        return s;
    }
    s.signal = s.locked = m.locked;
    if (!s.locked) {
        s.info = "looking for P25 phase 1";
        return s;
    }
    s.snrDb = m.snr;
    s.quality = m.quality;
    s.info = m.net.name + format("  %u calls  voice not decoded", static_cast<unsigned>(m.journal.activeCalls()));
    return s;
}

std::shared_ptr<const lmr::View> P25Decoder::view() const {
    const Impl& m = *impl_;
    if (!m.shown) {
        std::shared_ptr<lmr::View> v(new lmr::View);
        v->kind = Kind::P25;
        v->network = m.net;
        v->calls = m.journal.calls();
        v->events = m.journal.events();
        v->fourLevel = true;
        v->symbols = m.points;
        v->offsetHz = m.carrier;
        v->framesGood = m.good;
        v->framesBad = m.bad;
        m.shown = v;
    }
    return m.shown;
}

P25Counters P25Decoder::counters() const { return impl_->count; }

}  // namespace dec
