// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Dmr.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The DMR monitor (Dmr.h has the overview): the block codes of TS 102 361-1
//  annex B, the burst clock, and the link control and CSBK messages.
// ============================================================================
#include "Dmr.h"

#include <algorithm>
#include <cmath>

namespace dec {

namespace dmr {

const std::uint64_t kSyncWords[kSyncs] = {
    0x755FD7DF75F7ULL, 0xDFF57D75DF5DULL,   // base station: voice, data
    0x7F7D5DD57DFDULL, 0xD5D7F77FD757ULL,   // mobile
    0x5D577F7757FFULL, 0xF7FDD5DDFD55ULL,   // direct mode, slot 1
    0x7DFFD5F55D5FULL, 0xD7557F5FF7F5ULL};  // direct mode, slot 2
const int kTactAt[7] = {0, 4, 8, 12, 14, 18, 22};

namespace {
const int kRows = 13, kColumns = 15, kDataRows = 9, kRowData = 11;
const int kInterleave = 181;
const int kReserved = 3;           // R(2)..R(0), before the data in row 1
const int kPasses = 5;
const int kLinkBits = 72, kControlBits = 80, kBlockBits = 96, kCrcBits = 16;
const int kEmbeddedRows = 8, kEmbeddedColumns = 16, kEmbeddedLong = 2;   // rows with 11 data bits
const int kSumBits = 5;
const unsigned kSumModulus = 31;

std::uint64_t gather(const lmr::Bits& m, int first, int step, int n) {
    std::uint64_t w = 0;
    for (int i = 0; i < n; ++i) w = w << 1 | m[static_cast<std::size_t>(first + i * step)];
    return w;
}
void scatter(lmr::Bits& m, int first, int step, int n, std::uint64_t w) {
    for (int i = 0; i < n; ++i) m[static_cast<std::size_t>(first + i * step)] = static_cast<unsigned char>(w >> (n - 1 - i) & 1);
}
unsigned byteSum(const lmr::Bits& lc) {
    unsigned sum = 0;
    for (int i = 0; i < kLinkBits; i += 8) sum += lmr::bitsValue(lc, static_cast<std::size_t>(i), 8);
    return sum % kSumModulus;
}
}  // namespace

lmr::Bits bptcEncode(const lmr::Bits& data) {
    lmr::Bits m(kRows * kColumns, 0);
    std::size_t at = 0;
    for (int r = 0; r < kDataRows; ++r) {
        for (int c = r ? 0 : kReserved; c < kRowData; ++c) m[static_cast<std::size_t>(r * kColumns + c)] = at < data.size() ? data[at++] : 0;
        const unsigned d = static_cast<unsigned>(gather(m, r * kColumns, 1, kRowData));
        scatter(m, r * kColumns, 1, kColumns, lmr::hamming15().encode(d));
    }
    for (int c = 0; c < kColumns; ++c)
        scatter(m, c, kColumns, kRows, lmr::hamming13().encode(static_cast<unsigned>(gather(m, c, kColumns, kDataRows))));
    lmr::Bits air(kInfoBits, 0);
    for (int i = 0; i < kRows * kColumns; ++i) air[static_cast<std::size_t>((i + 1) * kInterleave % kInfoBits)] = m[static_cast<std::size_t>(i)];
    return air;
}

bool bptcDecode(const lmr::Bits& air, lmr::Bits& data, int& fixed) {
    fixed = 0;
    if (air.size() != static_cast<std::size_t>(kInfoBits)) return false;
    lmr::Bits m(kRows * kColumns);
    for (int i = 0; i < kRows * kColumns; ++i) m[static_cast<std::size_t>(i)] = air[static_cast<std::size_t>((i + 1) * kInterleave % kInfoBits)];
    bool clean = false;
    for (int pass = 0; pass < kPasses && !clean; ++pass) {
        clean = true;
        for (int c = 0; c < kColumns; ++c) {
            std::uint64_t w = gather(m, c, kColumns, kRows);
            const int e = lmr::hamming13().fixOne(w);
            if (e) clean = false;
            if (e > 0) {
                scatter(m, c, kColumns, kRows, w);
                ++fixed;
            }
        }
        for (int r = 0; r < kDataRows; ++r) {
            std::uint64_t w = gather(m, r * kColumns, 1, kColumns);
            const int e = lmr::hamming15().fixOne(w);
            if (e) clean = false;
            if (e > 0) {
                scatter(m, r * kColumns, 1, kColumns, w);
                ++fixed;
            }
        }
    }
    data.clear();
    for (int r = 0; r < kDataRows; ++r)
        for (int c = r ? 0 : kReserved; c < kRowData; ++c) data.push_back(m[static_cast<std::size_t>(r * kColumns + c)]);
    return clean;
}

lmr::Bits linkControlEncode(const lmr::Bits& lc, unsigned mask) {
    std::vector<int> word;
    for (int i = 0; i < kLinkBits; i += 8) word.push_back(static_cast<int>(lmr::bitsValue(lc, static_cast<std::size_t>(i), 8)));
    lmr::rs12().encode(word);
    lmr::Bits b;
    for (std::size_t i = 0; i < word.size(); ++i) lmr::putBits(b, static_cast<std::uint64_t>(word[i]), 8);
    for (int i = 0; i < kBlockBits - kLinkBits; ++i) b[static_cast<std::size_t>(kLinkBits + i)] ^= mask >> (kBlockBits - kLinkBits - 1 - i) & 1;
    return b;
}

bool linkControlDecode(const lmr::Bits& block, unsigned mask, lmr::Bits& lc) {
    if (block.size() != static_cast<std::size_t>(kBlockBits)) return false;
    std::vector<int> word;
    for (int i = 0; i < kBlockBits; i += 8) {
        int v = static_cast<int>(lmr::bitsValue(block, static_cast<std::size_t>(i), 8));
        if (i >= kLinkBits) v ^= static_cast<int>(mask >> (kBlockBits - 8 - i) & 0xFF);
        word.push_back(v);
    }
    if (lmr::rs12().decode(word) < 0) return false;
    lc.clear();
    for (int i = 0; i < kLinkBits / 8; ++i) lmr::putBits(lc, static_cast<std::uint64_t>(word[static_cast<std::size_t>(i)]), 8);
    return true;
}

lmr::Bits controlEncode(const lmr::Bits& block, unsigned mask) {
    lmr::Bits b(block);
    b.resize(kControlBits, 0);
    lmr::putBits(b, (~lmr::crcCcitt(b, 0, kControlBits, 0) ^ mask) & 0xFFFF, kCrcBits);
    return b;
}

bool controlCheck(const lmr::Bits& block, unsigned mask) {
    return block.size() == static_cast<std::size_t>(kBlockBits) &&
           lmr::bitsValue(block, kControlBits, kCrcBits) == ((~lmr::crcCcitt(block, 0, kControlBits, 0) ^ mask) & 0xFFFF);
}

lmr::Bits embeddedEncode(const lmr::Bits& lc) {
    lmr::Bits m(kEmbeddedRows * kEmbeddedColumns, 0);
    const unsigned sum = byteSum(lc);
    std::size_t at = 0;
    for (int r = 0; r < kEmbeddedRows - 1; ++r) {
        const bool whole = r < kEmbeddedLong;
        unsigned d = lmr::bitsValue(lc, at, whole ? kRowData : kRowData - 1);
        at += static_cast<std::size_t>(whole ? kRowData : kRowData - 1);
        if (!whole) d = d << 1 | (sum >> (kSumBits - 1 - (r - kEmbeddedLong)) & 1);
        scatter(m, r * kEmbeddedColumns, 1, kEmbeddedColumns, lmr::hamming16().encode(d));
    }
    lmr::Bits air;
    for (int c = 0; c < kEmbeddedColumns; ++c) {
        unsigned char p = 0;
        for (int r = 0; r < kEmbeddedRows - 1; ++r) {
            p ^= m[static_cast<std::size_t>(r * kEmbeddedColumns + c)];
            air.push_back(m[static_cast<std::size_t>(r * kEmbeddedColumns + c)]);
        }
        air.push_back(p);
    }
    return air;
}

bool embeddedDecode(const lmr::Bits& air, lmr::Bits& lc) {
    if (air.size() != static_cast<std::size_t>(kEmbeddedRows * kEmbeddedColumns)) return false;
    lmr::Bits m(air.size());
    for (int c = 0; c < kEmbeddedColumns; ++c)
        for (int r = 0; r < kEmbeddedRows; ++r)
            m[static_cast<std::size_t>(r * kEmbeddedColumns + c)] = air[static_cast<std::size_t>(c * kEmbeddedRows + r)];
    lc.clear();
    unsigned sum = 0;
    for (int r = 0; r < kEmbeddedRows - 1; ++r) {
        std::uint64_t w = gather(m, r * kEmbeddedColumns, 1, kEmbeddedColumns);
        if (lmr::hamming16().fixOne(w) < 0) return false;
        scatter(m, r * kEmbeddedColumns, 1, kEmbeddedColumns, w);
        const unsigned d = static_cast<unsigned>(w >> (kEmbeddedColumns - kRowData));
        if (r < kEmbeddedLong) lmr::putBits(lc, d, kRowData);
        else {
            lmr::putBits(lc, d >> 1, kRowData - 1);
            sum = sum << 1 | (d & 1);
        }
    }
    for (int c = 0; c < kEmbeddedColumns; ++c) {
        unsigned char p = 0;
        for (int r = 0; r < kEmbeddedRows; ++r) p ^= m[static_cast<std::size_t>(r * kEmbeddedColumns + c)];
        if (p) return false;
    }
    return sum == byteSum(lc);
}

}  // namespace dmr

using namespace dmr;
using lmr::Bits;
using lmr::bitsValue;
using lmr::format;

namespace {

const double kInnerHz = 648;
const int kSps = static_cast<int>(lmr::kFourLevelRate / lmr::kFourLevelBaud);
const std::size_t kBlock = 480;               // samples handled at a time (10 ms)
const int kSlotSamples = 1440;                // 30 ms
const int kBurstDibits = kBurstBits / 2, kCachDibits = kCachBits / 2;
const int kSyncEndDibit = kSyncAt / 2 + lmr::kSyncSymbols - 1;   // the sync's last, in the burst
const int kAfterSync = (kBurstDibits - 1 - kSyncEndDibit) * kSps + 2 * kSps;   // samples needed past the sync
const double kFindCorrelation = 0.88, kNearCorrelation = 0.75;
const int kWindow = 4;                        // samples around the expected place
const int kMaxSlotTypeErrors = 2, kMaxEmbeddedErrors = 1;
const int kLostBursts = 24;                   // 720 ms
const int kRegridMisses = 2;
const double kTrack = 0.7, kTrackPeriod = 0.25;  // how much of a burst's timing error is followed
const double kMaxPeriodError = 0.3;           // samples a burst: 200 ppm
const int kSuperframe = 6;
const int kSameColours = 4;                   // colour codes alike before one is believed
const int kPrivacySeen = 2;
const int kNumberVotes = 8;
const double kCallTimeout = 1.0;
const double kQualityStep = 0.1;
const unsigned kEmergency = 0x80, kPrivacy = 0x40;   // service options

bool isVoice(int sync) { return sync == kBaseVoice || sync == kMobileVoice || sync == kDirect1Voice || sync == kDirect2Voice; }
bool isBase(int sync) { return sync == kBaseVoice || sync == kBaseData; }

}  // namespace

struct DmrDecoder::Impl {
    Impl()
        : rx(lmr::FourLevelRx::RootRaisedCosine, kInnerHz, std::vector<std::uint64_t>(kSyncWords, kSyncWords + kSyncs)),
          rate(0), centre(0) {
        clear();
    }

    // One of the two bursts that alternate.
    struct Lane {
        Lane() : frame(-1), sync(-1), privacy_seen(0), last(0) {}
        int frame;                      // the next voice burst of the superframe (1..5), -1: no voice
        int sync;                       // the last sync seen
        lmr::FourLevelRx::Hit hit;      // the last sync's level and offset
        Bits embedded;
        int privacy_seen;
        lmr::Call call;                 // as last told
        double last;
        lmr::SlotUse use;
    };

    lmr::FourLevelRx rx;
    lmr::Journal journal;
    double rate, centre;
    std::vector<std::complex<float> > in;
    long long taken;

    bool gridded, locked;
    long long search_from;
    double next;                        // the last sync symbol of the next burst
    double period;                      // from burst to burst
    int since;                          // bursts since the last sync
    int at, misses;                     // the lane of the next burst
    Lane lanes[2];
    int number_votes;                   // > 0: lane 0 is slot 1
    unsigned colour;
    int colour_seen;
    double carrier, snr, quality;
    unsigned good, bad;
    DmrCounters count;
    lmr::Network net;
    std::vector<std::complex<float> > points;
    mutable std::shared_ptr<const lmr::View> shown;

    void clear() {
        rx.reset();
        journal.reset();
        in.clear();
        taken = 0;
        search_from = 0;
        carrier = snr = quality = 0;
        good = bad = 0;
        count = DmrCounters();
        net = lmr::Network();
        points.clear();
        drop();
    }

    void drop() {
        gridded = locked = false;
        next = 0;
        period = kSlotSamples;
        since = 0;
        at = misses = 0;
        lanes[0] = lanes[1] = Lane();
        number_votes = 0;
        colour = 0;
        colour_seen = 0;
        shown.reset();
    }

    double timeOf(double sample) const { return journal.timeOf(sample, lmr::kFourLevelRate); }

    void run(const std::complex<float>* iq) {
        rx.push(iq, kBlock);
        shown.reset();
        while (gridded ? step() : hunt()) {}
        journal.expire(timeOf(static_cast<double>(rx.end())), kCallTimeout);
        const long long keep = gridded ? static_cast<long long>(next) - kSlotSamples : search_from;
        rx.discard(keep - (kSyncEndDibit + kCachDibits + 4) * kSps);
    }

    bool hunt() {
        lmr::FourLevelRx::Hit h;
        if (!rx.find(search_from, kFindCorrelation, h)) {
            search_from = std::max(search_from, rx.end() - kSps);
            return false;
        }
        startGrid(h);
        return true;
    }

    void startGrid(const lmr::FourLevelRx::Hit& h) {
        gridded = true;
        next = h.position;
        period = kSlotSamples;
        since = 0;
        at = misses = 0;
        number_votes = 0;
        lanes[0] = lanes[1] = Lane();
    }

    // The burst at `next`.  False: not all there yet.
    bool step() {
        if (next + kAfterSync >= rx.end()) return false;
        lmr::FourLevelRx::Hit h;
        Lane& lane = lanes[at];
        const double when = timeOf(next);
        bool ok = false;
        if (rx.near(next, kWindow, kNearCorrelation, h)) {
            ok = syncBurst(lane, h, when);
            if (ok) {
                const double late = h.position - next;
                next += kTrack * late;
                if (since) period += kTrackPeriod * late / since;
                period = std::max(kSlotSamples - kMaxPeriodError, std::min(kSlotSamples + kMaxPeriodError, period));
                since = 0;
            }
        } else if (lane.frame > 0) {
            ok = voiceBurst(lane, when);
        }
        if (ok) misses = 0;
        else {
            if (lane.frame > 0 && ++lane.frame >= kSuperframe) lane.frame = -1;
            ++misses;
        }
        if (!ok && misses >= kRegridMisses) {
            // Another transmission, not in step with this one?
            const long long from = static_cast<long long>(next) + kWindow + 1 - kSlotSamples;
            if (rx.find(from, kFindCorrelation, h) && h.position < next - kWindow - 1) {
                const int seen = misses;
                startGrid(h);
                misses = seen;
                return true;
            }
        }
        if (misses > kLostBursts || (!locked && misses > kSuperframe)) {
            search_from = static_cast<long long>(next) + kSps;
            if (locked) rx.unfollow();
            drop();
            return true;
        }
        next += period;
        ++since;
        at ^= 1;
        return true;
    }

    bool read(const lmr::FourLevelRx::Hit& h, double end, Bits& bits, lmr::FourLevelRx::Hit& fitted) {
        std::vector<float> soft;
        fitted = h;
        if (!rx.symbols(end - kSyncEndDibit * kSps, kBurstDibits, fitted, soft)) return false;
        bits.clear();
        for (std::size_t i = 0; i < soft.size(); ++i) lmr::putBits(bits, lmr::dibitOf(soft[i]), 2);
        points.clear();
        for (std::size_t i = 0; i < soft.size(); ++i) points.push_back(std::complex<float>(soft[i], 0));
        return true;
    }

    void rate_quality(double ber) { quality += kQualityStep * (lmr::qualityOf(ber) - quality); }

    // Which slot this lane is: from the CACH before a base station's burst.
    void number(const lmr::FourLevelRx::Hit& h, double end) {
        std::vector<float> soft;
        lmr::FourLevelRx::Hit f = h;
        if (!rx.symbols(end - (kSyncEndDibit + kCachDibits) * kSps, kCachDibits, f, soft)) return;
        Bits b;
        for (std::size_t i = 0; i < soft.size(); ++i) lmr::putBits(b, lmr::dibitOf(soft[i]), 2);
        std::uint64_t tact = 0;
        for (int i = 0; i < 7; ++i) tact = tact << 1 | b[static_cast<std::size_t>(kTactAt[i])];
        if (lmr::hamming7().fixOne(tact) != 0) return;   // (a code this small mends anything)
        const bool second = tact >> 5 & 1;
        const int vote = second == (at == 1) ? 1 : -1;
        number_votes = std::max(-kNumberVotes, std::min(kNumberVotes, number_votes + vote));
    }

    int slotOf(const Lane& lane) const {
        if (lane.sync == kDirect1Voice || lane.sync == kDirect1Data) return 1;
        if (lane.sync == kDirect2Voice || lane.sync == kDirect2Data) return 2;
        if (!isBase(lane.sync) || !number_votes) return 0;
        const int index = &lane == &lanes[0] ? 0 : 1;
        return (number_votes > 0) == (index == 0) ? 1 : 2;
    }

    // A colour code passed its code; `sure`: a checksum passed with it.
    void coloured(unsigned cc, bool sure, double when) {
        if (cc == colour) colour_seen = std::min(colour_seen + 1, kSameColours);
        else if (sure || --colour_seen <= 0) {
            colour = cc;
            colour_seen = 1;
        }
        if (sure) colour_seen = kSameColours;
        if (colour_seen < kSameColours || (locked && net.colourCode == colour)) return;
        const bool fresh = !net.known || net.colourCode != colour;
        locked = true;
        if (!fresh) return;
        net = lmr::Network();
        net.known = true;
        net.colourCode = colour;
        net.name = format("DMR CC %u", colour);
        journal.setTag(net.name);
        journal.event(when, "network found", false, true);
    }

    void follow(const lmr::FourLevelRx::Hit& h, double end) {
        const double kStep = locked ? 0.2 : 1.0;
        carrier += kStep * (h.offset * kInnerHz - carrier);
        const long long last = static_cast<long long>(end);
        snr += kStep * (rx.snrDb(last - kSyncEndDibit * kSps, last + (kBurstDibits - 1 - kSyncEndDibit) * kSps) - snr);
        if (locked) rx.follow(carrier);
    }

    bool syncBurst(Lane& lane, const lmr::FourLevelRx::Hit& h, double when) {
        Bits b;
        lmr::FourLevelRx::Hit f;
        if (!read(h, h.position, b, f)) return false;
        if (isVoice(h.sync)) {
            // Nothing in this burst checks itself: only a very clean sync
            // counts, and what follows must bear it out.
            if (!locked && h.correlation < kFindCorrelation) return false;
            lane.sync = h.sync;
            lane.hit = f;
            lane.frame = 1;
            lane.embedded.clear();
            lane.privacy_seen = 0;
            if (isBase(h.sync)) number(f, h.position);
            if (locked) {
                ++count.bursts;
                follow(f, h.position);
                speaking(lane, when);
            }
            return true;
        }
        const unsigned word = bitsValue(b, kHalfInfo, kHalfSlotType) << kHalfSlotType | bitsValue(b, kSyncAt + 48, kHalfSlotType);
        unsigned type = 0;
        const int errors = lmr::golay20().nearest(word, kMaxSlotTypeErrors, type);
        if (errors < 0) {
            if (locked) {
                ++bad;
                rate_quality(1);
            }
            return false;
        }
        lane.sync = h.sync;
        lane.hit = f;
        lane.frame = -1;
        ++count.bursts;
        rate_quality(static_cast<double>(errors) / 20);
        if (isBase(h.sync)) number(f, h.position);
        const unsigned cc = type >> 4;
        const bool checked = data(lane, b, type & 0xF, cc, when);
        if (!checked) coloured(cc, false, when);
        follow(f, h.position);
        return true;
    }

    // A data burst.  True: a checksum passed (the colour code is sure).
    bool data(Lane& lane, const Bits& b, unsigned type, unsigned cc, double when) {
        lane.use.traffic = false;
        if (type == kIdle) {
            ++count.idles;
            lane.use.use = "idle";
            return false;
        }
        if (type != kVoiceHeader && type != kTerminator && type != kControlBlock && type != kPrivacyHeader) {
            ++count.dataBursts;
            lane.use.use = "data";
            lane.use.traffic = true;
            return false;
        }
        Bits air(b.begin(), b.begin() + kHalfInfo), block, lc;
        air.insert(air.end(), b.end() - kHalfInfo, b.end());
        int fixed = 0;
        bool ok = bptcDecode(air, block, fixed);
        if (ok && type == kControlBlock) ok = controlCheck(block, kControlMask);
        else if (ok && type == kPrivacyHeader) ok = controlCheck(block, kPrivacyMask);
        else if (ok) ok = linkControlDecode(block, type == kVoiceHeader ? kHeaderMask : kTerminatorMask, lc);
        if (!ok) {
            ++bad;
            rate_quality(1);
            return false;
        }
        ++good;
        rate_quality(static_cast<double>(fixed) / kInfoBits);
        coloured(cc, true, when);
        if (type == kControlBlock) {
            ++count.controlBlocks;
            lane.use.use = "control";
            control(lane, block, when);
        } else if (type == kPrivacyHeader) {
            ++count.privacyHeaders;
            lane.call.encrypted = true;
            if (lane.call.group) journal.heard(when, lane.call);
        } else if (type == kVoiceHeader) {
            ++count.headers;
            linkControl(lane, lc, when);
        } else {
            ++count.terminators;
            lane.use.use = "idle";
            journal.ended(when, slotOf(lane), 0, true);
            lane.call = lmr::Call();
            lane.last = 0;
        }
        return true;
    }

    // Bursts B to F of a voice superframe.
    bool voiceBurst(Lane& lane, double when) {
        const unsigned kSingle = 0, kFirst = 1, kLast = 2;
        Bits b;
        lmr::FourLevelRx::Hit f;
        if (!read(lane.hit, next, b, f)) return false;
        const unsigned word = bitsValue(b, kSyncAt, 8) << 8 | bitsValue(b, kSyncAt + 40, 8);
        unsigned emb = 0;
        const int errors = lmr::residue16().nearest(word, kMaxEmbeddedErrors, emb);
        if (errors < 0 || (locked && emb >> 3 != colour)) {
            if (locked) {
                ++bad;
                rate_quality(1);
            }
            return false;
        }
        ++count.bursts;
        rate_quality(static_cast<double>(errors) / 16);
        const unsigned part = emb & 3;
        const int frame = lane.frame;
        coloured(emb >> 3, false, when);
        lane.frame = frame + 1 < kSuperframe ? frame + 1 : -1;
        if (emb >> 2 & 1) ++lane.privacy_seen;
        if (locked) follow(f, next);
        // Bursts B..E: a quarter of the link control each.
        const std::size_t have = lane.embedded.size(), kPiece = 32;
        if (part == kFirst) lane.embedded.clear();
        if (part != kSingle && (part == kFirst || have == static_cast<std::size_t>(frame - 1) * kPiece)) {
            lane.embedded.insert(lane.embedded.end(), b.begin() + kSyncAt + 8, b.begin() + kSyncAt + 40);
            Bits lc;
            if (part == kLast && lane.embedded.size() == 4 * kPiece) {
                if (embeddedDecode(lane.embedded, lc)) {
                    ++good;
                    ++count.embedded;
                    coloured(emb >> 3, true, when);
                    linkControl(lane, lc, when);
                } else {
                    ++bad;
                    rate_quality(1);
                }
                lane.embedded.clear();
            }
        }
        if (locked) speaking(lane, when);
        return true;
    }

    // Voice is on: keeps the call alive, marks it private.
    void speaking(Lane& lane, double when) {
        lane.use.use = "voice";
        lane.use.traffic = true;
        if (lane.privacy_seen >= kPrivacySeen) lane.call.encrypted = true;
        if (lane.call.group) journal.heard(when, lane.call);
    }

    // Full link control (72 bits, TS 102 361-2 7.1).
    void linkControl(Lane& lane, const Bits& b, double when) {
        const unsigned kGroup = 0, kUnit = 3;
        const unsigned op = bitsValue(b, 2, 6), options = bitsValue(b, 16, 8);
        lane.use.use = "voice";
        lane.use.traffic = true;
        if (bitsValue(b, 0, 1)) {   // the message itself is protected
            lane.call.encrypted = true;
            return;
        }
        if (op != kGroup && op != kUnit) return;   // talker alias, position ...
        lmr::Call c;
        c.slot = slotOf(lane);
        c.groupCall = op == kGroup;
        c.group = bitsValue(b, 24, 24);
        c.source = bitsValue(b, 48, 24);
        c.emergency = (options & kEmergency) != 0;
        c.encrypted = (options & kPrivacy) != 0;
        if (c.group == lane.call.group && c.groupCall == lane.call.groupCall) c.encrypted = c.encrypted || lane.call.encrypted;
        else if (lane.call.group) journal.ended(when, lane.call.slot, 0, true);
        lane.call = c;
        journal.heard(when, c);
    }

    // CSBK (TS 102 361-2 7.2, -4 7.1).
    void control(Lane& lane, const Bits& b, double when) {
        const unsigned kAloha = 0x19, kUnitVoice = 0x30, kGroupVoice = 0x31, kBroadcastVoice = 0x32, kActivate = 0x38, kPreamble = 0x3D;
        if (bitsValue(b, 1, 1) || bitsValue(b, 8, 8)) return;   // protected, or a manufacturer's own
        const unsigned op = bitsValue(b, 2, 6);
        const unsigned to = bitsValue(b, 32, 24), from = bitsValue(b, 56, 24);
        if (op == kPreamble) {
            // A preamble comes many times over, counting down: told once.
            const double kAgain = 2.0;
            if (when - lane.last > kAgain || !lane.last)
                journal.event(when, format("preamble%s, %s %u from %u", place(lane).c_str(), bitsValue(b, 17, 1) ? "group" : "unit", to, from));
            lane.last = when;
        } else if (op == kActivate) {
            journal.event(when, format("repeater woken by %u", from));
        } else if (op == kAloha) {
            const unsigned identity = bitsValue(b, 40, 16);
            if (identity == net.systemId) return;
            net.systemId = identity;
            net.details.assign(1, format("Tier III control channel, system identity %u", identity));
            journal.event(when, net.details[0], false, true);
        } else if (op == kUnitVoice || op == kGroupVoice || op == kBroadcastVoice) {
            lmr::Call c;
            c.groupCall = op != kUnitVoice;
            c.group = to;
            c.source = from;
            c.emergency = bitsValue(b, 30, 1) != 0;
            c.slot = static_cast<int>(bitsValue(b, 28, 1)) + 1;
            c.detail = format("granted channel %u", bitsValue(b, 16, 12));
            if (c.group) journal.heard(when, c);
        }
    }

    std::string place(const Lane& lane) const {
        const int s = slotOf(lane);
        return s ? format(" slot %d", s) : std::string();
    }
};

DmrDecoder::DmrDecoder() : impl_(new Impl) {}
DmrDecoder::~DmrDecoder() {}

void DmrDecoder::reset() {
    impl_->clear();
    impl_->rate = impl_->centre = 0;
}

void DmrDecoder::process(const float* audio, std::size_t n, double rate) {
    (void)audio;
    (void)n;
    (void)rate;
}

void DmrDecoder::setTimestamp(double unixSeconds) { impl_->journal.setClock(unixSeconds, impl_->taken); }

void DmrDecoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz) {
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

void DmrDecoder::takeText(std::string& out) { impl_->journal.takeText(out); }

Status DmrDecoder::status() const {
    const Impl& m = *impl_;
    Status s;
    s.mode = "DMR";
    s.baud = lmr::kFourLevelBaud;
    s.characters = m.journal.characters();
    if (m.rate != 0 && m.rate != lmr::kFourLevelRate) {
        s.info = lmr::rateNeeded(lmr::kFourLevelRate, m.rate);
        return s;
    }
    s.signal = s.locked = m.locked;
    if (!s.locked) {
        s.info = "looking for DMR";
        return s;
    }
    s.snrDb = m.snr;
    s.quality = m.quality;
    s.info = m.net.name + format("  %u calls  voice not decoded", static_cast<unsigned>(m.journal.activeCalls()));
    return s;
}

std::shared_ptr<const lmr::View> DmrDecoder::view() const {
    const Impl& m = *impl_;
    if (!m.shown) {
        std::shared_ptr<lmr::View> v(new lmr::View);
        v->kind = Kind::Dmr;
        v->network = m.net;
        v->calls = m.journal.calls();
        v->events = m.journal.events();
        for (int i = 0; m.locked && i < 2; ++i) {
            lmr::SlotUse u = m.lanes[i].use;
            u.slot = m.slotOf(m.lanes[i]);
            if (u.slot) v->slots.push_back(u);
        }
        std::sort(v->slots.begin(), v->slots.end(), [](const lmr::SlotUse& a, const lmr::SlotUse& b) { return a.slot < b.slot; });
        v->fourLevel = true;
        v->symbols = m.points;
        v->offsetHz = m.carrier;
        v->framesGood = m.good;
        v->framesBad = m.bad;
        m.shown = v;
    }
    return m.shown;
}

DmrCounters DmrDecoder::counters() const { return impl_->count; }

}  // namespace dec
