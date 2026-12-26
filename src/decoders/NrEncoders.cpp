// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/NrEncoders.cpp
//  Layer:  Library libtuiradio-decoders
//
//  See NrEncoders.h.
// ============================================================================
#include "NrEncoders.h"

#include <algorithm>
#include <cmath>
#include <random>

namespace dec {
namespace nr {

namespace {

const double kPi = 3.14159265358979323846;
const double kFrameSeconds = 0.01, kPrefixShare = 9.0 / 128;
const int kFrames = 1024;
const int kBlockFrames = 2;                      // SS blocks and SIB1 come every 20 ms
const double kPilotBoost = 1.41421356237309505;  // of the data's reference symbols (3 dB)
const unsigned kNoise = 0x6E72;

typedef std::complex<double> Cd;

struct Air {
    std::vector<Cf>* iq;
    double tuned, rate;  // the receiver's, by a perfect clock
    double amplitude;
};

// One symbol: values[i] on the carrier at firstHz + i x spacing, its useful
// part from `start` seconds on.
void addSymbol(const Air& air, double start, double firstHz, double spacing, const std::vector<Cf>& values) {
    const double useful = 1 / spacing, from = start - useful * kPrefixShare;
    const long long first = std::max(0LL, static_cast<long long>(std::ceil(from * air.rate)));
    const long long last = std::min(static_cast<long long>(air.iq->size()), static_cast<long long>(std::ceil((start + useful) * air.rate)));
    if (first >= last) return;
    std::vector<Cd> sum(static_cast<std::size_t>(last - first));
    const double turned = std::fmod(air.tuned * start, 1.0);  // by the tuning, until the symbol starts
    const double t0 = static_cast<double>(first) / air.rate - start;
    for (std::size_t i = 0; i < values.size(); ++i) {
        if (values[i] == Cf()) continue;
        const double hz = firstHz + static_cast<double>(i) * spacing - air.tuned;
        Cd v = Cd(values[i]) * air.amplitude * std::polar(1.0, 2 * kPi * (hz * t0 - turned));
        const Cd step = std::polar(1.0, 2 * kPi * hz / air.rate);
        for (std::size_t n = 0; n < sum.size(); ++n) {
            sum[n] += v;
            v *= step;
        }
    }
    for (std::size_t n = 0; n < sum.size(); ++n) (*air.iq)[static_cast<std::size_t>(first) + n] += Cf(sum[n]);
}

void addBlock(const Air& air, const Transmission& t, const Mib& mib, double frameAt) {
    std::vector<std::vector<Cf> > y(kBlockSymbols, std::vector<Cf>(kBlockCarriers));
    std::vector<float> p, s;
    pss(t.cell % 3, p);
    sss(t.cell, s);
    for (int k = 0; k < kSyncCarriers; ++k) {
        y[0][kSyncFirst + k] = p[k];
        y[2][kSyncFirst + k] = s[k];
    }
    std::vector<Re> references, data;
    std::vector<Cf> r;
    pbchRes(t.cell, references, data);
    pbchReference(t.cell, t.blocks == 4 ? t.blockIndex + 4 * mib.halfFrame : t.blockIndex, r);
    for (std::size_t i = 0; i < references.size(); ++i) y[references[i].symbol][references[i].carrier] = r[i];
    Bits payload, word, coded, scrambling;
    mibBits(mib, payload);
    pbchWord(payload, t.cell, word);
    PolarCode(kPbchWord, kPbchBits).encode(word, coded);
    pbchScrambling(t.cell, t.blockIndex, scrambling);
    for (int i = 0; i < kPbchBits; ++i) coded[i] ^= scrambling[i];
    qpsk(coded, r);
    for (std::size_t i = 0; i < data.size(); ++i) y[data[i].symbol][data[i].carrier] = r[i];
    const int symbol = blockSymbol(t.blockIndex, t.caseB);
    const int at = mib.halfFrame * static_cast<int>(kRate * kFrameSeconds / 2) + symbol / kSlotSymbols * slotSamples(t.scsKHz) + usefulStart(symbol % kSlotSymbols, t.scsKHz);
    for (int l = 0; l < kBlockSymbols; ++l)
        addSymbol(air, frameAt + (at + l * symbolSamples(t.scsKHz)) / kRate, t.ssbHz - kBlockCarriers / 2 * t.scsKHz * 1e3, t.scsKHz * 1e3, y[l]);
}

void addSib1(const Air& air, const Transmission& t, const Coreset& set, const Occasion& o, double frameAt, int rv) {
    const double firstHz = t.ssbHz - (kBlockCarriers / 2 + 12 * set.offset) * t.scsKHz * 1e3 - t.mib.kSsb * 15e3;
    Dci d;
    Allocation a;
    d.time = t.time;
    d.mcs = t.mcs;
    d.rv = rv;
    d.interleaved = t.interleaved;
    d.otherSi = t.otherSi;
    int count = 1;
    for (; count <= set.prb; ++count) {
        d.riv = rivOf(set.prb, 0, count);
        if (allocation(d, set.prb, t.mib.dmrsPosition, a) && a.blockBits >= static_cast<int>(8 * t.sib1.size())) break;
    }
    if (count > set.prb) return;
    std::vector<std::vector<Cf> > y(kSlotSymbols, std::vector<Cf>(12 * set.prb));
    std::vector<Cf> r;
    // the announcement, in the first elements
    Bits word, coded, scrambling;
    dciWord(d, set.prb, word);
    PolarCode(static_cast<int>(word.size()), 108 * t.level).encode(word, coded);
    gold(static_cast<uint32_t>(t.cell), 108 * t.level, scrambling);
    for (std::size_t i = 0; i < coded.size(); ++i) coded[i] ^= scrambling[i];
    qpsk(coded, r);
    std::vector<std::vector<Re> > cce;
    controlElements(set, t.cell, cce);
    if (static_cast<int>(cce.size()) < t.level) return;
    std::vector<int> places;  // symbol x carriers + carrier
    for (int c = 0; c < t.level; ++c)
        for (std::size_t g = 0; g < cce[c].size(); ++g)
            for (int k = 0; k < 12; ++k) places.push_back((cce[c][g].symbol * set.prb + cce[c][g].carrier) * 12 + k);
    std::sort(places.begin(), places.end());
    std::vector<std::vector<Cf> > pilots(set.symbols);
    for (int l = 0; l < set.symbols; ++l) controlReference(t.cell, o.slot, o.symbol + l, 3 * set.prb, pilots[l]);
    std::size_t next = 0;
    for (std::size_t i = 0; i < places.size(); ++i) {
        const int l = places[i] / (12 * set.prb), k = places[i] % (12 * set.prb);
        y[o.symbol + l][k] = k % 4 == 1 ? pilots[l][k / 4] : r[next++];
    }
    // the data
    Bits block, circle;
    for (std::size_t i = 0; i < t.sib1.size(); ++i) appendBits(block, t.sib1[i], 8);
    block.resize(a.blockBits, 0);
    const LdpcCode code(a.blockBits);
    code.encode(block, circle);
    std::vector<int> map;
    code.sentMap(a.codedBits, rv, map);
    gold((kSiRnti << 15) + static_cast<uint32_t>(t.cell), a.codedBits, scrambling);
    Bits sent(a.codedBits);
    for (int i = 0; i < a.codedBits; ++i) sent[i] = circle[map[i % 2 * (a.codedBits / 2) + i / 2]] ^ scrambling[i];
    qpsk(sent, r);
    next = 0;
    for (std::size_t i = 0; i < a.data.size(); ++i)
        for (std::size_t p = 0; p < a.prbs.size(); ++p)
            for (int k = 0; k < 12; ++k) y[a.data[i]][12 * a.prbs[p] + k] = r[next++];
    for (std::size_t i = 0; i < a.reference.size(); ++i) {
        controlReference(t.cell, o.slot, a.reference[i], 6 * set.prb, r);
        for (std::size_t p = 0; p < a.prbs.size(); ++p)
            for (int k = 0; k < 6; ++k) y[a.reference[i]][12 * a.prbs[p] + 2 * k] = r[6 * a.prbs[p] + k] * static_cast<float>(kPilotBoost);
    }
    for (int l = 0; l < kSlotSymbols; ++l)
        addSymbol(air, frameAt + (o.slot * slotSamples(t.scsKHz) + usefulStart(l, t.scsKHz)) / kRate, firstHz, t.scsKHz * 1e3, y[l]);
}

}  // namespace

void addIq(std::vector<Cf>& iq, double carrierHz, double clockPpm, const Transmission& t) {
    static const int kVersions[4] = {0, 2, 3, 1};
    const Air air = {&iq, carrierHz * (1 + clockPpm * 1e-6), kRate * (1 + clockPpm * 1e-6), t.amplitude};
    const double end = static_cast<double>(iq.size()) / air.rate;
    Coreset set;
    const bool sib1 = !t.sib1.empty() && coresetZero(t.scsKHz, t.mib.coresetZero, set);
    const Occasion o = searchSpaceZero(t.scsKHz, t.mib.searchSpaceZero, t.blockIndex, set.symbols);
    for (int f = 0; t.startSeconds + f * kFrameSeconds < end; ++f) {
        const double at = t.startSeconds + f * kFrameSeconds;
        Mib m = t.mib;
        m.frameNumber = (t.mib.frameNumber + f) % kFrames;
        if (f % kBlockFrames == 0) addBlock(air, t, m, at);
        if (sib1 && m.frameNumber % kBlockFrames == o.oddFrame) addSib1(air, t, set, o, at, kVersions[f / kBlockFrames % 4]);
    }
}

void addNoise(std::vector<Cf>& iq, double power, unsigned seed) {
    std::mt19937 engine(kNoise + seed);
    // (Box-Muller by hand: the library's distribution differs between systems)
    const double span = static_cast<double>(std::mt19937::max()) + 1;
    for (std::size_t i = 0; i < iq.size(); ++i) {
        const double u = (engine() + 1.0) / span, a = 2 * kPi * (engine() / span);
        iq[i] += Cf(std::polar(std::sqrt(-power * std::log(u)), a));
    }
}

std::vector<unsigned char> buildSib1(const Sib1& s) {
    Bits b;
    appendBits(b, 1, 2);  // c1, systemInformationBlockType1
    appendBits(b, s.haveMinLevel, 1);
    appendBits(b, 0, 10);
    if (s.haveMinLevel) {
        appendBits(b, 0, 4);
        appendBits(b, static_cast<unsigned>(s.minLevelDbm / 2 + 70), 6);
    }
    appendBits(b, 0, 2);
    appendBits(b, static_cast<unsigned>(s.access.size()) - 1, 4);
    std::string mcc;
    for (std::size_t i = 0; i < s.access.size(); ++i) {
        const Access& a = s.access[i];
        appendBits(b, 0, 1);
        appendBits(b, a.haveArea, 1);
        appendBits(b, 0, 1);
        appendBits(b, static_cast<unsigned>(a.networks.size()) - 1, 4);
        for (std::size_t p = 0; p < a.networks.size(); ++p) {
            const bool same = a.networks[p].mcc == mcc;  // (left out: the one before)
            mcc = a.networks[p].mcc;
            appendBits(b, !same, 1);
            for (std::size_t d = 0; !same && d < mcc.size(); ++d) appendBits(b, static_cast<unsigned>(mcc[d] - '0'), 4);
            appendBits(b, a.networks[p].mnc.size() == 3, 1);
            for (std::size_t d = 0; d < a.networks[p].mnc.size(); ++d) appendBits(b, static_cast<unsigned>(a.networks[p].mnc[d] - '0'), 4);
        }
        if (a.haveArea) appendBits(b, static_cast<unsigned>(a.areaCode), 24);
        appendBits(b, static_cast<unsigned>(a.cellIdentity >> 32), 4);
        appendBits(b, static_cast<unsigned>(a.cellIdentity & 0xFFFFFFFFu), 32);
        appendBits(b, !a.reserved, 1);
    }
    while (b.size() % 8) b.push_back(0);
    std::vector<unsigned char> bytes(b.size() / 8);
    for (std::size_t i = 0; i < bytes.size(); ++i) bytes[i] = static_cast<unsigned char>(field(b, 8 * i, 8));
    return bytes;
}

}  // namespace nr
}  // namespace dec
