// ============================================================================
//  TUIRadio - tests of the 5G NR decoder (src/decoders/Nr*).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_nr.cpp
//
//  What it checks
//  --------------
//    - published values: CRC-16 / CRC-24C check words, the start of the PSS;
//    - the codes through noise: polar at every size used, LDPC at every size
//      SIB1 can have and every redundancy version;
//    - every announcement (DCI) a sender could make stays in bounds;
//    - whole cells, 15 and 30 kHz, at several SNR, places in the band, clock
//      errors, control regions, beams, with an echo; the MIB alone where
//      SIB1 is not to be had;
//    - two cells, two beams, a cell folded into the band; noise, silence and
//      LTE give no cell;
//    - SIB1 from hostile bytes never reads past its end;
//    - the decoder: samples in pieces as whole, reset, wrong rate, destroyed
//      during a search.
//  All synthetic: no recording from the air is in the repository.
// ============================================================================
#include "decoders/LteEncoders.h"
#include "decoders/Nr.h"
#include "decoders/NrEncoders.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <string>
#include <thread>

using namespace dec;

namespace {

const std::size_t kBlock = 1536000;  // 100 ms
const double kLow = 778e6, kHigh = 3500e6;
const double kLowPoint = 648 * 1.2e6 + 0.15e6, kHighPoint = 3000e6 + 346 * 1.44e6;  // GSCN 1944, 7845

int g_failures = 0;
void check(bool ok, const std::string& name, const std::string& detail = "") {
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    std::fflush(stdout);
}

nr::Sib1 sample() {
    nr::Sib1 s;
    nr::Access a;
    nr::Plmn p;
    p.mcc = "001";
    p.mnc = "01";
    a.networks.push_back(p);
    p.mnc = "012";
    a.networks.push_back(p);
    a.haveArea = true;
    a.areaCode = 0x123456;
    a.cellIdentity = 0x987654321ULL;
    s.access.push_back(a);
    a.networks.resize(1);
    a.networks[0].mcc = "999";
    a.haveArea = false;
    a.areaCode = 0;
    a.cellIdentity = 5;
    a.reserved = true;
    s.access.push_back(a);
    s.haveMinLevel = true;
    s.minLevelDbm = -120;
    return s;
}

bool same(const nr::Sib1& a, const nr::Sib1& b) {
    if (a.access.size() != b.access.size() || a.haveMinLevel != b.haveMinLevel || a.minLevelDbm != b.minLevelDbm) return false;
    for (std::size_t i = 0; i < a.access.size(); ++i) {
        const nr::Access &x = a.access[i], &y = b.access[i];
        if (x.networks.size() != y.networks.size() || x.haveArea != y.haveArea || x.areaCode != y.areaCode || x.cellIdentity != y.cellIdentity || x.reserved != y.reserved) return false;
        for (std::size_t p = 0; p < x.networks.size(); ++p)
            if (x.networks[p].mcc != y.networks[p].mcc || x.networks[p].mnc != y.networks[p].mnc) return false;
    }
    return true;
}

nr::Transmission cell(int id, int scs) {
    nr::Transmission t;
    t.cell = id;
    t.scsKHz = scs;
    t.ssbHz = scs == 15 ? kLowPoint : kHighPoint;
    t.blocks = scs == 15 ? 4 : 8;
    t.blockIndex = 1;
    t.mib.frameNumber = 1021;  // (over the frame number's end)
    t.mib.scsCommonKHz = scs;
    t.mib.kSsb = scs == 15 ? 5 : 6;
    t.mib.coresetZero = scs == 15 ? 6 : 1;
    t.mib.searchSpaceZero = 2;
    t.sib1 = nr::buildSib1(sample());
    t.sib1.resize(80);
    t.startSeconds = -0.0037;
    return t;
}

double noiseFor(const nr::Transmission& t, double snrDb) { return nr::usefulSamples(t.scsKHz) * t.amplitude * t.amplitude / std::pow(10, snrDb / 10); }

std::string describe(const std::vector<nr::Cell>& f) {
    std::string s = std::to_string(f.size()) + " found";
    for (std::size_t i = 0; i < f.size(); ++i) {
        char b[200];
        std::snprintf(b, sizeof b, "; id %d, %.2f MHz %+.0f Hz, %.1f dB, beam %d, SFN %d, %s", f[i].id, f[i].ssbHz / 1e6, f[i].offsetHz, f[i].snrDb, f[i].blockIndex,
                      f[i].haveMib ? f[i].mib.frameNumber : -1, nr::sib1StateText(f[i].sib1State));
        s += b;
    }
    return s;
}

void constants() {
    nr::Bits b;
    const std::string s = "123456789";
    for (std::size_t i = 0; i < s.size(); ++i) nr::appendBits(b, static_cast<unsigned char>(s[i]), 8);
    check(nr::crcBits(b, b.size(), nr::kCrc16, 16) == 0x31C3, "CRC-16 (XMODEM check word)");
    check(nr::crcBits(b, b.size(), nr::kCrc24c, 24) == 0xF48279, "CRC-24C (5G-NR-C check word)");
    std::vector<float> d;
    nr::pss(0, d);
    const float start[7] = {1, -1, -1, 1, -1, -1, -1};
    check(d.size() == 127 && std::equal(start, start + 7, d.begin()), "PSS of N_ID2 = 0 starts as published");
}

void codes() {
    std::mt19937 random(3);
    std::normal_distribution<float> g(0.f, 1.f);
    const auto noisy = [&](const nr::Bits& sent, float sigma) {
        std::vector<float> l(sent.size());
        for (std::size_t i = 0; i < l.size(); ++i) l[i] = ((sent[i] ? -1.f : 1.f) + sigma * g(random)) * 2 / (sigma * sigma);
        return l;
    };
    int bad = 0;
    const int kPrbs[3] = {24, 48, 96};
    for (int p = 0; p < 4; ++p)
        for (int level = 4; level <= 16; level *= 2) {
            const int k = p < 3 ? nr::dciBits(kPrbs[p]) + 24 : nr::kPbchWord, e = p < 3 ? 108 * level : nr::kPbchBits;
            const nr::PolarCode code(k, e);
            nr::Bits word(k), sent;
            for (int i = 0; i < k; ++i) word[i] = random() & 1;
            code.encode(word, sent);
            std::vector<nr::Bits> words;
            code.decode(noisy(sent, e < 500 ? 0.9f : 1.2f), 8, words);
            bad += std::find(words.begin(), words.end(), word) == words.end();
        }
    check(bad == 0, "polar code: PBCH and every DCI size and level, through noise", std::to_string(bad) + " wrong");
    bad = 0;
    int count = 0;
    for (int bits = 24; bits <= 2976; bits += bits < 400 ? 40 : 184)
        for (int rv = 0; rv < 4; ++rv, ++count) {
            const nr::LdpcCode code(bits);
            nr::Bits block(bits), circle, back;
            for (int i = 0; i < bits; ++i) block[i] = random() & 1;
            code.encode(block, circle);
            std::vector<int> map;
            code.sentMap(code.circle() - 8, rv, map);  // (about all of it: rate below 1/5)
            nr::Bits sent(map.size());
            for (std::size_t i = 0; i < map.size(); ++i) sent[i] = circle[map[i]];
            const std::vector<float> l = noisy(sent, 1.0f);
            std::vector<float> sum(code.circle(), 0.f);
            for (std::size_t i = 0; i < map.size(); ++i) sum[map[i]] += l[i];
            bad += !code.decode(sum, 30, back) || back != block;
        }
    check(bad == 0, "LDPC code: block sizes 24 to 2976, four redundancy versions, through noise", std::to_string(bad) + " of " + std::to_string(count) + " wrong");
}

void announcements() {
    std::mt19937 random(4);
    int wrong = 0, good = 0;
    for (int i = 0; i < 200000; ++i) {
        const int prb = i % 3 == 0 ? 24 : i % 3 == 1 ? 48 : 96;
        nr::Dci d;
        d.riv = static_cast<int>(random() % (1u << (nr::dciBits(prb) - 28)));
        d.time = random() % 16;
        d.interleaved = random() & 1;
        d.mcs = random() % 32;
        d.rv = random() % 4;
        nr::Allocation a;
        if (!nr::allocation(d, prb, 2 + static_cast<int>(random() % 2), a)) continue;
        ++good;
        std::vector<int> p(a.prbs);
        std::sort(p.begin(), p.end());
        wrong += p.empty() || p.front() < 0 || p.back() >= prb || std::unique(p.begin(), p.end()) != p.end();
        wrong += a.data.empty() || a.reference.empty() || a.data.back() > 13 || a.reference.back() > 13 || a.blockBits < 24 || a.blockBits > 2976 ||
                 a.codedBits != static_cast<int>(24 * a.data.size() * a.prbs.size());
    }
    check(wrong == 0 && good > 1000, "every announcement gives an allocation in bounds or none", std::to_string(good) + " valid");
}

void cells() {
    struct Case { const char* name; double snr, ppm, moved; int id, scs, index, blocks, coreset, space, level, mcs, time; bool interleaved; nr::Sib1State sib1; };
    const nr::Sib1State kRead = nr::Sib1State::Read;
    const Case kCases[] = {
        {"15 kHz", 20, 0, 0, 0, 15, 0, 4, 6, 0, 8, 4, 0, false, kRead},
        {"15 kHz, clock 14 ppm off", 3, 14, 4.8e6, 1007, 15, 1, 4, 6, 2, 8, 4, 0, false, kRead},
        {"15 kHz, weak", -4, -11, -3.6e6, 321, 15, 1, 4, 9, 2, 8, 2, 0, false, kRead},
        {"15 kHz, off the GSCN raster", 6, 10, 0.05e6, 91, 15, 2, 4, 7, 8, 8, 4, 0, false, kRead},
        {"15 kHz, 24 blocks, interleaved", 8, 5, 0, 505, 15, 3, 4, 0, 2, 4, 5, 0, true, kRead},
        {"15 kHz, three symbols, two blocks a slot", 8, -5, 0, 77, 15, 3, 4, 11, 3, 16, 4, 1, false, kRead},
        {"30 kHz", 20, 0, 0, 700, 30, 0, 8, 1, 0, 8, 4, 0, false, kRead},
        {"30 kHz, block 5 of 8, clock -13 ppm", 3, -13, 2.88e6, 701, 30, 5, 8, 3, 4, 8, 4, 0, false, kRead},
        {"30 kHz, weak", -4, 9, -1.44e6, 702, 30, 7, 8, 1, 4, 8, 2, 0, false, kRead},
        {"30 kHz, 48 blocks partly outside", 12, 3, 0, 250, 30, 2, 8, 11, 2, 8, 0, 0, false, kRead}};
    nr::Receiver rx;
    for (std::size_t i = 0; i < sizeof kCases / sizeof kCases[0]; ++i) {
        const Case& k = kCases[i];
        nr::Transmission t = cell(k.id, k.scs);
        const double tuned = k.scs == 15 ? kLow : kHigh;
        t.ssbHz += k.moved;
        t.blockIndex = k.index;
        t.blocks = k.blocks;
        t.mib.coresetZero = k.coreset;
        t.mib.searchSpaceZero = k.space;
        t.mib.halfFrame = i % 2;
        t.level = k.level;
        t.mcs = k.mcs;
        t.time = k.time;
        t.interleaved = k.interleaved;
        std::vector<nr::Cf> x(kBlock);
        nr::addIq(x, tuned, k.ppm, t);
        nr::addNoise(x, noiseFor(t, k.snr), static_cast<unsigned>(i));
        const std::vector<nr::Cell> f = rx.search(&x[0], x.size(), nr::kRate, tuned);
        bool ok = f.size() == 1 && f[0].id == k.id && f[0].scsKHz == k.scs && f[0].haveMib;
        ok = ok && std::fabs(f[0].ssbHz - t.ssbHz) < 1 && std::fabs(f[0].offsetHz + k.ppm * 1e-6 * tuned) < 0.05 * k.scs * 1e3;
        ok = ok && f[0].blockIndex == k.index && f[0].mib.halfFrame == t.mib.halfFrame && f[0].mib.coresetZero == k.coreset && f[0].mib.searchSpaceZero == k.space && f[0].mib.kSsb == t.mib.kSsb;
        ok = ok && f[0].mib.frameNumber % 2 == 1 && std::fabs(f[0].snrDb - std::min(k.snr, 24.0)) < 4;
        ok = ok && f[0].sib1State == k.sib1 && (k.sib1 != kRead || same(f[0].sib1, sample()));
        char name[160];
        std::snprintf(name, sizeof name, "%s, %.0f dB", k.name, k.snr);
        check(ok, name, describe(f));
    }
}

void others() {
    nr::Receiver rx;
    {   // two cells on one raster point; a third below them, by two beams
        nr::Transmission a = cell(12, 15), b = cell(271, 15), c = cell(600, 15);
        b.startSeconds += 0.0061;
        b.amplitude = 0.7;
        c.ssbHz -= 3.6e6;
        std::vector<nr::Cf> x(kBlock);
        nr::addIq(x, kLow, 4, a);
        nr::addIq(x, kLow, 4, b);
        nr::addIq(x, kLow, 4, c);
        c.blockIndex = 2;
        c.amplitude = 0.8;
        nr::addIq(x, kLow, 4, c);
        nr::addNoise(x, noiseFor(a, 12), 1);
        const std::vector<nr::Cell> f = rx.search(&x[0], x.size(), nr::kRate, kLow);
        bool one = false, two = false, three = false;
        for (std::size_t i = 0; i < f.size(); ++i) {
            one |= f[i].id == 12 && f[i].haveSib1;
            two |= f[i].id == 271 && f[i].haveSib1;
            three |= f[i].id == 600 && f[i].haveSib1 && f[i].blocks == 2;
        }
        check(f.size() == 3 && one && two && three, "three cells, one of two beams", describe(f));
    }
    {   // an echo of 1.5 us, 3 dB down
        const double kEcho = 1.5e-6;
        nr::Transmission t = cell(400, 30);
        std::vector<nr::Cf> x(kBlock);
        nr::addIq(x, kHigh, -6, t);
        t.startSeconds += kEcho;
        t.amplitude = 0.7;
        nr::addIq(x, kHigh, -6, t);
        nr::addNoise(x, noiseFor(cell(400, 30), 10), 2);
        const std::vector<nr::Cell> f = rx.search(&x[0], x.size(), nr::kRate, kHigh);
        check(f.size() == 1 && f[0].id == 400 && f[0].haveSib1, "an echo of 1.5 us", describe(f));
    }
    {   // the other 30 kHz pattern (n5)
        nr::Transmission t = cell(33, 30);
        t.ssbHz = 732 * 1.2e6 + 0.15e6;
        t.caseB = true;
        t.blocks = 4;
        t.blockIndex = 2;
        std::vector<nr::Cf> x(kBlock);
        nr::addIq(x, 880e6, 7, t);
        nr::addNoise(x, noiseFor(t, 8), 3);
        const std::vector<nr::Cell> f = rx.search(&x[0], x.size(), nr::kRate, 880e6);
        check(f.size() == 1 && f[0].id == 33 && f[0].haveSib1, "30 kHz block pattern B", describe(f));
    }
    {   // no SIB1 here; SIB1 at another spacing; the announcement of another message
        nr::Transmission t[3] = {cell(5, 15), cell(5, 15), cell(5, 15)};
        t[0].mib.kSsb = 30;
        t[1].mib.scsCommonKHz = 30;
        t[2].otherSi = true;
        t[2].mib.barred = true;
        const nr::Sib1State want[3] = {nr::Sib1State::NotHere, nr::Sib1State::OtherSpacing, nr::Sib1State::NotHeard};
        for (int i = 0; i < 3; ++i) {
            std::vector<nr::Cf> x(kBlock);
            nr::addIq(x, kLow, 0, t[i]);
            nr::addNoise(x, noiseFor(t[i], 10), 4);
            const std::vector<nr::Cell> f = rx.search(&x[0], x.size(), nr::kRate, kLow);
            check(f.size() == 1 && f[0].haveMib && !f[0].haveSib1 && f[0].sib1State == want[i] && f[0].mib.barred == (i == 2), nr::sib1StateText(want[i]), describe(f));
        }
    }
    {   // a strong cell 12.15 MHz below the tuning, folded to 3.21 MHz above it
        nr::Transmission t = cell(90, 15);
        const double tuned = 1842.3e6;
        t.ssbHz = 1525 * 1.2e6 + 0.15e6;
        std::vector<nr::Cf> x(kBlock);
        nr::addIq(x, tuned, -10, t);  // (made without a filter: it folds)
        nr::addNoise(x, noiseFor(t, 6), 5);
        const std::vector<nr::Cell> f = rx.search(&x[0], x.size(), nr::kRate, tuned);
        check(f.empty(), "a cell folded into the band by the sampling is left out", describe(f));
    }
    std::size_t wrong = 0;
    const int kSearches = 10;
    for (int r = 0; r < kSearches; ++r) {
        std::vector<nr::Cf> x(kBlock);
        nr::addNoise(x, 1, 100 + r);
        wrong += rx.search(&x[0], x.size(), nr::kRate, r % 2 ? kHigh : kLow).size();
    }
    check(wrong == 0, "noise alone: no cell in 10 searches", std::to_string(wrong));
    {
        lte::CellSetup c;
        c.shape.cell = 171;
        c.shape.prb = 50;
        c.shape.ports = 2;
        lte::Plmn p;
        p.mcc = "001";
        p.mnc = "01";
        c.sib1.networks.push_back(p);
        const std::vector<lte::Cf> x = lte::receive(lte::transmit(c, 11, 8), nr::kRate, 3000, 806e6, 25, 9e6, 7);
        const std::vector<nr::Cell> f = rx.search(&x[0], x.size(), nr::kRate, 806e6);
        check(f.empty(), "an LTE cell is no 5G cell", describe(f));
    }
    std::vector<nr::Cf> x(kBlock);
    bool none = rx.search(&x[0], x.size(), nr::kRate, kLow).empty() && rx.search(&x[0], 10, nr::kRate, kLow).empty() && rx.search(&x[0], x.size(), 16e6, kLow).empty() &&
                rx.search(&x[0], x.size(), std::numeric_limits<double>::quiet_NaN(), kLow).empty() && rx.search(&x[0], x.size(), nr::kRate, 0).empty() && rx.search(0, 0, nr::kRate, kLow).empty();
    std::fill(x.begin(), x.end(), nr::Cf(std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN()));
    none = none && rx.search(&x[0], x.size(), nr::kRate, kLow).empty();
    check(none, "silence, too few samples, wrong rates, no numbers: nothing");
}

void hostile() {
    std::mt19937 random(5);
    nr::Sib1 s;
    int read = 0, wrong = 0;
    for (int i = 0; i < 300000; ++i) {
        std::vector<unsigned char> b(random() % 60);
        for (std::size_t k = 0; k < b.size(); ++k) b[k] = static_cast<unsigned char>(random());
        if (!b.empty()) b[0] = static_cast<unsigned char>((b[0] & 0x3F) | 0x40);
        if (!nr::parseSib1(b, s)) continue;
        ++read;
        wrong += s.access.empty() || s.access.size() > 12 || s.networks.empty() || s.networks.size() > 12;
    }
    check(wrong == 0, "SIB1 from random bytes stays in bounds", std::to_string(read) + " readable");
    const std::vector<unsigned char> good = nr::buildSib1(sample());
    bool cut = false;
    for (std::size_t n = 0; n < good.size(); ++n) cut |= nr::parseSib1(std::vector<unsigned char>(good.begin(), good.begin() + static_cast<long>(n)), s);
    check(!cut && nr::parseSib1(good, s) && same(s, sample()), "SIB1 cut anywhere is refused, whole it reads back");
    // an entry with additions of a later release, then their lengths past the end
    nr::Bits b;
    nr::appendBits(b, 1, 2);
    nr::appendBits(b, 0, 11 + 2);
    nr::appendBits(b, 0, 4);          // one entry
    nr::appendBits(b, 4, 3);          // extended
    nr::appendBits(b, 0, 4);          // one network
    nr::appendBits(b, 1, 1);
    nr::appendBits(b, 0x001, 12);
    nr::appendBits(b, 0, 1);
    nr::appendBits(b, 0x01, 8);
    nr::appendBits(b, 0, 4);
    nr::appendBits(b, 77, 32);
    nr::appendBits(b, 1, 1);
    nr::appendBits(b, 0, 7);          // one addition
    nr::appendBits(b, 1, 1);
    const std::size_t length = b.size();
    nr::appendBits(b, 2, 8);
    nr::appendBits(b, 0xFFFF, 16);
    while (b.size() % 8) b.push_back(0);
    const auto bytes = [](const nr::Bits& v) {
        std::vector<unsigned char> o(v.size() / 8);
        for (std::size_t i = 0; i < o.size(); ++i) o[i] = static_cast<unsigned char>(nr::field(v, 8 * i, 8));
        return o;
    };
    const bool whole = nr::parseSib1(bytes(b), s) && s.access[0].cellIdentity == 77;
    for (int i = 0; i < 8; ++i) b[length + i] = i != 1;  // 10111111 ...: 16 kbytes
    check(whole && !nr::parseSib1(bytes(b), s), "SIB1 additions skipped, a length past the end refused");
}

void decoder() {
    nr::Transmission t = cell(88, 15);
    std::vector<nr::Cf> x(2 * kBlock + 1000);
    nr::addIq(x, kLow, 3, t);
    nr::addNoise(x, noiseFor(t, 10), 9);
    std::string whole, pieces;
    for (int r = 0; r < 2; ++r) {
        NrDecoder d;
        d.setSynchronous(true);
        d.setTimestamp(1000);
        std::mt19937 random(2);
        for (std::size_t at = 0; at < x.size();) {
            const std::size_t n = r ? std::min<std::size_t>(x.size() - at, 1 + random() % 50000) : x.size();
            d.processIq(&x[at], n, nr::kRate, kLow, kLow);
            at += n;
        }
        d.takeText(r ? pieces : whole);
        if (!r) continue;
        const std::shared_ptr<const nr::View> v = d.view();
        check(v->searches == 2 && v->serial == 2 && v->mibs == 2 && v->sib1s == 2 && v->last == 1000 && v->cells.size() == 1 && v->cells[0].hits == 2 && v->cells[0].first == 1000 &&
                  v->cells[0].last == 1000 && v->cells[0].cell.haveSib1 && v->cells[0].cell.sib1.networks.size() == 3 && v->cells[0].cell.points.size() == 432 && d.status().locked,
              "the decoder follows the cell", d.status().info);
        std::string again;
        d.takeText(again);
        check(again.empty(), "a line only for what is new");
        d.reset();
        check(d.view()->cells.empty() && d.view()->searches == 0 && !d.status().locked, "reset forgets");
        d.processIq(&x[0], x.size(), 16e6, kLow, kLow);
        check(d.view()->searches == 0 && d.status().info.find("15.36") != std::string::npos, "16 MS/s is not decoded, and said so", d.status().info);
    }
    bool ascii = !whole.empty() && whole.back() == '\n' && std::count(whole.begin(), whole.end(), '\n') == 1;
    for (std::size_t i = 0; i + 1 < whole.size(); ++i) ascii = ascii && whole[i] >= ' ' && whole[i] <= '~';
    check(ascii && whole == pieces, "in pieces the same as whole, one plain line", whole);
    {   // on its own thread: found; what comes meanwhile is dropped
        NrDecoder d;
        d.processIq(&x[0], x.size(), nr::kRate, kLow, kLow);
        for (int i = 0; i < 3000 && d.view()->searches == 0; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        check(d.view()->searches == 1 && d.view()->cells.size() == 1, "on its own thread; samples while busy are dropped");
        d.processIq(&x[0], kBlock, nr::kRate, kLow, kLow);
        d.reset();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        check(d.view()->searches == 0, "a reset during a search drops its result");
    }
    const std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();
    {
        NrDecoder d;
        d.processIq(&x[0], kBlock, nr::kRate, kLow, kLow);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    check(true, "destroyed during a search", std::to_string(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count()) + " ms");
}

}  // namespace

int main() {
    constants();
    codes();
    announcements();
    cells();
    others();
    hostile();
    decoder();
    std::printf("%s\n", g_failures ? "FAILED" : "all passed");
    return g_failures ? 1 : 0;
}
