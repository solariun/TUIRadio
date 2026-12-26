// ============================================================================
//  TUIRadio - tests of the LTE decoder (src/decoders/Lte*).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_lte.cpp
//
//  What it checks
//  --------------
//    - published values: CRC-16 / CRC-24A check words, the PSS roots, the
//      QPP interleaver of K = 512 (TS 36.212 / 36.211);
//    - whole cells through noise and a wrong clock: FDD and TDD, 1, 2 and 4
//      antennas, normal and extended prefix, 6 to 100 blocks, SIB1 included;
//    - two cells on one channel; noise alone gives none;
//    - SIB1 from hostile bytes never reads past its end;
//    - the decoder: samples in pieces as whole, reset, wrong rate, a stick's
//      1.92 MS/s (MIB only), a satellite's Doppler.
//  All synthetic: no recording from the air is in the repository.
// ============================================================================
#include "decoders/Lte.h"
#include "decoders/LteEncoders.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <string>

using namespace dec;

namespace {

int g_failures = 0;
void check(bool ok, const std::string& name, const std::string& detail = "") {
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

lte::CellSetup setup(int cell, int prb, int ports, bool tdd, bool normal) {
    lte::CellSetup c;
    c.shape.cell = cell;
    c.shape.prb = prb;
    c.shape.ports = ports;
    c.shape.tdd = tdd;
    c.shape.symbols = normal ? 7 : 6;
    c.firstFrame = 1021;  // (over the frame number's end)
    lte::Plmn p;
    p.mcc = "001";
    p.mnc = "01";
    c.sib1.networks.push_back(p);
    p.mnc = "012";
    c.sib1.networks.push_back(p);
    c.sib1.areaCode = 0x1234;
    c.sib1.cellIdentity = 0xABCDE12;
    c.sib1.minLevelDbm = -124;
    c.sib1.band = 20;
    return c;
}

bool sameSib1(const lte::Sib1& a, const lte::Sib1& b) {
    return a.networks.size() == b.networks.size() && a.networks[0].mcc == b.networks[0].mcc && a.networks.back().mnc == b.networks.back().mnc &&
           a.areaCode == b.areaCode && a.cellIdentity == b.cellIdentity && a.minLevelDbm == b.minLevelDbm && a.band == b.band && a.barred == b.barred;
}

void constants() {
    lte::Bits b;
    const std::string s = "123456789";
    for (std::size_t i = 0; i < s.size(); ++i)
        for (int k = 7; k >= 0; --k) b.push_back(s[i] >> k & 1);
    check(lte::crcBits(b, b.size(), lte::kCrc16, 16) == 0x31C3, "CRC-16 (XMODEM check word)");
    check(lte::crcBits(b, b.size(), lte::kCrc24a, 24) == 0xCDE703, "CRC-24A (LTE-A check word)");
    int f1 = 0, f2 = 0;
    check(lte::turboInterleaver(512, f1, f2) && f1 == 31 && f2 == 64 && !lte::turboInterleaver(513, f1, f2), "QPP interleaver of 512, none of 513");
    std::vector<lte::Cf> d;
    lte::pss(0, d);
    check(std::abs(d[1] - std::polar(1.f, static_cast<float>(-3.14159265358979 * 25 * 2 / 63))) < 1e-4, "PSS of N_ID2 = 0 has root 25");
}

void cells() {
    struct Case { int cell, prb, ports; bool tdd, normal; int factor; double snr, offset; bool sib1; };
    const Case kCases[] = {{0, 50, 2, false, true, 8, 6, 9000, true},     {503, 25, 1, false, true, 4, 6, -7000, true},
                           {171, 100, 4, false, true, 8, 10, 3000, true}, {77, 6, 1, false, true, 1, 6, 1200, true},
                           {300, 15, 2, false, true, 2, 6, -300, true},   {42, 50, 2, true, true, 8, 8, 5000, true},
                           {250, 25, 2, false, false, 4, 8, 2000, true},  {9, 100, 2, true, true, 8, 10, -9000, true},
                           {120, 50, 2, false, true, 1, 3, 4000, false},  {333, 75, 2, false, true, 8, 3, 0, true}};
    for (std::size_t i = 0; i < sizeof kCases / sizeof kCases[0]; ++i) {
        const Case& k = kCases[i];
        const lte::CellSetup c = setup(k.cell, k.prb, k.ports, k.tdd, k.normal);
        const double rate = k.factor * 1.92e6, width = std::min(rate, k.prb * 180e3);
        const std::vector<lte::Cf> x = lte::receive(lte::transmit(c, 18, k.factor), rate, k.offset, 800e6, k.snr, width, 7);
        lte::Receiver rx;
        const std::vector<lte::Cell> f = rx.search(&x[0], x.size(), rate, 800e6);
        char name[160];
        std::snprintf(name, sizeof name, "cell %d, %d blocks, %d antennas, %s, %s prefix, %.2f MS/s, %.0f dB", k.cell, k.prb, k.ports, k.tdd ? "TDD" : "FDD",
                      k.normal ? "normal" : "extended", rate / 1e6, k.snr);
        const bool one = f.size() == 1 && f[0].id == k.cell && f[0].tdd == k.tdd && f[0].normalPrefix == k.normal;
        const bool mib = one && f[0].haveMib && f[0].prb == k.prb && f[0].ports == k.ports;
        const bool sib = one && (k.sib1 ? f[0].haveSib1 && sameSib1(f[0].sib1, c.sib1) : !f[0].haveSib1 && f[0].sib1TooNarrow);
        std::string detail = std::to_string(f.size()) + " found";
        if (!f.empty())
            detail += ", id " + std::to_string(f[0].id) + ", offset " + std::to_string(f[0].offsetHz) + (f[0].haveMib ? ", MIB " + std::to_string(f[0].prb) + "/" + std::to_string(f[0].ports) + " SFN " + std::to_string(f[0].frameNumber) : ", no MIB") +
                      (f[0].haveSib1 ? ", SIB1" : ", no SIB1");
        check(one && mib && sib && std::fabs(f[0].offsetHz - k.offset) < 60 && f[0].frameNumber == 1021, name, detail);
    }
}

void several() {
    lte::CellSetup a = setup(10, 50, 2, false, true), b = setup(272, 50, 2, false, true);
    b.firstFrame = 5;
    std::vector<lte::Cf> x = lte::transmit(a, 18, 4), y = lte::transmit(b, 18, 4);
    for (std::size_t i = 0; i < x.size(); ++i) x[i] += 0.7f * y[(i + 12345) % y.size()];
    x = lte::receive(x, 7.68e6, 1000, 1.8e9, 12, 7.68e6, 3);
    lte::Receiver rx;
    const std::vector<lte::Cell> f = rx.search(&x[0], x.size(), 7.68e6, 1.8e9);
    bool one = false, two = false;
    for (std::size_t i = 0; i < f.size(); ++i) {
        one |= f[i].id == 10;
        two |= f[i].id == 272;
    }
    check(one && two && f.size() == 2, "two cells on one channel", std::to_string(f.size()) + " found");

    std::mt19937 random(1);
    std::normal_distribution<float> g(0.f, 1.f);
    std::size_t wrong = 0;
    std::vector<lte::Cf> noise(384000);
    for (int r = 0; r < 25; ++r) {
        for (std::size_t i = 0; i < noise.size(); ++i) noise[i] = lte::Cf(g(random), g(random));
        wrong += rx.search(&noise[0], noise.size(), 1.92e6, 800e6).size();
    }
    check(wrong == 0, "noise alone: no cell in 25 searches", std::to_string(wrong));
    std::fill(noise.begin(), noise.end(), lte::Cf());
    check(rx.search(&noise[0], noise.size(), 1.92e6, 800e6).empty() && rx.search(&noise[0], 10, 1.92e6, 800e6).empty() &&
              rx.search(&noise[0], noise.size(), 2e6, 800e6).empty(),
          "silence, too few samples, a wrong rate: nothing");
}

void hostile() {
    std::mt19937 random(5);
    lte::Sib1 s;
    int read = 0;
    for (int i = 0; i < 200000; ++i) {
        std::vector<unsigned char> b(random() % 30);
        for (std::size_t k = 0; k < b.size(); ++k) b[k] = static_cast<unsigned char>(random());
        read += lte::parseSib1(b, s) && (s.networks.empty() || s.networks.size() > 6);
    }
    const std::vector<unsigned char> good = lte::buildSib1(setup(1, 50, 2, false, true).sib1);
    bool cut = false;
    for (std::size_t n = 0; n + 3 < good.size(); ++n) cut |= lte::parseSib1(std::vector<unsigned char>(good.begin(), good.begin() + static_cast<long>(n)), s);
    check(read == 0 && !cut, "SIB1 from random and truncated bytes stays in bounds");
}

void decoder() {
    const lte::CellSetup c = setup(88, 50, 2, false, true);
    const std::vector<lte::Cf> x = lte::receive(lte::transmit(c, 42, 4), 7.68e6, 2000, 806e6, 10, 7.68e6, 9);
    std::string whole, pieces;
    for (int r = 0; r < 2; ++r) {
        LteDecoder d;
        d.setSynchronous(true);
        std::mt19937 random(2);
        for (std::size_t at = 0; at < x.size();) {
            const std::size_t n = r ? std::min<std::size_t>(x.size() - at, 1 + random() % 50000) : x.size();
            d.processIq(&x[at], n, 7.68e6, 806e6, 806e6);
            at += n;
        }
        d.takeText(r ? pieces : whole);
        if (r) {
            const std::shared_ptr<const LteView> v = d.view();
            check(v->cells.size() == 1 && v->cells[0].hits == 2 && v->cells[0].cell.haveSib1 && d.status().locked, "the decoder follows the cell",
                  std::to_string(v->cells.size()) + " cells");
            d.reset();
            check(d.view()->cells.empty() && !d.status().locked, "reset forgets");
            d.processIq(&x[0], x.size(), 8e6, 806e6, 806e6);
            check(d.view()->searches == 0, "8 MS/s is not decoded");
        }
    }
    check(!whole.empty() && whole == pieces, "in pieces the same as whole", whole);
    {
        LteDecoder d;  // its own thread: destroyed while it works
        std::vector<lte::Cf> bad(x.begin(), x.begin() + 2000000);
        bad[100] = lte::Cf(std::numeric_limits<float>::quiet_NaN(), 0);
        d.processIq(&bad[0], bad.size(), 7.68e6, 806e6, 806e6);
    }
    check(true, "destroyed during a search");
    {   // the dial between two carriers
        std::vector<lte::Cf> a = lte::transmit(setup(200, 25, 2, false, true), 21, 8), b = lte::transmit(setup(61, 25, 1, false, true), 21, 8), m;
        lte::Receiver::moved(&a[0], a.size(), 15.36e6, 3.1e6, m);
        lte::Receiver::moved(&b[0], b.size(), 15.36e6, -2.9e6, a);
        for (std::size_t i = 0; i < a.size(); ++i) a[i] += m[i];
        a = lte::receive(a, 15.36e6, 1500, 1.85e9, 10, 9e6, 8);
        LteDecoder d;
        d.setSynchronous(true);
        d.processIq(&a[0], a.size(), 15.36e6, 1.85e9, 1.85e9);
        const std::shared_ptr<const LteView> v = d.view();
        bool low = false, high = false;
        for (std::size_t i = 0; i < v->cells.size(); ++i) {
            low |= v->cells[i].cell.id == 200 && std::fabs(v->cells[i].hz - 1846.9e6) < 1 && v->cells[i].cell.haveSib1;
            high |= v->cells[i].cell.id == 61 && std::fabs(v->cells[i].hz - 1852.9e6) < 1 && v->cells[i].cell.haveSib1;
        }
        check(low && high && v->cells.size() == 2, "two carriers either side of the dial found and read", std::to_string(v->cells.size()) + " cells");
    }
    LteDecoder n;
    int steps = 0;
    while (n.narrower()) ++steps;
    check(steps == 3 && n.input(806e6).rate == 1.92e6 && n.input(806e6).bandwidthHz * kInputGuard <= 1.92e6, "narrower() ends at 1.92 MS/s");

    lte::CellSetup s = setup(451, 25, 1, false, true);
    s.sib1.networks[0].mcc = "310";
    s.sib1.networks[0].mnc = "830";
    s.sib1.cellIdentity = 11234u << 8 | 7;
    const std::vector<lte::Cf> y = lte::receive(lte::transmit(s, 21, 4), 7.68e6, 41000, 1992.5e6, 4, 4.5e6, 4);
    LteDecoder d;
    d.setSynchronous(true);
    d.processIq(&y[0], y.size(), 7.68e6, 1992.5e6, 1992.5e6);
    std::string t;
    d.takeText(t);
    check(t.find("satellite 11234 beam 7") != std::string::npos, "a direct-to-cell satellite, 41 kHz of Doppler", t);
    check(mobileNetworkName("204", "04") == "Vodafone NL" && mobileCountry("268") == "Portugal" && lteBandAt(806e6) == 20 && lteBandAt(1850e6) == 3 && lteBandAt(1e9) == 0,
          "networks, countries and bands");
}

}  // namespace

int main() {
    constants();
    cells();
    several();
    hostile();
    decoder();
    std::printf("%s\n", g_failures ? "FAILED" : "all passed");
    return g_failures ? 1 : 0;
}
