// ============================================================================
//  TUIRadio - tests of the GSM decoder (src/decoders/Gsm*).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_gsm.cpp
//
//  What it checks
//  --------------
//    - published values: channel numbers, the training sequences' properties,
//      the generators (each parity's remainder), the interleaving;
//    - whole cells: every colour code, several SNR, clock errors, places in
//      the band, sample rates, an echo, two cells on one channel's sides;
//    - the frame number across its end;
//    - noise, silence, a carrier, a weak tone give no cell;
//    - what telephones are sent (paging, access grants) never comes out;
//    - System Information from any bytes stays in bounds;
//    - the decoder: samples in pieces as whole, reset, wrong rate, narrower,
//      what is kept between searches, destroyed during a search.
//  All synthetic: no recording from the air is in the repository.
// ============================================================================
#include "decoders/Gsm.h"
#include "decoders/GsmEncoders.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <set>
#include <string>

using namespace dec;

namespace {

const double kRate = 13e6 / 3, kCentre = 947.5e6, kPi = 3.14159265358979323846;
const std::size_t kBlock = 5200000;  // 1.2 s
const double kOversampling = 16;

int g_failures = 0;
void check(bool ok, const std::string& name, const std::string& detail = "") {
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    std::fflush(stdout);
}

gsm::Info sample() {
    gsm::Info i;
    i.mcc = "001";
    i.mnc = "01";
    i.area = 0x1234;
    i.cell = 0xABCD;
    i.minLevelDbm = -104;
    return i;
}

gsm::Transmission cell(double hz, int bcc) {
    gsm::Transmission t;
    t.hz = hz;
    t.ncc = 5;
    t.bcc = bcc;
    t.frame = 1234567;
    t.startSeconds = -0.0037;
    t.messages.push_back(gsm::buildInfo3(sample()));
    t.messages.push_back(gsm::buildInfo4(sample()));
    return t;
}

double noiseFor(double snrDb) { return kOversampling / std::pow(10, snrDb / 10); }  // SNR in a symbol rate's width

std::string describe(const std::vector<gsm::Cell>& f) {
    std::string s = std::to_string(f.size()) + " found";
    for (std::size_t i = 0; i < f.size(); ++i) {
        char b[200];
        std::snprintf(b, sizeof b, "; %.1f MHz %d/%d %+.0f Hz %.1f dB, %d sync, blocks %d good %d bad, frame %u", f[i].hz / 1e6, f[i].ncc, f[i].bcc, f[i].offsetHz, f[i].snrDb, f[i].syncs,
                      f[i].blocks, f[i].blocksBad, f[i].frame);
        s += b;
    }
    return s;
}

bool right(const gsm::Cell& c, const gsm::Transmission& t, double ppm) {
    const gsm::Info i = sample();
    return std::fabs(c.hz - t.hz) < 1 && c.ncc == t.ncc && c.bcc == t.bcc && std::fabs(c.offsetHz + t.hz * ppm * 1e-6) < 25 && c.haveInfo && c.info.mcc == i.mcc &&
           c.info.mnc == i.mnc && c.info.area == i.area && c.info.cell == i.cell && !c.info.barred && c.info.minLevelDbm == i.minLevelDbm;
}

void constants() {
    check(gsm::channelNumber(935.2e6) == 1 && gsm::channelNumber(959.8e6) == 124 && gsm::channelNumber(935e6) == 0 && gsm::channelNumber(925.2e6) == 975 &&
              gsm::channelNumber(1805.2e6) == 512 && gsm::channelNumber(1879.8e6) == 885 && gsm::channelNumber(869.2e6) == 128 && gsm::channelNumber(1989.8e6) == 810 &&
              gsm::channelNumber(100e6) == -1 && gsm::channelNumber(std::numeric_limits<double>::quiet_NaN()) == -1,
          "channel numbers (45.005)");
    // The middle 16 of each training sequence have no correlation with the
    // whole one within five symbols (what they were chosen for).
    int bad = 0;
    for (int c = 0; c < 8; ++c)
        for (int d = -5; d <= 5; ++d) {
            int sum = 0;
            for (int k = 0; k < 16; ++k) sum += gsm::kTraining[c][5 + k] == gsm::kTraining[c][5 + k + d] ? 1 : -1;
            bad += sum != (d ? 0 : 16);
        }
    check(!bad, "training sequences: no correlation at 1 to 5 symbols", std::to_string(bad));
    std::set<int> places;
    for (int k = 0; k < 456; ++k) places.insert(gsm::interleaved(k));
    check(places.size() == 456 && *places.begin() == 0 && *places.rbegin() == 455 && gsm::interleaved(1) == 114 + 98, "interleaving reaches each place once");
    // A code word divided by its generator leaves all ones (45.003).
    std::mt19937 random(1);
    std::vector<unsigned char> d(184);
    for (std::size_t i = 0; i < d.size(); ++i) d[i] = random() & 1;
    const std::vector<unsigned char> p = gsm::parity40(&d[0], 184);
    d.insert(d.end(), p.begin(), p.end());
    const int kFire[] = {40, 26, 23, 17, 3, 0};
    for (int i = 0; i < 184; ++i)
        if (d[static_cast<std::size_t>(i)])
            for (int k = 0; k < 6; ++k) d[static_cast<std::size_t>(i + 40 - kFire[k])] ^= 1;
    check(std::count(d.begin() + 184, d.end(), 1) == 40, "Fire code: the remainder is all ones");
    std::vector<unsigned char> impulse(5, 0), coded;
    impulse[0] = 1;
    gsm::convolve(impulse, coded);
    const unsigned char kResponse[] = {1, 1, 0, 1, 0, 0, 1, 1, 1, 1};
    check(std::equal(kResponse, kResponse + 10, coded.begin()), "convolutional code: 1 + D3 + D4, 1 + D + D3 + D4");
}

void cells() {
    gsm::Receiver rx;
    struct Case { const char* name; double hz, snr, ppm, rate, echoAt; float echo; int bcc; unsigned frame; };
    const Case cases[] = {{"clean", 947.4e6, 40, 0, kRate, 0, 0, 0, 1234567},
                          {"15 dB, +12 ppm", 945.8e6, 15, 12, kRate, 0, 0, 1, 77},
                          {"10 dB, -20 ppm, the band's edge", 949.2e6, 10, -20, kRate, 0, 0, 2, 5},
                          {"6 dB", 947.6e6, 6, 1.5, kRate, 0, 0, 3, 2000000},
                          {"12 dB, echo 2.3 symbols", 946.6e6, 12, -3, kRate, 2.3, 0.7f, 4, 999},
                          {"20 dB, echo 3.5 symbols", 946.6e6, 20, 25, kRate, 3.5, 0.9f, 5, 999},
                          {"over the last frame", 948.0e6, 20, 0.5, kRate, 0, 0, 6, gsm::kFrames - 100},
                          {"2.167 MS/s", 947.0e6, 15, 4, kRate / 2, 0, 0, 7, 31},
                          {"1.083 MS/s", 947.4e6, 15, -8, kRate / 4, 0, 0, 0, 31}};
    for (std::size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        const Case& c = cases[i];
        gsm::Transmission t = cell(c.hz, c.bcc);
        t.frame = c.frame;
        t.echoSymbols = c.echoAt;
        t.echo = c.echo;
        std::vector<gsm::Cf> x(static_cast<std::size_t>(1.2 * c.rate));
        gsm::addIq(x, c.rate, kCentre, c.ppm, t);
        gsm::addNoise(x, noiseFor(c.snr) * c.rate / kRate, static_cast<unsigned>(i));
        const std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();
        const std::vector<gsm::Cell> f = rx.search(&x[0], x.size(), c.rate, kCentre);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
        const unsigned after = f.empty() ? 0 : (f[0].frame + gsm::kFrames - c.frame) % gsm::kFrames;
        check(f.size() == 1 && right(f[0], t, c.ppm) && after < 270 && f[0].blocks >= 3, c.name, describe(f) + ", " + std::to_string(static_cast<int>(ms)) + " ms");
    }
    // Three cells, one 20 dB stronger two channels away, one barred.
    std::vector<gsm::Cf> x(kBlock);
    gsm::Transmission a = cell(946.2e6, 1), b = cell(946.6e6, 6), c = cell(948.8e6, 3);
    a.amplitude = 0.1;
    a.frame = 12345;
    gsm::Info barred = sample();
    barred.barred = true;
    barred.mnc = "012";
    c.messages.assign(1, gsm::buildInfo3(barred));
    gsm::addIq(x, kRate, kCentre, 2, a);
    gsm::addIq(x, kRate, kCentre, 2, b);
    gsm::addIq(x, kRate, kCentre, 2, c);
    gsm::addNoise(x, noiseFor(35), 9);
    const std::vector<gsm::Cell> f = rx.search(&x[0], x.size(), kRate, kCentre);
    bool all = f.size() == 3;
    for (std::size_t i = 0; i < f.size(); ++i) {
        if (f[i].bcc == 1) all &= right(f[i], a, 2);
        else if (f[i].bcc == 6) all &= right(f[i], b, 2);
        else all &= std::fabs(f[i].hz - c.hz) < 1 && f[i].haveInfo && f[i].info.barred && f[i].info.mnc == "012";
    }
    check(all, "three cells, 20 dB apart, one barred with a three-digit network", describe(f));
}

void nothing() {
    gsm::Receiver rx;
    std::vector<gsm::Cf> x(kBlock);
    check(rx.search(&x[0], x.size(), kRate, kCentre).empty(), "silence");
    gsm::addNoise(x, 1, 4);
    check(rx.search(&x[0], x.size(), kRate, kCentre).empty(), "noise");
    for (std::size_t i = 0; i < x.size(); ++i) x[i] += std::polar(3.f, static_cast<float>(std::fmod(2 * kPi * 167.7e3 / kRate * static_cast<double>(i), 2 * kPi)));
    check(rx.search(&x[0], x.size(), kRate, kCentre).empty(), "a carrier where the correction burst's tone would be");
    check(rx.search(0, 0, kRate, kCentre).empty() && rx.search(&x[0], 100, kRate, kCentre).empty() && rx.search(&x[0], x.size(), 4e6, kCentre).empty() &&
              rx.search(&x[0], x.size(), kRate, std::numeric_limits<double>::quiet_NaN()).empty(),
          "nothing, too little, another rate, no frequency");
}

// Messages to telephones, with marks that would be seen anywhere.
void private_() {
    const std::string mark = "\xDE\xAD\xBE\xEF";
    std::vector<gsm::Message> common;
    const unsigned char kTypes[] = {0x21, 0x22, 0x24, 0x3F, 0x39, 0x3A};  // paging request 1 to 3, immediate assignments
    for (std::size_t i = 0; i < sizeof kTypes; ++i) {
        gsm::Message m;
        m.fill(0x2B);
        m[0] = 0x55;
        m[1] = 0x06;
        m[2] = kTypes[i];
        std::copy(mark.begin(), mark.end(), m.begin() + 6);
        common.push_back(m);
    }
    gsm::Transmission t = cell(947.4e6, 2);
    t.common = common;
    t.messages.push_back(common[0]);  // even out of place, in the broadcast block
    GsmDecoder d;
    d.setSynchronous(true);
    std::vector<gsm::Cf> x(2 * kBlock);
    gsm::addIq(x, kRate, kCentre, 0, t);
    d.processIq(&x[0], x.size(), kRate, kCentre, kCentre);
    const std::shared_ptr<const gsm::View> v = d.view();
    bool clean = v->cells.size() == 1 && v->cells[0].cell.messages.size() == 2;
    for (std::size_t i = 0; clean && i < v->cells[0].cell.messages.size(); ++i) {
        const gsm::Message& m = v->cells[0].cell.messages[i];
        clean = std::string(m.begin(), m.end()).find(mark) == std::string::npos && std::string(gsm::messageName(m)).compare(0, 2, "SI") == 0;
    }
    std::string text;
    d.takeText(text);
    check(clean && !text.empty(), "paging and access grants: none comes out", text);
}

void hostile() {
    std::mt19937 random(8);
    int read = 0;
    bool ok = true;
    for (int i = 0; i < 300000; ++i) {
        gsm::Message m;
        for (std::size_t k = 0; k < m.size(); ++k) m[k] = static_cast<unsigned char>(random());
        if (i & 1) {
            m[1] = 6;
            m[2] = i & 2 ? 0x1B : 0x1C;
        }
        gsm::Info info;
        if (!gsm::parseInfo(m, info)) continue;
        ++read;
        ok &= info.mcc.size() == 3 && info.mnc.size() >= 2 && info.mnc.size() <= 3 && info.area >= 0 && info.area < 65536 && info.cell < 65536 &&
              (info.mcc + info.mnc).find_first_not_of("0123456789") == std::string::npos;
    }
    check(ok && read > 1000, "System Information from any bytes", std::to_string(read) + " read");
}

// Impossible samples, alone and over a cell; bursts of the right shape with
// random bits.
void hostileSamples() {
    gsm::Receiver rx;
    const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
    const float bad[] = {nan, inf, -inf, 3e38f, -3e38f, 2e19f, 1e-38f, 9e5f};
    std::mt19937 random(6);
    std::vector<gsm::Cf> x(kBlock), y(kBlock);
    for (std::size_t i = 0; i < y.size(); ++i) y[i] = gsm::Cf(bad[random() % 8], bad[random() % 8]);
    check(rx.search(&y[0], y.size(), kRate, kCentre).empty(), "only impossible samples");
    gsm::addIq(x, kRate, kCentre, 0, cell(947.4e6, 2));
    for (int i = 0; i < 200; ++i) x[random() % x.size()] = gsm::Cf(bad[random() % 8], bad[random() % 8]);
    const std::vector<gsm::Cell> f = rx.search(&x[0], x.size(), kRate, kCentre);
    bool finite = true;
    for (std::size_t i = 0; i < f.size(); ++i) {
        finite &= std::isfinite(f[i].snrDb) && std::isfinite(f[i].offsetHz) && f[i].messages.size() <= 16;
        for (std::size_t k = 0; k < f[i].points.size(); ++k) finite &= std::isfinite(f[i].points[k].real()) && std::isfinite(f[i].points[k].imag());
    }
    check(finite, "impossible samples over a cell: every number stays finite", describe(f));
    // Correction tones with nothing right after them, everywhere.
    for (std::size_t i = 0; i < x.size(); ++i) x[i] = std::polar(1.f, static_cast<float>(std::fmod(2 * kPi * (100e3 + 67.7e3) / kRate * static_cast<double>(i), 2 * kPi))) * (i / 20000 % 3 ? 1.f : 0.f);
    gsm::addNoise(x, 0.01, 3);
    check(rx.search(&x[0], x.size(), kRate, kCentre).empty(), "correction tones without a cell");
}

void decoder() {
    GsmDecoder d;
    d.setSynchronous(true);
    d.setTimestamp(1000);
    check(d.status().info == "listening" && d.view()->cells.empty(), "a new decoder");
    std::vector<gsm::Cf> x(kBlock);
    gsm::Transmission t = cell(947.4e6, 2);
    gsm::addIq(x, kRate, kCentre, 1, t);
    gsm::addNoise(x, noiseFor(20), 1);
    std::mt19937 random(2);
    for (std::size_t at = 0; at < x.size();) {
        const std::size_t n = std::min<std::size_t>(random() % 60000, x.size() - at);
        d.processIq(&x[0] + at, n, kRate, kCentre, kCentre);
        at += n;
    }
    std::string text;
    d.takeText(text);
    std::shared_ptr<const gsm::View> v = d.view();
    const Status s = d.status();
    check(v->cells.size() == 1 && right(v->cells[0].cell, t, 1) && v->cells[0].cell.messages.size() == 2 && s.locked && s.info.find("001-01") != std::string::npos,
          "samples in pieces", s.info + " | " + text);
    // The same cell with only synchronisation: what was read of it stays.
    std::vector<gsm::Cf> y(kBlock);
    gsm::Transmission quiet = t;
    quiet.messages.clear();
    gsm::addIq(y, kRate, kCentre, 1, quiet);
    d.setTimestamp(1002);
    d.processIq(&y[0], y.size(), kRate, kCentre, kCentre);
    v = d.view();
    text.clear();
    d.takeText(text);
    check(v->cells.size() == 1 && v->cells[0].hits == 2 && v->cells[0].cell.haveInfo && v->cells[0].cell.info.cell == 0xABCD && v->cells[0].cell.messages.size() == 2 && text.empty(),
          "kept while the cell is heard; the same news is not told twice");
    // Another cell with the same colour on the channel takes its place.
    gsm::Transmission moved = t;
    gsm::Info other = sample();
    other.area = 9;
    other.cell = 7;
    moved.messages.assign(1, gsm::buildInfo3(other));
    std::fill(y.begin(), y.end(), gsm::Cf());
    gsm::addIq(y, kRate, kCentre, 1, moved);
    d.processIq(&y[0], y.size(), kRate, kCentre, kCentre);
    v = d.view();
    check(v->cells.size() == 1 && v->cells[0].cell.info.cell == 7 && v->cells[0].cell.messages.size() == 1, "another cell in its place");
    d.reset();
    check(d.view()->cells.empty() && d.status().info == "listening", "reset");
    d.processIq(&x[0], 1000, 48000, kCentre, kCentre);
    check(d.status().info.find("MS/s") != std::string::npos, "wrong rate", d.status().info);
    const InputSpec in = d.input(947.4e6);
    check(in.iq && in.rate == kRate && std::fabs(in.channelHz - 947.5e6) < 1 && d.narrower() && d.input(947.4e6).rate == kRate / 2 && d.narrower() && !d.narrower(),
          "input: between two channels; two narrower rates");
    GsmDecoder* busy = new GsmDecoder();
    busy->processIq(&x[0], x.size(), kRate, kCentre, kCentre);
    const std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();
    delete busy;
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
    check(ms < 500, "destroyed during a search", std::to_string(static_cast<int>(ms)) + " ms");
}

}  // namespace

int main() {
    constants();
    cells();
    nothing();
    private_();
    hostile();
    hostileSamples();
    decoder();
    std::printf("%s\n", g_failures ? "FAILED" : "all passed");
    return g_failures ? 1 : 0;
}
