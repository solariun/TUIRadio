// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_channel_feed.cpp
//
//  What this test checks
//  ---------------------
//  dsp::ChannelFeed (D50, spec 6h R6h.6) on synthetic signals:
//    * the channel lands at 0 Hz at exactly the rate asked, from receivers at
//      2.048, 9.142857, 10, 12.5 and 20 MS/s (DVB-T2's 64/7 MS/s);
//    * every block holds exactly `block` samples, and the count of samples
//      out matches the rates;
//    * a tone inside the band keeps its level (within 0.2 dB) and frequency;
//      a strong tone outside the band that would fold onto it stays at least
//      60 dB down;
//    * the receiver's DC is removed; a 1 dB / 5 degree I/Q imbalance's image
//      falls from about -25 dB to below -45 dB;
//    * the clock trim moves the output's rate by the ppm given;
//    * the same rate in and out passes the samples through (no filter);
//    * throughput, millions of input samples per second, for the cases above.
// ============================================================================
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdio>
#include <string>
#include <vector>

#include "../src/dsp/ChannelFeed.h"

namespace {

typedef std::complex<float> C;
const double kPi = 3.14159265358979323846;
int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

std::string fmt(const char* f, double a, double b = 0, double c = 0) {
    char buf[256];
    std::snprintf(buf, sizeof buf, f, a, b, c);
    return buf;
}

// Tones: (frequency, amplitude) pairs, at `rate`, n samples from sample `start`.
std::vector<C> tones(double rate, std::size_t n, const std::vector<std::pair<double, double> >& t) {
    std::vector<C> x(n);
    for (std::size_t k = 0; k < n; ++k) {
        double re = 0, im = 0;
        for (size_t i = 0; i < t.size(); ++i) {
            const double ph = 2 * kPi * t[i].first * static_cast<double>(k) / rate;
            re += t[i].second * std::cos(ph);
            im += t[i].second * std::sin(ph);
        }
        x[k] = C(static_cast<float>(re), static_cast<float>(im));
    }
    return x;
}

// Runs x through a feed in pieces of `piece`; returns everything it gave.
std::vector<C> run(dsp::ChannelFeed& f, const std::vector<C>& x, double offset, std::size_t piece, std::size_t block,
                   bool* blocksExact = 0) {
    std::vector<C> out, b;
    bool exact = true;
    for (std::size_t at = 0; at < x.size(); at += piece) {
        f.process(&x[at], std::min(piece, x.size() - at), offset);
        while (f.takeBlock(b)) {
            exact = exact && b.size() == block;
            out.insert(out.end(), b.begin(), b.end());
        }
    }
    if (blocksExact) *blocksExact = exact;
    return out;
}

// The level (dB, re amplitude 1) of frequency hz in y (rate), by a
// windowed single-bin DFT over the second half (filters settled).
double levelDb(const std::vector<C>& y, double rate, double hz) {
    const std::size_t a = y.size() / 2, n = y.size() - a;
    std::complex<double> acc(0, 0);
    double wsum = 0;
    for (std::size_t k = 0; k < n; ++k) {
        const double w = 0.5 - 0.5 * std::cos(2 * kPi * k / (n - 1));  // Hann
        const double ph = -2 * kPi * hz * static_cast<double>(a + k) / rate;
        acc += w * std::complex<double>(y[a + k]) * std::complex<double>(std::cos(ph), std::sin(ph));
        wsum += w;
    }
    return 20 * std::log10(std::abs(acc) / wsum + 1e-30);
}

void testRates() {
    std::printf("\n== The channel at 0 Hz, the exact rate, from any receiver rate\n");
    const double out = 64e6 / 7, bw = 7.8e6;
    const double ins[] = {9142857.142857143, 10e6, 12.5e6, 20e6};
    for (size_t i = 0; i < sizeof ins / sizeof ins[0]; ++i) {
        const double in = ins[i];
        const double channel = in >= 12e6 ? -2.5e6 : 0.3e6;  // where the channel sits in the receiver's span
        const double tone = 1.234e6;                          // inside the channel, from its centre
        // A neighbour outside the band that, without filtering, would fold
        // (by the output rate) onto -tone, where nothing else is.
        const double neighbour = out - tone;
        std::vector<std::pair<double, double> > t;
        t.push_back(std::make_pair(channel + tone, 0.1));
        if (in >= 12e6) t.push_back(std::make_pair(channel + neighbour, 0.1));
        const std::vector<C> x = tones(in, static_cast<std::size_t>(in * 0.02), t);
        dsp::ChannelFeed f;
        f.setup(in, out, bw, 8192);
        bool exact = false;
        const std::vector<C> y = run(f, x, channel, 30011, 8192, &exact);
        const dsp::FeedStats st = f.stats();
        const double expect = static_cast<double>(x.size()) * out / in;
        check(exact && !y.empty(), fmt("%.6g MS/s -> 64/7: every block exactly 8192 samples", in / 1e6));
        check(std::fabs(static_cast<double>(y.size() + f.pendingSamples()) - expect) < 64,
              fmt("%.6g MS/s: %.0f samples out of %.0f expected", in / 1e6, static_cast<double>(y.size() + f.pendingSamples()), expect));
        const double lv = levelDb(y, out, tone);
        check(std::fabs(lv - 20 * std::log10(0.1)) < 0.2, fmt("%.6g MS/s: the in-band tone keeps its level (%.2f dB)", in / 1e6, lv));
        if (in >= 12e6) {
            const double alias = levelDb(y, out, -tone) - lv;  // (where the neighbour would land)
            check(alias < -60, fmt("%.6g MS/s: the neighbour that would fold onto the band is %.1f dB down", in / 1e6, alias));
        }
        std::printf("      %d half-band stage(s), resampler %s\n", st.halfBands, st.resampling ? "on" : "off");
    }
}

void testPassThrough() {
    std::printf("\n== Same rate in and out: the samples pass\n");
    const double r = 2.048e6;
    std::vector<std::pair<double, double> > t(1, std::make_pair(100e3, 0.3));
    const std::vector<C> x = tones(r, 200000, t);
    dsp::ChannelFeed f;
    f.setup(r, r, 1.536e6, 4096);
    const std::vector<C> y = run(f, x, 0, 10000, 4096);
    double err = 0;
    for (std::size_t k = 100000; k < y.size(); ++k) err = std::max(err, static_cast<double>(std::abs(y[k] - x[k])));
    check(!f.stats().resampling && f.stats().halfBands == 0 && err < 2e-3, fmt("no filter in the way (largest change %.2g)", err));
}

void testDcAndIq() {
    std::printf("\n== The receiver's DC and I/Q imbalance\n");
    const double r = 2.048e6;
    const std::size_t n = static_cast<std::size_t>(r * 2);
    // A tone at +200 kHz with a 1 dB gain and 5 degree phase imbalance, and DC.
    const double g = std::pow(10, 1 / 20.0), ph = 5 * kPi / 180;
    std::vector<C> x(n);
    for (std::size_t k = 0; k < n; ++k) {
        const double a = 2 * kPi * 200e3 * static_cast<double>(k) / r;
        x[k] = C(static_cast<float>(0.2 * std::cos(a) + 0.05), static_cast<float>(0.2 * g * std::sin(a + ph) - 0.03));
    }
    // The image before: straight from x.
    std::vector<C> raw(x.begin(), x.end());
    const double before = levelDb(raw, r, -200e3) - levelDb(raw, r, 200e3);
    dsp::ChannelFeed f;
    f.setup(r, r, 1.6e6, 2048);
    const std::vector<C> y = run(f, x, 0, 16384, 2048);
    const double after = levelDb(y, r, -200e3) - levelDb(y, r, 200e3);
    const double dc = levelDb(y, r, 0);
    check(before > -30 && after < -45, fmt("image %.1f dB before, %.1f dB after", before, after));
    check(dc < -60, fmt("DC removed (%.1f dB)", dc));
}

void testClockTrim() {
    std::printf("\n== The clock correction\n");
    const double r = 9142857.142857143;
    std::vector<std::pair<double, double> > t(1, std::make_pair(1e6, 0.1));
    const std::vector<C> x = tones(r, static_cast<std::size_t>(r * 0.5), t);
    dsp::ChannelFeed f;
    f.setup(r, r, 7.8e6, 8192);
    for (int i = 0; i < 400; ++i) f.setClockErrorPpm(100);  // (it moves 1 ppm a call)
    // Feed in small pieces so the 100 ppm is reached early.
    std::vector<C> y, b;
    for (std::size_t at = 0; at < x.size(); at += 4096) {
        f.process(&x[at], std::min<std::size_t>(4096, x.size() - at), 0);
        while (f.takeBlock(b)) y.insert(y.end(), b.begin(), b.end());
    }
    const double got = static_cast<double>(y.size() + f.pendingSamples()) / static_cast<double>(x.size());
    check(f.stats().ppm > 99 && got < 1 - 50e-6, fmt("100 ppm fast: %.1f ppm fewer samples out (ppm %.0f)", (1 - got) * 1e6, f.stats().ppm));
}

void testThroughput() {
    std::printf("\n== Throughput (input samples per second of CPU)\n");
    struct Case {
        double in, out, bw;
        const char* name;
    } cases[] = {{20e6, 64e6 / 7, 7.8e6, "DVB-T2 from 20 MS/s"},
                 {10e6, 64e6 / 7, 7.8e6, "DVB-T2 from 10 MS/s (MSi)"},
                 {64e6 / 7, 64e6 / 7, 7.8e6, "DVB-T2 at its exact rate"},
                 {20e6, 2.048e6, 1.536e6, "DAB from 20 MS/s"},
                 {2.4e6, 96000, 80e3, "AIS from 2.4 MS/s"}};
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        const Case& c = cases[i];
        std::vector<std::pair<double, double> > t(1, std::make_pair(c.bw / 5, 0.1));
        const std::vector<C> x = tones(c.in, 1 << 20, t);
        dsp::ChannelFeed f;
        f.setup(c.in, c.out, c.bw, 8192);
        std::vector<C> b;
        const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
        std::size_t done = 0;
        for (int rep = 0; rep < 4; ++rep)
            for (std::size_t at = 0; at < x.size(); at += 65536) {
                f.process(&x[at], 65536, c.in / 7);
                done += 65536;
                while (f.takeBlock(b)) {
                }
            }
        const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        const double msps = done / sec / 1e6;
        std::printf("      %-28s %7.1f MS/s  (%.0f %% of one core at the receiver's rate)\n", c.name, msps, 100 * c.in / 1e6 / msps);
    }
}

}  // namespace

int main() {
    std::printf("dsp::ChannelFeed self-test\n");
    testRates();
    testPassThrough();
    testDcAndIq();
    testClockTrim();
    testThroughput();
    std::printf("\n%d checks, %d failed: %s\n", g_checks, g_failures, g_failures ? "FAIL" : "ALL PASS");
    return g_failures ? 1 : 0;
}
