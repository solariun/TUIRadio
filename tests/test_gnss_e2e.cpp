// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_gnss_e2e.cpp
//  Layer:  Tests (Library libtuiradio-gnss)
//
//  What this file does
//  -------------------
//  The whole receiver against the synthetic sky (spec §6q, evidence E92-E95):
//  2.048 MS/s IQ of 8 satellites at 45 dB-Hz over Sao Paulo, a 1.5 ppm
//  receiver clock, the Klobuchar ionosphere and the troposphere in the
//  signal, the same models in the receiver.
//    1. cold start (nothing known, the stream starts 3 s before a subframe
//       1): the first fix inside 30 s; after 36 s horizontal < 10 m,
//       vertical < 15 m, time < 100 ns, speed < 0.3 m/s, the clock's drift
//       within 0.05 ppm, the Maidenhead locator right;
//    2. hot start: the store of run 1 (ephemerides, position, drift) and a
//       computer clock 0.4 s off; a new stream 6 minutes later, starting in
//       the middle of a subframe: a fix inside 10 s, within the same limits.
//
//  How it fits in
//  --------------
//  `make test` builds and runs it (about 30 s on one core: the simulator
//  costs as much as the receiver).
//
//  Contributing
//  ------------
//  Deterministic: the simulator's seed is fixed, the receiver runs inline
//  (threaded = false) so every run decides the same way.
// ============================================================================
#include "gnss/Receiver.h"
#include "gnss/SkySimulator.h"
#include "gnss/Store.h"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace gnss;

namespace {

int g_failures = 0, g_checks = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    std::fflush(stdout);
}

std::string fmt(const char* f, double a, double b = 0, double c = 0) {
    char s[200];
    std::snprintf(s, sizeof s, f, a, b, c);
    return s;
}

const double kRate = 2.048e6;
const double kDeg = kGpsPi / 180;
const int kWeek = 2345;
const double kToe = 309600;
const double kColdTow = 309510 - 3;   // 3 s before a subframe 1 (frame start at a multiple of 30 s)
const double kHotTow = 309900 + 2.5;  // 6 min later, 2.5 s into a subframe
const double kPpm = 1.5;
const double kComputerClockError = 0.4;  // s
const double kColdSeconds = 36, kHotSeconds = 14;
const double kColdTtffLimit = 30, kHotTtffLimit = 10;
const double kHorizontalLimit = 10, kVerticalLimit = 15, kTimeLimit = 100e-9, kSpeedLimit = 0.3, kDriftLimit = 0.05;
const int kBlock = 20480;  // 10 ms
const double kCoarseCn0 = 23, kCoarseSeconds = 30, kCoarseGuessOffDeg = 0.45, kCoarseHorizontalLimit = 50, kCoarseVerticalLimit = 80;
const double kWeakCn0 = 27, kWeakSeconds = 30, kWeakHorizontalLimit = 25, kWeakVerticalLimit = 40;

struct Outcome {
    double ttff;
    double east, north, up;
    double timeError;
    double speed;
    double drift;
    std::string locator, start;
    int used;
    bool fix;
};

SimConfig sky(double tow, double cn0 = 45) {
    SimConfig c;
    c.receiver.lat = -23.55052 * kDeg;
    c.receiver.lon = -46.63331 * kDeg;
    c.receiver.height = 762;
    c.week = kWeek;
    c.tow = tow;
    c.ppm = kPpm;
    c.iono = SkySimulator::typicalIono();
    c.utc.valid = true;
    c.utc.leap = 18;
    c.utc.leapFuture = 18;
    c.utc.wnt = kWeek % 256;
    c.utc.wnlsf = kWeek % 256;
    c.utc.dn = 1;
    std::vector<Ephemeris> all = SkySimulator::constellation(kWeek, kToe);
    c.almanacSource = all;
    c.satellites = SkySimulator::visible(all, c, 8, cn0);
    return c;
}

// Carriers added to the sky (the interference test): Hz, amplitude per I/Q.
struct Carrier {
    double hz, amplitude;
};

Outcome run(Receiver& rx, const SimConfig& c, double seconds, const std::vector<Carrier>& carriers = std::vector<Carrier>()) {
    SkySimulator s(c);
    std::vector<std::complex<float> > buf(kBlock);
    double truth[3];
    geodeticToEcef(c.receiver, truth);
    long long total = static_cast<long long>(seconds * kRate), done = 0;
    while (done < total) {
        s.generate(&buf[0], buf.size());
        for (std::size_t k = 0; k < carriers.size(); ++k)
            for (std::size_t i = 0; i < buf.size(); ++i) {
                const double ph = 2 * kGpsPi * carriers[k].hz * static_cast<double>(done + static_cast<long long>(i)) / kRate;
                buf[i] += std::complex<float>(static_cast<float>(carriers[k].amplitude * std::cos(ph)), static_cast<float>(carriers[k].amplitude * std::sin(ph)));
            }
        rx.process(&buf[0], buf.size());
        done += static_cast<long long>(buf.size());
    }
    std::shared_ptr<const View> v = rx.view();
    Outcome o;
    o.fix = v->haveFix && v->fix.valid;
    o.ttff = v->ttff;
    o.start = v->start;
    o.used = v->fix.used;
    double d[3] = {v->fix.ecef[0] - truth[0], v->fix.ecef[1] - truth[1], v->fix.ecef[2] - truth[2]};
    double enu[3];
    ecefToEnu(c.receiver, d, enu);
    o.east = enu[0];
    o.north = enu[1];
    o.up = enu[2];
    long long at = static_cast<long long>(std::floor(v->runSeconds * kRate + 0.5));
    o.timeError = v->timeKnown ? timeDiff(v->tow, s.trueTime(at)) : 1e9;
    o.speed = v->speedMps;
    o.drift = v->driftPpm;
    o.locator = maidenhead(v->fix.geo.lat / kDeg, v->fix.geo.lon / kDeg);
    return o;
}

void report(const char* name, const Outcome& o, double ttffLimit) {
    std::printf("     %s: start %s, TTFF %.1f s, %d satellites, E %.2f N %.2f U %.2f m, time %.1f ns, speed %.3f m/s, drift %.3f ppm\n",
                name, o.start.c_str(), o.ttff, o.used, o.east, o.north, o.up, o.timeError * 1e9, o.speed, o.drift);
    std::string n = name;
    check(o.fix && o.ttff > 0 && o.ttff <= ttffLimit, n + ": first fix in time", fmt("TTFF %.1f s (limit %.0f)", o.ttff, ttffLimit));
    double h = std::sqrt(o.east * o.east + o.north * o.north);
    check(o.fix && h < kHorizontalLimit, n + ": horizontal error under 10 m", fmt("%.2f m", h));
    check(o.fix && std::fabs(o.up) < kVerticalLimit, n + ": vertical error under 15 m", fmt("%.2f m", o.up));
    check(std::fabs(o.timeError) < kTimeLimit, n + ": GPS time error under 100 ns", fmt("%.1f ns", o.timeError * 1e9));
    check(o.speed < kSpeedLimit, n + ": speed of a still receiver under 0.3 m/s", fmt("%.3f m/s", o.speed));
    check(std::fabs(o.drift - kPpm) < kDriftLimit, n + ": the clock's drift found", fmt("%.3f ppm (truth %.1f)", o.drift, kPpm));
    check(o.locator == "GG66qk47", n + ": Maidenhead locator", o.locator);
}

}  // namespace

int main() {
    ReceiverOptions opt;
    opt.threaded = false;
    StoreData saved;
    {
        Receiver rx(opt);
        Outcome o = run(rx, sky(kColdTow), kColdSeconds);
        report("cold start", o, kColdTtffLimit);
        check(o.start == "cold", "cold start: reported as cold", o.start);
        saved = rx.store("sim:1", StoreData());
        check(saved.ephemerides.size() >= 4 && saved.haveFix && saved.drifts.count("sim:1") && saved.iono.valid,
              "cold start: the store holds ephemerides, the fix, the drift and the ionosphere",
              fmt("%.0f ephemerides", static_cast<double>(saved.ephemerides.size())));
    }
    {
        StoreData back;
        bool parsed = parseStore(formatStore(saved), back);
        check(parsed, "store: survives the text round trip");
        ReceiverOptions hot = opt;
        hot.approxUnix = gpsToUnix(kWeek, kHotTow, 18) + kComputerClockError;
        Receiver rx(hot);
        rx.load(back, "sim:1");
        Outcome o = run(rx, sky(kHotTow), kHotSeconds);
        report("hot start", o, kHotTtffLimit);
        check(o.start == "hot", "hot start: reported as hot", o.start);
    }
    {
        // the same hot start with three carriers 20-40 dB over the noise (a
        // stick's spurs, a nearby transmitter): cut out, the fix as good
        StoreData back;
        parseStore(formatStore(saved), back);
        ReceiverOptions hot = opt;
        hot.approxUnix = gpsToUnix(kWeek, kHotTow, 18) + kComputerClockError;
        Receiver rx(hot);
        rx.load(back, "sim:1");
        SimConfig c = sky(kHotTow);
        std::vector<Carrier> carriers;
        const Carrier kSpurs[] = {{3000, 10 * c.noiseSigma}, {-250e3 + 17, 100 * c.noiseSigma}, {612345.6, 30 * c.noiseSigma}};
        carriers.assign(kSpurs, kSpurs + sizeof kSpurs / sizeof kSpurs[0]);
        Outcome o = run(rx, c, kHotSeconds, carriers);
        report("hot start with three carriers", o, kHotTtffLimit);
        ReceiverOptions plain = hot;
        plain.excision = false;
        Receiver bare(plain);
        bare.load(back, "sim:1");
        Outcome b = run(bare, c, kHotSeconds, carriers);
        std::printf("     (without the excision: %s, %d satellites used)\n", b.fix ? "a fix" : "no fix", b.used);
        check(!b.fix || std::sqrt(b.east * b.east + b.north * b.north) > std::sqrt(o.east * o.east + o.north * o.north),
              "the carriers do harm without the excision (no fix, or a worse one)");
    }
    {
        // Weak signals (R6q.17, R6q.18): the same hot start at 27 dB-Hz.
        // Without Deep search the channels do not hold; with it, frequency
        // lock and differential bits give the time and the fix.
        StoreData back;
        parseStore(formatStore(saved), back);
        ReceiverOptions weak = opt;
        weak.approxUnix = gpsToUnix(kWeek, kHotTow, 18) + kComputerClockError;
        weak.deepSearch = true;
        Receiver rx(weak);
        rx.load(back, "sim:1");
        Outcome o = run(rx, sky(kHotTow, kWeakCn0), kWeakSeconds);
        const double h = std::sqrt(o.east * o.east + o.north * o.north);
        std::printf("     weak hot start (27 dB-Hz, Deep search): %s, TTFF %.1f s, %d satellites, E %.2f N %.2f U %.2f m\n",
                    o.fix ? "a fix" : "no fix", o.ttff, o.used, o.east, o.north, o.up);
        check(o.fix && o.ttff > 0 && o.ttff <= kWeakSeconds, "weak hot start: a fix at 27 dB-Hz with Deep search", fmt("TTFF %.1f s", o.ttff));
        check(o.fix && h < kWeakHorizontalLimit && std::fabs(o.up) < kWeakVerticalLimit, "weak hot start: within 25 m horizontally, 40 m vertically",
              fmt("%.2f m, %.2f m", h, o.up));
        ReceiverOptions normal = weak;
        normal.deepSearch = false;
        Receiver plain(normal);
        plain.load(back, "sim:1");
        Outcome p = run(plain, sky(kHotTow, kWeakCn0), kWeakSeconds);
        std::printf("     (without Deep search: %s)\n", p.fix ? "a fix" : "no fix");
    }
    {
        // Coarse time (R6q.19): 23 dB-Hz, orbits from the store but no stored
        // fix; the place only from a guess 50 km off (a locator), the clock
        // 0.4 s off.  The codes alone must give the position.
        StoreData back;
        parseStore(formatStore(saved), back);
        back.haveFix = false;
        ReceiverOptions weak = opt;
        weak.approxUnix = gpsToUnix(kWeek, kHotTow, 18) + kComputerClockError;
        weak.deepSearch = true;
        weak.approxKnown = true;
        weak.approxLatDeg = -23.55052 + kCoarseGuessOffDeg;
        weak.approxLonDeg = -46.63331;
        Receiver rx(weak);
        rx.load(back, "sim:1");
        Outcome o = run(rx, sky(kHotTow, kCoarseCn0), kCoarseSeconds);
        const bool coarse = rx.view()->coarseTime;
        const double h = std::sqrt(o.east * o.east + o.north * o.north);
        std::printf("     coarse time (23 dB-Hz, no message read needed): %s%s, TTFF %.1f s, %d satellites, E %.2f N %.2f U %.2f m\n",
                    o.fix ? "a fix" : "no fix", coarse ? " (coarse time)" : "", o.ttff, o.used, o.east, o.north, o.up);
        check(o.fix && h < kCoarseHorizontalLimit && std::fabs(o.up) < kCoarseVerticalLimit,
              "coarse time: a fix at 23 dB-Hz from codes and stored orbits, within 50 m / 80 m",
              fmt("%.1f m, %.1f m up", h, o.up));
    }
    std::printf("%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
