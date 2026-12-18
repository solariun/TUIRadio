// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_gnss.cpp
//  Layer:  Tests (Library libtuiradio-gnss)
//
//  What this file does
//  -------------------
//  Self-checking tests of every GNSS stage (spec §6q).  PASS / FAIL per
//  check, nonzero exit on failure:
//    - C/A codes: the first ten chips of PRN 1-32 against IS-GPS-200 Table
//      3-Ia (octal); the G2-delay and the two-tap generators agree; the
//      Gold property (auto- and cross-correlations in {-65, -1, 63}),
//      SBAS and QZSS codes included;
//    - LNAV: parity round trips, every 1- and 2-bit error of a word
//      detected; ephemeris, almanac, ionosphere / UTC fields encoded and
//      decoded within one LSB; out-of-range pages refused; the subframe
//      finder in both polarities, with a broken word, and no false
//      subframe in random bits;
//    - geodesy and time: ECEF <-> geodetic (mm), Maidenhead (W1AW FN31pr);
//    - orbits: radius, speed (vis-viva), velocity against the position;
//      Klobuchar's night floor and day bump; troposphere;
//    - acquisition: 8 synthetic satellites (code phase, Doppler), weak
//      signals with K = 10 and K = 40, the false-alarm rate on absent
//      satellites, a +-80 kHz search on a stick 25 ppm off;
//    - tracking: lock, Doppler, code phase, C/N0 against the truth at 30,
//      40 and 50 dB-Hz, bit sync and subframes;
//    - PVT: exact ranges (mm), noise inside 2DRMS >= 95 %, DOP of a known
//      geometry, the residual test dropping a bad satellite;
//    - the store's round trip and hostile lines; NMEA checksums.
//
//  How it fits in
//  --------------
//  `make test` builds it with libtuiradio-gnss.  The whole receiver end to
//  end is tests/test_gnss_e2e.cpp.
//
//  Contributing
//  ------------
//  Deterministic (fixed seeds).  Published values stay as published.
// ============================================================================
#include "gnss/Acquisition.h"
#include "gnss/CaCode.h"
#include "gnss/CoarseTime.h"
#include "gnss/Excision.h"
#include "gnss/Gnss.h"
#include "gnss/Lnav.h"
#include "gnss/Nmea.h"
#include "gnss/Orbit.h"
#include "gnss/Pvt.h"
#include "gnss/Receiver.h"
#include "gnss/Rinex.h"
#include "gnss/SkySimulator.h"
#include "gnss/Store.h"
#include "gnss/Tracking.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <chrono>
#include <thread>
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

std::string str(const char* f, double a) {
    char b[160];
    std::snprintf(b, sizeof b, f, a);
    return b;
}
std::string str2(const char* f, double a, double b2) {
    char b[160];
    std::snprintf(b, sizeof b, f, a, b2);
    return b;
}

const double kDeg = kGpsPi / 180;

// A fixed-seed generator for the tests' own draws.
struct Rng {
    std::uint64_t s;
    explicit Rng(std::uint64_t seed) : s(seed * 2654435761u + 1) {}
    std::uint32_t next() {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return static_cast<std::uint32_t>(s >> 11);
    }
    double uniform() { return (next() + 0.5) / 4294967296.0; }
    double gauss() {
        double u1 = uniform(), u2 = uniform();
        return std::sqrt(-2 * std::log(u1)) * std::cos(2 * kGpsPi * u2);
    }
};

const int kSearchStartMs = 200;

SimConfig saoPaulo(double tow, double ppm) {
    SimConfig c;
    c.receiver.lat = -23.55052 * kDeg;
    c.receiver.lon = -46.63331 * kDeg;
    c.receiver.height = 762;
    c.week = 2345;
    c.tow = tow;
    c.ppm = ppm;
    c.iono = SkySimulator::typicalIono();
    return c;
}

int correlate(const std::vector<std::int8_t>& a, const std::vector<std::int8_t>& b, int shift) {
    int s = 0;
    for (int i = 0; i < kCodeLength; ++i) s += a[i] * b[(i + shift) % kCodeLength];
    return s;
}

bool goldValue(int v) { return v == -65 || v == -1 || v == 63; }

}  // namespace

int main() {
    // ------------------------------------------------------------- codes
    {
        // Reference codes (R6q.16): G2 delays no system uses, Gold codes of
        // the same family (cross-correlation at most 65 of 1023 at any lag).
        int clash = 0, worst = 0;
        for (int r = kReferenceFirst; r < kReferenceFirst + kReferenceCount; ++r) {
            for (int p = 1; p <= kQzssLast; ++p)
                if (validPrn(p) && caG2Delay(p) == caG2Delay(r)) ++clash;
            std::vector<std::int8_t> a = caCode(r);
            for (int p = kGpsFirst; p <= kGpsLast; ++p) {
                std::vector<std::int8_t> b = caCode(p);
                for (int lag = 0; lag < kCodeLength; ++lag) {
                    int sum = 0;
                    for (int i = 0; i < kCodeLength; ++i) sum += a[i] * b[(i + lag) % kCodeLength];
                    worst = std::max(worst, std::abs(sum));
                }
            }
        }
        check(clash == 0 && worst <= 65 && !validPrn(kReferenceFirst) && caCode(kReferenceFirst + kReferenceCount).empty(),
              "C/A: reference codes use no system's delay and are Gold codes (|R| <= 65 against GPS)",
              str2("%.0f clashes, worst %.0f", clash, worst));
    }
    {
        const unsigned kOctal[32] = {1440, 1620, 1710, 1744, 1133, 1455, 1131, 1454, 1626, 1504, 1642,
                                     1750, 1764, 1772, 1775, 1776, 1156, 1467, 1633, 1715, 1746, 1763,
                                     1063, 1706, 1743, 1761, 1770, 1774, 1127, 1453, 1625, 1712};
        int bad = 0;
        for (int p = 1; p <= 32; ++p)
            if (caFirstTenOctal(p) != kOctal[p - 1]) ++bad;
        check(bad == 0, "C/A: first ten chips of PRN 1-32 as IS-GPS-200 Table 3-Ia", str("%.0f differ", bad));
        int mismatch = 0;
        for (int p = 1; p <= 32; ++p) {
            std::vector<std::int8_t> a = caCode(p);
            std::vector<std::uint8_t> b = caCodePhaseSelect(p);
            for (int i = 0; i < kCodeLength; ++i)
                if ((a[i] < 0) != (b[i] != 0)) {
                    ++mismatch;
                    break;
                }
        }
        check(mismatch == 0, "C/A: G2-delay and two-tap generators agree for PRN 1-32");
        bool autoOk = true, crossOk = true;
        std::vector<int> prns;
        for (int p = 1; p <= 32; ++p) prns.push_back(p);
        prns.push_back(120);
        prns.push_back(138);
        prns.push_back(158);
        prns.push_back(193);
        prns.push_back(202);
        for (std::size_t i = 0; i < prns.size(); ++i) {
            std::vector<std::int8_t> a = caCode(prns[i]);
            if (correlate(a, a, 0) != kCodeLength) autoOk = false;
            for (int s = 1; s < kCodeLength; ++s)
                if (!goldValue(correlate(a, a, s))) autoOk = false;
            if (i + 1 < prns.size()) {
                std::vector<std::int8_t> b = caCode(prns[i + 1]);
                for (int s = 0; s < kCodeLength; ++s)
                    if (!goldValue(correlate(a, b, s))) crossOk = false;
            }
        }
        check(autoOk, "C/A: autocorrelation 1023 at 0, {-65,-1,63} elsewhere (GPS, SBAS, QZSS)");
        check(crossOk, "C/A: cross-correlations in {-65,-1,63}");
        check(caCode(0).empty() && caCode(33).empty() && caCode(119).empty() && caCode(203).empty(),
              "C/A: unknown numbers give no code");
    }

    // -------------------------------------------------------------- LNAV
    {
        Rng r(11);
        bool round = true, single = true, dbl = true;
        for (int t = 0; t < 2000; ++t) {
            std::uint32_t d = r.next() & 0xFFFFFFu;
            bool a = (t & 1) != 0, b = (t & 2) != 0;
            std::uint32_t w = lnavEncodeWord(d, a, b), out = 0;
            if (!lnavParity(w, a, b, out) || out != d) round = false;
            for (int i = 0; i < kWordBits; ++i) {
                if (lnavParity(w ^ (1u << i), a, b, out)) single = false;
                for (int j = i + 1; j < kWordBits && t < 100; ++j)
                    if (lnavParity(w ^ (1u << i) ^ (1u << j), a, b, out)) dbl = false;
            }
        }
        check(round, "LNAV parity: encode / check round trip, all D29* D30*");
        check(single, "LNAV parity: every 1-bit error detected");
        check(dbl, "LNAV parity: every 2-bit error detected");
        std::uint32_t z = lnavEncodeWordZeroTail(0x123456u, true, false);
        check((z & 3u) == 0, "LNAV: words 2 and 10 end in D29 = D30 = 0");

        std::vector<Ephemeris> all = SkySimulator::constellation(2345, 309600);
        int valid = 0;
        for (std::size_t i = 0; i < all.size(); ++i) valid += all[i].valid ? 1 : 0;
        check(valid == 32, "simulator constellation: 32 satellites survive the message's ranges", str("%.0f", valid));
        Ephemeris e = all[6];
        std::uint32_t w[3][8];
        bool enc = encodeEphemeris(e, w[0], w[1], w[2]);
        LnavSubframe sf[3];
        for (int i = 0; i < 3; ++i) lnavFrame(i + 1, 51600 + i, w[i], sf[i]);
        Ephemeris d;
        bool dec = decodeEphemeris(e.prn, sf, 2345, d);
        check(enc && dec && d.week == 2345 && d.iode == e.iode && d.iodc == e.iodc && d.toe == e.toe &&
                  std::fabs(d.sqrtA - e.sqrtA) < 1e-9 && std::fabs(d.e - e.e) < 1e-12 && std::fabs(d.m0 - e.m0) < 1e-12 &&
                  std::fabs(d.omega0 - e.omega0) < 1e-12 && std::fabs(d.af0 - e.af0) < 1e-15 && std::fabs(d.tgd - e.tgd) < 1e-15,
              "LNAV: ephemeris round trip (a quantised ephemeris comes back exact)");
        LnavSubframe bad[3] = {sf[0], sf[1], sf[2]};
        bad[2].data[9] ^= 0x800000u;  // IODE of subframe 3 differs
        check(!decodeEphemeris(e.prn, bad, 2345, d), "LNAV: subframes of different uploads refused");
        Ephemeris big = e;
        big.sqrtA = 9000;  // beyond any GNSS orbit here
        encodeEphemeris(big, w[0], w[1], w[2]);
        for (int i = 0; i < 3; ++i) lnavFrame(i + 1, 1, w[i], sf[i]);
        check(!decodeEphemeris(e.prn, sf, 2345, d), "LNAV: sqrt(A) out of range refused (D31)");
        check(resolveWeek(2345 % 1024, 1024, 2560) == 2345 && resolveWeek(1023, 1024, 3072) == 3071 &&
                  resolveWeek(5, 1024, 0) == 5,
              "LNAV: 10-bit weeks resolved near the hint");

        Almanac a = SkySimulator::almanacOf(all[3], 307200);
        std::uint32_t aw[8];
        LnavSubframe as;
        bool aenc = encodeAlmanac(a, aw);
        lnavFrame(5, 1, aw, as);
        Almanac ad;
        bool adec = decodeAlmanac(as, 2345, ad);
        check(aenc && adec && ad.prn == a.prn && std::fabs(ad.sqrtA - a.sqrtA) < 4.9e-4 && std::fabs(ad.e - a.e) < 4.8e-7 &&
                  std::fabs(ad.m0 - a.m0) < 4e-7 && std::fabs(ad.inclination - a.inclination) < 6.1e-6 && ad.toa == 307200,
              "LNAV: almanac round trip within its LSBs");
        Iono io = SkySimulator::typicalIono(), io2;
        Utc u, u2;
        u.a0 = 9.3e-10;
        u.a1 = 8.9e-15;
        u.tot = 405504;
        u.wnt = 41;
        u.leap = 18;
        u.wnlsf = 137;
        u.dn = 7;
        u.leapFuture = 18;
        std::uint32_t iw[8];
        LnavSubframe is;
        bool ienc = encodeIonoUtc(io, u, iw);
        lnavFrame(4, 1, iw, is);
        bool idec = decodeIonoUtc(is, io2, u2);
        bool ionoSame = true;
        for (int k = 0; k < 4; ++k) ionoSame = ionoSame && std::fabs(io2.alpha[k] - io.alpha[k]) < 1e-12 && io2.beta[k] == io.beta[k];
        check(ienc && idec && ionoSame && u2.leap == 18 && u2.tot == u.tot && std::fabs(u2.a0 - u.a0) < 1e-9 && u2.dn == 7,
              "LNAV: ionosphere and UTC (page 18) round trip");
        u.leap = 120;
        encodeIonoUtc(io, u, iw);
        lnavFrame(4, 1, iw, is);
        check(!decodeIonoUtc(is, io2, u2), "LNAV: a leap second count out of range refused");

        // The subframe finder: a stream of five subframes, offset, inverted.
        std::vector<std::uint8_t> stream;
        // 37 bits before the first subframe; the last two are the zero tail of
        // the word 10 before it, as on the air.
        for (int k = 0; k < 35; ++k) stream.push_back(static_cast<std::uint8_t>(r.next() & 1));
        stream.push_back(0);
        stream.push_back(0);
        for (int s = 0; s < 5; ++s) {
            std::uint32_t words[8];
            encodeDummyPage(words);
            LnavSubframe f;
            lnavFrame(s + 1, 1000 + s, words, f);
            std::uint8_t bits[kSubframeBits];
            lnavSubframeBits(f, bits);
            stream.insert(stream.end(), bits, bits + kSubframeBits);
        }
        for (int pol = 0; pol < 2; ++pol) {
            LnavDecoder dec2;
            for (std::size_t i = 0; i < stream.size(); ++i) dec2.push((stream[i] ^ pol) != 0, static_cast<long long>(i) * 20);
            LnavSubframe f;
            int got = 0;
            bool order = true;
            while (dec2.take(f)) {
                if (f.id != got + 1 || f.towCount != 1000 + got || f.msStart != (37 + got * 300) * 20) order = false;
                ++got;
            }
            check(got == 5 && order,
                  pol ? "LNAV finder: five subframes, every bit inverted (the parity undoes it)" : "LNAV finder: five subframes found in order");
        }
        {
            std::vector<std::uint8_t> broken = stream;
            broken[37 + 300 + 75] ^= 1;  // subframe 2, word 3
            LnavDecoder dec3;
            for (std::size_t i = 0; i < broken.size(); ++i) dec3.push(broken[i] != 0, static_cast<long long>(i) * 20);
            LnavSubframe f;
            int got = 0;
            while (dec3.take(f)) ++got;
            check(got == 4 && dec3.parityFailures() == 1, "LNAV finder: a broken word costs its subframe only",
                  str("%.0f subframes", got));
        }
        {
            LnavDecoder dec4;
            Rng rr(99);
            for (int i = 0; i < 200000; ++i) dec4.push((rr.next() & 1) != 0, i);
            LnavSubframe f;
            int got = 0;
            while (dec4.take(f)) ++got;
            check(got == 0, "LNAV finder: no subframe in 200 000 random bits", str("%.0f", got));
        }
        {
            EphemerisAssembler as2;
            Ephemeris out;
            for (int i = 0; i < 3; ++i) lnavFrame(i + 1, 51600 + i, w[i], sf[i]);
            encodeEphemeris(e, w[0], w[1], w[2]);
            for (int i = 0; i < 3; ++i) lnavFrame(i + 1, 51600 + i, w[i], sf[i]);
            bool done = as2.add(e.prn, sf[1], 2345, out);
            done = as2.add(e.prn, sf[0], 2345, out) || done;
            done = as2.add(e.prn, sf[2], 2345, out) || done;
            check(done && out.valid && out.prn == e.prn, "LNAV: the assembler joins subframes 1-3 in any order");
        }
    }

    // ----------------------------------------------- geodesy, time, locator
    {
        double worst = 0;
        Rng r(5);
        for (int i = 0; i < 2000; ++i) {
            Geodetic g;
            g.lat = (r.uniform() * 180 - 90) * kDeg;
            g.lon = (r.uniform() * 360 - 180) * kDeg;
            g.height = r.uniform() * 30000 - 500;
            double x[3];
            geodeticToEcef(g, x);
            Geodetic h = ecefToGeodetic(x);
            double y[3];
            geodeticToEcef(h, y);
            double d = std::sqrt((x[0] - y[0]) * (x[0] - y[0]) + (x[1] - y[1]) * (x[1] - y[1]) + (x[2] - y[2]) * (x[2] - y[2]));
            worst = std::max(worst, std::max(d, std::fabs(h.height - g.height)));
        }
        check(worst < 1e-3, "geodesy: ECEF <-> geodetic round trip under 1 mm", str("%.2e m", worst));
        check(maidenhead(41.7147, -72.7272) == "FN31pr" + maidenhead(41.7147, -72.7272).substr(6) &&
                  maidenhead(41.7147, -72.7272, 3) == "FN31pr",
              "Maidenhead: W1AW is FN31pr", maidenhead(41.7147, -72.7272));
        check(maidenhead(-23.55052, -46.63331) == "GG66qk47", "Maidenhead: Sao Paulo GG66qk47 (worked by hand)", maidenhead(-23.55052, -46.63331));
        int w;
        double tow;
        unixToGps(1765800000.0, 18, w, tow);
        check(w == 2397 && std::fabs(gpsToUnix(w, tow, 18) - 1765800000.0) < 1e-6, "time: Unix <-> GPS week round trip",
              str("week %.0f", w));
        check(timeDiff(10, 604790) == 20 && timeDiff(604790, 10) == -20, "time: differences across the week's end");
    }

    // -------------------------------------------------------------- orbits
    {
        std::vector<Ephemeris> all = SkySimulator::constellation(2345, 309600);
        bool radius = true, speed = true, vel = true;
        for (std::size_t i = 0; i < all.size(); ++i) {
            double p[3], v[3], q[3];
            satelliteState(all[i], 309600 + 1000, p, v);
            satellitePosition(all[i], 309600 + 1000.01, q);
            double r = std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
            double a = all[i].sqrtA * all[i].sqrtA;
            if (r < a * (1 - all[i].e) - 500 || r > a * (1 + all[i].e) + 500) radius = false;
            // vis-viva in the inertial frame: v_i = v_ecef + w x r
            double vi[3] = {v[0] - kEarthRotation * p[1], v[1] + kEarthRotation * p[0], v[2]};
            double sp = std::sqrt(vi[0] * vi[0] + vi[1] * vi[1] + vi[2] * vi[2]);
            double expect = std::sqrt(kMu * (2 / r - 1 / a));
            if (std::fabs(sp - expect) > 1.0) speed = false;
            for (int k = 0; k < 3; ++k)
                if (std::fabs((q[k] - p[k]) / 0.01 - v[k]) > 0.01) vel = false;
        }
        check(radius, "orbits: radius within A(1 -+ e)");
        check(speed, "orbits: inertial speed matches vis-viva within 1 m/s");
        check(vel, "orbits: velocity matches the position's change");
        Iono io = SkySimulator::typicalIono();
        Geodetic g;
        g.lat = 40 * kDeg;
        g.lon = -100 * kDeg;
        g.height = 0;
        // Local time = GPS time + 43200 * longitude (semicircles): at 100 W
        // that is GPS time - 24000 s.
        const double kLocalOffset = 100.0 / 180.0 * 43200;
        double night = klobuchar(io, g, 0, 90 * kDeg, 2 * 3600 + kLocalOffset);  // 2 am local
        double day = klobuchar(io, g, 0, 90 * kDeg, 14 * 3600 + kLocalOffset);   // 2 pm local (peak)
        double low = klobuchar(io, g, 0, 10 * kDeg, 14 * 3600 + kLocalOffset);
        check(std::fabs(night - 5e-9 * (1 + 16 * std::pow(0.53 - 0.5, 3))) < 1e-11, "Klobuchar: 5 ns at night (zenith)",
              str("%.3g s", night));
        check(day > 10e-9 && day < 60e-9 && low > 1.5 * day, "Klobuchar: day bump, and larger at low elevation",
              str2("zenith %.3g s, 10 deg %.3g s", day, low));
        check(std::fabs(troposphere(kGpsPi / 2, 0) - 2.47 / 1.0121) < 1e-9 && troposphere(5 * kDeg, 0) > 8 * troposphere(kGpsPi / 2, 0) &&
                  troposphere(kGpsPi / 2, 2000) < troposphere(kGpsPi / 2, 0),
              "troposphere: 2.44 m at zenith, grows with low elevation, falls with height");
    }

    // ------------------------------------------- interference (Excision)
    {
        // nothing to cut: the output is the input, exactly kExcisionDelay later
        Rng r(91);
        const int n = 40 * kExcisionSize + 777;
        std::vector<std::complex<float> > in(n), out;
        for (int i = 0; i < n; ++i) in[i] = std::complex<float>(static_cast<float>(r.gauss()), static_cast<float>(r.gauss()));
        out = in;
        Excision e;
        for (int at = 0; at < n; at += 3001) e.process(&out[at], std::min(3001, n - at));  // (odd block sizes)
        double worst = 0;
        for (int i = kExcisionDelay; i < n; ++i) worst = std::max(worst, static_cast<double>(std::abs(out[i] - in[i - kExcisionDelay])));
        check(worst < 1e-4 && e.cutBins() == 0, "excision: white noise passes untouched, kExcisionDelay samples late", str("worst %.2g", worst));
        // a carrier 40 dB over the noise (per sample): cut by more than 60 dB; GPS-level spread signal untouched
        std::vector<std::complex<float> > code = std::vector<std::complex<float> >(n);
        std::vector<std::int8_t> ca = caCode(5);
        const double kToneHz = 123456.7, kRate = 2.048e6, kToneAmp = 100;
        for (int i = 0; i < n; ++i) {
            const double ph = 2 * kGpsPi * kToneHz * i / kRate;
            code[i] = std::complex<float>(static_cast<float>(0.3 * ca[static_cast<std::size_t>((i * 1023LL / 2048) % 1023)]), 0.0f);
            in[i] = std::complex<float>(static_cast<float>(r.gauss() + kToneAmp * std::cos(ph)), static_cast<float>(r.gauss() + kToneAmp * std::sin(ph))) + code[i];
        }
        out = in;
        Excision t;
        t.process(&out[0], n);
        double tone = 0, codeIn = 0, codeOut = 0;
        std::complex<double> acc;
        const int from = 20 * kExcisionSize;
        for (int i = from; i < n; ++i) {
            const double ph = 2 * kGpsPi * kToneHz * (i - kExcisionDelay) / kRate;
            acc += std::complex<double>(out[i]) * std::complex<double>(std::cos(ph), -std::sin(ph));
            codeIn += code[i - kExcisionDelay].real() * code[i - kExcisionDelay].real();  // (the code's own energy)
            codeOut += out[i].real() * code[i - kExcisionDelay].real();
        }
        tone = std::abs(acc) / (n - from);
        const double rejection = 20 * std::log10(kToneAmp / std::max(tone, 1e-12));
        check(rejection > 60 && t.cutBins() > 0 && t.cutBins() < kExcisionSize / 20, "excision: a carrier 40 dB over the noise is cut by more than 60 dB, under 5 % of the bins",
              str("%.0f dB", rejection) + str(", %.0f bins", t.cutBins()));
        check(std::fabs(codeOut / codeIn - 1) < 0.1, "excision: the spread signal keeps its correlation (under 0.5 dB lost with 2 % of the band cut)",
              str("%.3f", codeOut / codeIn));
        // a hostile spectrum (every bin a tone): at most kExcisionMaxShare cut
        for (int i = 0; i < n; ++i) in[i] = std::complex<float>(i % 2 ? 1e3f : -1e3f, (i / 3) % 2 ? 1e3f : 0.0f);
        Excision h;
        h.process(&in[0], n);
        check(h.cutBins() <= static_cast<int>(kExcisionSize * kExcisionMaxShare), "excision: never more than 10 % of the bins",
              str("%.0f", h.cutBins()));
    }
    // ---------------------------------------------------------- acquisition
    {
        SimConfig c = saoPaulo(309600 - 3, 1.5);
        std::vector<Ephemeris> all = SkySimulator::constellation(c.week, 309600);
        c.almanacSource = all;
        c.satellites = SkySimulator::visible(all, c, 8, 45);
        SkySimulator sky(c);
        std::vector<std::complex<float> > buf(2048 * 10);
        sky.generate(&buf[0], buf.size());
        Acquisition acq(2.048e6);
        int good = 0;
        double worstCode = 0, worstDop = 0;
        for (std::size_t i = 0; i < c.satellites.size(); ++i) {
            int prn = c.satellites[i].eph.prn;
            double rr, dop, cp;
            sky.truth(prn, c.tow, rr, dop, cp);
            AcqResult a = acq.search(prn, &buf[0], 10, 0, 10000, true);
            double dc = std::fabs(std::remainder(a.codePhase - cp, 1023.0));
            worstCode = std::max(worstCode, dc);
            worstDop = std::max(worstDop, std::fabs(a.doppler - dop));
            if (a.found && dc < 0.25 && std::fabs(a.doppler - dop) < 50) ++good;
        }
        check(good == 8, "acquisition: 8 satellites at 45 dB-Hz, code within 0.25 chip, Doppler within 50 Hz",
              str2("worst %.3f chip, %.0f Hz", worstCode, worstDop));
        AcqResult g = acq.search(c.satellites[0].eph.prn, &buf[0], 10, 0, 10000, true);
        check(g.gridRows > 0 && g.gridColumns == Acquisition::kGridColumns && g.grid.size() == static_cast<std::size_t>(g.gridRows * g.gridColumns),
              "acquisition: the grid for the heatmap is kept");
        // absent satellites: false alarms
        int falseAlarms = 0, trials = 0;
        for (int prn = 1; prn <= 32; ++prn) {
            bool present = false;
            for (std::size_t i = 0; i < c.satellites.size(); ++i) present = present || c.satellites[i].eph.prn == prn;
            if (present) continue;
            for (int rep = 0; rep < 8; ++rep) {
                sky.generate(&buf[0], buf.size());
                if (acq.search(prn, &buf[0], 10, 0, 10000, false).found) ++falseAlarms;
                ++trials;
            }
        }
        check(falseAlarms <= 2, "acquisition: false alarms on absent satellites (pfa 1e-4 per search)",
              str2("%.0f of %.0f searches", falseAlarms, trials));
        // weak signals
        for (int pass = 0; pass < 2; ++pass) {
            // Measured sensitivity (50 % detection): about 36 dB-Hz with K = 10,
            // 32.5 dB-Hz with K = 40 (spec E9x); the checks sit 4 and 1.5 dB above.
            double cn0 = pass == 0 ? 40 : 34;
            int blocks = pass == 0 ? 10 : 40;
            SimConfig w = saoPaulo(309600, 0.5);
            w.almanacSource = all;
            w.satellites = SkySimulator::visible(all, w, 4, cn0);
            w.seed = 17 + pass;
            SkySimulator weak(w);
            std::vector<std::complex<float> > wb(2048 * blocks);
            int found = 0, tries = 0;
            for (int rep = 0; rep < 3; ++rep) {
                weak.generate(&wb[0], wb.size());
                for (std::size_t i = 0; i < w.satellites.size(); ++i) {
                    ++tries;
                    double rr, dop, cp;
                    weak.truth(w.satellites[i].eph.prn, weak.trueTime(weak.samples() - static_cast<long long>(wb.size())), rr, dop, cp);
                    AcqResult a = acq.search(w.satellites[i].eph.prn, &wb[0], blocks, 0, 10000, false);
                    if (a.found && std::fabs(std::remainder(a.codePhase - cp, 1023.0)) < 1.0) ++found;
                }
            }
            check(found >= tries * 9 / 10, pass == 0 ? "acquisition: 40 dB-Hz found with K = 10" : "acquisition: 34 dB-Hz found with K = 40",
                  str2("%.0f of %.0f", found, tries));
        }
        // a stick 25 ppm off: the wide search
        {
            SimConfig w = saoPaulo(309600, 25.0);
            w.almanacSource = all;
            w.satellites = SkySimulator::visible(all, w, 1, 45);
            SkySimulator off(w);
            std::vector<std::complex<float> > wb(2048 * 10);
            off.generate(&wb[0], wb.size());
            double rr, dop, cp;
            off.truth(w.satellites[0].eph.prn, w.tow, rr, dop, cp);
            AcqResult a = acq.search(w.satellites[0].eph.prn, &wb[0], 10, 0, 80000, false);
            check(a.found && std::fabs(a.doppler - dop) < 100, "acquisition: +-80 kHz finds a satellite on a stick 25 ppm off",
                  str2("%.0f Hz (truth %.0f)", a.doppler, dop));
        }
        // Long searches (R6q.16): the threshold stays over 1 at K = 4000 (it
        // underflowed to 1.000 before the log-space form), and the code drift
        // of a crystal 18 ppm off is followed over 1.5 s.
        {
            const double t4000 = Acquisition::threshold(4000, 160 * 2048, 1e-4);
            check(t4000 > 1.09 && t4000 < 1.11, "acquisition: threshold at K = 4000 (no underflow)", str("%.4f", t4000));
            SimConfig w = saoPaulo(309600, 18.0);
            w.almanacSource = all;
            w.satellites = SkySimulator::visible(all, w, 1, 26);
            w.seed = 23;
            SkySimulator drift(w);
            const int kLongMs = 1500;
            std::vector<std::complex<float> > wb(2048 * kLongMs);
            drift.generate(&wb[0], wb.size());
            double rr, dop, cp;
            drift.truth(w.satellites[0].eph.prn, w.tow, rr, dop, cp);
            AcqResult a = acq.search(w.satellites[0].eph.prn, &wb[0], kLongMs, dop, 1000, false);
            check(a.found && std::fabs(std::remainder(a.codePhase - cp, 1023.0)) < 1.0,
                  "acquisition: 26 dB-Hz over 1.5 s on a crystal 18 ppm off (code drift followed)",
                  str2("metric %.3f, code error %.2f chip", a.metric / a.threshold, std::remainder(a.codePhase - cp, 1023.0)));
        }
        // Deep search (R6q.17): 10 ms coherent over 2 s finds 21 dB-Hz; the
        // same samples give a code nobody sends nothing.
        {
            SimConfig w = saoPaulo(309600, 1.0);
            w.almanacSource = all;
            w.satellites = SkySimulator::visible(all, w, 1, 21);
            w.seed = 29;
            SkySimulator deep(w);
            const int kDeepMs = 2000, kCoherentMs = 10;
            std::vector<std::complex<float> > wb(2048 * kDeepMs);
            deep.generate(&wb[0], wb.size());
            double rr, dop, cp;
            deep.truth(w.satellites[0].eph.prn, w.tow, rr, dop, cp);
            AcqResult a = acq.deepSearch(w.satellites[0].eph.prn, &wb[0], kDeepMs, kCoherentMs, dop, 1000, false);
            check(a.found && std::fabs(std::remainder(a.codePhase - cp, 1023.0)) < 1.0 && std::fabs(a.doppler - dop) < 30,
                  "acquisition: Deep search finds 21 dB-Hz (10 ms x 2 s), Doppler within 30 Hz",
                  str2("Doppler error %.1f Hz, C/N0 %.1f", a.doppler - dop, a.cn0));
            AcqResult r = acq.deepSearch(kReferenceFirst, &wb[0], kDeepMs, kCoherentMs, dop, 1000, false);
            check(!r.found, "acquisition: Deep search on a reference code finds nothing", str("metric %.3f", r.metric / r.threshold));
        }
        check(Acquisition::threshold(10, 84000, 1e-4) > Acquisition::threshold(10, 84000, 1e-2) &&
                  Acquisition::threshold(40, 84000, 1e-4) < Acquisition::threshold(10, 84000, 1e-4),
              "acquisition: thresholds rise with fewer false alarms and fall with more blocks");
    }

    // ------------------------------------------------------------- tracking
    {
        const double cn0s[3] = {32, 40, 50};
        std::vector<Ephemeris> all = SkySimulator::constellation(2345, 309600);
        for (int k = 0; k < 3; ++k) {
            SimConfig c = saoPaulo(309600 + 6 * k, 1.0);
            c.almanacSource = all;
            c.satellites = SkySimulator::visible(all, c, 1, cn0s[k]);
            c.seed = 31 + k;
            SkySimulator sky(c);
            int prn = c.satellites[0].eph.prn;
            // The channel starts where an acquisition would leave it: 0.25 chip
            // and 15 Hz off the truth (the 90th percentile of the refined
            // Doppler at 36 dB-Hz, K = 10; acquisition is checked above).
            const double kCodeOffset = 0.25, kDopplerOffset = 15;
            long long n = 0;
            double r0, d0, cp0;
            sky.truth(prn, sky.trueTime(0), r0, d0, cp0);
            Channel ch(2.048e6);
            ch.start(prn, cp0 + kCodeOffset, d0 + kDopplerOffset, 0);
            std::vector<std::complex<float> > b(2048 * 10);
            double lockAt = -1, cycles0 = 0;
            long long n0 = 0;
            const int kSeconds = 8, kBlocksPerSecond = 100, kMeanBlocks = 10;
            for (int i = 0; i < kSeconds * kBlocksPerSecond; ++i) {
                if (i == kSeconds * kBlocksPerSecond - kMeanBlocks) {
                    cycles0 = ch.carrierCycles();
                    n0 = n;
                }
                sky.generate(&b[0], b.size());
                ch.process(&b[0], b.size(), n);
                n += static_cast<long long>(b.size());
                if (lockAt < 0 && ch.phaseLocked()) lockAt = i * 0.01;
            }
            double rr, dop, cp;
            double mean = (ch.carrierCycles() - cycles0) * 2.048e6 / static_cast<double>(n - n0);
            sky.truth(prn, sky.trueTime(n), rr, dop, cp);
            double rr2, dopMid, cp2;
            sky.truth(prn, sky.trueTime((n + n0) / 2), rr2, dopMid, cp2);
            bool ok = ch.active() && ch.phaseLocked() && std::fabs(mean - dopMid) < 0.5 &&
                      std::fabs(std::remainder(ch.codePhase() - cp, 1023.0)) < 0.05;
            check(ok, str("tracking at %.0f dB-Hz: lock, mean Doppler within 0.5 Hz, code within 0.05 chip", cn0s[k]),
                  str2("locked at %.2f s, Doppler error %.3f Hz", lockAt, mean - dopMid));
            check(std::fabs(ch.cn0() - cn0s[k]) < 1.5, str("tracking at %.0f dB-Hz: C/N0 estimate within 1.5 dB", cn0s[k]),
                  str("%.2f dB-Hz", ch.cn0()));
            if (k >= 1) check(ch.state() == ChannelState::BitSync || ch.state() == ChannelState::Frame, str("tracking at %.0f dB-Hz: bit sync", cn0s[k]),
                              channelStateName(ch.state()));
        }
        // Weak tracking (R6q.18): frequency lock, energy bit sync, differential
        // bits.  20 and 22 dB-Hz hold the code and the Doppler; 27 dB-Hz reads data.
        {
            const double weakCn0[3] = {20, 22, 27};
            const int weakSeconds[3] = {25, 20, 40};
            for (int k = 0; k < 3; ++k) {
                SimConfig c = saoPaulo(309600 + 30 * k, 1.0);
                c.almanacSource = all;
                c.satellites = SkySimulator::visible(all, c, 1, weakCn0[k]);
                c.seed = 61 + k;
                SkySimulator sky(c);
                const int prn = c.satellites[0].eph.prn;
                const double kCodeOffset = 0.25, kDopplerOffset = 15;
                double r0, d0, cp0;
                sky.truth(prn, sky.trueTime(0), r0, d0, cp0);
                Channel ch(2.048e6);
                ch.start(prn, cp0 + kCodeOffset, d0 + kDopplerOffset, 0, true);
                std::vector<std::complex<float> > b(2048 * 10);
                long long n = 0;
                int subframes = 0;
                double worstCode = 0;
                for (int i = 0; i < weakSeconds[k] * 100 && ch.active(); ++i) {
                    sky.generate(&b[0], b.size());
                    ch.process(&b[0], b.size(), n);
                    n += static_cast<long long>(b.size());
                    LnavSubframe sf;
                    while (ch.takeSubframe(sf)) ++subframes;
                    if (i >= 1000 && i % 100 == 0) {  // after 10 s, once a second
                        double rr, dop, cp;
                        sky.truth(prn, sky.trueTime(n), rr, dop, cp);
                        worstCode = std::max(worstCode, std::fabs(std::remainder(ch.codePhase() - cp, 1023.0)));
                    }
                }
                double rr, dop, cp;
                sky.truth(prn, sky.trueTime(n), rr, dop, cp);
                const bool synced = ch.state() == ChannelState::BitSync || ch.state() == ChannelState::Frame;
                check(ch.active() && synced && ch.usable() && worstCode < 0.15 && std::fabs(ch.carrierHz() - dop) < 5,
                      str("weak tracking at %.0f dB-Hz: held, bit sync, code within 0.15 chip, Doppler within 5 Hz", weakCn0[k]),
                      std::string(channelStateName(ch.state())) + str2(", code error %.3f chip, Doppler error %.2f Hz", worstCode, ch.carrierHz() - dop) +
                          str(", C/N0 %.1f", ch.cn0()));
                if (k == 2) check(subframes >= 3, "weak tracking at 27 dB-Hz: subframes read from differential bits", str("%.0f subframes", subframes));
            }
            // a weak channel on an absent satellite is still dropped
            SimConfig c = saoPaulo(309600, 1.0);
            c.almanacSource = all;
            SkySimulator empty(c);
            Channel ch(2.048e6);
            ch.start(5, 100, 1000, 0, true);
            std::vector<std::complex<float> > b(2048 * 10);
            long long n = 0;
            int i = 0;
            for (; i < 1500 && ch.active(); ++i) {
                empty.generate(&b[0], b.size());
                ch.process(&b[0], b.size(), n);
                n += static_cast<long long>(b.size());
            }
            check(!ch.active() && ch.lost(), "weak tracking: a channel with no signal is still dropped", str("after %.2f s", i * 0.01));
        }
        // a channel on an absent satellite is dropped
        SimConfig c = saoPaulo(309600, 1.0);
        c.almanacSource = all;
        SkySimulator empty(c);
        Channel ch(2.048e6);
        ch.start(5, 100, 1000, 0);
        std::vector<std::complex<float> > b(2048 * 10);
        long long n = 0;
        for (int i = 0; i < 400 && ch.active(); ++i) {
            empty.generate(&b[0], b.size());
            ch.process(&b[0], b.size(), n);
            n += static_cast<long long>(b.size());
        }
        check(!ch.active() && ch.lost(), "tracking: a channel with no signal is declared lost", str("after %.2f s", n / 2.048e6));
    }

    // ------------------------------------------------------------------ PVT
    {
        Geodetic g;
        g.lat = -23.55 * kDeg;
        g.lon = -46.63 * kDeg;
        g.height = 760;
        double rx[3];
        geodeticToEcef(g, rx);
        std::vector<Ephemeris> all = SkySimulator::constellation(2345, 309600);
        SimConfig c = saoPaulo(309600, 0);
        std::vector<SimSatellite> vis = SkySimulator::visible(all, c, 9, 45, 5);
        const double bias = 12345.6;
        // exact pseudoranges (Earth rotation applied as the solver expects)
        std::vector<Observation> obs;
        for (std::size_t i = 0; i < vis.size(); ++i) {
            Observation o;
            o.prn = vis[i].eph.prn;
            satelliteState(vis[i].eph, 309600, o.satPos, o.satVel);
            double d[3] = {o.satPos[0] - rx[0], o.satPos[1] - rx[1], o.satPos[2] - rx[2]};
            double tau = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) / kSpeedOfLight;
            for (int it = 0; it < 3; ++it) {
                double th = kEarthRotation * tau;
                double s[3] = {std::cos(th) * o.satPos[0] + std::sin(th) * o.satPos[1], -std::sin(th) * o.satPos[0] + std::cos(th) * o.satPos[1], o.satPos[2]};
                double e2[3] = {s[0] - rx[0], s[1] - rx[1], s[2] - rx[2]};
                double rr = std::sqrt(e2[0] * e2[0] + e2[1] * e2[1] + e2[2] * e2[2]);
                tau = rr / kSpeedOfLight;
                o.pseudorange = rr + bias;
            }
            o.cn0 = 45;
            obs.push_back(o);
        }
        PvtOptions po;
        po.atmosphere = false;
        Fix f;
        solvePvt(obs, 0, 309600, 0, po, f);
        double err = std::sqrt((f.ecef[0] - rx[0]) * (f.ecef[0] - rx[0]) + (f.ecef[1] - rx[1]) * (f.ecef[1] - rx[1]) + (f.ecef[2] - rx[2]) * (f.ecef[2] - rx[2]));
        check(f.valid && err < 1e-3 && std::fabs(f.clockBias - bias) < 1e-3, "PVT: exact ranges give the position within 1 mm, from the Earth's centre",
              str2("%.2e m, %.0f satellites", err, f.used));
        // noise: inside 2DRMS
        Rng r(77);
        int inside = 0, valid = 0;
        for (int t = 0; t < 1000; ++t) {
            std::vector<Observation> noisy = obs;
            for (std::size_t i = 0; i < noisy.size(); ++i) noisy[i].pseudorange += 3.0 * r.gauss();
            Fix nf;
            solvePvt(noisy, 0, 309600, 0, po, nf);
            if (!nf.valid) continue;
            ++valid;
            double d[3] = {nf.ecef[0] - rx[0], nf.ecef[1] - rx[1], nf.ecef[2] - rx[2]};
            double enu[3];
            ecefToEnu(g, d, enu);
            double h = std::sqrt(enu[0] * enu[0] + enu[1] * enu[1]);
            if (h <= 2 * 3.0 * nf.hdop) ++inside;  // 2DRMS with the true sigma
        }
        check(valid == 1000 && inside >= 950, "PVT: noisy fixes inside 2DRMS (sigma 3 m) at least 95 %", str("%.1f %%", inside / 10.0));
        // DOP of a known geometry: zenith + three on the horizon, 120 deg apart
        std::vector<Observation> geo;
        const double az[4] = {0, 0, 120 * kDeg, 240 * kDeg}, el[4] = {90 * kDeg, 0, 0, 0};
        for (int i = 0; i < 4; ++i) {
            double enu[3] = {std::cos(el[i]) * std::sin(az[i]), std::cos(el[i]) * std::cos(az[i]), std::sin(el[i])};
            double sl = std::sin(g.lat), cl = std::cos(g.lat), so = std::sin(g.lon), co = std::cos(g.lon);
            double ecef[3] = {-so * enu[0] - sl * co * enu[1] + cl * co * enu[2], co * enu[0] - sl * so * enu[1] + cl * so * enu[2],
                              cl * enu[1] + sl * enu[2]};
            Observation o;
            o.prn = i + 1;
            for (int k = 0; k < 3; ++k) o.satPos[k] = rx[k] + 2.0e7 * ecef[k];
            o.pseudorange = 2.0e7;
            o.cn0 = 45;
            geo.push_back(o);
        }
        PvtOptions open = po;
        open.elevationMask = -kGpsPi / 2;
        double seed[4] = {rx[0], rx[1], rx[2], 0};
        Fix gf;
        solvePvt(geo, 0, 309600, seed, open, gf);
        check(std::fabs(gf.hdop - std::sqrt(4.0 / 3)) < 2e-3 && std::fabs(gf.vdop - std::sqrt(4.0 / 3)) < 2e-3 &&
                  std::fabs(gf.tdop - std::sqrt(1.0 / 3)) < 2e-3 && std::fabs(gf.pdop - std::sqrt(8.0 / 3)) < 2e-3 &&
                  std::fabs(gf.gdop - std::sqrt(3.0)) < 2e-3,
              "PVT: DOP of zenith + 3 on the horizon = hand values (H 1.155, V 1.155, T 0.577, P 1.633, G 1.732)",
              str2("HDOP %.4f VDOP %.4f", gf.hdop, gf.vdop));
        // a bad satellite is dropped
        std::vector<Observation> bad = obs;
        bad[2].pseudorange += 300;
        for (std::size_t i = 0; i < bad.size(); ++i) bad[i].pseudorange += 0.5 * r.gauss();
        Fix bf;
        solvePvt(bad, 0, 309600, 0, po, bf);
        double berr = std::sqrt((bf.ecef[0] - rx[0]) * (bf.ecef[0] - rx[0]) + (bf.ecef[1] - rx[1]) * (bf.ecef[1] - rx[1]) + (bf.ecef[2] - rx[2]) * (bf.ecef[2] - rx[2]));
        check(bf.valid && !bad[2].used && berr < 5, "PVT: a satellite 300 m off is dropped by the residual test", str("%.2f m", berr));
        // too few satellites
        std::vector<Observation> three(obs.begin(), obs.begin() + 3);
        Fix tf;
        solvePvt(three, 0, 309600, 0, po, tf);
        check(!tf.valid, "PVT: three satellites give no fix");
    }

    // --------------------------------------------------------- coarse time
    {
        // R6q.19: the codes alone (transmit time modulo 1 ms), the orbits, the
        // computer's clock 45 s off and a place guessed 60 km away give the
        // position and the time.
        const double kClockOff = 45, kGuessOffKm = 60;
        std::vector<Ephemeris> all = SkySimulator::constellation(2345, 309600);
        for (int count = 5; count <= 8; count += 3) {
            SimConfig c = saoPaulo(309600 + 600, 1.0);
            c.almanacSource = all;
            c.satellites = SkySimulator::visible(all, c, count, 30);
            SkySimulator sky(c);
            const long long at = 2048000;  // one second in
            const double t = sky.trueTime(at);
            std::vector<CoarseInput> in;
            for (std::size_t i = 0; i < c.satellites.size(); ++i) {
                double rr, dop, cp;
                sky.truth(c.satellites[i].eph.prn, t, rr, dop, cp);
                CoarseInput ci;
                ci.eph = c.satellites[i].eph;
                ci.fraction = cp / kChipRate;
                ci.cn0 = 30 + static_cast<double>(i);
                in.push_back(ci);
            }
            double truthEcef[3], guess[3];
            geodeticToEcef(c.receiver, truthEcef);
            Geodetic g = c.receiver;
            g.lat += kGuessOffKm * 1e3 / kWgsA * 0.6;
            g.lon += kGuessOffKm * 1e3 / kWgsA * 0.8 / std::cos(g.lat);
            geodeticToEcef(g, guess);
            CoarseFix f = solveCoarseTime(in, wrapWeek(t + kClockOff), guess);
            const double d[3] = {f.ecef[0] - truthEcef[0], f.ecef[1] - truthEcef[1], f.ecef[2] - truthEcef[2]};
            double enu[3];
            ecefToEnu(c.receiver, d, enu);
            const double h = std::sqrt(enu[0] * enu[0] + enu[1] * enu[1]);
            const double te = timeDiff(f.tow, t);
            check(f.valid && h < 30 && std::fabs(enu[2]) < 60 && std::fabs(te) < 0.01,
                  str("coarse time: %.0f satellites, clock 45 s off, guess 60 km away: within 30 m and 10 ms", count),
                  f.valid ? str2("%.1f m horizontal, ", h, 0) + str2("%.1f m up, time error %.2f ms", enu[2], te * 1e3) : f.reason);
        }
        // a guess too far (500 km): the milliseconds cannot be rebuilt; refused, not wrong
        SimConfig c = saoPaulo(309600 + 600, 1.0);
        c.almanacSource = all;
        c.satellites = SkySimulator::visible(all, c, 8, 30);
        SkySimulator sky(c);
        const double t = sky.trueTime(2048000);
        std::vector<CoarseInput> in;
        for (std::size_t i = 0; i < c.satellites.size(); ++i) {
            double rr, dop, cp;
            sky.truth(c.satellites[i].eph.prn, t, rr, dop, cp);
            CoarseInput ci;
            ci.eph = c.satellites[i].eph;
            ci.fraction = cp / kChipRate;
            in.push_back(ci);
        }
        Geodetic g = c.receiver;
        g.lat += 500e3 / kWgsA;
        double guess[3];
        geodeticToEcef(g, guess);
        CoarseFix far = solveCoarseTime(in, t, guess);
        double truthEcef[3];
        geodeticToEcef(c.receiver, truthEcef);
        const double err = std::sqrt((far.ecef[0] - truthEcef[0]) * (far.ecef[0] - truthEcef[0]) +
                                     (far.ecef[1] - truthEcef[1]) * (far.ecef[1] - truthEcef[1]) +
                                     (far.ecef[2] - truthEcef[2]) * (far.ecef[2] - truthEcef[2]));
        check(!far.valid || err < 100, "coarse time: a guess 500 km away is refused (never a wrong fix)",
              far.valid ? str("valid, %.0f m off", err) : far.reason);
    }

    // ------------------------------------------------- stopping mid-search
    {
        // A wide Deep search takes seconds per PRN; the receiver's stop must
        // not wait for it (review: up to minutes before the batch limit).
        ReceiverOptions o;
        o.threaded = true;
        o.deepSearch = true;
        SimConfig c = saoPaulo(309600, 1.0);
        SkySimulator sky(c);
        std::chrono::steady_clock::time_point t0;
        {
            Receiver rx(o);
            std::vector<std::complex<float> > b(2048 * 10);
            for (int i = 0; i < 110; ++i) {  // 1.1 s: one collection, its search started
                sky.generate(&b[0], b.size());
                rx.process(&b[0], b.size());
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(kSearchStartMs));
            t0 = std::chrono::steady_clock::now();
        }
        const double waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        check(waited < 1.0, "receiver: stops within 1 s during a wide Deep search", str("%.2f s", waited));
    }

    // ----------------------------------------------------------- RINEX nav
    {
        // R6q.19: a RINEX 2 and a RINEX 3 file round trip to the same orbits
        // (positions within a millimetre an hour after toe).
        std::vector<Ephemeris> all = SkySimulator::constellation(2345, 309600);
        for (int major = 2; major <= 3; ++major) {
            std::vector<Ephemeris> back;
            std::string why;
            int skipped = -1;
            const bool ok = parseRinexNav(formatRinexNav(all, major), back, why, &skipped);
            double worst = 0;
            bool same = ok && back.size() == all.size();
            for (std::size_t i = 0; same && i < all.size(); ++i) {
                const Ephemeris& a = all[i];
                const Ephemeris& b = back[i];
                same = a.prn == b.prn && a.week == b.week && a.iode == b.iode && a.iodc == b.iodc && a.health == b.health &&
                       a.ura == b.ura && a.fitFlag == b.fitFlag && std::fabs(a.toc - b.toc) < 1e-6 && std::fabs(a.toe - b.toe) < 1e-6;
                double p1[3], p2[3];
                satellitePosition(a, a.toe + 3600, p1);
                satellitePosition(b, b.toe + 3600, p2);
                worst = std::max(worst, std::sqrt((p1[0] - p2[0]) * (p1[0] - p2[0]) + (p1[1] - p2[1]) * (p1[1] - p2[1]) +
                                                  (p1[2] - p2[2]) * (p1[2] - p2[2])));
                worst = std::max(worst, std::fabs(satelliteClock(a, a.toe) - satelliteClock(b, b.toe)) * kSpeedOfLight);
            }
            check(same && skipped == 0 && worst < 1e-3, str("RINEX %.0f: the constellation round trips (fields, position, clock)", major),
                  ok ? str2("%.0f orbits, worst %.2g m", static_cast<double>(back.size()), worst) : why);
        }
        // the nearest toe wins; one 5 h away is left out; unhealthy is left out
        std::vector<Ephemeris> two;
        Ephemeris a = all[0], b = all[0], far = all[1], sick = all[2];
        a.toe = 309600;
        b.toe = 316800;
        far.toe = 315000 + 5 * 3600;
        sick.health = 1;
        two.push_back(a);
        two.push_back(b);
        two.push_back(far);
        two.push_back(sick);
        std::vector<Ephemeris> near = nearestEphemerides(two, 2345, 315000);
        check(near.size() == 1 && near[0].prn == a.prn && near[0].toe == 316800,
              "RINEX: the orbit nearest in time is chosen, a far or unhealthy one is not", str("%.0f chosen", near.size()));
        {  // R6q.20: a file's orbit replaces the one of its PRN, a new PRN is added
            std::vector<Ephemeris> into(1, a), add(1, b);
            into[0].toe = 1;
            Ephemeris other = b;
            other.prn = a.prn + 1;
            add.push_back(other);
            mergeEphemerides(into, add);
            check(into.size() == 2 && into[0].prn == a.prn && into[0].toe == b.toe && into[1].prn == other.prn,
                  "RINEX: merged per PRN (one replaced, one added)", str("%.0f orbits", into.size()));
        }
        std::vector<Ephemeris> none;
        std::string why;
        check(!parseRinexNav("not a rinex file\n", none, why) && !why.empty(), "RINEX: a file without the header is refused", why);
    }

    // --------------------------------------------------------- store, NMEA
    {
        StoreData d;
        d.ephemerides = SkySimulator::constellation(2345, 309600);
        d.almanacs.push_back(SkySimulator::almanacOf(d.ephemerides[0], 307200));
        d.iono = SkySimulator::typicalIono();
        d.utc.valid = true;
        d.haveFix = true;
        Geodetic g;
        g.lat = -0.41;
        g.lon = -0.81;
        g.height = 762;
        geodeticToEcef(g, d.fixEcef);
        d.fixUnix = 1765800000;
        d.drifts["rtl:00000001"] = 1.5;
        StoreData back;
        bool ok = parseStore(formatStore(d), back);
        check(ok && back.ephemerides.size() == 32 && back.almanacs.size() == 1 && back.iono.valid && back.haveFix &&
                  back.ephemerides[5].m0 == d.ephemerides[5].m0 && back.drifts["rtl:00000001"] == 1.5 &&
                  back.fixEcef[1] == d.fixEcef[1],
              "store: round trip exact");
        std::string hostile = "version=1\neph=1,2,3\neph=nan,1,1\nfix=1e300,0,0,0\ndrift.bad id=3\ndrift.ok=1e9\n"
                              "iono=1,2,3\nalm=" + std::string(5000, '9') + "\nutc=0,0,0,0,999,0,0,0\n";
        StoreData h;
        bool hok = parseStore(hostile, h);
        check(hok && h.ephemerides.empty() && !h.haveFix && h.drifts.empty() && !h.iono.valid && h.almanacs.empty() && !h.utc.valid,
              "store: hostile lines are skipped, nothing half-read");
        check(!parseStore("eph=1\n", h), "store: a file without version=1 is refused");
        check(nmeaWrap("GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,") ==
                  "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n",
              "NMEA: the textbook GGA's checksum 47");
        View v;
        v.haveFix = true;
        v.fix.valid = true;
        v.fix.geo = g;
        v.fix.used = 8;
        v.fix.hdop = 1.1;
        v.fix.pdop = 1.8;
        v.fix.vdop = 1.4;
        v.timeKnown = true;
        v.unixUtc = 1765800000.25;
        SatView s;
        s.prn = 12;
        s.inChannel = s.used = s.positionKnown = true;
        s.cn0 = 44;
        s.elevation = 0.7;
        s.azimuth = 2.0;
        v.satellites.push_back(s);
        std::vector<std::string> lines = nmeaSentences(v);
        bool all = lines.size() == 6;
        for (std::size_t i = 0; i < lines.size(); ++i) all = all && nmeaChecksumOk(lines[i]);
        check(all, "NMEA: GGA RMC GSA GSV VTG ZDA, every checksum right", lines.empty() ? "" : lines[0].substr(0, 60));
        check(lines.size() > 0 && lines[0].find(",2329.4") != std::string::npos && lines[0].find(",S,") != std::string::npos &&
                  lines[0].find(",W,1,08,1.1,762.0,M,0.0,M") != std::string::npos,
              "NMEA: GGA latitude, longitude, quality, satellites, HDOP, height", lines.empty() ? "" : lines[0]);
    }

    std::printf("%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
