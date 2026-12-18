// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_security_gnss.cpp
//  Layer:  Tests (Library libtuiradio-gnss)
//
//  What this file does
//  -------------------
//  Hostile input to the GNSS receiver (spec D31, R6q.11).  Everything that
//  comes from the air or from the disk is an attacker's: the navigation
//  bits, the subframe fields, the store file, the IQ.  Each part throws
//  random and mutated input at one entry point and checks that it neither
//  crashes nor lets a value out that the receiver's maths cannot take:
//    - LnavDecoder: random bit streams, and real subframes with bits flipped;
//    - decodeEphemeris / decodeAlmanac / decodeIonoUtc: random words under
//      a valid preamble and id; whatever they accept gives finite satellite
//      positions and clocks;
//    - parseStore: a real store mutated (bytes flipped, lines cut, numbers
//      swapped for nan, inf, 1e308, -0, huge integers), random text; whatever
//      it accepts is in range;
//    - solvePvt: NaN, infinite, zero and duplicated observations;
//    - Receiver::process: NaN, infinite and huge IQ, then a real signal: the
//      receiver still acquires it;
//    - NMEA: a View with the extremes of its fields keeps its checksums.
//
//  Scale: TUIRADIO_FUZZ_SCALE=N multiplies the counts (N = 50 is the
//  10-million-input run of the spec's evidence, under ASan + UBSan).
//
//  How it fits in
//  --------------
//  `make test` runs it at scale 1 (a few seconds).
//
//  Contributing
//  ------------
//  A new finding: add its exact input as a fixed check before the random
//  part, then fix the code.
// ============================================================================
#include "gnss/Acquisition.h"
#include "gnss/Lnav.h"
#include "gnss/Nmea.h"
#include "gnss/Orbit.h"
#include "gnss/Pvt.h"
#include "gnss/Receiver.h"
#include "gnss/Rinex.h"
#include "gnss/SkySimulator.h"
#include "gnss/Store.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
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

std::string count(const char* f, double a, double b = 0) {
    char s[160];
    std::snprintf(s, sizeof s, f, a, b);
    return s;
}

struct Rng {
    std::uint64_t s;
    explicit Rng(std::uint64_t seed) : s(seed * 0x9E3779B97F4A7C15ull + 1) {}
    std::uint32_t next() {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return static_cast<std::uint32_t>(s >> 16);
    }
    std::uint32_t below(std::uint32_t n) { return n ? next() % n : 0; }
};

int scale() {
    const char* e = std::getenv("TUIRADIO_FUZZ_SCALE");
    int v = e ? std::atoi(e) : 1;
    return v < 1 ? 1 : (v > 1000 ? 1000 : v);
}

bool finite3(const double p[3]) { return std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]); }

const double kMaxOrbitRadius = 8200.0 * 8200.0 * 1.1;  // m: sqrt(A) up to 8200, e < 0.1
const int kWeek = 2345;

// What an accepted ephemeris must give: finite positions inside the orbit
// shell and a clock under a second, over the week around toe.
bool ephemerisSane(const Ephemeris& e) {
    for (int k = -2; k <= 2; ++k) {
        double t = wrapWeek(e.toe + k * 3600.0), p[3], v[3];
        satelliteState(e, t, p, v);
        double r = std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
        double clk = satelliteClock(e, t);
        if (!finite3(p) || !finite3(v) || r > kMaxOrbitRadius || !std::isfinite(clk) || std::fabs(clk) > 1.0) return false;
    }
    return true;
}

void fuzzLnav(int k) {
    Rng r(1);
    // random streams
    {
        LnavDecoder d;
        long long bits = 2000000LL * k, found = 0;
        for (long long i = 0; i < bits; ++i) {
            d.push((r.next() & 1) != 0, i * 20);
            LnavSubframe sf;
            while (d.take(sf)) {
                ++found;
                if (sf.id < 1 || sf.id > 5) found += 1000000;
            }
        }
        check(found <= bits / 1000000 + 1, "LNAV: random bits give (almost) no subframes, never a bad id",
              count("%.0f subframes in %.0f bits", static_cast<double>(found), static_cast<double>(bits)));
    }
    // real subframes with flips: never more subframes out than in, ids valid
    {
        std::vector<Ephemeris> all = SkySimulator::constellation(kWeek, 309600);
        std::uint32_t w[3][8];
        encodeEphemeris(all[3], w[0], w[1], w[2]);
        std::vector<std::uint8_t> clean;
        clean.push_back(0);
        clean.push_back(0);
        for (int s = 0; s < 3; ++s) {
            LnavSubframe f;
            lnavFrame(s + 1, 1000 + s, w[s], f);
            std::uint8_t b[kSubframeBits];
            lnavSubframeBits(f, b);
            clean.insert(clean.end(), b, b + kSubframeBits);
        }
        int trials = 20000 * k, bad = 0, accepted = 0;
        for (int t = 0; t < trials; ++t) {
            std::vector<std::uint8_t> s = clean;
            int flips = 1 + static_cast<int>(r.below(6));
            for (int f = 0; f < flips; ++f) s[r.below(static_cast<std::uint32_t>(s.size()))] ^= 1;
            LnavDecoder d;
            for (std::size_t i = 0; i < s.size(); ++i) d.push(s[i] != 0, static_cast<long long>(i));
            LnavSubframe got[8];
            int n = 0;
            while (n < 8 && d.take(got[n])) ++n;
            if (n > 3) ++bad;
            for (int i = 0; i < n; ++i)
                if (got[i].id < 1 || got[i].id > 5) ++bad;
            if (n == 3) {
                Ephemeris e;
                if (decodeEphemeris(all[3].prn, got, kWeek, e)) {
                    ++accepted;
                    if (!ephemerisSane(e)) ++bad;
                }
            }
        }
        check(bad == 0, "LNAV: flipped real subframes never give extra or impossible subframes",
              count("%.0f trials, %.0f ephemerides still accepted (flips the parity cannot see)", trials, accepted));
    }
}

void fuzzFields(int k) {
    Rng r(2);
    int trials = 200000 * k, ephOk = 0, almOk = 0, ionoOk = 0, bad = 0;
    for (int t = 0; t < trials; ++t) {
        LnavSubframe sf[3];
        for (int s = 0; s < 3; ++s) {
            std::uint32_t words[8];
            for (int i = 0; i < 8; ++i) words[i] = r.next() & 0xFFFFFFu;
            lnavFrame(s + 1, static_cast<long>(r.below(100800)), words, sf[s]);
        }
        // the same IODE in all three (else they are refused at once)
        if (t & 1) {
            std::uint32_t iode = sf[1].data[2] >> 16;
            sf[2].data[9] = (sf[2].data[9] & 0x00FFFFu) | (iode << 16);
            sf[0].data[7] = (sf[0].data[7] & 0x00FFFFu) | ((iode & 0xFFu) << 16);
        }
        Ephemeris e;
        if (decodeEphemeris(1 + static_cast<int>(r.below(32)), sf, kWeek, e)) {
            ++ephOk;
            if (!ephemerisSane(e)) ++bad;
        }
        LnavSubframe a = sf[t % 3];
        a.id = 4 + (t & 1);
        Almanac al;
        if (decodeAlmanac(a, kWeek, al)) {
            ++almOk;
            double p[3];
            almanacPosition(al, wrapWeek(al.toa + 1800), p);
            if (!finite3(p) || !std::isfinite(almanacClock(al, al.toa))) ++bad;
        }
        Iono io;
        Utc u;
        a.id = 4;
        if (decodeIonoUtc(a, io, u)) {
            ++ionoOk;
            Geodetic g;
            g.lat = 0.5;
            g.lon = -0.8;
            g.height = 0;
            double d = klobuchar(io, g, 1.0, 0.2, 50000);
            if (!std::isfinite(d) || d < 0 || d > 1e-3 || u.leap < -50 || u.leap > 100) ++bad;
        }
    }
    check(bad == 0, "LNAV fields: whatever the decoders accept gives finite positions, clocks and delays",
          count("%.0f random pages", trials) + count(", accepted: %.0f ephemerides,", ephOk) + count(" %.0f almanacs,", almOk) +
              count(" %.0f iono/UTC", ionoOk));
}

void fuzzStore(int k) {
    Rng r(3);
    StoreData d;
    d.ephemerides = SkySimulator::constellation(kWeek, 309600);
    d.almanacs.push_back(SkySimulator::almanacOf(d.ephemerides[0], 307200));
    d.iono = SkySimulator::typicalIono();
    d.utc.valid = true;
    Geodetic g;
    g.lat = -0.41;
    g.lon = -0.81;
    g.height = 762;
    geodeticToEcef(g, d.fixEcef);
    d.haveFix = true;
    d.fixUnix = 1765800000;
    d.drifts["rtl:1"] = 1.5;
    const std::string text = formatStore(d);
    const char* nasty[] = {"nan", "-nan", "inf", "-inf", "1e308", "-1e308", "1e-320", "-0", "99999999999999999999",
                           "0x1p3", "", "1,2", "+", "-", ".", "e5", "1e", "NaN(123)", "infinity"};
    const int kNasty = static_cast<int>(sizeof nasty / sizeof nasty[0]);
    int trials = 20000 * k, accepted = 0, bad = 0;
    for (int t = 0; t < trials; ++t) {
        std::string s = text;
        int edits = 1 + static_cast<int>(r.below(8));
        for (int e = 0; e < edits; ++e) {
            std::size_t at = r.below(static_cast<std::uint32_t>(s.size()));
            switch (r.below(5)) {
                case 0: s[at] = static_cast<char>(r.below(256)); break;
                case 1: s.erase(at, r.below(40)); break;
                case 2: {
                    // a number swapped for a nasty one
                    std::size_t a = s.find_first_of("0123456789-", at);
                    if (a == std::string::npos) break;
                    std::size_t b = s.find_first_of(",\n", a);
                    if (b == std::string::npos) b = s.size();
                    s.replace(a, b - a, nasty[r.below(kNasty)]);
                    break;
                }
                case 3: s.insert(at, std::string(r.below(3000), static_cast<char>('0' + r.below(10)))); break;
                default: s.insert(at, "\neph=" + std::string(nasty[r.below(kNasty)]) + "\n"); break;
            }
        }
        StoreData out;
        if (!parseStore(s, out)) continue;
        ++accepted;
        for (std::size_t i = 0; i < out.ephemerides.size(); ++i)
            if (!ephemerisSane(out.ephemerides[i])) {
                if (bad < 3) {
                    const Ephemeris& e = out.ephemerides[i];
                    std::printf("     bad ephemeris: prn %d sqrtA %.6g e %.6g toe %.6g af0 %.6g af1 %.6g af2 %.6g toc %.6g\n", e.prn, e.sqrtA, e.e, e.toe, e.af0, e.af1, e.af2, e.toc);
                }
                ++bad;
            }
        for (std::size_t i = 0; i < out.almanacs.size(); ++i) {
            double p[3];
            almanacPosition(out.almanacs[i], out.almanacs[i].toa, p);
            if (!finite3(p)) ++bad;
        }
        if (out.haveFix && !finite3(out.fixEcef)) ++bad;
        for (std::map<std::string, double>::const_iterator it = out.drifts.begin(); it != out.drifts.end(); ++it)
            if (!std::isfinite(it->second) || std::fabs(it->second) > 1000) ++bad;
        if (out.ephemerides.size() > 64 || out.almanacs.size() > 64) ++bad;
    }
    check(bad == 0, "store: mutated files never let a non-finite or impossible value in",
          count("%.0f mutations, %.0f still parsed", trials, accepted));
    int random = 5000 * k, rbad = 0;
    for (int t = 0; t < random; ++t) {
        std::string s = "version=1\n";
        int len = static_cast<int>(r.below(400));
        for (int i = 0; i < len; ++i) s += static_cast<char>(r.below(4) ? "eph=alm,fixutcion.d\n0123456789-e"[r.below(31)] : r.below(256));
        StoreData out;
        if (parseStore(s, out) && (out.haveFix && !finite3(out.fixEcef))) ++rbad;
    }
    check(rbad == 0, "store: random text is harmless", count("%.0f files", random));
    StoreData out;
    check(!parseStore(std::string(kStoreMaxBytes + 1, '\n'), out), "store: an oversized file is refused whole");
}

// RINEX navigation files (R6q.19): a real file mutated (bytes, cuts, nasty
// numbers, long runs), random text, and the size and line caps.
void fuzzRinex(int k) {
    Rng r(9);
    const std::vector<Ephemeris> all = SkySimulator::constellation(kWeek, 309600);
    const char* nasty[] = {"nan", "NaN", "inf", "-Infinity", "1D308", "-1D+308", "1e-320", "0x1p3", "9999999999999999999",
                           "D", "E+", ".", "-", "1.0D", "  1 2 ", "1.#INF"};
    const int kNasty = static_cast<int>(sizeof nasty / sizeof nasty[0]);
    int trials = 0, accepted = 0, bad = 0;
    for (int major = 2; major <= 3; ++major) {
        const std::string text = formatRinexNav(all, major);
        for (int t = 0; t < 10000 * k; ++t, ++trials) {
            std::string s = text;
            const int edits = 1 + static_cast<int>(r.below(8));
            for (int e = 0; e < edits; ++e) {
                const std::size_t at = r.below(static_cast<std::uint32_t>(s.size()));
                switch (r.below(5)) {
                    case 0: s[at] = static_cast<char>(r.below(256)); break;
                    case 1: s.erase(at, r.below(200)); break;
                    case 2: s.replace(at, std::min<std::size_t>(19, s.size() - at), nasty[r.below(kNasty)]); break;
                    case 3: s.insert(at, std::string(r.below(300), static_cast<char>('0' + r.below(10)))); break;
                    default: s.insert(at, "\n"); break;
                }
            }
            std::vector<Ephemeris> out;
            std::string why;
            if (!parseRinexNav(s, out, why)) continue;
            ++accepted;
            if (out.size() > all.size() * 2) ++bad;
            for (std::size_t i = 0; i < out.size(); ++i)
                if (!ephemerisSane(out[i]) || !ephemerisPlausible(out[i]) || !validPrn(out[i].prn)) ++bad;
        }
    }
    check(bad == 0, "RINEX: mutated files never let a non-finite or impossible orbit in", count("%.0f mutations, %.0f still parsed", trials, accepted));
    const std::string head = formatRinexNav(std::vector<Ephemeris>(), 3);
    int random = 5000 * k, rbad = 0;
    for (int t = 0; t < random; ++t) {
        std::string s = head;
        const int len = static_cast<int>(r.below(2000));
        for (int i = 0; i < len; ++i) s += static_cast<char>(r.below(4) ? "G0123456789 .-+DE\n"[r.below(18)] : r.below(256));
        std::vector<Ephemeris> out;
        std::string why;
        if (parseRinexNav(s, out, why))
            for (std::size_t i = 0; i < out.size(); ++i)
                if (!ephemerisSane(out[i])) ++rbad;
    }
    check(rbad == 0, "RINEX: random records are harmless", count("%.0f files", random));
    std::vector<Ephemeris> out;
    std::string why;
    check(!parseRinexNav(std::string(kRinexMaxBytes + 1, ' '), out, why), "RINEX: an oversized file is refused whole", why);
    check(!parseRinexNav(head + std::string(kRinexMaxLine + 1, '1') + "\n", out, why), "RINEX: an overlong line is refused", why);
    // a cut orbit line is refused, not read as zeros (review: m0 = 0 accepted)
    {
        std::string one = formatRinexNav(std::vector<Ephemeris>(1, all[0]), 3);
        const std::size_t firstOrbit = one.find('\n', head.size()) + 1;  // the line after the record's first
        const std::size_t cut = firstOrbit + 4 + 3 * 19;                  // after delta-n
        const std::size_t eol = one.find('\n', firstOrbit);
        one.erase(cut, eol - cut);
        check(!parseRinexNav(one, out, why), "RINEX: an orbit line cut short is refused, not read as zeros", why);
    }
    check(!parseRinexNav(head + std::string(kRinexMaxBytes - head.size(), '\n'), out, why) && why == "too many lines for a navigation file",
          "RINEX: a file of blank lines is refused at the line cap (no memory blow-up)", why);
    {
        std::string big = head;
        big.replace(0, 9, "  1.0E+10");
        check(!parseRinexNav(big + formatRinexNav(std::vector<Ephemeris>(1, all[0]), 3).substr(head.size()), out, why),
              "RINEX: an impossible version is refused (no overflow)", why);
    }
    // one good orbit, then more (short, broken) records than the cap
    std::vector<Ephemeris> first(1, all[0]);
    std::string flood = formatRinexNav(first, 3);
    for (std::size_t i = 0; i <= kRinexMaxRecords; ++i) flood += "G01\n";
    check(!parseRinexNav(flood, out, why) && out.empty() && why == "too many records", "RINEX: more records than the cap are refused", why);
}

void fuzzPvt(int k) {
    Rng r(4);
    std::vector<Ephemeris> all = SkySimulator::constellation(kWeek, 309600);
    const double vals[] = {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity(), 0, 1e308, -1e308, 2.2e7};
    int trials = 20000 * k, bad = 0;
    for (int t = 0; t < trials; ++t) {
        std::vector<Observation> obs;
        int n = static_cast<int>(r.below(12));
        for (int i = 0; i < n; ++i) {
            Observation o;
            o.prn = 1 + static_cast<int>(r.below(32));
            satellitePosition(all[o.prn - 1], 309600, o.satPos);
            o.pseudorange = 2.1e7 + r.below(4000000);
            o.cn0 = 20 + r.below(40);
            if (r.below(3) == 0) o.pseudorange = vals[r.below(7)];
            if (r.below(5) == 0) o.satPos[r.below(3)] = vals[r.below(7)];
            if (r.below(7) == 0) o.cn0 = vals[r.below(7)];
            if (r.below(4) == 0 && !obs.empty()) o = obs.back();  // duplicate
            o.hasRate = r.below(2) != 0;
            o.rangeRate = r.below(9) == 0 ? vals[r.below(7)] : 100.0;
            obs.push_back(o);
        }
        PvtOptions opt;
        Fix f;
        solvePvt(obs, 0, 309600, 0, opt, f);
        if (f.valid && (!finite3(f.ecef) || !std::isfinite(f.clockBias) || !std::isfinite(f.hdop))) ++bad;
    }
    check(bad == 0, "PVT: NaN, infinite, zero and duplicated observations never give a non-finite valid fix",
          count("%.0f sets", trials));
}

void fuzzIq() {
    ReceiverOptions o;
    o.threaded = false;
    Receiver rx(o);
    std::vector<std::complex<float> > junk(20480);
    const float inf = std::numeric_limits<float>::infinity(), nan = std::numeric_limits<float>::quiet_NaN();
    const float vals[] = {nan, inf, -inf, 3.0e38f, -3.0e38f, 0};
    Rng r(5);
    for (int b = 0; b < 50; ++b) {
        for (std::size_t i = 0; i < junk.size(); ++i)
            junk[i] = std::complex<float>(r.below(3) ? vals[r.below(6)] : 0.5f, r.below(3) ? vals[r.below(6)] : -0.5f);
        rx.process(&junk[0], junk.size());
    }
    // then a real sky: the receiver is not poisoned
    SimConfig c;
    c.receiver.lat = -0.41;
    c.receiver.lon = -0.81;
    c.receiver.height = 762;
    c.week = kWeek;
    c.tow = 309600;
    std::vector<Ephemeris> all = SkySimulator::constellation(kWeek, 309600);
    c.almanacSource = all;
    c.satellites = SkySimulator::visible(all, c, 6, 45);
    SkySimulator sky(c);
    // False channels on the junk are released after about 2.3 s (pull-in,
    // grace, loss time); 6 s of sky leaves time to find the real ones.
    const int kSkyBlocks = 600;
    for (int b = 0; b < kSkyBlocks; ++b) {
        sky.generate(&junk[0], junk.size());
        rx.process(&junk[0], junk.size());
    }
    std::shared_ptr<const View> v = rx.view();
    check(v->tracked >= 4, "IQ: after 0.5 s of NaN / inf / 3e38 samples the receiver tracks a real sky within 6 s",
          count("%.0f satellites tracked", v->tracked));
}

void fuzzNmea() {
    View v;
    v.haveFix = true;
    v.fix.valid = true;
    v.fix.geo.lat = -kGpsPi / 2;
    v.fix.geo.lon = kGpsPi;
    v.fix.geo.height = 19999;
    v.fix.used = 99;
    v.fix.hdop = v.fix.pdop = v.fix.vdop = 999.9;
    v.timeKnown = true;
    v.unixUtc = 4102444799.999;  // 2099-12-31 23:59:59.999
    v.speedMps = 1e5;
    v.headingDeg = 359.99;
    for (int p = 1; p <= 40; ++p) {
        SatView s;
        s.prn = p <= 32 ? p : 120 + p;
        s.inChannel = s.positionKnown = s.used = true;
        s.cn0 = 99;
        s.elevation = kGpsPi / 2;
        s.azimuth = 2 * kGpsPi - 1e-9;
        v.satellites.push_back(s);
    }
    std::vector<std::string> lines = nmeaSentences(v);
    bool ok = !lines.empty();
    for (std::size_t i = 0; i < lines.size(); ++i) ok = ok && nmeaChecksumOk(lines[i]) && lines[i].size() <= 120;
    check(ok, "NMEA: extreme values keep every sentence checksummed and under 120 characters",
          count("%.0f sentences", static_cast<double>(lines.size())));
}

}  // namespace

int main() {
    int k = scale();
    std::printf("Security tests: hostile input to the GNSS receiver (scale %d)\n", k);
    fuzzLnav(k);
    fuzzFields(k);
    fuzzStore(k);
    fuzzRinex(k);
    fuzzPvt(k);
    fuzzIq();
    fuzzNmea();
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
