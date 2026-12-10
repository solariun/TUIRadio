// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_decoders_adsb.cpp
//  Layer:  Tests (Library libtuiradio-decoders)
//
//  What this file does
//  -------------------
//  Self-checking test of the Mode S / ADS-B decoder (Adsb.h) and its
//  encoders (AdsbEncoders.h).  PASS / FAIL per check, nonzero exit on
//  failure:
//    - published frames, with the values their sources give ("The 1090 MHz
//      Riddle", Junzi Sun, 2021): 8D4840D6202CC371C32CE0576098 (KLM1023),
//      the CPR pair 8D40621D58C382D690C8AC2863A7 / 8D40621D58C386435CC412692AD6
//      (52.2572, 3.91937, 38 000 ft) globally and locally, the velocity
//      frames 8D485020994409940838175B284F (159.20 kt, 182.88°, -832 ft/min)
//      and 8DA05F219B06B6AF189400CBC33F (heading 243.98°, 375 kt TAS,
//      -2304 ft/min); the CRC remainder of each is 0;
//    - CRC-24: every single-bit error of a DF17 frame mended (not the DF);
//      two bad bits refused; DF11 with an interrogator code;
//    - Gillham: the decoder's exclusive-or cascade against an independent
//      Gray-code encoder over -1200 .. 126 700 ft; 25-ft steps; squawks;
//    - every encoder round trip: identification, airborne (baro, GNSS,
//      Gillham) and surface positions, velocity, air speed, status
//      (emergency), operational status, DF0/4/5/11/16/20/21, Comm-B ident;
//      address/parity replies only from aircraft already heard;
//    - CPR: global decoding against the encoder at many places (both
//      hemispheres, near the poles, across 180°), local from a reference;
//    - synthetic IQ: frames with random timing in noise at 2.0, 2.048, 2.4,
//      3.2, 8 and 20 MS/s, a carrier offset; the share decoded at several
//      SNRs; noise alone gives nothing; overlapping frames; NaN samples;
//    - the table: positions from pairs and from the receiver, trails,
//      distance and bearing, emergencies in the text, forgetting;
//    - AVR lines; the demo traffic; the CPU cost at 2.4 MS/s.
//
//  How it fits in
//  --------------
//  `make test` builds it with libtuiradio-decoders.
//
//  Contributing
//  ------------
//  Deterministic (fixed seeds).  Published vectors stay as they are.
// ============================================================================
#include "decoders/Adsb.h"
#include "decoders/AdsbEncoders.h"
#include "decoders/AdsbInfo.h"

#include <chrono>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <limits>
#include <set>
#include <string>
#include <vector>

namespace {

int g_failures = 0, g_checks = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    std::fflush(stdout);
}

bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

std::string str(const char* f, double a) {
    char b[128];
    std::snprintf(b, sizeof b, f, a);
    return b;
}

std::vector<std::uint8_t> hex(const char* h) {
    std::vector<std::uint8_t> v;
    for (std::size_t i = 0; h[i] && h[i + 1]; i += 2) {
        char b[3] = {h[i], h[i + 1], 0};
        v.push_back(static_cast<std::uint8_t>(std::strtoul(b, 0, 16)));
    }
    return v;
}

bool parse(const std::vector<std::uint8_t>& f, dec::ModeSMessage& m) { return dec::modesParse(&f[0], static_cast<int>(f.size() * 8), m); }

std::string frameKey(const std::vector<std::uint8_t>& f) {
    return std::string(f.begin(), f.end());
}

// Decodes IQ with the frames' first DF17 ones fed first by the stream itself.
std::set<std::string> decodeIq(const std::vector<std::complex<float> >& iq, double rate, dec::AdsbDecoder& d) {
    std::set<std::string> got;
    const std::size_t block = 16384;
    for (std::size_t at = 0; at < iq.size(); at += block) {
        d.processIq(&iq[at], std::min(block, iq.size() - at), rate, dec::kAdsbFrequency, dec::kAdsbFrequency);
        std::vector<dec::ModeSMessage> ms;
        d.takeMessages(ms);
        for (std::size_t i = 0; i < ms.size(); ++i) got.insert(std::string(ms[i].bytes, ms[i].bytes + ms[i].bits / 8));
    }
    return got;
}

// Random frames from a few aircraft: DF17 of every kind, then replies.
std::vector<dec::enc::ModeSBurst> traffic(double seconds, double amp, unsigned seed, int perSecond) {
    std::vector<dec::enc::ModeSBurst> v;
    unsigned s = seed;
    struct R {
        static double uni(unsigned& s) {
            s = s * 1664525u + 1013904223u;
            return (s >> 8) / 16777216.0;
        }
    };
    const std::uint32_t icaos[4] = {0x4840D6, 0x3C6589, 0xA05F21, 0x406A93};
    const int n = static_cast<int>(seconds * perSecond);
    for (int i = 0; i < n; ++i) {
        const std::uint32_t icao = icaos[i % 4];
        const double t = 0.002 + (i + 0.5 * R::uni(s)) / perSecond;  // (no overlap: at least 1/perSecond apart minus jitter)
        dec::enc::ModeSFrame f;
        switch ((i / 4) % 6) {
            case 0: f = dec::enc::adsbIdentification(icao, i % 4 == 0 ? "KLM1023" : "TEST" + std::to_string(i % 4), 0xA3); break;
            case 1: f = dec::enc::adsbAirbornePosition(icao, 52.0 + 0.1 * (i % 4), 4.5 + 0.2 * (i % 4), 30000 + 100 * (i % 7), (i / 24) % 2); break;
            case 2: f = dec::enc::adsbVelocity(icao, 400 + i % 50, (i * 7) % 360, ((i % 9) - 4) * 256); break;
            case 3: f = dec::enc::modesAllCall(icao); break;
            case 4: f = dec::enc::modesAltitudeReply(icao, 25000 + 25 * (i % 40), 4); break;
            default: f = dec::enc::modesIdentityReply(icao, 1000 + (i % 7), 5); break;
        }
        v.push_back(dec::enc::ModeSBurst(f, t, amp));
    }
    return v;
}

}  // namespace

int main() {
    using dec::ModeSMessage;
    // ------------------------------------------------------ published frames
    {
        std::vector<std::uint8_t> f = hex("8D4840D6202CC371C32CE0576098");
        check(dec::modesCrc(&f[0], 112) == 0 && dec::modesChecksum(&f[0], 112) == 0x576098, "CRC-24: KLM1023's parity 576098");
        ModeSMessage m;
        check(parse(f, m) && m.df == 17 && m.icao == 0x4840D6 && m.tc == 4 && m.callsign == "KLM1023" && m.category == 0xA0,
              "identification: 4840D6 KLM1023, TC 4, category A0", m.callsign);
    }
    {
        std::vector<std::uint8_t> e = hex("8D40621D58C382D690C8AC2863A7"), o = hex("8D40621D58C386435CC412692AD6");
        ModeSMessage me, mo;
        check(parse(e, me) && parse(o, mo) && dec::modesCrc(&e[0], 112) == 0 && dec::modesCrc(&o[0], 112) == 0, "CPR pair: parity holds");
        check(me.cprOdd == 0 && mo.cprOdd == 1 && me.cprLat == 93000 && me.cprLon == 51372 && mo.cprLat == 74158 && mo.cprLon == 50194,
              "CPR pair: the raw values 93000/51372 and 74158/50194", str("%.0f", me.cprLat) + " " + str("%.0f", me.cprLon));
        check(me.altitudeFt == 38000 && mo.altitudeFt == 38000, "CPR pair: altitude 38 000 ft", str("%.0f", me.altitudeFt));
        double lat, lon;
        check(dec::cprGlobal(me.cprLat, me.cprLon, mo.cprLat, mo.cprLon, false, lat, lon) && near(lat, 52.2572, 5e-5) && near(lon, 3.91937, 5e-5),
              "CPR global (even newest): 52.2572, 3.91937", str("%.6f", lat) + " " + str("%.6f", lon));
        check(dec::cprNL(52.2572) == 36, "NL(52.2572) = 36");
        dec::cprLocal(me.cprLat, me.cprLon, 0, 52.258, 3.918, false, lat, lon);
        check(near(lat, 52.2572, 5e-5) && near(lon, 3.91937, 5e-5), "CPR local from (52.258, 3.918): 52.2572, 3.91937",
              str("%.6f", lat) + " " + str("%.6f", lon));
        // through the decoder's table: odd first, then even (even newest)
        dec::AdsbDecoder d;
        check(d.feed(&o[0], 112, 10.0) && d.feed(&e[0], 112, 11.0), "CPR pair: fed to the decoder");
        dec::AdsbAircraft a;
        check(d.aircraft(0x40621D, a) && near(a.lat, 52.2572, 5e-5) && near(a.lon, 3.91937, 5e-5) && a.altitudeFt == 38000,
              "the table: the pair's position and altitude", str("%.6f", a.lat) + " " + str("%.6f", a.lon));
    }
    {
        std::vector<std::uint8_t> f = hex("8D485020994409940838175B284F");
        ModeSMessage m;
        check(parse(f, m) && dec::modesCrc(&f[0], 112) == 0 && near(m.groundSpeedKt, 159.20, 0.01) && near(m.trackDeg, 182.88, 0.01) &&
                  m.verticalRateFpm == -832,
              "velocity: 159.20 kt, track 182.88, -832 ft/min",
              str("%.2f", m.groundSpeedKt) + " " + str("%.2f", m.trackDeg) + " " + str("%.0f", m.verticalRateFpm));
        f = hex("8DA05F219B06B6AF189400CBC33F");
        ModeSMessage n;
        check(parse(f, n) && dec::modesCrc(&f[0], 112) == 0 && near(n.headingDeg, 243.98, 0.01) && n.airspeedKt == 375 && n.trueAirspeed &&
                  n.verticalRateFpm == -2304,
              "air speed: heading 243.98, 375 kt TAS, -2304 ft/min",
              str("%.2f", n.headingDeg) + " " + str("%.0f", n.airspeedKt) + " " + str("%.0f", n.verticalRateFpm));
    }
    // ------------------------------------------------------------- CRC-24
    {
        const std::vector<std::uint8_t> good = hex("8D4840D6202CC371C32CE0576098");
        int mended = 0;
        for (int b = 5; b < 112; ++b) {
            std::vector<std::uint8_t> f = good;
            f[static_cast<std::size_t>(b >> 3)] ^= static_cast<std::uint8_t>(0x80 >> (b & 7));
            if (dec::modesFixOneBit(&f[0], 112) == b && f == good) ++mended;
        }
        check(mended == 107, "one-bit repair: every one of the 107 bits after the DF", str("%.0f", mended));
        std::vector<std::uint8_t> f = good;
        f[0] ^= 0x08;  // (DF 17 -> 16)
        check(dec::modesFixOneBit(&f[0], 112) < 0, "one-bit repair: never in the DF's five bits");
        f = good;
        f[5] ^= 0x11;
        dec::AdsbDecoder d;
        check(!d.feed(&f[0], 112, 1.0), "two bad bits: refused");
        dec::enc::ModeSFrame all = dec::enc::modesAllCall(0x4840D6);
        check(d.feed(&all[0], 56, 1.0), "DF11 acquisition squitter (interrogator code 0) accepted");
        all[6] ^= 0x35;  // an interrogator code in the low bits of the parity
        check(!d.feed(&all[0], 56, 1.0), "DF11 with an interrogator code (II/SI) not taken (too easily faked by a misread DF17)");
    }
    // ------------------------------------------------- Gillham and squawks
    {
        int bad = 0, n = 0;
        for (int alt = -1200; alt <= 126700; alt += 100, ++n) {
            const int id = dec::enc::gillhamId13(alt);
            const double back = dec::modesAltitude13(static_cast<unsigned>(id));
            if (id < 0 || back != alt) {
                if (bad < 3) std::printf("   gillham %d -> %d -> %.0f\n", alt, id, back);
                ++bad;
            }
        }
        check(bad == 0 && n == 1280, "Gillham: 1280 altitudes from -1200 to 126 700 ft, encoded (Gray code) and decoded (cascade)",
              str("%.0f bad", bad));
        check(dec::modesGillham(0x0001) == -9999 && dec::modesGillham(0x1000) == -9999, "Gillham: D1 set or no C bit is not an altitude");
        int qbad = 0;
        for (int alt = -1000; alt <= 50175; alt += 25) {
            dec::enc::ModeSFrame f = dec::enc::modesAltitudeReply(0x123456, alt, 4);
            ModeSMessage m;
            if (!parse(f, m) || m.altitudeFt != alt) ++qbad;
        }
        check(qbad == 0, "25-ft altitudes (Q = 1) in DF4: -1000 .. 50 175 ft");
        int sbad = 0;
        for (int sq = 0; sq < 8 * 8 * 8 * 8; ++sq) {
            const int squawk = (sq >> 9 & 7) * 1000 + (sq >> 6 & 7) * 100 + (sq >> 3 & 7) * 10 + (sq & 7);
            if (dec::modesSquawk(dec::enc::squawkId13(squawk)) != squawk) ++sbad;
        }
        check(sbad == 0, "squawks: all 4096 codes round trip");
    }
    // ------------------------------------------------------ encoder round trips
    {
        ModeSMessage m;
        check(parse(dec::enc::adsbIdentification(0xABCDEF, "TEST12", 0xA5), m) && m.callsign == "TEST12" && m.category == 0xA5 && m.tc == 1 + 3,
              "identification: callsign and category A5", m.callsign);
        check(parse(dec::enc::adsbAirbornePosition(0xABCDEF, 10, 20, 35000, 1, 11, true), m) && m.altitudeFt == 35000 && m.cprOdd == 1,
              "airborne position: Gillham altitude (Q = 0)", str("%.0f", m.altitudeFt));
        check(parse(dec::enc::adsbAirbornePosition(0xABCDEF, 10, 20, 12000, 0, 20), m) && near(m.gnssAltitudeFt, 12000, 2) && !dec::adsbHas(m.altitudeFt),
              "airborne position: GNSS height (TC 20)", str("%.0f", m.gnssAltitudeFt));
        check(parse(dec::enc::adsbStatus(0xABCDEF, 1, 7700), m) && m.kind == dec::AdsbKind::Status && m.emergency == 1 && m.squawk == 7700,
              "status: emergency 1 with squawk 7700");
        check(parse(dec::enc::adsbOperational(0xABCDEF, 2), m) && m.adsbVersion == 2, "operational status: ADS-B version 2");
        check(parse(dec::enc::adsbSurfacePosition(0xABCDEF, 52.3, 4.76, 15, 270, 0), m) && m.onGround && near(m.groundSpeedKt, 15, 0.01) &&
                  near(m.trackDeg, 270, 1.5),
              "surface position: 15 kt, track 270, on the ground", str("%.3f", m.groundSpeedKt) + " " + str("%.1f", m.trackDeg));
        dec::AdsbDecoder d;
        dec::enc::ModeSFrame r = dec::enc::modesAltitudeReply(0xABCDEF, 4500, 4, true, 1);
        check(!d.feed(&r[0], 56, 1.0), "address/parity: a reply from an unknown aircraft is not kept");
        dec::enc::ModeSFrame id = dec::enc::adsbIdentification(0xABCDEF, "TEST12", 0xA3);
        d.feed(&id[0], 112, 1.0);
        check(d.feed(&r[0], 56, 2.0), "address/parity: kept once the aircraft was heard in DF17");
        dec::AdsbAircraft a;
        check(d.aircraft(0xABCDEF, a) && a.altitudeFt == 4500 && a.onGround, "DF4: Gillham 4500 ft, flight status on the ground");
        r = dec::enc::modesIdentityReply(0xABCDEF, 7600, 21);
        check(d.feed(&r[0], 112, 3.0) && d.aircraft(0xABCDEF, a) && a.squawk == 7600 && a.emergency == 4, "DF21: squawk 7600 = no communications");
        r = dec::enc::modesCommBIdent(0xABCDEF, 4600, "NEWCALL");
        check(d.feed(&r[0], 112, 4.0) && d.aircraft(0xABCDEF, a) && a.callsign == "NEWCALL" && a.altitudeFt == 4600, "DF20 Comm-B BDS 2,0: the callsign");
        r = dec::enc::modesAltitudeReply(0xABCDEF, 5000, 16);
        check(d.feed(&r[0], 112, 5.0) && d.aircraft(0xABCDEF, a) && a.altitudeFt == 5000, "DF16: altitude");
        r = dec::enc::modesAltitudeReply(0xABCDEF, 5100, 0);
        check(d.feed(&r[0], 56, 6.0) && d.aircraft(0xABCDEF, a) && a.altitudeFt == 5100, "DF0: altitude");
        std::string t;
        d.takeText(t);
        check(t.find("ABCDEF new aircraft") != std::string::npos && t.find("squawk 7600 - EMERGENCY no communications") != std::string::npos &&
                  t.find("NEWCALL: callsign") != std::string::npos,
              "text: the events (new aircraft, emergency squawk, callsign)", t);
    }
    // --------------------------------------------------------------- CPR
    {
        int bad = 0, n = 0;
        double worst = 0;
        for (double lat = -85; lat <= 85; lat += 7.3)
            for (double lon = -179.9; lon < 180; lon += 13.7) {
                int le, ln, lo, lno;
                dec::cprEncode(lat, lon, 0, false, le, ln);
                dec::cprEncode(lat, lon, 1, false, lo, lno);
                double a, b;
                ++n;
                if (!dec::cprGlobal(le, ln, lo, lno, true, a, b)) {
                    ++bad;
                    continue;
                }
                const double err = std::max(std::fabs(a - lat), std::fabs(std::fmod(b - lon + 540, 360) - 180));
                worst = std::max(worst, err);
                if (err > 0.001) ++bad;
                double c, e;
                dec::cprLocal(lo, lno, 1, lat + 0.8, lon - 0.9, false, c, e);
                if (std::fabs(c - lat) > 0.001 || std::fabs(std::fmod(e - lon + 540, 360) - 180) > 0.001) ++bad;
            }
        check(bad == 0, "CPR: global and local decoding at " + str("%.0f", n) + " places, both hemispheres, across 180",
              str("worst %.6f deg", worst));
        int le, ln;
        double a, b;
        dec::cprEncode(52.3, 4.76, 0, true, le, ln);
        dec::cprLocal(le, ln, 0, 52.0, 4.5, true, a, b);
        check(near(a, 52.3, 1e-4) && near(b, 4.76, 1e-4), "CPR surface: local from a reference 30 km away");
    }
    // ------------------------------------------------------- synthetic IQ
    {
        const double rates[6] = {2.0e6, 2.048e6, 2.4e6, 3.2e6, 8.0e6, 20.0e6};
        for (int k = 0; k < 6; ++k) {
            const double rate = rates[k];
            const std::vector<dec::enc::ModeSBurst> air = traffic(rate > 5e6 ? 0.5 : 2.0, 1.0, 11 + k, 400);
            // (2 and 2.048 MS/s: two samples a bit, so a frame half a sample off is read from the
            //  transitions alone; they need about 6 dB more: tested at 24 dB)
            const double snr = rate < 2.2e6 ? 24 : 18;
            const std::vector<std::complex<float> > iq = dec::enc::modesIq(air, rate, (rate > 5e6 ? 0.5 : 2.0) + 0.01, 1.0 / std::pow(10.0, snr / 20), 3 + k,
                                                                           k == 2 ? 30e3 : 0);
            dec::AdsbDecoder d;
            const std::set<std::string> got = decodeIq(iq, rate, d);
            int found = 0;
            for (std::size_t i = 0; i < air.size(); ++i) found += got.count(frameKey(air[i].frame)) ? 1 : 0;
            int wrong = 0;
            std::set<std::string> sent;
            for (std::size_t i = 0; i < air.size(); ++i) sent.insert(frameKey(air[i].frame));
            std::string wrongText;
            for (std::set<std::string>::const_iterator it = got.begin(); it != got.end(); ++it)
                if (!sent.count(*it)) {
                    ++wrong;
                    char b[4];
                    for (std::size_t q = 0; q < it->size(); ++q) {
                        std::snprintf(b, sizeof b, "%02X", static_cast<unsigned char>((*it)[q]));
                        wrongText += b;
                    }
                    wrongText += " ";
                }
            check(found >= static_cast<int>(air.size() * 0.995) && wrong == 0,
"IQ at " + str("%.3f", rate / 1e6) + " MS/s, " + str("%.0f dB", snr) + (k == 2 ? ", 30 kHz off" : "") + ": " + str("%.0f", found) + " of " +
                      str("%.0f", static_cast<double>(air.size())) + " frames, no false ones",
                  str("%.0f wrong ", wrong) + wrongText);
        }
        // the share decoded by SNR (per sample, A / noise RMS) at 2.4 MS/s
        std::string curve;
        double at14 = 0;
        for (int snr = 8; snr <= 18; snr += 2) {
            const std::vector<dec::enc::ModeSBurst> air = traffic(1.0, 1.0, 77, 400);
            const std::vector<std::complex<float> > iq = dec::enc::modesIq(air, 2.4e6, 1.01, 1.0 / std::pow(10.0, snr / 20.0), 99 + snr);
            dec::AdsbDecoder d;
            const std::set<std::string> got = decodeIq(iq, 2.4e6, d);
            int found = 0;
            for (std::size_t i = 0; i < air.size(); ++i) found += got.count(frameKey(air[i].frame)) ? 1 : 0;
            const double share = 100.0 * found / air.size();
            curve += str("%.0f dB: ", snr) + str("%.1f%%  ", share);
            if (snr == 14) at14 = share;
        }
        check(at14 >= 90, "IQ at 2.4 MS/s: 90% or more at 14 dB", curve);
        // noise alone
        std::vector<dec::enc::ModeSBurst> none;
        std::vector<std::complex<float> > noise = dec::enc::modesIq(none, 2.4e6, 3.0, 0.1, 5);
        dec::AdsbDecoder d;
        const std::set<std::string> got = decodeIq(noise, 2.4e6, d);
        check(got.empty() && d.aircraft().empty(), "3 s of noise: nothing", str("%.0f preambles tried", d.preambleCount()));
        // overlapping frames and NaN samples
        std::vector<dec::enc::ModeSBurst> two;
        two.push_back(dec::enc::ModeSBurst(dec::enc::adsbIdentification(0x111111, "ONE", 0xA3), 0.001, 1.0));
        two.push_back(dec::enc::ModeSBurst(dec::enc::adsbIdentification(0x222222, "TWO", 0xA3), 0.001 + 30e-6, 0.2));
        two.push_back(dec::enc::ModeSBurst(dec::enc::adsbIdentification(0x333333, "THREE", 0xA3), 0.004, 1.0));
        std::vector<std::complex<float> > iq = dec::enc::modesIq(two, 2.0e6, 0.006, 0.02, 8);
        iq[3000] = std::complex<float>(std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity());
        dec::AdsbDecoder o;
        decodeIq(iq, 2.0e6, o);
        dec::AdsbAircraft a;
        check(o.aircraft(0x111111, a) && o.aircraft(0x333333, a) && !o.aircraft(0x222222, a), "overlap: the strong frame wins, the weak one under it is not invented");
        // a rate too low
        dec::AdsbDecoder low;
        low.processIq(&iq[0], 1000, 1.0e6, 1090e6, 1090e6);
        check(low.status().info.find("2 MS/s") != std::string::npos, "1 MS/s: the status says 2 MS/s are needed");
    }
    // ------------------------------------------------------------ the table
    {
        dec::AdsbDecoder d;
        d.setHome(52.31, 4.76);
        const double lat = 52.5, lon = 5.1;
        dec::enc::ModeSFrame f = dec::enc::adsbAirbornePosition(0x4840D6, lat, lon, 20000, 1);
        d.feed(&f[0], 112, 100.0);
        dec::AdsbAircraft a;
        check(d.aircraft(0x4840D6, a) && near(a.lat, lat, 1e-4) && near(a.lon, lon, 1e-4) && a.positionFromHome,
              "one odd frame: decoded locally from the receiver");
        check(near(a.distanceKm, 32.5, 1.5) && near(a.bearingDeg, 47, 3), "distance and bearing from the receiver",
              str("%.1f km", a.distanceKm) + str(" %.0f deg", a.bearingDeg));
        d.setLocalFromHome(false);
        f = dec::enc::adsbAirbornePosition(0x3C6589, lat, lon, 20000, 0);
        d.feed(&f[0], 112, 100.0);
        check(d.aircraft(0x3C6589, a) && !dec::adsbHas(a.lat), "local decoding from home off: one frame gives no position");
        f = dec::enc::adsbAirbornePosition(0x3C6589, lat + 0.01, lon, 20000, 1);
        d.feed(&f[0], 112, 101.0);
        check(d.aircraft(0x3C6589, a) && near(a.lat, lat + 0.01, 1e-4) && !a.positionFromHome, "then an odd frame: the global position");
        for (int i = 0; i < 30; ++i) {
            f = dec::enc::adsbAirbornePosition(0x3C6589, lat + 0.01 + 0.01 * i, lon, 20000, i % 2);
            d.feed(&f[0], 112, 102.0 + i);
        }
        check(d.aircraft(0x3C6589, a) && a.trail.size() >= 30 && near(a.trail.back().lat, lat + 0.30, 1e-4), "the trail follows it",
              str("%.0f points", static_cast<double>(a.trail.size())));
        // a frame 500 km away a second later is not this aircraft
        f = dec::enc::adsbAirbornePosition(0x3C6589, lat - 4.5, lon, 20000, 0);
        d.feed(&f[0], 112, 133.0);
        check(d.aircraft(0x3C6589, a) && near(a.lat, lat + 0.30, 0.02), "an impossible jump is refused");
        f = dec::enc::adsbStatus(0x4840D6, 1, 7700);
        d.feed(&f[0], 112, 140.0);
        std::string t;
        d.takeText(t);
        check(d.aircraft(0x4840D6, a) && a.emergency == 1 && t.find("EMERGENCY general emergency") != std::string::npos, "an emergency: in the table and the text");
        check(d.feedAvr("*8D4840D6202CC371C32CE0576098;", 150.0) && d.aircraft(0x4840D6, a) && a.callsign == "KLM1023", "an AVR line");
        check(!d.feedAvr("*8D4840D6202CC371C32CE05761FF;", 151.0) && !d.feedAvr("*ZZ;", 151.0), "bad AVR lines refused");
        d.setForgetSeconds(60);
        std::vector<std::complex<float> > quiet(2400000, std::complex<float>(0.001f, 0));
        d.setTimestamp(300.0);
        d.processIq(&quiet[0], quiet.size(), 2.4e6, 1090e6, 1090e6);
        check(d.aircraft().empty(), "aircraft not heard for a minute leave the table");
    }
    // ------------------------------------------------------------- hostile
    {
        // 300 000 random frames (each with good parity, so every field is read) and
        // random magnitudes: nothing outside the 14 bytes, the table bounded, text clean
        dec::AdsbDecoder d;
        d.setMaxAircraft(100);
        d.setTrailLength(10);
        unsigned long long x = 88172645463325252ull;
        bool clean = true;
        for (int i = 0; i < 300000; ++i) {
            std::uint8_t f[14];
            for (int k = 0; k < 14; ++k) {
                x ^= x << 13;
                x ^= x >> 7;
                x ^= x << 17;
                f[k] = static_cast<std::uint8_t>(x >> 24);
            }
            f[0] = static_cast<std::uint8_t>((f[0] & 7) | ((i % 3 == 0 ? 17 : i % 3 == 1 ? 18 : 11) << 3));
            const int bits = (f[0] >> 3) == 11 ? 56 : 112;
            const std::uint32_t p = dec::modesChecksum(f, bits);
            f[bits / 8 - 3] = static_cast<std::uint8_t>(p >> 16);
            f[bits / 8 - 2] = static_cast<std::uint8_t>(p >> 8);
            f[bits / 8 - 1] = static_cast<std::uint8_t>(p);
            d.feed(f, bits, i * 0.001);
        }
        std::string t;
        d.takeText(t);
        for (std::size_t i = 0; i < t.size(); ++i) {
            const unsigned char c = static_cast<unsigned char>(t[i]);
            clean = clean && (c == '\n' || c >= 0x20) && c != 0x7f;
        }
        const std::vector<dec::AdsbAircraft> all = d.aircraft();
        bool trails = true;
        for (std::size_t i = 0; i < all.size(); ++i) trails = trails && all[i].trail.size() <= 10;
        check(all.size() <= 100 && trails && clean && d.messages().size() <= 500, "300 000 random frames: the table, trails and messages bounded, the text clean",
              str("%.0f aircraft", static_cast<double>(all.size())));
        std::vector<std::complex<float> > junk(1 << 18);
        for (std::size_t i = 0; i < junk.size(); ++i) {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            junk[i] = std::complex<float>(static_cast<float>(static_cast<int>(x & 0xffff) - 32768) * (i % 1000 == 0 ? 1e30f : 1.0f), (x >> 40) & 1 ? 1e-30f : -5.0f);
        }
        dec::AdsbDecoder e;
        e.processIq(&junk[0], junk.size(), 2.4e6, 0, 0);
        e.processIq(&junk[0], junk.size(), 1e300, 0, 0);
        e.processIq(&junk[0], junk.size(), std::numeric_limits<double>::quiet_NaN(), 0, 0);
        check(true, "random and extreme IQ, absurd rates: no crash");
    }
    // ------------------------------------------------- demo traffic and CPU
    {
        const std::vector<dec::enc::ModeSBurst> air = dec::enc::adsbDemoTraffic(0, 6, 1);
        const std::vector<std::complex<float> > iq = dec::enc::modesIq(air, 2.4e6, 6.5, 0.02, 4);
        dec::AdsbDecoder d;
        d.setHome(52.31, 4.76);
        const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
        decodeIq(iq, 2.4e6, d);
        const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        const std::vector<dec::AdsbAircraft> all = d.aircraft();
        int named = 0, placed = 0;
        for (std::size_t i = 0; i < all.size(); ++i) {
            named += all[i].callsign.empty() ? 0 : 1;
            placed += dec::adsbHas(all[i].lat) ? 1 : 0;
        }
        check(all.size() == 6 && named == 6 && placed == 6, "the demo traffic: six aircraft, named and placed",
              str("%.0f aircraft", static_cast<double>(all.size())) + str(", %.0f named", named) + str(", %.0f placed", placed));
        check(s / 6.5 < 0.5, "CPU at 2.4 MS/s: " + str("%.1f%% of a core", 100 * s / 6.5));
    }
    {  // what the dashboard says of an aircraft (AdsbInfo)
        check(std::string(dec::adsbAirline("BAW15")) == "British Airways" && std::string(dec::adsbAirline("AAL1")) == "American Airlines" &&
                  std::string(dec::adsbAirline("WZZ123")) == "Wizz Air",
              "airline: first, middle and last of the table");
        check(std::string(dec::adsbAirline("PHABC")) == "" && std::string(dec::adsbAirline("XYZ12")) == "" && dec::adsbDesignator("PKAR23") == "" &&
                  dec::adsbDesignator("KLM1") == "KLM" && dec::adsbDesignator("") == "",
              "airline: registrations and unknown designators give none");
        check(dec::adsbMilitary(0xAE1234, "") && dec::adsbMilitary(0x400000, "RRR4501") && !dec::adsbMilitary(0x400000, "BAW15") &&
                  !dec::adsbMilitary(0xADF7C7, "RR"),
              "military: the US block and callsign prefixes");
        check(std::string(dec::adsbSquawkMeaning(7700)) == "emergency" && std::string(dec::adsbSquawkMeaning(7500)) == "hijack" &&
                  std::string(dec::adsbSquawkMeaning(1200)) == "VFR" && std::string(dec::adsbSquawkMeaning(1234)) == "",
              "squawk meanings");
        dec::AdsbAircraft a;
        check(dec::adsbPhase(a) == dec::AdsbPhase::Unknown, "phase: nothing known");
        a.altitudeFt = 5000;
        a.verticalRateFpm = -1200;
        check(dec::adsbPhase(a) == dec::AdsbPhase::Descending, "phase: descending");
        a.verticalRateFpm = 100;
        check(dec::adsbPhase(a) == dec::AdsbPhase::Level, "phase: level");
        a.onGround = true;
        check(dec::adsbPhase(a) == dec::AdsbPhase::Ground, "phase: on the ground");
        a.onGround = false;
        double minutes = 0, closest = 0;
        // 30 km due north of the receiver (bearing 0), flying south at 324 kt (600 km/h): overhead in 3 min.
        a.lat = 1;
        a.lon = 0;
        a.distanceKm = 30;
        a.bearingDeg = 0;
        a.groundSpeedKt = 600 / 1.852;
        a.trackDeg = 180;
        check(dec::adsbClosestApproach(a, minutes, closest) && std::fabs(minutes - 3) < 0.01 && closest < 0.01,
              "closest approach: straight at the receiver", str("%.2f min", minutes) + str(" %.2f km", closest));
        a.trackDeg = 150;  // 30 degrees off: passes 15 km away after 26 km
        check(dec::adsbClosestApproach(a, minutes, closest) && std::fabs(closest - 15) < 0.01 && std::fabs(minutes - 2.598) < 0.01,
              "closest approach: passing to one side", str("%.2f min", minutes) + str(" %.2f km", closest));
        a.trackDeg = 0;
        check(!dec::adsbClosestApproach(a, minutes, closest), "closest approach: flying away gives none");
        a.trackDeg = 180;
        a.groundSpeedKt = 20;
        check(!dec::adsbClosestApproach(a, minutes, closest), "closest approach: too slow gives none");
        a.squawk = 7600;
        check(dec::adsbEmergency(a), "emergency by squawk");
    }
    std::printf("%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
