// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/AdsbEncoders.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The frame builders and the pulse synthesiser of AdsbEncoders.h:
//
//      dec::enc::ModeSFrame f = dec::enc::adsbVelocity(0x485020, 159.2, 182.88, -832);
//
//  How it fits in
//  --------------
//  Uses Adsb.h for the CRC and CPR; standard library only.
//
//  Contributing
//  ------------
//  The field positions are the parser's (Adsb.cpp); change both together.
// ============================================================================
#include "AdsbEncoders.h"

#include <cmath>
#include <cstring>

#include "Adsb.h"

namespace dec {
namespace enc {

namespace {

const double kPi = 3.14159265358979323846;

// Writes v into bits first..last (1 = the top bit of byte 0).
void put(ModeSFrame& f, int first, int last, unsigned v) {
    for (int b = last; b >= first; --b, v >>= 1) {
        const std::size_t i = static_cast<std::size_t>((b - 1) >> 3);
        const std::uint8_t mask = static_cast<std::uint8_t>(0x80 >> ((b - 1) & 7));
        if (v & 1) f[i] |= mask;
        else f[i] &= static_cast<std::uint8_t>(~mask);
    }
}

// Appends the parity: the CRC, XORed with `address` (0 for DF11/17/18).
void finish(ModeSFrame& f, std::uint32_t address) {
    const int bits = static_cast<int>(f.size() * 8);
    const std::uint32_t p = modesChecksum(&f[0], bits) ^ address;
    put(f, bits - 23, bits, p & 0xFFFFFF);
}

ModeSFrame es(std::uint32_t icao, int ca) {
    ModeSFrame f(14, 0);
    put(f, 1, 5, 17);
    put(f, 6, 8, static_cast<unsigned>(ca & 7));
    put(f, 9, 32, icao & 0xFFFFFF);
    return f;
}

unsigned charCode(char c) {
    if (c >= 'A' && c <= 'Z') return static_cast<unsigned>(c - 'A' + 1);
    if (c >= 'a' && c <= 'z') return static_cast<unsigned>(c - 'a' + 1);
    if (c >= '0' && c <= '9') return static_cast<unsigned>(c - '0' + 48);
    return 32;
}

unsigned ac12(double alt, bool gillham) {
    if (gillham) {
        const int g = gillhamId13(alt);
        if (g < 0) return 0;
        // drop M (bit 6 of the 13): the 12-bit form
        const unsigned u = static_cast<unsigned>(g);
        return ((u >> 1) & 0xFC0) | (u & 0x3F);
    }
    const long n = static_cast<long>(std::floor((alt + 1000) / 25 + 0.5));
    if (n < 0 || n > 2047) return 0;
    const unsigned un = static_cast<unsigned>(n);
    return ((un >> 4) << 5) | 0x10 | (un & 0xF);
}

unsigned ac13(double alt, bool gillham) {
    if (gillham) {
        const int g = gillhamId13(alt);
        return g < 0 ? 0 : static_cast<unsigned>(g);
    }
    const long n = static_cast<long>(std::floor((alt + 1000) / 25 + 0.5));
    if (n < 0 || n > 2047) return 0;
    const unsigned un = static_cast<unsigned>(n);
    return ((un >> 5) << 7) | (((un >> 4) & 1) << 5) | 0x10 | (un & 0xF);
}

// 0xABCD (octal digits in nibbles) to the 13 identity bits.
unsigned modeAToId13(unsigned a) {
    unsigned id = 0;
    if (a & 0x0010) id |= 0x1000;  // C1
    if (a & 0x1000) id |= 0x0800;  // A1
    if (a & 0x0020) id |= 0x0400;  // C2
    if (a & 0x2000) id |= 0x0200;  // A2
    if (a & 0x0040) id |= 0x0100;  // C4
    if (a & 0x4000) id |= 0x0080;  // A4
    if (a & 0x0100) id |= 0x0020;  // B1
    if (a & 0x0001) id |= 0x0010;  // D1
    if (a & 0x0200) id |= 0x0008;  // B2
    if (a & 0x0002) id |= 0x0004;  // D2
    if (a & 0x0400) id |= 0x0002;  // B4
    if (a & 0x0004) id |= 0x0001;  // D4
    return id;
}

// Deterministic Gaussian noise (xorshift + Box-Muller).
class Noise {
public:
    explicit Noise(unsigned seed) : s_(seed ? seed * 2654435761ull : 88172645463325252ull), have_(false), spare_(0) {}
    double uniform() {
        s_ ^= s_ << 13;
        s_ ^= s_ >> 7;
        s_ ^= s_ << 17;
        return ((s_ >> 11) + 0.5) / 9007199254740992.0;
    }
    double gauss() {
        if (have_) {
            have_ = false;
            return spare_;
        }
        const double u = uniform(), v = uniform();
        const double r = std::sqrt(-2 * std::log(u));
        spare_ = r * std::sin(2 * kPi * v);
        have_ = true;
        return r * std::cos(2 * kPi * v);
    }

private:
    unsigned long long s_;
    bool have_;
    double spare_;
};

}  // namespace

int gillhamId13(double altitudeFt) {
    const long n = static_cast<long>(std::floor((altitudeFt + 1200) / 100 + 0.5));  // 0 = -1200 ft
    if (n < 0 || n > 1279) return -1;
    const unsigned n500 = static_cast<unsigned>(n / 5);
    unsigned n100 = static_cast<unsigned>(n % 5);
    if (n500 & 1) n100 = 4 - n100;  // reflected in odd 500-ft steps
    const unsigned gray = n500 ^ (n500 >> 1);  // D2 D4 A1 A2 A4 B1 B2 B4 (D2 the top)
    unsigned a = 0;
    static const unsigned grayBits[8] = {0x0002, 0x0004, 0x1000, 0x2000, 0x4000, 0x0100, 0x0200, 0x0400};
    for (int i = 0; i < 8; ++i)
        if (gray & (0x80u >> i)) a |= grayBits[i];
    static const unsigned cCode[5] = {0x0040, 0x0060, 0x0020, 0x0030, 0x0010};  // C4; C2 C4; C2; C1 C2; C1
    a |= cCode[n100];
    return static_cast<int>(modeAToId13(a));
}

unsigned squawkId13(int squawk) {
    const unsigned a = static_cast<unsigned>((squawk / 1000 % 10 & 7) << 12 | (squawk / 100 % 10 & 7) << 8 | (squawk / 10 % 10 & 7) << 4 | (squawk % 10 & 7));
    return modeAToId13(a);
}

ModeSFrame adsbIdentification(std::uint32_t icao, const std::string& callsign, int category, int ca) {
    ModeSFrame f = es(icao, ca);
    const int set = (category >> 4) & 0xF;  // A..D
    const int tc = set >= 0xA && set <= 0xD ? 14 - set : 4;
    put(f, 33, 37, static_cast<unsigned>(tc));
    put(f, 38, 40, static_cast<unsigned>(category & 7));
    for (int i = 0; i < 8; ++i) put(f, 41 + 6 * i, 46 + 6 * i, i < static_cast<int>(callsign.size()) ? charCode(callsign[static_cast<std::size_t>(i)]) : 32);
    finish(f, 0);
    return f;
}

ModeSFrame adsbAirbornePosition(std::uint32_t icao, double lat, double lon, double altitudeFt, int odd, int tc, bool gillham) {
    ModeSFrame f = es(icao, 5);
    put(f, 33, 37, static_cast<unsigned>(tc));
    if (tc >= 20) put(f, 41, 52, static_cast<unsigned>(std::max(0.0, std::floor(altitudeFt * 0.3048 + 0.5))));
    else put(f, 41, 52, ac12(altitudeFt, gillham));
    int la, lo;
    cprEncode(lat, lon, odd, false, la, lo);
    put(f, 54, 54, odd ? 1u : 0u);
    put(f, 55, 71, static_cast<unsigned>(la));
    put(f, 72, 88, static_cast<unsigned>(lo));
    finish(f, 0);
    return f;
}

ModeSFrame adsbSurfacePosition(std::uint32_t icao, double lat, double lon, double speedKt, double trackDeg, int odd) {
    ModeSFrame f = es(icao, 4);
    put(f, 33, 37, 7);
    // the movement code: the nearest step at or below the speed
    unsigned mov = 1;
    if (speedKt >= 175) mov = 124;
    else if (speedKt > 0) {
        static const unsigned lb[7] = {2, 9, 13, 39, 94, 109, 124};
        static const double kts[7] = {0.125, 1, 2, 15, 70, 100, 175};
        static const double step[6] = {0.125, 0.25, 0.5, 1, 2, 5};
        for (int i = 0; i < 6; ++i)
            if (speedKt < kts[i + 1]) {
                mov = lb[i] + static_cast<unsigned>(std::floor((speedKt - kts[i]) / step[i] + 0.5));
                break;
            }
    }
    put(f, 38, 44, mov);
    put(f, 45, 45, 1);
    put(f, 46, 52, static_cast<unsigned>(std::floor(std::fmod(trackDeg + 360, 360) * 128 / 360 + 0.5)) & 127);
    int la, lo;
    cprEncode(lat, lon, odd, true, la, lo);
    put(f, 54, 54, odd ? 1u : 0u);
    put(f, 55, 71, static_cast<unsigned>(la));
    put(f, 72, 88, static_cast<unsigned>(lo));
    finish(f, 0);
    return f;
}

namespace {
void verticalRate(ModeSFrame& f, double fpm, bool gnss) {
    put(f, 68, 68, gnss ? 0u : 1u);
    put(f, 69, 69, fpm < 0 ? 1u : 0u);
    put(f, 70, 78, static_cast<unsigned>(std::min(510.0, std::floor(std::fabs(fpm) / 64 + 0.5))) + 1);
}
}  // namespace

ModeSFrame adsbVelocity(std::uint32_t icao, double speedKt, double trackDeg, double verticalFpm) {
    ModeSFrame f = es(icao, 5);
    put(f, 33, 37, 19);
    put(f, 38, 40, 1);
    const double vx = speedKt * std::sin(trackDeg * kPi / 180), vy = speedKt * std::cos(trackDeg * kPi / 180);
    put(f, 46, 46, vx < 0 ? 1u : 0u);
    put(f, 47, 56, static_cast<unsigned>(std::min(1022.0, std::floor(std::fabs(vx) + 0.5))) + 1);
    put(f, 57, 57, vy < 0 ? 1u : 0u);
    put(f, 58, 67, static_cast<unsigned>(std::min(1022.0, std::floor(std::fabs(vy) + 0.5))) + 1);
    verticalRate(f, verticalFpm, false);
    finish(f, 0);
    return f;
}

ModeSFrame adsbAirspeed(std::uint32_t icao, double headingDeg, double airspeedKt, bool tas, double verticalFpm) {
    ModeSFrame f = es(icao, 5);
    put(f, 33, 37, 19);
    put(f, 38, 40, 3);
    put(f, 46, 46, 1);
    put(f, 47, 56, static_cast<unsigned>(std::floor(std::fmod(headingDeg + 360, 360) * 1024 / 360 + 0.5)) & 1023);
    put(f, 57, 57, tas ? 1u : 0u);
    put(f, 58, 67, static_cast<unsigned>(std::min(1022.0, std::floor(airspeedKt + 0.5))) + 1);
    verticalRate(f, verticalFpm, false);
    finish(f, 0);
    return f;
}

ModeSFrame adsbStatus(std::uint32_t icao, int emergency, int squawk) {
    ModeSFrame f = es(icao, 5);
    put(f, 33, 37, 28);
    put(f, 38, 40, 1);
    put(f, 41, 43, static_cast<unsigned>(emergency & 7));
    put(f, 44, 56, squawkId13(squawk));
    finish(f, 0);
    return f;
}

ModeSFrame adsbOperational(std::uint32_t icao, int version) {
    ModeSFrame f = es(icao, 5);
    put(f, 33, 37, 31);
    put(f, 73, 75, static_cast<unsigned>(version & 7));
    finish(f, 0);
    return f;
}

ModeSFrame modesAllCall(std::uint32_t icao, int ca) {
    ModeSFrame f(7, 0);
    put(f, 1, 5, 11);
    put(f, 6, 8, static_cast<unsigned>(ca & 7));
    put(f, 9, 32, icao & 0xFFFFFF);
    finish(f, 0);
    return f;
}

ModeSFrame modesAltitudeReply(std::uint32_t icao, double altitudeFt, int df, bool gillham, int fs) {
    ModeSFrame f(static_cast<std::size_t>(modesBits(df) / 8), 0);
    put(f, 1, 5, static_cast<unsigned>(df));
    if (df == 4 || df == 20) put(f, 6, 8, static_cast<unsigned>(fs & 7));
    put(f, 20, 32, ac13(altitudeFt, gillham));
    finish(f, icao & 0xFFFFFF);
    return f;
}

ModeSFrame modesIdentityReply(std::uint32_t icao, int squawk, int df, int fs) {
    ModeSFrame f(static_cast<std::size_t>(modesBits(df) / 8), 0);
    put(f, 1, 5, static_cast<unsigned>(df));
    put(f, 6, 8, static_cast<unsigned>(fs & 7));
    put(f, 20, 32, squawkId13(squawk));
    finish(f, icao & 0xFFFFFF);
    return f;
}

ModeSFrame modesCommBIdent(std::uint32_t icao, double altitudeFt, const std::string& callsign) {
    ModeSFrame f(14, 0);
    put(f, 1, 5, 20);
    put(f, 20, 32, ac13(altitudeFt, false));
    put(f, 33, 40, 0x20);
    for (int i = 0; i < 8; ++i) put(f, 41 + 6 * i, 46 + 6 * i, i < static_cast<int>(callsign.size()) ? charCode(callsign[static_cast<std::size_t>(i)]) : 32);
    finish(f, icao & 0xFFFFFF);
    return f;
}

std::vector<std::complex<float> > modesIq(const std::vector<ModeSBurst>& bursts, double rate, double seconds, double noise, unsigned seed,
                                          double offsetHz) {
    const std::size_t n = rate > 0 && seconds > 0 ? static_cast<std::size_t>(seconds * rate) : 0;
    std::vector<float> env(n, 0.0f);
    // each pulse adds amplitude x (the share of each sample's time it covers)
    struct Pulse {
        static void add(std::vector<float>& e, double rate, double t0, double t1, double amp) {
            const double a = t0 * rate, b = t1 * rate;
            long i0 = static_cast<long>(std::floor(a)), i1 = static_cast<long>(std::floor(b));
            for (long i = std::max(0L, i0); i <= i1 && i < static_cast<long>(e.size()); ++i) {
                const double lo = std::max(a, static_cast<double>(i)), hi = std::min(b, static_cast<double>(i + 1));
                if (hi > lo) e[static_cast<std::size_t>(i)] += static_cast<float>(amp * (hi - lo));
            }
        }
    };
    for (std::size_t k = 0; k < bursts.size(); ++k) {
        const ModeSBurst& b = bursts[k];
        const double t = b.start, us = 1e-6;
        static const double pre[4] = {0, 1.0, 3.5, 4.5};
        for (int p = 0; p < 4; ++p) Pulse::add(env, rate, t + pre[p] * us, t + (pre[p] + 0.5) * us, b.amplitude);
        const int bits = static_cast<int>(b.frame.size() * 8);
        for (int i = 0; i < bits; ++i) {
            const bool one = (b.frame[static_cast<std::size_t>(i >> 3)] >> (7 - (i & 7))) & 1;
            const double s = t + (8 + i + (one ? 0 : 0.5)) * us;
            Pulse::add(env, rate, s, s + 0.5 * us, b.amplitude);
        }
    }
    std::vector<std::complex<float> > iq(n);
    Noise g(seed);
    const double sigma = noise / std::sqrt(2.0);
    for (std::size_t i = 0; i < n; ++i) {
        const double ph = 2 * kPi * offsetHz * static_cast<double>(i) / rate + 0.7;
        iq[i] = std::complex<float>(static_cast<float>(env[i] * std::cos(ph) + sigma * g.gauss()),
                                    static_cast<float>(env[i] * std::sin(ph) + sigma * g.gauss()));
    }
    return iq;
}

std::vector<ModeSBurst> adsbDemoTraffic(double t0, double seconds, unsigned seed) {
    struct Plane {
        std::uint32_t icao;
        const char* call;
        int category;
        double lat, lon, alt, speed, track, vr;
        int squawk;
    };
    // Around Schiphol (52.31 N, 4.76 E): arrivals, departures, overflights.
    static const Plane planes[] = {
        {0x4840D6, "KLM1023", 0xA3, 52.45, 4.20, 38000, 450, 95, 0, 1000},
        {0x484CB8, "KLM65T", 0xA3, 52.20, 4.95, 6500, 250, 300, -1200, 2312},
        {0x3C6589, "DLH4XY", 0xA3, 52.62, 5.30, 24000, 420, 230, 1500, 3411},
        {0x406A93, "BAW432", 0xA5, 52.05, 4.30, 31000, 470, 60, 0, 6211},
        {0x4CA2B5, "RYR8KW", 0xA3, 52.35, 5.60, 12000, 300, 260, -800, 7700},
        {0x485F31, "PHLIFE", 0xA7, 52.30, 4.80, 1500, 120, 140, 0, 7000},
    };
    const int count = static_cast<int>(sizeof planes / sizeof planes[0]);
    std::vector<ModeSBurst> out;
    Noise rnd(seed);
    for (int p = 0; p < count; ++p) {
        const Plane& pl = planes[p];
        const double amp = 0.35 + 0.6 * (p % 3) / 2.0;
        for (double t = 0.05 * p; t < seconds; t += 0.5) {
            const double when = t0 + t;
            // dead reckoning from the start
            const double km = pl.speed * 1.852 * when / 3600;
            const double lat = pl.lat + km * std::cos(pl.track * kPi / 180) / 110.574;
            const double lon = pl.lon + km * std::sin(pl.track * kPi / 180) / (111.32 * std::cos(pl.lat * kPi / 180));
            const double alt = std::max(500.0, pl.alt + pl.vr * when / 60);
            const int slot = static_cast<int>(std::floor(when * 2 + 0.5)) % 10;
            ModeSFrame f;
            if (slot == 0) f = adsbIdentification(pl.icao, pl.call, pl.category);
            else if (slot == 1 || slot == 5) f = adsbVelocity(pl.icao, pl.speed, pl.track, pl.vr);
            else if (slot == 2 || slot == 6 || slot == 8) f = adsbAirbornePosition(pl.icao, lat, lon, alt, 0);
            else if (slot == 3 || slot == 7 || slot == 9) f = adsbAirbornePosition(pl.icao, lat, lon, alt, 1);
            else f = pl.squawk == 7700 ? adsbStatus(pl.icao, 1, pl.squawk) : modesIdentityReply(pl.icao, pl.squawk, 5);
            out.push_back(ModeSBurst(f, t + 0.003 * rnd.uniform(), amp));
            if (slot == 4) out.push_back(ModeSBurst(modesAltitudeReply(pl.icao, alt, 4), t + 0.2 + 0.003 * rnd.uniform(), amp));
        }
    }
    return out;
}

}  // namespace enc
}  // namespace dec
