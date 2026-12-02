// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Adsb.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The Mode S / ADS-B receiver of Adsb.h: the 1090 MHz demodulator (pulse
//  position, any rate from 2 MS/s), CRC-24 with one-bit repair, the message
//  fields (DF0/4/5/11/16/17/18/20/21), CPR position decoding, Gillham
//  altitudes, squawks, and the aircraft table with trails.
//
//      dec::AdsbDecoder a;
//      a.processIq(iq, n, 2.4e6, 1090e6, 1090e6);
//
//  How it fits in
//  --------------
//  Implements dec::AdsbDecoder (Adsb.h); standard library only.  The field
//  layouts and worked examples follow "The 1090 MHz Riddle" (Junzi Sun,
//  2021, CC BY-SA 4.0) and ICAO Annex 10 Vol. IV / DO-260B; the Gillham
//  (Mode C) conversion is the usual cascade of exclusive-ors over the
//  500-ft Gray code and the 100-ft five-cycle code.
//
//  Contributing
//  ------------
//  Every length and index from a frame is fixed by its DF, so no field can
//  reach outside the 14 bytes; keep it that way.  Tables are bounded
//  (setMaxAircraft, setMaxMessages, setTrailLength).  Strict C++11.
// ============================================================================
#include "Adsb.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <limits>
#include <map>

namespace dec {

namespace {

const double kNaN = std::numeric_limits<double>::quiet_NaN();
const double kPi = 3.14159265358979323846;

// Bits counted as in the literature: 1 = the first (most significant) bit of byte 0.
unsigned bitsOf(const std::uint8_t* m, int first, int last) {
    unsigned v = 0;
    for (int b = first; b <= last; ++b) v = (v << 1) | ((m[(b - 1) >> 3] >> (7 - ((b - 1) & 7))) & 1u);
    return v;
}

double positiveMod(double a, double b) {
    double r = std::fmod(a, b);
    if (r < 0) r += b;
    return r;
}

double wrap180(double lon) {
    lon = positiveMod(lon + 180.0, 360.0) - 180.0;
    return lon;
}

std::string fmt(const char* f, double v) {
    char b[64];
    std::snprintf(b, sizeof b, f, v);
    return b;
}

// The 6-bit characters of identification frames: A-Z, space, 0-9 (others invalid: 0).
char aisChar(unsigned c) {
    if (c >= 1 && c <= 26) return static_cast<char>('A' + c - 1);
    if (c == 32) return ' ';
    if (c >= 48 && c <= 57) return static_cast<char>('0' + c - 48);
    return 0;
}

// 8 characters from bit `first` on; false when one is not A-Z, 0-9 or space.
bool callsignAt(const std::uint8_t* m, int first, std::string& out) {
    std::string s;
    for (int i = 0; i < 8; ++i) {
        const char c = aisChar(bitsOf(m, first + 6 * i, first + 6 * i + 5));
        if (!c) return false;
        s += c;
    }
    while (!s.empty() && s[s.size() - 1] == ' ') s.erase(s.size() - 1);
    while (!s.empty() && s[0] == ' ') s.erase(0, 1);
    out = s;
    return true;
}

// Ground speed of a surface position's movement field (knots; NaN unknown).
double surfaceSpeed(unsigned mov) {
    if (mov == 0 || mov > 124) return kNaN;
    if (mov == 1) return 0;
    if (mov == 124) return 175;
    static const unsigned lb[7] = {2, 9, 13, 39, 94, 109, 124};
    static const double kts[7] = {0.125, 1, 2, 15, 70, 100, 175};
    static const double step[6] = {0.125, 0.25, 0.5, 1, 2, 5};
    int i = 1;
    while (i < 7 && lb[i] <= mov) ++i;
    return kts[i - 1] + (mov - lb[i - 1]) * step[i - 1];
}

// The syndromes of single-bit errors (bit index for each remainder).
struct Syndromes {
    std::map<std::uint32_t, int> at112, at56;
    Syndromes() {
        for (int len = 56; len <= 112; len += 56) {
            for (int j = 5; j < len; ++j) {
                std::uint8_t e[14];
                std::memset(e, 0, sizeof e);
                e[j >> 3] = static_cast<std::uint8_t>(0x80 >> (j & 7));
                (len == 112 ? at112 : at56)[modesCrc(e, len)] = j;
            }
        }
    }
};
const Syndromes& syndromes() {
    static const Syndromes s;
    return s;
}

}  // namespace

// ------------------------------------------------------------------- bits --

std::uint32_t modesChecksum(const std::uint8_t* msg, int bits) {
    const int n = bits / 8 - 3;
    std::uint32_t crc = 0;
    for (int i = 0; i < n; ++i) {
        crc ^= static_cast<std::uint32_t>(msg[i]) << 16;
        for (int k = 0; k < 8; ++k) {
            crc <<= 1;
            if (crc & 0x1000000u) crc ^= 0x1FFF409u;
        }
    }
    return crc & 0xFFFFFFu;
}

std::uint32_t modesCrc(const std::uint8_t* msg, int bits) {
    const int n = bits / 8;
    const std::uint32_t parity = (static_cast<std::uint32_t>(msg[n - 3]) << 16) | (static_cast<std::uint32_t>(msg[n - 2]) << 8) | msg[n - 1];
    return modesChecksum(msg, bits) ^ parity;
}

int modesBits(int df) { return df >= 16 ? 112 : 56; }

int modesFixOneBit(std::uint8_t* msg, int bits) {
    const std::uint32_t r = modesCrc(msg, bits);
    if (r == 0) return -1;
    const std::map<std::uint32_t, int>& t = bits == 112 ? syndromes().at112 : syndromes().at56;
    std::map<std::uint32_t, int>::const_iterator it = t.find(r);
    if (it == t.end()) return -1;
    msg[it->second >> 3] ^= static_cast<std::uint8_t>(0x80 >> (it->second & 7));
    return it->second;
}

int modesGillham(unsigned a) {
    // a: 0xABCD, A4 = 0x4000 ... D1 = 0x0001.  D1 set or no C bit: not an altitude.
    if ((a & 0xFFFF8889u) != 0 || (a & 0x0070u) == 0) return -9999;
    unsigned hundreds = 0, fives = 0;
    if (a & 0x0010u) hundreds ^= 7;  // C1
    if (a & 0x0020u) hundreds ^= 3;  // C2
    if (a & 0x0040u) hundreds ^= 1;  // C4
    if ((hundreds & 5) == 5) hundreds ^= 2;  // the five-cycle code: 7 -> 5, 5 -> 7
    if (hundreds > 5) return -9999;
    if (a & 0x0002u) fives ^= 0xFF;  // D2
    if (a & 0x0004u) fives ^= 0x7F;  // D4
    if (a & 0x1000u) fives ^= 0x3F;  // A1
    if (a & 0x2000u) fives ^= 0x1F;  // A2
    if (a & 0x4000u) fives ^= 0x0F;  // A4
    if (a & 0x0100u) fives ^= 0x07;  // B1
    if (a & 0x0200u) fives ^= 0x03;  // B2
    if (a & 0x0400u) fives ^= 0x01;  // B4
    if (fives & 1) hundreds = 6 - hundreds;  // the 100-ft code runs backwards in odd 500-ft steps
    return static_cast<int>(fives * 5 + hundreds) - 13;
}

namespace {

// The 13 identity bits (C1 A1 C2 A2 C4 A4 X B1 D1 B2 D2 B4 D4) as 0xABCD.
unsigned id13ToModeA(unsigned id) {
    unsigned a = 0;
    if (id & 0x1000) a |= 0x0010;  // C1
    if (id & 0x0800) a |= 0x1000;  // A1
    if (id & 0x0400) a |= 0x0020;  // C2
    if (id & 0x0200) a |= 0x2000;  // A2
    if (id & 0x0100) a |= 0x0040;  // C4
    if (id & 0x0080) a |= 0x4000;  // A4
    if (id & 0x0020) a |= 0x0100;  // B1
    if (id & 0x0010) a |= 0x0001;  // D1
    if (id & 0x0008) a |= 0x0200;  // B2
    if (id & 0x0004) a |= 0x0002;  // D2
    if (id & 0x0002) a |= 0x0400;  // B4
    if (id & 0x0001) a |= 0x0004;  // D4
    return a;
}

}  // namespace

int modesSquawk(unsigned id13) {
    const unsigned a = id13ToModeA(id13);
    return static_cast<int>(((a >> 12) & 7) * 1000 + ((a >> 8) & 7) * 100 + ((a >> 4) & 7) * 10 + (a & 7));
}

double modesAltitude13(unsigned ac) {
    ac &= 0x1FFF;
    if (ac == 0) return kNaN;
    if (ac & 0x0040) return kNaN;  // M: metres (not used in practice)
    if (ac & 0x0010) {             // Q: 25 ft steps
        const unsigned n = ((ac & 0x1F80) >> 2) | ((ac & 0x0020) >> 1) | (ac & 0x000F);
        return n * 25.0 - 1000.0;
    }
    const int h = modesGillham(id13ToModeA(ac));
    return h < -12 ? kNaN : h * 100.0;
}

double modesAltitude12(unsigned ac) {
    ac &= 0xFFF;
    if (ac == 0) return kNaN;
    if (ac & 0x10) {
        const unsigned n = ((ac & 0x0FE0) >> 1) | (ac & 0x000F);
        return n * 25.0 - 1000.0;
    }
    // Gillham: the 13-bit form with M = 0 inserted at bit 6
    return modesAltitude13(((ac & 0x0FC0) << 1) | (ac & 0x003F));
}

// -------------------------------------------------------------------- CPR --

int cprNL(double lat) {
    lat = std::fabs(lat);
    if (!(lat == lat)) return 1;
    if (lat < 1e-9) return 59;
    if (std::fabs(lat - 87.0) < 1e-9) return 2;
    if (lat > 87.0) return 1;
    const double a = 1 - std::cos(kPi / 30.0);
    const double c = std::cos(kPi / 180.0 * lat);
    const double v = 1 - a / (c * c);
    if (v <= -1) return 1;
    return static_cast<int>(std::floor(2 * kPi / std::acos(v)));
}

bool cprGlobal(int latEven, int lonEven, int latOdd, int lonOdd, bool oddNewest, double& lat, double& lon) {
    const double e = latEven / 131072.0, o = latOdd / 131072.0, le = lonEven / 131072.0, lo = lonOdd / 131072.0;
    const double dLat0 = 360.0 / 60, dLat1 = 360.0 / 59;
    const double j = std::floor(59 * e - 60 * o + 0.5);
    double latE = dLat0 * (positiveMod(j, 60) + e), latO = dLat1 * (positiveMod(j, 59) + o);
    if (latE >= 270) latE -= 360;
    if (latO >= 270) latO -= 360;
    if (latE < -90 || latE > 90 || latO < -90 || latO > 90) return false;
    if (cprNL(latE) != cprNL(latO)) return false;
    const double la = oddNewest ? latO : latE;
    const int nl = cprNL(la);
    const int ni = std::max(oddNewest ? nl - 1 : nl, 1);
    const double dLon = 360.0 / ni;
    const double m = std::floor(le * (nl - 1) - lo * nl + 0.5);
    double lo2 = dLon * (positiveMod(m, ni) + (oddNewest ? lo : le));
    lat = la;
    lon = wrap180(lo2);
    return true;
}

void cprLocal(int latCpr, int lonCpr, int odd, double refLat, double refLon, bool surface, double& lat, double& lon) {
    const double span = surface ? 90.0 : 360.0;
    const double y = latCpr / 131072.0, x = lonCpr / 131072.0;
    const double dLat = span / (60 - (odd ? 1 : 0));
    const double j = std::floor(refLat / dLat) + std::floor(0.5 + positiveMod(refLat, dLat) / dLat - y);
    lat = dLat * (j + y);
    const double dLon = span / std::max(cprNL(lat) - (odd ? 1 : 0), 1);
    const double m = std::floor(refLon / dLon) + std::floor(0.5 + positiveMod(refLon, dLon) / dLon - x);
    lon = wrap180(dLon * (m + x));
}

void cprEncode(double lat, double lon, int odd, bool surface, int& latCpr, int& lonCpr) {
    const double span = surface ? 90.0 : 360.0;
    const double dLat = span / (60 - (odd ? 1 : 0));
    const double yz = std::floor(131072.0 * positiveMod(lat, dLat) / dLat + 0.5);
    const double rLat = dLat * (yz / 131072.0 + std::floor(lat / dLat));
    const double dLon = span / std::max(cprNL(rLat) - (odd ? 1 : 0), 1);
    const double xz = std::floor(131072.0 * positiveMod(lon, dLon) / dLon + 0.5);
    latCpr = static_cast<int>(positiveMod(yz, 131072.0));
    lonCpr = static_cast<int>(positiveMod(xz, 131072.0));
}

void adsbDistance(double lat1, double lon1, double lat2, double lon2, double& km, double& deg) {
    const double r = kPi / 180;
    const double p1 = lat1 * r, p2 = lat2 * r, dl = (lon2 - lon1) * r;
    const double a = std::sin((p2 - p1) / 2) * std::sin((p2 - p1) / 2) + std::cos(p1) * std::cos(p2) * std::sin(dl / 2) * std::sin(dl / 2);
    km = 6371.0 * 2 * std::atan2(std::sqrt(a), std::sqrt(std::max(0.0, 1 - a)));
    const double y = std::sin(dl) * std::cos(p2), x = std::cos(p1) * std::sin(p2) - std::sin(p1) * std::cos(p2) * std::cos(dl);
    deg = positiveMod(std::atan2(y, x) / r, 360.0);
}

// ---------------------------------------------------------------- message --

const char* adsbKindName(AdsbKind k) {
    switch (k) {
        case AdsbKind::Identification: return "ident";
        case AdsbKind::SurfacePosition: return "surface position";
        case AdsbKind::AirbornePosition: return "position";
        case AdsbKind::Velocity: return "velocity";
        case AdsbKind::Status: return "status";
        case AdsbKind::TargetState: return "target state";
        case AdsbKind::Operational: return "operational status";
        case AdsbKind::Altitude: return "altitude";
        case AdsbKind::Identity: return "identity";
        case AdsbKind::AllCall: return "all-call";
        case AdsbKind::Other: break;
    }
    return "other";
}

ModeSMessage::ModeSMessage()
    : df(0), bits(0), icao(0), crcOk(false), fixedBit(-1), time(0), signalDb(0), kind(AdsbKind::Other), tc(0), capability(-1), category(-1),
      altitudeFt(kNaN), gnssAltitudeFt(kNaN), onGround(false), cprOdd(-1), cprLat(0), cprLon(0), lat(kNaN), lon(kNaN), groundSpeedKt(kNaN),
      trackDeg(kNaN), airspeedKt(kNaN), headingDeg(kNaN), trueAirspeed(false), verticalRateFpm(kNaN), verticalRateGnss(false), squawk(-1),
      emergency(-1), selectedAltitudeFt(kNaN), adsbVersion(-1) {
    std::memset(bytes, 0, sizeof bytes);
}

std::string ModeSMessage::avr() const {
    std::string s = "*";
    char b[4];
    for (int i = 0; i < bits / 8 && i < 14; ++i) {
        std::snprintf(b, sizeof b, "%02X", bytes[i]);
        s += b;
    }
    return s + ";";
}

std::string adsbIcaoText(std::uint32_t icao) {
    char b[8];
    std::snprintf(b, sizeof b, "%06X", static_cast<unsigned>(icao & 0xFFFFFF));
    return b;
}

const char* adsbCategoryName(int c) {
    switch (c) {
        case 0xA1: return "Light";
        case 0xA2: return "Small";
        case 0xA3: return "Large";
        case 0xA4: return "High vortex";
        case 0xA5: return "Heavy";
        case 0xA6: return "High perf.";
        case 0xA7: return "Rotorcraft";
        case 0xB1: return "Glider";
        case 0xB2: return "Balloon";
        case 0xB3: return "Parachutist";
        case 0xB4: return "Ultralight";
        case 0xB6: return "UAV";
        case 0xB7: return "Space";
        case 0xC1: return "Emergency vehicle";
        case 0xC2: return "Service vehicle";
        case 0xC3:
        case 0xC4:
        case 0xC5:
        case 0xC6:
        case 0xC7: return "Obstacle";
        default: return "";
    }
}

const char* adsbEmergencyName(int e) {
    switch (e) {
        case 1: return "general emergency";
        case 2: return "medical";
        case 3: return "minimum fuel";
        case 4: return "no communications";
        case 5: return "unlawful interference";
        case 6: return "downed aircraft";
        default: return "";
    }
}

bool modesParse(const std::uint8_t* b, int bits, ModeSMessage& m) {
    m = ModeSMessage();
    m.bits = bits == 112 ? 112 : 56;
    std::memset(m.bytes, 0, sizeof m.bytes);
    std::memcpy(m.bytes, b, static_cast<std::size_t>(m.bits / 8));
    const std::uint8_t* x = m.bytes;
    m.df = static_cast<int>(bitsOf(x, 1, 5));
    if (m.df >= 24) m.df = 24;  // (DF24: the top two bits only)
    if (modesBits(m.df) != m.bits) return false;
    const int df = m.df;
    switch (df) {
        case 0:
        case 16:
            m.kind = AdsbKind::Altitude;
            m.onGround = bitsOf(x, 6, 6) != 0;  // VS
            m.altitudeFt = modesAltitude13(bitsOf(x, 20, 32));
            m.icao = modesCrc(x, m.bits);
            return true;
        case 4:
        case 20:
        case 5:
        case 21: {
            m.capability = static_cast<int>(bitsOf(x, 6, 8));  // FS
            m.onGround = m.capability == 1 || m.capability == 3;
            if (df == 4 || df == 20) {
                m.kind = AdsbKind::Altitude;
                m.altitudeFt = modesAltitude13(bitsOf(x, 20, 32));
            } else {
                m.kind = AdsbKind::Identity;
                m.squawk = modesSquawk(bitsOf(x, 20, 32));
            }
            m.icao = modesCrc(x, m.bits);
            if (df >= 20 && bitsOf(x, 33, 40) == 0x20) {  // Comm-B BDS 2,0: aircraft identification
                std::string cs;
                if (callsignAt(x, 41, cs) && !cs.empty()) m.callsign = cs;
            }
            return true;
        }
        case 11:
            m.kind = AdsbKind::AllCall;
            m.capability = static_cast<int>(bitsOf(x, 6, 8));
            m.onGround = m.capability == 4;
            m.icao = bitsOf(x, 9, 32);
            return true;
        case 17:
        case 18:
            break;
        default: return false;
    }
    // DF17 / DF18: the extended squitter
    m.capability = static_cast<int>(bitsOf(x, 6, 8));
    m.icao = bitsOf(x, 9, 32);
    if (df == 17) m.onGround = m.capability == 4;
    const int tc = static_cast<int>(bitsOf(x, 33, 37));
    m.tc = tc;
    if (tc >= 1 && tc <= 4) {
        m.kind = AdsbKind::Identification;
        m.category = ((14 - tc) << 4) | static_cast<int>(bitsOf(x, 38, 40));
        std::string cs;
        if (callsignAt(x, 41, cs)) m.callsign = cs;
    } else if (tc >= 5 && tc <= 8) {
        m.kind = AdsbKind::SurfacePosition;
        m.onGround = true;
        m.groundSpeedKt = surfaceSpeed(bitsOf(x, 38, 44));
        if (bitsOf(x, 45, 45)) m.trackDeg = bitsOf(x, 46, 52) * 360.0 / 128.0;
        m.cprOdd = static_cast<int>(bitsOf(x, 54, 54));
        m.cprLat = static_cast<int>(bitsOf(x, 55, 71));
        m.cprLon = static_cast<int>(bitsOf(x, 72, 88));
    } else if ((tc >= 9 && tc <= 18) || (tc >= 20 && tc <= 22)) {
        m.kind = AdsbKind::AirbornePosition;
        const unsigned alt = bitsOf(x, 41, 52);
        if (tc <= 18) m.altitudeFt = modesAltitude12(alt);
        else if (alt) m.gnssAltitudeFt = alt / 0.3048;  // GNSS height, metres
        m.cprOdd = static_cast<int>(bitsOf(x, 54, 54));
        m.cprLat = static_cast<int>(bitsOf(x, 55, 71));
        m.cprLon = static_cast<int>(bitsOf(x, 72, 88));
    } else if (tc == 19) {
        m.kind = AdsbKind::Velocity;
        const int st = static_cast<int>(bitsOf(x, 38, 40));
        if (st == 1 || st == 2) {
            const unsigned vew = bitsOf(x, 47, 56), vns = bitsOf(x, 58, 67);
            if (vew && vns) {
                const double k = st == 2 ? 4 : 1;
                const double vx = (bitsOf(x, 46, 46) ? -1.0 : 1.0) * (vew - 1.0) * k, vy = (bitsOf(x, 57, 57) ? -1.0 : 1.0) * (vns - 1.0) * k;
                m.groundSpeedKt = std::sqrt(vx * vx + vy * vy);
                m.trackDeg = positiveMod(std::atan2(vx, vy) * 180.0 / kPi, 360.0);
            }
        } else if (st == 3 || st == 4) {
            if (bitsOf(x, 46, 46)) m.headingDeg = bitsOf(x, 47, 56) * 360.0 / 1024.0;
            const unsigned as = bitsOf(x, 58, 67);
            m.trueAirspeed = bitsOf(x, 57, 57) != 0;
            if (as) m.airspeedKt = (as - 1.0) * (st == 4 ? 4 : 1);
        }
        if (st >= 1 && st <= 4) {
            const unsigned vr = bitsOf(x, 70, 78);
            m.verticalRateGnss = bitsOf(x, 68, 68) == 0;
            if (vr) m.verticalRateFpm = (bitsOf(x, 69, 69) ? -1.0 : 1.0) * (vr - 1.0) * 64;
        }
    } else if (tc == 28) {
        m.kind = AdsbKind::Status;
        if (bitsOf(x, 38, 40) == 1) {
            m.emergency = static_cast<int>(bitsOf(x, 41, 43));
            m.squawk = modesSquawk(bitsOf(x, 44, 56));
        }
    } else if (tc == 29) {
        m.kind = AdsbKind::TargetState;
        if (bitsOf(x, 38, 39) == 1) {
            const unsigned sa = bitsOf(x, 42, 52);
            if (sa) m.selectedAltitudeFt = (sa - 1.0) * 32;
        }
    } else if (tc == 31) {
        m.kind = AdsbKind::Operational;
        m.adsbVersion = static_cast<int>(bitsOf(x, 73, 75));
    } else {
        m.kind = AdsbKind::Other;
    }
    return true;
}

std::string modesDescribe(const ModeSMessage& m) {
    std::string s = adsbIcaoText(m.icao) + " DF" + fmt("%.0f", m.df) + " " + adsbKindName(m.kind);
    if (!m.callsign.empty()) s += " " + m.callsign;
    if (m.category > 0 && *adsbCategoryName(m.category)) s += std::string(" (") + adsbCategoryName(m.category) + ")";
    if (adsbHas(m.altitudeFt)) s += fmt(" %.0f ft", m.altitudeFt);
    if (adsbHas(m.gnssAltitudeFt)) s += fmt(" GNSS %.0f ft", m.gnssAltitudeFt);
    if (adsbHas(m.lat) && adsbHas(m.lon)) s += fmt(" %.4f", m.lat) + fmt(" %.4f", m.lon);
    else if (m.cprOdd >= 0) s += m.cprOdd ? " (odd frame)" : " (even frame)";
    if (adsbHas(m.groundSpeedKt)) s += fmt(" %.0f kt", m.groundSpeedKt);
    if (adsbHas(m.trackDeg)) s += fmt(" track %.0f", m.trackDeg) + "\xc2\xb0";
    if (adsbHas(m.airspeedKt)) s += fmt(m.trueAirspeed ? " TAS %.0f kt" : " IAS %.0f kt", m.airspeedKt);
    if (adsbHas(m.headingDeg)) s += fmt(" heading %.0f", m.headingDeg) + "\xc2\xb0";
    if (adsbHas(m.verticalRateFpm)) s += fmt(" %+.0f ft/min", m.verticalRateFpm);
    if (m.squawk >= 0) s += fmt(" squawk %04.0f", m.squawk);
    if (m.emergency > 0) s += std::string(" EMERGENCY ") + adsbEmergencyName(m.emergency);
    if (adsbHas(m.selectedAltitudeFt)) s += fmt(" selected %.0f ft", m.selectedAltitudeFt);
    if (m.adsbVersion >= 0) s += fmt(" ADS-B v%.0f", m.adsbVersion);
    if (m.onGround) s += " on ground";
    if (m.fixedBit >= 0) s += " (1 bit mended)";
    return s;
}

// --------------------------------------------------------------- aircraft --

AdsbAircraft::AdsbAircraft()
    : icao(0), category(-1), squawk(-1), emergency(0), altitudeFt(kNaN), gnssAltitudeFt(kNaN), groundSpeedKt(kNaN), trackDeg(kNaN),
      airspeedKt(kNaN), headingDeg(kNaN), verticalRateFpm(kNaN), onGround(false), lat(kNaN), lon(kNaN), positionTime(0), positionFromHome(false),
      firstSeen(0), lastSeen(0), messages(0), signalDb(0), adsbVersion(-1), adsb(false), distanceKm(kNaN), bearingDeg(kNaN) {}

double AdsbAircraft::direction() const { return adsbHas(trackDeg) ? trackDeg : headingDeg; }

std::string AdsbAircraft::name() const { return callsign.empty() ? adsbIcaoText(icao) : callsign; }

// ---------------------------------------------------------------- decoder --

struct AdsbDecoder::Impl {
    Impl() : inRate(0), r(0), decim(1), acc(0), accN(0), base(0), scan(0), blockStart(0), unixAtBlock(kNaN), noise(0), lastForget(0) {}
    // demodulator
    double inRate, r;        // input rate; the rate after summing (2-4 MS/s)
    int decim;
    double acc;
    int accN;
    std::vector<float> mag;  // magnitudes (from absolute sample `base`)
    std::vector<double> sum; // prefix sums of mag (size mag + 1)
    long long base;          // absolute index of mag[0]
    long long scan;          // absolute index of the next start to test
    long long blockStart;    // absolute index of the current block's first sample
    double unixAtBlock;      // Unix time of blockStart (NaN: none)
    double noise;            // the block's median magnitude
    double lastForget;
    // results
    struct State {
        AdsbAircraft a;
        int cprLat[2], cprLon[2];
        double cprTime[2];
        bool cprSurface[2];
        State() {
            cprLat[0] = cprLat[1] = cprLon[0] = cprLon[1] = 0;
            cprTime[0] = cprTime[1] = -1e18;
            cprSurface[0] = cprSurface[1] = false;
        }
    };
    std::map<std::uint32_t, State> table;
    std::map<std::uint32_t, double> addresses;  // heard in DF11/17/18 (for address/parity replies), when
    std::deque<ModeSMessage> recent, fresh;
    std::deque<double> times;  // of recent good messages (the rate)
    // the energy between a and b (fractional sample positions relative to base)
    double area(double a, double b) const {
        return at(b) - at(a);
    }
    // The bits of a frame whose data starts at sample position x0 (us: samples
    // a microsecond, amp: the pulses' mean magnitude), by Viterbi over the
    // bits: each sample, given to the bit its end falls in, is predicted from
    // the share of it the high half bits cover (this bit's, or the previous
    // bit's second half), between the noise floor and amp.  `nbits` bits are
    // read; with `quiet`, one more bit-time after them is known to be empty
    // (the frame's end: its last bit's second half is then judged too).
    bool slice(double x0, double us, double amp, std::uint8_t* msg, int nbits, bool quiet) const {
        const double L = 0.5 * us;  // samples a half bit
        const double c0 = noise, a = std::max(amp - noise, 1e-12);
        double cost[2] = {1e300, 0};  // state: the previous bit (before the data: as if a 1, its second half low)
        unsigned char from[113][2];
        nbits = std::max(1, std::min(112, nbits));
        const int stages = nbits + (quiet ? 1 : 0);
        std::memset(msg, 0, 14);
        for (int b = 0; b < stages; ++b) {
            const double bs = x0 + 2 * b * L, be = bs + 2 * L;
            const long k0 = static_cast<long>(std::floor(bs)), k1 = static_cast<long>(std::floor(be)) - 1;
            double next[2] = {1e300, 1e300};
            unsigned char arg[2] = {0, 0};
            const bool end = b == nbits;  // (the quiet time after the frame: no high half)
            for (int v = 0; v < (end ? 1 : 2); ++v) {  // this bit
                const double hiS = end ? bs : v ? bs : bs + L, hiE = end ? bs : hiS + L;  // its high half
                for (int u = 0; u < 2; ++u) {  // the previous bit
                    if (cost[u] >= 1e299) continue;
                    const double pS = u ? bs - 2 * L : bs - L, pE = pS + L;  // the previous high half
                    double e = 0;
                    for (long k = std::max(0L, k0); k <= k1; ++k) {
                        if (static_cast<std::size_t>(k) >= mag.size()) return false;
                        const double s0 = static_cast<double>(k), s1 = s0 + 1;
                        const double cov = std::max(0.0, std::min(s1, hiE) - std::max(s0, hiS)) + std::max(0.0, std::min(s1, pE) - std::max(s0, pS));
                        const double r = mag[static_cast<std::size_t>(k)] - (c0 + a * cov);
                        e += r * r;
                    }
                    if (cost[u] + e < next[v]) {
                        next[v] = cost[u] + e;
                        arg[v] = static_cast<unsigned char>(u);
                    }
                }
            }
            cost[0] = next[0];
            cost[1] = next[1];
            from[b][0] = arg[0];
            from[b][1] = arg[1];
        }
        int v;
        if (quiet) v = from[nbits][0];  // the bit before the quiet time
        else v = cost[1] < cost[0] ? 1 : 0;
        for (int b = nbits - 1; b >= 0; --b) {
            if (v) msg[b >> 3] |= static_cast<std::uint8_t>(0x80 >> (b & 7));
            v = from[b][v];
        }
        return true;
    }
    double at(double p) const {
        if (p <= 0) return 0;
        const std::size_t n = mag.size();
        const double fl = std::floor(p);
        const std::size_t i = static_cast<std::size_t>(fl);
        if (i >= n) return sum[n];
        return sum[i] + (p - fl) * mag[i];
    }
};

AdsbDecoder::AdsbDecoder()
    : impl_(new Impl),
      haveHome_(false),
      localFromHome_(true),
      allInText_(false),
      rawInText_(false),
      fixErrors_(true),
      homeLat_(0),
      homeLon_(0),
      thresholdDb_(6),
      forgetSeconds_(300),
      trailLength_(400),
      maxAircraft_(2000),
      maxMessages_(500),
      count_(0),
      preambles_(0),
      fixed_(0),
      rate_(0),
      now_(0) {
    syndromes();
}

AdsbDecoder::~AdsbDecoder() {}

void AdsbDecoder::reset() {
    impl_.reset(new Impl);
    count_ = preambles_ = fixed_ = 0;
    rate_ = now_ = 0;
    text_.clear();
}

void AdsbDecoder::process(const float*, std::size_t, double) {}

void AdsbDecoder::takeText(std::string& out) {
    out += text_;
    text_.clear();
}

void AdsbDecoder::setTimestamp(double unixSeconds) {
    if (std::isfinite(unixSeconds)) impl_->unixAtBlock = unixSeconds;
}

void AdsbDecoder::setHome(double lat, double lon) {
    if (!std::isfinite(lat) || !std::isfinite(lon) || std::fabs(lat) > 90 || std::fabs(lon) > 180) return;
    haveHome_ = true;
    homeLat_ = lat;
    homeLon_ = lon;
}

void AdsbDecoder::clearHome() { haveHome_ = false; }

bool AdsbDecoder::home(double& lat, double& lon) const {
    lat = homeLat_;
    lon = homeLon_;
    return haveHome_;
}

void AdsbDecoder::setThresholdDb(double db) {
    if (std::isfinite(db)) thresholdDb_ = std::max(0.0, std::min(30.0, db));
}

Status AdsbDecoder::status() const {
    Status s;
    const Impl& d = *impl_;
    unsigned withPos = 0;
    double snr = 0;
    unsigned n = 0;
    for (std::map<std::uint32_t, Impl::State>::const_iterator it = d.table.begin(); it != d.table.end(); ++it) {
        if (adsbHas(it->second.a.lat)) ++withPos;
        if (now_ - it->second.a.lastSeen < 60) {
            snr += it->second.a.signalDb;
            ++n;
        }
    }
    s.locked = !d.table.empty();
    s.signal = rate_ > 0;
    s.snrDb = n ? snr / n : 0;
    s.characters = count_;
    s.mode = "ADS-B 1090";
    if (d.inRate > 0 && d.inRate < 1.9e6) {
        s.info = "ADS-B needs 2 MS/s or more";
        return s;
    }
    s.info = fmt("%.0f aircraft", static_cast<double>(d.table.size())) + fmt(", %.0f with position", withPos) + fmt(", %.1f msg/s", rate_);
    return s;
}

void AdsbDecoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double, double) {
    Impl& d = *impl_;
    if (!(rate >= 1.9e6 && rate <= 100e6)) {
        d.inRate = rate > 0 && rate < 1.9e6 ? rate : 0;
        return;
    }
    if (rate != d.inRate) {  // a new rate: the demodulator starts again (the table stays)
        d.inRate = rate;
        d.decim = std::max(1, static_cast<int>(std::floor(rate / 4e6 + 1e-9)));
        d.r = rate / d.decim;
        d.acc = 0;
        d.accN = 0;
        d.mag.clear();
        d.sum.clear();
        d.base = d.scan = d.blockStart = 0;
        d.noise = 0;
    }
    // Magnitudes, summed down to 2-4 MS/s.
    const std::size_t before = d.mag.size();
    d.blockStart = d.base + static_cast<long long>(before);
    d.mag.reserve(before + n / static_cast<std::size_t>(d.decim) + 2);
    for (std::size_t i = 0; i < n; ++i) {
        const float re = iq[i].real(), im = iq[i].imag();
        double m = std::sqrt(static_cast<double>(re) * re + static_cast<double>(im) * im);
        if (!std::isfinite(m)) m = 0;
        d.acc += m;
        if (++d.accN == d.decim) {
            d.mag.push_back(static_cast<float>(d.acc / d.decim));
            d.acc = 0;
            d.accN = 0;
        }
    }
    // the block's noise: the median of every 8th new magnitude
    {
        std::vector<float> s;
        for (std::size_t i = before; i < d.mag.size(); i += 8) s.push_back(d.mag[i]);
        if (!s.empty()) {
            std::nth_element(s.begin(), s.begin() + static_cast<long>(s.size() / 2), s.end());
            const double med = s[s.size() / 2];
            d.noise = d.noise > 0 ? 0.7 * d.noise + 0.3 * med : med;
        }
    }
    d.sum.resize(d.mag.size() + 1);
    d.sum[0] = 0;
    for (std::size_t i = 0; i < d.mag.size(); ++i) d.sum[i + 1] = d.sum[i] + d.mag[i];
    demodulate(0);
    // keep what a frame starting at `scan` may still need
    const long long keepFrom = std::max(d.base, d.scan - 4);
    const std::size_t drop = static_cast<std::size_t>(keepFrom - d.base);
    if (drop > 0 && drop <= d.mag.size()) {
        d.mag.erase(d.mag.begin(), d.mag.begin() + static_cast<long>(drop));
        d.base += static_cast<long long>(drop);
    }
    // the clock: the block's end
    const double blockSeconds = n / rate;
    if (std::isfinite(d.unixAtBlock)) {
        now_ = d.unixAtBlock + blockSeconds;
        d.unixAtBlock = kNaN;  // (setTimestamp before each block)
    } else {
        now_ = (d.base + static_cast<long long>(d.mag.size())) / d.r;
    }
    // the message rate over the last 10 s
    while (!d.times.empty() && d.times.front() < now_ - 10) d.times.pop_front();
    rate_ = d.times.size() / 10.0;
    if (now_ - d.lastForget > 1) {
        d.lastForget = now_;
        forget();
    }
}

void AdsbDecoder::demodulate(double) {
    Impl& d = *impl_;
    if (d.r <= 0) return;
    const double us = d.r * 1e-6;  // samples per microsecond
    const long long need = static_cast<long long>(std::ceil(120 * us)) + 2;
    const long long end = d.base + static_cast<long long>(d.mag.size()) - need;
    const double ratio = std::pow(10.0, thresholdDb_ / 20.0);  // amplitude
    const double floor = std::max(1e-12, d.noise * ratio);
    const double startUnix = d.unixAtBlock;
    // Start phases tried per sample: a step of at most about 1/6 us, so one
    // is within 1/12 us of the frame's own timing (at 2 MS/s a sample is
    // 1/2 us: a frame half a sample off is otherwise unreadable).
    const int phases = std::max(1, static_cast<int>(std::ceil(1.0 / us / 0.17)));
    struct Candidate {
        double p, score, meanP;
    };
    long long i = std::max(d.scan, d.base);
    for (; i < end; ++i) {
        Candidate cand[8];
        int nc = 0;
        for (int phase = 0; phase < phases && phase < 8; ++phase) {
            const double p = static_cast<double>(i - d.base) + static_cast<double>(phase) / phases;
            // the mean magnitude over [a, b] microseconds after p
            struct H {
                const Impl& d;
                double p, us;
                double operator()(double a, double b) const { return d.area(p + a * us, p + b * us) / ((b - a) * us); }
            } h = {d, p, us};
            const double p1 = h(0, 0.5);
            if (p1 < floor) continue;
            const double p2 = h(1.0, 1.5);
            if (p2 < floor) continue;
            const double q2 = h(1.5, 3.5);
            if (!(p1 > 2 * q2 && p2 > 2 * q2)) continue;
            const double p3 = h(3.5, 4.0), p4 = h(4.5, 5.0);
            const double lo = std::min(std::min(p1, p2), std::min(p3, p4));
            if (lo < floor * 0.7) continue;
            const double q3 = h(5.0, 7.5);
            if (!(lo > 1.6 * std::max(q2, q3))) continue;
            // the short gaps between the pulse pairs tell the best timing
            const double q1 = h(0.5, 1.0), q4 = h(4.0, 4.5);
            const double meanP = (p1 + p2 + p3 + p4) / 4;
            cand[nc].p = p;
            cand[nc].meanP = meanP;
            cand[nc].score = meanP - (q1 + q4) / 2;
            ++nc;
        }
        if (!nc) continue;
        for (int a = 0; a < nc; ++a)  // best timing first
            for (int b = a + 1; b < nc; ++b)
                if (cand[b].score > cand[a].score) std::swap(cand[a], cand[b]);
        ++preambles_;
        bool done = false;
        ModeSMessage firstTry;
        bool haveFirst = false;
        for (int c = 0; c < nc && !done; ++c) {
            std::uint8_t msg[14];
            std::memset(msg, 0, sizeof msg);
            if (us < 3.0) {
                // below 3 MS/s a sample straddles two half bits: the most likely bits given how
                // much of each sample every pulse covers (a two-state Viterbi over the bits)
                if (!d.slice(cand[c].p + 8 * us, us, cand[c].meanP, msg, 112, false)) continue;
                if (!d.slice(cand[c].p + 8 * us, us, cand[c].meanP, msg, modesBits(msg[0] >> 3), true)) continue;
            } else {
                // the bits: each one's halves compared
                struct H {
                    const Impl& d;
                    double p, us;
                    double operator()(double a, double b) const { return d.area(p + a * us, p + b * us); }
                } h = {d, cand[c].p, us};
                int df = 0;
                for (int b = 0; b < 5; ++b) df = (df << 1) | (h(8 + b, 8.5 + b) > h(8.5 + b, 9 + b) ? 1 : 0);
                const int nb = modesBits(df);
                for (int b = 0; b < nb; ++b)
                    if (h(8 + b, 8.5 + b) > h(8.5 + b, 9 + b)) msg[b >> 3] |= static_cast<std::uint8_t>(0x80 >> (b & 7));
            }
            const int df = msg[0] >> 3;
            if (!(df == 0 || df == 4 || df == 5 || df == 11 || df == 16 || df == 17 || df == 18 || df == 20 || df == 21)) continue;
            const int bits = modesBits(df);
            ModeSMessage m;
            if (!modesParse(msg, bits, m)) continue;
            const long long at = i;
            m.time = std::isfinite(startUnix) ? startUnix + (at - d.blockStart) / d.r : at / d.r;
            m.signalDb = d.noise > 0 ? 20 * std::log10(cand[c].meanP / d.noise) : 0;
            if (!haveFirst) {
                firstTry = m;
                haveFirst = true;
            }
            if (!accept(m, false)) continue;
            update(m);
            done = true;
            i += static_cast<long long>(std::floor((8 + bits) * us)) - 1;  // past this frame
        }
        // none clean: one bit mended in the best-timed one (DF17/18 only)
        if (!done && haveFirst && fixErrors_ && accept(firstTry, true)) {
            update(firstTry);
            i += static_cast<long long>(std::floor((8 + firstTry.bits) * us)) - 1;
        }
    }
    d.scan = std::max(i, d.scan);
}

bool AdsbDecoder::accept(ModeSMessage& m, bool mend) {
    Impl& d = *impl_;
    const std::uint32_t r = modesCrc(m.bytes, m.bits);
    bool ok = false;
    if (m.df == 17 || m.df == 18) {
        ok = r == 0;
        if (!ok && mend) {
            std::uint8_t copy[14];
            std::memcpy(copy, m.bytes, sizeof copy);
            const int j = modesFixOneBit(copy, m.bits);
            if (j >= 0) {
                const double t = m.time, s = m.signalDb;
                ModeSMessage fixedMsg;
                if (modesParse(copy, m.bits, fixedMsg)) {
                    m = fixedMsg;
                    m.time = t;
                    m.signalDb = s;
                    m.fixedBit = j;
                    ok = true;
                    ++fixed_;
                }
            }
        }
    } else if (m.df == 11) {
        // the acquisition squitter (interrogator code 0) only: a reply carrying an interrogator's
        // code in its low 7 parity bits accepts 128 remainders, and a frame read half a bit off
        // inside a DF17 of the same aircraft passed that often enough to show (E-ADSB-3)
        ok = r == 0;
    } else {
        // address/parity: the remainder is the address; keep it only for an aircraft already heard
        std::map<std::uint32_t, double>::const_iterator it = d.addresses.find(r);
        ok = it != d.addresses.end() && m.time - it->second < 120 && m.time >= it->second - 5;
        m.icao = r;
    }
    if (!ok) return false;
    if (m.icao == 0 || m.icao == 0xFFFFFF) return false;
    m.crcOk = true;
    if (m.df == 11 || m.df == 17 || (m.df == 18 && (m.capability == 0 || m.capability == 2 || m.capability == 6))) d.addresses[m.icao] = m.time;
    if (d.addresses.size() > 4 * maxAircraft_) {  // (bounded: the oldest go)
        double oldest = 1e300;
        std::uint32_t key = 0;
        for (std::map<std::uint32_t, double>::const_iterator it = d.addresses.begin(); it != d.addresses.end(); ++it)
            if (it->second < oldest) oldest = it->second, key = it->first;
        d.addresses.erase(key);
    }
    return true;
}

bool AdsbDecoder::feed(const std::uint8_t* bytes, int bits, double time, double signalDb) {
    if (bits != 56 && bits != 112) return false;
    ModeSMessage m;
    if (!modesParse(bytes, bits, m)) return false;
    m.time = time;
    m.signalDb = signalDb;
    if (!accept(m, fixErrors_)) return false;
    update(m);
    if (time > now_) now_ = time;
    return true;
}

bool AdsbDecoder::feedAvr(const std::string& line, double time) {
    std::string hex;
    for (std::size_t i = 0; i < line.size() && hex.size() <= 28; ++i) {
        const char c = line[i];
        if (std::isxdigit(static_cast<unsigned char>(c))) hex += c;
        else if (c == '*' || c == ';' || c == ' ' || c == '\r' || c == '\n') continue;
        else return false;
    }
    if (hex.size() != 14 && hex.size() != 28) return false;
    std::uint8_t b[14];
    for (std::size_t i = 0; i < hex.size() / 2; ++i) b[i] = static_cast<std::uint8_t>(std::strtoul(hex.substr(2 * i, 2).c_str(), 0, 16));
    return feed(b, static_cast<int>(hex.size() * 4), time);
}

void AdsbDecoder::update(ModeSMessage& m) {
    Impl& d = *impl_;
    ++count_;
    d.times.push_back(m.time);
    if (d.times.size() > 100000) d.times.pop_front();
    std::map<std::uint32_t, Impl::State>::iterator it = d.table.find(m.icao);
    const bool fresh = it == d.table.end();
    if (fresh) {
        if (d.table.size() >= maxAircraft_) {  // the least recently heard goes
            std::map<std::uint32_t, Impl::State>::iterator old = d.table.begin();
            for (std::map<std::uint32_t, Impl::State>::iterator k = d.table.begin(); k != d.table.end(); ++k)
                if (k->second.a.lastSeen < old->second.a.lastSeen) old = k;
            d.table.erase(old);
        }
        it = d.table.insert(std::make_pair(m.icao, Impl::State())).first;
        it->second.a.icao = m.icao;
        it->second.a.firstSeen = m.time;
    }
    Impl::State& st = it->second;
    AdsbAircraft& a = st.a;
    std::string events;
    const std::string who = adsbIcaoText(m.icao);
    ++a.messages;
    a.lastSeen = std::max(a.lastSeen, m.time);
    a.signalDb = m.signalDb;
    if (m.df == 17 || m.df == 18) a.adsb = true;
    if (fresh) events += who + fmt(" new aircraft (DF%.0f", m.df) + fmt(", %.1f dB)\n", m.signalDb);
    if (!m.callsign.empty() && m.callsign != a.callsign) {
        a.callsign = m.callsign;
        events += who + " " + a.callsign + ": callsign";
        if (m.category > 0 && *adsbCategoryName(m.category)) events += std::string(", ") + adsbCategoryName(m.category);
        events += "\n";
    }
    if (m.category >= 0) a.category = m.category;
    if (adsbHas(m.altitudeFt)) a.altitudeFt = m.altitudeFt;
    if (adsbHas(m.gnssAltitudeFt)) a.gnssAltitudeFt = m.gnssAltitudeFt;
    if (m.kind == AdsbKind::SurfacePosition) a.onGround = true;
    else if (m.kind == AdsbKind::AirbornePosition) a.onGround = false;
    else if (m.df == 17 || m.df == 11) {
        if (m.capability == 4 || m.capability == 5) a.onGround = m.capability == 4;
    } else if (m.df != 18) {
        if (m.df == 0 || m.df == 16 || m.capability <= 3) a.onGround = m.onGround;  // (FS 4, 5: either)
    }
    if (adsbHas(m.groundSpeedKt)) a.groundSpeedKt = m.groundSpeedKt;
    if (adsbHas(m.trackDeg)) a.trackDeg = m.trackDeg;
    if (adsbHas(m.airspeedKt)) a.airspeedKt = m.airspeedKt;
    if (adsbHas(m.headingDeg)) a.headingDeg = m.headingDeg;
    if (adsbHas(m.verticalRateFpm)) a.verticalRateFpm = m.verticalRateFpm;
    if (m.adsbVersion >= 0) a.adsbVersion = m.adsbVersion;
    if (m.squawk >= 0 && m.squawk != a.squawk) {
        a.squawk = m.squawk;
        const int e = m.squawk == 7700 ? 1 : m.squawk == 7600 ? 4 : m.squawk == 7500 ? 5 : 0;
        if (e && e != a.emergency) {
            a.emergency = e;
            events += who + " " + a.name() + fmt(": squawk %04.0f", m.squawk) + " - EMERGENCY " + adsbEmergencyName(e) + "\n";
        } else {
            events += who + " " + a.name() + fmt(": squawk %04.0f\n", m.squawk);
        }
    }
    if (m.emergency >= 0 && m.emergency != a.emergency && !(m.emergency == 0 && a.squawk >= 0 &&
                                                            (a.squawk == 7700 || a.squawk == 7600 || a.squawk == 7500))) {
        a.emergency = m.emergency;
        if (m.emergency > 0) events += who + " " + a.name() + ": EMERGENCY " + adsbEmergencyName(m.emergency) + "\n";
    }
    // the position
    if (m.cprOdd >= 0) {
        const int o = m.cprOdd;
        const bool surface = m.kind == AdsbKind::SurfacePosition;
        st.cprLat[o] = m.cprLat;
        st.cprLon[o] = m.cprLon;
        st.cprTime[o] = m.time;
        st.cprSurface[o] = surface;
        double lat = kNaN, lon = kNaN;
        bool fromHome = false;
        const bool recent = adsbHas(a.lat) && m.time - a.positionTime < (surface ? 50 : 60);
        if (!surface && st.cprTime[1 - o] > -1e17 && !st.cprSurface[1 - o] && std::fabs(st.cprTime[o] - st.cprTime[1 - o]) <= 10) {
            double la, lo;
            if (cprGlobal(st.cprLat[0], st.cprLon[0], st.cprLat[1], st.cprLon[1], o == 1, la, lo)) lat = la, lon = lo;
        }
        if (!adsbHas(lat) && recent) {
            cprLocal(m.cprLat, m.cprLon, o, a.lat, a.lon, surface, lat, lon);
        } else if (!adsbHas(lat) && haveHome_ && (localFromHome_ || surface)) {
            cprLocal(m.cprLat, m.cprLon, o, homeLat_, homeLon_, surface, lat, lon);
            fromHome = true;
        }
        if (adsbHas(lat) && adsbHas(lon)) {
            bool plausible = std::fabs(lat) <= 90;
            if (plausible && recent) {  // a jump faster than 1500 kt (2800 km/h) is not this aircraft
                double km, brg;
                adsbDistance(a.lat, a.lon, lat, lon, km, brg);
                const double dt = std::max(1.0, m.time - a.positionTime);
                plausible = km < 2 || km / dt * 3600 < 2800;
            }
            if (plausible && fromHome) {  // local decoding is only valid within 180 NM of the reference
                double km, brg;
                adsbDistance(homeLat_, homeLon_, lat, lon, km, brg);
                plausible = km < 333;
            }
            if (plausible) {
                const bool first = !adsbHas(a.lat);
                a.lat = lat;
                a.lon = lon;
                a.positionTime = m.time;
                if (first) a.positionFromHome = fromHome;
                m.lat = lat;
                m.lon = lon;
                AdsbTrackPoint tp = {lat, lon, adsbHas(a.altitudeFt) ? a.altitudeFt : kNaN, m.time};
                if (a.trail.empty() || m.time - a.trail.back().time >= 1) a.trail.push_back(tp);
                else a.trail.back() = tp;
                if (trailLength_ == 0) a.trail.clear();
                else if (a.trail.size() > trailLength_) a.trail.erase(a.trail.begin(), a.trail.begin() + static_cast<long>(a.trail.size() - trailLength_));
                if (first) {
                    events += who + " " + a.name() + ": position " + fmt("%.4f", std::fabs(lat)) + (lat < 0 ? "S " : "N ") +
                              fmt("%.4f", std::fabs(lon)) + (lon < 0 ? "W" : "E");
                    if (adsbHas(a.altitudeFt)) events += fmt(", %.0f ft", a.altitudeFt);
                    if (haveHome_) {
                        double km, brg;
                        adsbDistance(homeLat_, homeLon_, lat, lon, km, brg);
                        events += fmt(", %.0f km", km) + fmt(" bearing %.0f", brg) + "\xc2\xb0";
                    }
                    events += fromHome ? " (local from the receiver)\n" : "\n";
                }
            }
        }
    }
    if (haveHome_ && adsbHas(a.lat)) adsbDistance(homeLat_, homeLon_, a.lat, a.lon, a.distanceKm, a.bearingDeg);
    // messages and text
    d.recent.push_back(m);
    while (d.recent.size() > maxMessages_) d.recent.pop_front();
    d.fresh.push_back(m);
    while (d.fresh.size() > maxMessages_ + 1000) d.fresh.pop_front();
    if (allInText_) text_ += modesDescribe(m) + "\n";
    else text_ += events;
    if (rawInText_) text_ += m.avr() + "\n";
    if (text_.size() > 1u << 20) text_.erase(0, text_.size() - (1u << 19));
}

void AdsbDecoder::forget() {
    Impl& d = *impl_;
    for (std::map<std::uint32_t, Impl::State>::iterator it = d.table.begin(); it != d.table.end();) {
        if (now_ - it->second.a.lastSeen > forgetSeconds_) d.table.erase(it++);
        else ++it;
    }
    for (std::map<std::uint32_t, double>::iterator it = d.addresses.begin(); it != d.addresses.end();) {
        if (now_ - it->second > 600) d.addresses.erase(it++);
        else ++it;
    }
}

std::vector<AdsbAircraft> AdsbDecoder::aircraft() const {
    std::vector<AdsbAircraft> v;
    for (std::map<std::uint32_t, Impl::State>::const_iterator it = impl_->table.begin(); it != impl_->table.end(); ++it) v.push_back(it->second.a);
    struct ByRecent {
        bool operator()(const AdsbAircraft& a, const AdsbAircraft& b) const { return a.lastSeen > b.lastSeen; }
    };
    std::stable_sort(v.begin(), v.end(), ByRecent());
    return v;
}

bool AdsbDecoder::aircraft(std::uint32_t icao, AdsbAircraft& out) const {
    std::map<std::uint32_t, Impl::State>::const_iterator it = impl_->table.find(icao);
    if (it == impl_->table.end()) return false;
    out = it->second.a;
    return true;
}

void AdsbDecoder::clearAircraft() {
    impl_->table.clear();
    impl_->addresses.clear();
}

std::vector<ModeSMessage> AdsbDecoder::messages() const { return std::vector<ModeSMessage>(impl_->recent.begin(), impl_->recent.end()); }

void AdsbDecoder::takeMessages(std::vector<ModeSMessage>& out) {
    out.insert(out.end(), impl_->fresh.begin(), impl_->fresh.end());
    impl_->fresh.clear();
}

}  // namespace dec
