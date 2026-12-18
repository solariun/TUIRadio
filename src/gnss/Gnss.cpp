// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Gnss.cpp
//  Layer:  Library libtuiradio-gnss
//
//  What this file does
//  -------------------
//  Satellite numbering, GPS time arithmetic, WGS-84 conversions and the
//  Maidenhead locator declared in Gnss.h.
//
//  How it fits in
//  --------------
//  Used by every stage (orbits, PVT, the store, NMEA, the simulator).
//
//  Contributing
//  ------------
//  ecefToGeodetic is Bowring's closed form refined by iteration (mm level
//  everywhere above -1000 km).  Tests: tests/test_gnss.cpp.
// ============================================================================
#include "gnss/Gnss.h"

#include <cmath>

namespace gnss {

namespace {
const int kGeodeticIterations = 5;
const char kFieldBase = 'A', kSquareBase = '0', kSubBase = 'a';
const double kLonFieldDeg = 20, kLatFieldDeg = 10;
const int kFieldCount = 18, kSquareCount = 10, kSubCount = 24;
}  // namespace

System systemOf(int prn) {
    if (prn >= kGpsFirst && prn <= kGpsLast) return System::Gps;
    if (prn >= kSbasFirst && prn <= kSbasLast) return System::Sbas;
    if (prn >= kQzssFirst && prn <= kQzssLast) return System::Qzss;
    return System::None;
}

bool validPrn(int prn) { return systemOf(prn) != System::None; }

bool sendsLnav(int prn) {
    System s = systemOf(prn);
    return s == System::Gps || s == System::Qzss;
}

const char* systemName(System s) {
    switch (s) {
    case System::Gps: return "GPS";
    case System::Sbas: return "SBAS";
    case System::Qzss: return "QZSS";
    default: return "?";
    }
}

Ephemeris::Ephemeris()
    : valid(false), prn(0), week(0), iodc(0), iode(0), ura(0), health(0), fitFlag(false), tgd(0), toc(0), af0(0), af1(0),
      af2(0), crs(0), deltaN(0), m0(0), cuc(0), e(0), cus(0), sqrtA(0), toe(0), cic(0), omega0(0), cis(0), i0(0), crc(0),
      omega(0), omegaDot(0), idot(0) {}

Almanac::Almanac()
    : valid(false), prn(0), week(0), health(0), e(0), toa(0), inclination(0), omegaDot(0), sqrtA(0), omega0(0), omega(0),
      m0(0), af0(0), af1(0) {}

Iono::Iono() : valid(false) {
    for (int i = 0; i < 4; ++i) alpha[i] = beta[i] = 0;
}

Utc::Utc() : valid(false), a0(0), a1(0), tot(0), wnt(0), leap(kDefaultLeapSeconds), wnlsf(0), dn(0), leapFuture(kDefaultLeapSeconds) {}

double timeDiff(double a, double b) {
    double d = a - b;
    if (d >= kHalfWeekSeconds) d -= kWeekSeconds;
    else if (d < -kHalfWeekSeconds) d += kWeekSeconds;
    return d;
}

double wrapWeek(double t) {
    double w = std::fmod(t, kWeekSeconds);
    if (w < 0) w += kWeekSeconds;
    return w;
}

void unixToGps(double unixSeconds, int leap, int& week, double& tow) {
    double g = unixSeconds - kGpsEpochUnix + leap;
    week = static_cast<int>(std::floor(g / kWeekSeconds));
    tow = g - week * kWeekSeconds;
}

double gpsToUnix(int week, double tow, int leap) { return kGpsEpochUnix + week * kWeekSeconds + tow - leap; }

void geodeticToEcef(const Geodetic& g, double ecef[3]) {
    double e2 = kWgsF * (2 - kWgsF);
    double s = std::sin(g.lat), c = std::cos(g.lat);
    double n = kWgsA / std::sqrt(1 - e2 * s * s);
    ecef[0] = (n + g.height) * c * std::cos(g.lon);
    ecef[1] = (n + g.height) * c * std::sin(g.lon);
    ecef[2] = (n * (1 - e2) + g.height) * s;
}

Geodetic ecefToGeodetic(const double ecef[3]) {
    double e2 = kWgsF * (2 - kWgsF);
    double p = std::sqrt(ecef[0] * ecef[0] + ecef[1] * ecef[1]);
    Geodetic g;
    g.lon = std::atan2(ecef[1], ecef[0]);
    if (p < 1e-9) {  // on the axis
        g.lat = ecef[2] >= 0 ? kGpsPi / 2 : -kGpsPi / 2;
        double b = kWgsA * (1 - kWgsF);
        g.height = std::fabs(ecef[2]) - b;
        return g;
    }
    double lat = std::atan2(ecef[2], p * (1 - e2));
    double h = 0;
    for (int i = 0; i < kGeodeticIterations; ++i) {
        double s = std::sin(lat);
        double n = kWgsA / std::sqrt(1 - e2 * s * s);
        h = p / std::cos(lat) - n;
        lat = std::atan2(ecef[2], p * (1 - e2 * n / (n + h)));
    }
    g.lat = lat;
    g.height = h;
    return g;
}

void ecefToEnu(const Geodetic& g, const double d[3], double enu[3]) {
    double sl = std::sin(g.lat), cl = std::cos(g.lat), so = std::sin(g.lon), co = std::cos(g.lon);
    enu[0] = -so * d[0] + co * d[1];
    enu[1] = -sl * co * d[0] - sl * so * d[1] + cl * d[2];
    enu[2] = cl * co * d[0] + cl * so * d[1] + sl * d[2];
}

void azimuthElevation(const double rx[3], const double sat[3], double& az, double& el) {
    Geodetic g = ecefToGeodetic(rx);
    double d[3] = {sat[0] - rx[0], sat[1] - rx[1], sat[2] - rx[2]};
    double enu[3];
    ecefToEnu(g, d, enu);
    double horiz = std::sqrt(enu[0] * enu[0] + enu[1] * enu[1]);
    az = std::atan2(enu[0], enu[1]);
    if (az < 0) az += 2 * kGpsPi;
    el = std::atan2(enu[2], horiz);
}

std::string maidenhead(double latDeg, double lonDeg, int pairs) {
    if (!(latDeg >= -90 && latDeg <= 90 && lonDeg >= -180 && lonDeg <= 180)) return std::string();
    double lon = lonDeg + 180, lat = latDeg + 90;
    if (lon >= 360) lon = 360 - 1e-9;
    if (lat >= 180) lat = 180 - 1e-9;
    std::string s;
    double lonSize = kLonFieldDeg, latSize = kLatFieldDeg;
    for (int pair = 0; pair < pairs; ++pair) {
        int div = pair == 0 ? kFieldCount : (pair % 2 == 1 ? kSquareCount : kSubCount);
        if (pair > 0) {
            lonSize /= div;
            latSize /= div;
        }
        int a = static_cast<int>(std::floor(lon / lonSize));
        int b = static_cast<int>(std::floor(lat / latSize));
        lon -= a * lonSize;
        lat -= b * latSize;
        char base = pair == 0 ? kFieldBase : (pair % 2 == 1 ? kSquareBase : kSubBase);
        s += static_cast<char>(base + a);
        s += static_cast<char>(base + b);
    }
    return s;
}

}  // namespace gnss
