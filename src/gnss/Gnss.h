// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Gnss.h
//  Layer:  Library libtuiradio-gnss (public header)
//
//  What this file does
//  -------------------
//  The shared vocabulary of the GNSS library: the physical constants of
//  IS-GPS-200, the satellite numbering (GPS 1-32, SBAS 120-158, QZSS
//  193-202), the broadcast data a satellite sends (ephemeris, almanac,
//  ionosphere, UTC), GPS time arithmetic, the WGS-84 conversions and the
//  Maidenhead locator.
//
//  How it fits in
//  --------------
//  Every other file of src/gnss includes it.  No dependency beyond the
//  C++11 standard library.  Angles in these structures are radians (the
//  navigation message's semicircles are converted when it is read).
//
//  Contributing
//  ------------
//  Constants are IS-GPS-200's exact values (its pi, mu and Earth rotation),
//  not the textbook ones: the orbits are only right with them.  spec §6q.
// ============================================================================
#ifndef TUIRADIO_GNSS_GNSS_H
#define TUIRADIO_GNSS_GNSS_H

#include <cstdint>
#include <string>

namespace gnss {

// ---- IS-GPS-200 constants
const double kSpeedOfLight = 299792458.0;        // m/s
const double kL1Hz = 1575.42e6;                  // carrier
const double kL1Wavelength = kSpeedOfLight / kL1Hz;
const double kChipRate = 1.023e6;                // C/A chips per second
const int kCodeLength = 1023;                    // chips per code period (1 ms)
const double kCodeSeconds = 1e-3;
const int kMsPerBit = 20;                        // 50 bit/s navigation data
const double kBitSeconds = 0.02;
const int kWordBits = 30;
const int kWordsPerSubframe = 10;
const int kSubframeBits = 300;                   // 6 s
const double kSubframeSeconds = 6.0;
const double kGpsPi = 3.1415926535898;           // IS-GPS-200's pi (semicircles)
const double kMu = 3.986005e14;                  // m^3/s^2, WGS-84 as GPS uses it
const double kEarthRotation = 7.2921151467e-5;   // rad/s
const double kRelativisticF = -4.442807633e-10;  // s/sqrt(m)
const double kWeekSeconds = 604800.0;
const double kHalfWeekSeconds = 302400.0;
const int kWeekRollover = 1024;                  // the 10-bit week number wraps

// ---- WGS-84
const double kWgsA = 6378137.0;
const double kWgsF = 1.0 / 298.257223563;

// ---- time: GPS started on 1980-01-06 00:00:00 UTC
const double kGpsEpochUnix = 315964800.0;
const int kDefaultLeapSeconds = 18;  // GPS - UTC since 2017-01-01 (used until the message gives it)

// ---- satellites
enum class System { Gps, Sbas, Qzss, None };
const int kGpsFirst = 1, kGpsLast = 32;
const int kSbasFirst = 120, kSbasLast = 158;
const int kQzssFirst = 193, kQzssLast = 202;
System systemOf(int prn);
bool validPrn(int prn);
const char* systemName(System s);  // "GPS", "SBAS", "QZSS"
// Satellites that send LNAV (GPS, QZSS): their data can be read and used.
bool sendsLnav(int prn);

// Broadcast ephemeris and clock (subframes 1-3).  Angles in radians, rates in
// rad/s; times in seconds of the GPS week.
struct Ephemeris {
    Ephemeris();
    bool valid;
    int prn;
    int week;          // full week number (rollover resolved), or the 10-bit one if unknown
    int iodc, iode;
    int ura, health;
    bool fitFlag;
    double tgd, toc, af0, af1, af2;
    double crs, deltaN, m0, cuc, e, cus, sqrtA, toe, cic, omega0, cis, i0, crc, omega, omegaDot, idot;
};

// Almanac (subframes 4 and 5): a coarse orbit for predicting who is up.
struct Almanac {
    Almanac();
    bool valid;
    int prn;
    int week;   // reference week (8-bit WNa resolved when possible)
    int health;
    double e, toa, inclination, omegaDot, sqrtA, omega0, omega, m0, af0, af1;
};

// Klobuchar ionosphere coefficients (subframe 4 page 18).
struct Iono {
    Iono();
    bool valid;
    double alpha[4];  // s, s/semicircle, s/semicircle^2, s/semicircle^3
    double beta[4];   // s, s/semicircle, ...
};

// GPS - UTC (subframe 4 page 18).
struct Utc {
    Utc();
    bool valid;
    double a0, a1, tot;
    int wnt, leap, wnlsf, dn, leapFuture;
};

// ---- GPS time
// a - b in seconds, folded into [-half week, +half week) (IS-GPS-200 tk rule).
double timeDiff(double a, double b);
// Seconds of week in [0, 604800).
double wrapWeek(double t);
// Unix seconds (UTC) <-> GPS week and seconds of week, with `leap` = GPS - UTC.
void unixToGps(double unixSeconds, int leap, int& week, double& tow);
double gpsToUnix(int week, double tow, int leap);

// ---- WGS-84 geodesy
struct Geodetic {
    double lat, lon, height;  // radians, radians, metres
};
void geodeticToEcef(const Geodetic& g, double ecef[3]);
Geodetic ecefToGeodetic(const double ecef[3]);
// East, north, up of the vector d (ECEF) at geodetic position g.
void ecefToEnu(const Geodetic& g, const double d[3], double enu[3]);
// Azimuth (0 = north, clockwise) and elevation of `sat` seen from `rx`, radians.
void azimuthElevation(const double rx[3], const double sat[3], double& az, double& el);

// ---- Maidenhead locator (8 characters, e.g. "GG66qk48"), from degrees.
std::string maidenhead(double latDeg, double lonDeg, int pairs = 4);

}  // namespace gnss

#endif
