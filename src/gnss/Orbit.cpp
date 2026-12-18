// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Orbit.cpp
//  Layer:  Library libtuiradio-gnss
//
//  What this file does
//  -------------------
//  Satellite position, velocity and clock; the ionosphere and troposphere
//  models (Orbit.h).
//
//  How it fits in
//  --------------
//  Called per measurement epoch for each satellite in the solution, and at
//  1 Hz for every satellite with an almanac (the sky plot).
//
//  Contributing
//  ------------
//  Follow IS-GPS-200 Table 20-IV term by term; the velocity is the
//  position's central difference over kVelocityStep (no second set of
//  formulas to keep in step).  Tests: tests/test_gnss.cpp.
// ============================================================================
#include "gnss/Orbit.h"

#include <cmath>

namespace gnss {

namespace {

const int kKeplerIterations = 30;
const double kKeplerTolerance = 1e-13;
const double kVelocityStep = 0.5;  // s, half the central difference
// Klobuchar (IS-GPS-200 20.3.3.5.2.5)
const double kKlobNightDelay = 5e-9;
const double kKlobMinPeriod = 72000;
const double kKlobPeakTime = 50400;
const double kKlobPhiLimit = 0.416;
const double kSecondsPerDay = 86400;
const double kKlobLocalTimeScale = 4.32e4;
const double kKlobPierceA = 0.0137, kKlobPierceB = 0.11, kKlobPierceC = 0.022;
const double kKlobGeomagLat = 0.064, kKlobGeomagLon = 1.617;
const double kKlobObliqA = 16.0, kKlobObliqB = 0.53;
const double kKlobHalfPiLimit = 1.57;
// Troposphere: 2.47 m zenith-equivalent at sea level (RTCA DO-229 style
// mapping), the scale height of the wet + dry mix.
const double kTropoMetres = 2.47;
const double kTropoElevationTerm = 0.0121;
const double kTropoScaleHeight = 8500.0;

double eccentricAnomaly(double m, double e) {
    double ek = m;
    for (int i = 0; i < kKeplerIterations; ++i) {
        double next = m + e * std::sin(ek);
        if (std::fabs(next - ek) < kKeplerTolerance) {
            ek = next;
            break;
        }
        ek = next;
    }
    return ek;
}

struct Kepler {
    double sqrtA, e, deltaN, m0, toe, omega, i0, idot, omega0, omegaDot, cuc, cus, crc, crs, cic, cis;
};

void keplerPosition(const Kepler& k, double t, double pos[3]) {
    double a = k.sqrtA * k.sqrtA;
    double n0 = std::sqrt(kMu / (a * a * a));
    double tk = timeDiff(t, k.toe);
    double n = n0 + k.deltaN;
    double m = k.m0 + n * tk;
    double e = eccentricAnomaly(m, k.e);
    double nu = std::atan2(std::sqrt(1 - k.e * k.e) * std::sin(e), std::cos(e) - k.e);
    double phi = nu + k.omega;
    double s2 = std::sin(2 * phi), c2 = std::cos(2 * phi);
    double u = phi + k.cus * s2 + k.cuc * c2;
    double r = a * (1 - k.e * std::cos(e)) + k.crs * s2 + k.crc * c2;
    double inc = k.i0 + k.cis * s2 + k.cic * c2 + k.idot * tk;
    double xp = r * std::cos(u), yp = r * std::sin(u);
    double om = k.omega0 + (k.omegaDot - kEarthRotation) * tk - kEarthRotation * k.toe;
    double co = std::cos(om), so = std::sin(om), ci = std::cos(inc);
    pos[0] = xp * co - yp * ci * so;
    pos[1] = xp * so + yp * ci * co;
    pos[2] = yp * std::sin(inc);
}

Kepler fromEphemeris(const Ephemeris& eph) {
    Kepler k = {eph.sqrtA, eph.e,   eph.deltaN, eph.m0,       eph.toe, eph.omega, eph.i0,  eph.idot,
                eph.omega0, eph.omegaDot, eph.cuc, eph.cus, eph.crc, eph.crs, eph.cic, eph.cis};
    return k;
}

Kepler fromAlmanac(const Almanac& alm) {
    Kepler k = {alm.sqrtA, alm.e, 0, alm.m0, alm.toa, alm.omega, alm.inclination, 0, alm.omega0, alm.omegaDot,
                0,         0,     0, 0,      0,       0};
    return k;
}

}  // namespace

void satellitePosition(const Ephemeris& eph, double t, double pos[3]) { keplerPosition(fromEphemeris(eph), t, pos); }

void satelliteState(const Ephemeris& eph, double t, double pos[3], double vel[3]) {
    Kepler k = fromEphemeris(eph);
    keplerPosition(k, t, pos);
    if (!vel) return;
    double a[3], b[3];
    keplerPosition(k, t - kVelocityStep, a);
    keplerPosition(k, t + kVelocityStep, b);
    for (int i = 0; i < 3; ++i) vel[i] = (b[i] - a[i]) / (2 * kVelocityStep);
}

double satelliteClock(const Ephemeris& eph, double t) {
    double dt = timeDiff(t, eph.toc);
    double a = eph.sqrtA * eph.sqrtA;
    double n = std::sqrt(kMu / (a * a * a)) + eph.deltaN;
    double e = eccentricAnomaly(eph.m0 + n * timeDiff(t, eph.toe), eph.e);
    double rel = kRelativisticF * eph.e * eph.sqrtA * std::sin(e);
    return eph.af0 + eph.af1 * dt + eph.af2 * dt * dt + rel - eph.tgd;
}

double satelliteClockDrift(const Ephemeris& eph, double t) {
    return eph.af1 + 2 * eph.af2 * timeDiff(t, eph.toc);
}

void almanacPosition(const Almanac& alm, double t, double pos[3]) {
    Kepler k = fromAlmanac(alm);
    keplerPosition(k, t, pos);
}

double almanacClock(const Almanac& alm, double t) { return alm.af0 + alm.af1 * timeDiff(t, alm.toa); }

double klobuchar(const Iono& iono, const Geodetic& g, double az, double el, double tow) {
    if (!iono.valid) return 0;
    double e = el / kGpsPi;  // semicircles
    double phiU = g.lat / kGpsPi, lamU = g.lon / kGpsPi;
    double psi = kKlobPierceA / (e + kKlobPierceB) - kKlobPierceC;
    double phiI = phiU + psi * std::cos(az);
    if (phiI > kKlobPhiLimit) phiI = kKlobPhiLimit;
    if (phiI < -kKlobPhiLimit) phiI = -kKlobPhiLimit;
    double lamI = lamU + psi * std::sin(az) / std::cos(phiI * kGpsPi);
    double phiM = phiI + kKlobGeomagLat * std::cos((lamI - kKlobGeomagLon) * kGpsPi);
    double t = std::fmod(kKlobLocalTimeScale * lamI + tow, kSecondsPerDay);
    if (t < 0) t += kSecondsPerDay;
    double f = 1 + kKlobObliqA * std::pow(kKlobObliqB - e, 3);
    double per = 0, amp = 0, pm = 1;
    for (int i = 0; i < 4; ++i) {
        per += iono.beta[i] * pm;
        amp += iono.alpha[i] * pm;
        pm *= phiM;
    }
    if (per < kKlobMinPeriod) per = kKlobMinPeriod;
    if (amp < 0) amp = 0;
    double x = 2 * kGpsPi * (t - kKlobPeakTime) / per;
    if (std::fabs(x) >= kKlobHalfPiLimit) return f * kKlobNightDelay;
    return f * (kKlobNightDelay + amp * (1 - x * x / 2 + x * x * x * x / 24));
}

double troposphere(double el, double height) {
    if (el < 0) el = 0;
    double h = height < 0 ? 0 : height;
    return kTropoMetres / (std::sin(el) + kTropoElevationTerm) * std::exp(-h / kTropoScaleHeight);
}

}  // namespace gnss
