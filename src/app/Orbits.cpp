// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/app/Orbits.cpp
//  Layer:  Application (satellite orbits; no drawing, no threads, no clock)
//
//  How it works
//  ------------
//  1. SGP4 / SDP4 as in "Revisiting Spacetrack Report #3" (Vallado et al.,
//     AIAA 2006-6753), WGS-72, improved mode; the names of the terms are the
//     papers'.  The resonance integrator (12 h and 24 h orbits) starts at the
//     epoch on every call, so a Satellite is constant and thread-safe.
//  2. TEME -> earth-fixed by the mean sidereal time (no polar motion).
//  3. The readers skip what is malformed and count it; numbers are checked
//     character by character before strtod sees them.
//  4. Passes: the scan and refinement of esp32-space-observatory's
//     sgp4_passes.py (Copyright (C) 2026 Keven Crick, GPL-3.0-only), extended
//     to orbits that stay up.
// ============================================================================
#include "Orbits.h"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <map>

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include "Json.h"
#include "SafeText.h"

namespace app {

namespace {

const double kPi = 3.14159265358979323846, kTwoPi = 2 * kPi, kRad = kPi / 180;
const double kDaySeconds = 86400, kDayMinutes = 1440;

// WGS-72, which TLEs are made with
const double kMu = 398600.8, kRe = 6378.135;
const double kXke = 60.0 / std::sqrt(kRe * kRe * kRe / kMu);
const double kJ2 = 0.001082616, kJ3 = -0.00000253881, kJ4 = -0.00000165597, kJ3J2 = kJ3 / kJ2;
const double kTwoThirds = 2.0 / 3.0;
const double kDeepMinutes = 225;

const double kFlattening = 1 / 298.257223563;                       // WGS-84
const double kE2 = kFlattening * (2 - kFlattening);
const double kEarthTurn = 7.292115e-5;                              // rad/s
const double kLightKm = 299792.458;                                 // km/s
const double kSunKm = 149597870.7, kSunRadiusKm = 696000;
const double kUnix1950 = -631238400;                                // 1949-12-31 00:00 UTC, the papers' day 0
const double kUnixJ2000Days = 10957.5;                              // Unix days at 2000-01-01 12:00

double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 minus(const Vec3& a, const Vec3& b) { return Vec3(a.x - b.x, a.y - b.y, a.z - b.z); }
double wrap(double a) {
    a = std::fmod(a, kTwoPi);
    return a < 0 ? a + kTwoPi : a;
}

}  // namespace

// ------------------------------------------------------------ deep space --

// The sun's and moon's pull and the resonances (SDP4).
struct Satellite::Deep {
    double gsto, zmol, zmos;
    double e3, ee2, se2, se3, sgh2, sgh3, sgh4, sh2, sh3, si2, si3, sl2, sl3, sl4;
    double xgh2, xgh3, xgh4, xh2, xh3, xi2, xi3, xl2, xl3, xl4;
    double dedt, didt, dmdt, dnodt, domdt;
    int resonance;  // 0 none, 1 one day, 2 half a day
    double d2201, d2211, d3210, d3222, d4410, d4422, d5220, d5232, d5421, d5433, del1, del2, del3, xfact, xlamo;

    void periodic(double t, double& ep, double& inclp, double& nodep, double& argpp, double& mp) const;
    void secular(const Satellite& s, double t, double& em, double& argpm, double& inclm, double& mm, double& nodem, double& nm) const;
};

namespace {
const double kZns = 1.19459e-5, kZes = 0.01675, kZnl = 1.5835218e-4, kZel = 0.05490;
const double kTurnPerMinute = 4.37526908801129966e-3;
}  // namespace

void Satellite::Deep::periodic(double t, double& ep, double& inclp, double& nodep, double& argpp, double& mp) const {
    double zm = zmos + kZns * t, zf = zm + 2 * kZes * std::sin(zm), sinzf = std::sin(zf);
    double f2 = 0.5 * sinzf * sinzf - 0.25, f3 = -0.5 * sinzf * std::cos(zf);
    double pe = se2 * f2 + se3 * f3, pinc = si2 * f2 + si3 * f3, pl = sl2 * f2 + sl3 * f3 + sl4 * sinzf;
    double pgh = sgh2 * f2 + sgh3 * f3 + sgh4 * sinzf, ph = sh2 * f2 + sh3 * f3;
    zm = zmol + kZnl * t;
    zf = zm + 2 * kZel * std::sin(zm);
    sinzf = std::sin(zf);
    f2 = 0.5 * sinzf * sinzf - 0.25;
    f3 = -0.5 * sinzf * std::cos(zf);
    pe += ee2 * f2 + e3 * f3;
    pinc += xi2 * f2 + xi3 * f3;
    pl += xl2 * f2 + xl3 * f3 + xl4 * sinzf;
    pgh += xgh2 * f2 + xgh3 * f3 + xgh4 * sinzf;
    ph += xh2 * f2 + xh3 * f3;

    inclp += pinc;
    ep += pe;
    const double sinip = std::sin(inclp), cosip = std::cos(inclp);
    if (inclp >= 0.2) {
        ph /= sinip;
        pgh -= cosip * ph;
        argpp += pgh;
        nodep += ph;
        mp += pl;
        return;
    }
    // low inclination: Lyddane's variables
    const double sinop = std::sin(nodep), cosop = std::cos(nodep);
    const double alfdp = sinip * sinop + ph * cosop + pinc * cosip * sinop;
    const double betdp = sinip * cosop - ph * sinop + pinc * cosip * cosop;
    nodep = std::fmod(nodep, kTwoPi);
    const double xls = mp + argpp + cosip * nodep + pl + pgh - pinc * nodep * sinip, before = nodep;
    nodep = std::atan2(alfdp, betdp);
    if (std::fabs(before - nodep) > kPi) nodep += nodep < before ? kTwoPi : -kTwoPi;
    mp += pl;
    argpp = xls - mp - cosip * nodep;
}

void Satellite::Deep::secular(const Satellite& s, double t, double& em, double& argpm, double& inclm, double& mm, double& nodem, double& nm) const {
    const double g22 = 5.7686396, g32 = 0.95240898, g44 = 1.8014998, g52 = 1.0508330, g54 = 4.4108898;
    const double fasx2 = 0.13130908, fasx4 = 2.8843198, fasx6 = 0.37448087;
    const double step = 720, step2 = 259200;
    const double theta = std::fmod(gsto + t * kTurnPerMinute, kTwoPi);
    em += dedt * t;
    inclm += didt * t;
    argpm += domdt * t;
    nodem += dnodt * t;
    mm += dmdt * t;
    if (!resonance) return;

    const double delt = t > 0 ? step : -step;
    double atime = 0, xni = s.no_, xli = xlamo, xndt = 0, xnddt = 0, xldot = 0;
    for (;;) {
        if (resonance == 1) {
            xndt = del1 * std::sin(xli - fasx2) + del2 * std::sin(2 * (xli - fasx4)) + del3 * std::sin(3 * (xli - fasx6));
            xnddt = del1 * std::cos(xli - fasx2) + 2 * del2 * std::cos(2 * (xli - fasx4)) + 3 * del3 * std::cos(3 * (xli - fasx6));
        } else {
            const double xomi = s.argpo_ + s.argpdot_ * atime, x2omi = xomi + xomi, x2li = xli + xli;
            xndt = d2201 * std::sin(x2omi + xli - g22) + d2211 * std::sin(xli - g22) + d3210 * std::sin(xomi + xli - g32) +
                   d3222 * std::sin(-xomi + xli - g32) + d4410 * std::sin(x2omi + x2li - g44) + d4422 * std::sin(x2li - g44) +
                   d5220 * std::sin(xomi + xli - g52) + d5232 * std::sin(-xomi + xli - g52) + d5421 * std::sin(xomi + x2li - g54) +
                   d5433 * std::sin(-xomi + x2li - g54);
            xnddt = d2201 * std::cos(x2omi + xli - g22) + d2211 * std::cos(xli - g22) + d3210 * std::cos(xomi + xli - g32) +
                    d3222 * std::cos(-xomi + xli - g32) + d5220 * std::cos(xomi + xli - g52) + d5232 * std::cos(-xomi + xli - g52) +
                    2 * (d4410 * std::cos(x2omi + x2li - g44) + d4422 * std::cos(x2li - g44) + d5421 * std::cos(xomi + x2li - g54) +
                         d5433 * std::cos(-xomi + x2li - g54));
        }
        xldot = xni + xfact;
        xnddt *= xldot;
        if (std::fabs(t - atime) < step) break;
        xli += xldot * delt + xndt * step2;
        xni += xndt * delt + xnddt * step2;
        atime += delt;
    }
    const double ft = t - atime;
    nm = xni + xndt * ft + xnddt * ft * ft * 0.5;
    const double xl = xli + xldot * ft + xndt * ft * ft * 0.5;
    mm = resonance == 1 ? xl - nodem - argpm + theta : xl - 2 * nodem + 2 * theta;
}

void Satellite::initDeep(double epoch, double eccSq, double eccRest, double sini, double cosi) {
    std::shared_ptr<Deep> made = std::make_shared<Deep>();
    Deep& d = *made;
    std::memset(&d, 0, sizeof d);
    d.gsto = siderealAngle(elements_.epoch);

    // ---- the sun's and the moon's terms (dscom)
    const double c1ss = 2.9864797e-6, c1l = 4.7968065e-7, zsinis = 0.39785416, zcosis = 0.91744867, zcosgs = 0.1945905, zsings = -0.98088458;
    const double em = ecco_, emsq = eccSq, betasq = eccRest, rtemsq = std::sqrt(betasq);
    const double snodm = std::sin(nodeo_), cnodm = std::cos(nodeo_), sinomm = std::sin(argpo_), cosomm = std::cos(argpo_);
    const double day = epoch + 18261.5;
    const double xnodce = std::fmod(4.5236020 - 9.2422029e-4 * day, kTwoPi), stem = std::sin(xnodce), ctem = std::cos(xnodce);
    const double zcosil = 0.91375164 - 0.03568096 * ctem, zsinil = std::sqrt(1 - zcosil * zcosil);
    const double zsinhl = 0.089683511 * stem / zsinil, zcoshl = std::sqrt(1 - zsinhl * zsinhl);
    const double gam = 5.8351514 + 0.0019443680 * day;
    const double zx = gam + std::atan2(0.39785416 * stem / zsinil, zcoshl * ctem + 0.91744867 * zsinhl * stem) - xnodce;

    double s1 = 0, s2 = 0, s3 = 0, s4 = 0, s5 = 0, s6 = 0, s7 = 0;
    double z1 = 0, z2 = 0, z3 = 0, z11 = 0, z12 = 0, z13 = 0, z21 = 0, z22 = 0, z23 = 0, z31 = 0, z32 = 0, z33 = 0;
    double ss1 = 0, ss2 = 0, ss3 = 0, ss4 = 0, ss5 = 0, sz1 = 0, sz3 = 0, sz11 = 0, sz13 = 0, sz21 = 0, sz23 = 0, sz31 = 0, sz33 = 0;
    double zcosg = zcosgs, zsing = zsings, zcosi = zcosis, zsini = zsinis, zcosh = cnodm, zsinh = snodm, cc = c1ss;
    for (int body = 0; body < 2; ++body) {
        const double a1 = zcosg * zcosh + zsing * zcosi * zsinh, a3 = -zsing * zcosh + zcosg * zcosi * zsinh;
        const double a7 = -zcosg * zsinh + zsing * zcosi * zcosh, a8 = zsing * zsini;
        const double a9 = zsing * zsinh + zcosg * zcosi * zcosh, a10 = zcosg * zsini;
        const double a2 = cosi * a7 + sini * a8, a4 = cosi * a9 + sini * a10, a5 = -sini * a7 + cosi * a8, a6 = -sini * a9 + cosi * a10;
        const double x1 = a1 * cosomm + a2 * sinomm, x2 = a3 * cosomm + a4 * sinomm, x3 = -a1 * sinomm + a2 * cosomm, x4 = -a3 * sinomm + a4 * cosomm;
        const double x5 = a5 * sinomm, x6 = a6 * sinomm, x7 = a5 * cosomm, x8 = a6 * cosomm;
        z31 = 12 * x1 * x1 - 3 * x3 * x3;
        z32 = 24 * x1 * x2 - 6 * x3 * x4;
        z33 = 12 * x2 * x2 - 3 * x4 * x4;
        z1 = 3 * (a1 * a1 + a2 * a2) + z31 * emsq;
        z2 = 6 * (a1 * a3 + a2 * a4) + z32 * emsq;
        z3 = 3 * (a3 * a3 + a4 * a4) + z33 * emsq;
        z11 = -6 * a1 * a5 + emsq * (-24 * x1 * x7 - 6 * x3 * x5);
        z12 = -6 * (a1 * a6 + a3 * a5) + emsq * (-24 * (x2 * x7 + x1 * x8) - 6 * (x3 * x6 + x4 * x5));
        z13 = -6 * a3 * a6 + emsq * (-24 * x2 * x8 - 6 * x4 * x6);
        z21 = 6 * a2 * a5 + emsq * (24 * x1 * x5 - 6 * x3 * x7);
        z22 = 6 * (a4 * a5 + a2 * a6) + emsq * (24 * (x2 * x5 + x1 * x6) - 6 * (x4 * x7 + x3 * x8));
        z23 = 6 * a4 * a6 + emsq * (24 * x2 * x6 - 6 * x4 * x8);
        z1 = z1 + z1 + betasq * z31;
        z2 = z2 + z2 + betasq * z32;
        z3 = z3 + z3 + betasq * z33;
        s3 = cc / no_;
        s2 = -0.5 * s3 / rtemsq;
        s4 = s3 * rtemsq;
        s1 = -15 * em * s4;
        s5 = x1 * x3 + x2 * x4;
        s6 = x2 * x3 + x1 * x4;
        s7 = x2 * x4 - x1 * x3;
        if (body == 0) {
            ss1 = s1; ss2 = s2; ss3 = s3; ss4 = s4; ss5 = s5;
            sz1 = z1; sz3 = z3; sz11 = z11; sz13 = z13; sz21 = z21; sz23 = z23; sz31 = z31; sz33 = z33;
            d.se2 = 2 * s1 * s6;
            d.se3 = 2 * s1 * s7;
            d.si2 = 2 * s2 * z12;
            d.si3 = 2 * s2 * (z13 - z11);
            d.sl2 = -2 * s3 * z2;
            d.sl3 = -2 * s3 * (z3 - z1);
            d.sl4 = -2 * s3 * (-21 - 9 * emsq) * kZes;
            d.sgh2 = 2 * s4 * z32;
            d.sgh3 = 2 * s4 * (z33 - z31);
            d.sgh4 = -18 * s4 * kZes;
            d.sh2 = -2 * s2 * z22;
            d.sh3 = -2 * s2 * (z23 - z21);
            zcosg = std::cos(zx);
            zsing = std::sin(zx);
            zcosi = zcosil;
            zsini = zsinil;
            zcosh = zcoshl * cnodm + zsinhl * snodm;
            zsinh = snodm * zcoshl - cnodm * zsinhl;
            cc = c1l;
        }
    }
    d.zmol = std::fmod(4.7199672 + 0.22997150 * day - gam, kTwoPi);
    d.zmos = std::fmod(6.2565837 + 0.017201977 * day, kTwoPi);
    d.ee2 = 2 * s1 * s6;
    d.e3 = 2 * s1 * s7;
    d.xi2 = 2 * s2 * z12;
    d.xi3 = 2 * s2 * (z13 - z11);
    d.xl2 = -2 * s3 * z2;
    d.xl3 = -2 * s3 * (z3 - z1);
    d.xl4 = -2 * s3 * (-21 - 9 * emsq) * kZel;
    d.xgh2 = 2 * s4 * z32;
    d.xgh3 = 2 * s4 * (z33 - z31);
    d.xgh4 = -18 * s4 * kZel;
    d.xh2 = -2 * s2 * z22;
    d.xh3 = -2 * s2 * (z23 - z21);

    // ---- secular rates and resonances (dsinit)
    const double q22 = 1.7891679e-6, q31 = 2.1460748e-6, q33 = 2.2123015e-7;
    const double root22 = 1.7891679e-6, root44 = 7.3636953e-9, root54 = 2.1765803e-9, root32 = 3.7393792e-7, root52 = 1.1428639e-7;
    const double kFlat = 5.2359877e-2;  // 3 degrees: the node terms are left out
    const double nm = no_, sini2 = sini * sini, cosisq = cosi * cosi;
    d.resonance = nm > 0.0034906585 && nm < 0.0052359877 ? 1 : nm >= 8.26e-3 && nm <= 9.24e-3 && em >= 0.5 ? 2 : 0;
    const bool flat = inclo_ < kFlat || inclo_ > kPi - kFlat;
    double shs = flat ? 0 : -kZns * ss2 * (sz21 + sz23);
    if (sini != 0) shs /= sini;
    const double sgs = ss4 * kZns * (sz31 + sz33 - 6) - cosi * shs;
    const double shll = flat ? 0 : -kZnl * s2 * (z21 + z23);
    d.dedt = ss1 * kZns * ss5 + s1 * kZnl * s5;
    d.didt = ss2 * kZns * (sz11 + sz13) + s2 * kZnl * (z11 + z13);
    d.dmdt = -kZns * ss3 * (sz1 + sz3 - 14 - 6 * emsq) - kZnl * s3 * (z1 + z3 - 14 - 6 * emsq);
    d.domdt = sgs + s4 * kZnl * (z31 + z33 - 6);
    d.dnodt = shs;
    if (sini != 0) {
        d.domdt -= cosi / sini * shll;
        d.dnodt += shll / sini;
    }
    const double theta = std::fmod(d.gsto, kTwoPi), aonv = std::pow(nm / kXke, kTwoThirds);
    if (d.resonance == 2) {
        const double eoc = em * emsq, g201 = -0.306 - (em - 0.64) * 0.440;
        double g211, g310, g322, g410, g422, g520, g521, g532, g533;
        if (em <= 0.65) {
            g211 = 3.616 - 13.2470 * em + 16.2900 * emsq;
            g310 = -19.302 + 117.3900 * em - 228.4190 * emsq + 156.5910 * eoc;
            g322 = -18.9068 + 109.7927 * em - 214.6334 * emsq + 146.5816 * eoc;
            g410 = -41.122 + 242.6940 * em - 471.0940 * emsq + 313.9530 * eoc;
            g422 = -146.407 + 841.8800 * em - 1629.014 * emsq + 1083.4350 * eoc;
            g520 = -532.114 + 3017.977 * em - 5740.032 * emsq + 3708.2760 * eoc;
        } else {
            g211 = -72.099 + 331.819 * em - 508.738 * emsq + 266.724 * eoc;
            g310 = -346.844 + 1582.851 * em - 2415.925 * emsq + 1246.113 * eoc;
            g322 = -342.585 + 1554.908 * em - 2366.899 * emsq + 1215.972 * eoc;
            g410 = -1052.797 + 4758.686 * em - 7193.992 * emsq + 3651.957 * eoc;
            g422 = -3581.690 + 16178.110 * em - 24462.770 * emsq + 12422.520 * eoc;
            g520 = em > 0.715 ? -5149.66 + 29936.92 * em - 54087.36 * emsq + 31324.56 * eoc : 1464.74 - 4664.75 * em + 3763.64 * emsq;
        }
        if (em < 0.7) {
            g533 = -919.22770 + 4988.6100 * em - 9064.7700 * emsq + 5542.21 * eoc;
            g521 = -822.71072 + 4568.6173 * em - 8491.4146 * emsq + 5337.524 * eoc;
            g532 = -853.66600 + 4690.2500 * em - 8624.7700 * emsq + 5341.4 * eoc;
        } else {
            g533 = -37995.780 + 161616.52 * em - 229838.20 * emsq + 109377.94 * eoc;
            g521 = -51752.104 + 218913.95 * em - 309468.16 * emsq + 146349.42 * eoc;
            g532 = -40023.880 + 170470.89 * em - 242699.48 * emsq + 115605.82 * eoc;
        }
        const double f220 = 0.75 * (1 + 2 * cosi + cosisq), f221 = 1.5 * sini2;
        const double f321 = 1.875 * sini * (1 - 2 * cosi - 3 * cosisq), f322 = -1.875 * sini * (1 + 2 * cosi - 3 * cosisq);
        const double f441 = 35 * sini2 * f220, f442 = 39.3750 * sini2 * sini2;
        const double f522 = 9.84375 * sini * (sini2 * (1 - 2 * cosi - 5 * cosisq) + 0.33333333 * (-2 + 4 * cosi + 6 * cosisq));
        const double f523 = sini * (4.92187512 * sini2 * (-2 - 4 * cosi + 10 * cosisq) + 6.56250012 * (1 + 2 * cosi - 3 * cosisq));
        const double f542 = 29.53125 * sini * (2 - 8 * cosi + cosisq * (-12 + 8 * cosi + 10 * cosisq));
        const double f543 = 29.53125 * sini * (-2 - 8 * cosi + cosisq * (12 + 8 * cosi - 10 * cosisq));
        double k = 3 * nm * nm * aonv * aonv, q = k * root22;
        d.d2201 = q * f220 * g201;
        d.d2211 = q * f221 * g211;
        k *= aonv;
        q = k * root32;
        d.d3210 = q * f321 * g310;
        d.d3222 = q * f322 * g322;
        k *= aonv;
        q = 2 * k * root44;
        d.d4410 = q * f441 * g410;
        d.d4422 = q * f442 * g422;
        k *= aonv;
        q = k * root52;
        d.d5220 = q * f522 * g520;
        d.d5232 = q * f523 * g532;
        q = 2 * k * root54;
        d.d5421 = q * f542 * g521;
        d.d5433 = q * f543 * g533;
        d.xlamo = std::fmod(mo_ + nodeo_ + nodeo_ - theta - theta, kTwoPi);
        d.xfact = mdot_ + d.dmdt + 2 * (nodedot_ + d.dnodt - kTurnPerMinute) - no_;
    } else if (d.resonance == 1) {
        const double g200 = 1 + emsq * (-2.5 + 0.8125 * emsq), g310 = 1 + 2 * emsq, g300 = 1 + emsq * (-6 + 6.60937 * emsq);
        const double c = 1 + cosi, f220 = 0.75 * c * c, f311 = 0.9375 * sini2 * (1 + 3 * cosi) - 0.75 * c, f330 = 1.875 * c * c * c;
        const double k = 3 * nm * nm * aonv * aonv;
        d.del2 = 2 * k * f220 * g200 * q22;
        d.del3 = 3 * k * f330 * g300 * q33 * aonv;
        d.del1 = k * f311 * g310 * q31 * aonv;
        d.xlamo = std::fmod(mo_ + nodeo_ + argpo_ - theta, kTwoPi);
        d.xfact = mdot_ + argpdot_ + nodedot_ - kTurnPerMinute + d.dmdt + d.domdt + d.dnodt - no_;
    }
    deep_ = made;
}

// ------------------------------------------------------------------ SGP4 --

const double Satellite::kMaxAgeDays = 3653;  // ten years
const double Satellite::kMaxResonantAgeDays = 60;  // bounds the resonance integrator, which starts again from the epoch

Satellite::Satellite()
    : constellation_(Constellation::Other), valid_(false), simple_(false), ecco_(0), inclo_(0), nodeo_(0), argpo_(0), mo_(0), no_(0),
      bstar_(0), ao_(0), con41_(0), x1mth2_(0), x7thm1_(0), cc1_(0), cc4_(0), cc5_(0), d2_(0), d3_(0), d4_(0), delmo_(0), eta_(0),
      sinmao_(0), argpdot_(0), mdot_(0), nodedot_(0), omgcof_(0), xmcof_(0), nodecf_(0), t2cof_(0), t3cof_(0), t4cof_(0), t5cof_(0),
      xlcof_(0), aycof_(0) {}

double Satellite::periodMinutes() const { return no_ > 0 ? kTwoPi / no_ : 0; }

bool Satellite::init(const Elements& e) {
    const double kMostTurns = 20;  // a day; an orbit at the ground makes 17
    valid_ = false;
    deep_.reset();
    elements_ = e;
    constellation_ = constellationOf(e.name);
    if (!(e.motion > 0 && e.motion <= kMostTurns) || !(e.eccentricity >= 0 && e.eccentricity < 1) || !(e.inclination >= 0 && e.inclination <= 180) ||
        !(std::fabs(e.node) <= 360) || !(std::fabs(e.perigee) <= 360) || !(std::fabs(e.anomaly) <= 360) || !(std::fabs(e.bstar) < 10) ||
        !std::isfinite(e.epoch))
        return false;
    ecco_ = e.eccentricity;
    inclo_ = e.inclination * kRad;
    nodeo_ = e.node * kRad;
    argpo_ = e.perigee * kRad;
    mo_ = e.anomaly * kRad;
    bstar_ = e.bstar;
    const double kozai = e.motion * kTwoPi / kDayMinutes;

    // ---- the mean motion as Brouwer defines it
    const double eccsq = ecco_ * ecco_, omeosq = 1 - eccsq, rteosq = std::sqrt(omeosq), cosio = std::cos(inclo_), cosio2 = cosio * cosio;
    const double ak = std::pow(kXke / kozai, kTwoThirds), d1 = 0.75 * kJ2 * (3 * cosio2 - 1) / (rteosq * omeosq);
    double del = d1 / (ak * ak);
    const double adel = ak * (1 - del * del - del * (1.0 / 3.0 + 134 * del * del / 81));
    del = d1 / (adel * adel);
    no_ = kozai / (1 + del);
    ao_ = std::pow(kXke / no_, kTwoThirds);
    const double sinio = std::sin(inclo_), po = ao_ * omeosq, con42 = 1 - 5 * cosio2, posq = po * po, rp = ao_ * (1 - ecco_);
    con41_ = 3 * cosio2 - 1;
    if (!(no_ > 0) || !std::isfinite(ao_)) return false;

    // ---- drag
    simple_ = rp < 220 / kRe + 1;
    double sfour = 78 / kRe + 1, qzms24 = std::pow((120 - 78) / kRe, 4);
    const double perige = (rp - 1) * kRe;
    if (perige < 156) {
        sfour = perige < 98 ? 20 : perige - 78;
        qzms24 = std::pow((120 - sfour) / kRe, 4);
        sfour = sfour / kRe + 1;
    }
    const double pinvsq = 1 / posq, tsi = 1 / (ao_ - sfour);
    eta_ = ao_ * ecco_ * tsi;
    const double etasq = eta_ * eta_, eeta = ecco_ * eta_, psisq = std::fabs(1 - etasq), coef = qzms24 * std::pow(tsi, 4), coef1 = coef / std::pow(psisq, 3.5);
    const double cc2 = coef1 * no_ * (ao_ * (1 + 1.5 * etasq + eeta * (4 + etasq)) + 0.375 * kJ2 * tsi / psisq * con41_ * (8 + 3 * etasq * (8 + etasq)));
    cc1_ = bstar_ * cc2;
    const double cc3 = ecco_ > 1e-4 ? -2 * coef * tsi * kJ3J2 * no_ * sinio / ecco_ : 0;
    x1mth2_ = 1 - cosio2;
    cc4_ = 2 * no_ * coef1 * ao_ * omeosq *
           (eta_ * (2 + 0.5 * etasq) + ecco_ * (0.5 + 2 * etasq) -
            kJ2 * tsi / (ao_ * psisq) *
                (-3 * con41_ * (1 - 2 * eeta + etasq * (1.5 - 0.5 * eeta)) + 0.75 * x1mth2_ * (2 * etasq - eeta * (1 + etasq)) * std::cos(2 * argpo_)));
    cc5_ = 2 * coef1 * ao_ * omeosq * (1 + 2.75 * (etasq + eeta) + eeta * etasq);

    // ---- the earth's oblateness
    const double cosio4 = cosio2 * cosio2, temp1 = 1.5 * kJ2 * pinvsq * no_, temp2 = 0.5 * temp1 * kJ2 * pinvsq, temp3 = -0.46875 * kJ4 * pinvsq * pinvsq * no_;
    mdot_ = no_ + 0.5 * temp1 * rteosq * con41_ + 0.0625 * temp2 * rteosq * (13 - 78 * cosio2 + 137 * cosio4);
    argpdot_ = -0.5 * temp1 * con42 + 0.0625 * temp2 * (7 - 114 * cosio2 + 395 * cosio4) + temp3 * (3 - 36 * cosio2 + 49 * cosio4);
    const double xhdot1 = -temp1 * cosio;
    nodedot_ = xhdot1 + (0.5 * temp2 * (4 - 19 * cosio2) + 2 * temp3 * (3 - 7 * cosio2)) * cosio;
    omgcof_ = bstar_ * cc3 * std::cos(argpo_);
    xmcof_ = ecco_ > 1e-4 ? -kTwoThirds * coef * bstar_ / eeta : 0;
    nodecf_ = 3.5 * omeosq * xhdot1 * cc1_;
    t2cof_ = 1.5 * cc1_;
    const double kNearPi = 1.5e-12;
    xlcof_ = -0.25 * kJ3J2 * sinio * (3 + 5 * cosio) / (std::fabs(cosio + 1) > kNearPi ? 1 + cosio : kNearPi);
    aycof_ = -0.5 * kJ3J2 * sinio;
    delmo_ = std::pow(1 + eta_ * std::cos(mo_), 3);
    sinmao_ = std::sin(mo_);
    x7thm1_ = 7 * cosio2 - 1;
    if (kTwoPi / no_ >= kDeepMinutes) {
        simple_ = true;
        initDeep((e.epoch - kUnix1950) / kDaySeconds, eccsq, omeosq, sinio, cosio);
    }
    d2_ = d3_ = d4_ = t3cof_ = t4cof_ = t5cof_ = 0;
    if (!simple_) {
        const double cc1sq = cc1_ * cc1_;
        d2_ = 4 * ao_ * tsi * cc1sq;
        const double temp = d2_ * tsi * cc1_ / 3;
        d3_ = (17 * ao_ + sfour) * temp;
        d4_ = 0.5 * temp * ao_ * tsi * (221 * ao_ + 31 * sfour) * cc1_;
        t3cof_ = d2_ + 2 * cc1sq;
        t4cof_ = 0.25 * (3 * d3_ + cc1_ * (12 * d2_ + 10 * cc1sq));
        t5cof_ = 0.2 * (3 * d4_ + 12 * cc1_ * d3_ + 6 * d2_ * d2_ + 15 * cc1sq * (2 * d2_ + cc1sq));
    }
    valid_ = true;
    return true;
}

bool Satellite::propagate(double t, Vec3& position, Vec3& velocity) const {
    if (!valid_ || !(std::fabs(t) <= kMaxAgeDays * kDayMinutes)) return false;
    if (deep_ && deep_->resonance && std::fabs(t) > kMaxResonantAgeDays * kDayMinutes) return false;
    // ---- secular
    const double xmdf = mo_ + mdot_ * t, argpdf = argpo_ + argpdot_ * t, t2 = t * t;
    double argpm = argpdf, mm = xmdf, nodem = nodeo_ + nodedot_ * t + nodecf_ * t2;
    double tempa = 1 - cc1_ * t, tempe = bstar_ * cc4_ * t, templ = t2cof_ * t2;
    if (!simple_) {
        const double q = 1 + eta_ * std::cos(xmdf), temp = omgcof_ * t + xmcof_ * (q * q * q - delmo_), t3 = t2 * t, t4 = t3 * t;
        mm = xmdf + temp;
        argpm = argpdf - temp;
        tempa -= d2_ * t2 + d3_ * t3 + d4_ * t4;
        tempe += bstar_ * cc5_ * (std::sin(mm) - sinmao_);
        templ += t3cof_ * t3 + t4 * (t4cof_ + t * t5cof_);
    }
    double nm = no_, em = ecco_, inclm = inclo_;
    if (deep_) deep_->secular(*this, t, em, argpm, inclm, mm, nodem, nm);
    if (!(nm > 0)) return false;
    const double am = std::pow(kXke / nm, kTwoThirds) * tempa * tempa;
    nm = kXke / (am * std::sqrt(am));
    em -= tempe;
    if (!(em < 1 && em >= -0.001)) return false;
    em = std::max(em, 1e-6);
    mm += no_ * templ;
    const double xlm = mm + argpm + nodem;
    nodem = std::fmod(nodem, kTwoPi);
    argpm = std::fmod(argpm, kTwoPi);
    mm = std::fmod(std::fmod(xlm, kTwoPi) - argpm - nodem, kTwoPi);

    // ---- long periods
    double ep = em, xincp = inclm, argpp = argpm, nodep = nodem, mp = mm, aycof = aycof_, xlcof = xlcof_;
    double con41 = con41_, x1mth2 = x1mth2_, x7thm1 = x7thm1_;
    if (deep_) {
        deep_->periodic(t, ep, xincp, nodep, argpp, mp);
        if (xincp < 0) {
            xincp = -xincp;
            nodep += kPi;
            argpp -= kPi;
        }
        if (!(ep >= 0 && ep <= 1)) return false;
    }
    const double sinip = std::sin(xincp), cosip = std::cos(xincp);
    if (deep_) {
        const double kNearPi = 1.5e-12, c2 = cosip * cosip;
        aycof = -0.5 * kJ3J2 * sinip;
        xlcof = -0.25 * kJ3J2 * sinip * (3 + 5 * cosip) / (std::fabs(cosip + 1) > kNearPi ? 1 + cosip : kNearPi);
        con41 = 3 * c2 - 1;
        x1mth2 = 1 - c2;
        x7thm1 = 7 * c2 - 1;
    }
    const double axnl = ep * std::cos(argpp), inv = 1 / (am * (1 - ep * ep)), aynl = ep * std::sin(argpp) + inv * aycof;
    const double xl = mp + argpp + nodep + inv * xlcof * axnl;

    // ---- Kepler
    const int kTurns = 10;
    const double kClose = 1e-12, kMostStep = 0.95, u0 = std::fmod(xl - nodep, kTwoPi);
    double eo = u0, sineo = 0, coseo = 0;
    for (int i = 0; i < kTurns; ++i) {
        sineo = std::sin(eo);
        coseo = std::cos(eo);
        double step = (u0 - aynl * coseo + axnl * sineo - eo) / (1 - coseo * axnl - sineo * aynl);
        step = std::max(-kMostStep, std::min(kMostStep, step));
        eo += step;
        if (std::fabs(step) < kClose) break;
    }
    // ---- short periods
    const double ecose = axnl * coseo + aynl * sineo, esine = axnl * sineo - aynl * coseo, el2 = axnl * axnl + aynl * aynl, pl = am * (1 - el2);
    if (!(pl >= 0)) return false;
    const double rl = am * (1 - ecose), rdotl = std::sqrt(am) * esine / rl, rvdotl = std::sqrt(pl) / rl, betal = std::sqrt(1 - el2), temp = esine / (1 + betal);
    const double sinu = am / rl * (sineo - aynl - axnl * temp), cosu = am / rl * (coseo - axnl + aynl * temp);
    const double sin2u = (cosu + cosu) * sinu, cos2u = 1 - 2 * sinu * sinu, t1 = 0.5 * kJ2 / pl, tt2 = t1 / pl;
    const double mrt = rl * (1 - 1.5 * tt2 * betal * con41) + 0.5 * t1 * x1mth2 * cos2u;
    if (!(mrt >= 1)) return false;  // under the ground: decayed
    const double su = std::atan2(sinu, cosu) - 0.25 * tt2 * x7thm1 * sin2u, xnode = nodep + 1.5 * tt2 * cosip * sin2u;
    const double xinc = xincp + 1.5 * tt2 * cosip * sinip * cos2u;
    const double mvt = rdotl - nm * t1 * x1mth2 * sin2u / kXke, rvdot = rvdotl + nm * t1 * (x1mth2 * cos2u + 1.5 * con41) / kXke;
    const double sinsu = std::sin(su), cossu = std::cos(su), snod = std::sin(xnode), cnod = std::cos(xnode), sini = std::sin(xinc), cosi = std::cos(xinc);
    const double xmx = -snod * cosi, xmy = cnod * cosi;
    const Vec3 u(xmx * sinsu + cnod * cossu, xmy * sinsu + snod * cossu, sini * sinsu);
    const Vec3 v(xmx * cossu - cnod * sinsu, xmy * cossu - snod * sinsu, sini * cossu);
    const double r = mrt * kRe, k = kRe * kXke / 60;
    position = Vec3(r * u.x, r * u.y, r * u.z);
    velocity = Vec3(k * (mvt * u.x + rvdot * v.x), k * (mvt * u.y + rvdot * v.y), k * (mvt * u.z + rvdot * v.z));
    return true;
}

// ------------------------------------------------------------ the earth --

double siderealAngle(double unixSeconds) {
    const double days = unixSeconds / kDaySeconds - kUnixJ2000Days, T = days / 36525;
    const double seconds = 67310.54841 + (876600.0 * 3600 + 8640184.812866) * T + 0.093104 * T * T - 6.2e-6 * T * T * T;
    return wrap(std::fmod(seconds, kDaySeconds) / 240 * kRad);
}

namespace {
Vec3 turn(const Vec3& p, double c, double s) { return Vec3(c * p.x + s * p.y, c * p.y - s * p.x, p.z); }

// The sun in the equatorial frame of date, unit vector (the almanac's short formula).
Vec3 sunInertial(double unixSeconds) {
    const double n = unixSeconds / kDaySeconds - kUnixJ2000Days, g = (357.528 + 0.9856003 * n) * kRad;
    const double l = (280.460 + 0.9856474 * n + 1.915 * std::sin(g) + 0.020 * std::sin(2 * g)) * kRad, e = (23.439 - 4e-7 * n) * kRad;
    return Vec3(std::cos(l), std::cos(e) * std::sin(l), std::sin(e) * std::sin(l));
}
}  // namespace

Vec3 sunDirection(double unixSeconds) {
    const double g = siderealAngle(unixSeconds);
    return turn(sunInertial(unixSeconds), std::cos(g), std::sin(g));
}

Vec3 geodeticToEcef(double latDeg, double lonDeg, double heightKm) {
    const double la = latDeg * kRad, lo = lonDeg * kRad, s = std::sin(la), n = kEarthRadiusKm / std::sqrt(1 - kE2 * s * s);
    return Vec3((n + heightKm) * std::cos(la) * std::cos(lo), (n + heightKm) * std::cos(la) * std::sin(lo), (n * (1 - kE2) + heightKm) * s);
}

void ecefToGeodetic(const Vec3& p, double& latDeg, double& lonDeg, double& heightKm) {
    const int kTurns = 5;
    const double r = std::sqrt(p.x * p.x + p.y * p.y);
    double lat = std::atan2(p.z, r * (1 - kE2)), n = kEarthRadiusKm;
    for (int i = 0; i < kTurns; ++i) {
        const double s = std::sin(lat);
        n = kEarthRadiusKm / std::sqrt(1 - kE2 * s * s);
        lat = std::atan2(p.z + kE2 * n * s, r);
    }
    const double s = std::sin(lat), c = std::cos(lat);
    latDeg = lat / kRad;
    lonDeg = std::atan2(p.y, p.x) / kRad;
    heightKm = r * c + p.z * s - kEarthRadiusKm * std::sqrt(1 - kE2 * s * s);
}

bool Satellite::at(double unixSeconds, OrbitState& state) const {
    Vec3 r, v;
    if (!propagate((unixSeconds - elements_.epoch) / 60, r, v)) return false;
    const double g = siderealAngle(unixSeconds), c = std::cos(g), s = std::sin(g);
    state.time = unixSeconds;
    state.position = turn(r, c, s);
    state.velocity = turn(v, c, s);
    state.velocity.x += kEarthTurn * state.position.y;
    state.velocity.y -= kEarthTurn * state.position.x;
    ecefToGeodetic(state.position, state.latitude, state.longitude, state.heightKm);
    // In full shadow when the earth's disc covers the sun's.
    const Vec3 sun = sunInertial(unixSeconds);
    const double along = dot(r, sun), d = std::sqrt(dot(r, r));
    state.sunlit = along >= 0;
    if (!state.sunlit) {
        const double apart = std::acos(std::min(1.0, -along / d));
        state.sunlit = apart > std::asin(std::min(1.0, kEarthRadiusKm / d)) - kSunRadiusKm / kSunKm;
    }
    return true;
}

std::vector<Vec3> Satellite::ring(double unixSeconds, int points) const {
    const int kMostPoints = 4096;
    std::vector<Vec3> out;
    points = std::max(2, std::min(points, kMostPoints));
    const double g = siderealAngle(unixSeconds), c = std::cos(g), s = std::sin(g), start = (unixSeconds - elements_.epoch) / 60;
    for (int i = 0; i < points; ++i) {
        Vec3 r, v;
        if (!propagate(start + periodMinutes() * i / points, r, v)) return std::vector<Vec3>();
        out.push_back(turn(r, c, s));
    }
    out.push_back(out.front());
    return out;
}

LookAngles look(const Observer& o, const OrbitState& s) {
    const double la = o.latitude * kRad, lo = o.longitude * kRad, sa = std::sin(la), ca = std::cos(la), so = std::sin(lo), co = std::cos(lo);
    const Vec3 d = minus(s.position, geodeticToEcef(o.latitude, o.longitude, o.heightKm));
    const Vec3 up(ca * co, ca * so, sa), east(-so, co, 0), north(-sa * co, -sa * so, ca);
    LookAngles a;
    a.rangeKm = std::sqrt(dot(d, d));
    if (a.rangeKm <= 0) return a;
    a.elevation = std::asin(std::max(-1.0, std::min(1.0, dot(d, up) / a.rangeKm))) / kRad;
    a.azimuth = wrap(std::atan2(dot(d, east), dot(d, north))) / kRad;
    a.rangeRate = dot(d, s.velocity) / a.rangeKm;
    return a;
}

double dopplerHz(const LookAngles& a, double hz) { return -a.rangeRate / kLightKm * hz; }

// ---------------------------------------------------------------- passes --

namespace {

const double kNever = -100;  // the elevation of a satellite that is gone

struct Watch {
    const Satellite& s;
    const Observer& o;
    double min;
    LookAngles at(double t) const {
        OrbitState st;
        LookAngles a;
        if (s.at(t, st)) return look(o, st);
        a.elevation = kNever;
        return a;
    }
    double elevation(double t) const { return at(t).elevation; }
    // The crossing of `min` between a time below and a time above it.
    double crossing(double below, double above) const {
        const double kExact = 0.05;
        while (std::fabs(above - below) > kExact) {
            const double m = 0.5 * (above + below);
            (elevation(m) >= min ? above : below) = m;
        }
        return above;
    }
    // The highest point between a and b (one maximum inside).
    double top(double a, double b) const {
        const double kExact = 0.1, kGolden = 0.381966;
        while (b - a > kExact) {
            const double p = a + (b - a) * kGolden, q = b - (b - a) * kGolden;
            if (elevation(p) < elevation(q)) a = p;
            else b = q;
        }
        return 0.5 * (a + b);
    }
};

}  // namespace

std::vector<Pass> nextPasses(const Satellite& s, const Observer& o, double from, double seconds, double minElevation, std::size_t most) {
    const double kMostSeconds = 30 * kDaySeconds, kStep = 30, kSlowPeriod = 200;  // LEO: 30 s; slower orbits in proportion
    const double kLow = -12, kFar = -35;
    std::vector<Pass> out;
    seconds = std::min(seconds, kMostSeconds);
    if (!(seconds > 0) || most == 0 || !(s.periodMinutes() > 0)) return out;
    const bool slow = s.periodMinutes() > kSlowPeriod;
    // (an eccentric orbit is as quick as a low one at its perigee)
    const double step = kStep * (slow && s.elements().eccentricity < 0.1 ? 4 : 1), end = from + seconds;
    const Watch w = {s, o, minElevation};

    double t0 = from, e0 = w.elevation(from), tb = from, eb = e0;  // the last sample, the one before it
    bool up = e0 >= minElevation;
    Pass p;
    double best = from, bestE = e0;
    if (up) {
        p.rise = from;
        p.risesBefore = true;
    }
    while (t0 < end && out.size() < most) {
        // Far below the horizon it cannot rise within the time skipped.
        const double t1 = std::min(end, t0 + step * (slow || e0 > kLow ? 1 : e0 > kFar ? 4 : 12)), e1 = w.elevation(t1);
        bool finish = false;
        if (!up && e1 >= minElevation) {
            p = Pass();
            p.rise = w.crossing(t0, t1);
            up = true;
            best = t1;
            bestE = e1;
        } else if (up && e1 < minElevation) {
            p.set = w.crossing(t1, t0);
            up = false;
            finish = true;
        } else if (!up && e0 >= eb && e0 > e1 && t0 > tb && e0 > minElevation + kLow) {
            // A short pass between two samples below the limit.
            const double t = w.top(tb, t1), e = w.elevation(t);
            if (e >= minElevation && (out.empty() || t > out.back().set)) {
                p = Pass();
                p.rise = w.crossing(t > t0 ? t0 : tb, t);
                p.set = w.crossing(t < t0 ? t0 : t1, t);
                best = t;
                bestE = e;
                finish = true;
            }
        }
        if (up && e1 > bestE) {
            best = t1;
            bestE = e1;
        }
        if (up && t1 >= end) {
            p.set = end;
            p.setsAfter = true;
            finish = true;
        }
        if (finish) {
            p.peak = w.top(std::max(p.rise, best - step), std::min(p.set, best + step));
            const LookAngles a = w.at(p.peak);
            p.peakElevation = a.elevation;
            p.peakAzimuth = a.azimuth;
            p.riseAzimuth = w.at(p.rise).azimuth;
            p.setAzimuth = w.at(p.set).azimuth;
            OrbitState st;
            p.sunlit = s.at(p.peak, st) && st.sunlit;
            out.push_back(p);
        }
        tb = t0;
        eb = e0;
        t0 = t1;
        e0 = e1;
    }
    return out;
}

// -------------------------------------------------------- constellations --

const char* constellationName(Constellation c) {
    static const char* const kNames[kConstellations] = {"Starlink", "Starlink direct to cell", "SiriusXM", "GPS",     "GLONASS", "Galileo",
                                                        "BeiDou",   "Weather",                 "Station",  "Amateur", "Iridium", "Other"};
    const int i = static_cast<int>(c);
    return i >= 0 && i < kConstellations ? kNames[i] : "Other";
}

Constellation constellationOf(const std::string& name) {
    std::string n;
    for (std::size_t i = 0; i < name.size(); ++i) n += static_cast<char>(std::toupper(static_cast<unsigned char>(name[i])));
    struct Rule {
        const char* text;
        bool start;  // only at the beginning of the name
        Constellation c;
    };
    // The first that fits.  Names as CelesTrak writes them.
    static const Rule kRules[] = {
        {"[DTC]", false, Constellation::StarlinkDirect}, {"STARLINK", true, Constellation::Starlink},
        {"SIRIUS", true, Constellation::SiriusXm},       {"SXM", true, Constellation::SiriusXm},
        {"XM-", true, Constellation::SiriusXm},          {"NAVSTAR", true, Constellation::Gps},
        {"GPS ", true, Constellation::Gps},              {"GLONASS", false, Constellation::Glonass},
        {"GALILEO", false, Constellation::Galileo},      {"GSAT0", true, Constellation::Galileo},
        {"BEIDOU", true, Constellation::Beidou},         {"IRIDIUM", true, Constellation::Iridium},
        {"ISS (", true, Constellation::Station},         {"ISS", true, Constellation::Station},
        {"ZARYA", false, Constellation::Station},        {"CSS (", true, Constellation::Station},
        {"TIANHE", false, Constellation::Station},       {"TIANGONG", true, Constellation::Station},
        {"NOAA", true, Constellation::Weather},          {"METEOR-M", true, Constellation::Weather},
        {"METOP", true, Constellation::Weather},         {"GOES", true, Constellation::Weather},
        {"METEOSAT", true, Constellation::Weather},      {"HIMAWARI", true, Constellation::Weather},
        {"FENGYUN", true, Constellation::Weather},       {"DMSP", true, Constellation::Weather},
        {"SUOMI", true, Constellation::Weather},         {"ELEKTRO", true, Constellation::Weather},
        {"ARKTIKA", true, Constellation::Weather},       {"EWS-G", true, Constellation::Weather},
        {"INSAT", true, Constellation::Weather},         {"GEO-KOMPSAT", true, Constellation::Weather},
        {"OSCAR", true, Constellation::Amateur},         {"(AO-", false, Constellation::Amateur},
        {"(FO-", false, Constellation::Amateur},         {"(SO-", false, Constellation::Amateur},
        {"(RS-", false, Constellation::Amateur},         {"(CAS-", false, Constellation::Amateur},
        {"(XW-", false, Constellation::Amateur},         {"(IO-", false, Constellation::Amateur},
        {"(EO-", false, Constellation::Amateur},         {"(LO-", false, Constellation::Amateur},
        {"(NO-", false, Constellation::Amateur},         {"(UO-", false, Constellation::Amateur},
        {"(PO-", false, Constellation::Amateur},         {"(TO-", false, Constellation::Amateur},
        {"(QO-", false, Constellation::Amateur},         {"(MO-", false, Constellation::Amateur},
        {"(HO-", false, Constellation::Amateur},         {"SAUDISAT", true, Constellation::Amateur},
        {"FUNCUBE", false, Constellation::Amateur},      {"RADFXSAT", true, Constellation::Amateur},
        {"JAS-2", true, Constellation::Amateur},         {"LILACSAT", true, Constellation::Amateur},
        {"XW-", true, Constellation::Amateur},           {"CAS-", true, Constellation::Amateur},
        {"TEVEL", true, Constellation::Amateur},         {"ES'HAIL 2", true, Constellation::Amateur},
    };
    for (std::size_t i = 0; i < sizeof kRules / sizeof kRules[0]; ++i) {
        const std::size_t at = n.find(kRules[i].text);
        if (at != std::string::npos && (at == 0 || !kRules[i].start)) return kRules[i].c;
    }
    return Constellation::Other;
}

// --------------------------------------------------------------- reading --

namespace {

std::string trimmed(const std::string& s) {
    std::size_t a = 0, b = s.size();
    while (a < b && static_cast<unsigned char>(s[a]) <= ' ') ++a;
    while (b > a && static_cast<unsigned char>(s[b - 1]) <= ' ') --b;
    return s.substr(a, b - a);
}

// A plain decimal number and nothing else (no nan, inf or hexadecimal).
bool number(const std::string& field, double& v) {
    const std::string s = trimmed(field);
    const std::size_t kLongest = 40;
    if (s.empty() || s.size() > kLongest) return false;
    bool digit = false;
    for (std::size_t i = 0; i < s.size(); ++i) {
        const bool d = s[i] >= '0' && s[i] <= '9';
        digit = digit || d;
        if (!d && !std::strchr("+-.eE", s[i])) return false;
    }
    char* end = 0;
    v = std::strtod(s.c_str(), &end);
    return digit && end && *end == 0 && std::isfinite(v);
}
bool digits(const std::string& s, std::size_t at, std::size_t n, int& v) {
    v = 0;
    for (std::size_t i = at; i < at + n; ++i) {
        if (i >= s.size() || s[i] < '0' || s[i] > '9') return false;
        v = v * 10 + (s[i] - '0');
    }
    return true;
}

// Days from 1970-01-01 (proleptic Gregorian).
long daysFromCivil(int y, int m, int d) {
    y -= m <= 2;
    const long era = (y >= 0 ? y : y - 399) / 400;
    const long yoe = y - era * 400, doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1, doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}

// "2026-12-26T05:06:07.123456" -> Unix seconds.
bool isoTime(const std::string& field, double& t) {
    std::string s = trimmed(field);
    if (!s.empty() && s[s.size() - 1] == 'Z') s.erase(s.size() - 1);
    int y, mo, d, h, mi, sec;
    if (s.size() < 19 || !digits(s, 0, 4, y) || s[4] != '-' || !digits(s, 5, 2, mo) || s[7] != '-' || !digits(s, 8, 2, d) ||
        (s[10] != 'T' && s[10] != ' ') || !digits(s, 11, 2, h) || s[13] != ':' || !digits(s, 14, 2, mi) || s[16] != ':' || !digits(s, 17, 2, sec))
        return false;
    if (y < 1957 || y > 2100 || mo < 1 || mo > 12 || d < 1 || d > 31 || h > 23 || mi > 59 || sec > 60) return false;
    double part = 0;
    if (s.size() > 19 && (s[19] != '.' || !number("0" + s.substr(19), part))) return false;
    t = static_cast<double>(daysFromCivil(y, mo, d)) * kDaySeconds + h * 3600 + mi * 60 + sec + part;
    return true;
}

std::string safeSatelliteName(const std::string& s) { return trimmed(printable(trimmed(s), false, kMaxSatelliteName)); }

// ---- TLE

const std::size_t kTleLine = 69;

// Five characters: digits, or a letter for the first (Alpha-5: A = 10 ...,
// I and O left out).
bool catalogNumber(const std::string& s, int& v) {
    std::string t = s;
    int head = -1;
    if (t.size() == 5 && t[0] >= 'A' && t[0] <= 'Z') {
        if (t[0] == 'I' || t[0] == 'O') return false;
        head = t[0] - 'A' + 10 - (t[0] > 'I') - (t[0] > 'O');
        t.erase(0, 1);
    }
    t = trimmed(t);
    if (t.empty() || !digits(t, 0, t.size(), v)) return false;
    if (head >= 0) v += head * 10000;
    return true;
}

bool tleChecksum(const std::string& l) {
    int sum = 0;
    for (std::size_t i = 0; i + 1 < kTleLine; ++i) sum += l[i] >= '0' && l[i] <= '9' ? l[i] - '0' : l[i] == '-';
    return l[kTleLine - 1] == '0' + sum % 10;
}
bool tleLine(const std::string& l, char which) { return l.size() >= kTleLine && l[0] == which && l[1] == ' ' && tleChecksum(l); }

// " 28098-4" -> 0.28098e-4
bool impliedPoint(const std::string& f, double& v) {
    const std::string s = trimmed(f);
    v = 0;
    if (s.empty()) return true;
    const std::size_t e = s.find_last_of("+-");
    if (e == std::string::npos || e == 0) return number(s, v) && v == 0;
    const bool sign = s[0] == '-' || s[0] == '+';
    double exponent;
    const std::string mantissa = trimmed(s.substr(sign, e - sign));
    int all;
    if (mantissa.empty() || mantissa.size() > 6 || !digits(mantissa, 0, mantissa.size(), all) || !number("0." + mantissa, v) || !number(s.substr(e), exponent)) return false;
    v *= std::pow(10.0, exponent) * (s[0] == '-' ? -1 : 1);
    return true;
}

bool tleElements(const std::string& a, const std::string& b, Elements& e) {
    int second, year;
    double day;
    if (!catalogNumber(a.substr(2, 5), e.catalog) || !catalogNumber(b.substr(2, 5), second) || second != e.catalog) return false;
    if (!digits(a, 18, 2, year) || !number(a.substr(20, 12), day) || !(day >= 1 && day < 367)) return false;
    year += year < 57 ? 2000 : 1900;
    e.epoch = static_cast<double>(daysFromCivil(year, 1, 1)) * kDaySeconds + (day - 1) * kDaySeconds;
    std::string ecc = trimmed(b.substr(26, 7));
    int all;
    return impliedPoint(a.substr(53, 8), e.bstar) && number(b.substr(8, 8), e.inclination) && number(b.substr(17, 8), e.node) &&
           digits(ecc, 0, ecc.size(), all) && number("0." + ecc, e.eccentricity) && number(b.substr(34, 8), e.perigee) &&
           number(b.substr(43, 8), e.anomaly) && number(b.substr(52, 11), e.motion);
}

// ---- where satellites are gathered

class Gatherer {
public:
    Gatherer(std::vector<Satellite>& out, OrbitsReport& r) : out_(out), report_(r) {}
    bool full() const { return report_.full; }
    void skip() { ++report_.skipped; }
    void add(Elements& e, const std::string& name) {
        e.name = safeSatelliteName(name);
        if (e.name.empty()) e.name = std::to_string(e.catalog);
        const std::map<int, std::size_t>::const_iterator known = at_.find(e.catalog);
        if (known == at_.end() && out_.size() >= kMaxSatellites) {
            report_.full = true;
            return;
        }
        Satellite s;
        if (!s.init(e)) {
            skip();
        } else if (known == at_.end()) {
            at_[e.catalog] = out_.size();
            out_.push_back(s);
        } else {
            ++report_.replaced;
            if (e.epoch > out_[known->second].elements().epoch) out_[known->second] = s;
        }
    }

private:
    std::vector<Satellite>& out_;
    OrbitsReport& report_;
    std::map<int, std::size_t> at_;
};

// The next line of `text` from `at`, without its end.
bool nextLine(const std::string& text, std::size_t& at, std::string& line) {
    if (at >= text.size()) return false;
    const std::size_t end = std::min(text.find('\n', at), text.size());
    line.assign(text, at, end - at);
    while (!line.empty() && (line[line.size() - 1] == '\r' || line[line.size() - 1] == ' ')) line.erase(line.size() - 1);
    at = end + 1;
    return true;
}

void readTle(const std::string& text, Gatherer& g) {
    std::string line, name, first;
    std::size_t at = 0;
    while (!g.full() && nextLine(text, at, line)) {
        if (line.empty() || line[0] == '#') continue;
        const bool one = line.size() > 1 && line[0] == '1' && line[1] == ' ', two = line.size() > 1 && line[0] == '2' && line[1] == ' ';
        if (one && (line.size() >= kTleLine || first.empty())) {
            if (!first.empty()) g.skip();  // (a line 1 without its line 2)
            first.clear();
            if (tleLine(line, '1')) first = line;
            else g.skip();
        } else if (two && (line.size() >= kTleLine || !first.empty())) {
            Elements e;
            if (first.empty() || !tleLine(line, '2') || !tleElements(first, line, e)) g.skip();
            else g.add(e, name);
            first.clear();
            name.clear();
        } else {
            if (!first.empty() || !name.empty()) g.skip();
            first.clear();
            name = line.compare(0, 2, "0 ") == 0 ? line.substr(2) : line;
        }
    }
    if (!first.empty() || (!name.empty() && !g.full())) g.skip();
}

// ---- OMM

enum Field { Name, Epoch, Motion, Ecc, Incl, Node, Perigee, Anomaly, Catalog, Bstar, kFields };
const char* const kFieldNames[kFields] = {"OBJECT_NAME", "EPOCH", "MEAN_MOTION", "ECCENTRICITY", "INCLINATION",
                                          "RA_OF_ASC_NODE", "ARG_OF_PERICENTER", "MEAN_ANOMALY", "NORAD_CAT_ID", "BSTAR"};

void addOmm(const std::string* f, Gatherer& g) {
    const double kMostCatalog = 999999999;
    Elements e;
    double id;
    if (!isoTime(f[Epoch], e.epoch) || !number(f[Motion], e.motion) || !number(f[Ecc], e.eccentricity) || !number(f[Incl], e.inclination) ||
        !number(f[Node], e.node) || !number(f[Perigee], e.perigee) || !number(f[Anomaly], e.anomaly) || !number(f[Catalog], id) ||
        !(id >= 0 && id <= kMostCatalog) || id != std::floor(id) || !number(f[Bstar], e.bstar)) {
        g.skip();
        return;
    }
    e.catalog = static_cast<int>(id);
    g.add(e, f[Name]);
}

std::vector<std::string> csvFields(const std::string& line) {
    const std::size_t kMostFields = 64;
    std::vector<std::string> out(1);
    bool quoted = false;
    for (std::size_t i = 0; i < line.size(); ++i) {
        if (line[i] == '"') {
            if (quoted && i + 1 < line.size() && line[i + 1] == '"') out.back() += line[++i];
            else quoted = !quoted;
        } else if (line[i] == ',' && !quoted) {
            if (out.size() >= kMostFields) return std::vector<std::string>();
            out.push_back(std::string());
        } else {
            out.back() += line[i];
        }
    }
    return out;
}

bool readCsv(const std::string& text, Gatherer& g, std::string& error) {
    std::string line;
    std::size_t at = 0;
    if (!nextLine(text, at, line)) return false;
    const std::vector<std::string> head = csvFields(line);
    std::vector<int> column(kFields, -1);
    for (std::size_t i = 0; i < head.size(); ++i)
        for (int f = 0; f < kFields; ++f)
            if (trimmed(head[i]) == kFieldNames[f]) column[f] = static_cast<int>(i);
    for (int f = 0; f < kFields; ++f)
        if (column[f] < 0) {
            error = std::string("the CSV has no ") + kFieldNames[f] + " column";
            return false;
        }
    while (!g.full() && nextLine(text, at, line)) {
        if (line.empty()) continue;
        const std::vector<std::string> row = csvFields(line);
        if (row.size() != head.size()) {
            g.skip();
            continue;
        }
        std::string f[kFields];
        for (int i = 0; i < kFields; ++i) f[i] = row[static_cast<std::size_t>(column[i])];
        addOmm(f, g);
    }
    return true;
}

// One flat object at a time, so that neither the parser's limits nor one
// broken record stop a long list.
void readJson(const std::string& text, Gatherer& g) {
    const std::size_t kLongestRecord = 8192;
    std::size_t at = 0;
    while (!g.full() && (at = text.find('{', at)) != std::string::npos) {
        std::size_t end = at + 1;
        bool inside = false;
        while (end < text.size() && end - at < kLongestRecord && (inside || (text[end] != '}' && text[end] != '{'))) {
            if (inside && text[end] == '\\') ++end;
            else if (text[end] == '"') inside = !inside;
            ++end;
        }
        if (end >= text.size() || text[end] != '}') {  // cut short, nested or endless: on from the next object
            g.skip();
            ++at;
            continue;
        }
        Json record;
        std::string ignored, f[kFields];
        if (!Json::parse(text.substr(at, end + 1 - at), record, ignored)) {
            g.skip();
        } else {
            for (int i = 0; i < kFields; ++i) {
                const Json& v = record[kFieldNames[i]];
                f[i] = v.isString() ? v.text() : v.isNumber() ? v.dump() : std::string();
            }
            addOmm(f, g);
        }
        at = end + 1;
    }
}

}  // namespace

bool parseOrbits(const std::string& text, std::vector<Satellite>& out, OrbitsReport& report, std::string& error) {
    out.clear();
    report = OrbitsReport();
    error.clear();
    if (text.size() > kMaxOrbitBytes) {
        error = "more than 16 MB of orbits";
        return false;
    }
    const std::string mark = "\xEF\xBB\xBF";
    const std::string plain = text.compare(0, mark.size(), mark) == 0 ? text.substr(mark.size()) : std::string();
    const std::string& t = plain.empty() ? text : plain;
    const std::size_t start = std::min(t.find_first_not_of(" \t\r\n"), t.size());
    Gatherer g(out, report);
    if (start < t.size() && (t[start] == '[' || t[start] == '{')) readJson(t, g);
    else if (t.substr(start, t.find('\n', start) - start).find("MEAN_MOTION") != std::string::npos) readCsv(t.substr(start), g, error);
    else readTle(t, g);
    report.read = out.size();
    if (out.empty() && error.empty()) error = "no satellites in it (TLE, 3LE, OMM CSV or OMM JSON)";
    return !out.empty();
}

bool readOrbits(const std::string& path, std::vector<Satellite>& out, OrbitsReport& report, std::string& error) {
    // Opened without blocking and checked on the open file: a FIFO or a
    // device would hold the interface up.
    out.clear();
    report = OrbitsReport();
    const int fd = open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    struct stat st;
    if (fd < 0 || fstat(fd, &st) != 0 || !S_ISREG(st.st_mode)) {
        error = fd < 0 ? std::strerror(errno) : "not a regular file";
        if (fd >= 0) close(fd);
        return false;
    }
    const std::size_t kChunk = 65536;
    std::string text;
    std::vector<char> buffer(kChunk);
    ssize_t n = 0;
    while (text.size() <= kMaxOrbitBytes) {
        n = read(fd, &buffer[0], buffer.size());
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) break;
        text.append(&buffer[0], static_cast<std::size_t>(n));
    }
    close(fd);
    if (n < 0) {
        error = "cannot be read";
        return false;
    }
    return parseOrbits(text, out, report, error);
}

}  // namespace app
