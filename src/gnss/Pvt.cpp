// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Pvt.cpp
//  Layer:  Library libtuiradio-gnss
//
//  What this file does
//  -------------------
//  The weighted least-squares PVT, DOP and accuracy (Pvt.h).
//
//  How it fits in
//  --------------
//  Called by the receiver every measurement epoch (100 ms).
//
//  Contributing
//  ------------
//  The weight is sin^2(el) x 10^((C/N0 - 45) / 10), clamped (spec R6q.8).
//  Tests: tests/test_gnss.cpp.
// ============================================================================
#include "gnss/Pvt.h"

#include <algorithm>
#include <cmath>

#include "gnss/Orbit.h"

namespace gnss {

namespace {

const int kUnknowns = 4;
const int kMaxIterations = 10;
const double kConverged = 1e-3;          // m
const double kNearEarth = 6.0e6;         // |x| beyond this: a position on (or near) the ground
const double kWeightRefCn0 = 45.0;
const double kMinWeight = 0.05, kMaxWeight = 1.0;
const double kDefaultSigma = 5.0;        // m, with no redundancy
const double kCepFactor = 0.59;          // CEP ~ 0.59 (sigma_E + sigma_N)
const double kDrmsFactor = 2.0;
const double kMinPivot = 1e-12;
const double kRaimZ = 3.09;              // normal quantile of the residual test's 1e-3 false alarm

// Chi-square quantile with k degrees of freedom at the kRaimZ tail
// (Wilson-Hilferty; within 1 % of the table for k >= 1 at this tail).
double chiSquareLimit(int k) {
    double a = 2.0 / (9.0 * k);
    double t = 1 - a + kRaimZ * std::sqrt(a);
    return k * t * t * t;
}

bool invert(double m[kUnknowns][kUnknowns], double inv[kUnknowns][kUnknowns]) {
    double a[kUnknowns][2 * kUnknowns];
    for (int i = 0; i < kUnknowns; ++i)
        for (int j = 0; j < kUnknowns; ++j) {
            a[i][j] = m[i][j];
            a[i][j + kUnknowns] = i == j ? 1 : 0;
        }
    for (int c = 0; c < kUnknowns; ++c) {
        int piv = c;
        for (int r = c + 1; r < kUnknowns; ++r)
            if (std::fabs(a[r][c]) > std::fabs(a[piv][c])) piv = r;
        if (std::fabs(a[piv][c]) < kMinPivot) return false;
        if (piv != c)
            for (int j = 0; j < 2 * kUnknowns; ++j) std::swap(a[c][j], a[piv][j]);
        double d = a[c][c];
        for (int j = 0; j < 2 * kUnknowns; ++j) a[c][j] /= d;
        for (int r = 0; r < kUnknowns; ++r) {
            if (r == c) continue;
            double f = a[r][c];
            if (f == 0) continue;
            for (int j = 0; j < 2 * kUnknowns; ++j) a[r][j] -= f * a[c][j];
        }
    }
    for (int i = 0; i < kUnknowns; ++i)
        for (int j = 0; j < kUnknowns; ++j) inv[i][j] = a[i][j + kUnknowns];
    return true;
}

double norm3(const double v[3]) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

// The satellite position rotated into the ECEF frame of reception.
void rotated(const Observation& o, double tau, double s[3], double v[3]) {
    double th = kEarthRotation * tau, c = std::cos(th), sn = std::sin(th);
    s[0] = c * o.satPos[0] + sn * o.satPos[1];
    s[1] = -sn * o.satPos[0] + c * o.satPos[1];
    s[2] = o.satPos[2];
    v[0] = c * o.satVel[0] + sn * o.satVel[1];
    v[1] = -sn * o.satVel[0] + c * o.satVel[1];
    v[2] = o.satVel[2];
}

struct Geometry {
    double u[3];   // unit vector receiver -> satellite
    double s[3], v[3];
    double range;
};

Geometry geometry(const Observation& o, const double x[3]) {
    Geometry g;
    double d[3] = {o.satPos[0] - x[0], o.satPos[1] - x[1], o.satPos[2] - x[2]};
    double tau = norm3(d) / kSpeedOfLight;
    rotated(o, tau, g.s, g.v);
    for (int i = 0; i < 3; ++i) d[i] = g.s[i] - x[i];
    g.range = norm3(d);
    for (int i = 0; i < 3; ++i) g.u[i] = g.range > 0 ? d[i] / g.range : 0;
    return g;
}

double weightOf(const Observation& o, bool elKnown) {
    double w = std::pow(10.0, (o.cn0 - kWeightRefCn0) / 10.0);
    if (elKnown) {
        double s = std::sin(std::max(0.0, o.el));
        w *= s * s;
    }
    return std::min(kMaxWeight, std::max(kMinWeight, w));
}

// One least-squares solution over the observations marked used.
bool iterate(std::vector<Observation>& obs, const Iono* iono, double tow, const PvtOptions& opt, double x[kUnknowns],
             int& iterations) {
    for (iterations = 1; iterations <= kMaxIterations; ++iterations) {
        bool near = norm3(x) > kNearEarth;
        Geodetic g = near ? ecefToGeodetic(x) : Geodetic();
        double n[kUnknowns][kUnknowns] = {{0}}, b[kUnknowns] = {0};
        int count = 0;
        for (std::size_t i = 0; i < obs.size(); ++i) {
            Observation& o = obs[i];
            if (!o.used) continue;
            Geometry ge = geometry(o, x);
            o.iono = o.tropo = 0;
            if (near) {
                azimuthElevation(x, ge.s, o.az, o.el);
                if (opt.atmosphere) {
                    if (iono) o.iono = klobuchar(*iono, g, o.az, o.el, tow) * kSpeedOfLight;
                    o.tropo = troposphere(o.el, g.height);
                }
            }
            double pred = ge.range + x[3] - kSpeedOfLight * o.satClock + o.iono + o.tropo;
            double res = o.pseudorange - pred;
            o.residual = res;
            o.weight = weightOf(o, near);
            double h[kUnknowns] = {-ge.u[0], -ge.u[1], -ge.u[2], 1};
            for (int r = 0; r < kUnknowns; ++r) {
                b[r] += h[r] * o.weight * res;
                for (int c = 0; c < kUnknowns; ++c) n[r][c] += h[r] * o.weight * h[c];
            }
            ++count;
        }
        if (count < kUnknowns) return false;
        double inv[kUnknowns][kUnknowns];
        if (!invert(n, inv)) return false;
        double dx[kUnknowns] = {0};
        for (int r = 0; r < kUnknowns; ++r)
            for (int c = 0; c < kUnknowns; ++c) dx[r] += inv[r][c] * b[c];
        for (int r = 0; r < kUnknowns; ++r) x[r] += dx[r];
        if (std::sqrt(dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2]) < kConverged) return true;
    }
    return false;
}

// Residuals at the final position (iterate leaves those of the step before).
void finalResiduals(std::vector<Observation>& obs, const double x[kUnknowns]) {
    for (std::size_t i = 0; i < obs.size(); ++i) {
        Observation& o = obs[i];
        if (!o.used) continue;
        Geometry ge = geometry(o, x);
        o.residual = o.pseudorange - (ge.range + x[3] - kSpeedOfLight * o.satClock + o.iono + o.tropo);
    }
}

}  // namespace

Observation::Observation()
    : prn(0), pseudorange(0), rangeRate(0), hasRate(false), cn0(0), satClock(0), satClockDrift(0), az(0), el(0), iono(0),
      tropo(0), residual(0), weight(0), used(false) {
    for (int i = 0; i < 3; ++i) satPos[i] = satVel[i] = 0;
}

PvtOptions::PvtOptions()
    : elevationMask(10.0 * kGpsPi / 180), maxPdop(20), minHeight(-500), maxHeight(20000), priorSigma(5), maxDrop(2),
      atmosphere(true) {}

Fix::Fix()
    : valid(false), clockBias(0), clockDrift(0), hasVelocity(false), gdop(0), pdop(0), hdop(0), vdop(0), tdop(0), sigma(0),
      cep(0), drms2(0), used(0), iterations(0) {
    geo.lat = geo.lon = geo.height = 0;
    for (int i = 0; i < 3; ++i) ecef[i] = vel[i] = velEnu[i] = 0;
}

void solvePvt(std::vector<Observation>& obs, const Iono* iono, double tow, const double* seed, const PvtOptions& opt,
              Fix& fix) {
    fix = Fix();
    double x[kUnknowns] = {0, 0, 0, 0};
    if (seed)
        for (int i = 0; i < kUnknowns; ++i) x[i] = seed[i];
    for (std::size_t i = 0; i < obs.size(); ++i) obs[i].used = true;
    bool known = norm3(x) > kNearEarth;
    int iterations = 0;
    // Without a position, a first pass over every satellite finds one; the
    // elevation mask applies from then on.
    if (!known) {
        if (!iterate(obs, iono, tow, opt, x, iterations)) {
            fix.reason = "no convergence";
            return;
        }
    }
    int above = 0;
    for (std::size_t i = 0; i < obs.size(); ++i) {
        Geometry ge = geometry(obs[i], x);
        azimuthElevation(x, ge.s, obs[i].az, obs[i].el);
        if (obs[i].el >= opt.elevationMask) ++above;
    }
    if (above >= kUnknowns)
        for (std::size_t i = 0; i < obs.size(); ++i) obs[i].used = obs[i].el >= opt.elevationMask;
    int dropped = 0;
    double sigma = kDefaultSigma;
    for (;;) {
        if (!iterate(obs, iono, tow, opt, x, iterations)) {
            fix.reason = "no convergence";
            return;
        }
        finalResiduals(obs, x);
        int n = 0;
        double swr = 0, sw = 0;
        for (std::size_t i = 0; i < obs.size(); ++i)
            if (obs[i].used) {
                ++n;
                swr += obs[i].weight * obs[i].residual * obs[i].residual;
                sw += obs[i].weight;
            }
        sigma = n > kUnknowns && sw > 0 ? std::sqrt(swr / sw * n / (n - kUnknowns)) : kDefaultSigma;
        if (n < kUnknowns + 2 || dropped >= opt.maxDrop) break;
        // RAIM-lite: the weighted sum of squared residuals against the prior
        // range error (an internal sigma would grow with the fault it hunts);
        // over the chi-square limit, the satellite with the largest weighted
        // residual goes.
        if (swr / (opt.priorSigma * opt.priorSigma) <= chiSquareLimit(n - kUnknowns)) break;
        int worst = -1;
        double worstNorm = 0;
        for (std::size_t i = 0; i < obs.size(); ++i) {
            if (!obs[i].used) continue;
            double z = std::fabs(obs[i].residual) * std::sqrt(obs[i].weight);
            if (z > worstNorm) {
                worstNorm = z;
                worst = static_cast<int>(i);
            }
        }
        if (worst < 0) break;
        obs[worst].used = false;
        ++dropped;
    }

    // DOP from the unweighted geometry.
    double n[kUnknowns][kUnknowns] = {{0}};
    int used = 0;
    std::vector<Geometry> geos(obs.size());
    for (std::size_t i = 0; i < obs.size(); ++i) {
        geos[i] = geometry(obs[i], x);
        if (!obs[i].used) continue;
        double h[kUnknowns] = {-geos[i].u[0], -geos[i].u[1], -geos[i].u[2], 1};
        for (int r = 0; r < kUnknowns; ++r)
            for (int c = 0; c < kUnknowns; ++c) n[r][c] += h[r] * h[c];
        ++used;
    }
    double q[kUnknowns][kUnknowns];
    if (!invert(n, q)) {
        fix.reason = "singular geometry";
        return;
    }
    Geodetic g = ecefToGeodetic(x);
    double sl = std::sin(g.lat), cl = std::cos(g.lat), so = std::sin(g.lon), co = std::cos(g.lon);
    double rot[3][3] = {{-so, co, 0}, {-sl * co, -sl * so, cl}, {cl * co, cl * so, sl}};
    double qe[3][3];
    for (int a = 0; a < 3; ++a)
        for (int b2 = 0; b2 < 3; ++b2) {
            double s = 0;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) s += rot[a][i] * q[i][j] * rot[b2][j];
            qe[a][b2] = s;
        }
    fix.hdop = std::sqrt(std::max(0.0, qe[0][0] + qe[1][1]));
    fix.vdop = std::sqrt(std::max(0.0, qe[2][2]));
    fix.pdop = std::sqrt(std::max(0.0, q[0][0] + q[1][1] + q[2][2]));
    fix.tdop = std::sqrt(std::max(0.0, q[3][3]));
    fix.gdop = std::sqrt(std::max(0.0, q[0][0] + q[1][1] + q[2][2] + q[3][3]));
    fix.sigma = sigma;
    fix.cep = kCepFactor * sigma * (std::sqrt(std::max(0.0, qe[0][0])) + std::sqrt(std::max(0.0, qe[1][1])));
    fix.drms2 = kDrmsFactor * sigma * fix.hdop;
    fix.used = used;
    fix.iterations = iterations;
    for (int i = 0; i < 3; ++i) fix.ecef[i] = x[i];
    fix.clockBias = x[3];
    fix.geo = g;

    // Velocity and clock drift from the range rates.
    double nv[kUnknowns][kUnknowns] = {{0}}, bv[kUnknowns] = {0};
    int rates = 0;
    for (std::size_t i = 0; i < obs.size(); ++i) {
        if (!obs[i].used || !obs[i].hasRate) continue;
        const Geometry& ge = geos[i];
        double satTerm = ge.u[0] * ge.v[0] + ge.u[1] * ge.v[1] + ge.u[2] * ge.v[2];
        double y = obs[i].rangeRate - satTerm + kSpeedOfLight * obs[i].satClockDrift;
        double h[kUnknowns] = {-ge.u[0], -ge.u[1], -ge.u[2], 1};
        double w = obs[i].weight;
        for (int r = 0; r < kUnknowns; ++r) {
            bv[r] += h[r] * w * y;
            for (int c = 0; c < kUnknowns; ++c) nv[r][c] += h[r] * w * h[c];
        }
        ++rates;
    }
    double qv[kUnknowns][kUnknowns];
    if (rates >= kUnknowns && invert(nv, qv)) {
        double v[kUnknowns] = {0};
        for (int r = 0; r < kUnknowns; ++r)
            for (int c = 0; c < kUnknowns; ++c) v[r] += qv[r][c] * bv[c];
        for (int i = 0; i < 3; ++i) fix.vel[i] = v[i];
        fix.clockDrift = v[3];
        ecefToEnu(g, fix.vel, fix.velEnu);
        fix.hasVelocity = true;
    }

    if (fix.pdop > opt.maxPdop) fix.reason = "PDOP too high";
    else if (g.height < opt.minHeight || g.height > opt.maxHeight) fix.reason = "height out of range";
    else fix.valid = true;
}

}  // namespace gnss
