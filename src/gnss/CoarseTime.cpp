// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/CoarseTime.cpp
//  Layer:  Library libtuiradio-gnss
//
//  What this file does
//  -------------------
//  The coarse-time fix (CoarseTime.h):
//
//    1. predict each satellite's transmit time from the guessed time and place;
//    2. rebuild the whole milliseconds: the strongest satellite takes the
//       nearest value with its measured fraction; every other one keeps the
//       predicted difference to it (right while the guess is within 150 km);
//    3. least squares on x, y, z, the clock bias and the time error.
//
//  How it fits in
//  --------------
//  Called by Receiver::epoch(); tested on the simulator (tests/test_gnss.cpp).
//
//  Contributing
//  ------------
//  The ms rebuilt in step 2 is off by the same whole number of ms for every
//  satellite; that common error is what the time unknown absorbs.
// ============================================================================
#include "gnss/CoarseTime.h"

#include <algorithm>
#include <cmath>

#include "gnss/Orbit.h"

namespace gnss {

namespace {

const int kUnknowns = 5;  // x, y, z, clock bias (m), time error (s)
const int kMaxIterations = 20;
const int kPredictPasses = 3;
const double kTravelGuess = 0.075;   // s
const double kConvergedMetres = 1e-4;
const double kConvergedSeconds = 1e-9;
const double kMinHeight = -1000, kMaxHeight = 20000;
const double kMaxRms = 300;          // m: more means a wrong millisecond somewhere

double norm3(const double v[3]) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

// Position, velocity and clock of the satellite sending at satellite time
// `txSv`, rotated into the Earth frame at reception at x.
struct Seen {
    double u[3], v[3];
    double range, clock;
};

Seen seen(const Ephemeris& e, double txSv, const double x[3]) {
    double t = txSv - satelliteClock(e, txSv);
    t = txSv - satelliteClock(e, t);
    double p[3], v[3];
    satelliteState(e, t, p, v);
    Seen s;
    s.clock = satelliteClock(e, t);
    const double d0[3] = {p[0] - x[0], p[1] - x[1], p[2] - x[2]};
    const double th = kEarthRotation * norm3(d0) / kSpeedOfLight, c = std::cos(th), sn = std::sin(th);
    const double r[3] = {c * p[0] + sn * p[1], -sn * p[0] + c * p[1], p[2]};
    s.v[0] = c * v[0] + sn * v[1];
    s.v[1] = -sn * v[0] + c * v[1];
    s.v[2] = v[2];
    const double d[3] = {r[0] - x[0], r[1] - x[1], r[2] - x[2]};
    s.range = norm3(d);
    for (int i = 0; i < 3; ++i) s.u[i] = s.range > 0 ? d[i] / s.range : 0;
    return s;
}

// Gauss-Jordan on the 5 x 5 normal equations; false when singular.
bool solve(double n[kUnknowns][kUnknowns], double b[kUnknowns], double out[kUnknowns]) {
    double a[kUnknowns][kUnknowns + 1];
    for (int i = 0; i < kUnknowns; ++i) {
        for (int j = 0; j < kUnknowns; ++j) a[i][j] = n[i][j];
        a[i][kUnknowns] = b[i];
    }
    for (int c = 0; c < kUnknowns; ++c) {
        int p = c;
        for (int r = c + 1; r < kUnknowns; ++r)
            if (std::fabs(a[r][c]) > std::fabs(a[p][c])) p = r;
        if (!(std::fabs(a[p][c]) > 0)) return false;
        for (int j = 0; j <= kUnknowns; ++j) std::swap(a[c][j], a[p][j]);
        for (int r = 0; r < kUnknowns; ++r) {
            if (r == c) continue;
            const double f = a[r][c] / a[c][c];
            for (int j = c; j <= kUnknowns; ++j) a[r][j] -= f * a[c][j];
        }
    }
    for (int i = 0; i < kUnknowns; ++i) {
        out[i] = a[i][kUnknowns] / a[i][i];
        if (!std::isfinite(out[i])) return false;
    }
    return true;
}

}  // namespace

CoarseInput::CoarseInput() : fraction(0), cn0(0) {}

CoarseFix::CoarseFix() : valid(false), tow(0), timeError(0), clockBias(0), rms(0), used(0), iterations(0) {
    ecef[0] = ecef[1] = ecef[2] = 0;
    geo.lat = geo.lon = geo.height = 0;
}

CoarseFix solveCoarseTime(const std::vector<CoarseInput>& in, double towGuess, const double approx[3]) {
    CoarseFix f;
    const std::size_t n = in.size();
    if (n < static_cast<std::size_t>(kCoarseMinSatellites)) {
        f.reason = "fewer than five satellites";
        return f;
    }
    // 1. the predicted transmit times (satellite clock) at the guess
    std::vector<double> predicted(n);
    std::size_t ref = 0;
    for (std::size_t i = 0; i < n; ++i) {
        double tx = wrapWeek(towGuess - kTravelGuess);
        for (int pass = 0; pass < kPredictPasses; ++pass) {
            const Seen s = seen(in[i].eph, tx, approx);
            tx = wrapWeek(towGuess - s.range / kSpeedOfLight + s.clock);
        }
        predicted[i] = tx;
        if (in[i].cn0 > in[ref].cn0) ref = i;
    }
    // 2. whole milliseconds
    std::vector<double> full(n);
    full[ref] = wrapWeek(predicted[ref] + std::remainder(in[ref].fraction - predicted[ref], kCodeSeconds));
    for (std::size_t i = 0; i < n; ++i) {
        if (i == ref) continue;
        const double target = wrapWeek(full[ref] + timeDiff(predicted[i], predicted[ref]));
        full[i] = wrapWeek(target + std::remainder(in[i].fraction - target, kCodeSeconds));
    }
    // 3. least squares: rho_i = range_i(x, full_i + dt) - c clock_i + b
    std::vector<double> rho(n);
    for (std::size_t i = 0; i < n; ++i) rho[i] = kSpeedOfLight * timeDiff(towGuess, full[i]);
    double x[kUnknowns] = {approx[0], approx[1], approx[2], 0, 0};
    double mean = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const Seen s = seen(in[i].eph, full[i], x);
        mean += rho[i] - s.range + kSpeedOfLight * s.clock;
    }
    x[3] = mean / static_cast<double>(n);
    bool converged = false;
    for (f.iterations = 1; f.iterations <= kMaxIterations && !converged; ++f.iterations) {
        double nm[kUnknowns][kUnknowns] = {{0}}, b[kUnknowns] = {0};
        for (std::size_t i = 0; i < n; ++i) {
            const Seen s = seen(in[i].eph, wrapWeek(full[i] + x[4]), x);
            const double h[kUnknowns] = {-s.u[0], -s.u[1], -s.u[2], 1, s.u[0] * s.v[0] + s.u[1] * s.v[1] + s.u[2] * s.v[2]};
            const double r = rho[i] - (s.range - kSpeedOfLight * s.clock + x[3]);
            for (int a = 0; a < kUnknowns; ++a) {
                b[a] += h[a] * r;
                for (int c = 0; c < kUnknowns; ++c) nm[a][c] += h[a] * h[c];
            }
        }
        double d[kUnknowns];
        if (!solve(nm, b, d)) {
            f.reason = "the geometry gives no solution";
            return f;
        }
        for (int a = 0; a < kUnknowns; ++a) x[a] += d[a];
        converged = norm3(d) < kConvergedMetres && std::fabs(d[3]) < kConvergedMetres && std::fabs(d[4]) < kConvergedSeconds;
    }
    --f.iterations;
    if (!converged) {
        f.reason = "no convergence";
        return f;
    }
    double ss = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const Seen s = seen(in[i].eph, wrapWeek(full[i] + x[4]), x);
        const double r = rho[i] - (s.range - kSpeedOfLight * s.clock + x[3]);
        ss += r * r;
    }
    f.rms = n > static_cast<std::size_t>(kUnknowns) ? std::sqrt(ss / static_cast<double>(n - kUnknowns)) : 0;
    for (int i = 0; i < 3; ++i) f.ecef[i] = x[i];
    f.geo = ecefToGeodetic(f.ecef);
    f.clockBias = x[3];
    // reception: c (T - tx_true) = range with tx_true = full + dt - clock, so T = towGuess + dt - b / c
    f.tow = wrapWeek(towGuess + x[4] - x[3] / kSpeedOfLight);
    f.timeError = timeDiff(f.tow, towGuess);
    f.used = static_cast<int>(n);
    const double moved[3] = {x[0] - approx[0], x[1] - approx[1], x[2] - approx[2]};
    if (!(f.geo.height >= kMinHeight && f.geo.height <= kMaxHeight)) f.reason = "the height is impossible";
    else if (!(norm3(moved) <= kCoarseMaxGuessError)) f.reason = "too far from the guessed place";
    else if (!(std::fabs(f.timeError) <= kCoarseMaxTimeError)) f.reason = "the time moved too far";
    else if (!(f.rms <= kMaxRms)) f.reason = "the residuals are too large";
    else f.valid = true;
    return f;
}

}  // namespace gnss
