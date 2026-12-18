// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Pvt.h
//  Layer:  Library libtuiradio-gnss (public header)
//
//  What this file does
//  -------------------
//  Position, velocity and time from pseudoranges: weighted least squares
//  (Gauss-Newton) over x, y, z and the receiver's clock bias; Earth rotation
//  during the signal's flight; the ionosphere (Klobuchar) and troposphere;
//  DOP (G, P, H, V, T) in the local east-north-up frame; the residuals and
//  sigma; CEP and 2DRMS; a residual test that drops one bad satellite at a
//  time (with six or more); a fix is published only if it converged, PDOP
//  <= 20 and the height is between -500 m and 20 km (spec D66).
//
//      std::vector<gnss::Observation> obs = ...;   // pseudoranges + satellites
//      gnss::Fix fix;
//      gnss::solvePvt(obs, &iono, tow, seed, opts, fix);
//
//  How it fits in
//  --------------
//  The receiver fills Observation from its channels and ephemerides every
//  epoch (spec R6q.6) and publishes the Fix.
//
//  Contributing
//  ------------
//  No matrix library: 4x4 normal equations solved by Gauss-Jordan with
//  pivoting.  Tests: tests/test_gnss.cpp (exact ranges, noise against the
//  predicted 2DRMS, DOP of a known geometry).
// ============================================================================
#ifndef TUIRADIO_GNSS_PVT_H
#define TUIRADIO_GNSS_PVT_H

#include <vector>

#include "gnss/Gnss.h"

namespace gnss {

struct Observation {
    Observation();
    int prn;
    double pseudorange;   // m, c (t_rx - t_tx) with the satellite clock not yet removed
    double rangeRate;     // m/s, -lambda x Doppler (receiver clock drift included)
    bool hasRate;
    double cn0;           // dB-Hz
    double satPos[3];     // ECEF at transmit time
    double satVel[3];
    double satClock;      // s (satellite - GPS)
    double satClockDrift; // s/s
    // filled by the solver
    double az, el;        // rad
    double iono, tropo;   // m
    double residual;      // m
    double weight;
    bool used;
};

struct PvtOptions {
    PvtOptions();
    double elevationMask;   // rad (applied once a position is known)
    double maxPdop;
    double minHeight, maxHeight;
    double priorSigma;      // m: the range error expected at weight 1 (the residual test's yardstick)
    int maxDrop;            // satellites the residual test may drop
    bool atmosphere;        // apply iono + tropo
};

struct Fix {
    Fix();
    bool valid;
    std::string reason;   // why not, when not valid
    double ecef[3];
    Geodetic geo;
    double clockBias;     // m
    double vel[3];        // ECEF m/s
    double velEnu[3];
    double clockDrift;    // m/s
    bool hasVelocity;
    double gdop, pdop, hdop, vdop, tdop;
    double sigma;         // m, from the residuals
    double cep, drms2;    // m (horizontal)
    int used;
    int iterations;
};

// Solves from `obs` (marks used / residuals in it).  seed: an ECEF position
// and clock bias (m) to start from (null: the Earth's centre, bias 0).
// tow: GPS seconds of week of reception (for the ionosphere).
void solvePvt(std::vector<Observation>& obs, const Iono* iono, double tow, const double* seed, const PvtOptions& opt,
              Fix& fix);

}  // namespace gnss

#endif
