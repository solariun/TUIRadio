// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/CoarseTime.h
//  Layer:  Library libtuiradio-gnss
//
//  What this file does
//  -------------------
//  A position from the codes alone (R6q.19, "coarse time", after F. van
//  Diggelen, A-GPS, 2009).  A normal fix needs each satellite's transmit
//  time, read from the 50 bit/s message (6 s or more at a good signal,
//  never at a weak one).  The code phase alone gives that time modulo 1 ms.
//  With the orbits (a RINEX file or the store), the time within about a
//  minute (the computer's clock) and the place within about 100 km (the
//  last fix or the station's locator), the missing whole milliseconds are
//  rebuilt from the predicted ranges, and a fifth unknown, the time's own
//  error, is solved with the position and the clock bias:
//
//      rho_i = | sat_i(tx_i + dt) - x | + b - c * clock_i(tx_i)
//              d rho_i / d dt = the satellite's range rate (its speed seen from x)
//
//  How it fits in
//  --------------
//  Receiver::epoch() calls it when fewer than four satellites have a read
//  transmit time but five or more are tracked with an orbit; the fix shows
//  as "coarse time" until a normal fix takes over.
//
//  Contributing
//  ------------
//  Five satellites give no redundancy: the result is checked for a sane
//  height, distance from the guess and time error, never for residuals.
// ============================================================================
#ifndef TUIRADIO_GNSS_COARSETIME_H
#define TUIRADIO_GNSS_COARSETIME_H

#include <string>
#include <vector>

#include "gnss/Gnss.h"

namespace gnss {

struct CoarseInput {
    CoarseInput();
    Ephemeris eph;
    double fraction;  // s: the transmit time (satellite clock) modulo 1 ms, from the code phase
    double cn0;
};

struct CoarseFix {
    CoarseFix();
    bool valid;
    std::string reason;
    double ecef[3];
    Geodetic geo;
    double tow;        // GPS seconds of week at the measurement (corrected)
    double timeError;  // s: tow minus the guess
    double clockBias;  // m (holds the unknown whole milliseconds too)
    double rms;        // m, the residuals (0 with five satellites)
    int used;
    int iterations;
};

const int kCoarseMinSatellites = 5;
const double kCoarseMaxGuessError = 150e3;  // m: the farthest the guess may be (half a code period's light travel)
const double kCoarseMaxTimeError = 120;     // s

// towGuess: GPS seconds of week at the measurement, within about a minute;
// approx: ECEF within about 100 km.
CoarseFix solveCoarseTime(const std::vector<CoarseInput>& in, double towGuess, const double approx[3]);

}  // namespace gnss

#endif
