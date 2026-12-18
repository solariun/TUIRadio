// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Orbit.h
//  Layer:  Library libtuiradio-gnss (public header)
//
//  What this file does
//  -------------------
//  Where a satellite is and how far its clock is off, from what it
//  broadcasts, and what the air does to its signal:
//    - satelliteState(): position (ECEF, metres) and velocity from the
//      ephemeris, IS-GPS-200 Table 20-IV, Kepler's equation solved to 1e-13;
//    - satelliteClock(): af0 + af1 dt + af2 dt^2 + the relativistic term
//      F e sqrt(A) sin E - TGD (seconds, L1 single frequency);
//    - almanacPosition(): the same from the almanac (who is up);
//    - klobuchar(): the broadcast ionosphere model, IS-GPS-200 Figure 20-4;
//    - troposphere(): a simple elevation model, scaled by height.
//
//  How it fits in
//  --------------
//  The receiver (Receiver.cpp) and the PVT solver use the satellite state
//  and corrections; the simulator uses them to make the truth.
//
//  Contributing
//  ------------
//  Times are GPS seconds of week; differences go through timeDiff() (the
//  week turns at the half-week rule).  Tests: tests/test_gnss.cpp.
// ============================================================================
#ifndef TUIRADIO_GNSS_ORBIT_H
#define TUIRADIO_GNSS_ORBIT_H

#include "gnss/Gnss.h"

namespace gnss {

// Position at GPS time t (seconds of week, the transmit time), ECEF of that
// instant.  vel (may be null): ECEF velocity, m/s (rotating frame).
void satellitePosition(const Ephemeris& eph, double t, double pos[3]);
void satelliteState(const Ephemeris& eph, double t, double pos[3], double vel[3]);
// The satellite clock's offset at GPS time t, seconds (satellite - GPS), the
// relativistic term included and TGD taken off (L1 C/A users).
double satelliteClock(const Ephemeris& eph, double t);
// Its rate, s/s.
double satelliteClockDrift(const Ephemeris& eph, double t);
// Position from the almanac.
void almanacPosition(const Almanac& alm, double t, double pos[3]);
double almanacClock(const Almanac& alm, double t);

// The ionosphere's delay on L1 (seconds) for a receiver at geodetic `g`, a
// satellite at azimuth/elevation (radians), at GPS seconds of week `tow`.
double klobuchar(const Iono& iono, const Geodetic& g, double az, double el, double tow);
// The troposphere's delay, metres, at elevation `el` (radians) and height (m).
double troposphere(double el, double height);

}  // namespace gnss

#endif
