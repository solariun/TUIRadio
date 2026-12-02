// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/AdsbEncoders.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  Mode S / ADS-B frames built from their fields, and their 1090 MHz pulses
//  as IQ samples, for tests and the demo band (the counterpart of Adsb.h):
//
//      #include "decoders/AdsbEncoders.h"
//      std::vector<std::uint8_t> f = dec::enc::adsbIdentification(0x4840D6, "KLM1023", 0xA3);
//      std::vector<dec::enc::ModeSBurst> air;
//      air.push_back(dec::enc::ModeSBurst(f, 0.001, 1.0));    // at 1 ms, amplitude 1
//      std::vector<std::complex<float> > iq =
//          dec::enc::modesIq(air, 2.4e6, 0.01, 0.05, 7);      // 10 ms, noise 0.05
//
//  Frames carry their CRC-24 parity (address/parity for DF0/4/5/16/20/21);
//  altitudes are coded in 25-ft steps (Q = 1) unless asked for Gillham.
//  The IQ is what a stick sees with the carrier on its centre (an offset
//  may be given): each sample the share of its time a pulse is on, so any
//  rate is modelled (a sample straddling a pulse edge gets a fraction),
//  plus complex Gaussian noise from a fixed seed.
//
//  How it fits in
//  --------------
//  Used by tests/test_decoders_adsb.cpp and the demo band (Source.cpp).
//  Standard library only.
//
//  Contributing
//  ------------
//  Keep every builder the exact inverse of modesParse() (the tests check
//  the round trip field by field).
// ============================================================================
#ifndef TUIRADIO_DECODERS_ADSBENCODERS_H
#define TUIRADIO_DECODERS_ADSBENCODERS_H

#include <complex>
#include <cstdint>
#include <string>
#include <vector>

namespace dec {
namespace enc {

typedef std::vector<std::uint8_t> ModeSFrame;

// Gillham (Mode C) code of an altitude (100-ft steps, -1200 .. 126 700 ft)
// as the 13 identity-field bits (C1 A1 C2 A2 C4 A4 M B1 Q B2 D2 B4 D4, M and
// Q zero); -1 outside the range.
int gillhamId13(double altitudeFt);
// The 13 identity bits of a squawk given as four octal digits (7700).
unsigned squawkId13(int squawk);

// DF17 frames (ADS-B).  ca: the capability (5 airborne, 4 on the ground).
ModeSFrame adsbIdentification(std::uint32_t icao, const std::string& callsign, int category = 0xA0, int ca = 5);
// Airborne position, TC 11 by default; gillham = altitude in 100-ft
// Gillham code instead of 25-ft steps.
ModeSFrame adsbAirbornePosition(std::uint32_t icao, double lat, double lon, double altitudeFt, int odd, int tc = 11, bool gillham = false);
// Surface position (TC 7): movement from the ground speed, the track.
ModeSFrame adsbSurfacePosition(std::uint32_t icao, double lat, double lon, double speedKt, double trackDeg, int odd);
// Velocity over ground (TC 19 subtype 1) and vertical rate (barometric).
ModeSFrame adsbVelocity(std::uint32_t icao, double speedKt, double trackDeg, double verticalFpm);
// Air speed and heading (subtype 3; tas: true else indicated).
ModeSFrame adsbAirspeed(std::uint32_t icao, double headingDeg, double airspeedKt, bool tas, double verticalFpm);
// Aircraft status (TC 28 subtype 1): the emergency state and the squawk.
ModeSFrame adsbStatus(std::uint32_t icao, int emergency, int squawk);
// Operational status (TC 31): the ADS-B version.
ModeSFrame adsbOperational(std::uint32_t icao, int version);

// Mode S replies (address/parity).
ModeSFrame modesAllCall(std::uint32_t icao, int ca = 5);                                  // DF11
ModeSFrame modesAltitudeReply(std::uint32_t icao, double altitudeFt, int df = 4, bool gillham = false, int fs = 0);  // DF0/4/16/20
ModeSFrame modesIdentityReply(std::uint32_t icao, int squawk, int df = 5, int fs = 0);    // DF5/21
// DF20 with Comm-B BDS 2,0 (the callsign) in its MB field.
ModeSFrame modesCommBIdent(std::uint32_t icao, double altitudeFt, const std::string& callsign);

// A frame on the air: when it starts (seconds from the stream's start) and
// how strong (amplitude of a pulse).
struct ModeSBurst {
    ModeSBurst() : start(0), amplitude(1) {}
    ModeSBurst(const ModeSFrame& f, double t, double a) : frame(f), start(t), amplitude(a) {}
    ModeSFrame frame;
    double start, amplitude;
};
// `seconds` of IQ at `rate`: the bursts' pulses (preamble, then a pulse in
// the first or second half of each microsecond), a carrier offset in Hz,
// complex noise of RMS `noise` per sample, from `seed`.
std::vector<std::complex<float> > modesIq(const std::vector<ModeSBurst>& bursts, double rate, double seconds, double noise, unsigned seed,
                                          double offsetHz = 0);

// The demo band's traffic: a few aircraft flying near (52.31, 4.76), each
// sending identification, positions (even and odd), velocity and replies,
// for `seconds` from `t0` (the demo loops it).
std::vector<ModeSBurst> adsbDemoTraffic(double t0, double seconds, unsigned seed);

}  // namespace enc
}  // namespace dec

#endif
