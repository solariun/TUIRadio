// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/CaCode.h
//  Layer:  Library libtuiradio-gnss (public header)
//
//  What this file does
//  -------------------
//  The C/A codes: 1023-chip Gold codes made from two 10-stage shift
//  registers, G1 = 1 + x^3 + x^10 and G2 = 1 + x^2 + x^3 + x^6 + x^8 + x^9 +
//  x^10.  Each satellite's code is G1 xor G2 delayed by its own number of
//  chips: IS-GPS-200 Table 3-Ia (GPS 1-32), RTCA DO-229 (SBAS 120-158) and
//  IS-QZSS (QZSS 193-202).  caCodePhaseSelect() is the second, independent
//  way IS-GPS-200 gives for GPS (two G2 taps), used by the tests.
//
//      std::vector<std::int8_t> c = gnss::caCode(5);   // +1 / -1, chip 0 first
//
//  How it fits in
//  --------------
//  Acquisition (FFT replicas), tracking (E/P/L lookups) and the simulator.
//
//  Contributing
//  ------------
//  Chip value: bit 0 -> +1, bit 1 -> -1.  tests/test_gnss.cpp checks every
//  GPS code both ways, the first ten chips against IS-GPS-200, and the Gold
//  correlation property.
// ============================================================================
#ifndef TUIRADIO_GNSS_CACODE_H
#define TUIRADIO_GNSS_CACODE_H

#include <cstdint>
#include <vector>

namespace gnss {

// The code of `prn` as +1/-1 chips (empty for an unknown number).
std::vector<std::int8_t> caCode(int prn);
// The code as bits 0/1 by IS-GPS-200's two G2 taps (GPS 1-32 only).
std::vector<std::uint8_t> caCodePhaseSelect(int prn);
// Reference codes (R6q.16): Gold codes of the same family that no system
// transmits, numbered kReferenceFirst...; searched like a satellite, they
// show how high noise alone reaches on the same samples.
const int kReferenceFirst = 1001, kReferenceCount = 8;
bool isReferenceCode(int prn);
// The G2 delay of `prn` in chips (0 for an unknown number).
int caG2Delay(int prn);
// The first ten chips as an octal number, IS-GPS-200 style (chip 1 the MSB).
unsigned caFirstTenOctal(int prn);

}  // namespace gnss

#endif
