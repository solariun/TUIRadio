// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/PagerEncoders.h
//  Layer:  Library libtuiradio-decoders (tests and the demo)
//
//  Whole POCSAG and FLEX transmissions as IQ at 48 kS/s.  Only samples:
//  TUIRadio has no way to send them.
// ============================================================================
#ifndef TUIRADIO_DECODERS_PAGERENCODERS_H
#define TUIRADIO_DECODERS_PAGERENCODERS_H

#include <complex>
#include <string>
#include <vector>

namespace dec {

struct PagerCall {
    PagerCall(long long a, int f, const std::string& t, bool n = false) : address(a), function(f), text(t), numeric(n) {}
    long long address;
    int function;       // POCSAG 0..3
    std::string text;
    bool numeric;
};
struct PagerRadio {
    PagerRadio() : offsetHz(0), deviationHz(4500), noise(0), inverted(false), seed(1) {}
    double offsetHz, deviationHz;
    float noise;        // standard deviation of I and of Q; the carrier is 1
    bool inverted;
    unsigned seed;
};
std::vector<std::complex<float> > pocsagIq(const std::vector<PagerCall>& calls, int bitRate, const PagerRadio& r);
// One frame, all calls in its first phase; mode: 1600, 3200, 6400, levels 2 or 4.
// Several addresses: a group call of the same text (short addresses only).
std::vector<std::complex<float> > flexIq(const std::vector<PagerCall>& calls, int bitRate, int levels, const PagerRadio& r);

}  // namespace dec

#endif
