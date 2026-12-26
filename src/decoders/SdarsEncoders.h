// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/SdarsEncoders.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  QPSK carriers in the shape of satellite digital radio, for tests and the
//  demo band (the counterpart of Sdars.h).  The symbols are pseudo-random:
//  there is no programme, framing or encryption in them.
//
//      std::vector<dec::enc::SdarsCarrier> air;
//      air.push_back(dec::enc::SdarsCarrier(2.0e3, 1.64e6, 0.15, 1.0));
//      std::vector<std::complex<float> > iq = dec::enc::sdarsIq(air, 384000, 7.68e6, 0.5, 7);
//
//  The same arguments give the same samples.  A carrier's Es/N0 is
//  amplitude^2 x rate / symbolRate / noise^2.
// ============================================================================
#ifndef TUIRADIO_DECODERS_SDARSENCODERS_H
#define TUIRADIO_DECODERS_SDARSENCODERS_H

#include <complex>
#include <cstddef>
#include <vector>

namespace dec {
namespace enc {

struct SdarsCarrier {
    SdarsCarrier() : offsetHz(0), symbolRate(1.64e6), rolloff(0.15), amplitude(1) {}
    SdarsCarrier(double offset, double symbols, double excess, double level) : offsetHz(offset), symbolRate(symbols), rolloff(excess), amplitude(level) {}
    double offsetHz;    // from the centre of the samples
    double symbolRate;  // Bd
    double rolloff;     // of the root raised cosine, above 0
    double amplitude;   // rms
};
// n samples at `rate` with complex Gaussian noise of `noise` rms; clockPpm:
// the receiver's sample clock runs fast by this much.
std::vector<std::complex<float> > sdarsIq(const std::vector<SdarsCarrier>& carriers, std::size_t n, double rate, double noise,
                                          unsigned seed, double clockPpm = 0);

}  // namespace enc
}  // namespace dec

#endif
