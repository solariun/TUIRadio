// ============================================================================
//  TUIRadio - a terminal software-defined radio in C++11
//  (https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Excision.h
//  Layer:  GNSS (narrowband interference, R6q.12)
//
//  What this file does
//  -------------------
//  Cuts narrowband interference (a carrier, a stick's own spurs) out of the
//  samples before acquisition and tracking see them.  A C/A code has
//  spectral lines every 1 kHz, so one carrier at the noise's level
//  correlates with every PRN and makes false channels; GPS itself is about
//  20 dB under the noise, so it never stands out of the spectrum.
//
//      frames of kExcisionSize samples, half overlapping, sqrt-Hann
//      windowed --FFT--> X --average |X|^2 (~32 frames)--> bins more than
//      kExcisionFactor over the median, +-kExcisionGuard --> X = 0 there
//      --inverse FFT--> windowed again, overlap-added
//
//  The two windows add up to exactly 1 (weighted overlap-add), so with
//  nothing cut the output is the input, kExcisionDelay samples later; the
//  Receiver dates its samples that much earlier.  At most kExcisionMaxShare
//  of the bins are cut (the strongest), so a hostile spectrum cannot erase
//  the band.
// ============================================================================
#ifndef TUIRADIO_GNSS_EXCISION_H
#define TUIRADIO_GNSS_EXCISION_H

#include <complex>
#include <cstddef>
#include <vector>

#include "dsp/Fft.h"

namespace gnss {

const int kExcisionSize = 2048;
const int kExcisionHop = kExcisionSize / 2;
const int kExcisionDelay = kExcisionSize;   // samples: output n is input n - kExcisionDelay
const double kExcisionFactor = 10.0;        // 10 dB over the median bin
const int kExcisionGuard = 2;               // bins each side (the window's main lobe)
const double kExcisionMaxShare = 0.1;
const double kExcisionAverage = 1.0 / 32;   // the average's weight per frame

class Excision {
public:
    Excision();
    // In place: x[i] becomes the output sample i (the input kExcisionDelay earlier).
    void process(std::complex<float>* x, std::size_t n);
    int cutBins() const { return cut_; }                 // bins cut in the last frame
    double strongestDb() const { return strongestDb_; }  // the strongest bin over the median, dB

private:
    void frame();
    void choose();
    dsp::detail::Fft fft_;
    std::vector<float> window_;                // sqrt-Hann (periodic)
    std::vector<std::complex<float> > hist_;   // the last kExcisionSize inputs
    std::vector<std::complex<float> > acc_;    // the overlap-add sum
    std::vector<std::complex<float> > buf_;
    std::vector<std::complex<float> > fifo_;   // ring: outputs ready
    std::size_t head_, count_;
    int fill_;                                 // new inputs in hist_'s second half
    std::vector<double> avg_, sorted_;
    std::vector<unsigned char> mask_;
    long long frames_;
    int cut_;
    double strongestDb_;
};

}  // namespace gnss

#endif
