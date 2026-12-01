// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraDsp.h
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  The numerical helpers the VARA HF receivers share, matching numpy's
//  results (the decoder they port was written with it):
//    Fft         a double-precision complex FFT of any length (radix-2;
//                Bluestein's chirp-z for other lengths), forward and
//                inverse (inverse scaled by 1/N, as numpy's ifft);
//    rfft        numpy.fft.rfft(x, n): zero-padded or cut to n, bins 0..n/2;
//    median      numpy.median (the mean of the two middle values when even);
//    percentile  numpy.percentile with linear interpolation.
//
//  Contributing
//  ------------
//  No allocation in Fft::transform after construction.  Plans are cheap to
//  keep: one per length a receiver uses.
// ============================================================================
#ifndef TUIRADIO_DECODERS_VARA_VARADSP_H
#define TUIRADIO_DECODERS_VARA_VARADSP_H

#include <complex>
#include <cstddef>
#include <vector>

namespace dec {
namespace vara {

typedef std::complex<double> Cd;

class Fft {
public:
    explicit Fft(std::size_t n = 0);
    void resize(std::size_t n);
    std::size_t size() const { return n_; }
    // In place.  forward: X[k] = sum x[j] e^{-2 pi i jk/N}; inverse: the
    // conjugate sum divided by N.
    void transform(Cd* data, bool inverse = false) const;
    void transform(std::vector<Cd>& data, bool inverse = false) const { transform(&data[0], inverse); }

private:
    void radix2(Cd* data, bool inverse) const;
    std::size_t n_, m_;              // length; Bluestein's power-of-two length (0 = radix-2)
    std::vector<Cd> tw_;             // radix-2 twiddles for n_ (or m_)
    std::vector<std::size_t> rev_;   // bit reversal for n_ (or m_)
    std::vector<Cd> chirp_, chirpFft_;  // Bluestein
    mutable std::vector<Cd> work_;
};

// numpy.fft.rfft(x[0..count), n): bins 0..n/2 (n/2 + 1 values).
void rfft(const Fft& plan, const float* x, std::size_t count, std::vector<Cd>& out);
void rfft(const Fft& plan, const double* x, std::size_t count, std::vector<Cd>& out);

// scipy.signal.resample_poly(x, up, down) with its default window (Kaiser,
// beta 5.0): a windowed-sinc low-pass of 2 * 10 * max(up, down) + 1 taps,
// zero-padded at the edges, output centred as scipy does.  Computed in
// double precision, returned as float (as the original's .astype(float32)).
std::vector<float> resamplePoly(const std::vector<float>& x, int up, int down);
// Any rate to 48 kHz (the original's to_48k): resamplePoly when the ratio
// is small (48000/gcd <= 320), else the nearest whole step up followed by
// linear interpolation (the original uses a cubic spline there).
std::vector<float> to48k(const std::vector<float>& x, int rate);

double median(std::vector<double> v);   // by value: sorted inside
float median(std::vector<float> v);
double percentile(std::vector<double> v, double q);  // q in 0..100

}  // namespace vara
}  // namespace dec

#endif
