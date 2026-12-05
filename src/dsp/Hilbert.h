// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dsp/Hilbert.h
//  Layer:  Library libtuiradio-dsp (public header, header-only)
//
//  What this file does
//  -------------------
//  dsp::Hilbert: real sound made analytic (I = the sound delayed by half the
//  filter, Q = its Hilbert transform: a Blackman-windowed FIR, odd taps
//  only), so a transceiver's demodulated audio can go through the IQ path:
//  the spectrum then shows only what lies above the dial (the USB view), and
//  the real part (DSB at offset 0) is the sound itself, unchanged apart from
//  the delay.  The state carries over from one block to the next.
// ============================================================================
#ifndef TUIRADIO_DSP_HILBERT_H
#define TUIRADIO_DSP_HILBERT_H

#include <cmath>
#include <complex>
#include <cstddef>
#include <vector>

namespace dsp {

class Hilbert {
public:
    explicit Hilbert(int taps = 129) : taps_(taps | 1), pos_(0) {
        const double pi = 3.14159265358979323846;
        const int M = taps_ / 2;
        h_.assign(static_cast<std::size_t>(taps_), 0.0f);
        for (int j = 0; j < taps_; ++j) {
            const int k = j - M;
            if (k % 2) {
                const double w = 0.42 - 0.5 * std::cos(2 * pi * j / (taps_ - 1)) + 0.08 * std::cos(4 * pi * j / (taps_ - 1));
                h_[static_cast<std::size_t>(j)] = static_cast<float>(2.0 / (pi * k) * w);
            }
        }
        ring_.assign(static_cast<std::size_t>(2 * taps_), 0.0f);
    }
    void reset() {
        ring_.assign(ring_.size(), 0.0f);
        pos_ = 0;
    }
    int delay() const { return taps_ / 2; }

    // out[i] = (x[i - delay], H{x}[i]), out resized to n.
    void process(const float* x, std::size_t n, std::vector<std::complex<float> >& out) {
        out.resize(n);
        const std::size_t T = static_cast<std::size_t>(taps_), M = T / 2;
        for (std::size_t i = 0; i < n; ++i) {
            // A doubled ring: the last T samples always lie contiguous at ring_[pos_ .. pos_+T).
            ring_[pos_] = ring_[pos_ + T] = x[i];
            pos_ = pos_ + 1 == T ? 0 : pos_ + 1;
            const float* w = &ring_[pos_];  // oldest first
            float q = 0;
            for (std::size_t j = (T - 1 - M) % 2 == 0 ? 1 : 0; j < T; j += 2) q += h_[T - 1 - j] * w[j];  // (the odd taps)
            out[i] = std::complex<float>(w[T - 1 - M], q);
        }
    }

private:
    int taps_;
    std::size_t pos_;
    std::vector<float> h_, ring_;
};

}  // namespace dsp

#endif
