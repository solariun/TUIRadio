// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dsp/AudioPacer.h
//  Layer:  libtuiradio-dsp (header only)
//
//  What this file does
//  -------------------
//  dsp::AudioPacer: plays stereo audio a little faster or slower (linear
//  interpolation, the fraction carried from block to block, so there is no
//  click at the joins).  The receiver uses it to hold the sound card's
//  buffer at a level: a receiver on the network delivers in bursts, and its
//  crystal and the sound card's never agree exactly; nudging the rate by a
//  fraction of a percent keeps a steady cushion instead of running dry
//  (a crack) or throwing a block away (another crack).
//
//      dsp::AudioPacer p;
//      std::vector<float> out;
//      p.process(stereo, frames, 1.003, out);   // 0.3 % fewer frames out
//
//  ratio > 1: fewer frames out (the queue drains); < 1: more (it fills).
//  Clamped to 0.9 .. 1.1.
// ============================================================================
#ifndef TUIRADIO_DSP_AUDIOPACER_H
#define TUIRADIO_DSP_AUDIOPACER_H

#include <cmath>
#include <cstddef>
#include <vector>

namespace dsp {

class AudioPacer {
public:
    AudioPacer() : pos_(0), lastL_(0), lastR_(0), have_(false) {}
    void reset() {
        pos_ = 0;
        have_ = false;
    }
    // Appends the resampled frames of `in` (interleaved L R) to `out`.
    void process(const float* in, std::size_t frames, double ratio, std::vector<float>& out) {
        if (!in || frames == 0) return;
        if (!(ratio >= 0.9)) ratio = 0.9;  // (also NaN)
        if (ratio > 1.1) ratio = 1.1;
        if (!have_) {  // the first block: start on its first frame
            pos_ = 0;
            have_ = true;
        }
        // t counts frames from this block's first; -1 is the last block's last frame.
        double t = pos_;
        const double end = static_cast<double>(frames) - 1;
        while (t <= end) {
            const double fl = std::floor(t);
            const long i = static_cast<long>(fl);
            const float f = static_cast<float>(t - fl);
            const float aL = i < 0 ? lastL_ : in[2 * i], aR = i < 0 ? lastR_ : in[2 * i + 1];
            if (f == 0 || i + 1 > static_cast<long>(end)) {
                out.push_back(aL);
                out.push_back(aR);
            } else {
                out.push_back(aL + f * (in[2 * (i + 1)] - aL));
                out.push_back(aR + f * (in[2 * (i + 1) + 1] - aR));
            }
            t += ratio;
        }
        pos_ = t - static_cast<double>(frames);  // in [-1, 0) + ratio: where the next block starts
        lastL_ = in[2 * (frames - 1)];
        lastR_ = in[2 * (frames - 1) + 1];
    }

private:
    double pos_;
    float lastL_, lastR_;
    bool have_;
};

}  // namespace dsp

#endif
