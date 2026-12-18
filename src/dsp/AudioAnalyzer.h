// ============================================================================
//  tuiradio-dsp - reusable C++11 radio signal processing (part of TUIRadio,
//  https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dsp/AudioAnalyzer.h
//  Layer:  Library libtuiradio-dsp (public header)
//
//  What this file does
//  -------------------
//  dsp::AudioAnalyzer: what the listener hears, measured.  Keeps the last
//  seconds of the stereo sound sent to the sound card and gives, for any
//  moment in them:
//    - levels(): RMS and peak of each channel, dBFS, over a window;
//    - spectrum(): the audio spectrum of (L + R) / 2, Hann window, dBFS
//      per bin (a full-scale sine's bin reads 0 dB);
//    - waveform(): the mono samples of a short stretch, started on a rising
//      zero crossing (a steady tone stands still, like an oscilloscope).
//
//      dsp::AudioAnalyzer a;                         // 2 s kept
//      a.push(stereo, frames, 48000);                // as the sound goes out
//      dsp::AudioLevels l = a.levels(0.05, queued);  // what plays now
//      a.spectrum(2048, queued, db);                 // db.size() == 1025
//      a.waveform(960, queued, scope);               // 20 ms
//
//  `delaySeconds` counts back from the newest sample: the sound card plays
//  what was pushed that long ago (its queue), so passing the queue's length
//  shows what comes out of the speakers now.
//
//  Levels: RMS in dBFS with full scale = 1.0 (a full-scale sine is -3.0 dB
//  RMS, peak 0 dB); -120 dB for silence.
//
//  How it fits in
//  --------------
//  Pure, single-threaded (the caller locks).  TUIRadio's Radio pushes every
//  block written to the sound card (receiver, decoder and replay sound) and
//  the interface draws the audio panel from it.  Uses detail::Fft.
//
//  Contributing
//  ------------
//  Strict C++11; push() allocates nothing once the ring exists.
// ============================================================================
#ifndef TUIRADIO_DSP_AUDIOANALYZER_H
#define TUIRADIO_DSP_AUDIOANALYZER_H

#include <complex>
#include <cstddef>
#include <vector>

#include "Fft.h"

namespace dsp {

struct AudioLevels {
    AudioLevels() : rmsL(-120), rmsR(-120), peakL(-120), peakR(-120), clipped(false) {}
    double rmsL, rmsR;    // dBFS
    double peakL, peakR;  // dBFS (sample peak)
    bool clipped;         // a sample at or over full scale in the window
};

class AudioAnalyzer {
public:
    explicit AudioAnalyzer(double seconds = 2.0);

    // Stereo frames (L, R, L, R ...) at `rate`; stereo = null: silence.  A
    // new rate starts afresh.
    void push(const float* stereo, std::size_t frames, double rate);
    void clear();
    double rate() const { return rate_; }
    // Frames kept so far (up to the ring's size).
    std::size_t frames() const { return count_; }

    AudioLevels levels(double windowSeconds, double delaySeconds) const;
    // fftSize: a power of two (64 ... 65536); db gets fftSize / 2 + 1 bins
    // from 0 Hz to rate / 2 (bin width rate / fftSize).  Before enough sound
    // has arrived the missing samples count as silence.
    void spectrum(int fftSize, double delaySeconds, std::vector<float>& db) const;
    // `samples` mono samples; the stretch starts at the first rising zero
    // crossing in the `samples` before it (none: where it falls).
    void waveform(int samples, double delaySeconds, std::vector<float>& mono) const;
    // The newest `samples` mono samples ending `delaySeconds` back, oldest
    // first; firstIndex: the first one's number counted from the first
    // frame pushed at this rate (D74: a mixer's phase that does not restart).
    void recent(int samples, double delaySeconds, std::vector<float>& mono, unsigned long long& firstIndex) const;

private:
    // Mono / left / right sample `back` frames before the newest (0 =
    // newest); 0 outside what is kept.
    float left(std::size_t back) const;
    float right(std::size_t back) const;
    std::size_t delayFrames(double seconds) const;

    std::vector<float> ring_;  // stereo pairs
    std::size_t capacity_;     // frames
    std::size_t write_;        // next frame
    std::size_t count_;
    unsigned long long total_;  // frames pushed at this rate
    double rate_, seconds_;
    mutable detail::Fft fft_;
    mutable std::vector<std::complex<float> > work_;
    mutable std::vector<float> window_;
};

// The live constellation (D74): `mono` at `rate`, whose first sample is
// number firstIndex, mixed down at toneHz (phase 2 pi f n / rate) and
// averaged over averageSamples, one dot every half average; the dots are
// divided by their mean magnitude.  None when the input is shorter than one
// average, silent, or the rate, tone or average is not a positive number.
void toneConstellation(const float* mono, std::size_t n, unsigned long long firstIndex, double rate, double toneHz,
                       double averageSamples, std::vector<std::complex<float> >& points);

}  // namespace dsp

#endif
