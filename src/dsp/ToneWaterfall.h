// ============================================================================
//  tuiradio-dsp - reusable C++11 radio signal processing (part of TUIRadio,
//  https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dsp/ToneWaterfall.h
//  Layer:  Library libtuiradio-dsp (public header)
//
//  What this file does
//  -------------------
//  dsp::ToneWaterfall: the rows of a fine audio waterfall (TUIRadio D58,
//  the tone waterfall of FT8, FT4, JS8 and MTX).  The sound is pushed as it
//  goes out; every hop (kToneHopSeconds, 0.1 s) one row comes out: the
//  spectrum (dBFS per bin, Hann window, kToneFftSize points: 5.9 Hz bins at
//  48 kHz), each bin the peak of the hop's windows.  Windows are half a
//  window apart (4096 samples: 1-2 a hop at 48 kHz, ~11.7 FFTs a second;
//  each hop when hops are shorter), so every sample sits in the middle half
//  of one, weighed at least 0.5: a short burst anywhere in a hop reaches
//  its row.  Rows wait in a queue of at most kMaxToneRows (the oldest
//  dropped) for take().
//
//      dsp::ToneWaterfall tw;
//      tw.setTopHz(3000);                        // only 0 ... 3 kHz kept
//      tw.push(stereo, frames, 48000, now);      // as the sound goes out
//      std::vector<dsp::ToneRow> rows;
//      tw.take(rows);                            // ~10 rows a second
//
//  Rows are made where the sound is, at a fixed hop, not by the screen: the
//  same rows whatever the frame rate.
//
//  How it fits in
//  --------------
//  Pure, single-threaded (the caller locks).  TUIRadio's Radio pushes every
//  block written to the sound card while the tone waterfall is shown; the
//  interface takes the rows each frame.  Uses detail::Fft.
//
//  Contributing
//  ------------
//  Strict C++11; push() allocates nothing once the window exists, except a
//  row's own vector.
// ============================================================================
#ifndef TUIRADIO_DSP_TONEWATERFALL_H
#define TUIRADIO_DSP_TONEWATERFALL_H

#include <complex>
#include <cstddef>
#include <deque>
#include <vector>

#include "Fft.h"

namespace dsp {

const int kToneFftSize = 8192;           // 5.9 Hz bins at 48 kHz
const double kToneHopSeconds = 0.1;      // one row each 0.1 s
const std::size_t kMaxToneRows = 64;     // waiting for the screen (6.4 s)

struct ToneRow {
    ToneRow() : time(0), binHz(0) {}
    double time;             // when the hop's last sample was pushed (the caller's clock)
    double binHz;            // bin width: db[k] is k * binHz
    std::vector<float> db;   // dBFS (a full-scale sine's bin reads 0 dB), from 0 Hz up
};

class ToneWaterfall {
public:
    explicit ToneWaterfall(int fftSize = kToneFftSize, double hopSeconds = kToneHopSeconds, std::size_t maxRows = kMaxToneRows);

    // Stereo frames (L, R, L, R ...) at `rate`, the last of them at
    // `endTime`; stereo = null: silence.  A new rate starts afresh.
    void push(const float* stereo, std::size_t frames, double rate, double endTime);
    // The rows made since the last call, oldest first (appended to out).
    void take(std::vector<ToneRow>& out);
    void reset();
    // Bins above this are not kept (0 = up to half the rate).
    void setTopHz(double hz) { topHz_ = hz > 0 ? hz : 0; }
    int fftSize() const { return n_; }
    // Rows dropped because nobody took them in time; FFTs done so far.
    std::size_t dropped() const { return dropped_; }
    std::size_t ffts() const { return ffts_; }

private:
    void window();               // one FFT of the newest n_ samples into peak_
    void emit(double time);      // peak_ as a row

    int n_;
    double hopSeconds_;
    std::size_t maxRows_;
    double rate_, topHz_;
    std::vector<float> ring_;    // the newest n_ mono samples
    std::size_t write_;
    std::size_t hop_, every_;    // samples a hop, samples between windows
    std::size_t sinceHop_, sinceWindow_;
    bool havePeak_;
    std::vector<float> win_;     // Hann
    double winSum_;
    std::vector<float> peak_;    // power per bin over the hop's windows
    detail::Fft fft_;
    std::vector<std::complex<float> > work_;
    std::deque<ToneRow> rows_;
    std::size_t dropped_, ffts_;
};

}  // namespace dsp

#endif
