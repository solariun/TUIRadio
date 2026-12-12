// ============================================================================
//  tuiradio-dsp - reusable C++11 radio signal processing (part of TUIRadio,
//  https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dsp/ToneWaterfall.cpp
//  Layer:  Library libtuiradio-dsp
//
//  What this file does
//  -------------------
//  The tone waterfall's rows (see ToneWaterfall.h): a ring of the newest
//  samples, a Hann-windowed FFT every half window (each hop when hops are
//  shorter), the peak per bin kept over the hop's windows.
// ============================================================================
#include "ToneWaterfall.h"

#include <algorithm>
#include <cmath>

namespace dsp {

namespace {

const double kPi = 3.14159265358979323846;
const double kSilenceDb = -120.0;   // as AudioAnalyzer: what silence reads
const double kTinyAmplitude = 1e-6; // below this, silence
const int kMinFft = 64, kMaxFft = 65536;

float toDb(double amplitude) { return static_cast<float>(amplitude > kTinyAmplitude ? 20 * std::log10(amplitude) : kSilenceDb); }

}  // namespace

ToneWaterfall::ToneWaterfall(int fftSize, double hopSeconds, std::size_t maxRows)
    : n_(kMinFft),
      hopSeconds_(hopSeconds > 0 ? hopSeconds : kToneHopSeconds),
      maxRows_(maxRows > 0 ? maxRows : 1),
      rate_(0),
      topHz_(0),
      write_(0),
      hop_(0),
      every_(0),
      sinceHop_(0),
      sinceWindow_(0),
      havePeak_(false),
      winSum_(0),
      dropped_(0),
      ffts_(0) {
    while (n_ < fftSize && n_ < kMaxFft) n_ *= 2;   // a power of two
    fft_.resize(n_);
    win_.resize(static_cast<std::size_t>(n_));
    for (int i = 0; i < n_; ++i) {
        win_[static_cast<std::size_t>(i)] = static_cast<float>(0.5 - 0.5 * std::cos(2 * kPi * i / n_));
        winSum_ += win_[static_cast<std::size_t>(i)];
    }
    work_.resize(static_cast<std::size_t>(n_));
    ring_.assign(static_cast<std::size_t>(n_), 0.0f);
}

void ToneWaterfall::reset() {
    std::fill(ring_.begin(), ring_.end(), 0.0f);
    write_ = 0;
    sinceHop_ = sinceWindow_ = 0;
    havePeak_ = false;
    rows_.clear();
    rate_ = 0;
}

void ToneWaterfall::push(const float* stereo, std::size_t frames, double rate, double endTime) {
    if (!(rate > 0) || frames == 0) return;
    if (rate != rate_) {
        reset();
        rate_ = rate;
        hop_ = std::max<std::size_t>(1, static_cast<std::size_t>(hopSeconds_ * rate + 0.5));
        // Windows half a window apart (or each hop, when hops are shorter):
        // every sample is in the middle half of a window, where the Hann
        // window weighs it at least 0.5 (-6 dB), so a short burst anywhere
        // in a hop reaches the row.
        every_ = std::min(hop_, static_cast<std::size_t>(n_) / 2);
    }
    const std::size_t n = static_cast<std::size_t>(n_);
    for (std::size_t i = 0; i < frames; ++i) {
        ring_[write_] = stereo ? 0.5f * (stereo[2 * i] + stereo[2 * i + 1]) : 0.0f;
        write_ = (write_ + 1) % n;
        ++sinceHop_;
        ++sinceWindow_;
        if (sinceWindow_ >= every_) window();
        if (sinceHop_ >= hop_) {
            if (!havePeak_) window();   // (a hop with no window of its own: one at its end)
            emit(endTime - static_cast<double>(frames - 1 - i) / rate);
        }
    }
}

void ToneWaterfall::window() {
    const std::size_t n = static_cast<std::size_t>(n_);
    for (std::size_t i = 0; i < n; ++i) work_[i] = std::complex<float>(ring_[(write_ + i) % n] * win_[i], 0.0f);   // oldest first
    fft_.forward(&work_[0]);
    ++ffts_;
    std::size_t bins = n / 2 + 1;
    if (topHz_ > 0 && rate_ > 0) bins = std::min(bins, static_cast<std::size_t>(topHz_ * n / rate_) + 1);
    if (peak_.size() != bins || !havePeak_) peak_.assign(bins, 0.0f);
    for (std::size_t k = 0; k < bins; ++k) {
        const double scale = (k == 0 || k == n / 2) ? 1.0 : 2.0;   // one-sided: a sine's bin reads its amplitude
        const float a = static_cast<float>(scale * std::abs(work_[k]) / winSum_);
        if (a > peak_[k]) peak_[k] = a;
    }
    havePeak_ = true;
    sinceWindow_ = 0;
}

void ToneWaterfall::emit(double time) {
    ToneRow r;
    r.time = time;
    r.binHz = rate_ / n_;
    r.db.resize(peak_.size());
    for (std::size_t k = 0; k < peak_.size(); ++k) r.db[k] = toDb(peak_[k]);
    rows_.push_back(r);
    while (rows_.size() > maxRows_) {
        rows_.pop_front();
        ++dropped_;
    }
    havePeak_ = false;
    sinceHop_ = 0;
}

void ToneWaterfall::take(std::vector<ToneRow>& out) {
    out.insert(out.end(), rows_.begin(), rows_.end());
    rows_.clear();
}

}  // namespace dsp
