// ============================================================================
//  TUIRadio - a terminal software-defined radio in C++11
//  (https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Excision.cpp
//  Layer:  GNSS (narrowband interference, R6q.12)
//
//  What this file does
//  -------------------
//  Excision (Excision.h).  The inverse transform is the forward one on the
//  conjugate: ifft(X) = conj(fft(conj(X))) / N.  Ready outputs wait in a
//  ring that starts with kExcisionHop zeros, so every call can return as
//  many samples as it was given.
// ============================================================================
#include "gnss/Excision.h"

#include <algorithm>
#include <cmath>

namespace gnss {

namespace {
const long long kWarmFrames = 8;  // frames averaged before anything is cut
const double kPi = 3.14159265358979323846;
const std::size_t kFifoSize = 2 * kExcisionSize;
}  // namespace

Excision::Excision()
    : fft_(kExcisionSize), window_(kExcisionSize), hist_(kExcisionSize), acc_(kExcisionSize), buf_(kExcisionSize), fifo_(kFifoSize), head_(0),
      count_(kExcisionHop), fill_(0), avg_(kExcisionSize, 0.0), sorted_(kExcisionSize), mask_(kExcisionSize, 0), frames_(0), cut_(0),
      strongestDb_(0) {
    for (int i = 0; i < kExcisionSize; ++i) window_[i] = static_cast<float>(std::sqrt(0.5 * (1 - std::cos(2 * kPi * i / kExcisionSize))));
}

void Excision::process(std::complex<float>* x, std::size_t n) {
    for (std::size_t i = 0; i < n; ++i) {
        hist_[static_cast<std::size_t>(kExcisionHop + fill_)] = x[i];
        if (++fill_ == kExcisionHop) {
            frame();
            fill_ = 0;
        }
        x[i] = fifo_[head_];
        head_ = (head_ + 1) % kFifoSize;
        --count_;
    }
}

// Which bins: over the median, the strongest first, at most the share.
void Excision::choose() {
    std::copy(avg_.begin(), avg_.end(), sorted_.begin());
    std::nth_element(sorted_.begin(), sorted_.begin() + kExcisionSize / 2, sorted_.end());
    const double median = sorted_[kExcisionSize / 2];
    const double peak = *std::max_element(avg_.begin(), avg_.end());
    strongestDb_ = median > 0 && peak > 0 ? 10 * std::log10(peak / median) : 0;
    std::fill(mask_.begin(), mask_.end(), 0);
    cut_ = 0;
    if (frames_ < kWarmFrames || !(median > 0)) return;
    const int maxCut = static_cast<int>(kExcisionSize * kExcisionMaxShare);
    const int span = 2 * kExcisionGuard + 1;
    double limit = kExcisionFactor * median;
    int over = 0;
    for (int k = 0; k < kExcisionSize; ++k) over += avg_[k] > limit ? 1 : 0;
    if (over * span > maxCut) {  // too many: only the strongest
        const int keep = maxCut / span;
        std::copy(avg_.begin(), avg_.end(), sorted_.begin());
        std::nth_element(sorted_.begin(), sorted_.end() - keep, sorted_.end());
        limit = std::max(limit, sorted_[static_cast<std::size_t>(kExcisionSize - keep)]);
    }
    for (int k = 0; k < kExcisionSize; ++k) {
        if (!(avg_[k] > limit)) continue;
        for (int d = -kExcisionGuard; d <= kExcisionGuard; ++d) mask_[static_cast<std::size_t>((k + d + kExcisionSize) % kExcisionSize)] = 1;
    }
    for (int k = 0; k < kExcisionSize; ++k) cut_ += mask_[k];
}

void Excision::frame() {
    for (int i = 0; i < kExcisionSize; ++i) buf_[i] = hist_[i] * window_[i];
    fft_.forward(&buf_[0]);
    const double w = frames_ < kWarmFrames ? 1.0 / static_cast<double>(frames_ + 1) : kExcisionAverage;
    for (int k = 0; k < kExcisionSize; ++k) avg_[k] += w * (std::norm(buf_[k]) - avg_[k]);
    ++frames_;
    choose();
    if (cut_) {
        for (int k = 0; k < kExcisionSize; ++k) buf_[k] = mask_[k] ? std::complex<float>() : std::conj(buf_[k]);
        fft_.forward(&buf_[0]);
        const float scale = 1.0f / kExcisionSize;
        for (int i = 0; i < kExcisionSize; ++i) acc_[i] += std::conj(buf_[i]) * (scale * window_[i]);
    } else {  // nothing cut: the input itself (the two windows' product)
        for (int i = 0; i < kExcisionSize; ++i) acc_[i] += hist_[i] * (window_[i] * window_[i]);
    }
    for (int i = 0; i < kExcisionHop; ++i) fifo_[(head_ + count_ + static_cast<std::size_t>(i)) % kFifoSize] = acc_[i];
    count_ += kExcisionHop;
    std::copy(acc_.begin() + kExcisionHop, acc_.end(), acc_.begin());
    std::fill(acc_.begin() + kExcisionHop, acc_.end(), std::complex<float>());
    std::copy(hist_.begin() + kExcisionHop, hist_.end(), hist_.begin());
}

}  // namespace gnss
