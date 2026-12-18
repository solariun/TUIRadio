// ============================================================================
//  tuiradio-dsp - reusable C++11 radio signal processing (part of TUIRadio,
//  https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dsp/AudioAnalyzer.cpp
//  Layer:  Library libtuiradio-dsp
//
//  What this file does
//  -------------------
//  The ring of played sound and its measurements (see AudioAnalyzer.h).
//
//  How it fits in
//  --------------
//  Spectrum scaling: Hann window w, X = FFT(x * w), dB = 20 log10(2 |X| /
//  sum(w)), so a full-scale sine's bin reads 0 dB (DC and Nyquist bins
//  without the factor 2).
//
//  Contributing
//  ------------
//  Keep push() cheap: it runs on the sound-writing threads.  It refuses a
//  rate that is not positive and finite (the ring is sized from it).
// ============================================================================
#include "AudioAnalyzer.h"

#include <algorithm>
#include <cmath>

namespace dsp {

namespace {

const double kPi = 3.14159265358979323846;

double toDb(double v) { return v > 1e-6 ? 20 * std::log10(v) : -120.0; }

}  // namespace

AudioAnalyzer::AudioAnalyzer(double seconds)
    : capacity_(0), write_(0), count_(0), total_(0), rate_(0), seconds_(seconds > 0.05 ? seconds : 0.05) {}

void AudioAnalyzer::clear() {
    write_ = 0;
    count_ = 0;
    total_ = 0;
    std::fill(ring_.begin(), ring_.end(), 0.0f);
}

void AudioAnalyzer::push(const float* stereo, std::size_t frames, double rate) {
    if (!(rate > 0) || !std::isfinite(rate) || frames == 0) return;   // (an infinite rate would size the ring from inf)
    if (rate != rate_ || ring_.empty()) {
        rate_ = rate;
        capacity_ = static_cast<std::size_t>(seconds_ * rate) + 1;
        ring_.assign(2 * capacity_, 0.0f);
        write_ = 0;
        count_ = 0;
        total_ = 0;
    }
    for (std::size_t i = 0; i < frames; ++i) {
        float l = 0, r = 0;
        if (stereo) {
            l = stereo[2 * i];
            r = stereo[2 * i + 1];
            if (!(l == l) || !(r == r)) l = r = 0;  // NaN: silence
        }
        ring_[2 * write_] = l;
        ring_[2 * write_ + 1] = r;
        if (++write_ == capacity_) write_ = 0;
    }
    count_ = std::min(capacity_, count_ + frames);
    total_ += frames;
}

float AudioAnalyzer::left(std::size_t back) const {
    if (back >= count_) return 0;
    std::size_t i = (write_ + capacity_ - 1 - back % capacity_) % capacity_;
    return ring_[2 * i];
}

float AudioAnalyzer::right(std::size_t back) const {
    if (back >= count_) return 0;
    std::size_t i = (write_ + capacity_ - 1 - back % capacity_) % capacity_;
    return ring_[2 * i + 1];
}

std::size_t AudioAnalyzer::delayFrames(double seconds) const {
    if (!(seconds > 0) || !(rate_ > 0)) return 0;
    return static_cast<std::size_t>(seconds * rate_);
}

AudioLevels AudioAnalyzer::levels(double windowSeconds, double delaySeconds) const {
    AudioLevels out;
    if (!(rate_ > 0) || count_ == 0) return out;
    const std::size_t d = delayFrames(delaySeconds);
    std::size_t n = static_cast<std::size_t>(std::max(1.0, windowSeconds * rate_));
    double sl = 0, sr = 0, pl = 0, pr = 0;
    for (std::size_t k = 0; k < n; ++k) {
        const double l = left(d + k), r = right(d + k);
        sl += l * l;
        sr += r * r;
        pl = std::max(pl, std::fabs(l));
        pr = std::max(pr, std::fabs(r));
    }
    out.rmsL = toDb(std::sqrt(sl / n));
    out.rmsR = toDb(std::sqrt(sr / n));
    out.peakL = toDb(pl);
    out.peakR = toDb(pr);
    out.clipped = pl >= 0.999 || pr >= 0.999;
    return out;
}

void AudioAnalyzer::spectrum(int fftSize, double delaySeconds, std::vector<float>& db) const {
    int n = 64;
    while (n < fftSize && n < 65536) n *= 2;
    if (fft_.size() != n) {
        fft_.resize(n);
        window_.resize(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) window_[static_cast<std::size_t>(i)] = static_cast<float>(0.5 - 0.5 * std::cos(2 * kPi * i / n));
    }
    work_.resize(static_cast<std::size_t>(n));
    const std::size_t d = delayFrames(delaySeconds);
    double wsum = 0;
    for (int i = 0; i < n; ++i) {
        // oldest first: sample i is (n - 1 - i) frames before the window's end
        const std::size_t back = d + static_cast<std::size_t>(n - 1 - i);
        const float m = 0.5f * (left(back) + right(back));
        work_[static_cast<std::size_t>(i)] = std::complex<float>(m * window_[static_cast<std::size_t>(i)], 0.0f);
        wsum += window_[static_cast<std::size_t>(i)];
    }
    fft_.forward(&work_[0]);
    db.resize(static_cast<std::size_t>(n / 2 + 1));
    for (int k = 0; k <= n / 2; ++k) {
        const double scale = (k == 0 || k == n / 2) ? 1.0 : 2.0;
        db[static_cast<std::size_t>(k)] = static_cast<float>(toDb(scale * std::abs(work_[static_cast<std::size_t>(k)]) / wsum));
    }
}

void AudioAnalyzer::waveform(int samples, double delaySeconds, std::vector<float>& mono) const {
    if (samples < 1) samples = 1;
    const std::size_t n = static_cast<std::size_t>(samples), d = delayFrames(delaySeconds);
    // The stretch is `samples` long and ends `d` frames back; it starts on
    // the first rising zero crossing found up to `samples` further back.
    // `start` - 1 = how far back its first sample is.
    std::size_t start = d + n;
    for (std::size_t k = d + n; k + 1 < d + 2 * n && k + 1 < count_; ++k) {
        const float a = 0.5f * (left(k + 1) + right(k + 1)), b = 0.5f * (left(k) + right(k));
        if (a < 0 && b >= 0) {
            start = k + 1;
            break;
        }
    }
    mono.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t back = start - 1 - i;
        mono[i] = 0.5f * (left(back) + right(back));
    }
}

void AudioAnalyzer::recent(int samples, double delaySeconds, std::vector<float>& mono, unsigned long long& firstIndex) const {
    if (samples < 1) samples = 1;
    const std::size_t n = static_cast<std::size_t>(samples), d = delayFrames(delaySeconds);
    mono.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t back = d + n - 1 - i;
        mono[i] = 0.5f * (left(back) + right(back));
    }
    const unsigned long long back = static_cast<unsigned long long>(d + n);
    firstIndex = total_ > back ? total_ - back : 0;
}

void toneConstellation(const float* mono, std::size_t n, unsigned long long firstIndex, double rate, double toneHz,
                       double averageSamples, std::vector<std::complex<float> >& points) {
    points.clear();
    if (!mono || !(rate > 0) || !std::isfinite(rate) || !(toneHz > 0) || !std::isfinite(toneHz) ||
        !(averageSamples >= 1) || !std::isfinite(averageSamples) || averageSamples > static_cast<double>(n))
        return;
    const std::size_t avg = static_cast<std::size_t>(averageSamples);
    const std::size_t step = std::max<std::size_t>(1, avg / 2);
    // The mixer: exp(-j 2 pi f k / rate) for the absolute index k, kept
    // within one turn (the index's whole cycles dropped) for precision.
    const double cyclesPerSample = toneHz / rate;
    const double start = std::fmod(static_cast<double>(firstIndex) * cyclesPerSample, 1.0);  // (a day at 48 kHz: 4e9 samples, exact in a double)
    std::vector<std::complex<double> > mixed(n);
    for (std::size_t k = 0; k < n; ++k) {
        const double turn = start + std::fmod(static_cast<double>(k) * cyclesPerSample, 1.0);
        const double a = -2 * kPi * turn;
        mixed[k] = std::complex<double>(mono[k] * std::cos(a), mono[k] * std::sin(a));
    }
    // A running sum: each dot the mean of `avg` mixed samples.
    std::vector<std::complex<double> > sum(n + 1);
    for (std::size_t k = 0; k < n; ++k) sum[k + 1] = sum[k] + mixed[k];
    std::vector<std::complex<double> > dots;
    double magnitude = 0;
    for (std::size_t at = 0; at + avg <= n; at += step) {
        const std::complex<double> v = (sum[at + avg] - sum[at]) / static_cast<double>(avg);
        dots.push_back(v);
        magnitude += std::abs(v);
    }
    if (dots.empty() || !(magnitude > 1e-9 * static_cast<double>(dots.size()))) return;
    magnitude /= static_cast<double>(dots.size());
    points.reserve(dots.size());
    for (std::size_t i = 0; i < dots.size(); ++i)
        points.push_back(std::complex<float>(static_cast<float>(dots[i].real() / magnitude), static_cast<float>(dots[i].imag() / magnitude)));
}

}  // namespace dsp
