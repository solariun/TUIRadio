// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/IqDecimator.cpp
//  Layer:  Application (the receiver shared on the network)
//
//  What this file does
//  -------------------
//  IqDecimator.h: the server's rate plan and its decimator (spec D53, §6j).
// ============================================================================
#include "IqDecimator.h"

#include <algorithm>
#include <cmath>

#include "dsp/DspCommon.h"

namespace app {

namespace {

const double kCentre = 127.5;      // u8 zero
const double kPassFraction = 0.4;  // of the output rate: the band kept
const double kStopFraction = 0.5;  // of the output rate: where folding starts
const double kStopDb = 60;

bool inRanges(double hz, const std::vector<Source::RateRange>& ranges) {
    for (std::size_t i = 0; i < ranges.size(); ++i)
        if (hz >= ranges[i].low && hz <= ranges[i].high) return true;
    return false;
}

}  // namespace

ServerRatePlan planServerRate(double want, const std::vector<Source::RateRange>& ranges) {
    ServerRatePlan p;
    p.deviceRate = 0;
    p.decimation = 0;
    if (!(want > 0)) return p;
    for (int n = 1; n <= kMaxServerDecimation; ++n) {
        if (inRanges(want * n, ranges)) {
            p.deviceRate = want * n;
            p.decimation = n;
            return p;
        }
    }
    return p;
}

IqDecimator::IqDecimator() : n_(1) {}

void IqDecimator::setup(int decimation, double deviceRate) {
    n_ = std::max(1, decimation);
    if (n_ > 1) {
        const double out = deviceRate / n_;
        fir_.setup(dsp::detail::designLowPass(deviceRate, kPassFraction * out, kStopFraction * out, kStopDb), n_);
    }
}

void IqDecimator::reset() { fir_.reset(); }

void IqDecimator::process(const std::uint8_t* iq, std::size_t n, std::vector<std::uint8_t>& out) {
    if (n_ <= 1) {
        out.assign(iq, iq + n);
        return;
    }
    const std::size_t samples = n / 2;
    re_.resize(samples);
    im_.resize(samples);
    for (std::size_t k = 0; k < samples; ++k) {
        re_[k] = static_cast<float>(iq[2 * k] - kCentre);
        im_[k] = static_cast<float>(iq[2 * k + 1] - kCentre);
    }
    outRe_.resize(fir_.maxOutput(samples));
    outIm_.resize(outRe_.size());
    const std::size_t m = fir_.process(&re_[0], &im_[0], samples, &outRe_[0], &outIm_[0]);
    out.resize(2 * m);
    for (std::size_t k = 0; k < m; ++k) {
        out[2 * k] = static_cast<std::uint8_t>(std::max(0.0, std::min(255.0, std::floor(outRe_[k] + kCentre + 0.5))));
        out[2 * k + 1] = static_cast<std::uint8_t>(std::max(0.0, std::min(255.0, std::floor(outIm_[k] + kCentre + 0.5))));
    }
}

}  // namespace app
