// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dsp/ChannelFeed.cpp
//  Layer:  Library libtuiradio-dsp
//
//  What this file does
//  -------------------
//  Implements ChannelFeed.h (D50, spec 6h R6h.6).
// ============================================================================
#include "ChannelFeed.h"

#include <algorithm>
#include <cmath>

namespace dsp {

namespace {

const double kPi = 3.14159265358979323846;
const double kGuard = 1.15;            // room for the anti-alias filters (D49)
const double kAttenDb = 70.0;          // every filter's stop band
const double kKaiserBeta = 0.1102 * (kAttenDb - 8.7);
const int kMaxHalfM = 63;              // a half-band spans at most -63..63
const int kMinPolyTaps = 8, kMaxPolyTaps = 256;
const double kDcSeconds = 0.2;         // the DC estimate's time constant
const double kIqSeconds = 0.5;         // the I/Q moments' time constant
const double kMinMoment = 1e-12;       // below: no I/Q correction (silence)
const double kMaxPpm = 300.0;
const double kPpmSlew = 1.0;           // ppm per process() call
const double kExactRelative = 1e-9;    // rates this close are the same
const double kPpmUsed = 0.5;           // a smaller correction does not need the resampler
const float kClipLevel = 0.99f;
const double kStatSeconds = 1.0;

// Kaiser window at x in [-1, 1].
double kaiser(double x) {
    if (x <= -1 || x >= 1) return 0;
    // I0 by its series (converges fast for beta < 10).
    struct I0 {
        static double at(double v) {
            double sum = 1, term = 1;
            for (int k = 1; k < 40; ++k) {
                term *= (v / (2 * k)) * (v / (2 * k));
                sum += term;
                if (term < 1e-12 * sum) break;
            }
            return sum;
        }
    };
    return I0::at(kKaiserBeta * std::sqrt(1 - x * x)) / I0::at(kKaiserBeta);
}

double sinc(double x) { return std::fabs(x) < 1e-12 ? 1.0 : std::sin(kPi * x) / (kPi * x); }

// Taps a Kaiser filter needs for a transition `delta` (as a fraction of the rate).
double kaiserLength(double delta) { return (kAttenDb - 8) / (2.285 * 2 * kPi * std::max(delta, 1e-6)) + 1; }

}  // namespace

// ------------------------------------------------------------- half-band --

void ChannelFeed::HalfBand::design(double rate, double bandwidthHz) {
    // Pass 0..bw/2, stop from rate/2 - bw/2 (what folds onto the band).
    const double delta = (rate / 2 - bandwidthHz) / rate;
    int mm = static_cast<int>(std::ceil((kaiserLength(delta) - 1) / 2));
    if (mm % 2 == 0) ++mm;
    m = std::max(3, std::min(kMaxHalfM, mm));
    if (m % 2 == 0) --m;
    odd.clear();
    double sum = 0.5;
    for (int k = 1; k <= m; k += 2) {
        const double h = 0.5 * sinc(k / 2.0) * kaiser(static_cast<double>(k) / (m + 1));
        odd.push_back(static_cast<float>(h));
        sum += 2 * h;
    }
    for (size_t i = 0; i < odd.size(); ++i) odd[i] = static_cast<float>(odd[i] / sum);
    center = static_cast<float>(0.5 / sum);
    re.assign(2 * m, 0.0f);
    im.assign(2 * m, 0.0f);
    parity = 0;
}

std::size_t ChannelFeed::HalfBand::process(float* xr, float* xi, std::size_t n) {
    const std::size_t hist = 2 * static_cast<std::size_t>(m);
    re.resize(hist + n);
    im.resize(hist + n);
    std::copy(xr, xr + n, re.begin() + hist);
    std::copy(xi, xi + n, im.begin() + hist);
    const std::size_t total = hist + n;
    const float* r = &re[0];
    const float* q = &im[0];
    const std::size_t taps = odd.size();
    std::size_t out = 0;
    std::size_t t = static_cast<std::size_t>(m) + static_cast<std::size_t>(parity);
    for (; t + static_cast<std::size_t>(m) < total; t += 2) {
        float ar = center * r[t], ai = center * q[t];
        for (std::size_t j = 0; j < taps; ++j) {
            const std::size_t d = 2 * j + 1;
            ar += odd[j] * (r[t - d] + r[t + d]);
            ai += odd[j] * (q[t - d] + q[t + d]);
        }
        xr[out] = ar;
        xi[out] = ai;
        ++out;
    }
    // Keep the last 2m samples; where the next output falls in them.
    const std::size_t drop = total - hist;
    parity = static_cast<int>(t - drop - static_cast<std::size_t>(m));
    std::copy(re.begin() + static_cast<std::ptrdiff_t>(drop), re.end(), re.begin());
    std::copy(im.begin() + static_cast<std::ptrdiff_t>(drop), im.end(), im.begin());
    re.resize(hist);
    im.resize(hist);
    return out;
}

// ------------------------------------------------------------- polyphase --

void ChannelFeed::Polyphase::design(double inRate, double outRate, double bandwidthHz) {
    const double low = std::min(inRate, outRate);
    const double pass = std::min(bandwidthHz / 2, 0.45 * low);
    const double stop = std::max(pass + 0.02 * low, low - pass);  // what folds (or images) onto the band
    const double cut = (pass + stop) / 2;
    int t = static_cast<int>(std::ceil(kaiserLength((stop - pass) / inRate)));
    t += t % 2;
    taps = std::max(kMinPolyTaps, std::min(kMaxPolyTaps, t));
    table.assign(static_cast<size_t>(kPhases + 1) * taps, 0.0f);
    const double fc = cut / inRate;  // cycles per input sample
    const double half = taps / 2.0;
    for (int p = 0; p <= kPhases; ++p) {
        double sum = 0;
        float* row = &table[static_cast<size_t>(p) * taps];
        for (int k = 0; k < taps; ++k) {
            const double tau = static_cast<double>(p) / kPhases + half - 1 - k;
            const double h = 2 * fc * sinc(2 * fc * tau) * kaiser(tau / half);
            row[k] = static_cast<float>(h);
            sum += h;
        }
        if (sum != 0)
            for (int k = 0; k < taps; ++k) row[k] = static_cast<float>(row[k] / sum);
    }
    step = inRate / outRate;
    re.assign(static_cast<size_t>(taps), 0.0f);
    im.assign(static_cast<size_t>(taps), 0.0f);
    pos = taps / 2.0 - 1;
}

void ChannelFeed::Polyphase::process(const float* xr, const float* xi, std::size_t n, std::vector<float>& outRe,
                                     std::vector<float>& outIm) {
    re.insert(re.end(), xr, xr + n);
    im.insert(im.end(), xi, xi + n);
    const std::size_t len = re.size();
    const int h = taps / 2;
    while (true) {
        const double fl = std::floor(pos);
        const std::size_t i = static_cast<std::size_t>(fl);
        if (i + static_cast<std::size_t>(h) >= len) break;
        const double mu = pos - fl;
        const double ph = mu * kPhases;
        int p0 = static_cast<int>(ph);
        if (p0 >= kPhases) p0 = kPhases - 1;
        const float a = static_cast<float>(ph - p0);
        const float* r0 = &table[static_cast<size_t>(p0) * taps];
        const float* r1 = r0 + taps;
        const float* sr = &re[i + 1 - h];
        const float* si = &im[i + 1 - h];
        float yr0 = 0, yi0 = 0, yr1 = 0, yi1 = 0;
        for (int k = 0; k < taps; ++k) {
            yr0 += r0[k] * sr[k];
            yi0 += r0[k] * si[k];
            yr1 += r1[k] * sr[k];
            yi1 += r1[k] * si[k];
        }
        outRe.push_back(yr0 + a * (yr1 - yr0));
        outIm.push_back(yi0 + a * (yi1 - yi0));
        pos += step;
    }
    // Keep what the next outputs still need.
    const double fl = std::floor(pos);
    std::size_t keep = static_cast<std::size_t>(std::max(0.0, fl + 1 - h));
    keep = std::min(keep, len);
    re.erase(re.begin(), re.begin() + static_cast<std::ptrdiff_t>(keep));
    im.erase(im.begin(), im.begin() + static_cast<std::ptrdiff_t>(keep));
    pos -= static_cast<double>(keep);
}

// ----------------------------------------------------------------- feed --

ChannelFeed::ChannelFeed()
    : inRate_(0), outRate_(0), bandwidth_(0), block_(1), dcI_(0), dcQ_(0), eII_(0), eQQ_(0), eIQ_(0),
      momentsReady_(false), phR_(1), phI_(0), ppmWanted_(0), ppm_(0), resample_(false), pendAt_(0), statPeak_(0),
      statSq_(0), statClip_(0), statN_(0) {}

void ChannelFeed::setup(double inRate, double outRate, double bandwidthHz, std::size_t block) {
    inRate_ = inRate;
    outRate_ = outRate;
    bandwidth_ = std::max(0.0, bandwidthHz);
    block_ = std::max<std::size_t>(1, block);
    reset();
}

bool ChannelFeed::setFor(double inRate, double outRate, double bandwidthHz, std::size_t block) const {
    return inRate == inRate_ && outRate == outRate_ && std::max(0.0, bandwidthHz) == bandwidth_ &&
           std::max<std::size_t>(1, block) == block_;
}

void ChannelFeed::reset() {
    // The stages: half-bands while the rate stays above the need, then the
    // polyphase step to the exact rate.  The band kept: the decoder's, or
    // (none given) what the exact rate holds.
    halves_.clear();
    const double keep = bandwidth_ > 0 ? bandwidth_ : outRate_ / kGuard;
    double r = inRate_;
    const double need = kGuard * std::max(outRate_, keep);
    while (r > 0 && r / 2 >= need && halves_.size() < 16) {
        HalfBand hb;
        hb.design(r, keep);
        halves_.push_back(hb);
        r /= 2;
    }
    resample_ = std::fabs(r - outRate_) > kExactRelative * outRate_;
    if (r > 0 && outRate_ > 0) poly_.design(r, outRate_, keep);
    last_ = FeedStats();
    last_.inRate = inRate_;
    last_.outRate = outRate_;
    last_.halfBands = static_cast<int>(halves_.size());
    last_.resampling = resample_;
    dcI_ = dcQ_ = 0;
    eII_ = eQQ_ = eIQ_ = 0;
    momentsReady_ = false;
    phR_ = 1;
    phI_ = 0;
    ppm_ = 0;
    pendRe_.clear();
    pendIm_.clear();
    pendAt_ = 0;
    statPeak_ = statSq_ = statClip_ = statN_ = 0;
}

void ChannelFeed::setClockErrorPpm(double ppm) {
    if (ppm == ppm && std::fabs(ppm) <= kMaxPpm) ppmWanted_ = ppm;
}

void ChannelFeed::process(const std::complex<float>* iq, std::size_t n, double offsetHz) {
    if (!iq || n == 0 || !(inRate_ > 0) || !(outRate_ > 0)) return;
    if (wr_.size() < n) {
        wr_.resize(n);
        wi_.resize(n);
    }
    float* xr = &wr_[0];
    float* xi = &wi_[0];

    // 1. finite, statistics, DC (the previous estimate), block sums
    double sumI = 0, sumQ = 0;
    double peak = statPeak_, sq = 0, clip = 0;
    for (std::size_t k = 0; k < n; ++k) {
        float a = iq[k].real(), b = iq[k].imag();
        if (!std::isfinite(a) || !std::isfinite(b)) a = b = 0;
        const float ma = std::fabs(a), mb = std::fabs(b);
        const float m = ma > mb ? ma : mb;
        if (m > peak) peak = m;
        if (m >= kClipLevel) clip += 1;
        sq += static_cast<double>(a) * a + static_cast<double>(b) * b;
        sumI += a;
        sumQ += b;
        xr[k] = a;
        xi[k] = b;
    }
    statPeak_ = peak;
    statSq_ += sq;
    statClip_ += clip;
    statN_ += static_cast<double>(n);
    if (statN_ >= kStatSeconds * inRate_) {
        last_.peak = statPeak_;
        last_.rmsDb = statSq_ > 0 ? 10 * std::log10(statSq_ / statN_) : -200;
        last_.clipShare = statClip_ / statN_;
        statPeak_ = statSq_ = statClip_ = statN_ = 0;
    }
    const double dn = static_cast<double>(n);
    const double aDc = 1 - std::exp(-dn / (kDcSeconds * inRate_));
    dcI_ += aDc * (sumI / dn - dcI_);
    dcQ_ += aDc * (sumQ / dn - dcQ_);

    // 2. DC out, I/Q balance (estimate from the smoothed moments)
    const float di = static_cast<float>(dcI_), dq = static_cast<float>(dcQ_);
    const bool fixIq = momentsReady_ && eII_ > kMinMoment;
    float p = 0, g = 1;
    if (fixIq) {
        const double pp = eIQ_ / eII_;
        const double q1 = eQQ_ - pp * eIQ_;
        if (q1 > kMinMoment) {
            p = static_cast<float>(pp);
            g = static_cast<float>(std::sqrt(eII_ / q1));
        }
    }
    double sII = 0, sQQ = 0, sIQ = 0;
    for (std::size_t k = 0; k < n; ++k) {
        const float a = xr[k] - di, b = xi[k] - dq;
        sII += static_cast<double>(a) * a;
        sQQ += static_cast<double>(b) * b;
        sIQ += static_cast<double>(a) * b;
        xr[k] = a;
        xi[k] = (b - p * a) * g;
    }
    const double aIq = momentsReady_ ? 1 - std::exp(-dn / (kIqSeconds * inRate_)) : 1;
    eII_ += aIq * (sII / dn - eII_);
    eQQ_ += aIq * (sQQ / dn - eQQ_);
    eIQ_ += aIq * (sIQ / dn - eIQ_);
    momentsReady_ = true;

    // 3. the channel to 0 Hz
    if (std::fabs(offsetHz) > 1e-6) {
        const double w = -2 * kPi * offsetHz / inRate_;
        const double cw = std::cos(w), sw = std::sin(w);
        double pr = phR_, pi = phI_;
        for (std::size_t k = 0; k < n; ++k) {
            const float a = xr[k], b = xi[k];
            const float fr = static_cast<float>(pr), fi = static_cast<float>(pi);
            xr[k] = a * fr - b * fi;
            xi[k] = a * fi + b * fr;
            const double nr = pr * cw - pi * sw;
            pi = pr * sw + pi * cw;
            pr = nr;
        }
        const double mag = std::sqrt(pr * pr + pi * pi);
        phR_ = pr / mag;
        phI_ = pi / mag;
    }

    // 4. half-bands
    std::size_t m = n;
    for (size_t s = 0; s < halves_.size(); ++s) m = halves_[s].process(xr, xi, m);

    // 5. the exact rate (and the clock correction)
    if (ppmWanted_ > ppm_) ppm_ = std::min(ppmWanted_, ppm_ + kPpmSlew);
    else if (ppmWanted_ < ppm_) ppm_ = std::max(ppmWanted_, ppm_ - kPpmSlew);
    last_.ppm = ppm_;
    const double r = inRate_ / std::pow(2.0, static_cast<double>(halves_.size()));
    const bool resample = resample_ || std::fabs(ppm_) >= kPpmUsed;
    last_.resampling = resample;
    if (pendAt_ > 0 && pendAt_ >= pendRe_.size() / 2) {
        pendRe_.erase(pendRe_.begin(), pendRe_.begin() + static_cast<std::ptrdiff_t>(pendAt_));
        pendIm_.erase(pendIm_.begin(), pendIm_.begin() + static_cast<std::ptrdiff_t>(pendAt_));
        pendAt_ = 0;
    }
    if (resample) {
        poly_.step = r / outRate_ * (1 + ppm_ * 1e-6);
        poly_.process(xr, xi, m, pendRe_, pendIm_);
    } else {
        pendRe_.insert(pendRe_.end(), xr, xr + m);
        pendIm_.insert(pendIm_.end(), xi, xi + m);
    }
}

bool ChannelFeed::takeBlock(std::vector<std::complex<float> >& out) {
    if (pendRe_.size() - pendAt_ < block_) return false;
    out.resize(block_);
    for (std::size_t k = 0; k < block_; ++k) out[k] = std::complex<float>(pendRe_[pendAt_ + k], pendIm_[pendAt_ + k]);
    pendAt_ += block_;
    return true;
}

FeedStats ChannelFeed::stats() const { return last_; }

}  // namespace dsp
