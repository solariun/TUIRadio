// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraDsp.cpp
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  The FFT (radix-2 and Bluestein), rfft, median and percentile of
//  VaraDsp.h.
// ============================================================================
#include "VaraDsp.h"

#include <algorithm>
#include <cmath>

namespace dec {
namespace vara {

namespace {

const double kPi = 3.14159265358979323846;

bool powerOfTwo(std::size_t n) { return n && !(n & (n - 1)); }

void plan(std::size_t n, std::vector<Cd>& tw, std::vector<std::size_t>& rev) {
    tw.resize(n / 2);
    for (std::size_t k = 0; k < n / 2; ++k) tw[k] = std::polar(1.0, -2 * kPi * static_cast<double>(k) / static_cast<double>(n));
    rev.resize(n);
    std::size_t bits = 0;
    while ((static_cast<std::size_t>(1) << bits) < n) ++bits;
    for (std::size_t i = 0; i < n; ++i) {
        std::size_t r = 0;
        for (std::size_t b = 0; b < bits; ++b)
            if (i & (static_cast<std::size_t>(1) << b)) r |= static_cast<std::size_t>(1) << (bits - 1 - b);
        rev[i] = r;
    }
}

}  // namespace

Fft::Fft(std::size_t n) : n_(0), m_(0) { resize(n); }

void Fft::resize(std::size_t n) {
    n_ = n;
    m_ = 0;
    chirp_.clear();
    chirpFft_.clear();
    if (n == 0) return;
    if (powerOfTwo(n)) {
        plan(n, tw_, rev_);
        return;
    }
    // Bluestein: a length-n DFT as a circular convolution of length m >= 2n - 1.
    m_ = 1;
    while (m_ < 2 * n - 1) m_ <<= 1;
    plan(m_, tw_, rev_);
    chirp_.resize(n);
    for (std::size_t k = 0; k < n; ++k) {
        // e^{-i pi k^2 / n}, with k^2 taken mod 2n to keep the angle exact.
        const unsigned long long kk = (static_cast<unsigned long long>(k) * k) % (2ull * n);
        chirp_[k] = std::polar(1.0, -kPi * static_cast<double>(kk) / static_cast<double>(n));
    }
    chirpFft_.assign(m_, Cd(0, 0));
    chirpFft_[0] = std::conj(chirp_[0]);
    for (std::size_t k = 1; k < n; ++k) chirpFft_[k] = chirpFft_[m_ - k] = std::conj(chirp_[k]);
    radix2(&chirpFft_[0], false);
    work_.assign(m_, Cd(0, 0));
}

void Fft::radix2(Cd* a, bool inverse) const {
    const std::size_t n = rev_.size();
    for (std::size_t i = 0; i < n; ++i)
        if (i < rev_[i]) std::swap(a[i], a[rev_[i]]);
    for (std::size_t len = 2; len <= n; len <<= 1) {
        const std::size_t half = len / 2, stride = n / len;
        for (std::size_t i = 0; i < n; i += len)
            for (std::size_t j = 0; j < half; ++j) {
                Cd w = tw_[j * stride];
                if (inverse) w = std::conj(w);
                const Cd u = a[i + j], v = a[i + j + half] * w;
                a[i + j] = u + v;
                a[i + j + half] = u - v;
            }
    }
}

void Fft::transform(Cd* data, bool inverse) const {
    if (n_ == 0) return;
    if (m_ == 0) {
        radix2(data, inverse);
    } else {
        // X[k] = c[k] * sum_j (x[j] c[j]) conj(c[k - j]); for the inverse,
        // conjugate in and out.
        for (std::size_t j = 0; j < m_; ++j) work_[j] = Cd(0, 0);
        for (std::size_t j = 0; j < n_; ++j) work_[j] = (inverse ? std::conj(data[j]) : data[j]) * chirp_[j];
        radix2(&work_[0], false);
        for (std::size_t j = 0; j < m_; ++j) work_[j] *= chirpFft_[j];
        radix2(&work_[0], true);
        const double scale = 1.0 / static_cast<double>(m_);
        for (std::size_t k = 0; k < n_; ++k) {
            const Cd v = work_[k] * scale * chirp_[k];
            data[k] = inverse ? std::conj(v) : v;
        }
    }
    if (inverse) {
        const double s = 1.0 / static_cast<double>(n_);
        for (std::size_t k = 0; k < n_; ++k) data[k] *= s;
    }
}

namespace {

template <typename T>
void rfftImpl(const Fft& plan, const T* x, std::size_t count, std::vector<Cd>& out) {
    const std::size_t n = plan.size();
    std::vector<Cd> buf(n, Cd(0, 0));
    for (std::size_t i = 0; i < n && i < count; ++i) buf[i] = Cd(static_cast<double>(x[i]), 0);
    plan.transform(&buf[0], false);
    out.assign(buf.begin(), buf.begin() + static_cast<long>(n / 2 + 1));
}

template <typename T>
T medianImpl(std::vector<T>& v) {
    if (v.empty()) return T(0);
    const std::size_t m = v.size() / 2;
    std::nth_element(v.begin(), v.begin() + static_cast<long>(m), v.end());
    const T hi = v[m];
    if (v.size() % 2) return hi;
    const T lo = *std::max_element(v.begin(), v.begin() + static_cast<long>(m));
    return (lo + hi) / T(2);
}

}  // namespace

void rfft(const Fft& plan, const float* x, std::size_t count, std::vector<Cd>& out) { rfftImpl(plan, x, count, out); }
void rfft(const Fft& plan, const double* x, std::size_t count, std::vector<Cd>& out) { rfftImpl(plan, x, count, out); }

namespace {

// The modified Bessel function of the first kind, order 0 (its series).
double besselI0(double x) {
    double sum = 1, term = 1;
    const double q = x * x / 4;
    for (int k = 1; k < 200; ++k) {
        term *= q / (static_cast<double>(k) * k);
        sum += term;
        if (term < sum * 1e-17) break;
    }
    return sum;
}

int gcd(int a, int b) {
    while (b) {
        const int t = a % b;
        a = b;
        b = t;
    }
    return a;
}

}  // namespace

std::vector<float> resamplePoly(const std::vector<float>& x, int up, int down) {
    if (up <= 0 || down <= 0) return std::vector<float>();
    const int g = gcd(up, down);
    up /= g;
    down /= g;
    if (up == 1 && down == 1) return x;
    const long nIn = static_cast<long>(x.size());
    // firwin(2 * half + 1, 1 / max, window=('kaiser', 5.0)), scaled to unit
    // gain at 0 Hz, then times `up`.
    const int maxRate = std::max(up, down), half = 10 * maxRate, taps = 2 * half + 1;
    const double cutoff = 1.0 / maxRate, beta = 5.0, i0b = besselI0(beta);
    std::vector<double> h(static_cast<std::size_t>(taps));
    double sum = 0;
    for (int i = 0; i < taps; ++i) {
        const double m = i - (taps - 1) / 2.0;
        const double a = cutoff * m;
        const double sinc = a == 0 ? 1.0 : std::sin(kPi * a) / (kPi * a);
        const double r = 2.0 * i / (taps - 1) - 1.0;
        const double w = besselI0(beta * std::sqrt(std::max(0.0, 1 - r * r))) / i0b;
        h[static_cast<std::size_t>(i)] = cutoff * sinc * w;
        sum += h[static_cast<std::size_t>(i)];
    }
    for (std::size_t i = 0; i < h.size(); ++i) h[i] = h[i] / sum * up;
    // scipy's padding so that output sample 0 sits at input sample 0.
    const long nOut = nIn * up / down + ((nIn * up) % down ? 1 : 0);
    const long prePad = down - half % down;
    const long preRemove = (half + prePad) / down;
    long postPad = 0;
    struct Len {
        static long out(long lenH, long lenIn, long up, long down) { return (((lenIn - 1) * up + lenH) - 1) / down + 1; }
    };
    while (Len::out(taps + prePad + postPad, nIn, up, down) < nOut + preRemove) ++postPad;
    std::vector<double> hp(static_cast<std::size_t>(prePad), 0.0);
    hp.insert(hp.end(), h.begin(), h.end());
    hp.resize(hp.size() + static_cast<std::size_t>(postPad), 0.0);
    // upfirdn: y[n] = sum_k hp[k] * xu[n * down - k], xu = x with up - 1
    // zeros between samples; only the outputs kept are computed.
    const long L = static_cast<long>(hp.size());
    std::vector<float> y(static_cast<std::size_t>(std::max(0L, nOut)));
    for (long o = 0; o < nOut; ++o) {
        const long n = (o + preRemove) * down;  // the position in the upsampled stream
        double acc = 0;
        // xu[j] is nonzero when j % up == 0: j = n - k, so k = n - up * i.
        long i = (n - (L - 1)) <= 0 ? 0 : (n - (L - 1) + up - 1) / up;
        for (; i < nIn; ++i) {
            const long k = n - up * i;
            if (k < 0) break;
            if (k >= L) continue;
            acc += hp[static_cast<std::size_t>(k)] * x[static_cast<std::size_t>(i)];
        }
        y[static_cast<std::size_t>(o)] = static_cast<float>(acc);
    }
    return y;
}

std::vector<float> to48k(const std::vector<float>& x, int rate) {
    if (rate == 48000 || x.empty() || rate <= 0) return x;
    const int g = gcd(48000, rate);
    if (48000 / g <= 320) return resamplePoly(x, 48000 / g, rate / g);
    // A rate with no small ratio to 48 kHz (a receiver whose clock gives
    // 12001 Hz): up by the nearest whole step, then interpolate.
    const int step = std::max(1, static_cast<int>(std::floor(48000.0 / rate + 0.5)));
    const std::vector<float> y = step > 1 ? resamplePoly(x, step, 1) : x;
    const double fs = static_cast<double>(rate) * step;
    const std::size_t n = static_cast<std::size_t>(std::floor(x.size() * 48000.0 / rate + 0.5));
    std::vector<float> out(n);
    for (std::size_t i = 0; i < n; ++i) {
        const double t = static_cast<double>(i) / 48000.0 * fs;
        const std::size_t j = static_cast<std::size_t>(std::floor(t));
        const double f = t - static_cast<double>(j);
        const float a = j < y.size() ? y[j] : 0.0f, b = j + 1 < y.size() ? y[j + 1] : a;
        out[i] = static_cast<float>(a + f * (b - a));
    }
    return out;
}

double median(std::vector<double> v) { return medianImpl(v); }
float median(std::vector<float> v) { return medianImpl(v); }

double percentile(std::vector<double> v, double q) {
    if (v.empty()) return 0;
    std::sort(v.begin(), v.end());
    const double pos = std::max(0.0, std::min(100.0, q)) / 100.0 * static_cast<double>(v.size() - 1);
    const std::size_t i = static_cast<std::size_t>(std::floor(pos));
    if (i + 1 >= v.size()) return v.back();
    return v[i] + (pos - static_cast<double>(i)) * (v[i + 1] - v[i]);
}

}  // namespace vara
}  // namespace dec
