// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/SdarsEncoders.cpp
//  Layer:  Library libtuiradio-decoders
//
//  Each sample is the sum of the pulses of the symbols around it, read from
//  a fine table of the root raised cosine, so any rate and clock error is
//  exact.  See SdarsEncoders.h.
// ============================================================================
#include "SdarsEncoders.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace dec {
namespace enc {

namespace {

const double kPi = 3.14159265358979323846;
const int kSpan = 32;     // symbols each side
const int kPerSymbol = 256;

struct Random {
    explicit Random(unsigned seed) : s(seed * 2654435761u + 88172645463325252ull) {}
    std::uint64_t next() {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return s;
    }
    double uniform() { return ((next() >> 11) + 0.5) / 9007199254740992.0; }
    std::uint64_t s;
};

// The root raised cosine of unit energy a symbol, t in symbols.
double pulse(double t, double b) {
    const double kNear = 1e-9, x = 4 * b * t;
    if (std::fabs(t) < kNear) return 1 + b * (4 / kPi - 1);
    if (std::fabs(std::fabs(x) - 1) < kNear)
        return b / std::sqrt(2.0) * ((1 + 2 / kPi) * std::sin(kPi / (4 * b)) + (1 - 2 / kPi) * std::cos(kPi / (4 * b)));
    return (std::sin(kPi * t * (1 - b)) + x * std::cos(kPi * t * (1 + b))) / (kPi * t * (1 - x * x));
}

}  // namespace

std::vector<std::complex<float> > sdarsIq(const std::vector<SdarsCarrier>& carriers, std::size_t n, double rate, double noise, unsigned seed, double clockPpm) {
    std::vector<std::complex<float> > out(n);
    const double real = rate * (1 + clockPpm * 1e-6);
    Random random(seed);
    for (std::size_t c = 0; c < carriers.size(); ++c) {
        const SdarsCarrier& t = carriers[c];
        std::vector<float> table(2 * kSpan * kPerSymbol + 2);
        for (std::size_t i = 0; i < table.size(); ++i) table[i] = static_cast<float>(pulse(static_cast<double>(i) / kPerSymbol - kSpan, t.rolloff));
        const std::size_t count = static_cast<std::size_t>(static_cast<double>(n) / real * t.symbolRate) + 2 * kSpan + 2;
        std::vector<std::complex<float> > symbols(count);
        const float q = static_cast<float>(t.amplitude * std::sqrt(0.5));
        for (std::size_t i = 0; i < count; ++i) {
            const std::uint64_t r = random.next() >> 40;
            symbols[i] = std::complex<float>(r & 1 ? q : -q, r & 2 ? q : -q);
        }
        const double early = random.uniform(), start = random.uniform();
        for (std::size_t i = 0; i < n; ++i) {
            const double seconds = static_cast<double>(i) / real, at = seconds * t.symbolRate + early, whole = std::floor(at);
            const double fine = (at - whole) * kPerSymbol;
            const int cell = static_cast<int>(fine);
            const float f = static_cast<float>(fine - cell);
            std::complex<float> sum;
            const std::size_t first = static_cast<std::size_t>(whole);  // symbol first + k is k - kSpan symbols from `whole`
            for (int k = 1; k <= 2 * kSpan; ++k) {
                const std::size_t p = static_cast<std::size_t>((2 * kSpan - k) * kPerSymbol + cell);
                sum += symbols[first + static_cast<std::size_t>(k)] * (table[p] * (1 - f) + table[p + 1] * f);
            }
            const double turns = t.offsetHz * seconds + start, a = 2 * kPi * (turns - std::floor(turns));
            out[i] += sum * std::complex<float>(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
        }
    }
    if (noise > 0)
        for (std::size_t i = 0; i < n; ++i) {
            const double r = noise * std::sqrt(-std::log(random.uniform())), a = 2 * kPi * random.uniform();
            out[i] += std::complex<float>(static_cast<float>(r * std::cos(a)), static_cast<float>(r * std::sin(a)));
        }
    return out;
}

}  // namespace enc
}  // namespace dec
