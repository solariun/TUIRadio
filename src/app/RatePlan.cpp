// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/RatePlan.cpp
//  Layer:  Application (the decoder input contract, D48-D49, spec 6h)
//
//  What this file does
//  -------------------
//  Implements RatePlan.h (spec 6h R6h.2, R6h.4).
// ============================================================================
#include "RatePlan.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace app {

namespace {

const double kSameRate = 1.0;  // S/s: rates closer than this are the same

bool inside(const Source::RateRange& r, double hz) { return hz >= r.low - kSameRate && hz <= r.high + kSameRate; }

}  // namespace

std::string rateWords(double rate) {
    char b[48];
    if (rate >= 1e6) {
        std::snprintf(b, sizeof b, "%.6f", rate / 1e6);
        std::string s = b;
        while (s.size() > 1 && s[s.size() - 1] == '0') s.erase(s.size() - 1);
        if (s[s.size() - 1] == '.') s.erase(s.size() - 1);
        return s + " MS/s";
    }
    std::snprintf(b, sizeof b, "%.0f kS/s", rate / 1e3);
    return b;
}

RatePlan planRate(const dec::InputSpec& spec, const std::vector<Source::RateRange>& ranges, double current) {
    RatePlan p;
    p.rate = current;
    if (!spec.iq) return p;  // audio decoders: any rate (the receiver demodulates)
    p.need = spec.bandwidthHz * dec::kInputGuard;
    if (current >= p.need - kSameRate) return p;  // never lowered (D49)
    // The exact rate, when the receiver runs it (no resampling at all); else
    // the lowest other exact rate the decoder reads (InputSpec::rates).
    for (size_t i = 0; i < ranges.size(); ++i)
        if (spec.rate >= p.need - kSameRate && inside(ranges[i], spec.rate)) {
            p.change = true;
            p.rate = spec.rate;
            return p;
        }
    double listed = 0;
    for (size_t k = 0; k < spec.rates.size(); ++k)
        for (size_t i = 0; i < ranges.size(); ++i)
            if (spec.rates[k] >= p.need - kSameRate && inside(ranges[i], spec.rates[k]) && (listed == 0 || spec.rates[k] < listed))
                listed = spec.rates[k];
    if (listed > 0) {
        p.change = true;
        p.rate = listed;
        return p;
    }
    // Else the lowest it can run above the need.
    double best = 0, top = 0;
    for (size_t i = 0; i < ranges.size(); ++i) {
        top = std::max(top, ranges[i].high);
        if (ranges[i].high < p.need - kSameRate) continue;
        const double at = std::max(ranges[i].low, std::ceil(p.need));
        if (best == 0 || at < best) best = at;
    }
    if (best > 0) {
        p.change = true;
        p.rate = best;
        return p;
    }
    p.ok = false;
    p.rate = current;
    char band[48];
    if (spec.bandwidthHz >= 1e6) std::snprintf(band, sizeof band, "%.3g MHz", spec.bandwidthHz / 1e6);
    else std::snprintf(band, sizeof band, "%.3g kHz", spec.bandwidthHz / 1e3);
    p.reason = "needs " + rateWords(p.need) + " for its " + band + " channel";
    p.reason += "; this receiver reaches " + rateWords(top > 0 ? top : current);
    return p;
}

double planFilter(double bandwidthHz, const std::vector<double>& filters) {
    double best = 0, widest = 0;
    for (size_t i = 0; i < filters.size(); ++i) {
        widest = std::max(widest, filters[i]);
        if (filters[i] >= bandwidthHz && (best == 0 || filters[i] < best)) best = filters[i];
    }
    return best > 0 ? best : widest;
}

}  // namespace app
