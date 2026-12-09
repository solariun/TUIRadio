// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/RatePlan.h
//  Layer:  Application (the decoder input contract, D48-D49, spec 6h)
//
//  What this file does
//  -------------------
//  app::planRate: the receiver's sample rate for a decoder's InputSpec.
//
//      RatePlan p = planRate(decoder.input(dial), source.sampleRateRanges(), source.sampleRate());
//      if (!p.ok) say(p.reason);          // "needs 9.0 MS/s; this receiver reaches 3.2 MS/s"
//      else if (p.change) source.setSampleRate(p.rate);
//
//  The rate is never lowered (D49): at or above the need it stays.  Below,
//  the decoder's exact rate when the receiver can run it, else the lowest
//  rate the receiver can run above the need, else refused.
//  app::planFilter: the baseband filter for the decoder's bandwidth.
// ============================================================================
#ifndef TUIRADIO_APP_RATEPLAN_H
#define TUIRADIO_APP_RATEPLAN_H

#include <string>
#include <vector>

#include "../decoders/Decoder.h"
#include "Source.h"

namespace app {

struct RatePlan {
    RatePlan() : ok(true), change(false), rate(0), need(0) {}
    bool ok;             // the decoder can run on this receiver
    bool change;         // the rate must change to `rate`
    double rate;         // the receiver's rate to use (S/s)
    double need;         // the lowest rate that holds the decoder's band
    std::string reason;  // why not (ok false), in words
};

// `ranges`: what the receiver can run; `current`: its rate now.
RatePlan planRate(const dec::InputSpec& spec, const std::vector<Source::RateRange>& ranges, double current);

// The baseband filter to use: the narrowest of `filters` holding
// bandwidthHz, else the widest; 0 when there are none.
double planFilter(double bandwidthHz, const std::vector<double>& filters);

// Rates in words: "9.142857 MS/s", "960 kS/s".
std::string rateWords(double rate);

}  // namespace app

#endif
