// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/IqDecimator.h
//  Layer:  Application (the receiver shared on the network)
//
//  What this file does
//  -------------------
//  The server's own rate reduction (spec D53, §6j): a client may ask for a
//  rate the device cannot run (a HackRF below 2 MS/s); the server runs the
//  device at a whole multiple of it and keeps one sample in N.
//
//      app::ServerRatePlan p = app::planServerRate(500000, ranges);  // 2 MS/s, N = 4
//      app::IqDecimator d;
//      d.setup(p.decimation, p.deviceRate);
//      d.process(bytes, n, out);    // u8 I/Q in, u8 I/Q out at deviceRate / N
//
//  The decimator low-passes to 0.4 of the output rate (60 dB down from 0.5:
//  nothing folds in) with dsp::detail::FirDecimator, on floats centred at 127.5.
// ============================================================================
#ifndef TUIRADIO_APP_IQDECIMATOR_H
#define TUIRADIO_APP_IQDECIMATOR_H

#include <cstddef>
#include <cstdint>
#include <vector>

#include "Source.h"
#include "dsp/Filters.h"

namespace app {

// The lowest rate a TUIRadio server offers its clients (beacon rate_min).
const double kMinNetworkRate = 500000;
// The largest decimation the server applies.
const int kMaxServerDecimation = 64;

struct ServerRatePlan {
    double deviceRate;  // the rate the device runs
    int decimation;     // 1: as it is; 0: refused (no whole multiple fits)
};
// For a rate a client asked for: the device's rate (want x N, the smallest N
// a range holds) and N.
ServerRatePlan planServerRate(double want, const std::vector<Source::RateRange>& ranges);

class IqDecimator {
public:
    IqDecimator();
    // N = 1 (or less): the bytes pass as they are.
    void setup(int decimation, double deviceRate);
    void reset();
    int decimation() const { return n_; }
    // n bytes of u8 I/Q (even) in; `out` replaced with the decimated bytes.
    void process(const std::uint8_t* iq, std::size_t n, std::vector<std::uint8_t>& out);

private:
    int n_;
    dsp::detail::FirDecimator fir_;
    std::vector<float> re_, im_, outRe_, outIm_;
};

}  // namespace app

#endif
