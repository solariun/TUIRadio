// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/IsdbtDemo.h
//  Layer:  Library libtuiradio-dtv (public header)
//
//  What this file does
//  -------------------
//  A one-seg TV station made on the fly, for the demo band and the tests:
//  a 320x240 test card (colour bars, a grey ramp, the station's name, a
//  clock and a ball moving over the bars) at 10 pictures a second, with the
//  SI a receiver needs (PAT, PMT, SDT, NIT, EIT now / next, TOT), through
//  IsdbtTx (mode 3, 1/8, 16QAM 2/3), at any output rate.
//
//  The picture is real H.264 (Constrained Baseline) written without an
//  encoder: every macroblock is sent raw (I_PCM).  An IDR picture every 4 s
//  carries the whole card; the pictures between are P pictures that skip
//  the macroblocks that did not change and resend the ones that did (the
//  ball, the clock).  About 350 kbit/s.  It has no sound.
// ============================================================================
#ifndef TUIRADIO_DTV_ISDBTDEMO_H
#define TUIRADIO_DTV_ISDBTDEMO_H

#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dtv {

// The test card's H.264 stream, picture by picture (Annex B, with the SPS
// and PPS before each IDR).  For the demo station and the tests.
class TestCardEncoder {
public:
    TestCardEncoder();
    ~TestCardEncoder();
    static const int kWidth = 320, kHeight = 240;
    static const int kIdrEvery = 40;  // pictures (4 s at 10 a second)
    // The next picture: `seconds` is the clock it shows (seconds of the day,
    // local) and `n` its number (the ball's place; an IDR when n % kIdrEvery
    // is 0).  Appends its NAL units to `out`.
    void picture(long long n, long long seconds, std::vector<std::uint8_t>& out);
    // The picture last written, as the decoder must give it (I420).
    const std::vector<std::uint8_t>& lastYuv() const;

private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

class IsdbtDemoStation {
public:
    // outRate: the samples' rate (1.02 MS/s and up); the station's channel
    // is at 0 Hz.  unixNow: the clock to start from (the TOT, the card's
    // clock); utcOffsetMinutes: local time's offset (Brazil: -180).
    IsdbtDemoStation(double outRate, long long unixNow, int utcOffsetMinutes = -180);
    ~IsdbtDemoStation();
    // The next n samples (unit power over the segment).
    void generate(std::complex<float>* out, std::size_t n);

    static const std::uint16_t kServiceId = 0xe760;
    static std::string serviceName() { return "TUIRadio TV"; }
    static std::string networkName() { return "TUIRadio Demo"; }

private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

}  // namespace dtv

#endif
