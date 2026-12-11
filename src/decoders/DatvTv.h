// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/DatvTv.h
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  dec::DatvDecoder: amateur digital television, DVB-S or DVB-S2, whichever
//  is on the air (spec D55, §6l).  The receiver (src/dtv/DatvRx) finds the
//  carrier, its symbol rate (Auto: the ham ladder 25k ... 2M, or the rate
//  set) and the standard, corrects the errors and gives the transport
//  stream; dec::TsPlayer (shared with DVB-T2) plays it: the services, the
//  sound, the picture (H.264 or HEVC) on a thread of its own.
//
//      dec::DatvDecoder d;
//      d.setSymbolRate(0);                 // Auto (or 333000 ...)
//      d.processIq(iq, n, rate, centerHz, dialHz);
//
//  Its input (input()): Auto asks for a kDatvAutoBandHz channel (symbol
//  rates up to 1.5 MS/s) at kDatvAutoRate; the receiver needs only 2.33
//  MS/s for it (an RTL-SDR at 2.4 holds it, the program interpolating).  A
//  rate set asks for what that rate occupies, at the receiver's preferred
//  input rate (4 samples a symbol).
// ============================================================================
#ifndef TUIRADIO_DECODERS_DATVTV_H
#define TUIRADIO_DECODERS_DATVTV_H

#include <complex>
#include <memory>
#include <string>
#include <vector>

#include "Decoder.h"
#include "IsdbtTv.h"  // TvDecoder, TvInfo
#include "dtv/DatvRx.h"

namespace dec {

const double kDatvRollOffBand = 1.35;    // occupied band per symbol rate (the widest roll-off)
const double kDatvAutoTopRate = 1.5e6;   // Auto finds up to this symbol rate (QO-100's beacon)
const double kDatvAutoBandHz = kDatvAutoTopRate * kDatvRollOffBand;  // its channel: 2.025 MHz
const double kDatvAutoRate = 4.8e6;     // delivered at (3.2 samples a symbol at 1.5 MS/s; the receiver needs 2.2)
// The symbol rates hams use (the Settings list; Auto snaps to these).
const std::vector<double>& datvSymbolRates();
// The input DATV asks for: symbolRate 0 (Auto) a kDatvAutoBandHz channel at
// kDatvAutoRate; else that rate's band at DatvRx::preferredSampleRate.
InputSpec datvInput(double dialHz, double symbolRate);

class DatvDecoder : public TvDecoder {
public:
    DatvDecoder();
    ~DatvDecoder();

    Kind kind() const { return Kind::Datv; }
    void reset();
    void process(const float* audio, std::size_t n, double rate);  // not used (IQ decoder)
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const { return 0; }

    bool wantsIq() const { return true; }
    InputSpec input(double dialHz) const;
    void processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz);

    bool hasAudio() const { return true; }
    int audioRate() const;
    void takeAudio(std::vector<float>& stereo);
    bool hasVideo() const { return true; }
    bool takeVideoFrame(VideoFrame& f, double audioDelaySeconds);
    std::vector<Service> services() const;
    bool selectService(unsigned id);
    void setTimestamp(double unixSeconds);

    // ---- DATV's own
    TvInfo tv() const;
    dtv::datv::DatvStatus rx() const;
    // 0: Auto (the ladder); else that rate (S/s).
    void setSymbolRate(double symbolsPerSecond);
    double symbolRateSetting() const;
    // Auto, or DVB-S / DVB-S2 only.
    void setStandard(dtv::datv::Standard s);
    dtv::datv::Standard standardSetting() const;
    // FEC threads (0: about half the cores; 1: inline).
    void setWorkers(int n);
    void setKeepTs(bool on);
    void takeTs(std::vector<unsigned char>& bytes);

private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

}  // namespace dec

#endif
