// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Dvbt2Tv.h
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  dec::Dvbt2Decoder: DVB-T2 television (Europe: the Netherlands, Germany,
//  the UK ...) from IQ at 9.142857 MS/s (64/7 MHz, an 8 MHz channel; the
//  program hands it exactly that, D48: inputFor; other rates up to 20 MS/s
//  are still resampled here for programs that call it directly).  The receiver (src/dtv/Dvbt2Rx) gives the
//  transport stream; this file chooses a service, plays its sound (AAC in
//  LATM or ADTS, MPEG-1 / 2 Layer II) and says what the multiplex holds:
//  the services with their logical channel numbers, which are encrypted,
//  now / next, the station clock.  The picture (HEVC, or H.264) is decoded
//  on a thread of its own and shown in step with the sound.
//
//  The FEC (LDPC, BCH) runs on worker threads (about half the cores), a
//  frame or two behind the demodulator.
// ============================================================================
#ifndef TUIRADIO_DECODERS_DVBT2TV_H
#define TUIRADIO_DECODERS_DVBT2TV_H

#include <complex>
#include <memory>
#include <string>
#include <vector>

#include "Decoder.h"
#include "IsdbtTv.h"  // TvChannel, TvInfo
#include "dtv/Dvbt2Rx.h"

namespace dec {

// Europe's TV channels: VHF 5-12 (7 MHz, 177.5 ... 226.5 MHz) and UHF 21-48
// (8 MHz, 474 ... 690 MHz), by their centres.
const std::vector<TvChannel>& dvbtChannels();
bool dvbtChannelNear(double hz, TvChannel& out, double within = 150e3);

class Dvbt2Decoder : public Decoder {
public:
    Dvbt2Decoder();
    ~Dvbt2Decoder();

    Kind kind() const { return Kind::Dvbt2; }
    void reset();
    void process(const float* audio, std::size_t n, double rate);  // not used (IQ decoder)
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const { return 0; }

    bool wantsIq() const { return true; }
    // The receiver's sample-clock error it measures (Dvbt2Status::clockPpm),
    // NaN until it is locked.
    double clockErrorPpm() const;
    void processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz);

    bool hasAudio() const { return true; }
    int audioRate() const;
    void takeAudio(std::vector<float>& stereo);
    bool hasVideo() const { return true; }
    bool takeVideoFrame(VideoFrame& f, double audioDelaySeconds);
    std::vector<Service> services() const;
    bool selectService(unsigned id);
    void setTimestamp(double unixSeconds);

    // ---- DVB-T2's own
    TvInfo tv() const;
    dtv::t2::Dvbt2Status rx() const;
    // FEC threads (0: about half the cores; 1: inline).
    void setWorkers(int n);
    // Every transport-stream packet recovered (188 bytes each), for a
    // recording; off by default.
    void setKeepTs(bool on);
    void takeTs(std::vector<unsigned char>& bytes);

private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

}  // namespace dec

#endif
