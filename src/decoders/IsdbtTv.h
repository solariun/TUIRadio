// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/IsdbtTv.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  ISDB-T one-seg digital television (ABNT NBR 15601-15608, ARIB STD-B31):
//  Brazil's system, also used in Japan and most of Latin America.  The
//  central segment of a 6 MHz TV channel carries the "one-seg" programme: a
//  320x240 (or 320x180) H.264 picture and AAC / HE-AAC sound.
//
//  IQ in (processIq; the program hands it exactly 1.015873 MS/s, D48; any
//  rate from 1.02 to 20 MS/s still works directly, 2.031746 MS/s best:
//  512/63/4 MHz), the TV channel's centre or the dial mixed down, converted
//  to 512/63/8 MS/s; then libtuiradio-dtv: IsdbtRx (OFDM, TMCC, FEC) ->
//  TsDemux (services, programme guide, clock) -> h264::Decoder (picture) and
//  LatmParser + codec::AacDecoder (sound).
//
//  Out: the sound (takeAudio, stereo at audioRate()), the picture
//  (takeVideoFrame, RGB, timed against the sound), the services
//  (services / selectService), status() and tv() for the details: the
//  modulation, MER, error rates, the network and service names, now / next
//  and the station's clock.
// ============================================================================
#ifndef TUIRADIO_DECODERS_ISDBTTV_H
#define TUIRADIO_DECODERS_ISDBTTV_H

#include <complex>
#include <memory>
#include <string>
#include <vector>

#include "Decoder.h"
#include "dtv/IsdbtRx.h"
#include "dtv/Ts.h"

namespace dec {

// Brazilian channel numbering (ABNT NBR 15601; Latin America uses it too):
// VHF 7-13 at 177 + 6 (n - 7) MHz, UHF 14-51 at 473 + 6 (n - 14) MHz, plus
// the 1/7 MHz offset ISDB-T channels are shifted by.
struct TvChannel {
    int number;
    double hz;  // the channel's centre (the one-seg segment's centre)
};
const std::vector<TvChannel>& isdbtChannels();
bool isdbtChannelNear(double hz, TvChannel& out, double within = 150e3);

struct TvInfo {
    std::string standard = "ISDB-T";      // or "DVB-T2"
    // DVB-T2 (and any other standard but ISDB-T): the signal, as rows of
    // label and value for the TV screen (ISDB-T's come from rx).
    std::vector<std::pair<std::string, std::string> > signal;
    int lcn = -1;                         // the service shown's logical channel number
    bool encrypted = false;               // the service shown is scrambled
    dtv::isdbt::RxStatus rx;
    std::string network;                  // NIT network name
    unsigned serviceId = 0;               // the service shown
    std::string serviceName, provider;
    dtv::Event present, following;        // of the service shown
    std::string videoFormat, audioFormat; // "H.264 320x240", "HE-AAC v2 48 kHz stereo"
    bool clockValid = false;
    long long stationTime = 0;            // the station's clock, UTC seconds (when last sent)
    int localOffsetMinutes = 0;           // TOT local time offset
    unsigned long long pictures = 0, concealedMbs = 0, audioUnits = 0, audioErrors = 0;
    dtv::TsStats ts;
    std::string refusal;                  // why a picture or sound cannot be decoded ("" if none)
    std::string videoRefusal;             // the picture's format when it cannot be shown (DVB-T2), or why
    std::vector<std::complex<float> > constellation;  // the last symbol's data carriers
};

// What every digital TV decoder (ISDB-T, DVB-T2, DATV) gives the program:
// what it receives, and its transport stream for a recording.
class TvDecoder : public Decoder {
public:
    virtual TvInfo tv() const = 0;
    // Every transport-stream packet recovered (188 bytes each), for a
    // recording; off by default.
    virtual void setKeepTs(bool on) = 0;
    virtual void takeTs(std::vector<unsigned char>& bytes) = 0;
};

class IsdbtDecoder : public TvDecoder {
public:
    IsdbtDecoder();
    ~IsdbtDecoder();

    Kind kind() const { return Kind::Isdbt; }
    void reset();
    void process(const float* audio, std::size_t n, double rate);  // not used (IQ decoder)
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const { return 0; }

    bool wantsIq() const { return true; }
    void processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz);

    bool hasAudio() const { return true; }
    int audioRate() const;
    void takeAudio(std::vector<float>& stereo);
    bool hasVideo() const { return true; }
    bool takeVideoFrame(VideoFrame& f, double audioDelaySeconds);
    std::vector<Service> services() const;
    bool selectService(unsigned id);
    void setTimestamp(double unixSeconds);

    // ---- ISDB-T's own
    TvInfo tv() const;
    // The last OFDM symbol's equalised data carriers (a constellation plot).
    std::vector<std::complex<float> > constellation() const;
    void setKeepTs(bool on);
    void takeTs(std::vector<unsigned char>& bytes);

private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

}  // namespace dec

#endif
