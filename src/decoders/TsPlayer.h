// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/TsPlayer.h
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  dec::TsPlayer: the television player DVB-T2 and DATV share (spec D55):
//  a DVB transport stream in; the service to play chosen (free-to-air with
//  sound first, or the user's choice), its sound decoded (AAC in LATM or
//  ADTS, MPEG-1 / 2 Layer II), its picture (HEVC or H.264) decoded on a
//  thread of its own and handed out in step with the sound; what the
//  multiplex holds said in the log (network, services with their logical
//  channel numbers, now / next, the station's clock).
//
//      dec::TsPlayer p("DVB-T2");
//      p.feed(ts, n, signalSeconds);   // 188-byte packets, the signal's clock
//      p.takeAudio(stereo);  p.takeVideoFrame(f, delay);  p.fillTv(info);
//
//  The receiver around it (OFDM, single carrier) keeps its own signal rows
//  and overload policy; it sheds picture work through setShed / setPaused.
//  One thread calls everything except the picture worker's own.
// ============================================================================
#ifndef TUIRADIO_DECODERS_TSPLAYER_H
#define TUIRADIO_DECODERS_TSPLAYER_H

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "Decoder.h"
#include "IsdbtTv.h"  // TvInfo
#include "dtv/Ts.h"

namespace dec {

// The overload policy of a TV receiver (DVB-T2, DATV), once per block of
// signal.  Each block's timestamp says how long it waited in the radio's
// queue (2 s of it; beyond, the radio drops blocks and every drop breaks a
// frame).  As that grows, in stages: 1 the pictures nothing refers to are
// skipped (also when processIq takes kBusyOn of real time); 2 the picture
// paused; 3 the error correction cut short (kFecFew iterations); 4 blocks
// thrown away (cheaply) until the queue is short, then the receiver
// restarts.  Back down one stage per kCalmSeconds caught up.
// Limits every TV decoder keeps (DVB-T2, DATV).
const std::size_t kTvMaxTextBytes = 65536;      // text waiting for the program
const std::size_t kTvMaxTsBytes = 256u << 20;   // a .ts recording's buffer between hand-overs
const int kTvMaxWorkers = 64;                   // FEC threads, at most
const double kTvLoadWindowSeconds = 1;          // the load (time / signal) measured over this much signal

class TvPace {
public:
    static const int kTopStage = 4;
    static const int kFecFew = 12, kFecFull = 30;  // LDPC iterations at stage 3 / below
    TvPace();
    void reset();
    // `secs` of signal in this block, its wall-clock `timestamp` (0: not
    // known), `load` = processIq's time / the signal's.  False: throw the
    // block away.
    bool step(double secs, double timestamp, double load);
    int stage() const { return stage_; }
    int previousStage() const { return was_; }  // before the last step
    bool changed() const { return stage_ != was_; }
    double lag() const { return lag_; }             // seconds the last block waited
    double skippedSeconds() const { return skipped_; }
    // True once when throwing away ended: the receiver should restart.
    bool takeRestart();
    static const char* stageName(int s);

private:
    double lag_, calmFor_, skipped_, running_;
    int stage_, was_;
    bool dropping_, restart_;
};

class TsPlayer {
public:
    // standard: the name the log uses ("DVB-T2", "DATV").
    explicit TsPlayer(const std::string& standard);
    ~TsPlayer();

    // Everything forgotten (a new channel); `forgetChoice` also drops the
    // service the user chose.
    void clear(bool forgetChoice);
    // Transport-stream packets in; `signalSeconds` is the signal's own
    // clock (seconds of IQ so far), which paces pictures without sound and
    // ages the station's clock.
    void feed(const std::uint8_t* ts, std::size_t n, double signalSeconds);
    void setSignalSeconds(double s);

    void takeText(std::string& out);
    void addText(const std::string& line);  // a line of the owner's for the same log

    int audioRate() const;
    void takeAudio(std::vector<float>& stereo);
    bool takeVideoFrame(Decoder::VideoFrame& f, double audioDelaySeconds);
    std::vector<Service> services() const;
    bool selectService(unsigned id);

    // Picture work shed when the computer is behind: the pictures nothing
    // refers to (setShed), or all of them (setPaused).
    void setShed(bool on);
    void setPaused(bool on);
    bool skipping() const;

    // The service shown, the formats, the multiplex: into a TvInfo (the
    // signal rows are the owner's).
    void fillTv(TvInfo& t) const;
    // "  NPO 1: Journaal" for a status line ("" until named).
    std::string shownSummary() const;
    // The station's clock now (UTC seconds) and the network's name; false
    // until a TDT / TOT came.
    bool stationTime(double& unixSeconds, std::string& network) const;
    unsigned shown() const;
    const dtv::TsDemux& demux() const;

private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

}  // namespace dec

#endif
