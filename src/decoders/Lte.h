// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/decoders/Lte.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  LTE cells (Kind::Lte): which stations are on the channel, how strong and
//  how far off frequency, and what each broadcasts to every phone: bandwidth,
//  antennas, frame number (MIB), network, area code and cell identity (SIB1).
//  Towers and Starlink's "direct to cell" satellites alike: a satellite's
//  number is its station number.
//
//      dec::LteDecoder d;
//      d.processIq(iq, n, 15.36e6, 806e6, 806e6);
//      d.view()->cells;
//
//  Only the broadcast channel is read; nothing sent to a phone is looked for.
//
//  Tuning: the dial on a carrier or near several: all those inside the
//  sampled 13 MHz are found and read (IQ, 15.36 MS/s; a receiver
//  that cannot is asked for 7.68, 3.84 or 1.92: narrower() - at 1.92 only
//  the MIB fits).
//
//  How it works
//  ------------
//  Blocks of kBlockSeconds go to a thread of its own (LteRx.h has the
//  receiver); samples that arrive while it works are not needed, cells do
//  not go away.  After the receivers of esp32-space-observatory by Keven
//  Crick (GPL-3.0): the idea of proving each step against wrong identities.
// ============================================================================
#ifndef TUIRADIO_DECODERS_LTE_H
#define TUIRADIO_DECODERS_LTE_H

#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "Decoder.h"
#include "LteRx.h"

namespace dec {

// "Vodafone NL", or "" when the pair is not in the table.
std::string mobileNetworkName(const std::string& mcc, const std::string& mnc);
// The country of an MCC ("Netherlands"), or "".
std::string mobileCountry(const std::string& mcc);
// The LTE band the downlink frequency is in (the first that fits), 0 = none.
int lteBandAt(double hz);
bool isDirectToCell(double hz, const std::string& mcc, const std::string& mnc);

struct LteCellView {
    LteCellView() : hz(0), first(0), last(0), hits(0) {}
    lte::Cell cell;        // the latest measurement, with the best of what was read
    double hz;             // the carrier's middle
    double first, last;    // Unix seconds
    unsigned hits;
    std::vector<float> levels;  // SNR of the last sightings, dB
    std::string network;   // "204-04 Vodafone NL"
};

struct LteView {
    LteView() : serial(0), searches(0), mibs(0), sib1s(0), searchMs(0), hz(0), rate(0), last(0) {}
    unsigned long long serial, searches, mibs, sib1s;
    double searchMs, hz, rate, last;
    std::vector<LteCellView> cells;      // of the sampled width, strongest first, then the others
    std::vector<lte::Cf> points;         // the best cell's broadcast channel
    static const std::size_t kMaxCells = 128, kMaxLevels = 60;
};

class LteDecoder : public Decoder {
public:
    LteDecoder();
    ~LteDecoder();
    Kind kind() const { return Kind::Lte; }
    void reset();
    void process(const float* audio, std::size_t n, double rate);  // (audio is ignored)
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const { return 0; }
    bool wantsIq() const { return true; }
    InputSpec input(double dialHz) const;
    bool narrower();
    void processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz);
    void setTimestamp(double unixSeconds) { timestamp_ = unixSeconds; }
    void setSynchronous(bool on) { synchronous_ = on; }  // tests: the search inside processIq

    std::shared_ptr<const LteView> view() const;  // any thread
    static const double kBlockSeconds;

private:
    LteDecoder(const LteDecoder&);
    LteDecoder& operator=(const LteDecoder&);
    void work();
    void search(const std::vector<lte::Cf>& block, double rate, double hz, double when);

    double timestamp_, rate_, dial_;
    int width_;              // index of the rates
    bool synchronous_;
    std::vector<lte::Cf> fill_;
    lte::Receiver rx_;       // the worker's, with the next four
    std::vector<lte::Cf> moved_;
    std::vector<double> carriers_;  // offsets from the dial with cells, 0 first
    double surveyedHz_, surveyedRate_;
    int sinceSurvey_;

    mutable std::mutex mutex_;
    std::condition_variable wake_;
    bool stop_, busy_;
    std::vector<lte::Cf> job_;
    double jobRate_, jobHz_, jobWhen_;
    unsigned generation_;    // a reset during a search drops its result
    LteView work_;
    std::shared_ptr<const LteView> view_;
    std::string text_;
    std::thread thread_;
};

}  // namespace dec

#endif
