// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Gsm.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  GSM cells (Kind::Gsm): which stations are in the band, how strong and how
//  far off frequency, and what each broadcasts to every phone: colour code,
//  frame number and System Information (network, location area, cell).
//
//      dec::GsmDecoder d;
//      d.processIq(iq, n, 13e6 / 3, 947.5e6, 947.4e6);
//      d.view()->cells;
//
//  Only the broadcast channel is read; paging, calls and messages are not
//  looked for (GsmRx.h, spec D79).
//
//  Tuning: anywhere near the cells: every carrier in the sampled 3.7 MHz is
//  looked at (IQ at 4.333 MS/s; narrower() for a receiver that cannot: 2.167
//  or 1.083).
//
//  How it works
//  ------------
//  Blocks of kBlockSeconds (System Information 3 comes at least every 0.95 s)
//  go to a thread of its own; samples that arrive while it works are dropped,
//  cells do not go away.
// ============================================================================
#ifndef TUIRADIO_DECODERS_GSM_H
#define TUIRADIO_DECODERS_GSM_H

#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "Decoder.h"
#include "GsmRx.h"

namespace dec {
namespace gsm {

struct CellView {
    CellView() : first(0), last(0), hits(0) {}
    Cell cell;           // the latest measurement, with the messages last read
    double first, last;  // seconds, by setTimestamp()
    int hits;            // searches that found it
};

struct View {
    View() : serial(0), searches(0), blocks(0), searchMs(0), last(0) {}
    unsigned long long serial;    // changes with every search
    std::vector<CellView> cells;  // those of the latest search first, strongest first
    unsigned long long searches, blocks;
    double searchMs;     // the latest search took
    double last;         // when a cell was last heard; 0: never
    static const std::size_t kMaxCells = 128;
};

}  // namespace gsm

class GsmDecoder : public Decoder {
public:
    GsmDecoder();
    ~GsmDecoder();
    Kind kind() const { return Kind::Gsm; }
    void reset();
    void process(const float* audio, std::size_t n, double rate);  // (audio is ignored)
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const { return 0; }
    bool wantsIq() const { return true; }
    InputSpec input(double dialHz) const { return inputAt(dialHz, width_); }
    bool narrower();
    void processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz);
    void setTimestamp(double unixSeconds) { timestamp_ = unixSeconds; }
    void setSynchronous(bool on) { synchronous_ = on; }  // tests: the search inside processIq

    std::shared_ptr<const gsm::View> view() const;  // any thread
    static InputSpec inputAt(double dialHz, int width);  // width 0, 1, 2: each half the one before
    static const double kBlockSeconds;

private:
    GsmDecoder(const GsmDecoder&);
    GsmDecoder& operator=(const GsmDecoder&);
    struct Job {
        std::vector<gsm::Cf> block;
        double rate, hz, when;
        unsigned generation;
    };
    void work();
    void search(const Job& job);
    void merge(const gsm::Cell& c, double when);

    std::atomic<double> timestamp_;
    double rate_, center_;
    int width_;
    bool synchronous_;
    std::vector<gsm::Cf> fill_;
    gsm::Receiver rx_;             // the worker's
    std::atomic<bool> cancel_;     // the search under way is not wanted any more

    mutable std::mutex mutex_;
    std::condition_variable wake_;
    bool stop_, busy_;
    Job job_;
    unsigned generation_;          // a reset during a search drops its result
    gsm::View work_;
    std::shared_ptr<const gsm::View> view_;
    std::string text_;
    std::thread thread_;
};

}  // namespace dec

#endif
