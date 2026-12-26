// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/decoders/Nr.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  5G NR cells (Kind::Nr): which stations are in the band, how strong and
//  how far off frequency, and what each broadcasts to every phone: the frame
//  number and where SIB1 is (MIB), networks, tracking area and cell identity
//  (SIB1).
//
//      dec::NrDecoder d;
//      d.processIq(iq, n, 15.36e6, 778e6, 778e6);
//      d.view()->cells;
//
//  Only the broadcast channel is read; nothing sent to a phone is looked for.
//
//  Tuning: anywhere near the cells: every SS block that is whole inside the
//  sampled 13 MHz is found (IQ at exactly 15.36 MS/s; at another rate
//  nothing is decoded and status() says so).
//
//  How it works
//  ------------
//  Blocks of kBlockSeconds go to a thread of its own (NrRx.h has the
//  receiver, with what it does not read); samples that arrive while it works
//  are dropped, cells do not go away.  After the receivers of
//  esp32-space-observatory by Keven Crick (GPL-3.0).
// ============================================================================
#ifndef TUIRADIO_DECODERS_NR_H
#define TUIRADIO_DECODERS_NR_H

#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "Decoder.h"
#include "NrRx.h"

namespace dec {
namespace nr {

struct CellView {
    CellView() : first(0), last(0), hits(0) {}
    Cell cell;           // the latest measurement, with the MIB and SIB1 last read
    double first, last;  // seconds, by setTimestamp()
    int hits;            // searches that found it
};

struct View {
    View() : serial(0), searches(0), mibs(0), sib1s(0), searchMs(0), last(0) {}
    unsigned long long serial;  // changes with every search
    std::vector<CellView> cells;  // those of the latest search first, strongest first
    unsigned long long searches, mibs, sib1s;
    double searchMs;     // the latest search took
    double last;         // when a cell was last heard (CellView::last of those); 0: never
    static const std::size_t kMaxCells = 128;
};

}  // namespace nr

class NrDecoder : public Decoder {
public:
    NrDecoder();
    ~NrDecoder();
    Kind kind() const { return Kind::Nr; }
    void reset();
    void process(const float* audio, std::size_t n, double rate);  // (audio is ignored)
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const { return 0; }
    bool wantsIq() const { return true; }
    void processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz);
    void setTimestamp(double unixSeconds) { timestamp_ = unixSeconds; }
    void setSynchronous(bool on) { synchronous_ = on; }  // tests: the search inside processIq

    std::shared_ptr<const nr::View> view() const;  // any thread
    static const double kBlockSeconds;

private:
    NrDecoder(const NrDecoder&);
    NrDecoder& operator=(const NrDecoder&);
    struct Job {
        std::vector<nr::Cf> block;
        double hz, when;
        unsigned generation;
    };
    void work();
    void search(const Job& job);
    void merge(const nr::Cell& c, double when);

    std::atomic<double> timestamp_;
    double rate_, center_;
    bool synchronous_;
    std::vector<nr::Cf> fill_;
    nr::Receiver rx_;              // the worker's
    std::atomic<bool> cancel_;     // the search under way is not wanted any more

    mutable std::mutex mutex_;
    std::condition_variable wake_;
    bool stop_, busy_;
    Job job_;
    unsigned generation_;          // a reset during a search drops its result
    nr::View work_;
    std::shared_ptr<const nr::View> view_;
    std::string text_;
    std::thread thread_;
};

}  // namespace dec

#endif
