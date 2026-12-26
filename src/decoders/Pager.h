// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Pager.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  Pagers (Kind::Pager): POCSAG at 512, 1200 and 2400 bit/s and FLEX at
//  1600, 3200 and 6400 bit/s, all looked for at once.  Fire brigades,
//  ambulances and hospitals are still alerted this way (the Dutch P2000 is
//  FLEX on 169.65 MHz):
//
//      dec::PagerDecoder p;
//      p.processIq(iq, n, 48000, 169.65e6, 169.65e6);
//      p.takeText(text);      // "FLEX 1600  001234567  A1 ..."
//      p.view()->messages;    // the same as records
//
//  Tuning: the dial on the channel (IQ, 48 kS/s, 20 kHz kept).
//
//  How it works
//  ------------
//  FM discriminator; at every sample the last 32 (POCSAG) or 64 (FLEX)
//  symbols are correlated with the sync words, whatever the polarity, the
//  carrier's offset and the deviation.  A sync gives the timing, the middle
//  and the height of the symbols of what follows, which is read when it has
//  all arrived.  Every word is a BCH(31,21) code word with parity: up to two
//  wrong bits are corrected, worse words are left out (shown as "?").
//
//  Pagers are not encrypted, and messages can hold personal details.  In
//  many countries listening is free but passing on or using what is not
//  meant for you is not: the program only shows them.
// ============================================================================
#ifndef TUIRADIO_DECODERS_PAGER_H
#define TUIRADIO_DECODERS_PAGER_H

#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "Decoder.h"

namespace dec {

// What a message is about, guessed from its first words (the codes used by
// Dutch, Belgian, German, British and Portuguese services).
enum class AlertKind { None, Medical, Fire, Police, Rescue, Test };
const char* alertName(AlertKind k);  // "", "medical", "fire" ...

struct PagerMessage {
    PagerMessage() : time(0), rate(0), flex(false), function(0), alert(AlertKind::None), urgent(false), lost(0) {}
    double time;                      // Unix seconds (setTimestamp)
    int rate;                         // bit/s
    bool flex;
    std::vector<long long> addresses; // one, or all of a FLEX group call
    int function;                     // POCSAG 0..3; FLEX: the vector's type
    std::string type;                 // "alpha", "numeric", "tone"
    std::string text;                 // safe to print
    AlertKind alert;
    bool urgent;                      // "A1", "P 1", "Prio 1" ...
    int lost;                         // words that could not be corrected
};

struct PagerView {
    PagerView() : serial(0), received(0), syncs(0), wordsGood(0), wordsFixed(0), wordsBad(0), lastSync(0), offsetHz(0), deviationHz(0) {}
    unsigned long long serial;             // changes with every change
    std::deque<PagerMessage> messages;     // newest first, at most kMaxMessages
    unsigned long long received, syncs, wordsGood, wordsFixed, wordsBad;
    double lastSync;                       // Unix seconds
    std::string mode;                      // "FLEX 1600", "POCSAG 1200"
    double offsetHz, deviationHz;          // of the last transmission
    static const std::size_t kMaxMessages = 200;
};

// BCH(31,21) + parity of the 21 bits `data` (the top bits of the word), as
// POCSAG sends it, most significant bit first.  FLEX sends the same code
// word least significant bit first.
uint32_t pagerWord(uint32_t data);
// Corrects up to two bits; returns how many were wrong, or -1.
int pagerFix(uint32_t& word);
// The alert guessed from a message's text.
AlertKind pagerAlert(const std::string& text, bool& urgent);

class PagerDecoder : public Decoder {
public:
    PagerDecoder();
    Kind kind() const { return Kind::Pager; }
    void reset();
    void process(const float* audio, std::size_t n, double rate);  // (audio is ignored)
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const { return 0; }
    bool wantsIq() const { return true; }
    void processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz);
    void setTimestamp(double unixSeconds);

    std::shared_ptr<const PagerView> view() const;  // any thread

private:
    struct Job {
        long long at;      // the sample just after the sync's last symbol
        int mode;          // index of the rate table
        double middle, height;  // of the symbols; height < 0: inverted
    };
    double symbol(double endSample, double length) const;  // the mean over one symbol
    void look(int mode);
    void add(const Job& j);
    bool readPocsag(const Job& j);
    bool readFlex(const Job& j);
    void flexPhase(const std::vector<uint32_t>& raw, int rate);
    void finishPocsag();
    void publish(PagerMessage& m);
    void countWord(int fixed);

    double timestamp_, dial_;
    bool rateOk_;
    std::complex<float> last_;
    std::vector<double> sums_;    // running sum of the discriminator
    long long base_;              // the sample number of sums_[0]
    std::vector<Job> jobs_;
    struct Peak {
        Peak() : rho(0), at(0), active(false) {}
        double rho, middle, height;
        long long at;
        bool active;
    };
    std::vector<Peak> peaks_;
    // the POCSAG message being put together
    PagerMessage open_;
    bool openActive_;
    std::vector<int> openBits_;
    long long openUntil_;
    std::map<int, std::vector<long long> > groups_;  // FLEX: addresses called to a group

    mutable std::mutex mutex_;
    std::shared_ptr<PagerView> work_;
    std::shared_ptr<const PagerView> view_;
    std::string text_;
    bool changed_;
};

}  // namespace dec

#endif
