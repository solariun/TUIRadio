// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/LandMobile.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  What the three land mobile radio decoders (Tetra.h, P25.h, Dmr.h) share:
//
//    - lmr::View, the picture of the channel a program shows: the network,
//      the calls, the recent events, the symbols, the counters;
//    - lmr::Journal, which keeps the calls and events (bounded lists) and
//      writes one ASCII line per event;
//    - the block codes (Golay, BCH, Hamming, quadratic residue,
//      Reed-Muller, Reed-Solomon), the CRC and the P25 trellis;
//    - lmr::FourLevelRx, the receiver for 4800 symbols/s four-level FSK
//      (P25 C4FM and CQPSK, DMR) from IQ at 48 kS/s;
//    - lmr::Pi4Rx, the receiver for TETRA's pi/4-DQPSK, IQ at 72 kS/s.
//
//  Only signalling sent in the clear is read.  Nothing here decrypts or
//  handles keys, and no voice is decoded (IMBE, AMBE+2 and ACELP are not
//  implemented): an encrypted call is reported as "encrypted".
//
//  How it fits in
//  --------------
//  Programs use View; the rest is for the decoders, LandMobileEncoders.h and
//  tests/test_landmobile.cpp.  Standard library only.
//
//  Contributing
//  ------------
//  Everything received is hostile: bitsValue() answers 0 past the end, every
//  list has a limit.  Bits are one per byte (0 / 1), first on the air first.
// ============================================================================
#ifndef TUIRADIO_DECODERS_LANDMOBILE_H
#define TUIRADIO_DECODERS_LANDMOBILE_H

#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "Decoder.h"

namespace dec {
namespace lmr {

// ---- The picture of the channel ---------------------------------------------

// The network, as far as its signalling told.  Which fields are used depends
// on the system; 0 (or "") = not heard.
struct Network {
    Network()
        : known(false), mcc(0), mnc(0), colourCode(0), locationArea(0), nac(0), wacn(0), systemId(0), rfss(0), site(0),
          controlHz(0), airEncryption(false) {}
    bool known;
    std::string name;        // "TETRA 901-9999 CC 1", "P25 NAC 293", "DMR CC 1"
    unsigned mcc, mnc;       // TETRA
    unsigned colourCode;     // TETRA, DMR
    unsigned locationArea;   // TETRA
    unsigned nac;            // P25
    unsigned wacn;           // P25
    unsigned systemId;       // P25 system, DMR Tier III system identity code
    unsigned rfss, site;     // P25
    double controlHz;        // the main / control carrier, Hz
    bool airEncryption;      // TETRA: the cell offers air interface encryption
    std::vector<std::string> details;   // further lines for people (ASCII)
};

struct Call {
    Call()
        : group(0), source(0), slot(0), groupCall(true), emergency(false), encrypted(false), active(true), channelHz(0),
          start(0), lastHeard(0) {}
    unsigned group;      // talkgroup, or the called unit when !groupCall; 0 = not known
    unsigned source;     // the talking unit; 0 = not known
    int slot;            // 1.. on TDMA systems, 0 = none or not known
    bool groupCall;
    bool emergency;
    bool encrypted;      // as signalled; never decrypted
    bool active;         // false: ended, kept for a while
    double channelHz;    // where a trunked call was sent (0 = here / not known)
    double start, lastHeard;   // on setTimestamp()'s clock
    std::string detail;  // ASCII: algorithm, usage marker ...
};

struct Event {
    Event() : time(0), emergency(false), network(false) {}
    double time;
    std::string text;    // ASCII
    bool emergency;
    bool network;        // about the network itself (found, lost, its cell): not a call
};

// What a TDMA slot carries now.
struct SlotUse {
    SlotUse() : slot(0), traffic(false) {}
    int slot;
    bool traffic;
    std::string use;     // "control", "traffic", "idle", "voice" ...
};

struct View {
    View() : kind(Kind::Dmr), fourLevel(true), offsetHz(0), framesGood(0), framesBad(0) {}
    Kind kind;
    Network network;
    std::vector<Call> calls;       // latest first, at most kMaxCalls
    std::vector<Event> events;     // oldest first, at most kMaxEvents
    std::vector<SlotUse> slots;    // TDMA systems
    // The last symbols: fourLevel, the real part is the deviation (-3, -1,
    // 1, 3 ideally) and the imaginary part 0; else the phase change of each
    // symbol as a point (TETRA: on the diagonals, radius about 1).
    bool fourLevel;
    std::vector<std::complex<float> > symbols;
    double offsetHz;               // the carrier's offset as measured
    unsigned framesGood;           // passed their check (CRC / parity)
    unsigned framesBad;            // failed it
};

const std::size_t kMaxCalls = 32;
const std::size_t kMaxEvents = 200;
const std::size_t kMaxPoints = 256;

// Calls, events and text, with their limits.
class Journal {
public:
    Journal();
    void reset();                  // the timestamp is forgotten too
    // The clock: `unixSeconds` is the time of sample `sample`.
    void setClock(double unixSeconds, long long sample) { clock_ = unixSeconds; clock_sample_ = sample; }
    double timeOf(double sample, double rate) const { return clock_ + (sample - clock_sample_) / rate; }

    // The start of each line ("DMR CC 1").
    void setTag(const std::string& tag) { tag_ = tag; }
    void event(double time, const std::string& text, bool emergency = false, bool network = false);
    // A call heard: the active call of the same slot and called party is
    // brought up to date (an event for a new talker, an emergency, the
    // encryption), else a new one begins.
    void heard(double time, const Call& c);
    void ended(double time, int slot, unsigned group, bool any_group);
    // Ends the calls not heard for `timeout` s, forgets old ones.
    void expire(double time, double timeout);

    void takeText(std::string& out);
    unsigned characters() const { return characters_; }
    const std::vector<Call>& calls() const { return calls_; }
    const std::vector<Event>& events() const { return events_; }
    std::size_t activeCalls() const;

private:
    void close(double time, Call& c);
    double clock_;
    long long clock_sample_;
    std::string tag_, text_;
    unsigned characters_;
    std::vector<Call> calls_;
    std::vector<Event> events_;
};

// printf into a string (ASCII, at most 255 characters).
std::string format(const char* fmt, ...)
#if defined(__GNUC__)
    __attribute__((format(printf, 1, 2)))
#endif
    ;

// ---- Bits, CRC and block codes ------------------------------------------------

typedef std::vector<unsigned char> Bits;

// n bits (at most 32) from `at`, first = most significant; 0 past the end.
unsigned bitsValue(const Bits& b, std::size_t at, int n);
void putBits(Bits& b, std::uint64_t value, int n);
// CRC-CCITT (x^16 + x^12 + x^5 + 1) of n bits from `at`, not inverted.
unsigned crcCcitt(const Bits& b, std::size_t at, std::size_t n, unsigned init);

// A systematic binary code of up to 64 bits: k data bits first (the most
// significant), then the parity.
class BlockCode {
public:
    // From a generator polynomial of degree n - k (minus one when
    // `overall`: a parity bit over the whole word follows).
    BlockCode(int n, int k, std::uint64_t poly, bool overall);
    // From the parity part of each row, data bit 1 (the first) first.
    BlockCode(int n, int k, const unsigned* parity_rows);
    int n() const { return n_; }
    int k() const { return k_; }
    std::uint64_t encode(unsigned data) const;
    // The nearest codeword, by trying them all.  Returns the number of bits
    // that differ, or -1 when more than max_errors.
    int nearest(std::uint64_t word, int max_errors, unsigned& data) const;
    // Corrects one bit.  Returns the bits corrected (0, 1) or -1.
    int fixOne(std::uint64_t& word) const;

private:
    int n_, k_;
    std::vector<std::uint64_t> rows_;   // row i = the codeword of data bit i (0 = last)
};

const BlockCode& golay24();      // (24,12,8): P25
const BlockCode& golay20();      // (20,8,7): DMR slot type
const BlockCode& golay18();      // (18,6,8): P25 header
const BlockCode& bch63();        // (63,16,23): P25 NID
const BlockCode& residue16();    // (16,7,6): DMR embedded signalling
const BlockCode& hamming15();    // (15,11,3): DMR BPTC rows
const BlockCode& hamming13();    // (13,9,3): DMR BPTC columns
const BlockCode& hamming16();    // (16,11,4): DMR embedded link control
const BlockCode& hamming7();     // (7,4,3): DMR TACT
const BlockCode& hamming10();    // (10,6,3): P25 link control
const BlockCode& reedMuller30(); // (30,14,8): TETRA access assignment

// A shortened Reed-Solomon code with the roots a^1 .. a^(n-k).
class ReedSolomon {
public:
    ReedSolomon(int bits, unsigned poly, int n, int k);
    // data: k symbols; appends the n - k parity symbols.
    void encode(std::vector<int>& data) const;
    // Corrects up to (n - k) / 2 symbols.  Returns how many, or -1.
    int decode(std::vector<int>& word) const;

private:
    int mul(int a, int b) const { return a && b ? exp_[log_[a] + log_[b]] : 0; }
    int n_, k_, order_;
    std::vector<int> exp_, log_, gen_;
};

const ReedSolomon& rs36();    // (36,20,17) over GF(64): P25 header
const ReedSolomon& rs24_12(); // (24,12,13): P25 link control
const ReedSolomon& rs24_16(); // (24,16,9): P25 encryption sync
const ReedSolomon& rs12();    // (12,9,4) over GF(256): DMR full link control

// The P25 trellis code, rate 1/2: 48 data dibits + a flushing 0 -> 98
// dibits, interleaved.
const int kTrellisDibits = 98;
Bits trellisEncode(const Bits& data96);
// 98 soft symbols (levels -3..3) -> 96 bits (Viterbi).
Bits trellisDecode(const float* soft98);

// Dibits <-> levels of four-level FSK: 01 = 3, 00 = 1, 10 = -1, 11 = -3.
int levelOf(unsigned dibit);
unsigned dibitOf(float level);

// ---- Four-level FSK receiver ----------------------------------------------------

// IQ at kFourLevelRate -> the frequency of the carrier, in units of the
// inner deviation, filtered to the symbols; sync words found by their
// normalised correlation, which also gives the carrier's offset (the mean),
// the deviation and the symbol clock's phase.
const double kFourLevelRate = 48000;
const double kFourLevelBaud = 4800;
const int kSyncSymbols = 24;

class FourLevelRx {
public:
    enum Pulse { IntegrateSymbol, RootRaisedCosine };   // P25, DMR
    struct Hit {
        Hit() : sync(0), position(0), level(1), offset(0), correlation(0) {}
        int sync;            // index into the sync words
        double position;     // the sample at the middle of the last sync symbol
        double level;        // the received deviation, 1 = nominal
        double offset;       // the carrier, in inner deviations
        double correlation;
    };

    FourLevelRx(Pulse pulse, double inner_hz, const std::vector<std::uint64_t>& sync48);
    void reset();
    void push(const std::complex<float>* iq, std::size_t n);

    // Samples ready are [begin, end).
    long long begin() const { return base_; }
    long long end() const { return base_ + static_cast<long long>(y_.size()); }
    void discard(long long before);

    // The first sync found at or after `from` with its correlation at least
    // `min_corr`.
    bool find(long long from, double min_corr, Hit& hit) const;
    // The best sync within +-window samples of a position.
    bool near(double position, int window, double min_corr, Hit& hit) const;
    // `count` symbols, the first at `position`: levels normalised with the
    // hit's level and offset, both then fitted to the decisions (h is
    // updated).  False when the samples are not there.
    bool symbols(double position, int count, Hit& h, std::vector<float>& out) const;

    // The carrier followed (Hz): moves the channel filter there and narrows
    // it; unfollow() goes back to the wide one at 0 Hz.
    void follow(double offset_hz);
    void unfollow();
    double innerHz() const { return inner_hz_; }
    // Signal to noise in the channel filter, over samples [from, to)
    // (a constant envelope assumed), dB.
    double snrDb(long long from, long long to) const;

private:
    double at(double position) const;
    double correlate(long long last, int sync, double* mean, double* level) const;
    double inner_hz_;
    bool whole_turns_;       // y is a phase change: whole turns mean nothing
    std::vector<std::vector<float> > syncs_;
    std::vector<float> wide_, narrow_, pulse_;
    bool following_;
    double nco_hz_, phase_;
    std::vector<std::complex<float> > line_;   // the channel filter's delay line, twice
    std::vector<float> nco_line_, pulse_line_;
    std::size_t line_at_, nco_at_, pulse_at_;
    std::complex<float> last_;
    long long base_;
    std::vector<float> y_, power_;
};

// ---- pi/4-DQPSK receiver ----------------------------------------------------------

const double kPi4Rate = 72000;
const double kPi4Baud = 18000;
const int kPi4Sps = 4;

// Keeps the IQ; a burst is cut out, its carrier turned out, filtered (root
// raised cosine 0.35), its symbol clock found, all at once.
class Pi4Rx {
public:
    struct Hit {
        Hit() : position(0), offsetHz(0), correlation(0) {}
        double position;     // the sample at the middle of the last training symbol
        double offsetHz;
        double correlation;
    };
    struct Burst {
        Burst() : position(0), offsetHz(0), snrDb(0) {}
        double position;     // the middle of the first symbol, corrected
        double offsetHz;     // corrected
        double snrDb;        // in the symbol rate's bandwidth
        std::vector<std::complex<float> > points;   // phase changes, radius about 1
        std::vector<float> soft;                    // 2 per symbol, > 0 = a 0 bit
    };

    explicit Pi4Rx(const Bits& training);
    void reset();
    void push(const std::complex<float>* iq, std::size_t n);
    long long begin() const { return base_; }
    long long end() const { return base_ + static_cast<long long>(x_.size()); }
    void discard(long long before);
    // The first place at or after `from` that looks like the training
    // sequence; `from` advances past what was searched.
    bool find(long long& from, double min_corr, Hit& hit) const;
    bool burst(double position, double offset_hz, int symbols, Burst& b) const;
    static int margin();     // samples needed on both sides of a burst

private:
    std::vector<std::complex<float> > reference_;
    std::vector<float> filter_;
    long long base_;
    std::vector<std::complex<float> > x_, z_;   // z: filtered at 0 Hz offset, for find()
};

// Shared by the decoders' status(): "needs 48000 S/s, got 44100 S/s".
std::string rateNeeded(double need, double got);
// 0..1 from a bit error rate (0.1 and worse = 0).
double qualityOf(double bit_error_rate);

}  // namespace lmr
}  // namespace dec

#endif
