// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/GsmRx.h
//  Layer:  Library libtuiradio-decoders (internal; Gsm.h is the decoder)
//
//  What this file does
//  -------------------
//  The receiver of GSM broadcast channels: from a block of IQ to the cells
//  in it, each with its colour code, frame number and System Information.
//
//      dec::gsm::Receiver rx;
//      std::vector<dec::gsm::Cell> cells = rx.search(iq, n, rate, centreHz);
//
//  How it works
//  ------------
//  1. A bank of FFT filters takes every 200 kHz channel to two samples a
//     symbol (270.833 kBd GMSK).
//  2. The frequency correction burst is a pure tone 67.7 kHz above the
//     carrier for 0.55 ms: it gives the offset and the time.
//  3. One frame later comes the synchronisation burst.  Its 64 known symbols
//     give the radio channel (five taps, half a symbol apart); an equaliser
//     (max-log MAP, 16 states) gives soft bits, a Viterbi decoder the 25
//     bits, a 10-bit parity says whether they are right.
//  4. The frame number says where the broadcast blocks are: four bursts in
//     frames 2 to 5 of each 51, together 184 bits with a 40-bit check.
//
//  What it does not read, on purpose (spec D79): frames 6 and on of the
//  51 (paging, access grants: they name telephones), other time slots,
//  anything ciphered.
//
//  Contributing
//  ------------
//  From 3GPP TS 45.002 (bursts, multiframe), 45.003 (coding), 45.004 (GMSK)
//  and 44.018 (messages).  Everything in the block is an unknown
//  transmitter's: no index comes from received bits without a bound.
// ============================================================================
#ifndef TUIRADIO_DECODERS_GSMRX_H
#define TUIRADIO_DECODERS_GSMRX_H

#include <array>
#include <atomic>
#include <complex>
#include <cstddef>
#include <string>
#include <vector>

#include "../dsp/Fft.h"

namespace dec {
namespace gsm {

typedef std::complex<float> Cf;

const double kSymbolRate = 13e6 / 48;
const double kRasterHz = 200e3;
const double kUsable = 0.86;         // of the sample rate: the rest is the filters'
const int kFrameSymbols = 1250;      // 8 slots of 156.25
const int kBurstBits = 148;
const unsigned kFrames = 26 * 51 * 2048;  // the frame number starts again
const int kMessageBytes = 23;
typedef std::array<unsigned char, 23> Message;

// The coding, shared with the encoders of the tests.
extern const unsigned char kSchTraining[64];
extern const char* const kTraining[8];                  // of normal bursts, 26 bits as text
void convolve(const std::vector<unsigned char>& bits, std::vector<unsigned char>& coded);  // with its 4 tail bits
std::vector<unsigned char> parity10(const unsigned char* bits, int n);  // synchronisation burst
std::vector<unsigned char> parity40(const unsigned char* bits, int n);  // broadcast blocks
int interleaved(int k);                                 // coded bit k of 456: burst * 114 + place

// ARFCN of a downlink carrier, -1: none.  (1900 MHz shares the numbers of 1800.)
int channelNumber(double hz);

struct Info {  // System Information type 3 or 4
    Info() : area(-1), cell(-1), barred(false), minLevelDbm(0) {}
    std::string mcc, mnc;
    int area;          // location area code
    int cell;          // cell identity, -1: not said (type 4)
    bool barred;
    int minLevelDbm;   // to use the cell
};
// "SI3", "SI2quater" ...; "" = not System Information.
const char* messageName(const Message& m);
bool parseInfo(const Message& m, Info& out);

struct Cell {
    Cell() : hz(0), channel(-1), ncc(0), bcc(0), frame(0), offsetHz(0), snrDb(0), syncs(0), blocks(0), blocksBad(0), haveInfo(false) {}
    double hz;             // the carrier, on the raster
    int channel;           // ARFCN
    int ncc, bcc;          // the colour code (BSIC)
    unsigned frame;        // of its first synchronisation burst read
    double offsetHz;       // heard so much higher
    double snrDb;          // in the channel
    int syncs;             // synchronisation bursts read
    int blocks, blocksBad; // broadcast blocks
    bool haveInfo;
    Info info;
    std::vector<Message> messages;  // each different one, in order
    std::vector<Cf> points;         // a burst's symbols, turned back to two places
};

class Receiver {
public:
    Receiver();
    // rate: 16, 8 or 4 times kSymbolRate (else nothing is found).
    static bool rateOk(double rate);
    std::vector<Cell> search(const Cf* x, std::size_t n, double rate, double centerHz);
    // Set from another thread: search() ends early with what it has.
    void setCancel(const std::atomic<bool>* cancel) { cancel_ = cancel; }

private:
    struct Channel {
        double offsetHz;             // of its middle from the block's centre
        std::vector<Cf> samples;     // two a symbol; the first is the block's first
    };
    struct Tone { std::size_t at; double score, hz; };
    struct Burst {
        std::vector<float> soft;     // 148, > 0: a 0 bit
        double position, snrDb;
        std::vector<Cf> points;
    };
    void split(const Cf* x, std::size_t n, double rate, double pass, double stop, std::vector<Channel>& channels);
    void tones(const std::vector<Cf>& x, std::vector<Tone>& out);
    bool refine(const std::vector<Cf>& x, Tone& tone) const;
    // The burst whose first bit is near sample `at`, `reach` samples each way.
    bool burst(const std::vector<Cf>& x, double at, int reach, const signed char* known, int from, int count, Burst& out) const;
    bool sync(const std::vector<Cf>& x, double at, int reach, Burst& b, int& ncc, int& bcc, unsigned& frame) const;
    bool cancelled() const { return cancel_ && *cancel_; }
    bool read(const std::vector<Cf>& x, double at, double framesamples, Cell& cell);

    const std::atomic<bool>* cancel_;
    dsp::detail::Fft wide_, narrow_, look_;
    std::vector<float> window_;
    std::vector<signed char> syncKnown_, normalKnown_[8];
};

}  // namespace gsm
}  // namespace dec

#endif
