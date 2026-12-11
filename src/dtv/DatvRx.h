// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/DatvRx.h
//  Layer:  Library libtuiradio-dtv (public header)
//
//  What this file does
//  -------------------
//  The DATV receiver: complex baseband in (any sample rate), MPEG-TS packets
//  out, from DVB-S (EN 300 421) or DVB-S2 (EN 302 307-1, CCM, one transport
//  stream), whichever is on the air.
//
//    find      the signal in the spectrum (an averaged FFT): its centre (the
//              carrier offset, however large) and its -3 dB width (the
//              symbol rate, snapped to the amateur ladder 25k ... 2M; or
//              the rate set);
//    shape     mix it to zero, decimate to 4-8 samples a symbol, then a
//              polyphase matched (RRC) filter that also interpolates, at the
//              times a Gardner loop picks (sample-clock and rate errors
//              followed), and an AGC: one complex number a symbol;
//    detect    both standards on the same symbols, first to lock wins:
//              DVB-S2: the PL header's SOF and PLS code by differential
//              correlation (blind to the frequency), then coherently (the
//              PLS decoded); locked when the next header is where the first
//              one's frame length puts it;
//              DVB-S: the frequency from the fourth power's spectrum, a
//              decision-directed PLL, then a Viterbi on every code rate,
//              puncturing phase and QPSK ambiguity (90 degrees, I / Q
//              swap): the one with fewest channel errors whose output has
//              sync bytes every 204 bytes;
//    decode    DVB-S2: each frame between two headers: descrambled, the
//              carrier tracked (header, pilots, decisions), demapped (max-
//              log LLRs), de-interleaved, LDPC + BCH (on worker threads),
//              BB descrambled, BBHEADER, packets back (sync bytes restored,
//              each CRC-8 checked, deleted nulls put back);
//              DVB-S: Viterbi, the deinterleaver, Reed-Solomon, energy
//              dispersal undone (a packet RS cannot fix goes out with its
//              transport_error_indicator set).
//
//  The symbol rate tried in turn when auto: the one nearest the measured
//  width, then its ladder neighbours; a rate that locks is kept.  Losing the
//  lock goes back to the same rate first, then to the spectrum.
//
//  Thread-safety: process / takeTs / flush / reset / restart and the setters
//  from one thread; status, constellation and takeLog from any.
// ============================================================================
#ifndef TUIRADIO_DTV_DATVRX_H
#define TUIRADIO_DTV_DATVRX_H

#include "Datv.h"

#include <memory>
#include <string>
#include <vector>

namespace dtv {
namespace datv {

struct DatvStatus {
    enum State { Searching = 0, Locked };
    int state = Searching;
    Standard standard = Standard::Auto;  // what is locked (Auto: nothing)
    double symbolRate = 0;      // the nominal rate in use (S/s)
    double symbolRateMeasured = 0;  // with the timing loop's correction
    std::string codeRate;       // DVB-S "3/4"; DVB-S2 "8PSK 2/3"
    int modcod = -1;            // DVB-S2
    bool shortFrame = false;    // DVB-S2
    bool pilots = false;        // DVB-S2
    double rollOff = 0;         // DVB-S2 from the BBHEADER (0: not known); DVB-S 0.35
    bool spectrumInverted = false;
    double cfoHz = 0;           // carrier offset
    float mer = 0;              // dB
    float ber = -1;             // DVB-S: channel bit errors seen by the Viterbi (before it)
    float ldpcIterations = 0;   // DVB-S2: average, last frames
    long frames = 0, dummyFrames = 0;  // DVB-S2 PL frames
    long fecOk = 0, fecBad = 0;        // S2: LDPC + BCH blocks; S: RS packets
    long packets = 0, tsErrors = 0;    // S2: bad CRC-8s; S: RS failures
    std::string why;            // why nothing decodes (when nothing does)
};

class DatvRx {
public:
    DatvRx();
    ~DatvRx();
    // Forgets everything (signal, rates, counters).
    void reset();
    // The input's sample rate (S/s).  Any rate above about 2.2 symbol rates
    // works; preferredSampleRate() is the one that costs least.
    void setSampleRate(double hz);
    // 0: find it (the ladder); else that rate only (skips the search).
    void setSymbolRate(double symbolsPerSecond);
    // The search's ceiling (0: the whole ladder): rates above it are never
    // tried, and a region in the spectrum wider than it can be (the
    // receiver's own band edges, a broadband carrier) is not a DATV signal.
    // The program sets what its channel holds.
    void setMaxSymbolRate(double symbolsPerSecond);
    void setStandard(Standard s);  // Auto (default), DvbS or DvbS2 only
    void setGoldCode(int n);       // DVB-S2 PL scrambling (default 0)
    // FEC workers (threads) for the LDPC; 0 / 1: inline.  With workers a
    // frame's packets come out a frame or two later (flush() waits).
    void setWorkers(int n);
    void setFecIterations(int n);  // LDPC's most per block (default 30)
    // The samples before the next process() do not follow the last ones:
    // relocks on the next frame, the rates and offset kept.
    void restart();

    void process(const Cf* x, std::size_t n);
    void takeTs(std::vector<std::uint8_t>& out);  // whole 188-byte packets
    void flush();  // finishes the frames the workers are decoding
    void takeLog(std::vector<std::string>& lines);
    DatvStatus status() const;
    // The last symbols, carrier corrected (unit mean energy), for a plot.
    void constellation(std::vector<Cf>& pts) const;

    // The input rate that suits a symbol rate (4 samples a symbol: no
    // decimation, the matched filter short).  Rates up to 8 samples a symbol
    // are used as they are; above, decimated by a whole factor first.
    static double preferredSampleRate(double symbolRate);

private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

}  // namespace datv
}  // namespace dtv

#endif
