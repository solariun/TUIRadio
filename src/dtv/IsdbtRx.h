// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/IsdbtRx.h
//  Layer:  Library libtuiradio-dtv (public header)
//
//  What this file does
//  -------------------
//  The ISDB-T one-seg receiver: complex baseband at 512/63/8 MS/s
//  (1.015873 MS/s, the channel's centre at 0 Hz) in, 188-byte transport
//  stream packets out.
//
//    1. Acquisition: the guard interval's correlation over 0.26 s finds the
//       mode (1, 2, 3), the guard (1/4 .. 1/32), the symbol timing and the
//       frequency offset within half a carrier.
//    2. The whole-carrier offset (+-290 kHz in mode 3) from the TMCC and AC
//       carriers (DBPSK: the product of two symbols is real).
//    3. The scattered pilots' phase (which of the 4 positions).
//    4. Tracking, per symbol: the channel from the scattered pilots (held
//       over 4 symbols, their drift removed, then interpolated across), the
//       residual frequency (pilot phase per symbol), the timing (the
//       channel's phase slope; the window moves a sample when it drifts, so
//       sample-clock offsets are followed).
//    5. TMCC: one DBPSK bit per symbol from its carriers; the frame from the
//       sync word, the layer's modulation, code rate and interleave from the
//       parity-checked word.
//    6. Data: carrier de-randomisation, time de-interleaving, soft
//       demapping weighted by the channel, bit de-interleaving.
//    7. Transport stream: the puncturing phase and the byte alignment found
//       from the sync bytes in the Viterbi's output; byte de-interleaving;
//       the energy-dispersal phase found by Reed-Solomon; RS(204,188).
//
//  Steps 2, 3 and 7 search rather than assume the delays of the chain, so
//  the receiver does not depend on how a transmitter aligns its frames.
// ============================================================================
#ifndef TUIRADIO_DTV_ISDBTRX_H
#define TUIRADIO_DTV_ISDBTRX_H

#include "Isdbt.h"

#include <deque>
#include <functional>
#include <memory>
#include <vector>

namespace dsp {
namespace detail {
class Fft;
}
}  // namespace dsp

namespace dtv {
namespace isdbt {

struct RxStatus {
    enum Stage { Searching = 0, FrequencySearch, PilotSearch, Tracking };
    Stage stage = Searching;
    int mode = 0, guard = 0;   // guard: 4, 8, 16, 32 (1/guard)
    double frequencyHz = 0;    // the offset found and followed
    long long symbols = 0;     // OFDM symbols demodulated
    bool tmccLocked = false;
    Tmcc tmcc;
    double merDb = 0;          // of the data carriers, after equalisation
    bool tsLocked = false;     // sync bytes and RS phase found
    double berBeforeViterbi = 0;
    unsigned long long packetsOk = 0, packetsBad = 0, rsBytesCorrected = 0;
    int timingShifts = 0;      // whole-sample window moves (clock drift)
};

class TsRecovery;

class IsdbtRx {
public:
    IsdbtRx();
    ~IsdbtRx();
    void reset();
    void process(const cf* x, std::size_t n);
    // Each recovered packet (188 bytes; a packet RS could not correct has
    // its transport_error_indicator set).
    void setPacketHandler(const std::function<void(const unsigned char*)>& h);
    RxStatus status() const;
    // The last symbol's equalised data carriers (for a constellation plot).
    const std::vector<cf>& constellation() const { return constellation_; }

private:
    enum Stage { Acquire, IntFreq, SpPhase, Track };
    void acquire();
    void startMode(int mode, int guard);
    void runSymbols();
    void symbol();
    void track();
    void tmccBit(int bit);
    void configureData();
    int bin(int k) const { return ((k - Ns_ / 2 + q_) % N_ + N_) % N_; }

    Stage stage_;
    std::vector<cf> acq_;
    int mode_, guard_, N_, Ns_, Nd_, ng_, T_, backoff_;
    double ncoFreq_, ncoPhase_;  // rad / sample
    std::vector<cf> buf_;        // mixed samples
    std::size_t pos_;            // the next symbol's start (its guard) in buf_
    std::unique_ptr<dsp::detail::Fft> fft_;
    std::vector<cf> Y_, prevY_, Yk_;
    // Integer frequency search.
    std::vector<double> intMetric_;
    int intCount_, q_;
    // Pilot phase search.
    double spAcc_[4];
    int spCount_;
    // Tracking.
    long long symCount_, symIdx_;
    std::vector<cf> Hsp_, H_;
    std::vector<long long> Htag_;
    double rate_;  // pilot phase drift, rad per symbol
    bool rateValid_;
    double delay_, meanH2_;
    int trackSymbols_, lastShift_;
    // TMCC.
    std::vector<cf> tmccPrev_;
    std::deque<unsigned char> tmccBits_;
    int frameSym_, badFrames_;
    bool tmccOk_;
    Tmcc tmcc_;
    // Data.
    bool dataReady_;
    Layer layer_;
    std::vector<std::deque<std::pair<cf, float> > > timeDeint_;
    std::vector<std::deque<float> > bitLanes_;
    std::vector<cf> slots_, constellation_;
    std::vector<float> soft_;
    double merSig_, merErr_;
    std::unique_ptr<TsRecovery> ts_;
    std::function<void(const unsigned char*)> handler_;
    RxStatus st_;
};

}  // namespace isdbt
}  // namespace dtv

#endif
