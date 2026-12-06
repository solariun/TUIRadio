// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/IsdbtTx.h
//  Layer:  Library libtuiradio-dtv (public header; used by the tests)
//
//  What this file does
//  -------------------
//  An ISDB-T one-seg modulator: transport-stream packets in, the complex
//  baseband of segment 0 out, at 512/63/8 MS/s, so the receiver can be
//  tested end to end without a station:
//
//    RS(204,188) -> energy dispersal (reset every frame's worth of packets)
//    -> byte interleaver (I 12, M 17) -> K = 7 code, punctured -> bit
//    interleaver -> QPSK / 16QAM / 64QAM -> time interleaver (I per mode)
//    -> carrier randomisation -> OFDM: data, scattered pilots, TMCC (DBPSK,
//    with its parity), AC; guard interval.
//
//  `neighbours` also fills the carriers beside segment 0 with random QPSK,
//  as segments 1 and 2 of a full broadcast would (the receiver must not be
//  fooled by them).
// ============================================================================
#ifndef TUIRADIO_DTV_ISDBTTX_H
#define TUIRADIO_DTV_ISDBTTX_H

#include "Isdbt.h"

#include <deque>
#include <vector>

namespace dtv {
namespace isdbt {

struct TxConfig {
    int mode = 3;
    int guard = 8;  // the guard interval is 1/guard of the symbol: 4, 8, 16, 32
    Modulation mod = Modulation::Qpsk;
    CodeRate rate = CodeRate::R2_3;
    int interleave = 2;  // the TMCC code (mode 3: 2 -> I = 2)
    bool neighbours = false;
    unsigned seed = 1;
};

class IsdbtTx {
public:
    explicit IsdbtTx(const TxConfig& c);
    const TxConfig& config() const { return cfg_; }
    int packetsPerFrame() const { return ppf_; }
    int fftSize() const { return fft_; }
    int symbolSamples() const { return fft_ + fft_ / cfg_.guard; }
    // Queues 188-byte packets (null packets are sent when there are none).
    void putPackets(const unsigned char* ts, std::size_t packets);
    std::size_t queued() const { return queue_.size() / 188; }
    // Appends `symbols` OFDM symbols (unit mean power over the segment).
    void modulate(int symbols, std::vector<cf>& iq);

private:
    void nextPacket();
    void needBits(std::size_t n);

    TxConfig cfg_;
    int fft_, N_, Nd_, bits_, ppf_;
    std::deque<unsigned char> queue_;  // the packets waiting
    std::vector<unsigned char> dispersal_;
    ReedSolomon rs_;
    ConvInterleaver byteIl_;
    ConvEncoder enc_;
    std::deque<unsigned char> coded_;  // coded bits waiting
    std::vector<std::deque<unsigned char> > bitLanes_;  // bit interleaver
    std::vector<std::deque<cf> > timeIl_;               // per data carrier
    std::vector<unsigned char> tmccState_, acState_;    // DBPSK state per carrier
    unsigned char tmccWord_[204];
    long long packetCount_;
    int symbolInFrame_;
    long long frame_;
    unsigned rng_;
};

}  // namespace isdbt
}  // namespace dtv

#endif
