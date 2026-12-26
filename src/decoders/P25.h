// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/P25.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  APCO Project 25 phase 1 (TIA-102.BAAA / AABB / AABF) signalling monitor
//  (Kind::P25): voice channels and trunking control channels.
//
//      #include "decoders/P25.h"
//      dec::P25Decoder p;
//      p.processIq(iq, n, 48000, channelHz, dialHz);   // centred, 48 kS/s
//      std::shared_ptr<const dec::lmr::View> v = p.view();
//      std::string lines; p.takeText(lines);
//
//  Open signalling only: nothing is decrypted, no key is handled (the
//  message indicator is dropped), and the voice (IMBE) is not decoded.
//  Encrypted calls are shown as such, with the algorithm's name and the key's
//  number as sent.
//
//  Tuning
//  ------
//  Complex IQ at exactly 48000 S/s with the 12.5 kHz channel centred,
//  +-2 kHz.  Any other rate decodes nothing (status().info says so).
//
//  How it works
//  ------------
//  lmr::FourLevelRx finds the 48-bit frame sync; the network identifier
//  after it (NAC and data unit, BCH(63,16)) tells what follows:
//    HDU     header: talkgroup, algorithm, key number (Golay, RS(36,20))
//    LDU1    link control: talkgroup, source, emergency (Hamming, RS(24,12))
//    LDU2    encryption sync: algorithm, key number (Hamming, RS(24,16))
//    TDULC   terminator with link control (Golay, RS(24,12))
//    TSDU    up to 3 trunking blocks (trellis, CRC-16): group and unit voice
//            grants, network and RFSS status, identifier updates (for the
//            channels' frequencies), emergency alarm
//    TDU     the end; PDU (data) is only counted.
//  Channel numbers become frequencies once their identifier was heard.
//
//  Opcode 0x27 is an emergency alarm when a radio sends it and a denial
//  when the network does.  The status symbols tell which: only a base station
//  marks its inbound channel busy or idle.
//
//  How it fits in
//  --------------
//  Implements dec::Decoder; wantsIq() is true.  LandMobile.h has the View.
//  LandMobileEncoders.h transmits (tests).  Standard library only.
//
//  Contributing
//  ------------
//  A CQPSK (simulcast) transmission's first unit may be lost below about
//  20 dB: until a carrier is followed, noise can slip the phase by a turn.
//  Not covered: phase 2 (TDMA), multi-block trunking messages, manufacturer
//  messages, data packets.  Run tests/test_landmobile.cpp.
// ============================================================================
#ifndef TUIRADIO_DECODERS_P25_H
#define TUIRADIO_DECODERS_P25_H

#include <complex>
#include <cstddef>
#include <memory>
#include <string>

#include "Decoder.h"
#include "LandMobile.h"

namespace dec {

struct P25Counters {
    P25Counters() : networkIds(0), headers(0), linkControls(0), encryptionSyncs(0), trunkingBlocks(0), terminators(0), packets(0) {}
    unsigned networkIds;       // NIDs read
    unsigned headers;          // HDU
    unsigned linkControls;     // LDU1, TDULC
    unsigned encryptionSyncs;  // LDU2
    unsigned trunkingBlocks;   // TSBK, CRC right
    unsigned terminators;      // TDU, TDULC
    unsigned packets;          // PDU (not read)
};

class P25Decoder : public Decoder {
public:
    P25Decoder();
    ~P25Decoder();

    Kind kind() const { return Kind::P25; }
    void reset();
    void process(const float* audio, std::size_t n, double rate);  // ignored: IQ only
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const { return 0; }
    bool wantsIq() const { return true; }
    void processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz);
    void setTimestamp(double unixSeconds);

    std::shared_ptr<const lmr::View> view() const;
    P25Counters counters() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    P25Decoder(const P25Decoder&);
    P25Decoder& operator=(const P25Decoder&);
};

namespace p25 {

const std::uint64_t kFrameSync = 0x5575F5FF77FFULL;
enum DataUnit { kHdu = 0x0, kTdu = 0x3, kLdu1 = 0x5, kTsdu = 0x7, kLdu2 = 0xA, kPdu = 0xC, kTdulc = 0xF };
const int kStatusEvery = 36;        // every 36th dibit is a status symbol
const int kSyncDibits = 24, kNidDibits = 32;
const unsigned kClearAlgorithm = 0x80;
// Where the link control's 6 pieces of 40 bits start in an LDU (bits, the
// status symbols removed, from the frame sync).
const int kLduPieces = 6, kLduPieceBits = 40;
extern const int kLduPieceAt[kLduPieces];
const int kLduBits = 1680;
// The algorithm's name, "algorithm 0x.." when not known.
std::string algorithmName(unsigned id);
// The CRC a trunking block ends with, over its first 80 bits.
unsigned blockCrc(const lmr::Bits& block);

}  // namespace p25
}  // namespace dec

#endif
