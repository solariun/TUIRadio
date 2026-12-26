// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Tetra.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  TETRA (ETSI EN 300 392-2) downlink signalling monitor (Kind::Tetra), for
//  situational awareness: which network and cell a carrier belongs to, which
//  slots carry calls, and, where the network sends it in the clear, which
//  group is active, who talks, and whether the call has emergency priority.
//
//      #include "decoders/Tetra.h"
//      dec::TetraDecoder t;
//      t.processIq(iq, n, 72000, channelHz, dialHz);   // centred, 72 kS/s
//      std::shared_ptr<const dec::lmr::View> v = t.view();
//      std::string lines; t.takeText(lines);
//
//  Open signalling only: nothing is decrypted, no key is handled, and the
//  voice (ACELP) is not decoded.  On a network with air interface
//  encryption the cell's identity, the slots in
//  use and the counts below are all there is to see; calls are "encrypted".
//
//  Tuning
//  ------
//  Complex IQ at exactly 72000 S/s (4 samples a symbol) with the 25 kHz
//  channel centred, +-2 kHz.  Any other rate decodes nothing (status().info
//  says so).  Networks may sit 12.5 kHz off the 25 kHz raster.
//
//  How it works
//  ------------
//  Unlocked, the synchronisation training sequence is looked for; the burst
//  around it gives the BSCH (its scrambling is fixed): network, colour code
//  and place in the frame structure.  From there every 1020 samples a slot
//  is cut out and demodulated on its own (lmr::Pi4Rx::burst), its training
//  sequence tells the kind of burst, and its blocks are descrambled with the
//  network's code, deinterleaved, Viterbi-decoded and kept only when their
//  CRC is right.  The network is announced once a second block, scrambled
//  with its own code, passes too.
//
//  Read: SYNC; SYSINFO; ACCESS-ASSIGN (slot use); MAC-RESOURCE headers
//  (address type, encryption mode, channel allocation) and in them, in the
//  clear only, D-SETUP, D-TX-GRANTED, D-TX-CEASED, D-RELEASE.  Not read:
//  fragmented messages past their first part, short data, uplink, direct
//  mode, TETRA Release 2 (QAM) carriers.
//
//  How it fits in
//  --------------
//  Implements dec::Decoder; wantsIq() is true.  LandMobile.h has the View.
//  LandMobileEncoders.h transmits (tests).  Standard library only.
//
//  Contributing
//  ------------
//  Run tests/test_landmobile.cpp.
// ============================================================================
#ifndef TUIRADIO_DECODERS_TETRA_H
#define TUIRADIO_DECODERS_TETRA_H

#include <complex>
#include <cstddef>
#include <memory>
#include <string>

#include "Decoder.h"
#include "LandMobile.h"

namespace dec {

// What was counted since reset().
struct TetraCounters {
    TetraCounters() : sync(0), sysinfo(0), signalling(0), assignments(0), resources(0) {
        for (int i = 0; i < 8; ++i) addressType[i] = 0;
        for (int i = 0; i < 4; ++i) encryptionMode[i] = 0;
    }
    unsigned sync, sysinfo;    // BSCH, BNCH read
    unsigned signalling;       // other signalling blocks with their CRC right
    unsigned assignments;      // ACCESS-ASSIGN read
    unsigned resources;        // MAC-RESOURCE PDUs (null PDUs not counted)
    // Their address type (0 null, 1 SSI, 2 event label, 3 USSI, 4 SMI,
    // 5 SSI + event label, 6 SSI + usage marker, 7 SMI + event label) and
    // encryption mode (0 clear, 1-3 air interface encrypted).
    unsigned addressType[8];
    unsigned encryptionMode[4];
};

class TetraDecoder : public Decoder {
public:
    TetraDecoder();
    ~TetraDecoder();

    Kind kind() const { return Kind::Tetra; }
    void reset();
    void process(const float* audio, std::size_t n, double rate);  // ignored: IQ only
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const { return 0; }
    bool wantsIq() const { return true; }
    void processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz);
    void setTimestamp(double unixSeconds);

    std::shared_ptr<const lmr::View> view() const;
    TetraCounters counters() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    TetraDecoder(const TetraDecoder&);
    TetraDecoder& operator=(const TetraDecoder&);
};

// The channel coding, shared with the transmitter in LandMobileEncoders.h.
namespace tetra {

const int kSlotBits = 510;
const int kSlotSymbols = 255;
// Where the parts of a downlink burst start (bits).
const int kSyncBlockAt = 94, kSyncBlockBits = 120;
const int kSyncTrainingAt = 214, kSyncAssignAt = 252;
const int kBlock1At = 14, kBlock2At = 282, kBlockBits = 216;
const int kAssign1At = 230, kAssign1Bits = 14, kNormalTrainingAt = 244, kAssign2At = 266, kAssign2Bits = 16;
const int kAssignBits = 30;

const lmr::Bits& syncTraining();      // 38 bits
const lmr::Bits& normalTraining1();   // 22 bits: one block (SCH/F or traffic)
const lmr::Bits& normalTraining2();   // 22 bits: two half blocks
const lmr::Bits& normalTraining3();   // 22 bits: across the slot's ends

// A signalling block: information bits, coded bits, the interleaver's step.
struct Channel {
    int info, coded, step;
};
const Channel kSyncChannel = {60, 120, 11};      // BSCH
const Channel kHalfChannel = {124, 216, 101};    // SCH/HD, BNCH, STCH
const Channel kFullChannel = {268, 432, 103};    // SCH/F

// The extended colour code's 30 bits; 0 for the BSCH.
unsigned colourCode(unsigned mcc, unsigned mnc, unsigned colour);
// The scrambling sequence of a block's first n bits.
lmr::Bits scrambling(unsigned colour_code, int n);
lmr::Bits encodeBlock(const lmr::Bits& info, const Channel& ch, unsigned colour_code);
// soft: > 0 = a 0 bit.  False when the CRC is wrong.  errors: coded bits
// the decoder disagrees with.
bool decodeBlock(const std::vector<float>& soft, const Channel& ch, unsigned colour_code, lmr::Bits& info, int& errors);

}  // namespace tetra
}  // namespace dec

#endif
