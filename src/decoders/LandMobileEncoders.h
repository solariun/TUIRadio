// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/LandMobileEncoders.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  Transmitters for the TETRA, P25 and DMR decoders' tests: the bits of whole
//  frames, and their IQ at the decoders' rates.
//
//      std::vector<unsigned char> bits = dec::lmr::p25Ldu1(0x293, lc);
//      std::vector<std::complex<float> > iq =
//          dec::lmr::modulateFourLevel(bits, dec::lmr::kC4fm, 700, 50);
//
//  Voice frames carry an arbitrary bit pattern, not speech.  Encrypted calls
//  only carry the signalling that says so.
//
//  How it fits in
//  --------------
//  Used by tests/test_landmobile.cpp.  Standard library only.
// ============================================================================
#ifndef TUIRADIO_DECODERS_LANDMOBILEENCODERS_H
#define TUIRADIO_DECODERS_LANDMOBILEENCODERS_H

#include <complex>
#include <cstdint>
#include <string>
#include <vector>

#include "LandMobile.h"

namespace dec {
namespace lmr {

// ---- Modulators ----------------------------------------------------------------
// offset_hz: the carrier beside 0 Hz; clock_ppm: the symbol clock's error.
// Amplitude 1.  Four symbols of carrier come before the first and after the last.

enum FourLevelKind {
    kC4fm,    // P25: raised cosine 0.2 with the receiver's integration undone
    kCqpsk,   // P25: the same symbols as pi/4 phase changes, raised cosine 0.2
    kDmrFsk   // DMR: root raised cosine 0.2
};
std::vector<std::complex<float> > modulateFourLevel(const Bits& bits, FourLevelKind kind, double offset_hz, double clock_ppm);
std::vector<std::complex<float> > modulatePi4(const Bits& bits, double offset_hz, double clock_ppm);

// `bytes` as bits, most significant first.
Bits bitsOf(const std::vector<unsigned char>& bytes);

// ---- P25 -------------------------------------------------------------------------
// Each returns the unit's bits with sync, NID and status symbols, filled up
// to its standard length.  status: the status symbols' value (1 = inbound
// channel busy, sent by base stations; 2 = sent by radios).

Bits p25Nid(unsigned nac, unsigned duid);   // 64 bits
Bits p25Header(unsigned nac, unsigned algorithm, unsigned key, unsigned group);
Bits p25Ldu1(unsigned nac, const Bits& link_control72);
Bits p25Ldu2(unsigned nac, unsigned algorithm, unsigned key);
Bits p25Terminator(unsigned nac);
Bits p25TerminatorLink(unsigned nac, const Bits& link_control72);
// Up to 3 trunking blocks of 80 bits; the last-block flag and CRC are set here.
Bits p25Trunking(unsigned nac, const std::vector<Bits>& blocks80, unsigned status);
Bits p25GroupLink(unsigned options, unsigned group, unsigned source);   // 72 bits
Bits p25UnitLink(unsigned options, unsigned to, unsigned from);

// ---- DMR -------------------------------------------------------------------------
// A burst is 264 bits.

Bits dmrLink(unsigned op, unsigned options, unsigned to, unsigned from);   // 72 bits
Bits dmrDataBurst(int sync, unsigned colour, unsigned type, const Bits& block96);
Bits dmrLinkBurst(int sync, unsigned colour, bool terminator, const Bits& link72);
Bits dmrControlBurst(int sync, unsigned colour, const Bits& block80);
Bits dmrIdleBurst(int sync, unsigned colour);
// The six bursts of a voice superframe, the link control embedded.
std::vector<Bits> dmrSuperframe(int sync, unsigned colour, bool privacy, const Bits& link72);
// A repeater's channel: the bursts of slots 1 and 2 in turn, each with its
// CACH before it; the shorter list is filled up with idle bursts.
Bits dmrRepeater(const std::vector<Bits>& slot1, const std::vector<Bits>& slot2, unsigned colour);

// ---- TETRA -----------------------------------------------------------------------

struct TetraCell {
    TetraCell() : mcc(901), mnc(9999), colour(1), carrier(1), band(4), offset(0), location(1), encrypted(false) {}
    unsigned mcc, mnc, colour;
    unsigned carrier, band, offset;   // the main carrier, as SYSINFO has it
    unsigned location;
    bool encrypted;                   // the cell offers air interface encryption
};

Bits tetraSync(const TetraCell& cell, int slot, int frame, int multiframe);   // 60 bits
Bits tetraSysinfo(const TetraCell& cell);                                     // 124 bits
// A MAC-RESOURCE PDU: an SSI, its encryption mode, a message; `marker` > 0
// gives a usage marker with the address.
Bits tetraResource(unsigned ssi, unsigned encryption_mode, unsigned marker, const Bits& message);
// CMCE messages in a BL-UDATA.
Bits tetraSetup(unsigned call, unsigned priority, bool encrypted, unsigned source);
Bits tetraGranted(unsigned call, bool encrypted, unsigned source);
Bits tetraRelease(unsigned call);
// ACCESS-ASSIGN's 14 bits: the downlink usage marker (0 = unallocated, 4.. = traffic).
unsigned tetraAssign(unsigned marker);

// 510 bits each.  info: 124 bits (filled up); whole: 268 bits.
Bits tetraSyncBurst(const TetraCell& cell, const Bits& sync, unsigned assign, const Bits& half);
Bits tetraHalvesBurst(const TetraCell& cell, unsigned assign, const Bits& first, const Bits& second);
Bits tetraWholeBurst(const TetraCell& cell, unsigned assign, const Bits& whole);
// A slot of speech (an arbitrary pattern).
Bits tetraTrafficBurst(const TetraCell& cell, unsigned assign);

}  // namespace lmr
}  // namespace dec

#endif
