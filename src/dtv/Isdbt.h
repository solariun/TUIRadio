// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/Isdbt.h
//  Layer:  Library libtuiradio-dtv (public header)
//
//  What this file does
//  -------------------
//  What the ISDB-T transmitter and receiver share (ARIB STD-B31, ABNT NBR
//  15601): the segment's carriers, the pilots, the TMCC word and its code,
//  the constellations, the interleavers' parameters, and the energy
//  dispersal per frame.
//
//  Phase 1 is one-seg: segment 0, the centre 6/14 MHz (430 kHz) of the
//  channel, received at 512/63/8 MS/s (1.015873 MS/s) where the FFT is 256,
//  512 or 1024 points (modes 1, 2, 3) and each bin is one carrier.
//
//  Carrier numbering: a segment has N = 108 * 2^(mode-1) carriers, local
//  index k = 0 .. N-1, k - N/2 carriers from the channel's centre (segment 0
//  is carriers 6N .. 7N-1 of the whole 13-segment band).
// ============================================================================
#ifndef TUIRADIO_DTV_ISDBT_H
#define TUIRADIO_DTV_ISDBT_H

#include "Fec.h"

#include <complex>
#include <cstdint>
#include <string>
#include <vector>

namespace dtv {
namespace isdbt {

typedef std::complex<float> cf;

// The one-seg sample rate (Hz): 512/63 MHz / 8.
const double kOneSegRate = 512e6 / 63.0 / 8.0;
// The carrier spacing in mode m: 250/63 kHz / 2^(m-1).
inline double carrierSpacing(int mode) { return 250e3 / 63.0 / (1 << (mode - 1)); }
inline int segmentCarriers(int mode) { return 108 << (mode - 1); }
inline int dataCarriers(int mode) { return 96 << (mode - 1); }
inline int oneSegFft(int mode) { return 256 << (mode - 1); }

enum class Modulation { Dqpsk = 0, Qpsk = 1, Qam16 = 2, Qam64 = 3, None = 7 };
const char* modulationName(Modulation m);
int bitsPerSymbol(Modulation m);  // 2, 4, 6 (0 for None)

// The time interleave length I for a TMCC code (0 .. 3) in a mode.
int interleaveLength(int mode, int code);

struct Layer {
    bool used = false;
    Modulation mod = Modulation::None;
    CodeRate rate = CodeRate::R1_2;
    int interleave = 0;  // the TMCC code 0 .. 3 (interleaveLength gives I)
    int segments = 0;
};

struct Tmcc {
    int segmentType = 7;  // 7 = coherent (QPSK / QAM), 0 = differential
    bool partialReception = false;
    bool emergency = false;
    Layer layer[3];  // A, B, C
};

// The 204-bit TMCC word (B0 .. B203) for a frame (odd frames carry the
// inverted sync word).
void tmccEncode(const Tmcc& t, bool oddFrame, unsigned char bits[204]);
// Parses B0 .. B203: false if the sync word or the parity is wrong.
bool tmccDecode(const unsigned char bits[204], Tmcc& t);
// The sync word (B1 .. B16) of an even frame, B1 in the MSB.
const unsigned kTmccSync = 0x35EE;  // 0011 0101 1110 1110
// "A: QPSK 2/3 I=2, 1 seg (one-seg)": I is the time-interleave length when
// the mode is given, else the TMCC code.
std::string describe(const Tmcc& t, int mode = 0);

// The pilot PRBS bit w(k) for each of the 13N+1 carriers (absolute numbering).
const std::vector<unsigned char>& pilotPrbs(int mode);
// The scattered-pilot / reference amplitude (4/3), its sign from w.
inline float pilotValue(unsigned char w) { return w ? -4.0f / 3.0f : 4.0f / 3.0f; }

// Segment 0's carriers by role, local index.
struct SegmentLayout {
    int mode = 3;
    std::vector<int> tmcc, ac;           // TMCC / AC carriers
    std::vector<std::vector<int> > data;  // per symbol (mod 4): the data carriers in order
    std::vector<std::vector<int> > sp;    // per symbol (mod 4): the scattered pilots
    std::vector<unsigned char> w;         // the pilot PRBS bit of each local carrier
};
const SegmentLayout& segment0(int mode);
// The intra-segment randomisation (data carrier c -> data slot perm[c]).
const short* randomPerm(int mode);
const short* tmccCarriers(int mode, int& count);
const short* acCarriers(int mode, int& count);

// The constellation point (unit mean power) of a symbol word (b0 in the MSB).
cf mapSymbol(Modulation m, unsigned word);
// Soft bits (> 0 for a 1) of an equalised symbol, b0 first, scaled by csi.
void demapSoft(Modulation m, cf z, float csi, float* soft);
// The nearest constellation point (for MER).
cf slice(Modulation m, cf z);

// Transport-stream packets per frame in one segment.
int packetsPerFrame(int mode, Modulation m, CodeRate r);
// The energy dispersal of a frame: for each of its packets, the 203 bytes
// XORed into it (after the sync byte).
std::vector<unsigned char> dispersalTable(int packets);

}  // namespace isdbt
}  // namespace dtv

#endif
