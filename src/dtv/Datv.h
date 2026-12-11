// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/Datv.h
//  Layer:  Library libtuiradio-dtv (public header)
//
//  What this file does
//  -------------------
//  What the DATV transmitter (DatvTx) and receiver (DatvRx) share: the
//  model of the two satellite standards radio amateurs use for digital TV.
//
//    DVB-S  (ETSI EN 300 421)    QPSK, the K = 7 convolutional code punctured
//                                to 1/2 ... 7/8, Reed-Solomon (204,188), the
//                                Forney interleaver, energy dispersal; all
//                                the coding is in Fec.h.  Here: the QPSK map.
//    DVB-S2 (ETSI EN 302 307-1)  the 28 MODCODs (QPSK 1/4 ... 32APSK 9/10),
//                                normal (64800-bit) and short (16200-bit)
//                                FEC frames, the BCH and LDPC codes (DVB-T2's
//                                classes, S2's tables), the bit interleaver,
//                                the constellations, the PL frame: header
//                                (SOF + PLS code, pi/2-BPSK), slots, pilot
//                                blocks and the PL scrambling (Gold code n).
//
//  Both shape their symbols with a root-raised-cosine filter (roll-off
//  0.35, 0.25 or 0.20); rrc() is that pulse.
//
//  Bits are one byte each (0 / 1), in transmission order.  A constellation
//  point's index is its label read most significant bit first (the first
//  bit sent is the MSB).
// ============================================================================
#ifndef TUIRADIO_DTV_DATV_H
#define TUIRADIO_DTV_DATV_H

#include "Dvbt2Fec.h"

#include <complex>
#include <cstdint>
#include <vector>

namespace dtv {
namespace datv {

typedef std::complex<float> Cf;

enum class Standard { Auto = 0, DvbS, DvbS2 };
const char* standardLabel(Standard s);  // "DVB-S", "DVB-S2" ("auto")

// ------------------------------------------------------------------ DVB-S

// DVB-S QPSK (EN 300 421 Fig. 6): I carries the first bit of a pair, Q the
// second; a 0 is +, a 1 is - (Gray, absolute: no differential coding).
// Unit energy.
Cf dvbsSymbol(int bitI, int bitQ);

// --------------------------------------------------------------- DVB-S2

enum class Modulation { Qpsk = 0, Psk8, Apsk16, Apsk32 };
const char* modulationName(Modulation m);  // "QPSK", "8PSK", "16APSK", "32APSK"
int bitsPerSymbol(Modulation m);

// The LDPC code rates, in MODCOD order.
enum class S2Rate { R1_4 = 0, R1_3, R2_5, R1_2, R3_5, R2_3, R3_4, R4_5, R5_6, R8_9, R9_10 };
const char* s2RateName(S2Rate r);  // "3/4"

const int kModcodDummy = 0;  // a dummy PL frame
const int kModcodLast = 28;  // 32APSK 9/10; 29 ... 31 reserved

struct ModCod {
    int index = 0;
    Modulation mod = Modulation::Qpsk;
    S2Rate rate = S2Rate::R1_2;
};
// MODCOD 1 ... 28 (EN 302 307-1 Table 12); false for the dummy frame and
// the reserved values.
bool modcodInfo(int modcod, ModCod& out);
// The MODCOD of a modulation and rate (0 if the standard has none).
int modcodOf(Modulation m, S2Rate r);

// The FEC frame's sizes (Tables 5a / 5b): LDPC codeword, its information
// part (= the BCH codeword), the BB frame (the BCH information), BCH t.
struct S2Fec {
    int nldpc = 0, kldpc = 0, kbch = 0, t = 0;
    bool valid = false;  // (short frames have no 9/10)
};
S2Fec s2Fec(bool shortFrame, S2Rate r);
// The codes, built on first use and shared (thread-safe).
const t2::LdpcCode& s2Ldpc(bool shortFrame, S2Rate r);
const t2::Bch& s2Bch(bool shortFrame, S2Rate r);

// The constellation of a MODCOD (unit mean energy; APSK ring ratios by the
// rate, Tables 9 and 10): points[label].
void s2Constellation(Modulation m, S2Rate r, std::vector<Cf>& points);

// The bit interleaver (5.3.3): the codeword is written into
// bitsPerSymbol columns (column c holds bits c*rows .. (c+1)*rows - 1) and
// read by rows; the MSB of symbol s comes from column order[0] (8PSK 3/5
// reads its columns 3-2-1, every other 1-2-3...; QPSK is not interleaved).
// position[s * bps + i] = the codeword bit carried as bit i (MSB first) of
// symbol s.
void s2BitPositions(Modulation m, S2Rate r, int nldpc, std::vector<int>& position);

// ------------------------------------------------------------ PL framing

const int kSofSymbols = 26;
const int kPlHeaderSymbols = 90;
const int kSlotSymbols = 90;
const int kPilotBlockSymbols = 36;
const int kPilotPeriodSlots = 16;  // a pilot block after every 16 slots
const int kDummySlots = 36;
const std::uint32_t kSof = 0x18D2E82;  // 26 bits, MSB first

// The 7-bit PLS code: MODCOD (5 bits), then TYPE (frame size: 1 short; pilots: 1 on).
struct Pls {
    int modcod = 0;
    bool shortFrame = false;
    bool pilots = false;
};
int plsCode(const Pls& p);
Pls plsFromCode(int code);
// A code a receiver can use: MODCOD 1 ... 28 (no short 9/10) or the dummy frame.
bool plsUsable(int code);
// Slots of the XFECFRAME (dummy: 36), and the PL frame's symbols with the
// header and the pilot blocks.
int frameSlots(const Pls& p);
int pilotBlocks(const Pls& p);
int frameSymbols(const Pls& p);

// The 90 header symbols of a PLS code (pi/2-BPSK, unit energy: the SOF,
// then the 64-bit RM code (each bit of the (32,6) word, then the same bit
// or its complement for pilots) XOR the PLS scrambling word).
void plHeader(int code, Cf* out90);
// pi/2-BPSK: symbol k of the header carries bit b as base(k) * (1 - 2b).
Cf plHeaderBase(int k);

// The PL scrambling sequence of Gold code n (5.5.4): R(i) in 0..3 (the
// symbol i after the header is multiplied by j^R(i)), as long as the
// longest frame.  Built once per n and kept (thread-safe).
const std::vector<std::uint8_t>& plScrambling(int goldN);
const int kMaxGoldN = 262141;

// The pilot symbol (before scrambling): (1 + j) / sqrt(2).
Cf pilotSymbol();

// ------------------------------------------------------------- shaping

// The root-raised-cosine pulse at t symbols from its centre (energy one
// per symbol when sampled densely: h(0) = 1 - a + 4 a / pi).
double rrc(double t, double rollOff);

}  // namespace datv
}  // namespace dtv

#endif
