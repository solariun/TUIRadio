// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/decoders/LtePhy.h
//  Layer:  Library libtuiradio-decoders (internal to the LTE decoder)
//
//  What this file does
//  -------------------
//  The parts of the LTE downlink the receiver (LteRx.h) and the test
//  transmitter (LteEncoders.h) share: sequences (PSS, SSS, Gold, cell
//  reference signals), channel coding (CRC, tail-biting convolutional code,
//  turbo code, rate matching) and the maps that say where in the grid each
//  channel sits.  From 3GPP TS 36.211, 36.212 and 36.213.
//
//  Credits
//  -------
//  Which broadcasts are worth decoding, and the checks that keep a false
//  cell out (wrong-identity controls), follow esp32-space-observatory by
//  Keven Crick (GPL-3.0-only, https://github.com/Keven-Crick/
//  esp32-space-observatory), as does the table of turbo interleavers.  The
//  receiver itself is new: continuous samples, any bandwidth, FDD and TDD.
// ============================================================================
#ifndef TUIRADIO_DECODERS_LTEPHY_H
#define TUIRADIO_DECODERS_LTEPHY_H

#include <complex>
#include <cstdint>
#include <vector>

namespace dec {
namespace lte {

typedef std::complex<float> Cf;
typedef std::vector<unsigned char> Bits;  // one bit an element

const int kSyncRate = 1920000;     // S/s: the middle 72 subcarriers
const int kSubcarrierHz = 15000;
const int kCellIds = 504;
const int kCenterCarriers = 72;    // PSS, SSS and PBCH live in these
const int kSyncCarriers = 62;
const int kFrameBits = 1920;       // the PBCH's coded bits over 40 ms
const int kMibBits = 24;
const unsigned kSiRnti = 0xFFFF;
const unsigned kCrc16 = 0x1021, kCrc24a = 0x864CFB;
const int kMaxPrb = 110;

// ---- sequences
void gold(uint32_t init, int n, Bits& c);
// The primary sync sequence of N_ID2 (0..2) and the secondary one of N_ID1
// (0..167) for the first (0) or second (1) half of the frame; 62 values.
void pss(int id2, std::vector<Cf>& d);
void sss(int id1, int id2, int half, std::vector<float>& d);
// Cell reference symbols of slot ns, symbol l: 2 x prb values.
void referenceSymbols(int cell, int ns, int l, int prb, bool normalPrefix, std::vector<Cf>& r);
// The first subcarrier (0..5) of port p's reference comb in slot ns, symbol
// l; -1 when the port has none there.  symbols: 7 or 6 a slot.
int referenceOffset(int cell, int port, int ns, int l, int symbols);

// ---- coding
unsigned crcBits(const Bits& b, std::size_t n, unsigned poly, int width);
// Tail-biting convolutional code, rate 1/3 (133, 171, 165): b.size() x 3
// bits, in the order d0(0) d1(0) d2(0) d0(1) ...
void convEncode(const Bits& b, Bits& d);
void convDecode(const std::vector<float>& soft, Bits& b);  // soft > 0: a 0 bit
// The position in d of each bit of the rate matching's circular buffer.
void convCircle(int bits, std::vector<int>& map);
// Turbo code: the QPP interleaver of K, or false when K is not a size used.
bool turboInterleaver(int k, int& f1, int& f2);
void turboEncode(const Bits& b, Bits& d);          // d: 3 x (K + 4), stream after stream
bool turboDecode(const std::vector<float>& soft, int k, int iterations, Bits& b);  // CRC-24A must pass
void turboCircle(int k, std::vector<int>& map, int& rows);
int turboStart(int circle, int rows, int rv);

// ---- the grid
struct CellShape {
    CellShape() : cell(0), prb(0), ports(1), symbols(7), tdd(false), phichExtended(false), phichSixths(1), phichUnits(1) {}
    int cell, prb, ports;
    int symbols;          // a slot: 7 (normal prefix) or 6 (extended)
    bool tdd;
    bool phichExtended;
    int phichSixths;      // Ng in sixths: 1, 3, 6, 12
    int phichUnits;       // m_i: 1 in FDD; 0..2 in TDD
};
struct Re { short symbol; short carrier; };  // symbol 0..13 in the subframe
// The control channel's quadruplets (4 REs each) in the order of the PDCCH's
// symbols after interleaving and shift, for `cfi` control symbols.
void pdcchQuads(const CellShape& c, int cfi, std::vector<Re>& res);
void pcfichRes(const CellShape& c, std::vector<Re>& res);  // 16
void pbchRes(const CellShape& c, std::vector<Re>& res);    // 240 of the 72 centre carriers, symbols in slot 1
// The data channel's REs of an allocation in subframe 5.
void pdschRes(const CellShape& c, int firstSymbol, const std::vector<int> prbs[2], std::vector<Re>& res);
// The resource blocks of a DCI 1A allocation (per slot); false when invalid.
bool allocation(int prb, bool distributed, bool gap2, int riv, std::vector<int> prbs[2]);
int rivBits(int prb);
int dci1aBits(const CellShape& c);
int broadcastTbs(int mcs, bool three);     // N_PRB 2 or 3 column; 0 = none
int controlSymbolsFor(int prb, int cfi);   // small cells have one more

}  // namespace lte
}  // namespace dec

#endif
