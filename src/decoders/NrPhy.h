// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/decoders/NrPhy.h
//  Layer:  Library libtuiradio-decoders (internal to the 5G NR decoder)
//
//  What this file does
//  -------------------
//  The parts of the 5G NR downlink the receiver (NrRx.h) and the test
//  transmitter (NrEncoders.h) share: sequences (PSS, SSS, Gold, reference
//  signals), channel coding (CRC, polar code, LDPC base graph 2, rate
//  matching), the broadcast payload, and the maps that say where in the grid
//  each channel sits.  From 3GPP TS 38.211, 38.212, 38.213 and 38.214.
//
//  Credits
//  -------
//  The method follows esp32-space-observatory by Keven Crick (GPL-3.0-only,
//  https://github.com/Keven-Crick/esp32-space-observatory): the list decoder
//  of the polar code and the order of the broadcast payload are ported from
//  its decoders/nr.  The three code tables in NrPhy.cpp come from NVIDIA
//  Sionna (Apache-2.0), by way of the same project.
// ============================================================================
#ifndef TUIRADIO_DECODERS_NRPHY_H
#define TUIRADIO_DECODERS_NRPHY_H

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dec {
namespace nr {

typedef std::complex<float> Cf;
typedef std::vector<unsigned char> Bits;  // one bit an element

const double kRate = 15.36e6;      // S/s: the only rate used
const int kCellIds = 1008;
const int kSyncCarriers = 127;     // PSS and SSS
const int kSyncFirst = 56;         // their first carrier in the SS block
const int kBlockCarriers = 240;    // the SS block: 20 resource blocks
const int kBlockSymbols = 4;
const int kPbchBits = 864;         // coded bits of the PBCH
const int kPbchWord = 56;          // its 32 bits of payload and CRC-24C
const int kBlockIndexes = 8;       // SS blocks a half frame (below 6 GHz)
const int kSlotSymbols = 14;
const int kPolarSize = 512;        // the only code size broadcasts need
const unsigned kSiRnti = 0xFFFF;
const unsigned kCrc16 = 0x1021, kCrc24c = 0xB2B117;

// Samples at kRate of a symbol's useful part and of its (normal) prefix.
inline int usefulSamples(int scsKHz) { return 15360 / scsKHz; }
inline int symbolSamples(int scsKHz) { return usefulSamples(scsKHz) * 137 / 128; }
inline int slotsPerFrame(int scsKHz) { return 10 * scsKHz / 15; }
inline int slotSamples(int scsKHz) { return 15360 * 15 / scsKHz; }
// The longer prefix of symbols 0 and 7 of a half millisecond: 16 / 30.72 us.
const int kLongPrefix = 8;
// Where symbol l's useful part starts in its slot, samples at kRate.
int usefulStart(int l, int scsKHz);

// ---- sequences
void gold(uint32_t init, int n, Bits& c);
void pss(int id2, std::vector<float>& d);   // 127 values, id2 0..2
void sss(int cell, std::vector<float>& d);  // 127 values, cell 0..1007
void qpsk(const Bits& c, std::vector<Cf>& r);  // two bits a symbol
// The PBCH's 144 reference symbols for block index 0..7 (with 4 blocks a
// half frame: the index + 4 in the second half).
void pbchReference(int cell, int index, std::vector<Cf>& r);
// PDCCH and PDSCH reference symbols of symbol l in a slot, from CORESET#0's
// first carrier on.
void controlReference(int cell, int slot, int l, int n, std::vector<Cf>& r);

struct Re { short symbol, carrier; };
// The PBCH's 144 reference and 432 data elements, in order.
void pbchRes(int cell, std::vector<Re>& reference, std::vector<Re>& data);
// The first symbol of SS block `index` in the half frame; caseB: the other
// 30 kHz pattern (n5, n66), else cases A and C.
int blockSymbol(int index, bool caseB);

// ---- coding
unsigned crcBits(const Bits& b, std::size_t n, unsigned poly, int width, unsigned start = 0);
void appendBits(Bits& b, unsigned v, int n);
unsigned field(const Bits& b, std::size_t at, int n);

// A polar code of k bits (CRC included) sent in e bits.
class PolarCode {
public:
    PolarCode(int k, int e);
    void encode(const Bits& word, Bits& sent) const;
    // The list decoder's words, best first (soft: e values, > 0 a 0 bit).
    void decode(const std::vector<float>& soft, int list, std::vector<Bits>& words) const;

private:
    int k_, e_;
    std::vector<int> info_, order_, place_;  // information positions, input interleaver, sub-block interleaver
    Bits frozen_;
};

// ---- the PBCH's payload: 32 bits in the order of the standard (24 of the
// MIB message, 4 of the frame number, half frame, 3 of the block index or of
// k_SSB and spare)
struct Mib {
    Mib() : frameNumber(0), halfFrame(0), scsCommonKHz(15), kSsb(0), dmrsPosition(2), coresetZero(0), searchSpaceZero(0), barred(false), reselection(true) {}
    int frameNumber;     // 0..1023
    int halfFrame;       // 0 or 1: the half of the frame the block was in
    int scsCommonKHz;    // of SIB1 and the initial access messages
    int kSsb;            // 0..31, in 15 kHz; above 23: no CORESET#0 here
    int dmrsPosition;    // 2 or 3
    int coresetZero, searchSpaceZero;  // pdcch-ConfigSIB1
    bool barred;
    bool reselection;    // to other cells of this frequency allowed when barred
};
void mibBits(const Mib& m, Bits& payload);
bool parseMib(const Bits& payload, Mib& m);  // false: not a MIB
void pbchWord(const Bits& payload, int cell, Bits& word);     // interleaved, scrambled, CRC-24C
bool pbchPayload(const Bits& word, int cell, Bits& payload);  // false: CRC-24C fails
// The second scrambling of the coded bits: v = the block index modulo 4 or 8.
void pbchScrambling(int cell, int v, Bits& c);

// ---- CORESET#0 and its search space (TS 38.213 13)
struct Coreset {
    Coreset() : prb(0), symbols(0), offset(0) {}
    Coreset(int p, int s, int o) : prb(p), symbols(s), offset(o) {}
    int prb, symbols;
    int offset;  // resource blocks from its first to the SS block's
};
// For SS block and CORESET#0 at the same subcarrier spacing; false: reserved.
bool coresetZero(int scsKHz, int index, Coreset& c);
struct Occasion {
    int slot;       // the first of the two slots, in its frame
    int oddFrame;   // 1: frames with an odd number
    int symbol;     // CORESET#0's first
};
Occasion searchSpaceZero(int scsKHz, int index, int block, int coresetSymbols);
// The six (symbol, resource block) groups of each control channel element.
void controlElements(const Coreset& c, int cell, std::vector<std::vector<Re> >& cce);

struct Dci {
    Dci() : riv(0), time(0), interleaved(false), mcs(0), rv(0), otherSi(false) {}
    int riv, time;
    bool interleaved;
    int mcs, rv;
    bool otherSi;   // the message is not SIB1
};
int dciBits(int prb);  // without CRC
void dciWord(const Dci& d, int prb, Bits& word);         // with CRC-24C and the SI-RNTI
bool parseDci(const Bits& word, int prb, Dci& d);        // false: CRC fails

// ---- the data channel
struct Allocation {
    std::vector<int> prbs;               // in the order the data fills them
    std::vector<int> data, reference;    // symbols
    int blockBits, codedBits;
};
int rivOf(int prb, int first, int count);
bool allocation(const Dci& d, int prb, int dmrsPosition, Allocation& a);  // false: invalid or not supported

// LDPC base graph 2, one code block with CRC-16.
class LdpcCode {
public:
    explicit LdpcCode(int blockBits);  // 24..3824
    int circle() const { return 50 * z_; }
    // The position in the circular buffer of each of e sent bits.
    void sentMap(int e, int rv, std::vector<int>& map) const;
    void encode(const Bits& block, Bits& circle) const;  // block without its CRC
    // soft: circle() values.  True when parity and CRC-16 hold.
    bool decode(const std::vector<float>& soft, int iterations, Bits& block) const;

private:
    struct Edge { int column, shift; };
    int bits_, z_;
    std::vector<std::vector<Edge> > rows_;
};

}  // namespace nr
}  // namespace dec

#endif
