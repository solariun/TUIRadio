// Dvbt2.h - what DVB-T2's transmitter and receiver share (ETSI EN 302 755,
// T2-base, SISO): the frame's shape and its cell counts, the pilot maps of
// P2, data and frame-closing symbols with their reference values, the P1
// symbol, the frequency / cell / bit interleavers, the constellations, and
// the L1-pre / L1-post signalling (fields, coding, shortening, puncturing).
//
// Carrier indices k run over the C_PS active carriers, 0 = the lowest; the
// constants come from Dvbt2Tables (the standard's tables).

#ifndef TUIRADIO_DTV_DVBT2_H
#define TUIRADIO_DTV_DVBT2_H

#include "Dvbt2Fec.h"

#include <complex>
#include <cstdint>
#include <string>
#include <vector>

namespace dtv {
namespace t2 {

typedef std::complex<float> Cf;

// ---------------------------------------------------------------- frame

// GUARD_INTERVAL as L1-pre codes it.
enum Guard { G1_32 = 0, G1_16, G1_8, G1_4, G1_128, G19_128, G19_256 };
const char* guardName(int g);
int guardSamples(int fft, int g);  // the guard interval in samples

enum Papr { PaprNone = 0, PaprAce = 1, PaprTr = 2, PaprBoth = 3 };

struct FrameShape {
    int fft = 32768;       // 1024 ... 32768
    bool extended = false; // BWT_EXT
    int guard = G1_16;
    int pp = 4;            // pilot pattern 1..8
    int papr = PaprNone;
    int dataSymbols = 0;   // NUM_DATA_SYMBOLS (L_data)
    // Extended carrier mode: shift the continual pilots by K_ext (the
    // standard's text) or not (GNU Radio's transmitter).  Settled on air.
    bool cpShiftExt = false;

    // Derived by derive():
    int cps = 0, kext = 0, koffset = 0;  // active carriers, extension, PRBS offset
    int dx = 0, dy = 0;                  // scattered-pilot spacing
    int np2 = 0, cp2 = 0;                // P2 symbols and their data cells
    int cdata = 0;                       // data cells of a data symbol
    int nfc = 0;                         // data cells of the frame-closing symbol (0: none)
    int cfc = 0;                         // of which carry data (the rest: unmodulated)
    int gi = 0;                          // guard samples
    float spBoost = 0, cpBoost = 0, p2Boost = 0;
    bool valid = false;
    std::string why;  // when not valid

    bool hasFc() const { return nfc > 0; }
    int symbols() const { return np2 + dataSymbols; }  // after P1
    int symbolSamples() const { return fft + gi; }
    // Cells per frame (P2 data cells + data symbols + FC).
    int frameCells() const { return np2 * cp2 + (hasFc() ? (dataSymbols - 1) * cdata + nfc : dataSymbols * cdata); }
};
bool derive(FrameShape& f);

// Carrier kinds in a symbol.
enum Carrier : std::uint8_t { CData = 0, CScattered, CContinual, CP2Pilot, CReserved };

// The kind of each of the C_PS carriers in symbol l of the frame (l = 0 is
// the first P2 symbol; the last is the frame-closing symbol when it has one).
void carrierMap(const FrameShape& f, int l, std::vector<std::uint8_t>& map);
// The value of a pilot carrier k in symbol l (boost * +-1).
float pilotValue(const FrameShape& f, int l, int k, std::uint8_t kind);

// The pilots' reference sequence: r_k (carriers, PRBS) and the per-symbol
// PN chip.
int prbsBit(int k);
int pnChip(int l);

// ---------------------------------------------------------------- P1

// S1 (3 bits: 000 T2 SISO, 001 T2 MISO, 010 non-T2 ...) and S2 field 1 (3
// bits: FFT size and guard group) plus field 2 (mixed: 1 bit).
struct P1Info {
    int s1 = 0, s2 = 0;  // s2 = the 4-bit S2 (field 1 << 1 | field 2)
    int fft() const;     // from S2 field 1 (0 if unknown)
    bool guardGroup19() const { return ((s2 >> 1) & 7) == 6 || ((s2 >> 1) & 7) == 7; }  // 1/128, 19/128, 19/256
    bool fefOrMixed() const { return (s2 & 1) != 0; }
};
// The P1 symbol (2048 samples at the elementary period), unit power.
void p1Symbol(int s1, int s2, std::vector<Cf>& out);
// P1's 384 carriers (bins of the 1k FFT, 0 = DC; negative below) and the
// DBPSK chips of (s1, s2) on them (after the scrambling sequence), +-1.
const std::vector<int>& p1Carriers();
void p1Chips(int s1, int s2, std::vector<int>& chips);
// The S1 / S2 patterns' bits (64 + 256 + 64 = 384 modulation bits).
void p1Bits(int s1, int s2, std::vector<int>& bits);

// ---------------------------------------------------------------- interleavers

// Frequency interleaver for a symbol of `cells` data cells (P2: cp2, data:
// cdata, FC: nfc) of FFT size fft: H(q) for even (l even) / odd symbols.
// Transmitter: out[q] = in[H(q)].
void freqPermutation(int fft, int cells, bool odd, std::vector<int>& h);

enum Mod { Qpsk = 0, Qam16, Qam64, Qam256 };
int bitsPerCell(int mod);
const char* modName(int mod);

// The cell interleaver's permutation L0 (FEC block of `cells` cells) and the
// shift for block r of a TI block: cell q goes to (L0(q) + P(r)) % cells.
void cellPermutation(FecSize size, int mod, std::vector<int>& l0);
int cellShift(FecSize size, int mod, int r);

// The bit interleaver followed by the demux: cellBits[c * eta + i] =
// ldpcBits[perm[c * eta + i]] (eta = bits per cell; bit 0 = the cell's y0).
void bitPermutation(FecSize size, CodeRate rate, int mod, std::vector<int>& perm);

// Constellation points (unit power) for bits y0..y(eta-1) packed MSB first,
// with the PLP rotation if rotated.
void constellation(int mod, bool rotated, std::vector<Cf>& points);
float rotationAngle(int mod);  // radians

// ---------------------------------------------------------------- L1

struct L1Pre {
    int type = 0;  // 0x00 TS, 0x01 GS, 0x02 both
    bool bwtExt = false;
    int s1 = 0, s2 = 0;
    bool repetition = false;
    int guard = 0, papr = 0, l1Mod = 0, l1Cod = 0, l1FecType = 0;
    int l1PostSize = 0, l1PostInfoSize = 0;
    int pilotPattern = 0;  // 0 = PP1
    int txId = 0, cellId = 0, networkId = 0, t2SystemId = 0;
    int numT2Frames = 0, numDataSymbols = 0, regen = 0;
    bool postExtension = false;
    int numRf = 0, currentRf = 0, t2Version = 0;
    bool postScrambled = false, baseLite = false;
};

struct PlpInfo {
    int id = 0, type = 1, payload = 3;  // type 0 common, 1 data type 1, 2 data type 2; payload 3 = TS
    bool ffFlag = false;
    int firstRf = 0, firstFrame = 0, groupId = 0;
    int cod = 0, mod = 0;
    bool rotation = false;
    int fecType = 1;  // 0 16K, 1 64K
    int numBlocksMax = 0, frameInterval = 1, tiLength = 0;
    bool tiType = false, inBandA = false, inBandB = false;
    int plpMode = 0;
    bool staticFlag = false, staticPadding = false;
    // dynamic
    int start = 0, numBlocks = 0;
};

struct L1Post {
    int subSlicesPerFrame = 1;
    int numPlp = 0, numAux = 0;
    std::vector<std::pair<int, std::uint32_t> > rf;  // RF_IDX, FREQUENCY
    int fefType = 0, fefLength = 0, fefInterval = 0;
    std::vector<PlpInfo> plps;
    // dynamic
    int frameIdx = 0, subSliceInterval = 0, type2Start = 0, changeCounter = 0;
};

// L1-pre: 200 bits (168 + CRC-32) <-> fields.
void l1PreBits(const L1Pre& p, std::vector<std::uint8_t>& bits);
bool parseL1Pre(const std::uint8_t* bits, L1Pre& p);  // false: CRC fails

// L1-post: configurable + dynamic + CRC-32.  numRf, S2 (FEF) and the
// extension flag come from L1-pre.
void l1PostBits(const L1Post& p, int numRf, bool fef, std::vector<std::uint8_t>& bits);
bool parseL1Post(const std::uint8_t* bits, int len, int numRf, bool fef, L1Post& p);

// L1_POST_SCRAMBLED (T2 1.3.1): XOR with the PRBS (in place, both ways).
void l1Scramble(std::vector<std::uint8_t>& bits);

// L1 coding (7.3): the cells (BPSK for L1-pre; L1_MOD for L1-post) that
// carry `bits`, and back from soft values.
//   L1-pre: 200 bits -> 1840 BPSK cells.
void encodeL1Pre(const std::vector<std::uint8_t>& bits, std::vector<Cf>& cells);
//   llr: 1840 soft values (positive = 0).  bits: 200.  false: undecodable.
bool decodeL1Pre(const float* llr, std::vector<std::uint8_t>& bits);
//   L1-post (one FEC block, as broadcasters use): its Ksig bits (info + CRC)
//   -> N_post / eta cells; Npost depends on np2 and the modulation.
int l1PostCells(int ksig, int l1Mod, int np2);
void encodeL1Post(const std::vector<std::uint8_t>& bits, int l1Mod, int np2, std::vector<Cf>& cells);
bool decodeL1Post(const float* llrBits, int ksig, int l1Mod, int np2, std::vector<std::uint8_t>& bits);
// The L1-post cells' soft bits in coded order (undoes the 16 / 64QAM bit
// interleaver and demux): llrCells holds the demapped bits per cell.
void l1PostDeinterleave(const std::vector<float>& cellLlr, int l1Mod, int nPost, std::vector<float>& llr);

// ---------------------------------------------------------------- frame cells

// Where the L1 and PLP cells sit among a frame's cells (frame order: the P2
// symbols' cells, then the data symbols', then the FC symbol's, each
// symbol's cells before frequency interleaving).  l1pre[i] / l1post[i]: the
// frame cell of the i-th L1-pre / L1-post cell; data[a]: the frame cell of
// data address a (PLP_START counts from 0 = the first cell after L1).  The
// last nfc - cfc cells of an FC symbol carry nothing and have no address.
struct CellLayout {
    std::vector<int> l1pre, l1post, data;
};
void cellLayout(const FrameShape& f, int postCells, CellLayout& out);

// The cells of symbol l (0 = the first P2) and where that symbol's first
// cell sits in the frame.
int symbolCells(const FrameShape& f, int l);
int symbolFirstCell(const FrameShape& f, int l);

// ---------------------------------------------------------------- BB frames

// BBHEADER (80 bits): MATYPE, UPL, DFL, SYNC, SYNCD, CRC-8 (XOR MODE).
struct BbHeader {
    int tsGs = 3;             // 3: transport stream
    bool sisMis = false;      // multiple input streams (ISI = PLP id)
    bool ccmAcm = false, issyi = false, npd = false;
    int ext = 0, isi = 0;
    int upl = 188 * 8, dfl = 0, sync = 0x47, syncd = 0;
    bool hem = false;         // high-efficiency mode (MODE = 1)
};
void bbHeaderBits(const BbHeader& h, std::uint8_t* bits80);
bool parseBbHeader(const std::uint8_t* bits80, BbHeader& h);  // false: CRC-8
// The BB scrambler (and the dummy-cell / L1 PRBS): XOR in place.
void bbScramble(std::uint8_t* bits, int n);
std::uint8_t crc8Bits(const std::uint8_t* bits, int n);  // poly 0xD5, MSB first

}  // namespace t2
}  // namespace dtv

#endif
