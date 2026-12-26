// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/decoders/NrRx.h
//  Layer:  Library libtuiradio-decoders (internal to the 5G NR decoder)
//
//  What this file does
//  -------------------
//  Finds the 5G NR cells in one stretch of samples and reads what each one
//  broadcasts to every phone: the MIB (frame number, where SIB1 is) and SIB1
//  (networks, tracking area, cell identity).  Broadcast channels only:
//  nothing addressed to a phone is looked for.
//
//      nr::Receiver rx;
//      std::vector<nr::Cell> cells = rx.search(iq, n, 15.36e6, 778e6);
//
//  The rate is 15.36 MS/s.  The SS block (3.6 MHz wide at 15 kHz, 7.2 MHz at
//  30 kHz) may be anywhere in the band, on the global raster (GSCN) or on
//  the 100 kHz one, the receiver's clock off by up to 15 ppm.  15 kHz blocks
//  are looked for below 3 GHz only (no band above has them).  SIB1 needs
//  most of CORESET#0 inside the samples; what is missing counts as unknown
//  bits.  Not read: CORESET#0 at another subcarrier spacing than the SS
//  block, SIB1 sent with mapping type B, and anything above 6 GHz.
// ============================================================================
#ifndef TUIRADIO_DECODERS_NRRX_H
#define TUIRADIO_DECODERS_NRRX_H

#include <atomic>
#include <cstddef>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "NrPhy.h"
#include "dsp/Fft.h"

namespace dec {
namespace nr {

struct Plmn {
    std::string mcc, mnc;
};
struct Access {  // one entry of SIB1's list: the networks that share an identity
    Access() : haveArea(false), areaCode(0), cellIdentity(0), reserved(false) {}
    std::vector<Plmn> networks;
    bool haveArea;
    int areaCode;                     // tracking area, 24 bits
    unsigned long long cellIdentity;  // 36 bits: the station (gNB, 22-32 bits) and its cell
    bool reserved;                    // for the operator's use
};
struct Sib1 {
    Sib1() : haveMinLevel(false), minLevelDbm(0) {}
    std::vector<Access> access;  // 1 to 12, at most 12 networks in all
    std::vector<Plmn> networks;  // those of every entry, in order
    bool haveMinLevel;
    int minLevelDbm;             // of the reference signal, to use the cell
};
// SystemInformationBlockType1 from a BCCH-DL-SCH message (TS 38.331,
// unaligned PER), as far as the identities; false when it is another message
// or malformed.
bool parseSib1(const std::vector<unsigned char>& bytes, Sib1& s);

enum class Sib1State {
    NotTried,      // no MIB
    NotHere,       // the MIB says that this block has no SIB1 (k_SSB above 23)
    OtherSpacing,  // sent at another subcarrier spacing: not read
    Outside,       // CORESET#0 is not in the samples
    NotHeard,      // no announcement (DCI) found
    Damaged,       // announced, the data's CRC never passed
    Read
};
const char* sib1StateText(Sib1State s);

struct Cell {
    Cell() : id(0), scsKHz(15), ssbHz(0), offsetHz(0), gscn(0), snrDb(0), blockIndex(0), blocks(1), syncScore(0), syncNext(0), coherence(0),
             coherenceWrong(0), haveMib(false), sib1State(Sib1State::NotTried), haveSib1(false) {}
    int id;                 // physical cell id 0..1007
    int scsKHz;             // the SS block's subcarrier spacing
    double ssbHz;           // the raster point the SS block's centre is on
    double offsetHz;        // where it was heard, less that (clock error + Doppler)
    int gscn;               // the raster point's number; 0: only on the 100 kHz raster
    double snrDb;           // of the PBCH's reference signals, a resource element
    int blockIndex;         // the strongest SS block (beam), 0..7
    int blocks;             // how many SS blocks (beams) of the cell were heard
    double syncScore, syncNext;        // SSS: the best identity and the next, standard deviations
    double coherence, coherenceWrong;  // reference signals: this identity, the best wrong one
    bool haveMib;
    Mib mib;
    Sib1State sib1State;
    bool haveSib1;
    Sib1 sib1;
    std::vector<unsigned char> sib1Bytes;
    std::vector<Cf> points;  // the PBCH's QPSK, after equalising
};

class Receiver {
public:
    Receiver();
    // At least kMinSeconds of samples (one SS block period of 20 ms); about
    // 100 ms holds enough repetitions of SIB1.
    static const double kMinSeconds;
    std::vector<Cell> search(const Cf* iq, std::size_t n, double rate, double carrierHz);
    // search() returns early, with what it has, once *flag is true.
    void setCancel(const std::atomic<bool>* flag) { cancel_ = flag; }

private:
    struct Candidate {
        int scsKHz, id2;
        double at, hz, share;  // at: the PSS's useful part, samples
        double drift;          // samples a sample: the receiver's clock against the cell's
    };
    struct Block { double at; std::vector<Cf> y; };               // 4 x 240 carriers
    // Least mean square interpolation from pilots to carriers.
    struct Smoother {
        int from, to;
        std::vector<float> w;  // to x from
        float residual;        // noise power left in (pilot - estimate), a unit of noise
    };
    // How well the pilots of one identity and block index fit one channel.
    struct Fit { double share, turn; int index; };  // turn: phase a symbol, rad
    bool cancelled() const { return cancel_ && cancel_->load(); }
    void spectra(const Cf* x, std::size_t n);
    void findPss(double carrierHz, int scsKHz, std::vector<Candidate>& out);
    void takeBlocks(const Cf* x, std::size_t n, Candidate& c, std::vector<Block>& blocks);
    bool identify(const Candidate& c, const std::vector<Block>& blocks, Cell& cell) const;
    Fit fit(const std::vector<Block>& blocks, int cell, int scsKHz);
    bool readCell(const Cf* x, std::size_t n, double carrierHz, Candidate c, const std::vector<Cell>& known, Cell& cell);
    bool readMib(const std::vector<Block>& blocks, const Fit& f, Cell& cell, std::size_t& block);
    void readSib1(const Cf* x, std::size_t n, double carrierHz, double blockAt, const Candidate& c, double turn, Cell& cell);
    bool readControl(const std::vector<std::vector<Cf> >& y, const Coreset& set, int slot, int first, double turn, const Cell& cell, Dci& d);
    bool readData(const Cf* x, std::size_t n, double slotAt, double hz, double turn, double prefixTurn, int slot, int prb,
                  const Allocation& a, const Cell& cell, std::vector<float>& soft);
    void carriers(const Cf* x, std::size_t n, double at, double hz, int scsKHz, int count, std::vector<Cf>& out) const;
    const dsp::detail::Fft& fftFor(int size) const;
    // from: the pilots' carriers, each the mean of `count` symbols.
    const Smoother& smoother(int key, const std::vector<int>& from, const std::vector<int>& count, int carriers, int scsKHz, double spreadUs);
    const PolarCode& polar(int k, int e);

    const std::atomic<bool>* cancel_;
    dsp::detail::Fft fftWide_, fft1024_, fft512_;
    std::vector<Cf> work_;
    std::vector<float> wideRe_, wideIm_, wideSum_;  // the search's spectra
    int wideBlocks_;
    std::vector<float> pss_[3], sss_[kCellIds];
    std::map<int, Smoother> smoothers_;
    std::map<int, std::vector<float> > likelihood_;  // [spacing, cell mod 4] 271 x 271 (see fit)
    std::map<int, std::unique_ptr<PolarCode> > polar_;
};

}  // namespace nr
}  // namespace dec

#endif
