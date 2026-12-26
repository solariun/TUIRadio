// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/decoders/LteRx.h
//  Layer:  Library libtuiradio-decoders (internal to the LTE decoder)
//
//  What this file does
//  -------------------
//  Finds the LTE cells in one stretch of samples and reads what each one
//  broadcasts to every phone: the MIB (bandwidth, antennas, frame number)
//  and SIB1 (network, area code, cell identity).  Broadcast channels only:
//  nothing addressed to a phone is looked for.
//
//      lte::Receiver rx;
//      std::vector<lte::Cell> cells = rx.search(iq, n, 15.36e6, 806e6);
//
//  The rate is 1.92, 3.84, 7.68 or 15.36 MS/s.  1.92 is enough for the MIB;
//  SIB1 needs most of the cell's width (what is missing counts as unknown
//  bits, so 15.36 MS/s reads a 20 MHz cell too).
// ============================================================================
#ifndef TUIRADIO_DECODERS_LTERX_H
#define TUIRADIO_DECODERS_LTERX_H

#include <cstddef>
#include <string>
#include <vector>

#include "LtePhy.h"
#include "dsp/Fft.h"

namespace dec {
namespace lte {

struct Plmn {
    std::string mcc, mnc;
};
struct Sib1 {
    Sib1() : areaCode(0), cellIdentity(0), barred(false), minLevelDbm(0), band(0) {}
    std::vector<Plmn> networks;
    int areaCode;
    unsigned cellIdentity;  // 28 bits: the station (eNB) << 8 | its cell
    bool barred;
    int minLevelDbm;
    int band;
};
// SystemInformationBlockType1 from a BCCH-DL-SCH message (TS 36.331,
// unaligned PER); false when it is another message or malformed.
bool parseSib1(const std::vector<unsigned char>& bytes, Sib1& s);

struct Cell {
    Cell() : id(0), tdd(false), normalPrefix(true), offsetHz(0), snrDb(0), syncScore(0), syncNext(0), coherence(0),
             coherenceWrong(0), haveMib(false), prb(0), ports(0), frameNumber(0), haveSib1(false), sib1TooNarrow(false) {}
    int id;                 // physical cell id 0..503
    bool tdd, normalPrefix;
    double offsetHz;        // the carrier's offset from the tuning (clock error + Doppler)
    double snrDb;           // of the reference signals
    double syncScore, syncNext;      // SSS: the best identity and the next, standard deviations
    double coherence, coherenceWrong;  // reference signals: this identity, the best wrong one
    bool haveMib;
    int prb, ports, frameNumber;
    bool haveSib1, sib1TooNarrow;
    Sib1 sib1;
    std::vector<unsigned char> sib1Bytes;
    std::vector<Cf> points;  // the broadcast channel's QPSK, after equalising
};

class Receiver {
public:
    Receiver();
    // At least kMinSeconds of samples; more finds weaker cells.
    static const double kMinSeconds;
    std::vector<Cell> search(const Cf* iq, std::size_t n, double rate, double carrierHz);
    // Where else in the sampled width carriers may be: offsets on the 100 kHz
    // raster, the likeliest first (each still to be proven by search on the
    // samples moved by it).
    std::vector<double> survey(const Cf* iq, std::size_t n, double rate, double carrierHz);
    // The samples with `offsetHz` moved to the middle.
    static void moved(const Cf* iq, std::size_t n, double rate, double offsetHz, std::vector<Cf>& out);

private:
    struct Candidate { int id2, at; double score, offsetHz; };
    void decimate(const Cf* iq, std::size_t n, int factor);
    void findPss(double carrierHz, double seconds, std::vector<Candidate>& out);
    bool readCell(const Cf* iq, std::size_t n, int factor, double carrierHz, const Candidate& c, Cell& cell);
    void readMib(Cell& cell, CellShape& shape, double frameAt, double scale);
    void readSib1(const Cf* iq, std::size_t n, int factor, Cell& cell, CellShape shape, double frameAt, double scale);

    dsp::detail::Fft fft128_, fftFull_, fftSearch_;
    std::vector<Cf> low_;                 // the middle at 1.92 MS/s
    std::vector<Cf> pss_[3];
    std::vector<float> sss_[2][kCellIds]; // [half][cell]
};

}  // namespace lte
}  // namespace dec

#endif
