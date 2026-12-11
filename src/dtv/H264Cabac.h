// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/H264Cabac.h
//  Layer:  Library libtuiradio-dtv (internal header)
//
//  What this file does
//  -------------------
//  H.264's CABAC syntax elements (ITU-T H.264 9.3): the 1024 context
//  variables and their initialisation (9.3.1.1), and for each syntax element
//  its binarisation and the context of each bin (9.3.2, 9.3.3.1.2-3).  The
//  part of a context index that depends on the neighbouring macroblocks
//  (ctxIdxInc, 9.3.3.1.1) is worked out by the caller, which knows them, and
//  passed in.  The arithmetic decoding engine is H264CabacEngine.h.
//
//  Every element is bounded: a damaged stream gives an error (-1 or false),
//  never an endless loop or a value outside the standard's range.
// ============================================================================
#ifndef TUIRADIO_DTV_H264CABAC_H
#define TUIRADIO_DTV_H264CABAC_H

#include "H264CabacEngine.h"
#include "H264CabacTables.h"

namespace dtv {
namespace h264 {

// ctxBlockCat (Table 9-42).
enum BlockCat { CatLumaDc = 0, CatLumaAc, CatLuma4x4, CatChromaDc, CatChromaAc, CatLuma8x8, kBlockCats };

class Cabac {
public:
    void start(const std::uint8_t* data, std::size_t bytes, std::size_t bitPos) { e_.start(data, bytes, bitPos); }
    // I slices use Tables 9-12 ff. "I", P and B slices the cabac_init_idc set.
    void initContexts(bool intraSlice, int cabacInitIdc, int sliceQp);
    bool over() const { return e_.over; }
    std::size_t alignedAfterTerminate() const { return e_.alignedAfterTerminate(); }

    bool mbSkip(bool bSlice, int inc);
    // mb_type in an I slice: 0 I_NxN, 1 .. 24 I_16x16, 25 I_PCM.
    int mbTypeI(int inc);
    // mb_type in a P slice: 0 .. 3 (P_L0_16x16, 16x8, 8x16, P_8x8), 5 + the I type for intra.
    int mbTypeP();
    // mb_type in a B slice: 0 .. 22 (B_Direct_16x16 .. B_8x8), 23 + the I type for intra.
    int mbTypeB(int inc);
    int subMbTypeP();  // 0 .. 3
    int subMbTypeB();  // 0 .. 12
    // ref_idx (unary): -1 if it reaches limit (no such reference).
    int refIdx(int inc, int limit);
    // mvd_lX[][][comp]: false if its suffix is longer than any valid one.
    bool mvd(int comp, int absSum, int& value);
    bool prevIntraPredFlag();
    int remIntraPred();
    int chromaPredMode(int inc);
    bool cbpLumaBin(int inc);
    bool cbpChromaBin(int binIdx, int inc);
    // mb_qp_delta, mapped to its signed value; false if out of range.
    bool qpDelta(int inc, int& value);
    bool transform8x8(int inc);
    bool codedBlockFlag(int cat, int inc);
    // The significance map and the levels of one block (7.3.5.3.3): levels
    // into coef[0 .. maxCoeff - 1] in scan order (the caller zeroes it); the
    // number of non-zero levels, -1 if a level is out of range.
    int residual(int cat, int maxCoeff, int* coef);
    bool endOfSlice() { return e_.terminate() != 0; }

private:
    int intraType(int base, bool intraSlice, int inc);
    CabacEngine e_;
    std::uint8_t ctx_[kCabacContexts];
};

}  // namespace h264
}  // namespace dtv

#endif
