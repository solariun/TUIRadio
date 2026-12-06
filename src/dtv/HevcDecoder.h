// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/HevcDecoder.h
//  Layer:  Library libtuiradio-dtv (internal header)
//
//  The picture being decoded (PicContext), a slice segment's state
//  (SliceCtx) and the coding-tree decoder (CtuDecoder) that HevcSlice.cpp
//  (syntax, residuals, reconstruction) and HevcInter.cpp (motion vectors,
//  motion compensation) implement.  One CtuDecoder decodes one substream
//  (a tile, a wavefront row, or a whole slice segment); tiles can be
//  decoded by several CtuDecoders at once since they write disjoint parts
//  of the PicContext.
// ============================================================================
#ifndef TUIRADIO_DTV_HEVCDECODER_H
#define TUIRADIO_DTV_HEVCDECODER_H

#include "HevcInternal.h"

namespace dtv {
namespace hevc {

struct PicContext {
    const Sps* sps = 0;
    const Pps* pps = 0;
    const Layout* layout = 0;
    Frame* frame = 0;
    int poc = 0;
    int blkW = 0, blkH = 0;      // 4x4 blocks
    std::vector<Blk> blk;
    std::vector<SaoParams> sao;  // per CTB (RS)
    std::vector<std::int16_t> ctbSlice;  // slice index per CTB (RS), -1 = not decoded
    std::vector<SliceInfo> slices;
    bool anySao = false, anyDeblock = false;
    Blk& at(int x, int y) { return blk[static_cast<std::size_t>((y >> 2) * blkW + (x >> 2))]; }
    const Blk& at(int x, int y) const { return blk[static_cast<std::size_t>((y >> 2) * blkW + (x >> 2))]; }
    int minTbZs(int x, int y) const {
        return layout->minTbAddrZs[static_cast<std::size_t>((y >> sps->log2MinTb) * sps->minTbW + (x >> sps->log2MinTb))];
    }
    int tileOf(int x, int y) const {
        const int rs = (y >> sps->log2Ctb) * sps->picWCtb + (x >> sps->log2Ctb);
        return layout->tileId[static_cast<std::size_t>(layout->rsToTs[static_cast<std::size_t>(rs)])];
    }
    // 6.4.1: the z-scan availability of (xN, yN) for the block at (xC, yC).
    bool available(int xC, int yC, int xN, int yN) const {
        if (xN < 0 || yN < 0 || xN >= sps->width || yN >= sps->height) return false;
        // (the tile first: another thread may be decoding a different tile)
        if (tileOf(xN, yN) != tileOf(xC, yC)) return false;
        if (minTbZs(xN, yN) > minTbZs(xC, yC)) return false;
        const Blk& n = at(xN, yN);
        if (n.slice < 0) return false;
        const Blk& c = at(xC, yC);
        // (c.slice is set once the current CTB is started)
        return slices[static_cast<std::size_t>(n.slice)].sliceAddrRs == slices[static_cast<std::size_t>(c.slice)].sliceAddrRs;
    }
};

// The in-loop filters of a decoded picture (HevcFilter.cpp): the deblocking
// filter (8.7.2), then sample adaptive offset (8.7.3).
void deblockPicture(PicContext& pic);
void saoPicture(PicContext& pic);

struct SliceCtx {
    SliceHeader sh;
    int sliceIdx = 0;
    RefPic refs[2][16];
    bool noBackwardPred = true;  // no reference after the current picture (8.5.3.2.9)
};

class CtuDecoder {
public:
    CtuDecoder(PicContext& pic, const SliceCtx& sl);
    // Decodes the substream starting at CTB ctbAddrTs: until the end of the
    // slice segment (returns true and sets endOfSlice) or of the substream.
    // `contexts` (if not null) are the context variables to start from;
    // wpp receives the contexts after the second CTB of each row.
    bool decodeSubstream(const std::uint8_t* data, std::size_t size, std::size_t bitPos, int& ctbAddrTs,
                         bool& endOfSlice, const std::uint8_t* contexts, std::vector<std::uint8_t>* wppStore,
                         std::size_t* endBitPos);
    const std::uint8_t* contexts() const { return cabac_.state; }
    void initContexts() { cabac_.initContexts(sl_.sh.type, sl_.sh.cabacInit, sl_.sh.sliceQpY); }
    void setContexts(const std::uint8_t* s) { std::memcpy(cabac_.state, s, CTX_COUNT); }
    bool error() const { return error_; }
    int ctbs() const { return ctbs_; }  // CTBs decoded

    // used by HevcInter.cpp
    PicContext& pic_;
    const SliceCtx& sl_;
    const Sps& sps_;
    const Pps& pps_;

private:
    Cabac cabac_;
    bool error_ = false;
    int ctbs_ = 0;
    // CU state
    int qpY_ = 26, qpYPrev_ = 26;
    bool isCuQpDeltaCoded_ = false;
    int cuQpDeltaVal_ = 0;
    bool cuTransquantBypass_ = false;
    bool firstQgInCtbRowOrTile_ = true;
    int qgX_ = -1, qgY_ = -1;
    bool mergeFlag2Nx2N_ = false;
    int cuIpm_[4] = {1, 1, 1, 1};
    int cuChromaMode_ = 1;
    // scratch
    int coeff_[32 * 32];
    std::int16_t resid_[32 * 32];
    std::int16_t predL0_[64 * 64], predL1_[64 * 64];

    void ctu(int ctbAddrRs, int ctbAddrTs);
    void sao(int rx, int ry, int ctbAddrRs, int ctbAddrTs);
    void codingQuadtree(int x0, int y0, int log2CbSize, int depth);
    void codingUnit(int x0, int y0, int log2CbSize);
    void predictionUnit(int xCb, int yCb, int nCbS, int x0, int y0, int w, int h, int partIdx, int partMode, MvField& out,
                        bool skip);
    void transformTree(int x0, int y0, int xBase, int yBase, int xCb, int yCb, int log2CbSize, int log2Size, int depth,
                       int blkIdx, int maxDepth, bool intraSplit, bool interSplit, bool intra, int parentCbfCb,
                       int parentCbfCr, const int* ipmCb4);
    void transformUnit(int x0, int y0, int xBase, int yBase, int xCb, int yCb, int log2CbSize, int log2Size, int depth,
                       int blkIdx, bool cbfLuma, int cbfCb, int cbfCr, bool intra);
    void residual(int x0, int y0, int log2Size, int cIdx, bool intra, int predModeIntra);
    void decodeCuQpDelta();
    void setQpY(int xCb, int yCb, int log2CbSize);
    int chromaQp(int cIdx) const;
    void intraPredict(int x0, int y0, int log2Size, int cIdx, int mode);
    void pcmSamples(int x0, int y0, int log2CbSize);
    void markCu(int x0, int y0, int log2CbSize, std::uint16_t flags, int depth);
    void markTuEdges(int x0, int y0, int log2Size, bool codedLuma);
    void transformSkip4(int log2Size, int bd);

public:  // HevcInter.cpp
    void deriveMerge(int xCb, int yCb, int nCbS, int xPb, int yPb, int w, int h, int partIdx, int partMode, int mergeIdx,
                     MvField& out);
    void deriveAmvp(int xCb, int yCb, int nCbS, int xPb, int yPb, int w, int h, int partIdx, int X, int refIdx,
                    std::int16_t mvp[2], int mvpFlag);
    bool temporalMv(int xPb, int yPb, int w, int h, int X, int refIdx, std::int16_t mv[2]);
    bool availablePb(int xCb, int yCb, int nCbS, int xPb, int yPb, int w, int h, int partIdx, int xN, int yN) const;
    void predictInter(int xPb, int yPb, int w, int h, const MvField& mf);
};

}  // namespace hevc
}  // namespace dtv

#endif
