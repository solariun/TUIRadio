// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/HevcSlice.cpp
//  Layer:  Library libtuiradio-dtv (internal)
//
//  What this file does
//  -------------------
//  HEVC slice segment data (ITU-T H.265 7.3.8 with the binarizations and
//  context selection of 9.3.3 / 9.3.4.2) and the reconstruction that goes
//  with it: coding tree units with their SAO parameters, the coding
//  quadtree, coding units (skip, intra with the most probable modes, inter
//  with merge / AMVP, PCM, transquant bypass), the transform tree and units
//  with cu_qp_delta and the QP prediction of 8.6.1, residual coding (last
//  position, coded sub-blocks, significance, greater-1 / greater-2, Rice
//  remainders, sign hiding), scaling (8.6.2-3 with scaling lists) and the
//  inverse transforms, intra prediction with reference sample substitution
//  (8.4.4.2.2).  It also records what the loop filters need (edges, QPs,
//  coded blocks) and the motion of every 4x4 block.
// ============================================================================
#include "HevcDecoder.h"

#include <algorithm>
#include <cstdlib>

namespace dtv {
namespace hevc {

namespace {

enum PartMode { Part2Nx2N = 0, Part2NxN = 1, PartNx2N = 2, PartNxN = 3, Part2NxnU = 4, Part2NxnD = 5, PartnLx2N = 6, PartnRx2N = 7 };

const int kLevelScale[6] = {40, 45, 51, 57, 64, 72};
const int kChromaQpTable[14] = {29, 30, 31, 32, 33, 33, 34, 34, 35, 35, 36, 36, 37, 37};  // qPi 30..43
const std::uint8_t kCtxIdxMap[16] = {0, 1, 4, 5, 2, 3, 4, 5, 6, 6, 8, 8, 7, 7, 8, 8};

// Scan orders (6.5.3-6.5.5): [log2 size - 0 .. 3][scanIdx][position] -> (x, y).
struct Scans {
    std::uint8_t xy[4][3][64][2];  // block sizes 1, 2, 4, 8 (log2 0..3)
    Scans() {
        for (int lg = 0; lg < 4; ++lg) {
            const int n = 1 << lg;
            // diagonal up-right
            int i = 0, x = 0, y = 0;
            bool stop = false;
            while (!stop) {
                while (y >= 0) {
                    if (x < n && y < n) {
                        xy[lg][0][i][0] = static_cast<std::uint8_t>(x);
                        xy[lg][0][i][1] = static_cast<std::uint8_t>(y);
                        ++i;
                    }
                    --y;
                    ++x;
                }
                y = x;
                x = 0;
                if (i >= n * n) stop = true;
            }
            for (int k = 0; k < n * n; ++k) {
                xy[lg][1][k][0] = static_cast<std::uint8_t>(k % n);  // horizontal
                xy[lg][1][k][1] = static_cast<std::uint8_t>(k / n);
                xy[lg][2][k][0] = static_cast<std::uint8_t>(k / n);  // vertical
                xy[lg][2][k][1] = static_cast<std::uint8_t>(k % n);
            }
        }
    }
};
const Scans& scans() {
    static const Scans s;
    return s;
}

inline int chromaQpMap(int qPi) {
    if (qPi < 30) return qPi;
    if (qPi > 43) return qPi - 6;
    return kChromaQpTable[qPi - 30];
}

}  // namespace

CtuDecoder::CtuDecoder(PicContext& pic, const SliceCtx& sl) : pic_(pic), sl_(sl), sps_(*pic.sps), pps_(*pic.pps) {}

// ------------------------------------------------------------- substreams --

bool CtuDecoder::decodeSubstream(const std::uint8_t* data, std::size_t size, std::size_t bitPos, int& ctbAddrTs,
                                 bool& endOfSlice, const std::uint8_t* contexts, std::vector<std::uint8_t>* wppStore,
                                 std::size_t* endBitPos) {
    const Layout& L = *pic_.layout;
    const int W = sps_.picWCtb;
    cabac_.start(data, size, bitPos);
    if (contexts) setContexts(contexts);
    else initContexts();
    qpYPrev_ = sl_.sh.sliceQpY;
    firstQgInCtbRowOrTile_ = true;
    endOfSlice = false;
    for (;;) {
        if (ctbAddrTs >= sps_.picSizeCtb) {
            error_ = true;
            return false;
        }
        const int rs = L.tsToRs[static_cast<std::size_t>(ctbAddrTs)];
        ctu(rs, ctbAddrTs);
        if (cabac_.over || error_) {
            error_ = true;
            return false;
        }
        ++ctbs_;
        // WPP: the contexts after the second CTB of a row (in its tile)
        if (wppStore && pps_.entropySync) {
            const int col = rs % W;
            const int tileCol0 = L.colBd[static_cast<std::size_t>(L.ctbTileCol[static_cast<std::size_t>(rs)])];
            if (col == tileCol0 + 1 || (col == tileCol0 && L.colBd[static_cast<std::size_t>(L.ctbTileCol[static_cast<std::size_t>(rs)]) + 1] - tileCol0 == 1))
                wppStore->assign(cabac_.state, cabac_.state + CTX_COUNT);
        }
        const int end = cabac_.terminate();
        ++ctbAddrTs;
        if (end) {
            endOfSlice = true;
            if (endBitPos) *endBitPos = cabac_.alignedAfterTerminate();
            return true;
        }
        if (ctbAddrTs >= sps_.picSizeCtb) {
            error_ = true;
            return false;
        }
        const int nextRs = L.tsToRs[static_cast<std::size_t>(ctbAddrTs)];
        const bool newTile = pps_.tiles && L.tileId[static_cast<std::size_t>(ctbAddrTs)] != L.tileId[static_cast<std::size_t>(ctbAddrTs - 1)];
        const bool newRow = pps_.entropySync &&
                            (nextRs % W == L.colBd[static_cast<std::size_t>(L.ctbTileCol[static_cast<std::size_t>(nextRs)])] || newTile);
        if (newTile || newRow) {
            cabac_.terminate();  // end_of_subset_one_bit (1)
            if (endBitPos) *endBitPos = cabac_.alignedAfterTerminate();
            return true;
        }
    }
}

// ------------------------------------------------------------------- CTU --

void CtuDecoder::ctu(int ctbAddrRs, int ctbAddrTs) {
    const int W = sps_.picWCtb;
    const int rx = ctbAddrRs % W, ry = ctbAddrRs / W;
    const int x0 = rx << sps_.log2Ctb, y0 = ry << sps_.log2Ctb;
    // the CTB belongs to this slice from now on
    pic_.ctbSlice[static_cast<std::size_t>(ctbAddrRs)] = static_cast<std::int16_t>(sl_.sliceIdx);
    const int x1 = std::min(x0 + sps_.ctbSize, pic_.blkW * 4), y1 = std::min(y0 + sps_.ctbSize, pic_.blkH * 4);
    for (int y = y0; y < y1; y += 4)
        for (int x = x0; x < x1; x += 4) {
            Blk& b = pic_.at(x, y);
            std::memset(&b, 0, sizeof b);
            b.slice = static_cast<std::int16_t>(sl_.sliceIdx);
            b.refIdx[0] = b.refIdx[1] = -1;
        }
    SaoParams& sp = pic_.sao[static_cast<std::size_t>(ctbAddrRs)];
    std::memset(&sp, 0, sizeof sp);
    if (sl_.sh.saoLuma || sl_.sh.saoChroma) sao(rx, ry, ctbAddrRs, ctbAddrTs);
    codingQuadtree(x0, y0, sps_.log2Ctb, 0);
}

void CtuDecoder::sao(int rx, int ry, int ctbAddrRs, int ctbAddrTs) {
    const Layout& L = *pic_.layout;
    const int W = sps_.picWCtb;
    SaoParams& sp = pic_.sao[static_cast<std::size_t>(ctbAddrRs)];
    bool mergeLeft = false, mergeUp = false;
    if (rx > 0) {
        const bool inSlice = ctbAddrRs - 1 >= sl_.sh.sliceAddrRs;
        const bool inTile = L.tileId[static_cast<std::size_t>(ctbAddrTs)] == L.tileId[static_cast<std::size_t>(L.rsToTs[static_cast<std::size_t>(ctbAddrRs - 1)])];
        if (inSlice && inTile) mergeLeft = cabac_.decision(CTX_SAO_MERGE);
    }
    if (ry > 0 && !mergeLeft) {
        const int up = ctbAddrRs - W;
        const bool inSlice = up >= sl_.sh.sliceAddrRs;
        const bool inTile = L.tileId[static_cast<std::size_t>(ctbAddrTs)] == L.tileId[static_cast<std::size_t>(L.rsToTs[static_cast<std::size_t>(up)])];
        if (inSlice && inTile) mergeUp = cabac_.decision(CTX_SAO_MERGE);
    }
    if (mergeLeft) {
        sp = pic_.sao[static_cast<std::size_t>(ctbAddrRs - 1)];
        return;
    }
    if (mergeUp) {
        sp = pic_.sao[static_cast<std::size_t>(ctbAddrRs - W)];
        return;
    }
    for (int c = 0; c < 3; ++c) {
        if ((c == 0 && !sl_.sh.saoLuma) || (c > 0 && !sl_.sh.saoChroma)) {
            sp.type[c] = 0;
            continue;
        }
        if (c == 2) {
            sp.type[2] = sp.type[1];
            sp.eoClass[2] = sp.eoClass[1];
        } else {
            int t = 0;
            if (cabac_.decision(CTX_SAO_TYPE)) t = cabac_.bypass() ? 2 : 1;
            sp.type[c] = static_cast<std::uint8_t>(t);
        }
        if (!sp.type[c]) continue;
        const int bd = c ? sps_.bitDepthC : sps_.bitDepth;
        const int cMax = (1 << (std::min(bd, 10) - 5)) - 1;
        int abs[4];
        for (int i = 0; i < 4; ++i) {
            int v = 0;
            while (v < cMax && cabac_.bypass()) ++v;
            abs[i] = v;
        }
        const int scale = 0;  // log2SaoOffsetScale (range extensions only)
        if (sp.type[c] == 1) {
            for (int i = 0; i < 4; ++i)
                if (abs[i] && cabac_.bypass()) abs[i] = -abs[i];
            sp.bandPos[c] = static_cast<std::uint8_t>(cabac_.bypassBits(5));
            for (int i = 0; i < 4; ++i) sp.offset[c][i] = static_cast<std::int8_t>(abs[i] << scale);
        } else {
            sp.offset[c][0] = static_cast<std::int8_t>(abs[0] << scale);
            sp.offset[c][1] = static_cast<std::int8_t>(abs[1] << scale);
            sp.offset[c][2] = static_cast<std::int8_t>(-(abs[2] << scale));
            sp.offset[c][3] = static_cast<std::int8_t>(-(abs[3] << scale));
            if (c == 0) sp.eoClass[0] = static_cast<std::uint8_t>(cabac_.bypassBits(2));
            if (c == 1) sp.eoClass[1] = static_cast<std::uint8_t>(cabac_.bypassBits(2));
        }
    }
}

// --------------------------------------------------------------- quadtree --

void CtuDecoder::codingQuadtree(int x0, int y0, int log2CbSize, int depth) {
    if (error_ || cabac_.over) {
        error_ = true;
        return;
    }
    const int size = 1 << log2CbSize;
    bool split;
    if (x0 + size <= sps_.width && y0 + size <= sps_.height && log2CbSize > sps_.log2MinCb) {
        int inc = 0;
        if (pic_.available(x0, y0, x0 - 1, y0) && pic_.at(x0 - 1, y0).ctDepth > depth) ++inc;
        if (pic_.available(x0, y0, x0, y0 - 1) && pic_.at(x0, y0 - 1).ctDepth > depth) ++inc;
        split = cabac_.decision(CTX_SPLIT_CU + inc);
    } else {
        split = log2CbSize > sps_.log2MinCb;
    }
    if (pps_.cuQpDeltaEnabled && log2CbSize >= sps_.log2Ctb - pps_.diffCuQpDeltaDepth) {
        isCuQpDeltaCoded_ = false;
        cuQpDeltaVal_ = 0;
    }
    if (split) {
        const int h = size >> 1;
        codingQuadtree(x0, y0, log2CbSize - 1, depth + 1);
        if (x0 + h < sps_.width) codingQuadtree(x0 + h, y0, log2CbSize - 1, depth + 1);
        if (y0 + h < sps_.height) codingQuadtree(x0, y0 + h, log2CbSize - 1, depth + 1);
        if (x0 + h < sps_.width && y0 + h < sps_.height) codingQuadtree(x0 + h, y0 + h, log2CbSize - 1, depth + 1);
    } else {
        codingUnit(x0, y0, log2CbSize);
    }
}

// The QP of a new quantization group (8.6.1): from its left and upper
// neighbours inside the CTB, else from the previous QG's.
void CtuDecoder::setQpY(int xCb, int yCb, int log2CbSize) {
    (void)log2CbSize;
    const int qgMask = ~((1 << (sps_.log2Ctb - pps_.diffCuQpDeltaDepth)) - 1);
    const int xQg = xCb & qgMask, yQg = yCb & qgMask;
    if (xQg != qgX_ || yQg != qgY_) {
        // a new quantization group: qPY_PREV is the last CU's QpY (qpY_),
        // or SliceQpY at the start of a slice, tile or WPP row
        if (firstQgInCtbRowOrTile_) {
            qpYPrev_ = sl_.sh.sliceQpY;
            firstQgInCtbRowOrTile_ = false;
        } else {
            qpYPrev_ = qpY_;
        }
        qgX_ = xQg;
        qgY_ = yQg;
    }
    const int ctbMask = ~((1 << sps_.log2Ctb) - 1);
    int qpA = qpYPrev_, qpB = qpYPrev_;
    if (xQg - 1 >= 0 && ((xQg - 1) & ctbMask) == (xQg & ctbMask) && pic_.available(xCb, yCb, xQg - 1, yQg)) qpA = pic_.at(xQg - 1, yQg).qp;
    if (yQg - 1 >= 0 && ((yQg - 1) & ctbMask) == (yQg & ctbMask) && pic_.available(xCb, yCb, xQg, yQg - 1)) qpB = pic_.at(xQg, yQg - 1).qp;
    const int pred = (qpA + qpB + 1) >> 1;
    const int off = 6 * (sps_.bitDepth - 8);
    qpY_ = ((pred + cuQpDeltaVal_ + 52 + 2 * off) % (52 + off)) - off;
}

int CtuDecoder::chromaQp(int cIdx) const {
    const int offC = 6 * (sps_.bitDepthC - 8);
    const int qPi = clip3(-offC, 57, qpY_ + (cIdx == 1 ? pps_.cbQpOffset + sl_.sh.cbQpOffset : pps_.crQpOffset + sl_.sh.crQpOffset));
    return (sps_.chromaFormat == 1 ? chromaQpMap(qPi) : std::min(qPi, 51)) + offC;
}

void CtuDecoder::markCu(int x0, int y0, int log2CbSize, std::uint16_t flags, int depth) {
    const int n = 1 << log2CbSize;
    const int x1 = std::min(x0 + n, sps_.width), y1 = std::min(y0 + n, sps_.height);
    for (int y = y0; y < y1; y += 4)
        for (int x = x0; x < x1; x += 4) {
            Blk& b = pic_.at(x, y);
            b.flags = static_cast<std::uint16_t>((b.flags & (BlkTuEdgeV | BlkTuEdgeH | BlkPuEdgeV | BlkPuEdgeH | BlkCodedLuma)) | flags);
            b.ctDepth = static_cast<std::uint8_t>(depth);
            b.qp = static_cast<std::int8_t>(qpY_);
        }
    // CU edges are both transform and prediction block edges
    for (int y = y0; y < y1; y += 4) pic_.at(x0, y).flags |= BlkTuEdgeV | BlkPuEdgeV;
    for (int x = x0; x < x1; x += 4) pic_.at(x, y0).flags |= BlkTuEdgeH | BlkPuEdgeH;
}

void CtuDecoder::markTuEdges(int x0, int y0, int log2Size, bool codedLuma) {
    const int n = 1 << log2Size;
    const int x1 = std::min(x0 + n, sps_.width), y1 = std::min(y0 + n, sps_.height);
    for (int y = y0; y < y1; y += 4) pic_.at(x0, y).flags |= BlkTuEdgeV;
    for (int x = x0; x < x1; x += 4) pic_.at(x, y0).flags |= BlkTuEdgeH;
    if (codedLuma)
        for (int y = y0; y < y1; y += 4)
            for (int x = x0; x < x1; x += 4) pic_.at(x, y).flags |= BlkCodedLuma;
}

// ------------------------------------------------------------ coding unit --

void CtuDecoder::codingUnit(int x0, int y0, int log2CbSize) {
    const SliceHeader& sh = sl_.sh;
    const int nCbS = 1 << log2CbSize;
    const int depth = sps_.log2Ctb - log2CbSize;
    cuTransquantBypass_ = false;
    if (pps_.transquantBypass) cuTransquantBypass_ = cabac_.decision(CTX_TRANSQUANT_BYPASS);
    setQpY(x0, y0, log2CbSize);  // (with CuQpDeltaVal so far; updated when a delta is coded)
    bool skip = false;
    if (sh.type != SliceI) {
        int inc = 0;
        if (pic_.available(x0, y0, x0 - 1, y0) && (pic_.at(x0 - 1, y0).flags & BlkSkip)) ++inc;
        if (pic_.available(x0, y0, x0, y0 - 1) && (pic_.at(x0, y0 - 1).flags & BlkSkip)) ++inc;
        skip = cabac_.decision(CTX_SKIP + inc);
    }
    std::uint16_t extra = cuTransquantBypass_ ? static_cast<std::uint16_t>(BlkBypass | BlkNoFilter) : 0;
    if (skip) {
        markCu(x0, y0, log2CbSize, static_cast<std::uint16_t>(BlkSkip | extra), depth);
        MvField mf;
        predictionUnit(x0, y0, nCbS, x0, y0, nCbS, nCbS, 0, Part2Nx2N, mf, true);
        markCu(x0, y0, log2CbSize, static_cast<std::uint16_t>(BlkSkip | extra), depth);  // (QP final)
        return;
    }
    bool intra = sh.type == SliceI;
    if (sh.type != SliceI) intra = cabac_.decision(CTX_PRED_MODE);
    int partMode = Part2Nx2N;
    if (!intra || log2CbSize == sps_.log2MinCb) {
        // part_mode (Table 9-43, contexts as 9.3.4.2.2)
        if (cabac_.decision(CTX_PART_MODE)) {
            partMode = Part2Nx2N;
        } else if (intra) {
            partMode = PartNxN;
        } else if (log2CbSize == sps_.log2MinCb) {
            if (cabac_.decision(CTX_PART_MODE + 1)) partMode = Part2NxN;
            else if (log2CbSize == 3) partMode = PartNx2N;
            else partMode = cabac_.decision(CTX_PART_MODE + 2) ? PartNx2N : PartNxN;
        } else if (!sps_.amp) {
            partMode = cabac_.decision(CTX_PART_MODE + 1) ? Part2NxN : PartNx2N;
        } else if (cabac_.decision(CTX_PART_MODE + 1)) {
            if (cabac_.decision(CTX_PART_MODE + 3)) partMode = Part2NxN;
            else partMode = cabac_.bypass() ? Part2NxnD : Part2NxnU;
        } else {
            if (cabac_.decision(CTX_PART_MODE + 3)) partMode = PartNx2N;
            else partMode = cabac_.bypass() ? PartnRx2N : PartnLx2N;
        }
    }
    markCu(x0, y0, log2CbSize, static_cast<std::uint16_t>((intra ? BlkIntra : 0) | extra), depth);
    bool pcm = false;
    int ipm[4] = {1, 1, 1, 1};
    int chromaMode = 1;
    if (intra) {
        if (partMode == Part2Nx2N && sps_.pcm && log2CbSize >= sps_.log2MinPcm && log2CbSize <= sps_.log2MaxPcm)
            pcm = cabac_.terminate();
        if (pcm) {
            pcmSamples(x0, y0, log2CbSize);
            markCu(x0, y0, log2CbSize,
                   static_cast<std::uint16_t>(BlkIntra | BlkPcm | extra | (sps_.pcmLoopFilterDisabled ? BlkNoFilter : 0)), depth);
            for (int y = y0; y < std::min(y0 + nCbS, sps_.height); y += 4)
                for (int x = x0; x < std::min(x0 + nCbS, sps_.width); x += 4) pic_.at(x, y).ipm = 1;
            return;
        }
        const int nParts = partMode == PartNxN ? 4 : 1;
        const int pb = partMode == PartNxN ? nCbS / 2 : nCbS;
        int prev[4], mpmIdx[4], rem[4];
        for (int i = 0; i < nParts; ++i) prev[i] = cabac_.decision(CTX_PREV_INTRA);
        for (int i = 0; i < nParts; ++i) {
            if (prev[i]) {
                mpmIdx[i] = 0;
                if (cabac_.bypass()) mpmIdx[i] = cabac_.bypass() ? 2 : 1;
            } else {
                rem[i] = static_cast<int>(cabac_.bypassBits(5));
            }
        }
        for (int i = 0; i < nParts; ++i) {
            const int xPb = x0 + (i & 1) * pb, yPb = y0 + (i >> 1) * pb;
            // 8.4.2: candidates from the left and above
            int candA = 1, candB = 1;
            if (pic_.available(xPb, yPb, xPb - 1, yPb)) {
                const Blk& a = pic_.at(xPb - 1, yPb);
                if ((a.flags & BlkIntra) && !(a.flags & BlkPcm)) candA = a.ipm;
            }
            if (pic_.available(xPb, yPb, xPb, yPb - 1) && ((yPb - 1) >> sps_.log2Ctb) == (yPb >> sps_.log2Ctb)) {
                const Blk& b = pic_.at(xPb, yPb - 1);
                if ((b.flags & BlkIntra) && !(b.flags & BlkPcm)) candB = b.ipm;
            }
            int list[3];
            if (candA == candB) {
                if (candA < 2) {
                    list[0] = 0, list[1] = 1, list[2] = 26;
                } else {
                    list[0] = candA;
                    list[1] = 2 + ((candA + 29) % 32);
                    list[2] = 2 + ((candA - 2 + 1) % 32);
                }
            } else {
                list[0] = candA, list[1] = candB;
                list[2] = (candA != 0 && candB != 0) ? 0 : (candA != 1 && candB != 1) ? 1 : 26;
            }
            int mode;
            if (prev[i]) {
                mode = list[mpmIdx[i]];
            } else {
                std::sort(list, list + 3);
                mode = rem[i];
                for (int k = 0; k < 3; ++k)
                    if (mode >= list[k]) ++mode;
            }
            ipm[i] = mode;
            for (int y = yPb; y < std::min(yPb + pb, sps_.height); y += 4)
                for (int x = xPb; x < std::min(xPb + pb, sps_.width); x += 4) pic_.at(x, y).ipm = static_cast<std::uint8_t>(mode);
        }
        // intra_chroma_pred_mode (4:2:0: one per CU)
        int icpm = 4;
        if (cabac_.decision(CTX_CHROMA_PRED)) icpm = static_cast<int>(cabac_.bypassBits(2));
        const int X = ipm[0];
        if (icpm == 4) {
            chromaMode = X;
        } else {
            static const int modes[4] = {0, 26, 10, 1};
            chromaMode = modes[icpm] == X ? 34 : modes[icpm];
        }
    } else {
        MvField mf;
        const int h2 = nCbS / 2, q = nCbS / 4;
        switch (partMode) {
        case Part2Nx2N: predictionUnit(x0, y0, nCbS, x0, y0, nCbS, nCbS, 0, partMode, mf, false); break;
        case Part2NxN:
            predictionUnit(x0, y0, nCbS, x0, y0, nCbS, h2, 0, partMode, mf, false);
            predictionUnit(x0, y0, nCbS, x0, y0 + h2, nCbS, h2, 1, partMode, mf, false);
            break;
        case PartNx2N:
            predictionUnit(x0, y0, nCbS, x0, y0, h2, nCbS, 0, partMode, mf, false);
            predictionUnit(x0, y0, nCbS, x0 + h2, y0, h2, nCbS, 1, partMode, mf, false);
            break;
        case Part2NxnU:
            predictionUnit(x0, y0, nCbS, x0, y0, nCbS, q, 0, partMode, mf, false);
            predictionUnit(x0, y0, nCbS, x0, y0 + q, nCbS, nCbS * 3 / 4, 1, partMode, mf, false);
            break;
        case Part2NxnD:
            predictionUnit(x0, y0, nCbS, x0, y0, nCbS, nCbS * 3 / 4, 0, partMode, mf, false);
            predictionUnit(x0, y0, nCbS, x0, y0 + nCbS * 3 / 4, nCbS, q, 1, partMode, mf, false);
            break;
        case PartnLx2N:
            predictionUnit(x0, y0, nCbS, x0, y0, q, nCbS, 0, partMode, mf, false);
            predictionUnit(x0, y0, nCbS, x0 + q, y0, nCbS * 3 / 4, nCbS, 1, partMode, mf, false);
            break;
        case PartnRx2N:
            predictionUnit(x0, y0, nCbS, x0, y0, nCbS * 3 / 4, nCbS, 0, partMode, mf, false);
            predictionUnit(x0, y0, nCbS, x0 + nCbS * 3 / 4, y0, q, nCbS, 1, partMode, mf, false);
            break;
        default:  // NxN
            predictionUnit(x0, y0, nCbS, x0, y0, h2, h2, 0, partMode, mf, false);
            predictionUnit(x0, y0, nCbS, x0 + h2, y0, h2, h2, 1, partMode, mf, false);
            predictionUnit(x0, y0, nCbS, x0, y0 + h2, h2, h2, 2, partMode, mf, false);
            predictionUnit(x0, y0, nCbS, x0 + h2, y0 + h2, h2, h2, 3, partMode, mf, false);
            break;
        }
    }
    bool rqtRootCbf = true;
    if (!intra && !(partMode == Part2Nx2N && mergeFlag2Nx2N_)) rqtRootCbf = cabac_.decision(CTX_RQT_ROOT_CBF);
    if (rqtRootCbf) {
        const bool intraSplit = intra && partMode == PartNxN;
        const int maxDepth = intra ? sps_.maxTrDepthIntra + (intraSplit ? 1 : 0) : sps_.maxTrDepthInter;
        const bool interSplit = sps_.maxTrDepthInter == 0 && !intra && partMode != Part2Nx2N;
        int ipmC[4] = {chromaMode, chromaMode, chromaMode, chromaMode};
        (void)ipm;
        cuIpm_[0] = ipm[0], cuIpm_[1] = ipm[1], cuIpm_[2] = ipm[2], cuIpm_[3] = ipm[3];
        cuChromaMode_ = chromaMode;
        transformTree(x0, y0, x0, y0, x0, y0, log2CbSize, log2CbSize, 0, 0, maxDepth, intraSplit, interSplit, intra, 1, 1, ipmC);
    } else if (intra) {
        // (rqt_root_cbf is always 1 for intra)
    }
    markCu(x0, y0, log2CbSize, static_cast<std::uint16_t>((intra ? BlkIntra : 0) | extra), depth);  // the final QpY
}

// ---------------------------------------------------------- prediction unit --

void CtuDecoder::predictionUnit(int xCb, int yCb, int nCbS, int x0, int y0, int w, int h, int partIdx, int partMode,
                                MvField& mf, bool skip) {
    const SliceHeader& sh = sl_.sh;
    bool merge = skip;
    int mergeIdx = 0;
    if (!skip) merge = cabac_.decision(CTX_MERGE_FLAG);
    if (partIdx == 0) mergeFlag2Nx2N_ = merge;
    if (merge) {
        if (sh.maxNumMergeCand > 1) {
            if (cabac_.decision(CTX_MERGE_IDX)) {
                mergeIdx = 1;
                while (mergeIdx < sh.maxNumMergeCand - 1 && cabac_.bypass()) ++mergeIdx;
            }
        }
        deriveMerge(xCb, yCb, nCbS, x0, y0, w, h, partIdx, partMode, mergeIdx, mf);
    } else {
        int interPredIdc = 0;  // 0 L0, 1 L1, 2 BI
        if (sh.type == SliceB) {
            if (w + h != 12) {
                const int depth = sps_.log2Ctb - ceilLog2(static_cast<unsigned>(nCbS));
                if (cabac_.decision(CTX_INTER_PRED + depth)) interPredIdc = 2;
                else interPredIdc = cabac_.decision(CTX_INTER_PRED + 4);
            } else {
                interPredIdc = cabac_.decision(CTX_INTER_PRED + 4);
            }
        }
        int mvd[2][2] = {{0, 0}, {0, 0}};
        int refIdx[2] = {-1, -1};
        int mvpFlag[2] = {0, 0};
        for (int X = 0; X < 2; ++X) {
            if ((X == 0 && interPredIdc == 1) || (X == 1 && interPredIdc == 0)) continue;
            int r = 0;
            const int n = sh.numRefIdx[X];
            if (n > 1) {
                if (cabac_.decision(CTX_REF_IDX)) {
                    r = 1;
                    if (n > 2) {
                        if (cabac_.decision(CTX_REF_IDX + 1)) {
                            r = 2;
                            while (r < n - 1 && cabac_.bypass()) ++r;
                        }
                    }
                }
            }
            refIdx[X] = r;
            if (X == 1 && sh.mvdL1Zero && interPredIdc == 2) {
                mvd[1][0] = mvd[1][1] = 0;
            } else {
                // mvd_coding
                const int g0x = cabac_.decision(CTX_MVD_GT0), g0y = cabac_.decision(CTX_MVD_GT0);
                const int g1x = g0x ? cabac_.decision(CTX_MVD_GT1) : 0;
                const int g1y = g0y ? cabac_.decision(CTX_MVD_GT1) : 0;
                for (int c = 0; c < 2; ++c) {
                    const int g0 = c ? g0y : g0x, g1 = c ? g1y : g1x;
                    if (!g0) continue;
                    int abs = 1;
                    if (g1) {
                        // EG1
                        int k = 1, v = 0;
                        while (cabac_.bypass()) {
                            v += 1 << k;
                            if (++k > 30) {
                                error_ = true;
                                break;
                            }
                        }
                        v += static_cast<int>(cabac_.bypassBits(k));
                        abs = v + 2;
                    }
                    mvd[X][c] = cabac_.bypass() ? -abs : abs;
                }
            }
            mvpFlag[X] = cabac_.decision(CTX_MVP_FLAG);
        }
        mf.predFlags = 0;
        mf.refIdx[0] = mf.refIdx[1] = -1;
        std::memset(mf.mv, 0, sizeof mf.mv);
        for (int X = 0; X < 2; ++X) {
            if (refIdx[X] < 0) continue;
            std::int16_t mvp[2];
            deriveAmvp(xCb, yCb, nCbS, x0, y0, w, h, partIdx, X, refIdx[X], mvp, mvpFlag[X]);
            for (int c = 0; c < 2; ++c) {
                const int u = (mvp[c] + mvd[X][c] + 65536) & 0xFFFF;
                mf.mv[X][c] = static_cast<std::int16_t>(u >= 32768 ? u - 65536 : u);
            }
            mf.refIdx[X] = static_cast<std::int8_t>(refIdx[X]);
            mf.predFlags |= static_cast<std::uint8_t>(1 << X);
        }
    }
    // clamp to the lists (a broken stream must not index past them)
    for (int X = 0; X < 2; ++X)
        if ((mf.predFlags >> X) & 1)
            if (mf.refIdx[X] < 0 || mf.refIdx[X] >= std::max(1, sh.numRefIdx[X])) mf.refIdx[X] = 0;
    if (sh.type == SliceP) mf.predFlags &= 1;
    if (!mf.predFlags) {
        mf.predFlags = 1;
        mf.refIdx[0] = 0;
    }
    // store the motion
    const int x1 = std::min(x0 + w, sps_.width), y1 = std::min(y0 + h, sps_.height);
    for (int y = y0; y < y1; y += 4)
        for (int x = x0; x < x1; x += 4) {
            Blk& b = pic_.at(x, y);
            std::memcpy(b.mv, mf.mv, sizeof b.mv);
            b.refIdx[0] = mf.refIdx[0];
            b.refIdx[1] = mf.refIdx[1];
            b.predFlags = mf.predFlags;
        }
    for (int y = y0; y < y1; y += 4) pic_.at(x0, y).flags |= BlkPuEdgeV;
    for (int x = x0; x < x1; x += 4) pic_.at(x, y0).flags |= BlkPuEdgeH;
    predictInter(x0, y0, w, h, mf);
}

// ---------------------------------------------------------- transform tree --

void CtuDecoder::transformTree(int x0, int y0, int xBase, int yBase, int xCb, int yCb, int log2CbSize, int log2Size, int depth,
                               int blkIdx, int maxDepth, bool intraSplit, bool interSplit, bool intra, int parentCbfCb,
                               int parentCbfCr, const int* ipmC) {
    (void)ipmC;
    if (error_ || cabac_.over) {
        error_ = true;
        return;
    }
    bool split;
    if (log2Size <= sps_.log2MaxTb && log2Size > sps_.log2MinTb && depth < maxDepth && !(intraSplit && depth == 0))
        split = cabac_.decision(CTX_SPLIT_TRANSFORM + 5 - log2Size);
    else
        split = log2Size > sps_.log2MaxTb || (intraSplit && depth == 0) || (interSplit && depth == 0);
    int cbfCb = 0, cbfCr = 0;
    if (log2Size > 2 && sps_.chromaFormat != 0) {
        if (depth == 0 || parentCbfCb) cbfCb = cabac_.decision(CTX_CBF_CHROMA + depth);
        if (depth == 0 || parentCbfCr) cbfCr = cabac_.decision(CTX_CBF_CHROMA + depth);
    } else if (log2Size == 2) {
        // 4x4 luma: the chroma flags are the parent's (chroma of the 8x8 at blkIdx 3)
        cbfCb = parentCbfCb;
        cbfCr = parentCbfCr;
    }
    if (split) {
        const int h = 1 << (log2Size - 1);
        transformTree(x0, y0, x0, y0, xCb, yCb, log2CbSize, log2Size - 1, depth + 1, 0, maxDepth, intraSplit, interSplit, intra, cbfCb, cbfCr, ipmC);
        transformTree(x0 + h, y0, x0, y0, xCb, yCb, log2CbSize, log2Size - 1, depth + 1, 1, maxDepth, intraSplit, interSplit, intra, cbfCb, cbfCr, ipmC);
        transformTree(x0, y0 + h, x0, y0, xCb, yCb, log2CbSize, log2Size - 1, depth + 1, 2, maxDepth, intraSplit, interSplit, intra, cbfCb, cbfCr, ipmC);
        transformTree(x0 + h, y0 + h, x0, y0, xCb, yCb, log2CbSize, log2Size - 1, depth + 1, 3, maxDepth, intraSplit, interSplit, intra, cbfCb, cbfCr, ipmC);
    } else {
        bool cbfLuma = true;
        if (intra || depth != 0 || cbfCb || cbfCr) cbfLuma = cabac_.decision(CTX_CBF_LUMA + (depth == 0 ? 1 : 0));
        transformUnit(x0, y0, xBase, yBase, xCb, yCb, log2CbSize, log2Size, depth, blkIdx, cbfLuma, cbfCb, cbfCr, intra);
    }
}

void CtuDecoder::decodeCuQpDelta() {
    int v = 0;
    if (cabac_.decision(CTX_CU_QP_DELTA)) {
        v = 1;
        while (v < 5 && cabac_.decision(CTX_CU_QP_DELTA + 1)) ++v;
        if (v == 5) {  // EG0 suffix
            int k = 0, s = 0;
            while (cabac_.bypass()) {
                s += 1 << k;
                if (++k > 30) {
                    error_ = true;
                    break;
                }
            }
            s += static_cast<int>(cabac_.bypassBits(k));
            v += s;
        }
        if (cabac_.bypass()) v = -v;
    }
    isCuQpDeltaCoded_ = true;
    const int off = 6 * (sps_.bitDepth - 8);
    if (v < -(26 + off / 2) || v > 25 + off / 2) error_ = true;
    cuQpDeltaVal_ = v;
}

void CtuDecoder::transformUnit(int x0, int y0, int xBase, int yBase, int xCb, int yCb, int log2CbSize, int log2Size, int depth,
                               int blkIdx, bool cbfLuma, int cbfCb, int cbfCr, bool intra) {
    (void)depth;
    const bool chroma4x4 = log2Size == 2;  // 4:2:0: chroma goes with blkIdx 3, at (xBase, yBase)
    const bool cbfChroma = cbfCb || cbfCr;
    if ((cbfLuma || cbfChroma) && pps_.cuQpDeltaEnabled && !isCuQpDeltaCoded_) {
        decodeCuQpDelta();
        setQpY(xCb, yCb, log2CbSize);
        // the CU's blocks get the new QpY
        const int n = 1 << log2CbSize;
        for (int y = yCb; y < std::min(yCb + n, sps_.height); y += 4)
            for (int x = xCb; x < std::min(xCb + n, sps_.width); x += 4) pic_.at(x, y).qp = static_cast<std::int8_t>(qpY_);
    }
    markTuEdges(x0, y0, log2Size, cbfLuma);
    // luma
    const int lumaMode = intra ? pic_.at(x0, y0).ipm : 0;
    if (intra) intraPredict(x0, y0, log2Size, 0, lumaMode);
    if (cbfLuma) residual(x0, y0, log2Size, 0, intra, lumaMode);
    // chroma
    if (sps_.chromaFormat == 0) return;
    if (!chroma4x4) {
        const int xc = x0 >> 1, yc = y0 >> 1, lc = log2Size - 1;
        if (intra) intraPredict(xc, yc, lc, 1, cuChromaMode_);
        if (cbfCb) residual(xc, yc, lc, 1, intra, cuChromaMode_);
        if (intra) intraPredict(xc, yc, lc, 2, cuChromaMode_);
        if (cbfCr) residual(xc, yc, lc, 2, intra, cuChromaMode_);
    } else if (blkIdx == 3) {
        const int xc = xBase >> 1, yc = yBase >> 1;
        if (intra) intraPredict(xc, yc, 2, 1, cuChromaMode_);
        if (cbfCb) residual(xc, yc, 2, 1, intra, cuChromaMode_);
        if (intra) intraPredict(xc, yc, 2, 2, cuChromaMode_);
        if (cbfCr) residual(xc, yc, 2, 2, intra, cuChromaMode_);
    }
}

// --------------------------------------------------------------- residual --

void CtuDecoder::residual(int x0, int y0, int log2Size, int cIdx, bool intra, int predModeIntra) {
    const Scans& S = scans();
    const int n = 1 << log2Size;
    bool transformSkip = false;
    if (pps_.transformSkip && !cuTransquantBypass_ && log2Size <= 2)
        transformSkip = cabac_.decision(CTX_TRANSFORM_SKIP + (cIdx ? 1 : 0));
    // last significant coefficient
    int ctxOffset, ctxShift;
    if (cIdx == 0) {
        ctxOffset = 3 * (log2Size - 2) + ((log2Size - 1) >> 2);
        ctxShift = (log2Size + 1) >> 2;
    } else {
        ctxOffset = 15;
        ctxShift = log2Size - 2;
    }
    const int cMax = (log2Size << 1) - 1;
    int lastXPrefix = 0, lastYPrefix = 0;
    while (lastXPrefix < cMax && cabac_.decision(CTX_LAST_X + ctxOffset + (lastXPrefix >> ctxShift))) ++lastXPrefix;
    while (lastYPrefix < cMax && cabac_.decision(CTX_LAST_Y + ctxOffset + (lastYPrefix >> ctxShift))) ++lastYPrefix;
    int lastX = lastXPrefix, lastY = lastYPrefix;
    if (lastXPrefix > 3) {
        const int nb = (lastXPrefix >> 1) - 1;
        lastX = (1 << nb) * (2 + (lastXPrefix & 1)) + static_cast<int>(cabac_.bypassBits(nb));
    }
    if (lastYPrefix > 3) {
        const int nb = (lastYPrefix >> 1) - 1;
        lastY = (1 << nb) * (2 + (lastYPrefix & 1)) + static_cast<int>(cabac_.bypassBits(nb));
    }
    int scanIdx = 0;
    if (intra && (log2Size == 2 || (log2Size == 3 && cIdx == 0))) {
        if (predModeIntra >= 6 && predModeIntra <= 14) scanIdx = 2;
        else if (predModeIntra >= 22 && predModeIntra <= 30) scanIdx = 1;
    }
    if (scanIdx == 2) std::swap(lastX, lastY);
    if (lastX >= n || lastY >= n) {
        error_ = true;
        return;
    }
    std::memset(coeff_, 0, sizeof(int) * static_cast<std::size_t>(n * n));
    const int log2Sb = log2Size - 2;
    const int sbW = 1 << log2Sb;
    // find the last sub-block / position
    int lastSubBlock = (1 << (2 * log2Sb)) - 1, lastScanPos = 16;
    {
        int xC, yC;
        do {
            if (lastScanPos == 0) {
                lastScanPos = 16;
                --lastSubBlock;
                if (lastSubBlock < 0) {
                    error_ = true;
                    return;
                }
            }
            --lastScanPos;
            const int xS = S.xy[log2Sb][scanIdx][lastSubBlock][0], yS = S.xy[log2Sb][scanIdx][lastSubBlock][1];
            xC = (xS << 2) + S.xy[2][scanIdx][lastScanPos][0];
            yC = (yS << 2) + S.xy[2][scanIdx][lastScanPos][1];
        } while (xC != lastX || yC != lastY);
    }
    std::uint8_t csbf[8][8];
    std::memset(csbf, 0, sizeof csbf);
    int greater1Ctx = 1;
    bool firstSubBlock = true;
    const bool signHidingAllowed = pps_.signDataHiding && !cuTransquantBypass_;
    int nzW = 0, nzH = 0;
    for (int i = lastSubBlock; i >= 0; --i) {
        const int xS = S.xy[log2Sb][scanIdx][i][0], yS = S.xy[log2Sb][scanIdx][i][1];
        bool inferSbDc = false;
        int coded;
        if (i < lastSubBlock && i > 0) {
            int c = 0;
            if (xS < sbW - 1) c += csbf[xS + 1][yS];
            if (yS < sbW - 1) c += csbf[xS][yS + 1];
            coded = cabac_.decision(CTX_CSBF + std::min(c, 1) + (cIdx ? 2 : 0));
            inferSbDc = true;
        } else {
            coded = 1;
        }
        csbf[xS][yS] = static_cast<std::uint8_t>(coded);
        // significance
        std::uint8_t sig[16];
        std::memset(sig, 0, sizeof sig);
        int nSig = 0;
        int sigPos[16];
        const int prevCsbf = (xS < sbW - 1 ? csbf[xS + 1][yS] : 0) | ((yS < sbW - 1 ? csbf[xS][yS + 1] : 0) << 1);
        const int startN = i == lastSubBlock ? lastScanPos - 1 : 15;
        if (i == lastSubBlock) {
            sig[lastScanPos] = 1;
            sigPos[nSig++] = lastScanPos;
        }
        if (coded) {
            for (int nn = startN; nn >= 0; --nn) {
                const int xP = S.xy[2][scanIdx][nn][0], yP = S.xy[2][scanIdx][nn][1];
                const int xC = (xS << 2) + xP, yC = (yS << 2) + yP;
                if (nn > 0 || !inferSbDc) {
                    int sigCtx;
                    if (log2Size == 2) {
                        sigCtx = kCtxIdxMap[(yC << 2) + xC];
                    } else if (xC + yC == 0) {
                        sigCtx = 0;
                    } else {
                        if (prevCsbf == 0) sigCtx = (xP + yP == 0) ? 2 : (xP + yP < 3) ? 1 : 0;
                        else if (prevCsbf == 1) sigCtx = yP == 0 ? 2 : yP == 1 ? 1 : 0;
                        else if (prevCsbf == 2) sigCtx = xP == 0 ? 2 : xP == 1 ? 1 : 0;
                        else sigCtx = 2;
                        if (cIdx == 0) {
                            if (xS || yS) sigCtx += 3;
                            sigCtx += log2Size == 3 ? (scanIdx == 0 ? 9 : 15) : 21;
                        } else {
                            sigCtx += log2Size == 3 ? 9 : 12;
                        }
                    }
                    const int ctx = cIdx == 0 ? sigCtx : 27 + sigCtx;
                    if (cabac_.decision(CTX_SIG + ctx)) {
                        sig[nn] = 1;
                        sigPos[nSig++] = nn;
                        inferSbDc = false;
                    }
                } else {
                    // n == 0 with every other one zero: inferred significant
                    sig[0] = 1;
                    sigPos[nSig++] = 0;
                }
            }
        }
        if (!nSig) continue;
        // greater1 / greater2
        int ctxSet = (i == 0 || cIdx > 0) ? 0 : 2;
        if (!firstSubBlock && greater1Ctx == 0) ++ctxSet;
        firstSubBlock = false;
        greater1Ctx = 1;
        std::uint8_t g1[16] = {0}, g2[16] = {0};
        int lastGreater1 = -1;
        bool escape = false;
        for (int k = 0; k < nSig; ++k) {
            const int pos = sigPos[k];
            if (k < 8) {
                const int inc = ctxSet * 4 + greater1Ctx + (cIdx ? 16 : 0);
                g1[pos] = static_cast<std::uint8_t>(cabac_.decision(CTX_GT1 + inc));
                if (g1[pos]) {
                    greater1Ctx = 0;
                    if (lastGreater1 < 0) lastGreater1 = pos;
                } else if (greater1Ctx > 0 && greater1Ctx < 3) {
                    ++greater1Ctx;
                }
            } else {
                escape = true;
            }
        }
        (void)escape;
        if (lastGreater1 >= 0) g2[lastGreater1] = static_cast<std::uint8_t>(cabac_.decision(CTX_GT2 + ctxSet + (cIdx ? 4 : 0)));
        const int firstSigScanPos = sigPos[nSig - 1], lastSigScanPos = sigPos[0];
        const bool signHidden = signHidingAllowed && lastSigScanPos - firstSigScanPos > 3;
        // signs
        std::uint8_t sign[16] = {0};
        for (int k = 0; k < nSig; ++k) {
            const int pos = sigPos[k];
            if (!signHidden || pos != firstSigScanPos) sign[pos] = static_cast<std::uint8_t>(cabac_.bypass());
        }
        // remaining levels
        int numSigCoeff = 0, sumAbs = 0, rice = 0;
        for (int k = 0; k < nSig; ++k) {
            const int pos = sigPos[k];
            const int base = 1 + g1[pos] + g2[pos];
            int level = base;
            if (base == ((numSigCoeff < 8) ? ((pos == lastGreater1) ? 3 : 2) : 1)) {
                int prefix = 0;
                while (prefix < 32 && cabac_.bypass()) ++prefix;
                long long rem;
                if (prefix <= 3) {
                    rem = (prefix << rice) + static_cast<int>(cabac_.bypassBits(rice));
                } else {
                    const int nb = prefix - 3 + rice;
                    if (nb > 31) {
                        error_ = true;
                        return;
                    }
                    rem = ((((1ll << (prefix - 3)) + 3 - 1) << rice) + cabac_.bypassBits(nb));
                }
                // (a conforming stream stays within 16 bits; a broken one must not overflow)
                level = static_cast<int>(std::min<long long>(base + rem, 32768));
                if (level > 3 * (1 << rice)) rice = std::min(rice + 1, 4);
            }
            const int xC = (xS << 2) + S.xy[2][scanIdx][pos][0], yC = (yS << 2) + S.xy[2][scanIdx][pos][1];
            int v = sign[pos] ? -level : level;
            if (signHidden) {
                sumAbs = (sumAbs + level) & 1;  // (only its parity matters)
                if (pos == firstSigScanPos && (sumAbs & 1)) v = -v;
            }
            coeff_[yC * n + xC] = v;
            nzW = std::max(nzW, xC + 1);
            nzH = std::max(nzH, yC + 1);
            ++numSigCoeff;
        }
    }
    if (error_) return;
    // reconstruction
    Frame& f = *pic_.frame;
    const int bd = cIdx ? sps_.bitDepthC : sps_.bitDepth;
    const int maxVal = (1 << bd) - 1;
    Pel* dst = cIdx == 0 ? f.Y : cIdx == 1 ? f.U : f.V;
    const int stride = cIdx ? f.cstride : f.stride;
    dst += static_cast<std::ptrdiff_t>(y0) * stride + x0;
    if (cuTransquantBypass_) {
        for (int y = 0; y < n; ++y)
            for (int x = 0; x < n; ++x) dst[y * stride + x] = static_cast<Pel>(clip3(0, maxVal, dst[y * stride + x] + coeff_[y * n + x]));
        return;
    }
    // scaling (8.6.2 / 8.6.3)
    const int qP = cIdx == 0 ? qpY_ + 6 * (sps_.bitDepth - 8) : chromaQp(cIdx);
    const int bdShift = bd + log2Size - 5;
    const std::int64_t rnd = 1ll << (bdShift - 1);
    const int ls = kLevelScale[qP % 6] << (qP / 6);
    const std::uint8_t* m = 0;
    if (sps_.scalingListEnabled && !(transformSkip && n > 4)) {
        const ScalingList& sl = pps_.ppsScalingListPresent ? pps_.scaling : sps_.scaling;
        const int matrixId = (intra ? 0 : 3) + cIdx;
        const int sizeId = log2Size - 2;
        const std::vector<std::uint8_t>& fac = sl.factor[sizeId][sizeId == 3 ? (matrixId < 3 ? 0 : 3) : matrixId];
        if (fac.size() == static_cast<std::size_t>(n * n)) m = &fac[0];
    }
    for (int y = 0; y < nzH; ++y)
        for (int x = 0; x < nzW; ++x) {
            int& c = coeff_[y * n + x];
            if (!c) continue;
            const std::int64_t s = static_cast<std::int64_t>(c) * (m ? m[y * n + x] : 16) * ls;
            const std::int64_t v = (s + rnd) >> bdShift;
            c = static_cast<int>(v < -32768 ? -32768 : v > 32767 ? 32767 : v);
        }
    if (transformSkip) transformSkip4(log2Size, bd);
    else inverseTransform(coeff_, log2Size, intra && cIdx == 0 && log2Size == 2, bd, resid_, nzW, nzH);
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x) dst[y * stride + x] = static_cast<Pel>(clip3(0, maxVal, dst[y * stride + x] + resid_[y * n + x]));
}

void CtuDecoder::transformSkip4(int log2Size, int bd) { transformSkip(coeff_, log2Size, bd, resid_); }

// ----------------------------------------------------------------- intra --

// The reference samples of an n x n block at (x0, y0) of component cIdx
// (8.4.4.2.2: availability, substitution), then the prediction.
void CtuDecoder::intraPredict(int x0, int y0, int log2Size, int cIdx, int mode) {
    Frame& f = *pic_.frame;
    const int n = 1 << log2Size;
    const int sub = cIdx ? 1 : 0;
    Pel* plane = cIdx == 0 ? f.Y : cIdx == 1 ? f.U : f.V;
    const int stride = cIdx ? f.cstride : f.stride;
    const int bd = cIdx ? sps_.bitDepthC : sps_.bitDepth;
    const int pw = cIdx ? f.cw : f.w, ph = cIdx ? f.ch : f.h;
    const int xL = x0 << sub, yL = y0 << sub;  // luma position of the block
    const bool cip = pps_.constrainedIntraPred;
    // availability per unit of 4 luma samples (2 chroma)
    const int unit = cIdx ? 2 : 4;
    IntraRefs refs;
    bool avL[129], avT[129];
    int any = 0;
    auto avail = [&](int xs, int ys) -> bool {  // a sample position in this component
        if (xs < 0 || ys < 0 || xs >= pw || ys >= ph) return false;
        const int xl = xs << sub, yl = ys << sub;
        if (!pic_.available(xL, yL, xl, yl)) return false;
        if (cip && !(pic_.at(xl, yl).flags & BlkIntra)) return false;
        return true;
    };
    // corner
    avL[0] = avT[0] = avail(x0 - 1, y0 - 1);
    if (avL[0]) refs.left[0] = refs.top[0] = plane[static_cast<std::ptrdiff_t>(y0 - 1) * stride + x0 - 1], ++any;
    for (int i = 0; i < 2 * n; i += unit) {
        const bool a = avail(x0 - 1, y0 + i);
        for (int k = 0; k < unit && i + k < 2 * n; ++k) {
            avL[1 + i + k] = a;
            if (a) refs.left[1 + i + k] = plane[static_cast<std::ptrdiff_t>(y0 + i + k) * stride + x0 - 1], ++any;
        }
        const bool b = avail(x0 + i, y0 - 1);
        for (int k = 0; k < unit && i + k < 2 * n; ++k) {
            avT[1 + i + k] = b;
            if (b) refs.top[1 + i + k] = plane[static_cast<std::ptrdiff_t>(y0 - 1) * stride + x0 + i + k], ++any;
        }
    }
    if (!any) {
        const Pel v = static_cast<Pel>(1 << (bd - 1));
        for (int i = 0; i <= 2 * n; ++i) refs.left[i] = refs.top[i] = v;
    } else if (any < 4 * n + 1) {
        // substitution: from p[-1][2n-1] up to p[-1][-1], then along the top
        // order: left[2n] .. left[1], corner, top[1] .. top[2n]
        Pel last = 0;
        bool have = false;
        // find the first available in that order
        for (int i = 2 * n; i >= 1 && !have; --i)
            if (avL[i]) last = refs.left[i], have = true;
        if (!have && avL[0]) last = refs.left[0], have = true;
        for (int i = 1; i <= 2 * n && !have; ++i)
            if (avT[i]) last = refs.top[i], have = true;
        // fill
        for (int i = 2 * n; i >= 1; --i) {
            if (avL[i]) last = refs.left[i];
            else refs.left[i] = last;
        }
        if (avL[0]) last = refs.left[0];
        else refs.left[0] = last;
        refs.top[0] = refs.left[0];
        for (int i = 1; i <= 2 * n; ++i) {
            if (avT[i]) last = refs.top[i];
            else refs.top[i] = last;
        }
    }
    predictIntra(refs, mode, log2Size, cIdx, bd, sps_.strongIntraSmoothing,
                 plane + static_cast<std::ptrdiff_t>(y0) * stride + x0, stride);
}

// ------------------------------------------------------------------- PCM --

void CtuDecoder::pcmSamples(int x0, int y0, int log2CbSize) {
    Frame& f = *pic_.frame;
    std::size_t pos = cabac_.alignedAfterTerminate();
    Bits br(cabac_.p, cabac_.size);
    br.pos = pos;
    const int n = 1 << log2CbSize;
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x)
            f.Y[static_cast<std::ptrdiff_t>(y0 + y) * f.stride + x0 + x] =
                static_cast<Pel>(br.u(sps_.pcmBitDepth) << (sps_.bitDepth - sps_.pcmBitDepth));
    for (int c = 0; c < 2; ++c) {
        Pel* p = c ? f.V : f.U;
        for (int y = 0; y < n / 2; ++y)
            for (int x = 0; x < n / 2; ++x)
                p[static_cast<std::ptrdiff_t>(y0 / 2 + y) * f.cstride + x0 / 2 + x] =
                    static_cast<Pel>(br.u(sps_.pcmBitDepthC) << (sps_.bitDepthC - sps_.pcmBitDepthC));
    }
    if (br.over) error_ = true;
    cabac_.start(cabac_.p, cabac_.size, br.pos);
}

}  // namespace hevc
}  // namespace dtv
