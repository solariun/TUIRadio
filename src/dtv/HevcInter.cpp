// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/HevcInter.cpp
//  Layer:  Library libtuiradio-dtv (internal)
//
//  What this file does
//  -------------------
//  HEVC inter prediction (ITU-T H.265 8.5.3):
//    - the merge candidate list (spatial A1 B1 B0 A0 B2 with the parallel
//      merge level, temporal, combined bi-predictive, zero), 8.5.3.2.2-5;
//    - AMVP (spatial A and B with scaling, temporal), 8.5.3.2.6-7;
//    - temporal motion vectors from the collocated picture's 16x16 motion
//      store, 8.5.3.2.8-9;
//    - luma (8-tap) and chroma (4-tap) fractional sample interpolation to
//      14-bit intermediates, 8.5.3.3.3;
//    - default and explicit weighted sample prediction, 8.5.3.3.4.
//  References outside the picture repeat its edge samples (the frames are
//  padded; a block reaching beyond the padding is fetched clamped).
// ============================================================================
#include "HevcDecoder.h"

#include <cstdlib>

namespace dtv {
namespace hevc {

namespace {

const int kLumaFilter[4][8] = {{0, 0, 0, 64, 0, 0, 0, 0},
                               {-1, 4, -10, 58, 17, -5, 1, 0},
                               {-1, 4, -11, 40, 40, -11, 4, -1},
                               {0, 1, -5, 17, 58, -10, 4, -1}};
const int kChromaFilter[8][4] = {{0, 64, 0, 0},     {-2, 58, 10, -2}, {-4, 54, 16, -2}, {-6, 46, 28, -4},
                                 {-4, 36, 36, -4},  {-4, 28, 46, -6}, {-2, 16, 54, -4}, {-2, 10, 58, -2}};

inline int scaleMv(int mv, int td, int tb) {
    td = clip3(-128, 127, td);
    tb = clip3(-128, 127, tb);
    if (td == 0) return mv;
    const int tx = (16384 + (std::abs(td) >> 1)) / td;
    const int dsf = clip3(-4096, 4095, (tb * tx + 32) >> 6);
    const int prod = dsf * mv;
    const int mag = (std::abs(prod) + 127) >> 8;
    return clip3(-32768, 32767, prod < 0 ? -mag : mag);
}

// The source window for a block: the frame itself when the window lies
// inside the padded frame, else a clamped copy.
const Pel* window(const Pel* plane, int stride, int pad, int pw, int ph, int x0, int y0, int w, int h, Pel* tmp, int& outStride) {
    if (x0 >= -pad && y0 >= -pad && x0 + w <= pw + pad && y0 + h <= ph + pad) {
        outStride = stride;
        return plane + static_cast<std::ptrdiff_t>(y0) * stride + x0;
    }
    for (int r = 0; r < h; ++r) {
        const int yy = clip3(0, ph - 1, y0 + r);
        for (int c = 0; c < w; ++c) tmp[r * w + c] = plane[static_cast<std::ptrdiff_t>(yy) * stride + clip3(0, pw - 1, x0 + c)];
    }
    outStride = w;
    return tmp;
}

}  // namespace

void mcLuma(const Frame& ref, int x, int y, int mvx, int mvy, int w, int h, std::int16_t* dst, int ds) {
    const int fx = mvx & 3, fy = mvy & 3;
    const int xi = x + (mvx >> 2), yi = y + (mvy >> 2);
    const int bd = ref.bitDepth;
    const int shift1 = bd - 8 < 4 ? bd - 8 : 4, shift3 = 14 - bd > 2 ? 14 - bd : 2;
    Pel tmp[(64 + 7) * (64 + 7)];
    int ss;
    const Pel* s = window(ref.Y, ref.stride, ref.pad, ref.w, ref.h, xi - 3, yi - 3, w + 7, h + 7, tmp, ss);
    s += 3 * ss + 3;  // (xi, yi)
    if (!fx && !fy) {
        for (int r = 0; r < h; ++r)
            for (int c = 0; c < w; ++c) dst[r * ds + c] = static_cast<std::int16_t>(s[r * ss + c] << shift3);
        return;
    }
    if (!fy) {
        const int* f = kLumaFilter[fx];
        for (int r = 0; r < h; ++r) {
            const Pel* p = s + r * ss - 3;
            for (int c = 0; c < w; ++c, ++p)
                dst[r * ds + c] = static_cast<std::int16_t>((f[0] * p[0] + f[1] * p[1] + f[2] * p[2] + f[3] * p[3] + f[4] * p[4] +
                                                             f[5] * p[5] + f[6] * p[6] + f[7] * p[7]) >> shift1);
        }
        return;
    }
    if (!fx) {
        const int* f = kLumaFilter[fy];
        for (int r = 0; r < h; ++r) {
            const Pel* p = s + (r - 3) * ss;
            for (int c = 0; c < w; ++c)
                dst[r * ds + c] = static_cast<std::int16_t>(
                    (f[0] * p[c] + f[1] * p[c + ss] + f[2] * p[c + 2 * ss] + f[3] * p[c + 3 * ss] + f[4] * p[c + 4 * ss] +
                     f[5] * p[c + 5 * ss] + f[6] * p[c + 6 * ss] + f[7] * p[c + 7 * ss]) >> shift1);
        }
        return;
    }
    int temp[(64 + 7) * 64];
    const int* fh = kLumaFilter[fx];
    for (int r = 0; r < h + 7; ++r) {
        const Pel* p = s + (r - 3) * ss - 3;
        for (int c = 0; c < w; ++c, ++p)
            temp[r * w + c] = (fh[0] * p[0] + fh[1] * p[1] + fh[2] * p[2] + fh[3] * p[3] + fh[4] * p[4] + fh[5] * p[5] +
                               fh[6] * p[6] + fh[7] * p[7]) >> shift1;
    }
    const int* fv = kLumaFilter[fy];
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c) {
            const int* t = temp + r * w + c;
            dst[r * ds + c] = static_cast<std::int16_t>((fv[0] * t[0] + fv[1] * t[w] + fv[2] * t[2 * w] + fv[3] * t[3 * w] +
                                                         fv[4] * t[4 * w] + fv[5] * t[5 * w] + fv[6] * t[6 * w] + fv[7] * t[7 * w]) >> 6);
        }
}

// xc, yc, w, h in chroma samples; mv in luma quarter samples (4:2:0: eighth
// chroma samples).
void mcChroma(const Frame& ref, const Pel* plane, int xc, int yc, int mvx, int mvy, int w, int h, std::int16_t* dst, int ds) {
    const int fx = mvx & 7, fy = mvy & 7;
    const int xi = xc + (mvx >> 3), yi = yc + (mvy >> 3);
    const int bd = ref.bitDepthC;
    const int shift1 = bd - 8 < 4 ? bd - 8 : 4, shift3 = 14 - bd > 2 ? 14 - bd : 2;
    Pel tmp[(32 + 3) * (32 + 3)];
    int ss;
    const Pel* s = window(plane, ref.cstride, ref.cpad, ref.cw, ref.ch, xi - 1, yi - 1, w + 3, h + 3, tmp, ss);
    s += ss + 1;
    if (!fx && !fy) {
        for (int r = 0; r < h; ++r)
            for (int c = 0; c < w; ++c) dst[r * ds + c] = static_cast<std::int16_t>(s[r * ss + c] << shift3);
        return;
    }
    if (!fy) {
        const int* f = kChromaFilter[fx];
        for (int r = 0; r < h; ++r) {
            const Pel* p = s + r * ss - 1;
            for (int c = 0; c < w; ++c, ++p)
                dst[r * ds + c] = static_cast<std::int16_t>((f[0] * p[0] + f[1] * p[1] + f[2] * p[2] + f[3] * p[3]) >> shift1);
        }
        return;
    }
    if (!fx) {
        const int* f = kChromaFilter[fy];
        for (int r = 0; r < h; ++r) {
            const Pel* p = s + (r - 1) * ss;
            for (int c = 0; c < w; ++c)
                dst[r * ds + c] = static_cast<std::int16_t>((f[0] * p[c] + f[1] * p[c + ss] + f[2] * p[c + 2 * ss] + f[3] * p[c + 3 * ss]) >>
                                                            shift1);
        }
        return;
    }
    int temp[(32 + 3) * 32];
    const int* fh = kChromaFilter[fx];
    for (int r = 0; r < h + 3; ++r) {
        const Pel* p = s + (r - 1) * ss - 1;
        for (int c = 0; c < w; ++c, ++p) temp[r * w + c] = (fh[0] * p[0] + fh[1] * p[1] + fh[2] * p[2] + fh[3] * p[3]) >> shift1;
    }
    const int* fv = kChromaFilter[fy];
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c) {
            const int* t = temp + r * w + c;
            dst[r * ds + c] = static_cast<std::int16_t>((fv[0] * t[0] + fv[1] * t[w] + fv[2] * t[2 * w] + fv[3] * t[3 * w]) >> 6);
        }
}

// ------------------------------------------------------------ availability --

bool CtuDecoder::availablePb(int xCb, int yCb, int nCbS, int xPb, int yPb, int w, int h, int partIdx, int xN, int yN) const {
    const bool sameCb = xCb <= xN && yCb <= yN && xCb + nCbS > xN && yCb + nCbS > yN;
    bool avail;
    if (!sameCb) avail = pic_.available(xPb, yPb, xN, yN);
    else if ((w << 1) == nCbS && (h << 1) == nCbS && partIdx == 1 && yCb + h <= yN && xCb + w > xN) avail = false;
    else avail = true;
    if (avail && (pic_.at(xN, yN).flags & BlkIntra)) avail = false;
    return avail;
}

namespace {

inline void fieldOf(const Blk& b, MvField& m) {
    std::memcpy(m.mv, b.mv, sizeof m.mv);
    m.refIdx[0] = b.refIdx[0];
    m.refIdx[1] = b.refIdx[1];
    m.predFlags = b.predFlags;
}

inline bool sameMotion(const MvField& a, const MvField& b) {
    if (a.predFlags != b.predFlags) return false;
    for (int l = 0; l < 2; ++l)
        if ((a.predFlags >> l) & 1)
            if (a.refIdx[l] != b.refIdx[l] || a.mv[l][0] != b.mv[l][0] || a.mv[l][1] != b.mv[l][1]) return false;
    return true;
}

}  // namespace

// ------------------------------------------------------------- temporal --

bool CtuDecoder::temporalMv(int xPb, int yPb, int w, int h, int X, int refIdx, std::int16_t mv[2]) {
    const SliceHeader& sh = sl_.sh;
    if (!sh.temporalMvp) return false;
    const int colList = (sh.type == SliceB && !sh.collocatedFromL0) ? 1 : 0;
    if (sh.collocatedRefIdx >= sh.numRefIdx[colList]) return false;
    const Frame* col = sl_.refs[colList][sh.collocatedRefIdx].f;
    if (!col || col->missing || col->col.empty()) return false;
    const RefPic& target = sl_.refs[X][refIdx];
    auto fromCol = [&](int x, int y) -> bool {
        const ColMv& c = col->col[static_cast<std::size_t>((y >> 4) * col->colStride + (x >> 4))];
        if (!c.predFlags) return false;
        int listCol;
        if (!(c.predFlags & 1)) listCol = 1;
        else if (c.predFlags == 1) listCol = 0;
        else listCol = sl_.noBackwardPred ? X : (sh.collocatedFromL0 ? 1 : 0);
        const bool colLt = (c.longTerm >> listCol) & 1;
        if (colLt != target.longTerm) return false;
        const int colPocDiff = col->poc - c.refPoc[listCol];
        const int currPocDiff = pic_.poc - target.poc;
        if (target.longTerm || colPocDiff == currPocDiff) {
            mv[0] = c.mv[listCol][0];
            mv[1] = c.mv[listCol][1];
        } else {
            mv[0] = static_cast<std::int16_t>(scaleMv(c.mv[listCol][0], colPocDiff, currPocDiff));
            mv[1] = static_cast<std::int16_t>(scaleMv(c.mv[listCol][1], colPocDiff, currPocDiff));
        }
        return true;
    };
    const int xBr = xPb + w, yBr = yPb + h;
    if ((yPb >> sps_.log2Ctb) == (yBr >> sps_.log2Ctb) && yBr < sps_.height && xBr < sps_.width)
        if (fromCol((xBr >> 4) << 4, (yBr >> 4) << 4)) return true;
    const int xC = xPb + (w >> 1), yC = yPb + (h >> 1);
    return fromCol((xC >> 4) << 4, (yC >> 4) << 4);
}

// ---------------------------------------------------------------- merge --

void CtuDecoder::deriveMerge(int xCb, int yCb, int nCbS, int xPb, int yPb, int w, int h, int partIdx, int partMode,
                             int mergeIdx, MvField& out) {
    const SliceHeader& sh = sl_.sh;
    const int origW = w, origH = h;
    if (pps_.log2ParMrgLevel > 2 && nCbS == 8) {
        xPb = xCb;
        yPb = yCb;
        w = h = nCbS;
        partIdx = 0;
    }
    const int par = pps_.log2ParMrgLevel;
    auto parSame = [&](int xN, int yN) { return (xPb >> par) == (xN >> par) && (yPb >> par) == (yN >> par); };
    MvField cand[6];
    int count = 0;
    MvField a1, b1, b0, a0, b2;
    // A1
    const int xA1 = xPb - 1, yA1 = yPb + h - 1;
    bool availA1 = !parSame(xA1, yA1) && !(partIdx == 1 && (partMode == 2 || partMode == 6 || partMode == 7)) &&
                   availablePb(xCb, yCb, nCbS, xPb, yPb, w, h, partIdx, xA1, yA1);
    if (availA1) {
        fieldOf(pic_.at(xA1, yA1), a1);
        cand[count++] = a1;
    }
    // B1
    const int xB1 = xPb + w - 1, yB1 = yPb - 1;
    bool availB1 = !parSame(xB1, yB1) && !(partIdx == 1 && (partMode == 1 || partMode == 4 || partMode == 5)) &&
                   availablePb(xCb, yCb, nCbS, xPb, yPb, w, h, partIdx, xB1, yB1);
    if (availB1) {
        fieldOf(pic_.at(xB1, yB1), b1);
        if (!(availA1 && sameMotion(a1, b1))) cand[count++] = b1;
    }
    // B0
    const int xB0 = xPb + w, yB0 = yPb - 1;
    bool availB0 = !parSame(xB0, yB0) && availablePb(xCb, yCb, nCbS, xPb, yPb, w, h, partIdx, xB0, yB0);
    if (availB0) {
        fieldOf(pic_.at(xB0, yB0), b0);
        if (!(availB1 && sameMotion(b1, b0))) cand[count++] = b0;
    }
    // A0
    const int xA0 = xPb - 1, yA0 = yPb + h;
    bool availA0 = !parSame(xA0, yA0) && availablePb(xCb, yCb, nCbS, xPb, yPb, w, h, partIdx, xA0, yA0);
    if (availA0) {
        fieldOf(pic_.at(xA0, yA0), a0);
        if (!(availA1 && sameMotion(a1, a0))) cand[count++] = a0;
    }
    // B2
    if (count < 4) {
        const int xB2 = xPb - 1, yB2 = yPb - 1;
        bool availB2 = !parSame(xB2, yB2) && availablePb(xCb, yCb, nCbS, xPb, yPb, w, h, partIdx, xB2, yB2);
        if (availB2) {
            fieldOf(pic_.at(xB2, yB2), b2);
            if (!((availA1 && sameMotion(a1, b2)) || (availB1 && sameMotion(b1, b2)))) cand[count++] = b2;
        }
    }
    const int maxCand = sh.maxNumMergeCand;
    if (mergeIdx < count) {
        out = cand[mergeIdx];
    } else {
        // temporal
        if (count < maxCand) {
            MvField t;
            t.predFlags = 0;
            t.refIdx[0] = t.refIdx[1] = -1;
            std::memset(t.mv, 0, sizeof t.mv);
            if (temporalMv(xPb, yPb, w, h, 0, 0, t.mv[0])) {
                t.predFlags |= 1;
                t.refIdx[0] = 0;
            }
            if (sh.type == SliceB && temporalMv(xPb, yPb, w, h, 1, 0, t.mv[1])) {
                t.predFlags |= 2;
                t.refIdx[1] = 0;
            }
            if (t.predFlags) cand[count++] = t;
        }
        // combined bi-predictive
        const int numOrig = count;
        if (sh.type == SliceB && numOrig > 1 && numOrig < maxCand) {
            static const int l0[12] = {0, 1, 0, 2, 1, 2, 0, 3, 1, 3, 2, 3};
            static const int l1[12] = {1, 0, 2, 0, 2, 1, 3, 0, 3, 1, 3, 2};
            for (int combIdx = 0; combIdx < numOrig * (numOrig - 1) && count < maxCand; ++combIdx) {
                const MvField& c0 = cand[l0[combIdx]];
                const MvField& c1 = cand[l1[combIdx]];
                if ((c0.predFlags & 1) && (c1.predFlags & 2) &&
                    (sl_.refs[0][c0.refIdx[0]].poc != sl_.refs[1][c1.refIdx[1]].poc || c0.mv[0][0] != c1.mv[1][0] ||
                     c0.mv[0][1] != c1.mv[1][1])) {
                    MvField& c = cand[count++];
                    c.predFlags = 3;
                    c.refIdx[0] = c0.refIdx[0];
                    c.refIdx[1] = c1.refIdx[1];
                    c.mv[0][0] = c0.mv[0][0];
                    c.mv[0][1] = c0.mv[0][1];
                    c.mv[1][0] = c1.mv[1][0];
                    c.mv[1][1] = c1.mv[1][1];
                }
            }
        }
        // zero
        const int numRefIdx = sh.type == SliceP ? sh.numRefIdx[0] : std::min(sh.numRefIdx[0], sh.numRefIdx[1]);
        int zeroIdx = 0;
        while (count < maxCand && count <= mergeIdx) {
            MvField& c = cand[count++];
            std::memset(c.mv, 0, sizeof c.mv);
            const int r = zeroIdx < numRefIdx ? zeroIdx : 0;
            c.refIdx[0] = static_cast<std::int8_t>(r);
            c.refIdx[1] = sh.type == SliceB ? static_cast<std::int8_t>(r) : -1;
            c.predFlags = sh.type == SliceB ? 3 : 1;
            ++zeroIdx;
        }
        out = cand[mergeIdx < count ? mergeIdx : count - 1];
    }
    if (out.predFlags == 3 && origW + origH == 12) {
        out.predFlags = 1;
        out.refIdx[1] = -1;
    }
}

// ----------------------------------------------------------------- AMVP --

void CtuDecoder::deriveAmvp(int xCb, int yCb, int nCbS, int xPb, int yPb, int w, int h, int partIdx, int X, int refIdx,
                            std::int16_t mvp[2], int mvpFlag) {
    const RefPic& target = sl_.refs[X][refIdx];
    const int Y = 1 - X;
    const int xA[2] = {xPb - 1, xPb - 1}, yA[2] = {yPb + h, yPb + h - 1};
    bool availA[2];
    for (int k = 0; k < 2; ++k) availA[k] = availablePb(xCb, yCb, nCbS, xPb, yPb, w, h, partIdx, xA[k], yA[k]);
    const bool isScaled = availA[0] || availA[1];
    bool flagA = false;
    int mvA[2] = {0, 0};
    for (int k = 0; k < 2 && !flagA; ++k) {
        if (!availA[k]) continue;
        const Blk& b = pic_.at(xA[k], yA[k]);
        if ((b.predFlags & (1 << X)) && sl_.refs[X][b.refIdx[X]].poc == target.poc) {
            mvA[0] = b.mv[X][0], mvA[1] = b.mv[X][1], flagA = true;
        } else if ((b.predFlags & (1 << Y)) && sl_.refs[Y][b.refIdx[Y]].poc == target.poc) {
            mvA[0] = b.mv[Y][0], mvA[1] = b.mv[Y][1], flagA = true;
        }
    }
    for (int k = 0; k < 2 && !flagA; ++k) {
        if (!availA[k]) continue;
        const Blk& b = pic_.at(xA[k], yA[k]);
        const RefPic* r = 0;
        if ((b.predFlags & (1 << X)) && sl_.refs[X][b.refIdx[X]].longTerm == target.longTerm) {
            mvA[0] = b.mv[X][0], mvA[1] = b.mv[X][1], r = &sl_.refs[X][b.refIdx[X]];
        } else if ((b.predFlags & (1 << Y)) && sl_.refs[Y][b.refIdx[Y]].longTerm == target.longTerm) {
            mvA[0] = b.mv[Y][0], mvA[1] = b.mv[Y][1], r = &sl_.refs[Y][b.refIdx[Y]];
        }
        if (r) {
            flagA = true;
            if (!r->longTerm && !target.longTerm) {
                mvA[0] = scaleMv(mvA[0], pic_.poc - r->poc, pic_.poc - target.poc);
                mvA[1] = scaleMv(mvA[1], pic_.poc - r->poc, pic_.poc - target.poc);
            }
        }
    }
    const int xB[3] = {xPb + w, xPb + w - 1, xPb - 1}, yB[3] = {yPb - 1, yPb - 1, yPb - 1};
    bool availB[3];
    for (int k = 0; k < 3; ++k) availB[k] = availablePb(xCb, yCb, nCbS, xPb, yPb, w, h, partIdx, xB[k], yB[k]);
    bool flagB = false;
    int mvB[2] = {0, 0};
    for (int k = 0; k < 3 && !flagB; ++k) {
        if (!availB[k]) continue;
        const Blk& b = pic_.at(xB[k], yB[k]);
        if ((b.predFlags & (1 << X)) && sl_.refs[X][b.refIdx[X]].poc == target.poc) {
            mvB[0] = b.mv[X][0], mvB[1] = b.mv[X][1], flagB = true;
        } else if ((b.predFlags & (1 << Y)) && sl_.refs[Y][b.refIdx[Y]].poc == target.poc) {
            mvB[0] = b.mv[Y][0], mvB[1] = b.mv[Y][1], flagB = true;
        }
    }
    if (!isScaled && flagB) {
        mvA[0] = mvB[0], mvA[1] = mvB[1], flagA = true;
    }
    if (!isScaled) {
        flagB = false;
        for (int k = 0; k < 3 && !flagB; ++k) {
            if (!availB[k]) continue;
            const Blk& b = pic_.at(xB[k], yB[k]);
            const RefPic* r = 0;
            if ((b.predFlags & (1 << X)) && sl_.refs[X][b.refIdx[X]].longTerm == target.longTerm) {
                mvB[0] = b.mv[X][0], mvB[1] = b.mv[X][1], r = &sl_.refs[X][b.refIdx[X]];
            } else if ((b.predFlags & (1 << Y)) && sl_.refs[Y][b.refIdx[Y]].longTerm == target.longTerm) {
                mvB[0] = b.mv[Y][0], mvB[1] = b.mv[Y][1], r = &sl_.refs[Y][b.refIdx[Y]];
            }
            if (r) {
                flagB = true;
                if (!r->longTerm && !target.longTerm) {
                    mvB[0] = scaleMv(mvB[0], pic_.poc - r->poc, pic_.poc - target.poc);
                    mvB[1] = scaleMv(mvB[1], pic_.poc - r->poc, pic_.poc - target.poc);
                }
            }
        }
    }
    int list[2][2];
    int n = 0;
    if (flagA) list[n][0] = mvA[0], list[n][1] = mvA[1], ++n;
    if (flagB && !(flagA && mvA[0] == mvB[0] && mvA[1] == mvB[1])) list[n][0] = mvB[0], list[n][1] = mvB[1], ++n;
    if (n < 2 && mvpFlag >= n) {
        std::int16_t t[2];
        if (temporalMv(xPb, yPb, w, h, X, refIdx, t)) list[n][0] = t[0], list[n][1] = t[1], ++n;
    }
    while (n < 2) list[n][0] = list[n][1] = 0, ++n;
    mvp[0] = static_cast<std::int16_t>(list[mvpFlag][0]);
    mvp[1] = static_cast<std::int16_t>(list[mvpFlag][1]);
}

// ------------------------------------------------------- sample prediction --

void CtuDecoder::predictInter(int xPb, int yPb, int w, int h, const MvField& mf) {
    const SliceHeader& sh = sl_.sh;
    Frame& cur = *pic_.frame;
    const bool weighted = sh.hasWeights;
    const int lists = mf.predFlags;
    const Frame* ref[2] = {0, 0};
    for (int l = 0; l < 2; ++l)
        if ((lists >> l) & 1) {
            const int r = mf.refIdx[l];
            ref[l] = (r >= 0 && r < sh.numRefIdx[l]) ? sl_.refs[l][r].f : 0;
            if (!ref[l]) ref[l] = &cur;  // (a lost reference: predict from here; concealed)
        }
    for (int c = 0; c < 3; ++c) {
        const int sub = c ? 1 : 0;
        const int x = xPb >> sub, y = yPb >> sub, bw = w >> sub, bh = h >> sub;
        const int bd = c ? cur.bitDepthC : cur.bitDepth;
        const int maxVal = (1 << bd) - 1;
        Pel* dst = c == 0 ? cur.Y : c == 1 ? cur.U : cur.V;
        const int stride = c ? cur.cstride : cur.stride;
        dst += static_cast<std::ptrdiff_t>(y) * stride + x;
        std::int16_t* pr[2] = {predL0_, predL1_};
        for (int l = 0; l < 2; ++l) {
            if (!((lists >> l) & 1)) continue;
            if (c == 0) mcLuma(*ref[l], x, y, mf.mv[l][0], mf.mv[l][1], bw, bh, pr[l], bw);
            else mcChroma(*ref[l], c == 1 ? ref[l]->U : ref[l]->V, x, y, mf.mv[l][0], mf.mv[l][1], bw, bh, pr[l], bw);
        }
        if (!weighted) {
            if (lists == 3) {
                const int shift2 = 15 - bd, off2 = 1 << (shift2 - 1);
                for (int r = 0; r < bh; ++r)
                    for (int q = 0; q < bw; ++q)
                        dst[r * stride + q] = static_cast<Pel>(clip3(0, maxVal, (predL0_[r * bw + q] + predL1_[r * bw + q] + off2) >> shift2));
            } else {
                const std::int16_t* p = lists == 1 ? predL0_ : predL1_;
                const int shift1 = 14 - bd, off1 = 1 << (shift1 - 1);
                for (int r = 0; r < bh; ++r)
                    for (int q = 0; q < bw; ++q) dst[r * stride + q] = static_cast<Pel>(clip3(0, maxVal, (p[r * bw + q] + off1) >> shift1));
            }
        } else {
            const PredWeight& pw = sh.pw;
            const int shift1 = 14 - bd;
            const int log2Wd = (c ? pw.chromaLog2Denom : pw.lumaLog2Denom) + shift1;
            int wt[2] = {0, 0}, of[2] = {0, 0};
            for (int l = 0; l < 2; ++l)
                if ((lists >> l) & 1) {
                    const int r = clip3(0, 15, mf.refIdx[l]);
                    wt[l] = c ? pw.cw[l][r][c - 1] : pw.lw[l][r];
                    of[l] = c ? pw.co[l][r][c - 1] : pw.lo[l][r];
                }
            if (lists == 3) {
                for (int r = 0; r < bh; ++r)
                    for (int q = 0; q < bw; ++q)
                        dst[r * stride + q] = static_cast<Pel>(clip3(
                            0, maxVal,
                            (predL0_[r * bw + q] * wt[0] + predL1_[r * bw + q] * wt[1] + ((of[0] + of[1] + 1) << log2Wd)) >> (log2Wd + 1)));
            } else {
                const int l = lists == 1 ? 0 : 1;
                const std::int16_t* p = l == 0 ? predL0_ : predL1_;
                for (int r = 0; r < bh; ++r)
                    for (int q = 0; q < bw; ++q) {
                        const int v = log2Wd >= 1 ? ((p[r * bw + q] * wt[l] + (1 << (log2Wd - 1))) >> log2Wd) + of[l]
                                                  : p[r * bw + q] * wt[l] + of[l];
                        dst[r * stride + q] = static_cast<Pel>(clip3(0, maxVal, v));
                    }
            }
        }
    }
}

}  // namespace hevc
}  // namespace dtv
