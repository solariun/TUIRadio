// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/HevcFilter.cpp
//  Layer:  Library libtuiradio-dtv (internal)
//
//  What this file does
//  -------------------
//  The in-loop filters of ITU-T H.265 run on a whole decoded picture:
//
//    deblockPicture  8.7.2: the boundary strength of every transform /
//                    prediction block edge on the 8x8 grid (intra, coded
//                    coefficients, motion), then all vertical edges and all
//                    horizontal edges: luma strong / normal filters with
//                    the beta / tc decisions, chroma where the strength is 2.
//    saoPicture      8.7.3: band offset and edge offset per CTB and
//                    component, from the deblocked samples, respecting the
//                    slice and tile boundary rules.
// ============================================================================
#include "HevcDecoder.h"

#include <algorithm>
#include <cstdlib>

namespace dtv {
namespace hevc {

namespace {

const std::uint8_t kBeta[52] = {0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  6,  7,
                                8,  9,  10, 11, 12, 13, 14, 15, 16, 17, 18, 20, 22, 24, 26, 28, 30, 32,
                                34, 36, 38, 40, 42, 44, 46, 48, 50, 52, 54, 56, 58, 60, 62, 64};
const std::uint8_t kTc[54] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1,  1,  1,  1,  1,  1,  1,  1, 1,
                              2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 5, 5, 6, 6, 7, 8, 9, 10, 11, 13, 14, 16, 18, 20, 22, 24};
const std::uint8_t kChromaQp[14] = {29, 30, 31, 32, 33, 33, 34, 34, 35, 35, 36, 36, 37, 37};

inline int chromaQpOf(int qPi) {
    if (qPi < 30) return qPi;
    if (qPi > 43) return qPi - 6;
    return kChromaQp[qPi - 30];
}

inline bool mvFar(const std::int16_t* a, const std::int16_t* b) { return std::abs(a[0] - b[0]) >= 4 || std::abs(a[1] - b[1]) >= 4; }

// 8.7.2.4: the motion part of the boundary strength.
int motionBs(const Blk& p, const SliceInfo& sp, const Blk& q, const SliceInfo& sq) {
    const int np = (p.predFlags & 1) + ((p.predFlags >> 1) & 1);
    const int nq = (q.predFlags & 1) + ((q.predFlags >> 1) & 1);
    if (np != nq) return 1;
    auto ref = [](const Blk& b, const SliceInfo& s, int X) -> const Frame* {
        const int r = b.refIdx[X];
        return r >= 0 && r < 16 ? s.refList[X][r] : 0;
    };
    if (np == 1) {
        const int Xp = (p.predFlags & 1) ? 0 : 1, Xq = (q.predFlags & 1) ? 0 : 1;
        if (ref(p, sp, Xp) != ref(q, sq, Xq)) return 1;
        return mvFar(p.mv[Xp], q.mv[Xq]) ? 1 : 0;
    }
    const Frame* p0 = ref(p, sp, 0);
    const Frame* p1 = ref(p, sp, 1);
    const Frame* q0 = ref(q, sq, 0);
    const Frame* q1 = ref(q, sq, 1);
    if (!((p0 == q0 && p1 == q1) || (p0 == q1 && p1 == q0))) return 1;
    if (p0 != p1) {
        if (p0 == q0) return (mvFar(p.mv[0], q.mv[0]) || mvFar(p.mv[1], q.mv[1])) ? 1 : 0;
        return (mvFar(p.mv[0], q.mv[1]) || mvFar(p.mv[1], q.mv[0])) ? 1 : 0;
    }
    return ((mvFar(p.mv[0], q.mv[0]) || mvFar(p.mv[1], q.mv[1])) && (mvFar(p.mv[0], q.mv[1]) || mvFar(p.mv[1], q.mv[0]))) ? 1 : 0;
}

// Four lines of a luma edge.  pix points at q0 of the first line; `across`
// steps from q0 to q1, `along` to the next line.
void filterLuma(Pel* pix, std::ptrdiff_t across, std::ptrdiff_t along, int beta, int tc, bool noP, bool noQ, int maxV) {
#define P(i, k) pix[(k) * along - ((i) + 1) * across]
#define Q(i, k) pix[(k) * along + (i) * across]
    const int dp0 = std::abs(P(2, 0) - 2 * P(1, 0) + P(0, 0)), dp3 = std::abs(P(2, 3) - 2 * P(1, 3) + P(0, 3));
    const int dq0 = std::abs(Q(2, 0) - 2 * Q(1, 0) + Q(0, 0)), dq3 = std::abs(Q(2, 3) - 2 * Q(1, 3) + Q(0, 3));
    const int dpq0 = dp0 + dq0, dpq3 = dp3 + dq3, dp = dp0 + dp3, dq = dq0 + dq3;
    if (dpq0 + dpq3 >= beta) return;
    auto dSam = [&](int dpq, int k) {
        return 2 * dpq < (beta >> 2) && std::abs(P(3, k) - P(0, k)) + std::abs(Q(0, k) - Q(3, k)) < (beta >> 3) &&
               std::abs(P(0, k) - Q(0, k)) < ((5 * tc + 1) >> 1);
    };
    const bool strong = dSam(dpq0, 0) && dSam(dpq3, 3);
    const bool dEp = dp < ((beta + (beta >> 1)) >> 3), dEq = dq < ((beta + (beta >> 1)) >> 3);
    for (int k = 0; k < 4; ++k) {
        const int p0 = P(0, k), p1 = P(1, k), p2 = P(2, k), p3 = P(3, k);
        const int q0 = Q(0, k), q1 = Q(1, k), q2 = Q(2, k), q3 = Q(3, k);
        if (strong) {
            const int t2 = 2 * tc;
            if (!noP) {
                P(0, k) = static_cast<Pel>(clip3(p0 - t2, p0 + t2, (p2 + 2 * p1 + 2 * p0 + 2 * q0 + q1 + 4) >> 3));
                P(1, k) = static_cast<Pel>(clip3(p1 - t2, p1 + t2, (p2 + p1 + p0 + q0 + 2) >> 2));
                P(2, k) = static_cast<Pel>(clip3(p2 - t2, p2 + t2, (2 * p3 + 3 * p2 + p1 + p0 + q0 + 4) >> 3));
            }
            if (!noQ) {
                Q(0, k) = static_cast<Pel>(clip3(q0 - t2, q0 + t2, (p1 + 2 * p0 + 2 * q0 + 2 * q1 + q2 + 4) >> 3));
                Q(1, k) = static_cast<Pel>(clip3(q1 - t2, q1 + t2, (p0 + q0 + q1 + q2 + 2) >> 2));
                Q(2, k) = static_cast<Pel>(clip3(q2 - t2, q2 + t2, (p0 + q0 + q1 + 3 * q2 + 2 * q3 + 4) >> 3));
            }
        } else {
            int d = (9 * (q0 - p0) - 3 * (q1 - p1) + 8) >> 4;
            if (std::abs(d) >= tc * 10) continue;
            d = clip3(-tc, tc, d);
            if (!noP) P(0, k) = static_cast<Pel>(clip3(0, maxV, p0 + d));
            if (!noQ) Q(0, k) = static_cast<Pel>(clip3(0, maxV, q0 - d));
            const int t1 = tc >> 1;
            if (dEp && !noP) P(1, k) = static_cast<Pel>(clip3(0, maxV, p1 + clip3(-t1, t1, (((p2 + p0 + 1) >> 1) - p1 + d) >> 1)));
            if (dEq && !noQ) Q(1, k) = static_cast<Pel>(clip3(0, maxV, q1 + clip3(-t1, t1, (((q2 + q0 + 1) >> 1) - q1 - d) >> 1)));
        }
    }
#undef P
#undef Q
}

// Two lines of a chroma edge (one luma 4-sample unit in 4:2:0).
void filterChroma(Pel* pix, std::ptrdiff_t across, std::ptrdiff_t along, int lines, int tc, bool noP, bool noQ, int maxV) {
    for (int k = 0; k < lines; ++k) {
        Pel* s = pix + k * along;
        const int p0 = s[-across], p1 = s[-2 * across], q0 = s[0], q1 = s[across];
        const int d = clip3(-tc, tc, ((((q0 - p0) * 4) + p1 - q1 + 4) >> 3));
        if (!noP) s[-across] = static_cast<Pel>(clip3(0, maxV, p0 + d));
        if (!noQ) s[0] = static_cast<Pel>(clip3(0, maxV, q0 - d));
    }
}

}  // namespace

void deblockPicture(PicContext& pic) {
    const Sps& sps = *pic.sps;
    const Pps& pps = *pic.pps;
    Frame& f = *pic.frame;
    const int W = sps.width, H = sps.height;
    const int bw = pic.blkW, bh = pic.blkH;
    const int maxY = (1 << sps.bitDepth) - 1, maxC = (1 << sps.bitDepthC) - 1;
    const bool chroma = sps.chromaFormat == 1;
    std::vector<std::uint8_t> bs(static_cast<std::size_t>(bw * bh));

    for (int dir = 0; dir < 2; ++dir) {  // 0: vertical edges, 1: horizontal
        const std::uint16_t edgeMask = dir == 0 ? (BlkTuEdgeV | BlkPuEdgeV) : (BlkTuEdgeH | BlkPuEdgeH);
        const std::uint16_t tuMask = dir == 0 ? BlkTuEdgeV : BlkTuEdgeH;
        std::fill(bs.begin(), bs.end(), 0);
        // strengths
        for (int by = 0; by < bh; ++by)
            for (int bx = 0; bx < bw; ++bx) {
                const int x = bx * 4, y = by * 4;
                if (dir == 0 ? (x == 0 || (x & 7)) : (y == 0 || (y & 7))) continue;
                const Blk& q = pic.blk[static_cast<std::size_t>(by * bw + bx)];
                if (!(q.flags & edgeMask) || q.slice < 0) continue;
                const Blk& p = dir == 0 ? pic.blk[static_cast<std::size_t>(by * bw + bx - 1)] : pic.blk[static_cast<std::size_t>((by - 1) * bw + bx)];
                if (p.slice < 0) continue;
                const SliceInfo& sq = pic.slices[static_cast<std::size_t>(q.slice)];
                const SliceInfo& sp = pic.slices[static_cast<std::size_t>(p.slice)];
                if (sq.deblockingDisabled) continue;
                if (sp.sliceAddrRs != sq.sliceAddrRs && !sq.loopFilterAcrossSlices) continue;
                if (!pps.loopFilterAcrossTiles && pic.tileOf(x, y) != pic.tileOf(dir == 0 ? x - 1 : x, dir == 0 ? y : y - 1)) continue;
                int s;
                if ((p.flags | q.flags) & BlkIntra) s = 2;
                else if ((q.flags & tuMask) && ((p.flags | q.flags) & BlkCodedLuma)) s = 1;
                else s = motionBs(p, sp, q, sq);
                bs[static_cast<std::size_t>(by * bw + bx)] = static_cast<std::uint8_t>(s);
            }
        // luma
        const std::ptrdiff_t across = dir == 0 ? 1 : f.stride, along = dir == 0 ? f.stride : 1;
        for (int by = 0; by < bh; ++by)
            for (int bx = 0; bx < bw; ++bx) {
                const int s = bs[static_cast<std::size_t>(by * bw + bx)];
                if (!s) continue;
                const int x = bx * 4, y = by * 4;
                const Blk& q = pic.blk[static_cast<std::size_t>(by * bw + bx)];
                const Blk& p = dir == 0 ? pic.blk[static_cast<std::size_t>(by * bw + bx - 1)] : pic.blk[static_cast<std::size_t>((by - 1) * bw + bx)];
                const SliceInfo& sq = pic.slices[static_cast<std::size_t>(q.slice)];
                const int qpL = (q.qp + p.qp + 1) >> 1;
                const int beta = kBeta[clip3(0, 51, qpL + sq.betaOffsetDiv2 * 2)] * (1 << (sps.bitDepth - 8));
                const int tc = kTc[clip3(0, 53, qpL + 2 * (s - 1) + sq.tcOffsetDiv2 * 2)] * (1 << (sps.bitDepth - 8));
                if (!tc) continue;
                filterLuma(f.Y + static_cast<std::ptrdiff_t>(y) * f.stride + x, across, along, beta, tc, (p.flags & BlkNoFilter) != 0,
                           (q.flags & BlkNoFilter) != 0, maxY);
            }
        // chroma: strength 2 on the 8x8 chroma grid
        if (chroma) {
            const std::ptrdiff_t cacross = dir == 0 ? 1 : f.cstride, calong = dir == 0 ? f.cstride : 1;
            for (int by = 0; by < bh; ++by)
                for (int bx = 0; bx < bw; ++bx) {
                    if (bs[static_cast<std::size_t>(by * bw + bx)] != 2) continue;
                    const int x = bx * 4, y = by * 4;
                    if (dir == 0 ? (x & 15) : (y & 15)) continue;
                    const Blk& q = pic.blk[static_cast<std::size_t>(by * bw + bx)];
                    const Blk& p = dir == 0 ? pic.blk[static_cast<std::size_t>(by * bw + bx - 1)] : pic.blk[static_cast<std::size_t>((by - 1) * bw + bx)];
                    const SliceInfo& sq = pic.slices[static_cast<std::size_t>(q.slice)];
                    const int qpAvg = (q.qp + p.qp + 1) >> 1;
                    for (int c = 0; c < 2; ++c) {
                        const int qpc = chromaQpOf(qpAvg + (c == 0 ? pps.cbQpOffset : pps.crQpOffset));
                        const int tc = kTc[clip3(0, 53, qpc + 2 + sq.tcOffsetDiv2 * 2)] * (1 << (sps.bitDepthC - 8));
                        if (!tc) continue;
                        Pel* plane = c == 0 ? f.U : f.V;
                        filterChroma(plane + static_cast<std::ptrdiff_t>(y / 2) * f.cstride + x / 2, cacross, calong, 2, tc,
                                     (p.flags & BlkNoFilter) != 0, (q.flags & BlkNoFilter) != 0, maxC);
                    }
                }
        }
    }
    (void)W;
    (void)H;
}

// ---------------------------------------------------------------------- SAO --

// One sample of edge offset with every check (CTB edges, the picture's,
// neighbours not to be read, samples not to be filtered).
inline void saoEdgeOne(const PicContext& pic, const Pel* src, Pel* plane, int stride, int x, int y, int x0, int y0, int ctbS,
                       int pw, int ph, int hx0, int hx1, int vy0, int vy1, std::ptrdiff_t o0, std::ptrdiff_t o1,
                       const bool (&ok)[3][3], bool anyNoFilter, int sub, int maxV, const int* off) {
    const int ax = x + hx0, ay = y + vy0, bx = x + hx1, by2 = y + vy1;
    if (ax < 0 || ay < 0 || bx < 0 || by2 < 0 || ax >= pw || bx >= pw || ay >= ph || by2 >= ph) return;
    const int dax = ax < x0 ? -1 : ax >= x0 + ctbS ? 1 : 0, day = ay < y0 ? -1 : ay >= y0 + ctbS ? 1 : 0;
    const int dbx = bx < x0 ? -1 : bx >= x0 + ctbS ? 1 : 0, dby = by2 < y0 ? -1 : by2 >= y0 + ctbS ? 1 : 0;
    if (!ok[day + 1][dax + 1] || !ok[dby + 1][dbx + 1]) return;
    if (anyNoFilter && (pic.at(x << sub, y << sub).flags & BlkNoFilter)) return;
    const Pel* s = src + static_cast<std::ptrdiff_t>(y) * stride + x;
    const int v = *s;
    const int a = s[o0], b = s[o1];
    int e = 2 + (v > a) - (v < a) + (v > b) - (v < b);
    if (e == 2) return;  // (edgeIdx 0)
    if (e < 2) e += 1;   // 0 -> 1, 1 -> 2
    plane[static_cast<std::ptrdiff_t>(y) * stride + x] = static_cast<Pel>(clip3(0, maxV, v + off[e]));
}

void saoPicture(PicContext& pic) {
    const Sps& sps = *pic.sps;
    const Pps& pps = *pic.pps;
    const Layout& L = *pic.layout;
    Frame& f = *pic.frame;
    const int Wc = sps.picWCtb, Hc = sps.picHCtb;
    bool anyNoFilter = false;
    for (std::size_t i = 0; i < pic.blk.size() && !anyNoFilter; ++i)
        if (pic.blk[i].flags & BlkNoFilter) anyNoFilter = true;
    static const int kHPos[4][2] = {{-1, 1}, {0, 0}, {-1, 1}, {1, -1}};
    static const int kVPos[4][2] = {{0, 0}, {-1, 1}, {-1, 1}, {-1, 1}};
    const int nComp = sps.chromaFormat ? 3 : 1;
    std::vector<Pel> copy;
    for (int c = 0; c < nComp; ++c) {
        // anything to do for this component?
        bool any = false;
        for (std::size_t i = 0; i < pic.sao.size() && !any; ++i)
            if (pic.ctbSlice[i] >= 0 && pic.sao[i].type[c]) any = true;
        if (!any) continue;
        const int sub = c ? 1 : 0;
        Pel* plane = c == 0 ? f.Y : c == 1 ? f.U : f.V;
        const int stride = c ? f.cstride : f.stride;
        const int pw = c ? f.cw : f.w, ph = c ? f.ch : f.h;
        const int bd = c ? sps.bitDepthC : sps.bitDepth;
        const int maxV = (1 << bd) - 1;
        const int offShift = bd - std::min(bd, 10);
        // the deblocked samples (SAO reads them, writes the plane)
        copy.assign(static_cast<std::size_t>(stride) * static_cast<std::size_t>(ph + 2), 0);
        Pel* src = &copy[static_cast<std::size_t>(stride)];  // one spare row above
        for (int y = 0; y < ph; ++y)
            std::memcpy(src + static_cast<std::ptrdiff_t>(y) * stride, plane + static_cast<std::ptrdiff_t>(y) * stride, sizeof(Pel) * static_cast<std::size_t>(pw));
        const int ctbS = sps.ctbSize >> sub;
        for (int ry = 0; ry < Hc; ++ry)
            for (int rx = 0; rx < Wc; ++rx) {
                const int rs = ry * Wc + rx;
                if (pic.ctbSlice[static_cast<std::size_t>(rs)] < 0) continue;
                const SaoParams& sp = pic.sao[static_cast<std::size_t>(rs)];
                const int type = sp.type[c];
                if (!type) continue;
                const int x0 = rx * ctbS, y0 = ry * ctbS;
                const int x1 = std::min(x0 + ctbS, pw), y1 = std::min(y0 + ctbS, ph);
                int off[5] = {0, sp.offset[c][0] * (1 << offShift), sp.offset[c][1] * (1 << offShift), sp.offset[c][2] * (1 << offShift),
                              sp.offset[c][3] * (1 << offShift)};
                if (type == 1) {
                    int table[32] = {0};
                    for (int k = 0; k < 4; ++k) table[(k + sp.bandPos[c]) & 31] = k + 1;
                    const int shift = bd - 5;
                    for (int y = y0; y < y1; ++y)
                        for (int x = x0; x < x1; ++x) {
                            if (anyNoFilter && (pic.at(x << sub, y << sub).flags & BlkNoFilter)) continue;
                            const int v = src[static_cast<std::ptrdiff_t>(y) * stride + x];
                            plane[static_cast<std::ptrdiff_t>(y) * stride + x] = static_cast<Pel>(clip3(0, maxV, v + off[table[v >> shift]]));
                        }
                    continue;
                }
                // edge offset: which neighbouring CTBs may be read
                const int cls = sp.eoClass[c];
                const int cTs = L.rsToTs[static_cast<std::size_t>(rs)];
                const SliceInfo& cs = pic.slices[static_cast<std::size_t>(pic.ctbSlice[static_cast<std::size_t>(rs)])];
                bool ok[3][3];
                for (int dy = -1; dy <= 1; ++dy)
                    for (int dx = -1; dx <= 1; ++dx) {
                        bool a = true;
                        const int nx = rx + dx, ny = ry + dy;
                        if (nx < 0 || ny < 0 || nx >= Wc || ny >= Hc) {
                            a = false;
                        } else if (dx || dy) {
                            const int nrs = ny * Wc + nx;
                            const int ns = pic.ctbSlice[static_cast<std::size_t>(nrs)];
                            if (ns < 0) {
                                a = false;
                            } else {
                                const SliceInfo& nsl = pic.slices[static_cast<std::size_t>(ns)];
                                const int nTs = L.rsToTs[static_cast<std::size_t>(nrs)];
                                if (nsl.sliceAddrRs != cs.sliceAddrRs) {
                                    if (nTs < cTs && !cs.loopFilterAcrossSlices) a = false;
                                    if (nTs > cTs && !nsl.loopFilterAcrossSlices) a = false;
                                }
                                if (!pps.loopFilterAcrossTiles && L.tileId[static_cast<std::size_t>(nTs)] != L.tileId[static_cast<std::size_t>(cTs)]) a = false;
                            }
                        }
                        ok[dy + 1][dx + 1] = a;
                    }
                const int hx0 = kHPos[cls][0], hx1 = kHPos[cls][1], vy0 = kVPos[cls][0], vy1 = kVPos[cls][1];
                const std::ptrdiff_t o0 = static_cast<std::ptrdiff_t>(vy0) * stride + hx0, o1 = static_cast<std::ptrdiff_t>(vy1) * stride + hx1;
                // edgeIdx 0..4 (2 + the two signs) -> its offset (8.7.3.2:
                // 0, 1, 2 become 1, 2, 0)
                const int oe0 = off[1], oe1 = off[2], oe3 = off[3], oe4 = off[4];
                for (int y = y0; y < y1; ++y) {
                    const bool edgeY = y == y0 || y == y1 - 1;
                    if (!edgeY && !anyNoFilter && x1 - x0 > 2) {
                        // Inside the CTB both neighbours are too: no checks,
                        // no branches (so the compiler vectorizes the row).
                        const Pel* s = src + static_cast<std::ptrdiff_t>(y) * stride;
                        Pel* d = plane + static_cast<std::ptrdiff_t>(y) * stride;
                        for (int x = x0 + 1; x < x1 - 1; ++x) {
                            const int v = s[x], a = s[x + o0], b = s[x + o1];
                            const int e = (v > a) - (v < a) + (v > b) - (v < b);  // -2..2
                            const int o = e == -2 ? oe0 : e == -1 ? oe1 : e == 1 ? oe3 : e == 2 ? oe4 : 0;
                            const int r = v + o;
                            d[x] = static_cast<Pel>(r < 0 ? 0 : r > maxV ? maxV : r);
                        }
                        // the row's two ends: the general path below
                        for (int k = 0; k < 2; ++k) {
                            const int x = k ? x1 - 1 : x0;
                            saoEdgeOne(pic, src, plane, stride, x, y, x0, y0, ctbS, pw, ph, hx0, hx1, vy0, vy1, o0, o1, ok,
                                       anyNoFilter, sub, maxV, off);
                        }
                        continue;
                    }
                    for (int x = x0; x < x1; ++x) {
                        if ((edgeY || x == x0 || x == x1 - 1)) {
                            // a neighbour may lie in another CTB (or outside the picture)
                            const int ax = x + hx0, ay = y + vy0, bx = x + hx1, by2 = y + vy1;
                            if (ax < 0 || ay < 0 || bx < 0 || by2 < 0 || ax >= pw || bx >= pw || ay >= ph || by2 >= ph) continue;
                            const int dax = ax < x0 ? -1 : ax >= x0 + ctbS ? 1 : 0, day = ay < y0 ? -1 : ay >= y0 + ctbS ? 1 : 0;
                            const int dbx = bx < x0 ? -1 : bx >= x0 + ctbS ? 1 : 0, dby = by2 < y0 ? -1 : by2 >= y0 + ctbS ? 1 : 0;
                            if (!ok[day + 1][dax + 1] || !ok[dby + 1][dbx + 1]) continue;
                        }
                        if (anyNoFilter && (pic.at(x << sub, y << sub).flags & BlkNoFilter)) continue;
                        const Pel* s = src + static_cast<std::ptrdiff_t>(y) * stride + x;
                        const int v = *s;
                        const int a = s[o0], b = s[o1];
                        int e = 2 + (v > a) - (v < a) + (v > b) - (v < b);
                        if (e == 2) continue;  // (edgeIdx 0)
                        if (e < 2) e += 1;     // 0 -> 1, 1 -> 2
                        plane[static_cast<std::ptrdiff_t>(y) * stride + x] = static_cast<Pel>(clip3(0, maxV, v + off[e]));
                    }
                }
            }
    }
}

}  // namespace hevc
}  // namespace dtv
