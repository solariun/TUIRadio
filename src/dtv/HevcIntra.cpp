// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/HevcIntra.cpp
//  Layer:  Library libtuiradio-dtv (internal)
//
//  What this file does
//  -------------------
//  HEVC intra sample prediction (ITU-T H.265 8.4.4.2) from reference
//  samples already substituted (8.4.4.2.2, done by the caller): the
//  filtering of the references (8.4.4.2.3, with strong intra smoothing for
//  32x32 luma), planar (mode 0), DC (1, with its edge filter for luma) and
//  the 33 angular modes (2-34, with the edge filters of modes 10 and 26).
// ============================================================================
#include "HevcInternal.h"

#include <algorithm>
#include <cstdlib>

namespace dtv {
namespace hevc {

namespace {

const int kAngle[35] = {0,   0,   32,  26,  21,  17,  13,  9,   5,   2,   0,  -2, -5, -9, -13, -17, -21, -26,
                        -32, -26, -21, -17, -13, -9,  -5,  -2,  0,   2,   5,  9,  13, 17, 21,  26,  32};
const int kInvAngle[35] = {0,    0,    0,    0,    0,    0,    0,     0,     0,     0,     0,    -4096,
                           -1638, -910, -630, -482, -390, -315, -256, -315, -390, -482, -630, -910,
                           -1638, -4096, 0,    0,    0,    0,    0,     0,     0,     0,     0};

}  // namespace

void predictIntra(const IntraRefs& in, int mode, int log2Size, int cIdx, int bitDepth, bool strongSmoothing, Pel* dst,
                  int dstStride) {
    const int n = 1 << log2Size;
    const int maxVal = (1 << bitDepth) - 1;
    // left[0] = top[0] = p[-1][-1]; left[1 + y] = p[-1][y]; top[1 + x] = p[x][-1]; y, x up to 2n - 1.
    const Pel* L = in.left;
    const Pel* T = in.top;
    IntraRefs f;
    // 8.4.4.2.3: the filtering of neighbouring samples (luma only in 4:2:0).
    bool filter = false;
    if (cIdx == 0 && mode != 1 && n != 4) {
        const int minDist = std::min(std::abs(mode - 26), std::abs(mode - 10));
        const int thres = n == 8 ? 7 : n == 16 ? 1 : 0;
        filter = minDist > thres;
    }
    if (filter) {
        const int last = 2 * n;  // index of p[-1][2n-1] in left, p[2n-1][-1] in top
        const bool bilinear = strongSmoothing && n == 32 &&
                              std::abs(L[0] + T[last] - 2 * T[n]) < (1 << (bitDepth - 5)) &&
                              std::abs(L[0] + L[last] - 2 * L[n]) < (1 << (bitDepth - 5));
        if (bilinear) {
            f.left[0] = f.top[0] = L[0];
            for (int i = 0; i < 63; ++i) {
                f.left[1 + i] = static_cast<Pel>(((63 - i) * L[0] + (i + 1) * L[64] + 32) >> 6);
                f.top[1 + i] = static_cast<Pel>(((63 - i) * T[0] + (i + 1) * T[64] + 32) >> 6);
            }
            f.left[64] = L[64];
            f.top[64] = T[64];
        } else {
            f.left[0] = f.top[0] = static_cast<Pel>((L[1] + 2 * L[0] + T[1] + 2) >> 2);
            for (int i = 1; i < last; ++i) {
                f.left[i] = static_cast<Pel>((L[i + 1] + 2 * L[i] + L[i - 1] + 2) >> 2);
                f.top[i] = static_cast<Pel>((T[i + 1] + 2 * T[i] + T[i - 1] + 2) >> 2);
            }
            // (i = 1 uses L[0] / T[0], the corner, for p[-1][-1])
            f.left[last] = L[last];
            f.top[last] = T[last];
        }
        L = f.left;
        T = f.top;
    }

    if (mode == 0) {  // planar
        const int shift = log2Size + 1;
        for (int y = 0; y < n; ++y)
            for (int x = 0; x < n; ++x)
                dst[y * dstStride + x] = static_cast<Pel>(((n - 1 - x) * L[1 + y] + (x + 1) * T[1 + n] + (n - 1 - y) * T[1 + x] +
                                                           (y + 1) * L[1 + n] + n) >> shift);
        return;
    }
    if (mode == 1) {  // DC
        int sum = n;
        for (int i = 0; i < n; ++i) sum += T[1 + i] + L[1 + i];
        const int dc = sum >> (log2Size + 1);
        for (int y = 0; y < n; ++y)
            for (int x = 0; x < n; ++x) dst[y * dstStride + x] = static_cast<Pel>(dc);
        if (cIdx == 0 && n < 32) {
            dst[0] = static_cast<Pel>((L[1] + 2 * dc + T[1] + 2) >> 2);
            for (int x = 1; x < n; ++x) dst[x] = static_cast<Pel>((T[1 + x] + 3 * dc + 2) >> 2);
            for (int y = 1; y < n; ++y) dst[y * dstStride] = static_cast<Pel>((L[1 + y] + 3 * dc + 2) >> 2);
        }
        return;
    }
    // angular
    const int angle = kAngle[mode];
    int refBuf[3 * 64 + 1];
    int* ref = refBuf + 64;  // ref[-n .. 2n]
    if (mode >= 18) {
        for (int x = 0; x <= n; ++x) ref[x] = T[x];  // p[-1 + x][-1]
        if (angle < 0) {
            const int last = (n * angle) >> 5;
            if (last < -1)
                for (int x = last; x <= -1; ++x) ref[x] = L[(x * kInvAngle[mode] + 128) >> 8];  // p[-1][-1 + ((x*inv+128)>>8)]
        } else {
            for (int x = n + 1; x <= 2 * n; ++x) ref[x] = T[x];
        }
        for (int y = 0; y < n; ++y) {
            const int idx = ((y + 1) * angle) >> 5, fact = ((y + 1) * angle) & 31;
            Pel* row = dst + y * dstStride;
            if (fact)
                for (int x = 0; x < n; ++x) row[x] = static_cast<Pel>(((32 - fact) * ref[x + idx + 1] + fact * ref[x + idx + 2] + 16) >> 5);
            else
                for (int x = 0; x < n; ++x) row[x] = static_cast<Pel>(ref[x + idx + 1]);
        }
        if (mode == 26 && cIdx == 0 && n < 32)
            for (int y = 0; y < n; ++y) dst[y * dstStride] = static_cast<Pel>(clip3(0, maxVal, T[1] + ((L[1 + y] - L[0]) >> 1)));
    } else {
        for (int x = 0; x <= n; ++x) ref[x] = L[x];  // p[-1][-1 + x]
        if (angle < 0) {
            const int last = (n * angle) >> 5;
            if (last < -1)
                for (int x = last; x <= -1; ++x) ref[x] = T[(x * kInvAngle[mode] + 128) >> 8];
        } else {
            for (int x = n + 1; x <= 2 * n; ++x) ref[x] = L[x];
        }
        for (int x = 0; x < n; ++x) {
            const int idx = ((x + 1) * angle) >> 5, fact = ((x + 1) * angle) & 31;
            if (fact)
                for (int y = 0; y < n; ++y)
                    dst[y * dstStride + x] = static_cast<Pel>(((32 - fact) * ref[y + idx + 1] + fact * ref[y + idx + 2] + 16) >> 5);
            else
                for (int y = 0; y < n; ++y) dst[y * dstStride + x] = static_cast<Pel>(ref[y + idx + 1]);
        }
        if (mode == 10 && cIdx == 0 && n < 32)
            for (int x = 0; x < n; ++x) dst[x] = static_cast<Pel>(clip3(0, maxVal, L[1] + ((T[1 + x] - T[0]) >> 1)));
    }
}

}  // namespace hevc
}  // namespace dtv
