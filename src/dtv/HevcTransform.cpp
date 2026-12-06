// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/HevcTransform.cpp
//  Layer:  Library libtuiradio-dtv (internal)
//
//  What this file does
//  -------------------
//  HEVC's inverse transforms (ITU-T H.265 8.6.4): the integer DCT of 4 to
//  32 points (the 32x32 matrix of 8.6.4.2, rows k of the N-point transform
//  being rows k * 32 / N of it), the 4x4 DST for intra luma, and transform
//  skip.  The columns go first, clipped to 16 bits, then the rows; the
//  zero part of the block (beyond the last coefficient) is skipped.
// ============================================================================
#include "HevcInternal.h"

namespace dtv {
namespace hevc {

namespace {

// The matrix's distinct magnitudes: |transMatrix[k][n]| depends only on
// ((2n + 1) * k) mod 128, folded into 0..32 (cos symmetry).
const int kCos[33] = {64, 90, 90, 90, 89, 88, 87, 85, 83, 82, 80, 78, 75, 73, 70, 67, 64,
                      61, 57, 54, 50, 46, 43, 38, 36, 31, 25, 22, 18, 13, 9,  4,  0};

struct Matrix {
    std::int8_t m[32][32];  // [k][n]
    Matrix() {
        for (int k = 0; k < 32; ++k)
            for (int n = 0; n < 32; ++n) {
                if (k == 0) {
                    m[k][n] = 64;
                    continue;
                }
                int j = ((2 * n + 1) * k) % 128;
                if (j > 64) j = 128 - j;
                int sign = 1;
                if (j > 32) {
                    j = 64 - j;
                    sign = -1;
                }
                m[k][n] = static_cast<std::int8_t>(sign * kCos[j]);
            }
    }
};
const Matrix& matrix() {
    static const Matrix mx;
    return mx;
}

const int kDst[4][4] = {{29, 55, 74, 84}, {74, 74, 0, -74}, {84, -29, -74, 55}, {55, -84, 74, -29}};

inline int clip16(long long v) { return v < -32768 ? -32768 : v > 32767 ? 32767 : static_cast<int>(v); }

}  // namespace

// coeff: n x n, [y * n + x] (x: horizontal frequency).  nzW / nzH: the
// columns / rows that may hold non-zero coefficients.
void inverseTransform(int* coeff, int log2Size, bool dst4x4, int bitDepth, std::int16_t* residual, int nzW, int nzH) {
    const int n = 1 << log2Size;
    const int step = 32 >> log2Size;  // row k of the n-point matrix is row k * step of the 32-point one
    const Matrix& M = matrix();
    int tmp[32 * 32];
    // 1. columns: e[x][y] = sum_k c[x][k] * M[k][y]; g = clip16((e + 64) >> 7)
    for (int x = 0; x < n; ++x) {
        if (x >= nzW) {
            for (int y = 0; y < n; ++y) tmp[y * n + x] = 0;
            continue;
        }
        for (int y = 0; y < n; ++y) {
            long long s = 0;
            if (dst4x4) {
                for (int k = 0; k < 4 && k < nzH; ++k) s += static_cast<long long>(coeff[k * n + x]) * kDst[k][y];
            } else {
                for (int k = 0; k < nzH; ++k) s += static_cast<long long>(coeff[k * n + x]) * M.m[k * step][y];
            }
            tmp[y * n + x] = clip16((s + 64) >> 7);
        }
    }
    // 2. rows; then bdShift = 20 - bitDepth
    const int bdShift = 20 - bitDepth;
    const long long rnd = 1ll << (bdShift - 1);
    for (int y = 0; y < n; ++y) {
        const int* row = tmp + y * n;
        for (int x = 0; x < n; ++x) {
            long long s = 0;
            if (dst4x4) {
                for (int k = 0; k < 4; ++k) s += static_cast<long long>(row[k]) * kDst[k][x];
            } else {
                for (int k = 0; k < nzW; ++k) s += static_cast<long long>(row[k]) * M.m[k * step][x];
            }
            residual[y * n + x] = static_cast<std::int16_t>(clip16((s + rnd) >> bdShift));
        }
    }
}

void transformSkip(const int* coeff, int log2Size, int bitDepth, std::int16_t* residual) {
    const int n = 1 << log2Size;
    const int tsShift = 5 + log2Size, bdShift = 20 - bitDepth;
    const long long rnd = 1ll << (bdShift - 1);
    for (int i = 0; i < n * n; ++i)
        residual[i] = static_cast<std::int16_t>(clip16((static_cast<long long>(coeff[i]) * (1ll << tsShift) + rnd) >> bdShift));
}

}  // namespace hevc
}  // namespace dtv
