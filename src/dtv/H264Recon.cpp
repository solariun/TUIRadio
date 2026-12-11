// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/H264Recon.cpp
//  Layer:  Library libtuiradio-dtv
//
//  H.264 reconstruction (ITU-T H.264 clause 8): scaling and the inverse
//  transforms (8.5), intra prediction (8.3), inter prediction samples
//  (8.4.2), the deblocking filter (8.7).
// ============================================================================
#include "H264Internal.h"
#include "H264Tables.h"

#include <cstdlib>
#include <cstring>

namespace dtv {
namespace h264 {

namespace {
// normAdjust4x4 (8-315): v for positions (even, even), (odd, odd), others.
const int kV[6][3] = {{10, 16, 13}, {11, 18, 14}, {13, 20, 16}, {14, 23, 18}, {16, 25, 20}, {18, 29, 23}};
inline int vAt(int m, int pos) {
    const int i = pos >> 2, j = pos & 3;
    return (i & 1) == 0 && (j & 1) == 0 ? kV[m][0] : (i & 1) && (j & 1) ? kV[m][1] : kV[m][2];
}
// normAdjust8x8 (8-318): v for the six position classes below.
const int kV8[6][6] = {{20, 18, 32, 19, 25, 24}, {22, 19, 35, 21, 28, 26}, {26, 23, 42, 24, 33, 31},
                       {28, 25, 45, 26, 35, 33}, {32, 28, 51, 30, 40, 38}, {36, 32, 58, 34, 46, 43}};
inline int v8At(int m, int pos) {
    const int i = pos >> 3, j = pos & 7;
    if (i % 4 == 0 && j % 4 == 0) return kV8[m][0];
    if (i % 2 == 1 && j % 2 == 1) return kV8[m][1];
    if (i % 4 == 2 && j % 4 == 2) return kV8[m][2];
    if ((i % 4 == 0 && j % 2 == 1) || (i % 2 == 1 && j % 4 == 0)) return kV8[m][3];
    if ((i % 4 == 0 && j % 4 == 2) || (i % 4 == 2 && j % 4 == 0)) return kV8[m][4];
    return kV8[m][5];
}
const int kQpPeriod = 6;
// The shifts of 8.5.12.1 (4x4: qP / 6 against 4), 8.5.13.1 (8x8: against 6)
// and 8.5.10 (Intra 16x16 DC: against 6).
const int kShift4 = 4, kShift8 = 6, kShiftDc = 6, kChromaDcShift = 5;

// A product of a stream's level and a scale, clamped: a damaged stream may
// send any number, a valid one stays far inside (8.5.12.1).
inline int clampScaled(long long v) {
    return static_cast<int>(v < -kMaxScaled ? -kMaxScaled : v > kMaxScaled ? kMaxScaled : v);
}
inline int scaleShift(long long v, int qp, int shift) {
    const int q6 = qp / kQpPeriod;
    if (q6 >= shift) return clampScaled(v * (1ll << (q6 - shift)));
    return clampScaled((v + (1ll << (shift - 1 - q6))) >> (shift - q6));
}
}  // namespace

int chromaQp(int qp, int offset) {
    const int qpi = clip3(0, 51, qp + offset);
    return qpi < 30 ? qpi : kChromaQp[qpi - 30];
}

void buildLevelScale(const std::uint8_t lists4[6][16], const std::uint8_t lists8[2][64], LevelScale& out) {
    for (int m = 0; m < kQpPeriod; ++m) {
        for (int l = 0; l < LevelScale::kLists4; ++l)
            for (int k = 0; k < 16; ++k) out.s4[l][m][k] = lists4[l][k] * vAt(m, k);
        for (int l = 0; l < LevelScale::kLists8; ++l)
            for (int k = 0; k < 64; ++k) out.s8[l][m][k] = lists8[l][k] * v8At(m, k);
    }
}

int dequant4(int level, int levelScale, int qp) {
    return scaleShift(static_cast<long long>(level) * levelScale, qp, kShift4);
}
int dequant8(int level, int levelScale, int qp) {
    return scaleShift(static_cast<long long>(level) * levelScale, qp, kShift8);
}

void dequantIdctAdd(int* d, std::uint8_t* dst, int stride) {
    int f[16];
    for (int i = 0; i < 4; ++i) {  // rows
        const int* r = d + 4 * i;
        const int e0 = r[0] + r[2], e1 = r[0] - r[2], e2 = (r[1] >> 1) - r[3], e3 = r[1] + (r[3] >> 1);
        f[4 * i + 0] = e0 + e3;
        f[4 * i + 1] = e1 + e2;
        f[4 * i + 2] = e1 - e2;
        f[4 * i + 3] = e0 - e3;
    }
    for (int j = 0; j < 4; ++j) {  // columns
        const int g0 = f[j] + f[8 + j], g1 = f[j] - f[8 + j], g2 = (f[4 + j] >> 1) - f[12 + j], g3 = f[4 + j] + (f[12 + j] >> 1);
        const int h[4] = {g0 + g3, g1 + g2, g1 - g2, g0 - g3};
        for (int i = 0; i < 4; ++i) {
            std::uint8_t& p = dst[i * stride + j];
            p = clip1(p + ((h[i] + 32) >> 6));
        }
    }
}

namespace {
// The one-dimensional 8-point inverse transform of 8.5.13.2, in place over
// in[0], in[step], ... in[7 * step].
void idct8Line(int* in, int step) {
    const int d0 = in[0], d1 = in[step], d2 = in[2 * step], d3 = in[3 * step], d4 = in[4 * step], d5 = in[5 * step],
              d6 = in[6 * step], d7 = in[7 * step];
    const int a0 = d0 + d4, a4 = d0 - d4, a2 = (d2 >> 1) - d6, a6 = d2 + (d6 >> 1);
    const int b0 = a0 + a6, b2 = a4 + a2, b4 = a4 - a2, b6 = a0 - a6;
    const int a1 = -d3 + d5 - d7 - (d7 >> 1), a3 = d1 + d7 - d3 - (d3 >> 1);
    const int a5 = -d1 + d7 + d5 + (d5 >> 1), a7 = d3 + d5 + d1 + (d1 >> 1);
    const int b1 = a1 + (a7 >> 2), b7 = a7 - (a1 >> 2), b3 = a3 + (a5 >> 2), b5 = (a3 >> 2) - a5;
    in[0] = b0 + b7;
    in[step] = b2 + b5;
    in[2 * step] = b4 + b3;
    in[3 * step] = b6 + b1;
    in[4 * step] = b6 - b1;
    in[5 * step] = b4 - b3;
    in[6 * step] = b2 - b5;
    in[7 * step] = b0 - b7;
}
}  // namespace

void idct8Add(int* d, std::uint8_t* dst, int stride) {
    for (int i = 0; i < 8; ++i) idct8Line(d + 8 * i, 1);  // rows
    for (int j = 0; j < 8; ++j) idct8Line(d + j, 8);      // columns
    for (int i = 0; i < 8; ++i)
        for (int j = 0; j < 8; ++j) {
            std::uint8_t& p = dst[i * stride + j];
            p = clip1(p + ((d[8 * i + j] + 32) >> 6));
        }
}

void lumaDcInverse(const int* c, int qp, int levelScale00, int* dc) {
    int f[16], g[16];
    for (int i = 0; i < 4; ++i) {
        const int* r = c + 4 * i;
        const int a = r[0] + r[1], b = r[0] - r[1], e = r[2] + r[3], h = r[2] - r[3];
        f[4 * i + 0] = a + e;  // rows of [1 1 1 1; 1 1 -1 -1; 1 -1 -1 1; 1 -1 1 -1]
        f[4 * i + 1] = a - e;
        f[4 * i + 2] = b - h;
        f[4 * i + 3] = b + h;
    }
    for (int j = 0; j < 4; ++j) {
        const int a = f[j] + f[4 + j], b = f[j] - f[4 + j], e = f[8 + j] + f[12 + j], h = f[8 + j] - f[12 + j];
        g[j] = a + e;
        g[4 + j] = a - e;
        g[8 + j] = b - h;
        g[12 + j] = b + h;
    }
    for (int k = 0; k < 16; ++k) dc[k] = scaleShift(static_cast<long long>(g[k]) * levelScale00, qp, kShiftDc);
}

void chromaDcInverse(const int* c, int qpc, int levelScale00, int* dc) {
    const int f[4] = {c[0] + c[1] + c[2] + c[3], c[0] - c[1] + c[2] - c[3], c[0] + c[1] - c[2] - c[3], c[0] - c[1] - c[2] + c[3]};
    for (int k = 0; k < 4; ++k)
        dc[k] = clampScaled((static_cast<long long>(f[k]) * levelScale00 * (1ll << (qpc / kQpPeriod))) >> kChromaDcShift);
}

// ---------------------------------------------------------------------------
void predIntra4x4(int mode, const std::uint8_t* s, int st, IntraEdges e, std::uint8_t* d, int ds) {
    int t[9];  // t[0] = p[-1,-1], t[1 + x] = p[x,-1], x = 0..7
    int l[4];
    for (int x = 0; x < 8; ++x) t[1 + x] = 128;
    t[0] = 128;
    if (e.top) {
        for (int x = 0; x < 4; ++x) t[1 + x] = s[x - st];
        for (int x = 4; x < 8; ++x) t[1 + x] = e.topRight ? s[x - st] : s[3 - st];
    }
    if (e.topLeft) t[0] = s[-1 - st];
    for (int y = 0; y < 4; ++y) l[y] = e.left ? s[y * st - 1] : 128;
    // P(x, -1) for x = -1 .. 7; L(y) = P(-1, y) for y = -1 .. 3
    auto T = [&](int x) { return t[1 + x]; };
    auto L = [&](int y) { return y < 0 ? t[0] : l[y]; };
    for (int y = 0; y < 4; ++y) {
        for (int x = 0; x < 4; ++x) {
            int v = 128;
            switch (mode) {
            case 0: v = T(x); break;
            case 1: v = L(y); break;
            case 2:
                if (e.top && e.left) v = (T(0) + T(1) + T(2) + T(3) + l[0] + l[1] + l[2] + l[3] + 4) >> 3;
                else if (e.left) v = (l[0] + l[1] + l[2] + l[3] + 2) >> 2;
                else if (e.top) v = (T(0) + T(1) + T(2) + T(3) + 2) >> 2;
                else v = 128;
                break;
            case 3:
                v = (x == 3 && y == 3) ? (T(6) + 3 * T(7) + 2) >> 2 : (T(x + y) + 2 * T(x + y + 1) + T(x + y + 2) + 2) >> 2;
                break;
            case 4:
                if (x > y) v = (T(x - y - 2) + 2 * T(x - y - 1) + T(x - y) + 2) >> 2;
                else if (x < y) v = (L(y - x - 2) + 2 * L(y - x - 1) + L(y - x) + 2) >> 2;
                else v = (T(0) + 2 * t[0] + L(0) + 2) >> 2;
                break;
            case 5: {
                const int z = 2 * x - y;
                if (z >= 0 && !(z & 1)) v = (T(x - (y >> 1) - 1) + T(x - (y >> 1)) + 1) >> 1;
                else if (z >= 0) v = (T(x - (y >> 1) - 2) + 2 * T(x - (y >> 1) - 1) + T(x - (y >> 1)) + 2) >> 2;
                else if (z == -1) v = (L(0) + 2 * t[0] + T(0) + 2) >> 2;
                else v = (L(y - 1) + 2 * L(y - 2) + L(y - 3) + 2) >> 2;
                break;
            }
            case 6: {
                const int z = 2 * y - x;
                if (z >= 0 && !(z & 1)) v = (L(y - (x >> 1) - 1) + L(y - (x >> 1)) + 1) >> 1;
                else if (z >= 0) v = (L(y - (x >> 1) - 2) + 2 * L(y - (x >> 1) - 1) + L(y - (x >> 1)) + 2) >> 2;
                else if (z == -1) v = (L(0) + 2 * t[0] + T(0) + 2) >> 2;
                else v = (T(x - 1) + 2 * T(x - 2) + T(x - 3) + 2) >> 2;
                break;
            }
            case 7:
                if (!(y & 1)) v = (T(x + (y >> 1)) + T(x + (y >> 1) + 1) + 1) >> 1;
                else v = (T(x + (y >> 1)) + 2 * T(x + (y >> 1) + 1) + T(x + (y >> 1) + 2) + 2) >> 2;
                break;
            case 8: {
                const int z = x + 2 * y;
                if (z < 5 && !(z & 1)) v = (L(y + (x >> 1)) + L(y + (x >> 1) + 1) + 1) >> 1;
                else if (z < 5) v = (L(y + (x >> 1)) + 2 * L(y + (x >> 1) + 1) + L(y + (x >> 1) + 2) + 2) >> 2;
                else if (z == 5) v = (L(2) + 3 * L(3) + 2) >> 2;
                else v = L(3);
                break;
            }
            default: break;
            }
            d[y * ds + x] = static_cast<std::uint8_t>(v);
        }
    }
}

// Intra 8x8 (8.3.2.2): the reference samples are filtered first.
void predIntra8x8(int mode, const std::uint8_t* s, int st, IntraEdges e, std::uint8_t* d, int ds) {
    const int kN = 8, kTop = 16;
    int top[kTop], left[kN], corner = 128;  // p[x, -1], p[-1, y], p[-1, -1] as read
    for (int x = 0; x < kTop; ++x) top[x] = 128;
    for (int y = 0; y < kN; ++y) left[y] = e.left ? s[y * st - 1] : 128;
    if (e.top) {
        for (int x = 0; x < kN; ++x) top[x] = s[x - st];
        for (int x = kN; x < kTop; ++x) top[x] = e.topRight ? s[x - st] : s[kN - 1 - st];
    }
    if (e.topLeft) corner = s[-1 - st];
    // 8.3.2.2.1: the filtered p'.
    int T[kTop], L[kN], C = corner;
    if (e.top) {
        T[0] = e.topLeft ? (corner + 2 * top[0] + top[1] + 2) >> 2 : (3 * top[0] + top[1] + 2) >> 2;
        for (int x = 1; x < kTop - 1; ++x) T[x] = (top[x - 1] + 2 * top[x] + top[x + 1] + 2) >> 2;
        T[kTop - 1] = (top[kTop - 2] + 3 * top[kTop - 1] + 2) >> 2;
    } else {
        for (int x = 0; x < kTop; ++x) T[x] = 128;
    }
    if (e.topLeft) {
        if (e.top && e.left) C = (top[0] + 2 * corner + left[0] + 2) >> 2;
        else if (e.top) C = (3 * corner + top[0] + 2) >> 2;
        else if (e.left) C = (3 * corner + left[0] + 2) >> 2;
    }
    if (e.left) {
        L[0] = e.topLeft ? (corner + 2 * left[0] + left[1] + 2) >> 2 : (3 * left[0] + left[1] + 2) >> 2;
        for (int y = 1; y < kN - 1; ++y) L[y] = (left[y - 1] + 2 * left[y] + left[y + 1] + 2) >> 2;
        L[kN - 1] = (left[kN - 2] + 3 * left[kN - 1] + 2) >> 2;
    } else {
        for (int y = 0; y < kN; ++y) L[y] = 128;
    }
    // p'[x, -1] for x = -1 .. 15 and p'[-1, y] for y = -1 .. 7.
    auto P = [&](int x) { return x < 0 ? C : T[x]; };
    auto Q = [&](int y) { return y < 0 ? C : L[y]; };
    int dc = 128;
    if (mode == 2) {
        int sT = 0, sL = 0;
        for (int i = 0; i < kN; ++i) {
            sT += T[i];
            sL += L[i];
        }
        dc = e.top && e.left ? (sT + sL + 8) >> 4 : e.left ? (sL + 4) >> 3 : e.top ? (sT + 4) >> 3 : 128;
    }
    for (int y = 0; y < kN; ++y) {
        for (int x = 0; x < kN; ++x) {
            int v = 128;
            switch (mode) {
            case 0: v = T[x]; break;
            case 1: v = L[y]; break;
            case 2: v = dc; break;
            case 3:
                v = (x == 7 && y == 7) ? (T[14] + 3 * T[15] + 2) >> 2 : (T[x + y] + 2 * T[x + y + 1] + T[x + y + 2] + 2) >> 2;
                break;
            case 4:
                if (x > y) v = (P(x - y - 2) + 2 * P(x - y - 1) + P(x - y) + 2) >> 2;
                else if (x < y) v = (Q(y - x - 2) + 2 * Q(y - x - 1) + Q(y - x) + 2) >> 2;
                else v = (P(0) + 2 * C + Q(0) + 2) >> 2;
                break;
            case 5: {
                const int z = 2 * x - y;
                if (z >= 0 && !(z & 1)) v = (P(x - (y >> 1) - 1) + P(x - (y >> 1)) + 1) >> 1;
                else if (z >= 0) v = (P(x - (y >> 1) - 2) + 2 * P(x - (y >> 1) - 1) + P(x - (y >> 1)) + 2) >> 2;
                else if (z == -1) v = (Q(0) + 2 * C + P(0) + 2) >> 2;
                else v = (Q(y - 2 * x - 1) + 2 * Q(y - 2 * x - 2) + Q(y - 2 * x - 3) + 2) >> 2;
                break;
            }
            case 6: {
                const int z = 2 * y - x;
                if (z >= 0 && !(z & 1)) v = (Q(y - (x >> 1) - 1) + Q(y - (x >> 1)) + 1) >> 1;
                else if (z >= 0) v = (Q(y - (x >> 1) - 2) + 2 * Q(y - (x >> 1) - 1) + Q(y - (x >> 1)) + 2) >> 2;
                else if (z == -1) v = (Q(0) + 2 * C + P(0) + 2) >> 2;
                else v = (P(x - 2 * y - 1) + 2 * P(x - 2 * y - 2) + P(x - 2 * y - 3) + 2) >> 2;
                break;
            }
            case 7:
                if (!(y & 1)) v = (T[x + (y >> 1)] + T[x + (y >> 1) + 1] + 1) >> 1;
                else v = (T[x + (y >> 1)] + 2 * T[x + (y >> 1) + 1] + T[x + (y >> 1) + 2] + 2) >> 2;
                break;
            case 8: {
                const int z = x + 2 * y;
                if (z < 13 && !(z & 1)) v = (L[y + (x >> 1)] + L[y + (x >> 1) + 1] + 1) >> 1;
                else if (z < 13) v = (L[y + (x >> 1)] + 2 * L[y + (x >> 1) + 1] + L[y + (x >> 1) + 2] + 2) >> 2;
                else if (z == 13) v = (L[6] + 3 * L[7] + 2) >> 2;
                else v = L[7];
                break;
            }
            default: break;
            }
            d[y * ds + x] = static_cast<std::uint8_t>(v);
        }
    }
}

void predIntra16x16(int mode, const std::uint8_t* s, int st, IntraEdges e, std::uint8_t* d, int ds) {
    if (mode == 3) {  // plane
        int H = 0, V = 0;
        for (int i = 0; i < 8; ++i) {
            H += (i + 1) * (s[8 + i - st] - s[6 - i - st]);
            V += (i + 1) * (s[(8 + i) * st - 1] - s[(6 - i) * st - 1]);
        }
        const int a = 16 * (s[15 * st - 1] + s[15 - st]), b = (5 * H + 32) >> 6, c = (5 * V + 32) >> 6;
        for (int y = 0; y < 16; ++y)
            for (int x = 0; x < 16; ++x) d[y * ds + x] = clip1((a + b * (x - 7) + c * (y - 7) + 16) >> 5);
        return;
    }
    int dc = 128;
    if (mode == 2) {
        int st2 = 0, sl = 0;
        for (int i = 0; i < 16; ++i) {
            if (e.top) st2 += s[i - st];
            if (e.left) sl += s[i * st - 1];
        }
        dc = e.top && e.left ? (st2 + sl + 16) >> 5 : e.left ? (sl + 8) >> 4 : e.top ? (st2 + 8) >> 4 : 128;
    }
    for (int y = 0; y < 16; ++y)
        for (int x = 0; x < 16; ++x)
            d[y * ds + x] = static_cast<std::uint8_t>(mode == 0 ? s[x - st] : mode == 1 ? s[y * st - 1] : dc);
}

void predIntraChroma(int mode, const std::uint8_t* s, int st, IntraEdges e, std::uint8_t* d, int ds) {
    if (mode == 3) {  // plane
        int H = 0, V = 0;
        for (int i = 0; i < 4; ++i) {
            H += (i + 1) * (s[4 + i - st] - s[2 - i - st]);
            V += (i + 1) * (s[(4 + i) * st - 1] - s[(2 - i) * st - 1]);
        }
        const int a = 16 * (s[7 * st - 1] + s[7 - st]), b = (34 * H + 32) >> 6, c = (34 * V + 32) >> 6;
        for (int y = 0; y < 8; ++y)
            for (int x = 0; x < 8; ++x) d[y * ds + x] = clip1((a + b * (x - 3) + c * (y - 3) + 16) >> 5);
        return;
    }
    if (mode == 1 || mode == 2) {
        for (int y = 0; y < 8; ++y)
            for (int x = 0; x < 8; ++x) d[y * ds + x] = mode == 2 ? s[x - st] : s[y * st - 1];
        return;
    }
    // DC per 4x4 block (8.3.4.1-3).
    for (int by = 0; by < 2; ++by) {
        for (int bx = 0; bx < 2; ++bx) {
            int sT = 0, sL = 0;
            for (int i = 0; i < 4; ++i) {
                if (e.top) sT += s[4 * bx + i - st];
                if (e.left) sL += s[(4 * by + i) * st - 1];
            }
            int v;
            if ((bx == 0 && by == 0) || (bx && by)) {
                v = e.top && e.left ? (sT + sL + 4) >> 3 : e.left ? (sL + 2) >> 2 : e.top ? (sT + 2) >> 2 : 128;
            } else if (bx) {
                v = e.top ? (sT + 2) >> 2 : e.left ? (sL + 2) >> 2 : 128;
            } else {
                v = e.left ? (sL + 2) >> 2 : e.top ? (sT + 2) >> 2 : 128;
            }
            for (int y = 0; y < 4; ++y)
                for (int x = 0; x < 4; ++x) d[(4 * by + y) * ds + 4 * bx + x] = static_cast<std::uint8_t>(v);
        }
    }
}

// ---------------------------------------------------------------------------
namespace {
struct Plane {
    const std::uint8_t* p;
    int w, h;
    int at(int x, int y) const { return p[clip3(0, h - 1, y) * w + clip3(0, w - 1, x)]; }
};
inline int tap6(int a, int b, int c, int d, int e, int f) { return a - 5 * b + 20 * c + 20 * d - 5 * e + f; }
// The unrounded horizontal / vertical half-pel values (b1, h1).
inline int b1(const Plane& P, int x, int y) {
    return tap6(P.at(x - 2, y), P.at(x - 1, y), P.at(x, y), P.at(x + 1, y), P.at(x + 2, y), P.at(x + 3, y));
}
inline int h1(const Plane& P, int x, int y) {
    return tap6(P.at(x, y - 2), P.at(x, y - 1), P.at(x, y), P.at(x, y + 1), P.at(x, y + 2), P.at(x, y + 3));
}
inline int halfB(const Plane& P, int x, int y) { return clip1((b1(P, x, y) + 16) >> 5); }
inline int halfH(const Plane& P, int x, int y) { return clip1((h1(P, x, y) + 16) >> 5); }
inline int centreJ(const Plane& P, int x, int y) {
    const int j1 = tap6(b1(P, x, y - 2), b1(P, x, y - 1), b1(P, x, y), b1(P, x, y + 1), b1(P, x, y + 2), b1(P, x, y + 3));
    return clip1((j1 + 512) >> 10);
}
}  // namespace

void mcLuma(const Frame& ref, int x0, int y0, int mvx, int mvy, int w, int h, std::uint8_t* dst) {
    const Plane P = {&ref.Y[0], ref.W, ref.H};
    const int fx = mvx & 3, fy = mvy & 3;
    const int bx = x0 + (mvx >> 2), by = y0 + (mvy >> 2);
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            const int X = bx + x, Y = by + y;
            int v;
            const int G = P.at(X, Y);
            switch (fy * 4 + fx) {
            case 0: v = G; break;
            case 1: v = (G + halfB(P, X, Y) + 1) >> 1; break;                    // a
            case 2: v = halfB(P, X, Y); break;                                     // b
            case 3: v = (P.at(X + 1, Y) + halfB(P, X, Y) + 1) >> 1; break;       // c
            case 4: v = (G + halfH(P, X, Y) + 1) >> 1; break;                    // d
            case 5: v = (halfB(P, X, Y) + halfH(P, X, Y) + 1) >> 1; break;       // e
            case 6: v = (halfB(P, X, Y) + centreJ(P, X, Y) + 1) >> 1; break;     // f
            case 7: v = (halfB(P, X, Y) + halfH(P, X + 1, Y) + 1) >> 1; break;   // g
            case 8: v = halfH(P, X, Y); break;                                     // h
            case 9: v = (halfH(P, X, Y) + centreJ(P, X, Y) + 1) >> 1; break;     // i
            case 10: v = centreJ(P, X, Y); break;                                  // j
            case 11: v = (centreJ(P, X, Y) + halfH(P, X + 1, Y) + 1) >> 1; break; // k
            case 12: v = (P.at(X, Y + 1) + halfH(P, X, Y) + 1) >> 1; break;      // n
            case 13: v = (halfH(P, X, Y) + halfB(P, X, Y + 1) + 1) >> 1; break;  // p
            case 14: v = (centreJ(P, X, Y) + halfB(P, X, Y + 1) + 1) >> 1; break; // q
            default: v = (halfH(P, X + 1, Y) + halfB(P, X, Y + 1) + 1) >> 1; break; // r
            }
            dst[y * 16 + x] = static_cast<std::uint8_t>(v);
        }
    }
}

void mcChroma(const std::vector<std::uint8_t>& plane, int cw, int ch, int x0, int y0, int mvx, int mvy, int w, int h,
              std::uint8_t* dst) {
    const Plane P = {&plane[0], cw, ch};
    const int fx = mvx & 7, fy = mvy & 7;
    const int bx = x0 + (mvx >> 3), by = y0 + (mvy >> 3);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            const int X = bx + x, Y = by + y;
            dst[y * 16 + x] = static_cast<std::uint8_t>(((8 - fx) * (8 - fy) * P.at(X, Y) + fx * (8 - fy) * P.at(X + 1, Y) +
                                                         (8 - fx) * fy * P.at(X, Y + 1) + fx * fy * P.at(X + 1, Y + 1) + 32) >>
                                                        6);
        }
}

// ---------------------------------------------------------------------------
namespace {

const int kMvLimit = 4;  // quarter samples (8.7.2.1, frames)

bool mvFar(const std::int16_t* a, const std::int16_t* b) {
    return std::abs(a[0] - b[0]) >= kMvLimit || std::abs(a[1] - b[1]) >= kMvLimit;
}

// Which 4x4 blocks lie in a transform block with non-zero coefficients (bit
// = raster index): with the 8x8 transform, the whole 8x8 block counts.
unsigned codedMask(const Mb& m) {
    unsigned mask = 0;
    for (int blk = 0; blk < 16; ++blk)
        if (m.nz[blk]) mask |= 1u << blk;
    if (!m.t8) return mask;
    const unsigned kQuad = 0x33;  // the four 4x4 blocks of the top-left 8x8
    unsigned all = 0;
    for (int b8 = 0; b8 < 4; ++b8) {
        const unsigned quad = kQuad << (8 * (b8 >> 1) + 2 * (b8 & 1));
        if (mask & quad) all |= quad;
    }
    return all;
}

// bS for the edge between 4x4 blocks bp (of p) and bq (of q), 8.7.2.1;
// codedP / codedQ from codedMask.
int strength(const Mb& p, int bp, unsigned codedP, const Mb& q, int bq, unsigned codedQ, bool mbEdge) {
    if (p.intra || q.intra) return mbEdge ? 4 : 3;
    if (((codedP >> bp) | (codedQ >> bq)) & 1) return 2;
    // Different reference pictures or a different number of motion
    // vectors: 1.  The pictures count, not the lists or indices.
    const Frame* p0 = p.refPic[0][bp];
    const Frame* p1 = p.refPic[1][bp];
    const Frame* q0 = q.refPic[0][bq];
    const Frame* q1 = q.refPic[1][bq];
    if (!((p0 == q0 && p1 == q1) || (p0 == q1 && p1 == q0))) return 1;
    const std::int16_t* mp0 = p.mv[0][bp];
    const std::int16_t* mp1 = p.mv[1][bp];
    const std::int16_t* mq0 = q.mv[0][bq];
    const std::int16_t* mq1 = q.mv[1][bq];
    if (!p0 || !p1) {  // one motion vector each, for the same picture
        const std::int16_t* a = p0 ? mp0 : mp1;
        const std::int16_t* b = q0 ? mq0 : mq1;
        return mvFar(a, b) ? 1 : 0;
    }
    if (p0 != p1) {  // two different pictures: compare the vectors for the same one
        if (p0 == q0) return mvFar(mp0, mq0) || mvFar(mp1, mq1) ? 1 : 0;
        return mvFar(mp0, mq1) || mvFar(mp1, mq0) ? 1 : 0;
    }
    // Both vectors for one picture: 1 only if neither pairing matches.
    return (mvFar(mp0, mq0) || mvFar(mp1, mq1)) && (mvFar(mp0, mq1) || mvFar(mp1, mq0)) ? 1 : 0;
}

// Filters one line across an edge: s points at q0, step to q1 (p0 at -step).
void filterLine(std::uint8_t* s, int step, int bS, int alpha, int beta, int indexA, bool chroma) {
    const int p0 = s[-step], p1 = s[-2 * step], q0 = s[0], q1 = s[step];
    if (!(std::abs(p0 - q0) < alpha && std::abs(p1 - p0) < beta && std::abs(q1 - q0) < beta)) return;
    if (bS < 4) {
        const int tc0 = kTc0[indexA][bS - 1];
        if (chroma) {
            const int tc = tc0 + 1;
            const int delta = clip3(-tc, tc, ((q0 - p0) * 4 + (p1 - q1) + 4) >> 3);
            s[-step] = clip1(p0 + delta);
            s[0] = clip1(q0 - delta);
            return;
        }
        const int p2 = s[-3 * step], q2 = s[2 * step];
        const int ap = std::abs(p2 - p0), aq = std::abs(q2 - q0);
        const int tc = tc0 + (ap < beta) + (aq < beta);
        const int delta = clip3(-tc, tc, ((q0 - p0) * 4 + (p1 - q1) + 4) >> 3);
        s[-step] = clip1(p0 + delta);
        s[0] = clip1(q0 - delta);
        if (ap < beta) s[-2 * step] = static_cast<std::uint8_t>(p1 + clip3(-tc0, tc0, (p2 + ((p0 + q0 + 1) >> 1) - 2 * p1) >> 1));
        if (aq < beta) s[step] = static_cast<std::uint8_t>(q1 + clip3(-tc0, tc0, (q2 + ((p0 + q0 + 1) >> 1) - 2 * q1) >> 1));
        return;
    }
    if (chroma) {
        s[-step] = static_cast<std::uint8_t>((2 * p1 + p0 + q1 + 2) >> 2);
        s[0] = static_cast<std::uint8_t>((2 * q1 + q0 + p1 + 2) >> 2);
        return;
    }
    const int p2 = s[-3 * step], q2 = s[2 * step], p3 = s[-4 * step], q3 = s[3 * step];
    const int ap = std::abs(p2 - p0), aq = std::abs(q2 - q0);
    const bool strong = std::abs(p0 - q0) < ((alpha >> 2) + 2);
    if (ap < beta && strong) {
        s[-step] = static_cast<std::uint8_t>((p2 + 2 * p1 + 2 * p0 + 2 * q0 + q1 + 4) >> 3);
        s[-2 * step] = static_cast<std::uint8_t>((p2 + p1 + p0 + q0 + 2) >> 2);
        s[-3 * step] = static_cast<std::uint8_t>((2 * p3 + 3 * p2 + p1 + p0 + q0 + 4) >> 3);
    } else {
        s[-step] = static_cast<std::uint8_t>((2 * p1 + p0 + q1 + 2) >> 2);
    }
    if (aq < beta && strong) {
        s[0] = static_cast<std::uint8_t>((p1 + 2 * p0 + 2 * q0 + 2 * q1 + q2 + 4) >> 3);
        s[step] = static_cast<std::uint8_t>((p0 + q0 + q1 + q2 + 2) >> 2);
        s[2 * step] = static_cast<std::uint8_t>((2 * q3 + 3 * q2 + q1 + q0 + p0 + 4) >> 3);
    } else {
        s[0] = static_cast<std::uint8_t>((2 * q1 + q0 + p1 + 2) >> 2);
    }
}

}  // namespace

void deblockPicture(Frame& f, const std::vector<Mb>& mbs, int mbW, int mbH) {
    const int W = f.W, CW = f.W / 2;
    for (int my = 0; my < mbH; ++my) {
        for (int mx = 0; mx < mbW; ++mx) {
            const Mb& q = mbs[static_cast<std::size_t>(my * mbW + mx)];
            if (q.slice < 0 || q.dbIdc == 1) continue;
            const Mb* left = mx > 0 ? &mbs[static_cast<std::size_t>(my * mbW + mx - 1)] : 0;
            const Mb* top = my > 0 ? &mbs[static_cast<std::size_t>((my - 1) * mbW + mx)] : 0;
            if (left && (left->slice < 0 || (q.dbIdc == 2 && left->slice != q.slice))) left = 0;
            if (top && (top->slice < 0 || (q.dbIdc == 2 && top->slice != q.slice))) top = 0;
            const unsigned codedQ = codedMask(q);
            for (int dir = 0; dir < 2; ++dir) {  // 0: vertical edges, 1: horizontal edges
                const Mb* nb = dir == 0 ? left : top;
                const unsigned codedP = nb ? codedMask(*nb) : 0;
                int bs[4][4];  // [edge][block along it]
                for (int e = 0; e < 4; ++e) {
                    for (int k = 0; k < 4; ++k) {
                        const int bq = dir == 0 ? 4 * k + e : 4 * e + k;
                        if (e == 0) {
                            bs[e][k] = nb ? strength(*nb, dir == 0 ? 4 * k + 3 : 12 + k, codedP, q, bq, codedQ, true) : 0;
                        } else if (q.t8 && (e & 1)) {
                            bs[e][k] = 0;  // no 4x4 edges inside an 8x8 transform block
                        } else {
                            const int bp = dir == 0 ? bq - 1 : bq - 4;
                            bs[e][k] = strength(q, bp, codedQ, q, bq, codedQ, false);
                        }
                    }
                }
                // Luma.
                for (int e = 0; e < 4; ++e) {
                    if (e == 0 && !nb) continue;
                    if (q.t8 && (e & 1)) continue;  // no 4x4 edges inside an 8x8 transform block
                    const int qpav = ((e == 0 ? nb->qp : q.qp) + q.qp + 1) >> 1;
                    const int iA = clip3(0, 51, qpav + q.dbA), iB = clip3(0, 51, qpav + q.dbB);
                    const int alpha = kAlpha[iA], beta = kBeta[iB];
                    for (int i = 0; i < 16; ++i) {
                        const int b = bs[e][i >> 2];
                        if (!b) continue;
                        std::uint8_t* s = dir == 0 ? &f.Y[static_cast<std::size_t>((my * 16 + i) * W + mx * 16 + 4 * e)]
                                                   : &f.Y[static_cast<std::size_t>((my * 16 + 4 * e) * W + mx * 16 + i)];
                        filterLine(s, dir == 0 ? 1 : W, b, alpha, beta, iA, false);
                    }
                }
                // Chroma: edges 0 and 2 of luma (chroma 0 and 4).
                for (int c = 0; c < 2; ++c) {
                    std::vector<std::uint8_t>& P = c ? f.V : f.U;
                    for (int ce = 0; ce < 2; ++ce) {
                        const int e = 2 * ce;
                        if (e == 0 && !nb) continue;
                        const int qpav = ((e == 0 ? nb->qpc[c] : q.qpc[c]) + q.qpc[c] + 1) >> 1;
                        const int iA = clip3(0, 51, qpav + q.dbA), iB = clip3(0, 51, qpav + q.dbB);
                        const int alpha = kAlpha[iA], beta = kBeta[iB];
                        for (int i = 0; i < 8; ++i) {
                            const int b = bs[e][i >> 1];
                            if (!b) continue;
                            std::uint8_t* s = dir == 0 ? &P[static_cast<std::size_t>((my * 8 + i) * CW + mx * 8 + 4 * ce)]
                                                       : &P[static_cast<std::size_t>((my * 8 + 4 * ce) * CW + mx * 8 + i)];
                            filterLine(s, dir == 0 ? 1 : CW, b, alpha, beta, iA, true);
                        }
                    }
                }
            }
        }
    }
}

}  // namespace h264
}  // namespace dtv
