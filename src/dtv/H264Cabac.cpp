// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/H264Cabac.cpp
//  Layer:  Library libtuiradio-dtv
//
//  H.264's CABAC syntax elements (ITU-T H.264 9.3): context initialisation,
//  binarisations and the context of each bin.  See H264Cabac.h.  Written
//  from the standard's clauses; ctxIdx numbers are those of Table 9-34
//  (frame-coded macroblocks: interlace is refused).
// ============================================================================
#include "H264Cabac.h"
#include "H264Internal.h"

namespace dtv {
namespace h264 {

namespace {

// ctxIdxOffset of each syntax element (Table 9-34).
const int kCtxMbTypeI = 3, kCtxSkipP = 11, kCtxMbTypeP = 14, kCtxMbTypePIntra = 17, kCtxSubMbP = 21;
const int kCtxSkipB = 24, kCtxMbTypeB = 27, kCtxMbTypeBIntra = 32, kCtxSubMbB = 36;
const int kCtxMvdX = 40, kCtxMvdY = 47, kCtxRefIdx = 54, kCtxQpDelta = 60, kCtxChromaPred = 64;
const int kCtxPrevIntra = 68, kCtxRemIntra = 69, kCtxCbpLuma = 73, kCtxCbpChroma = 77, kCtxCodedBlock = 85;
const int kCtxSig = 105, kCtxLast = 166, kCtxAbsLevel = 227, kCtxTransform8x8 = 399;
const int kCtxSig8x8 = 402, kCtxLast8x8 = 417, kCtxAbsLevel8x8 = 426, kCtxCodedBlock8x8 = 1012;

// ctxBlockCatOffset (Table 9-40) for cats 0 .. 4.
const int kCatCodedBlock[kBlockCats] = {0, 4, 8, 12, 16, 0};
const int kCatSig[kBlockCats] = {0, 15, 29, 44, 47, 0};
const int kCatAbs[kBlockCats] = {0, 10, 20, 30, 39, 0};

// ctxIdxInc of significant_coeff_flag and last_significant_coeff_flag in an
// 8x8 block of a frame macroblock, per scanning position (Table 9-43).
const std::uint8_t kSig8x8[63] = {0,  1,  2,  3,  4,  5,  5,  4,  4,  3,  3,  4,  4,  4,  5,  5,  4,  4,  4,  4,  3,
                                  3,  6,  7,  7,  7,  8,  9,  10, 9,  8,  7,  7,  6,  11, 12, 13, 11, 6,  7,  8,  9,
                                  14, 10, 9,  8,  6,  11, 12, 13, 11, 6,  9,  14, 10, 9,  11, 12, 13, 11, 14, 10, 12};
const std::uint8_t kLast8x8[63] = {0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2,
                                   2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 3, 3, 3, 4, 4,
                                   4, 4, 4, 4, 4, 4, 5, 5, 5, 5, 6, 6, 6, 6, 7, 7, 7, 7, 8, 8, 8};

const int kMvdPrefixMax = 9;       // uCoff of mvd's UEG3 (9.3.2.3)
const int kMvdSuffixK = 3;
const int kLevelPrefixMax = 14;    // uCoff of coeff_abs_level_minus1's UEG0
const int kMvdLowSum = 3, kMvdHighSum = 32;  // absMvdComp thresholds (9.3.3.1.1.7)
const int kMaxExpGolombK = 16;     // longer suffixes exceed every valid value
const int kMaxQpDeltaBins = 53;    // mb_qp_delta is -26 .. 25: 52 mapped values
const int kMaxRemBits = 3;
const int kChromaPredMax = 3;

}  // namespace

void Cabac::initContexts(bool intraSlice, int cabacInitIdc, int sliceQp) {
    const signed char(*t)[2] = intraSlice ? kCabacInitI : kCabacInitPB[cabacInitIdc];
    for (int i = 0; i < kCabacContexts; ++i) ctx_[i] = CabacEngine::initState(t[i][0], t[i][1], sliceQp);
}

bool Cabac::mbSkip(bool bSlice, int inc) { return e_.decision(ctx_[(bSlice ? kCtxSkipB : kCtxSkipP) + inc]) != 0; }

// The I macroblock types (Table 9-36), as prefix in I slices (bin 0 with
// neighbour context) or as suffix in P / B slices (fixed contexts).
int Cabac::intraType(int base, bool intraSlice, int inc) {
    if (!e_.decision(ctx_[base + (intraSlice ? inc : 0)])) return 0;  // I_NxN
    if (e_.terminate()) return 25;                                    // I_PCM
    // I_16x16: 1 + predMode + 4 * chroma + 12 * (luma AC coded).
    const int b = intraSlice ? base + 3 : base + 1;  // the context of bin 2
    int type = 1;
    if (e_.decision(ctx_[b])) type += 12;
    if (e_.decision(ctx_[b + 1])) type += e_.decision(ctx_[b + (intraSlice ? 2 : 1)]) ? 8 : 4;
    type += 2 * e_.decision(ctx_[b + (intraSlice ? 3 : 2)]);
    type += e_.decision(ctx_[b + (intraSlice ? 4 : 2)]);
    return type;
}

int Cabac::mbTypeI(int inc) { return intraType(kCtxMbTypeI, true, inc); }

int Cabac::mbTypeP() {
    if (e_.decision(ctx_[kCtxMbTypeP])) return 5 + intraType(kCtxMbTypePIntra, false, 0);
    if (!e_.decision(ctx_[kCtxMbTypeP + 1])) return e_.decision(ctx_[kCtxMbTypeP + 2]) ? 3 : 0;  // 0 0 x
    return e_.decision(ctx_[kCtxMbTypeP + 3]) ? 1 : 2;                                         // 0 1 x
}

int Cabac::mbTypeB(int inc) {
    if (!e_.decision(ctx_[kCtxMbTypeB + inc])) return 0;                  // B_Direct_16x16
    if (!e_.decision(ctx_[kCtxMbTypeB + 3])) return 1 + e_.decision(ctx_[kCtxMbTypeB + 5]);  // B_L0 / B_L1_16x16
    int bits = e_.decision(ctx_[kCtxMbTypeB + 4]) << 3;
    bits |= e_.decision(ctx_[kCtxMbTypeB + 5]) << 2;
    bits |= e_.decision(ctx_[kCtxMbTypeB + 5]) << 1;
    bits |= e_.decision(ctx_[kCtxMbTypeB + 5]);
    // Table 9-37: "1 1 0 b b b" -> 3 .. 10; "1 1 1 1 0 1" intra; "1 1 1 1 1 0"
    // B_L1_L0_8x16; "1 1 1 1 1 1" B_8x8; the rest have a seventh bin.
    const int kIntraBits = 13, kL1L0Bits = 14, k8x8Bits = 15, kFirstLong = 8;
    if (bits < kFirstLong) return bits + 3;
    if (bits == kIntraBits) return 23 + intraType(kCtxMbTypeBIntra, false, 0);
    if (bits == kL1L0Bits) return 11;
    if (bits == k8x8Bits) return 22;
    return ((bits << 1) | e_.decision(ctx_[kCtxMbTypeB + 5])) - 4;  // 12 .. 21
}

int Cabac::subMbTypeP() {
    if (e_.decision(ctx_[kCtxSubMbP])) return 0;
    if (!e_.decision(ctx_[kCtxSubMbP + 1])) return 1;
    return e_.decision(ctx_[kCtxSubMbP + 2]) ? 2 : 3;
}

int Cabac::subMbTypeB() {
    if (!e_.decision(ctx_[kCtxSubMbB])) return 0;                                    // B_Direct_8x8
    if (!e_.decision(ctx_[kCtxSubMbB + 1])) return 1 + e_.decision(ctx_[kCtxSubMbB + 3]);  // L0 / L1 8x8
    int type = 3;
    if (e_.decision(ctx_[kCtxSubMbB + 2])) {
        if (e_.decision(ctx_[kCtxSubMbB + 3])) return 11 + e_.decision(ctx_[kCtxSubMbB + 3]);  // L1 / Bi 4x4
        type += 4;
    }
    type += 2 * e_.decision(ctx_[kCtxSubMbB + 3]);
    type += e_.decision(ctx_[kCtxSubMbB + 3]);
    return type;
}

int Cabac::refIdx(int inc, int limit) {
    const int kBin1 = 4, kBinRest = 5;
    int v = 0;
    while (e_.decision(ctx_[kCtxRefIdx + (v == 0 ? inc : v == 1 ? kBin1 : kBinRest)])) {
        if (++v >= limit) return -1;
    }
    return v;
}

bool Cabac::mvd(int comp, int absSum, int& value) {
    const int base = comp ? kCtxMvdY : kCtxMvdX;
    const int inc0 = absSum < kMvdLowSum ? 0 : absSum <= kMvdHighSum ? 1 : 2;
    const int kFirstInc = 3, kLastInc = 6;
    if (!e_.decision(ctx_[base + inc0])) {
        value = 0;
        return true;
    }
    int v = 1;
    while (v < kMvdPrefixMax && e_.decision(ctx_[base + (v + kFirstInc - 1 < kLastInc ? v + kFirstInc - 1 : kLastInc)])) ++v;
    if (v == kMvdPrefixMax) {  // the UEG3 suffix
        int k = kMvdSuffixK;
        while (e_.bypass()) {
            v += 1 << k;
            if (++k > kMaxExpGolombK) return false;
        }
        v += static_cast<int>(e_.bypassBits(k));
    }
    value = e_.bypass() ? -v : v;
    return true;
}

bool Cabac::prevIntraPredFlag() { return e_.decision(ctx_[kCtxPrevIntra]) != 0; }

int Cabac::remIntraPred() {  // fixed length, least significant bit first
    int v = 0;
    for (int i = 0; i < kMaxRemBits; ++i) v |= e_.decision(ctx_[kCtxRemIntra]) << i;
    return v;
}

int Cabac::chromaPredMode(int inc) {
    if (!e_.decision(ctx_[kCtxChromaPred + inc])) return 0;
    int v = 1;
    while (v < kChromaPredMax && e_.decision(ctx_[kCtxChromaPred + 3])) ++v;
    return v;
}

bool Cabac::cbpLumaBin(int inc) { return e_.decision(ctx_[kCtxCbpLuma + inc]) != 0; }

bool Cabac::cbpChromaBin(int binIdx, int inc) {
    const int kSecondBin = 4;
    return e_.decision(ctx_[kCtxCbpChroma + inc + (binIdx ? kSecondBin : 0)]) != 0;
}

bool Cabac::qpDelta(int inc, int& value) {
    const int kBin1 = 2, kBinRest = 3;
    int k = 0;
    while (e_.decision(ctx_[kCtxQpDelta + (k == 0 ? inc : k == 1 ? kBin1 : kBinRest)])) {
        if (++k >= kMaxQpDeltaBins) return false;
    }
    value = k & 1 ? (k + 1) / 2 : -(k / 2);  // Table 9-3: 0, 1, -1, 2, -2, ...
    return true;
}

bool Cabac::transform8x8(int inc) { return e_.decision(ctx_[kCtxTransform8x8 + inc]) != 0; }

bool Cabac::codedBlockFlag(int cat, int inc) {
    const int base = cat == CatLuma8x8 ? kCtxCodedBlock8x8 : kCtxCodedBlock + kCatCodedBlock[cat];
    return e_.decision(ctx_[base + inc]) != 0;
}

int Cabac::residual(int cat, int maxCoeff, int* coef) {
    const bool b8 = cat == CatLuma8x8;
    const int sig = b8 ? kCtxSig8x8 : kCtxSig + kCatSig[cat];
    const int last = b8 ? kCtxLast8x8 : kCtxLast + kCatSig[cat];
    const int kChromaDcMaxInc = 2;  // Min(numDecodAbsLevel / NumC8x8, 2), NumC8x8 = 1 for 4:2:0
    int pos[64], n = 0;
    bool ended = false;
    for (int i = 0; i < maxCoeff - 1; ++i) {
        const int incS = b8 ? kSig8x8[i] : cat == CatChromaDc ? (i < kChromaDcMaxInc ? i : kChromaDcMaxInc) : i;
        if (!e_.decision(ctx_[sig + incS])) continue;
        pos[n++] = i;
        const int incL = b8 ? kLast8x8[i] : incS;
        if (e_.decision(ctx_[last + incL])) {
            ended = true;
            break;
        }
    }
    if (!ended) pos[n++] = maxCoeff - 1;
    // Levels, in reverse scanning order (9.3.3.1.3).
    const int abs = b8 ? kCtxAbsLevel8x8 : kCtxAbsLevel + kCatAbs[cat];
    const int kMaxInc0 = 4, kRestBase = 5;
    const int maxGt1 = cat == CatChromaDc ? kMaxInc0 - 1 : kMaxInc0;
    int gt1 = 0, eq1 = 0;
    for (int k = n - 1; k >= 0; --k) {
        const int inc0 = gt1 ? 0 : (1 + eq1 < kMaxInc0 ? 1 + eq1 : kMaxInc0);
        int v = 0;  // coeff_abs_level_minus1
        if (e_.decision(ctx_[abs + inc0])) {
            const int incN = kRestBase + (gt1 < maxGt1 ? gt1 : maxGt1);
            v = 1;
            while (v < kLevelPrefixMax && e_.decision(ctx_[abs + incN])) ++v;
            if (v == kLevelPrefixMax) {  // the UEG0 suffix
                int kk = 0;
                while (e_.bypass()) {
                    v += 1 << kk;
                    if (++kk > kMaxExpGolombK) return -1;
                }
                v += static_cast<int>(e_.bypassBits(kk));
            }
        }
        const int level = v + 1;
        if (level > kMaxLevel) return -1;
        if (level == 1) ++eq1;
        else ++gt1;
        coef[pos[k]] = e_.bypass() ? -level : level;
    }
    return n;
}

}  // namespace h264
}  // namespace dtv
