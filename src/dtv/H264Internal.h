// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/H264Internal.h
//  Layer:  Library libtuiradio-dtv (internal header)
//
//  What the H.264 decoder's parts share (ITU-T H.264 clause numbers):
//
//    H264.cpp        NAL units, SPS / PPS (scaling matrices, VUI), slice
//                    headers, POC, reference lists and marking, the DPB and
//                    output order (7.3, 7.4, 8.2, C.4)
//    H264Slice.cpp   slice data and the macroblock layer, CAVLC and CABAC
//                    (7.3.4, 7.3.5, 9.2, 9.3.3.1.1), motion vectors and
//                    direct prediction (8.4.1), inter samples and weights
//                    (8.4.2), each macroblock's reconstruction
//    H264Cabac.cpp   CABAC's context variables and the binarisations (9.3)
//    H264CabacEngine the arithmetic decoding engine (9.3.3.2), shared with HEVC
//    H264Recon.cpp   scaling and inverse transforms (8.5), intra prediction
//                    (8.3), motion compensation (8.4.2.2), deblocking (8.7)
// ============================================================================
#ifndef TUIRADIO_DTV_H264INTERNAL_H
#define TUIRADIO_DTV_H264INTERNAL_H

#include "H264Tables.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace dtv {
namespace h264 {

enum { SliceP = 0, SliceB = 1, SliceI = 2, SliceSP = 3, SliceSI = 4 };

const int kMaxRefs = 32;          // num_ref_idx_lX_active_minus1 <= 31
const int kLists = 2;             // RefPicList0, RefPicList1
const int kBlocks = 16;           // 4x4 blocks in a macroblock
const int kMaxLevel = 1 << 15;    // |coefficient level| for 8-bit video (7.4.5.3.x)
const int kMaxScaled = 1 << 20;   // dequantised coefficients are clamped here (no overflow; never reached by a valid stream)

// ---------------------------------------------------------------------------
// RBSP bit reader: reads past the end as zeros and remembers it did.
struct Bits {
    const std::uint8_t* p = 0;
    std::size_t bytes = 0, pos = 0, stop = 0;  // stop: the rbsp_stop_one_bit's position
    bool err = false;

    void init(const std::uint8_t* d, std::size_t n) {
        p = d;
        bytes = n;
        pos = 0;
        err = false;
        std::size_t last = n;
        while (last > 0 && d[last - 1] == 0) --last;
        stop = 0;
        if (last) {
            int b = 0;
            while (!((d[last - 1] >> b) & 1)) ++b;
            stop = (last - 1) * 8 + static_cast<std::size_t>(7 - b);
        }
    }
    std::uint32_t peek(int k) const {  // k <= 32
        std::uint64_t v = 0;
        std::size_t byte = pos >> 3;
        for (int i = 0; i < 5; ++i, ++byte) v = v << 8 | (byte < bytes ? p[byte] : 0);
        v <<= (pos & 7);
        return static_cast<std::uint32_t>((v >> (40 - k)) & ((k == 32) ? 0xffffffffull : ((1ull << k) - 1)));
    }
    std::uint32_t u(int k) {
        if (k == 0) return 0;
        const std::uint32_t v = peek(k);
        pos += static_cast<std::size_t>(k);
        if (pos > bytes * 8) err = true;
        return v;
    }
    bool flag() { return u(1) != 0; }
    std::uint32_t ue() {
        int z = 0;
        while (!u(1)) {
            if (++z > 31 || err) {
                err = true;
                return 0;
            }
        }
        if (!z) return 0;
        return ((1u << z) - 1) + u(z);
    }
    int se() {
        const std::uint32_t k = ue();
        return k & 1 ? static_cast<int>((k + 1) / 2) : -static_cast<int>(k / 2);
    }
    bool more() const { return pos < stop; }
    void align() { pos = (pos + 7) & ~static_cast<std::size_t>(7); }
    // A VLC from a table; -1 if no code matches.
    int vlc(const Vlc* t) {
        const std::uint32_t w = peek(16);
        for (; t->len; ++t)
            if ((w >> (16 - t->len)) == t->code) {
                pos += t->len;
                if (pos > bytes * 8) err = true;
                return t->value;
            }
        err = true;
        return -1;
    }
};

// ---------------------------------------------------------------------------
// The motion of one 4x4 block of a decoded picture, kept with the picture for
// the direct prediction of later B pictures (8.4.1.2: the co-located block).
struct Motion {
    std::int16_t mv[kLists][2];
    std::int8_t ref[kLists];     // ref_idx in its slice's lists, -1: list unused (both -1: intra)
    std::uint32_t refId[kLists]; // the picture it predicts from (Frame::id), 0: none
};

struct Frame {
    int W = 0, H = 0;  // luma, whole macroblocks
    std::vector<std::uint8_t> Y, U, V;
    std::vector<Motion> motion;  // (W / 4) x (H / 4), raster; empty: no motion (a frame_num gap)
    std::uint32_t id = 0;        // unique per decoded picture
    int poc = 0, frameNum = 0, frameNumWrap = 0, longTermIdx = -1;
    bool shortRef = false, longRef = false, idr = false;
    long long pts = -1;
    int concealed = 0;
    void alloc(int w, int h) {
        W = w;
        H = h;
        Y.assign(static_cast<std::size_t>(w * h), 128);
        U.assign(static_cast<std::size_t>(w * h / 4), 128);
        V.assign(static_cast<std::size_t>(w * h / 4), 128);
        motion.clear();
    }
};
typedef std::shared_ptr<Frame> FramePtr;

enum MbKind : std::uint8_t { MbNone = 0, MbSkip, MbInter, MbI4 /* I_NxN: 4x4 or 8x8 */, MbI16, MbPcm, MbLost };

// One macroblock of the picture being decoded.  4x4 blocks in raster
// order within the macroblock (index = 4 * row + column).
struct Mb {
    int slice = -1;  // -1: not decoded (yet)
    MbKind kind = MbNone;
    bool intra = false;
    bool t8 = false;        // transform_size_8x8_flag
    bool direct16 = false;  // B_Skip or B_Direct_16x16
    int qp = 0, qpc[2] = {0, 0};      // as the deblocking filter uses them
    std::uint8_t cbp = 0;             // CodedBlockPatternLuma | CodedBlockPatternChroma << 4
    std::uint8_t dcCbf = 0;           // coded_block_flag of the DC blocks: 1 luma (I_16x16), 2 Cb, 4 Cr
    std::uint8_t chromaMode = 0;      // intra_chroma_pred_mode
    std::uint8_t nz[16] = {0};        // luma total_coeff per 4x4 (8x8 transform, CABAC: the 8x8's count in each)
    std::uint8_t nzc[2][4] = {{0}};   // chroma AC total_coeff
    std::int8_t ipm[16] = {0};        // Intra4x4PredMode / Intra8x8PredMode per 4x4 (I_NxN only)
    std::int16_t mv[kLists][16][2] = {{{0}}};
    std::int8_t ref[kLists][16] = {{0}};      // ref_idx, -1: list unused or intra
    const Frame* refPic[kLists][16] = {{0}};  // the picture each 4x4 predicts from per list
    std::uint8_t mvd[kLists][16][2] = {{{0}}};  // |mvd| (clamped) for CABAC's contexts
    std::uint8_t direct[16] = {0};    // predicted in direct mode (B_Skip, B_Direct_16x16, B_Direct_8x8)
    int dbIdc = 0, dbA = 0, dbB = 0;  // the slice's deblocking control
};

// LevelScale4x4 / LevelScale8x8 (8.5.9): weightScale * normAdjust, per
// scaling list, qP % 6 and raster position.
struct LevelScale {
    static const int kLists4 = 6;  // Intra Y, Cb, Cr; Inter Y, Cb, Cr
    static const int kLists8 = 2;  // Intra Y, Inter Y
    int s4[kLists4][6][16];
    int s8[kLists8][6][64];
};

enum WeightMode { WeightDefault = 0, WeightExplicit, WeightImplicit };

// What the slice data needs of its picture and its header.
struct SliceParams {
    int type = SliceP, num = 0, firstMb = 0, qp = 26;
    bool cabac = false;
    int cabacInitIdc = 0;
    bool constrainedIntra = false, transform8x8 = false, direct8x8 = false, directSpatial = false;
    int chromaQpOffset[2] = {0, 0};
    int numRefIdx[kLists] = {0, 0};
    std::vector<Frame*> refList[kLists];
    int weightMode = WeightDefault;
    int log2Wd[2] = {0, 0};  // luma, chroma (explicit)
    int weight[kLists][kMaxRefs][3], offset[kLists][kMaxRefs][3];  // [list][ref][Y, Cb, Cr] (explicit)
    int poc = 0;
    int dbIdc = 0, dbA = 0, dbB = 0;
    const LevelScale* scale = 0;
};

// Decodes one slice's data (7.3.4) from b (positioned after the header) into
// the picture; false if it went wrong (the macroblocks not reached stay
// undecoded and are concealed).
bool decodeSliceData(const SliceParams& sp, Frame& cur, std::vector<Mb>& mbs, int mbW, int mbH, Bits& b);
// Copies the picture's motion into the frame (for later direct prediction).
void storeMotion(Frame& f, const std::vector<Mb>& mbs, int mbW, int mbH);

// ---------------------------------------------------------------------------
// Reconstruction (H264Recon.cpp).
void buildLevelScale(const std::uint8_t lists4[6][16] /*raster*/, const std::uint8_t lists8[2][64] /*raster*/, LevelScale& out);
// Scaling of one level (8.5.12.1 / 8.5.13.1), clamped to +-kMaxScaled.
int dequant4(int level, int levelScale, int qp);
int dequant8(int level, int levelScale, int qp);
void dequantIdctAdd(int* coef /*16, raster, already scaled*/, std::uint8_t* dst, int stride);
void idct8Add(int* coef /*64, raster, already scaled*/, std::uint8_t* dst, int stride);
void lumaDcInverse(const int* c /*16 levels, raster*/, int qp, int levelScale00, int* dc /*16 raster*/);
void chromaDcInverse(const int* c /*4 levels*/, int qpc, int levelScale00, int* dc);

struct IntraEdges {
    bool left, top, topRight, topLeft;
};
void predIntra4x4(int mode, const std::uint8_t* src /*block's top-left in the picture*/, int stride, IntraEdges e,
                  std::uint8_t* dst, int dstStride);
void predIntra8x8(int mode, const std::uint8_t* src, int stride, IntraEdges e, std::uint8_t* dst, int dstStride);
void predIntra16x16(int mode, const std::uint8_t* src, int stride, IntraEdges e, std::uint8_t* dst, int dstStride);
void predIntraChroma(int mode, const std::uint8_t* src, int stride, IntraEdges e, std::uint8_t* dst, int dstStride);

// Motion compensation: a w x h block at (x, y) moved by mv (quarter pel
// luma), into dst (stride 16).
void mcLuma(const Frame& ref, int x, int y, int mvx, int mvy, int w, int h, std::uint8_t* dst);
// Chroma: (x, y), w, h in chroma samples, mv in eighth pel.
void mcChroma(const std::vector<std::uint8_t>& plane, int cw, int ch, int x, int y, int mvx, int mvy, int w, int h,
              std::uint8_t* dst);

// The deblocking filter over a decoded picture (mbW x mbH macroblocks).
void deblockPicture(Frame& f, const std::vector<Mb>& mbs, int mbW, int mbH);

inline int clip3(int lo, int hi, int v) { return v < lo ? lo : v > hi ? hi : v; }
inline std::uint8_t clip1(int v) { return static_cast<std::uint8_t>(v < 0 ? 0 : v > 255 ? 255 : v); }
int chromaQp(int qp, int offset);

}  // namespace h264
}  // namespace dtv

#endif
