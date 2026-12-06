// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/H264Internal.h
//  Layer:  Library libtuiradio-dtv (internal header)
//
//  What the H.264 decoder's parsing (H264.cpp) and reconstruction
//  (H264Recon.cpp) share: the frame store, the per-macroblock state, and
//  the reconstruction steps (ITU-T H.264 clause 8).
// ============================================================================
#ifndef TUIRADIO_DTV_H264INTERNAL_H
#define TUIRADIO_DTV_H264INTERNAL_H

#include <cstdint>
#include <memory>
#include <vector>

namespace dtv {
namespace h264 {

struct Frame {
    int W = 0, H = 0;  // luma, whole macroblocks
    std::vector<std::uint8_t> Y, U, V;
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
    }
};
typedef std::shared_ptr<Frame> FramePtr;

enum MbKind : std::uint8_t { MbNone = 0, MbSkip, MbInter, MbI4, MbI16, MbPcm, MbLost };

// One macroblock of the picture being decoded.  4x4 blocks in raster
// order within the macroblock (index = 4 * row + column).
struct Mb {
    int slice = -1;  // -1: not decoded (yet)
    MbKind kind = MbNone;
    bool intra = false;
    int qp = 0, qpc[2] = {0, 0};      // as the deblocking filter uses them
    std::uint8_t nz[16] = {0};        // luma total_coeff per 4x4
    std::uint8_t nzc[2][4] = {{0}};   // chroma AC total_coeff
    std::int8_t ipm[16] = {0};        // Intra4x4PredMode (I_4x4 only)
    std::int16_t mv[16][2] = {{0}};
    std::int8_t ref[16] = {0};        // ref_idx, -1 for intra
    const Frame* refPic[16] = {0};    // the picture each 4x4 predicts from
    int dbIdc = 0, dbA = 0, dbB = 0;  // the slice's deblocking control
};

// Reconstruction (H264Recon.cpp).
void dequantIdctAdd(int* coef /*16, raster, already scaled*/, std::uint8_t* dst, int stride);
int scale4x4(int level, int pos /*raster*/, int qp);  // c * LevelScale4x4 << qp/6
void lumaDcInverse(const int* c /*16 levels, raster*/, int qp, int* dc /*16 raster*/);
void chromaDcInverse(const int* c /*4 levels*/, int qpc, int* dc);

struct IntraEdges {
    bool left, top, topRight, topLeft;
};
void predIntra4x4(int mode, const std::uint8_t* src /*block's top-left in the picture*/, int stride, IntraEdges e,
                  std::uint8_t* dst, int dstStride);
void predIntra16x16(int mode, const std::uint8_t* src, int stride, IntraEdges e, std::uint8_t* dst, int dstStride);
void predIntraChroma(int mode, const std::uint8_t* src, int stride, IntraEdges e, std::uint8_t* dst, int dstStride);

// Motion compensation: a w x h block at (x, y) moved by mv (quarter pel
// luma), into dst (stride 16).
void mcLuma(const Frame& ref, int x, int y, int mvx, int mvy, int w, int h, std::uint8_t* dst);
// Chroma: (x, y), w, h in chroma samples, mv in eighth pel.
void mcChroma(const std::vector<std::uint8_t>& plane, int cw, int ch, int x, int y, int mvx, int mvy, int w, int h,
              std::uint8_t* dst);

// The deblocking filter over a decoded picture (mbW x mbH macroblocks).
void deblockPicture(Frame& f, const std::vector<Mb>& mbs, int mbW, int mbH, int chromaQpOffset);

inline int clip3(int lo, int hi, int v) { return v < lo ? lo : v > hi ? hi : v; }
inline std::uint8_t clip1(int v) { return static_cast<std::uint8_t>(v < 0 ? 0 : v > 255 ? 255 : v); }
int chromaQp(int qp, int offset);

}  // namespace h264
}  // namespace dtv

#endif
