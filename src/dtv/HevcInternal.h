// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/HevcInternal.h
//  Layer:  Library libtuiradio-dtv (internal header)
//
//  What the HEVC decoder's parts share (ITU-T H.265 clause numbers):
//
//    HevcParse.cpp  bit reading, NAL units, VPS / SPS / PPS, slice headers,
//                   picture order count, reference picture sets and lists,
//                   the decoded picture buffer and output order (8.1-8.3, C.5)
//    HevcCabac.cpp  the arithmetic decoder and its contexts (9.3)
//    HevcSlice.cpp  slice segment data: coding tree units, coding units,
//                   prediction and transform units, residuals (7.3.8)
//    HevcInter.cpp  merge / AMVP / temporal motion vectors, motion
//                   compensation, weighted prediction (8.5.3)
//    HevcIntra.cpp  intra sample prediction (8.4.4.2)
//    HevcTransform.cpp  scaling and inverse transforms (8.6)
//    HevcFilter.cpp the deblocking filter and SAO (8.7)
// ============================================================================
#ifndef TUIRADIO_DTV_HEVCINTERNAL_H
#define TUIRADIO_DTV_HEVCINTERNAL_H

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

namespace dtv {
namespace hevc {

typedef std::uint16_t Pel;

inline int clip3(int lo, int hi, int v) { return v < lo ? lo : v > hi ? hi : v; }
inline int ceilLog2(unsigned v) {
    int n = 0;
    while ((1u << n) < v) ++n;
    return n;
}

// NAL unit types (Table 7-1).
enum NalType {
    TRAIL_N = 0, TRAIL_R = 1, TSA_N = 2, TSA_R = 3, STSA_N = 4, STSA_R = 5, RADL_N = 6, RADL_R = 7, RASL_N = 8, RASL_R = 9,
    BLA_W_LP = 16, BLA_W_RADL = 17, BLA_N_LP = 18, IDR_W_RADL = 19, IDR_N_LP = 20, CRA_NUT = 21,
    VPS_NUT = 32, SPS_NUT = 33, PPS_NUT = 34, AUD_NUT = 35, EOS_NUT = 36, EOB_NUT = 37, FD_NUT = 38, SEI_PREFIX = 39, SEI_SUFFIX = 40
};
inline bool isIrap(int t) { return t >= 16 && t <= 23; }
inline bool isIdr(int t) { return t == IDR_W_RADL || t == IDR_N_LP; }
inline bool isBla(int t) { return t >= BLA_W_LP && t <= BLA_N_LP; }
inline bool isRasl(int t) { return t == RASL_N || t == RASL_R; }
inline bool isRadl(int t) { return t == RADL_N || t == RADL_R; }
// A sub-layer non-reference picture (no other picture of its temporal
// sub-layer predicts from it).
inline bool isSubLayerNonRef(int t) { return t <= 14 && (t & 1) == 0; }

enum SliceType { SliceB = 0, SliceP = 1, SliceI = 2 };

// -------------------------------------------------------------- bit reader --
// An RBSP (emulation prevention removed).  Past the end it reads zeros and
// sets `over`.
struct Bits {
    const std::uint8_t* p = 0;
    std::size_t size = 0;  // bytes
    std::size_t pos = 0;   // bits
    bool over = false;
    Bits() {}
    Bits(const std::uint8_t* d, std::size_t n) : p(d), size(n) {}
    unsigned u1() {
        if (pos >= size * 8) {
            over = true;
            ++pos;
            return 0;
        }
        const unsigned b = (p[pos >> 3] >> (7 - (pos & 7))) & 1;
        ++pos;
        return b;
    }
    unsigned u(int n) {
        unsigned v = 0;
        for (int i = 0; i < n; ++i) v = (v << 1) | u1();
        return v;
    }
    unsigned ue() {
        int zeros = 0;
        while (!u1()) {
            if (++zeros > 31 || over) {
                over = true;
                return 0;
            }
        }
        if (zeros == 0) return 0;
        const unsigned long long v = (1ull << zeros) - 1 + u(zeros);
        return v > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<unsigned>(v);
    }
    int se() {
        const unsigned k = ue();
        return (k & 1) ? static_cast<int>((k + 1) / 2) : -static_cast<int>(k / 2);
    }
    bool byteAligned() const { return (pos & 7) == 0; }
    std::size_t bitsLeft() const { return pos >= size * 8 ? 0 : size * 8 - pos; }
};

// ----------------------------------------------------------- parameter sets --
struct ScalingList {
    // ScalingFactor (7.4.5) for sizeId 0..3 (4x4 .. 32x32) and matrixId 0..5,
    // [y * n + x].
    std::vector<std::uint8_t> factor[4][6];
};

struct ShortTermRps {
    int numNegative = 0, numPositive = 0;
    int deltaPoc[32];  // negative ones first (closest first), then positive
    bool used[32];
    int numDelta() const { return numNegative + numPositive; }
};

struct Sps {
    bool valid = false;
    int id = 0;
    int maxSubLayers = 1;
    int profile = 0, level = 0;
    int chromaFormat = 1;
    int width = 0, height = 0;
    int confLeft = 0, confRight = 0, confTop = 0, confBottom = 0;  // in luma samples
    int bitDepth = 8, bitDepthC = 8;
    int log2MaxPocLsb = 4;
    int maxDecPicBuffering = 1, maxNumReorder = 0, maxLatencyIncrease = 0;
    int log2MinCb = 3, log2Ctb = 4, log2MinTb = 2, log2MaxTb = 5;
    int maxTrDepthInter = 0, maxTrDepthIntra = 0;
    bool scalingListEnabled = false;
    bool spsScalingListPresent = false;
    ScalingList scaling;
    bool amp = false, sao = false;
    bool pcm = false;
    int pcmBitDepth = 8, pcmBitDepthC = 8, log2MinPcm = 3, log2MaxPcm = 3;
    bool pcmLoopFilterDisabled = false;
    std::vector<ShortTermRps> rps;
    bool longTermRefsPresent = false;
    int numLtSps = 0;
    int ltPocLsbSps[33];
    bool ltUsedSps[33];
    bool temporalMvp = false, strongIntraSmoothing = false;
    int matrixCoeffs = 2;  // VUI matrix_coefficients (2: unspecified)
    bool fullRange = false;
    // derived
    int ctbSize = 16, picWCtb = 0, picHCtb = 0, picSizeCtb = 0;
    int minTbW = 0, minTbH = 0;  // in min transform blocks
};

struct Pps {
    bool valid = false;
    int id = 0, spsId = 0;
    bool dependentSliceSegments = false, outputFlagPresent = false;
    int numExtraSliceHeaderBits = 0;
    bool signDataHiding = false, cabacInitPresent = false;
    int numRefIdxL0Default = 1, numRefIdxL1Default = 1;
    int initQp = 26;
    bool constrainedIntraPred = false, transformSkip = false;
    bool cuQpDeltaEnabled = false;
    int diffCuQpDeltaDepth = 0;
    int cbQpOffset = 0, crQpOffset = 0;
    bool sliceChromaQpOffsetsPresent = false;
    bool weightedPred = false, weightedBipred = false;
    bool transquantBypass = false;
    bool tiles = false, entropySync = false;
    int numTileCols = 1, numTileRows = 1;
    bool uniformSpacing = true;
    std::vector<int> colWidthMinus1, rowHeightMinus1;
    bool loopFilterAcrossTiles = true, loopFilterAcrossSlices = false;
    bool deblockingControlPresent = false, deblockingOverrideEnabled = false, ppsDeblockingDisabled = false;
    int betaOffsetDiv2 = 0, tcOffsetDiv2 = 0;
    bool ppsScalingListPresent = false;
    ScalingList scaling;
    bool listsModificationPresent = false;
    int log2ParMrgLevel = 2;
    bool sliceHeaderExtensionPresent = false;
};

// The picture's tile layout and scan conversions (6.5.1, 6.5.2), for one
// SPS / PPS pair.
struct Layout {
    int spsId = -1, ppsId = -1;
    const void* spsTag = 0;
    const void* ppsTag = 0;
    std::vector<int> colBd, rowBd;     // in CTBs, numCols + 1 / numRows + 1 entries
    std::vector<int> rsToTs, tsToRs;   // CTB addresses
    std::vector<int> tileId;           // by TS address
    std::vector<int> minTbAddrZs;      // by min transform block (y * minTbW + x)
    std::vector<int> ctbTileCol, ctbTileRow;  // by RS address: the tile's column / row index
};

// ---------------------------------------------------------------- pictures --
// Motion kept for later pictures' temporal prediction, one per 16x16 block.
struct ColMv {
    std::int16_t mv[2][2];
    std::int32_t refPoc[2];
    std::uint8_t predFlags;  // bit 0: L0, bit 1: L1; 0 = intra / none
    std::uint8_t longTerm;   // bit 0 / 1: the L0 / L1 reference was long-term
};

struct Frame {
    int w = 0, h = 0, cw = 0, ch = 0;  // luma / chroma, coded size
    int pad = 0, cpad = 0;
    int stride = 0, cstride = 0;
    std::vector<Pel> bufY, bufU, bufV;
    Pel* Y = 0;
    Pel* U = 0;
    Pel* V = 0;
    int bitDepth = 8, bitDepthC = 8;
    int poc = 0;
    bool shortRef = false, longRef = false;
    bool output = false;  // still to be output
    bool missing = false; // made up for a lost reference (8.3.3)
    bool irap = false;
    long long pts = -1;
    int concealed = 0;    // CTBs not decoded
    int decodeOrder = 0;
    int latency = 0;      // pictures decoded since it was waiting for output (C.5.2)
    // conformance window, display info
    int cropLeft = 0, cropRight = 0, cropTop = 0, cropBottom = 0;
    int matrixCoeffs = 2;
    bool fullRange = false;
    std::vector<ColMv> col;  // (w + 15) / 16 per row
    int colStride = 0;
    bool isRef() const { return shortRef || longRef; }
    void alloc(int width, int height, int chromaFormat, int bd, int bdc);
    // Replicates the edge samples into the padding (after the loop filters).
    void extendBorders();
};
typedef std::shared_ptr<Frame> FramePtr;

// --------------------------------------------------------------- slices --
struct PredWeight {
    int lumaLog2Denom = 0, chromaLog2Denom = 0;
    int lw[2][16], lo[2][16];        // luma weight / offset (offset already << (bitDepth - 8))
    int cw[2][16][2], co[2][16][2];  // chroma
};

struct SliceHeader {
    bool firstSliceInPic = false, noOutputOfPriorPics = false;
    int ppsId = 0;
    bool dependent = false;
    int segmentAddress = 0;  // RS
    int sliceAddrRs = 0;     // of the independent slice segment it belongs to
    int type = SliceI;
    bool picOutput = true;
    int pocLsb = 0;
    bool shortTermRpsSpsFlag = false;
    int shortTermRpsIdx = 0;
    ShortTermRps rps;       // the one in use (from the SPS or the header)
    int stRpsBits = 0;      // bits the header's own RPS took (for nothing; kept for debugging)
    int numLtSps = 0, numLtPics = 0;
    int pocLsbLt[33];
    bool usedByCurrPicLt[33];
    bool deltaPocMsbPresent[33];
    int deltaPocMsbCycleLt[33];
    bool temporalMvp = false;
    bool saoLuma = false, saoChroma = false;
    int numRefIdx[2] = {0, 0};
    bool refListModification[2] = {false, false};
    int listEntry[2][16];
    bool mvdL1Zero = false, cabacInit = false;
    bool collocatedFromL0 = true;
    int collocatedRefIdx = 0;
    PredWeight pw;
    bool hasWeights = false;
    int maxNumMergeCand = 5;
    int qpDelta = 0, cbQpOffset = 0, crQpOffset = 0;
    bool deblockingDisabled = false;
    int betaOffsetDiv2 = 0, tcOffsetDiv2 = 0;
    bool loopFilterAcrossSlices = false;
    std::vector<std::uint32_t> entryPoints;  // offsets, bytes (with emulation prevention)
    std::size_t dataOffset = 0;              // slice data start in the RBSP, bytes
    int sliceQpY = 26;
};

// A reference picture as a slice sees it.
struct RefPic {
    Frame* f = 0;
    int poc = 0;
    bool longTerm = false;
};

// What the loop filters need to know of each slice (indexed by the slice
// number in the picture, stored per CTB).
struct SliceInfo {
    int sliceAddrRs = 0;
    bool deblockingDisabled = false;
    int betaOffsetDiv2 = 0, tcOffsetDiv2 = 0;
    bool loopFilterAcrossSlices = false;
    int cbQpOffsetPps = 0, crQpOffsetPps = 0;
    const Frame* refList[2][16] = {};  // the pictures its reference indices name (deblocking compares pictures)
    int refPoc[2][16] = {};             // their POCs and long-term marks (kept with the motion for later pictures)
    bool refLt[2][16] = {};
};

// SAO parameters of one CTB.
struct SaoParams {
    std::uint8_t type[3];   // 0 off, 1 band, 2 edge
    std::uint8_t eoClass[3];
    std::uint8_t bandPos[3];
    std::int8_t offset[3][4];  // SaoOffsetVal[1..4] (signs applied, scaled)
};

// ----------------------------------------------------------- per 4x4 block --
enum BlkFlags : std::uint16_t {
    BlkIntra = 1,
    BlkSkip = 2,
    BlkNoFilter = 4,     // pcm with loop filters off, or cu_transquant_bypass
    BlkCodedLuma = 8,    // its transform block has luma coefficients
    BlkTuEdgeV = 16,     // a transform block edge on its left
    BlkTuEdgeH = 32,     // ... on its top
    BlkPuEdgeV = 64,     // a prediction block edge on its left
    BlkPuEdgeH = 128,
    BlkBypass = 256,     // cu_transquant_bypass (SAO skips it too)
    BlkPcm = 512
};

struct Blk {
    std::int16_t mv[2][2];
    std::int8_t refIdx[2];
    std::uint8_t predFlags;  // bit 0 L0, bit 1 L1
    std::int8_t qp;          // QpY
    std::uint8_t ctDepth;
    std::uint8_t ipm;        // IntraPredModeY
    std::uint16_t flags;
    std::int16_t slice;      // index of the slice in the picture, -1 = not decoded
};

struct MvField {
    std::int16_t mv[2][2];
    std::int8_t refIdx[2];
    std::uint8_t predFlags;
};

// ------------------------------------------------------------------ CABAC --
enum CtxOffsets {
    CTX_SAO_MERGE = 0,
    CTX_SAO_TYPE = 1,
    CTX_SPLIT_CU = 2,          // 3
    CTX_TRANSQUANT_BYPASS = 5,
    CTX_SKIP = 6,              // 3
    CTX_PRED_MODE = 9,
    CTX_PART_MODE = 10,        // 4
    CTX_PREV_INTRA = 14,
    CTX_CHROMA_PRED = 15,
    CTX_RQT_ROOT_CBF = 16,
    CTX_MERGE_FLAG = 17,
    CTX_MERGE_IDX = 18,
    CTX_INTER_PRED = 19,       // 5
    CTX_REF_IDX = 24,          // 2
    CTX_MVP_FLAG = 26,
    CTX_SPLIT_TRANSFORM = 27,  // 3
    CTX_CBF_LUMA = 30,         // 2
    CTX_CBF_CHROMA = 32,       // 5
    CTX_MVD_GT0 = 37,
    CTX_MVD_GT1 = 38,
    CTX_CU_QP_DELTA = 39,      // 2
    CTX_TRANSFORM_SKIP = 41,   // 2 (luma, chroma)
    CTX_LAST_X = 43,           // 18
    CTX_LAST_Y = 61,           // 18
    CTX_CSBF = 79,             // 4
    CTX_SIG = 83,              // 44 (42 + 2 transform-skip, unused here)
    CTX_GT1 = 127,             // 24
    CTX_GT2 = 151,             // 6
    CTX_COUNT = 157
};

struct Cabac {
    const std::uint8_t* p = 0;
    std::size_t size = 0;    // bytes
    std::size_t pos = 0;     // bits read into the 9-bit window
    std::uint32_t range = 510, offset = 0;
    bool over = false;
    std::uint8_t state[CTX_COUNT];  // (pStateIdx << 1) | valMps
    void start(const std::uint8_t* data, std::size_t bytes, std::size_t bitPos);
    void initContexts(int sliceType, bool cabacInitFlag, int qp);
    int decision(int ctx);
    int bypass();
    unsigned bypassBits(int n);
    int terminate();
    // Where the next substream or the PCM samples start after a terminating
    // bin of 1: the engine has read up to and including the stop '1' (its
    // 9-bit window reaches one bit past the encoder's flushed bits), so the
    // next byte boundary from here.
    std::size_t alignedAfterTerminate() const { return ((pos + 7) >> 3) << 3; }
    inline unsigned readBit() {
        if (pos >= size * 8) {
            over = true;
            ++pos;
            return 0;
        }
        const unsigned b = (p[pos >> 3] >> (7 - (pos & 7))) & 1;
        ++pos;
        return b;
    }
    inline unsigned readBits(int n) {
        unsigned v = 0;
        for (int i = 0; i < n; ++i) v = (v << 1) | readBit();
        return v;
    }
};

// ------------------------------------------------------------ transforms --
// Inverse transform of an n x n block of scaled coefficients (row-major,
// [y * n + x]) to residuals, in place.  dst (int16) gets the residual.
void inverseTransform(int* coeff, int log2Size, bool dst4x4, int bitDepth, std::int16_t* residual, int nzW, int nzH);
void transformSkip(const int* coeff, int log2Size, int bitDepth, std::int16_t* residual);

// ------------------------------------------------------------------ intra --
// Predicts an n x n block of component cIdx at (x, y) (in that component's
// samples) from the reconstructed samples around it, with the given
// availability of the 4n+1 reference samples (left column bottom-up, the
// corner, the top row left-to-right).
struct IntraRefs {
    Pel left[129];  // left[0] = corner p[-1][-1], left[1 + i] = p[-1][i]
    Pel top[129];   // top[0] = corner, top[1 + i] = p[i][-1]
};
void predictIntra(const IntraRefs& refs, int mode, int log2Size, int cIdx, int bitDepth, bool strongSmoothing, Pel* dst,
                  int dstStride);

// ------------------------------------------------------------------ inter --
// Motion-compensated prediction samples (14-bit intermediate, 8.5.3.3.3)
// of a w x h luma / chroma block.
void mcLuma(const Frame& ref, int x, int y, int mvx, int mvy, int w, int h, std::int16_t* dst, int dstStride);
void mcChroma(const Frame& ref, const Pel* plane, int xc, int yc, int mvx, int mvy, int w, int h, std::int16_t* dst, int dstStride);

}  // namespace hevc
}  // namespace dtv

#endif
