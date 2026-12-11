// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/H264Slice.cpp
//  Layer:  Library libtuiradio-dtv
//
//  What this file does
//  -------------------
//  One slice's data (ITU-T H.264 7.3.4): its macroblocks, read with CAVLC
//  (9.2) or CABAC (9.3; the contexts that depend on the neighbours are
//  worked out here, 9.3.3.1.1), and each macroblock decoded:
//
//    I_4x4 / I_8x8 / I_16x16 / I_PCM; P_16x16 ... P_8x8 and sub-partitions,
//    P_Skip; B_16x16 ... B_8x8 with L0, L1 and bi-prediction, B_Skip and
//    B_Direct (spatial and temporal, 8.4.1.2); motion vector prediction
//    (8.4.1.3); the inter samples with default, explicit or implicit
//    weights (8.4.2.3); the residual with the 4x4 or 8x8 transform and the
//    scaling matrices (8.5).
//
//  Errors in the stream never crash it: every value read is checked, and a
//  macroblock that goes wrong ends the slice there (the caller conceals the
//  rest).  See H264Internal.h.
// ============================================================================
#include "H264Cabac.h"
#include "H264Internal.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>

namespace dtv {
namespace h264 {

namespace {

const int kZigzag[16] = {0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15};
// The 8x8 frame zig-zag scan (8.5.7, Table 8-13): scan index -> raster.
const int kZigzag8x8[64] = {0,  1,  8,  16, 9,  2,  3,  10, 17, 24, 32, 25, 18, 11, 4,  5,  12, 19, 26, 33, 40, 48,
                            41, 34, 27, 20, 13, 6,  7,  14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23,
                            30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63};
// luma4x4BlkIdx -> raster 4x4 index within the macroblock.
const int kBlkRaster[16] = {0, 1, 4, 5, 2, 3, 6, 7, 8, 9, 12, 13, 10, 11, 14, 15};
// raster -> luma4x4BlkIdx
const int kRasterBlk[16] = {0, 1, 4, 5, 2, 3, 6, 7, 8, 9, 12, 13, 10, 11, 14, 15};

const int kIPcm = 25;              // mb_type I_PCM (Table 7-11)
const int kPIntra = 5;             // P mb_type: 5 + the I type
const int kP8x8 = 3, kP8x8Ref0 = 4;
const int kBIntra = 23;            // B mb_type: 23 + the I type
const int kBDirect = 0, kB8x8 = 22;
const int kMaxPSub = 3, kMaxBSub = 12;
const int kMaxCbpCode = 47;
const int kMaxChromaMode = 3;
const int kMinQpDelta = -26, kMaxQpDelta = 25, kQpRange = 52;
const int kDcPred = 2;             // Intra4x4 / 8x8 DC mode
const int kPcmBytes = 384;         // 256 luma + 2 x 64 chroma samples
const int kMvdClamp = 255;         // |mvd| kept for contexts (the thresholds are 3 and 32)
const int kMaxMvd = 1 << 15;

// Inter prediction of a partition: which lists.
enum { PredNone = 0, PredL0 = 1, PredL1 = 2, PredBi = 3 };
// Partition shapes of a macroblock: 16x16, 16x8, 8x16, 8x8.
enum { Part16x16 = 0, Part16x8, Part8x16, Part8x8 };
// Sub-macroblock shapes: 8x8, 8x4, 4x8, 4x4.
enum { Sub8x8 = 0, Sub8x4, Sub4x8, Sub4x4 };

// B mb_type 0 .. 22 (Table 7-14): shape and the prediction of each partition.
struct BType {
    int shape, pred[2];
};
const BType kBTypes[23] = {{Part16x16, {PredNone, PredNone}}, {Part16x16, {PredL0, PredNone}}, {Part16x16, {PredL1, PredNone}},
                           {Part16x16, {PredBi, PredNone}},   {Part16x8, {PredL0, PredL0}},    {Part8x16, {PredL0, PredL0}},
                           {Part16x8, {PredL1, PredL1}},      {Part8x16, {PredL1, PredL1}},    {Part16x8, {PredL0, PredL1}},
                           {Part8x16, {PredL0, PredL1}},      {Part16x8, {PredL1, PredL0}},    {Part8x16, {PredL1, PredL0}},
                           {Part16x8, {PredL0, PredBi}},      {Part8x16, {PredL0, PredBi}},    {Part16x8, {PredL1, PredBi}},
                           {Part8x16, {PredL1, PredBi}},      {Part16x8, {PredBi, PredL0}},    {Part8x16, {PredBi, PredL0}},
                           {Part16x8, {PredBi, PredL1}},      {Part8x16, {PredBi, PredL1}},    {Part16x8, {PredBi, PredBi}},
                           {Part8x16, {PredBi, PredBi}},      {Part8x8, {PredNone, PredNone}}};
// B sub_mb_type 0 .. 12 (Table 7-18): shape and prediction (0: B_Direct_8x8).
struct SubType {
    int shape, pred;
};
const SubType kBSub[13] = {{Sub8x8, PredNone}, {Sub8x8, PredL0}, {Sub8x8, PredL1}, {Sub8x8, PredBi}, {Sub8x4, PredL0},
                           {Sub4x8, PredL0},   {Sub8x4, PredL1}, {Sub4x8, PredL1}, {Sub8x4, PredBi}, {Sub4x8, PredBi},
                           {Sub4x4, PredL0},   {Sub4x4, PredL1}, {Sub4x4, PredBi}};

inline bool uses(int pred, int list) { return (pred >> list) & 1; }
inline int minPositive(int x, int y) { return x >= 0 && y >= 0 ? std::min(x, y) : std::max(x, y); }

// DistScaleFactor (8-195 .. 8-197) between the current picture and pic0 /
// pic1; false when pic1 and pic0 have the same POC (no scaling).
bool distScaleFactor(int pocCur, const Frame& pic0, const Frame& pic1, int& dsf) {
    const int kPocClip = 127, kTxNum = 16384, kDsfMin = -1024, kDsfMax = 1023;
    const int tb = clip3(-kPocClip - 1, kPocClip, pocCur - pic0.poc);
    const int td = clip3(-kPocClip - 1, kPocClip, pic1.poc - pic0.poc);
    if (td == 0) return false;
    const int tx = (kTxNum + std::abs(td / 2)) / td;
    dsf = clip3(kDsfMin, kDsfMax, (tb * tx + 32) >> 6);
    return true;
}

// ---------------------------------------------------------------------------
class SliceDecoder {
public:
    SliceDecoder(const SliceParams& sp, Frame& cur, std::vector<Mb>& mbs, int mbW, int mbH, Bits& b)
        : sp_(sp), cur_(cur), mbs_(mbs), mbW_(mbW), mbH_(mbH), b_(b), qp_(sp.qp) {
        if (sp.weightMode == WeightImplicit) implicitWeights();
    }

    bool run() {
        if (!sp_.cabac) return runCavlc();
        b_.align();  // cabac_alignment_one_bit
        cabac_.start(b_.p, b_.bytes, b_.pos);
        cabac_.initContexts(sp_.type == SliceI, sp_.cabacInitIdc, sp_.qp);
        return runCabac();
    }

private:
    const SliceParams& sp_;
    Frame& cur_;
    std::vector<Mb>& mbs_;
    int mbW_, mbH_;
    Bits& b_;
    Cabac cabac_;
    int qp_;
    int lastQpDelta_ = 0;  // mb_qp_delta of the previous macroblock (0 when it had none)
    bool subMinOk_ = true; // noSubMbPartSizeLessThan8x8Flag of the last sub_mb_pred
    int implicitW_[kMaxRefs][kMaxRefs];  // w1 of implicit weighting (w0 = 64 - w1); -1: default 32 / 32

    bool b() const { return sp_.type == SliceB; }
    Mb& mb(int a) { return mbs_[static_cast<std::size_t>(a)]; }
    const Mb& mb(int a) const { return mbs_[static_cast<std::size_t>(a)]; }

    // -----------------------------------------------------------------------
    // Slice data (7.3.4).
    bool runCavlc() {
        int addr = sp_.firstMb;
        const int total = mbW_ * mbH_;
        bool more = true;
        while (more) {
            if (sp_.type != SliceI) {
                const std::uint32_t skip = b_.ue();
                if (b_.err || skip > static_cast<std::uint32_t>(total - addr)) return false;
                for (std::uint32_t i = 0; i < skip; ++i) skipMb(addr++);
                if (skip) {
                    more = b_.more();
                    if (!more) break;
                }
            }
            if (addr >= total) return false;
            if (!macroblock(addr)) {
                mb(addr).slice = -1;  // concealed later
                return false;
            }
            ++addr;
            more = b_.more();
        }
        return true;
    }

    bool runCabac() {
        const int total = mbW_ * mbH_;
        for (int addr = sp_.firstMb;; ++addr) {
            if (addr >= total) return false;
            if (sp_.type != SliceI && cabac_.mbSkip(b(), skipInc(addr))) {
                skipMb(addr);
            } else if (!macroblock(addr)) {
                mb(addr).slice = -1;
                return false;
            }
            if (cabac_.over()) {
                mb(addr).slice = -1;
                return false;
            }
            if (cabac_.endOfSlice()) return true;
        }
    }

    // -----------------------------------------------------------------------
    // Neighbours (6.4.9 - 6.4.11, frames only).
    bool available(int addr) const {
        return addr >= 0 && addr < mbW_ * mbH_ && mb(addr).slice == sp_.num;
    }
    int nbA(int a) const { return a % mbW_ > 0 && available(a - 1) ? a - 1 : -1; }
    int nbB(int a) const { return a >= mbW_ && available(a - mbW_) ? a - mbW_ : -1; }
    int nbC(int a) const { return a >= mbW_ && a % mbW_ < mbW_ - 1 && available(a - mbW_ + 1) ? a - mbW_ + 1 : -1; }
    int nbD(int a) const { return a >= mbW_ && a % mbW_ > 0 && available(a - mbW_ - 1) ? a - mbW_ - 1 : -1; }
    bool intraAvail(int n) const { return n >= 0 && (!sp_.constrainedIntra || mb(n).intra); }

    // The 4x4 block at (x4, y4) relative to macroblock a (-1 .. 4): its
    // macroblock and raster index, or -1.
    int blockAt(int a, int x4, int y4, int& blk) const {
        int n = a;
        if (y4 < 0) {
            n = x4 < 0 ? nbD(a) : x4 > 3 ? nbC(a) : nbB(a);
            y4 += 4;
        } else if (x4 < 0) {
            n = nbA(a);
        } else if (x4 > 3) {
            return -1;
        }
        x4 = (x4 + 4) & 3;
        blk = 4 * y4 + x4;
        return n;
    }

    // -----------------------------------------------------------------------
    // CABAC's ctxIdxInc from the neighbours (9.3.3.1.1).
    int skipInc(int a) const {
        const int A = nbA(a), B = nbB(a);
        return (A >= 0 && mb(A).kind != MbSkip) + (B >= 0 && mb(B).kind != MbSkip);
    }
    int mbTypeInc(int a) const {
        const int A = nbA(a), B = nbB(a);
        if (b()) return (A >= 0 && !mb(A).direct16) + (B >= 0 && !mb(B).direct16);
        return (A >= 0 && mb(A).kind != MbI4) + (B >= 0 && mb(B).kind != MbI4);
    }
    int transformInc(int a) const {
        const int A = nbA(a), B = nbB(a);
        return (A >= 0 && mb(A).t8) + (B >= 0 && mb(B).t8);
    }
    int chromaPredInc(int a) const {
        const int A = nbA(a), B = nbB(a);
        auto cond = [&](int n) { return n >= 0 && mb(n).intra && mb(n).kind != MbPcm && mb(n).chromaMode != 0; };
        return cond(A) + cond(B);
    }
    // coded_block_pattern, luma bin b8 (cbpSoFar: the bins already read).
    int cbpLumaInc(int a, int b8, int cbpSoFar) const {
        auto bitClear = [&](int x4, int y4) {
            int blk = 0;
            const int n = blockAt(a, x4, y4, blk);
            if (n < 0) return 0;
            const int b8n = (blk >> 3) * 2 + ((blk & 3) >> 1);
            const int cbp = n == a ? cbpSoFar : mb(n).cbp;
            return ((cbp >> b8n) & 1) ? 0 : 1;
        };
        const int x4 = 2 * (b8 & 1), y4 = 2 * (b8 >> 1);
        return bitClear(x4 - 1, y4) + 2 * bitClear(x4, y4 - 1);
    }
    int cbpChromaInc(int a, int binIdx) const {
        const int A = nbA(a), B = nbB(a);
        auto cond = [&](int n) {
            if (n < 0) return 0;
            const int c = mb(n).cbp >> 4;
            return binIdx ? (c == 2 ? 1 : 0) : (c != 0 ? 1 : 0);
        };
        return cond(A) + 2 * cond(B);
    }
    int refIdxInc(int a, int list, int x4, int y4) const {
        auto cond = [&](int dx, int dy) {
            int blk = 0;
            const int n = blockAt(a, x4 + dx, y4 + dy, blk);
            if (n < 0) return 0;
            const Mb& m = mb(n);
            if (m.kind == MbSkip || m.intra || m.direct[blk]) return 0;
            return m.ref[list][blk] > 0 ? 1 : 0;
        };
        return cond(-1, 0) + 2 * cond(0, -1);
    }
    int mvdSum(int a, int list, int x4, int y4, int comp) const {
        int s = 0, blk = 0;
        int n = blockAt(a, x4 - 1, y4, blk);
        if (n >= 0) s += mb(n).mvd[list][blk][comp];
        n = blockAt(a, x4, y4 - 1, blk);
        if (n >= 0) s += mb(n).mvd[list][blk][comp];
        return s;
    }
    // coded_block_flag (9.3.3.1.1.9).  cat; for luma the 4x4 (x4, y4); for
    // chroma the component c and the 4x4 index k (raster in the 2x2).
    int cbfInc(int a, int cat, int x4, int y4, int c, int k) const {
        const Mb& cur = mb(a);
        auto cond = [&](int n, int blk) -> int {
            if (n < 0) return cur.intra ? 1 : 0;
            const Mb& m = mb(n);
            if (m.kind == MbPcm) return 1;
            if (m.kind == MbSkip) return 0;
            switch (cat) {
            case CatLumaDc: return m.kind == MbI16 && (m.dcCbf & 1) ? 1 : 0;
            case CatChromaDc: return (m.cbp >> 4) != 0 && (m.dcCbf & (2 << c)) ? 1 : 0;
            case CatChromaAc: return (m.cbp >> 4) == 2 && m.nzc[c][blk] ? 1 : 0;
            default: {
                const int b8n = (blk >> 3) * 2 + ((blk & 3) >> 1);
                if (!((m.cbp >> b8n) & 1)) return 0;
                return m.nz[blk] ? 1 : 0;
            }
            }
        };
        if (cat == CatLumaDc || cat == CatChromaDc) return cond(nbA(a), 0) + 2 * cond(nbB(a), 0);
        if (cat == CatChromaAc) {
            const int A = k & 1 ? a : nbA(a), B = k & 2 ? a : nbB(a);
            return cond(A, k & 1 ? k - 1 : k + 1) + 2 * cond(B, k & 2 ? k - 2 : k + 2);
        }
        int blkA = 0, blkB = 0;
        const int A = blockAt(a, x4 - 1, y4, blkA), B = blockAt(a, x4, y4 - 1, blkB);
        return cond(A, blkA) + 2 * cond(B, blkB);
    }

    // -----------------------------------------------------------------------
    // Syntax elements read either way.
    bool readTransform8x8(int a) { return sp_.cabac ? cabac_.transform8x8(transformInc(a)) : b_.flag(); }
    int readChromaMode(int a) {
        if (sp_.cabac) return cabac_.chromaPredMode(chromaPredInc(a));
        const std::uint32_t v = b_.ue();
        return v > static_cast<std::uint32_t>(kMaxChromaMode) ? -1 : static_cast<int>(v);
    }
    bool readRefIdx(int a, int list, int x4, int y4, int& r) {
        const int n = sp_.numRefIdx[list];
        if (n <= 1) return (r = 0), true;
        if (sp_.cabac) {
            r = cabac_.refIdx(refIdxInc(a, list, x4, y4), n);
            return r >= 0;
        }
        r = n == 2 ? !b_.flag() : static_cast<int>(b_.ue());
        return r < n && !b_.err;
    }
    bool readMvd(int a, int list, int x4, int y4, int* d) {
        if (sp_.cabac) {
            for (int c = 0; c < 2; ++c)
                if (!cabac_.mvd(c, mvdSum(a, list, x4, y4, c), d[c])) return false;
        } else {
            d[0] = b_.se();
            d[1] = b_.se();
            if (b_.err) return false;
        }
        return std::abs(d[0]) < kMaxMvd && std::abs(d[1]) < kMaxMvd;
    }
    bool readCbp(int a, bool intra, int& cbp) {
        if (!sp_.cabac) {
            const std::uint32_t code = b_.ue();
            if (code > static_cast<std::uint32_t>(kMaxCbpCode) || b_.err) return false;
            cbp = intra ? kCbpIntra[code] : kCbpInter[code];
            return true;
        }
        int luma = 0;
        for (int b8 = 0; b8 < 4; ++b8)
            if (cabac_.cbpLumaBin(cbpLumaInc(a, b8, luma))) luma |= 1 << b8;
        int chroma = 0;
        if (cabac_.cbpChromaBin(0, cbpChromaInc(a, 0))) chroma = cabac_.cbpChromaBin(1, cbpChromaInc(a, 1)) ? 2 : 1;
        cbp = luma | chroma << 4;
        return true;
    }

    // -----------------------------------------------------------------------
    void initMb(Mb& m) {
        m = Mb();
        m.slice = sp_.num;
        m.dbIdc = sp_.dbIdc;
        m.dbA = sp_.dbA;
        m.dbB = sp_.dbB;
        std::memset(m.ref, -1, sizeof m.ref);
    }

    void setQp(Mb& m, int q) {
        m.qp = q;
        for (int c = 0; c < 2; ++c) m.qpc[c] = chromaQp(q, sp_.chromaQpOffset[c]);
    }

    // Motion vector prediction (8.4.1.3).
    struct Nb {
        bool avail;
        int ref;
        int mv[2];
    };
    Nb neighbour(int a, int x4, int y4, int list, const bool* assigned) const {
        Nb r = {false, -1, {0, 0}};
        int blk = 0;
        const int n = blockAt(a, x4, y4, blk);
        if (n < 0) return r;
        if (n == a && !assigned[blk]) return r;
        const Mb& m = mb(n);
        r.avail = true;
        if (m.intra || m.ref[list][blk] < 0) return r;
        r.ref = m.ref[list][blk];
        r.mv[0] = m.mv[list][blk][0];
        r.mv[1] = m.mv[list][blk][1];
        return r;
    }
    // shape: 0 normal, 1 16x8 top, 2 16x8 bottom, 3 8x16 left, 4 8x16 right
    void predictMv(int a, int x4, int y4, int w4, int list, int ref, int shape, const bool* assigned, int* mvp) const {
        Nb A = neighbour(a, x4 - 1, y4, list, assigned), B = neighbour(a, x4, y4 - 1, list, assigned),
           C = neighbour(a, x4 + w4, y4 - 1, list, assigned);
        if (!C.avail) C = neighbour(a, x4 - 1, y4 - 1, list, assigned);
        if (shape == 1 && B.ref == ref) return (void)(mvp[0] = B.mv[0], mvp[1] = B.mv[1]);
        if (shape == 2 && A.ref == ref) return (void)(mvp[0] = A.mv[0], mvp[1] = A.mv[1]);
        if (shape == 3 && A.ref == ref) return (void)(mvp[0] = A.mv[0], mvp[1] = A.mv[1]);
        if (shape == 4 && C.ref == ref) return (void)(mvp[0] = C.mv[0], mvp[1] = C.mv[1]);
        if (!B.avail && !C.avail && A.avail) B = C = A;
        const int match = (A.ref == ref) + (B.ref == ref) + (C.ref == ref);
        if (match == 1) {
            const Nb& s = A.ref == ref ? A : B.ref == ref ? B : C;
            mvp[0] = s.mv[0];
            mvp[1] = s.mv[1];
            return;
        }
        for (int k = 0; k < 2; ++k)
            mvp[k] = std::max(std::min(A.mv[k], B.mv[k]), std::min(std::max(A.mv[k], B.mv[k]), C.mv[k]));
    }

    void setMotion(Mb& m, int blk, int list, int ref, const int* mv) {
        m.ref[list][blk] = static_cast<std::int8_t>(ref);
        m.mv[list][blk][0] = static_cast<std::int16_t>(ref >= 0 ? mv[0] : 0);
        m.mv[list][blk][1] = static_cast<std::int16_t>(ref >= 0 ? mv[1] : 0);
        m.refPic[list][blk] = ref >= 0 ? sp_.refList[list][static_cast<std::size_t>(ref)] : 0;
    }

    // -----------------------------------------------------------------------
    // Direct prediction (8.4.1.2) of the 4x4 blocks in mask (bit = raster
    // index) into ref / mv; sets m.direct for them.
    struct Direct {
        std::int8_t ref[kLists][16];
        int mv[kLists][16][2];
    };

    // The co-located 4x4 block (8.4.1.2.1): refIdxCol (-1: intra), mvCol, and
    // the picture it refers to.
    void colocated(int a, int blk, int& refIdx, int* mv, std::uint32_t& refId, bool& colShortRef) const {
        refIdx = -1;
        mv[0] = mv[1] = 0;
        refId = 0;
        const Frame* col = sp_.refList[1].empty() ? 0 : sp_.refList[1][0];
        colShortRef = col && col->shortRef;
        if (!col || col->motion.empty() || col->W != cur_.W || col->H != cur_.H) return;
        int x4 = blk & 3, y4 = blk >> 2;
        if (sp_.direct8x8) {  // the corner 4x4 of the 8x8 (8-201)
            x4 = (x4 >> 1) * 3;
            y4 = (y4 >> 1) * 3;
        }
        const int mx = a % mbW_, my = a / mbW_, stride = cur_.W / 4;
        const Motion& mo = col->motion[static_cast<std::size_t>((4 * my + y4) * stride + 4 * mx + x4)];
        const int l = mo.ref[0] >= 0 ? 0 : mo.ref[1] >= 0 ? 1 : -1;
        if (l < 0) return;
        refIdx = mo.ref[l];
        mv[0] = mo.mv[l][0];
        mv[1] = mo.mv[l][1];
        refId = mo.refId[l];
    }

    void directSpatial(int a, Direct& d) const {
        const bool none[16] = {false};
        int ref[kLists], mvp[kLists][2] = {{0, 0}, {0, 0}};
        for (int l = 0; l < kLists; ++l) {
            const Nb A = neighbour(a, -1, 0, l, none), B = neighbour(a, 0, -1, l, none);
            Nb C = neighbour(a, 4, -1, l, none);
            if (!C.avail) C = neighbour(a, -1, -1, l, none);
            ref[l] = minPositive(A.ref, minPositive(B.ref, C.ref));
        }
        const bool zero = ref[0] < 0 && ref[1] < 0;
        if (zero) ref[0] = ref[1] = 0;
        else
            for (int l = 0; l < kLists; ++l)
                if (ref[l] >= 0) predictMv(a, 0, 0, 4, l, ref[l], 0, none, mvp[l]);
        for (int blk = 0; blk < kBlocks; ++blk) {
            int refCol, mvCol[2];
            std::uint32_t idCol;
            bool shortRef;
            colocated(a, blk, refCol, mvCol, idCol, shortRef);
            const bool colZero = shortRef && refCol == 0 && std::abs(mvCol[0]) <= 1 && std::abs(mvCol[1]) <= 1;
            for (int l = 0; l < kLists; ++l) {
                d.ref[l][blk] = static_cast<std::int8_t>(ref[l]);
                const bool z = zero || ref[l] < 0 || (ref[l] == 0 && colZero);
                d.mv[l][blk][0] = z ? 0 : mvp[l][0];
                d.mv[l][blk][1] = z ? 0 : mvp[l][1];
            }
        }
    }

    void directTemporal(int a, Direct& d) const {
        const Frame* pic1 = sp_.refList[1].empty() ? 0 : sp_.refList[1][0];
        for (int blk = 0; blk < kBlocks; ++blk) {
            int refCol, mvCol[2];
            std::uint32_t idCol;
            bool shortRef;
            colocated(a, blk, refCol, mvCol, idCol, shortRef);
            int ref0 = 0;
            if (refCol >= 0) {  // the lowest index in RefPicList0 of the co-located block's reference
                for (std::size_t i = 0; i < sp_.refList[0].size(); ++i)
                    if (sp_.refList[0][i]->id == idCol) {
                        ref0 = static_cast<int>(i);
                        break;
                    }
            }
            const Frame* pic0 = sp_.refList[0][static_cast<std::size_t>(ref0)];
            int dsf = 0;
            const bool scale = pic0 && pic1 && !pic0->longRef && distScaleFactor(sp_.poc, *pic0, *pic1, dsf);
            d.ref[0][blk] = static_cast<std::int8_t>(ref0);
            d.ref[1][blk] = 0;
            for (int k = 0; k < 2; ++k) {
                const int mv0 = scale ? (dsf * mvCol[k] + 128) >> 8 : mvCol[k];
                d.mv[0][blk][k] = mv0;
                d.mv[1][blk][k] = mv0 - mvCol[k];
            }
        }
    }

    void direct(int a, Direct& d) const {
        if (sp_.directSpatial) directSpatial(a, d);
        else directTemporal(a, d);
    }

    void applyDirect(Mb& m, const Direct& d, int blk, int list) {
        const int mv[2] = {d.mv[list][blk][0], d.mv[list][blk][1]};
        setMotion(m, blk, list, d.ref[list][blk], mv);
        m.direct[blk] = 1;
    }

    // -----------------------------------------------------------------------
    void skipMb(int a) {
        Mb& m = mb(a);
        initMb(m);
        m.kind = MbSkip;
        setQp(m, qp_);
        lastQpDelta_ = 0;
        if (b()) {
            m.direct16 = true;
            Direct d;
            direct(a, d);
            for (int blk = 0; blk < kBlocks; ++blk)
                for (int l = 0; l < kLists; ++l) applyDirect(m, d, blk, l);
        } else {
            const bool assigned[16] = {false};
            int mv[2] = {0, 0};
            const Nb A = neighbour(a, -1, 0, 0, assigned), B = neighbour(a, 0, -1, 0, assigned);
            const bool zero = !A.avail || !B.avail || (A.ref == 0 && !A.mv[0] && !A.mv[1]) || (B.ref == 0 && !B.mv[0] && !B.mv[1]);
            if (!zero) predictMv(a, 0, 0, 4, 0, 0, 0, assigned, mv);
            for (int blk = 0; blk < kBlocks; ++blk) setMotion(m, blk, 0, 0, mv);
        }
        interPredict(a, m);
    }

    // -----------------------------------------------------------------------
    // Inter prediction samples with the weights (8.4.2.3), per 4x4 block.
    void implicitWeights() {
        const int kImplicitMin = -64, kImplicitMax = 128;
        for (int i = 0; i < kMaxRefs; ++i)
            for (int j = 0; j < kMaxRefs; ++j) implicitW_[i][j] = -1;
        for (std::size_t i = 0; i < sp_.refList[0].size() && i < static_cast<std::size_t>(kMaxRefs); ++i)
            for (std::size_t j = 0; j < sp_.refList[1].size() && j < static_cast<std::size_t>(kMaxRefs); ++j) {
                const Frame* p0 = sp_.refList[0][i];
                const Frame* p1 = sp_.refList[1][j];
                int dsf = 0;
                if (!p0 || !p1 || p0->longRef || p1->longRef || !distScaleFactor(sp_.poc, *p0, *p1, dsf)) continue;
                const int w1 = dsf >> 2;
                if (w1 < kImplicitMin || w1 > kImplicitMax) continue;
                implicitW_[i][j] = w1;
            }
    }

    static int weigh(int v, int log2, int w, int o) {
        return clip1(log2 >= 1 ? ((v * w + (1 << (log2 - 1))) >> log2) + o : v * w + o);
    }

    // Combines the predictions p0 / p1 (stride 16, w x h) of comp (0 Y,
    // 1 Cb, 2 Cr) into dst.
    void combine(const std::uint8_t* p0, const std::uint8_t* p1, int r0, int r1, int comp, int w, int h, std::uint8_t* dst, int stride) const {
        const int kImplicitLog2 = 5, kDefaultW = 32, kStride = 16;
        const int lw = comp ? 1 : 0;
        if (p0 && p1) {
            int w0 = 1, w1 = 1, o = 0, log2 = 0;  // default: (p0 + p1 + 1) >> 1
            if (sp_.weightMode == WeightExplicit) {
                log2 = sp_.log2Wd[lw];
                w0 = sp_.weight[0][r0][comp];
                w1 = sp_.weight[1][r1][comp];
                o = (sp_.offset[0][r0][comp] + sp_.offset[1][r1][comp] + 1) >> 1;
            } else if (sp_.weightMode == WeightImplicit) {
                log2 = kImplicitLog2;
                w1 = implicitW_[r0][r1] < 0 ? kDefaultW : implicitW_[r0][r1];
                w0 = 2 * kDefaultW - w1;
            }
            const int round = 1 << log2, shift = log2 + 1;
            for (int y = 0; y < h; ++y, dst += stride, p0 += kStride, p1 += kStride)
                for (int x = 0; x < w; ++x) dst[x] = clip1(((p0[x] * w0 + p1[x] * w1 + round) >> shift) + o);
            return;
        }
        const std::uint8_t* p = p0 ? p0 : p1;
        if (sp_.weightMode != WeightExplicit) {
            for (int y = 0; y < h; ++y, dst += stride, p += kStride)
                for (int x = 0; x < w; ++x) dst[x] = p[x];
            return;
        }
        const int l = p0 ? 0 : 1, r = p0 ? r0 : r1;
        const int log2 = sp_.log2Wd[lw], wt = sp_.weight[l][r][comp], o = sp_.offset[l][r][comp];
        for (int y = 0; y < h; ++y, dst += stride, p += kStride)
            for (int x = 0; x < w; ++x) dst[x] = static_cast<std::uint8_t>(weigh(p[x], log2, wt, o));
    }

    void interPredict(int a, const Mb& m) {
        const int mx = a % mbW_, my = a / mbW_;
        const int W = cur_.W, CW = W / 2;
        std::uint8_t pl[kLists][16 * 16], pc[kLists][16 * 16];
        for (int blk = 0; blk < kBlocks; ++blk) {
            const int bx = blk & 3, by = blk >> 2;
            const int x = 16 * mx + 4 * bx, y = 16 * my + 4 * by;
            const std::uint8_t* p[kLists] = {0, 0};
            for (int l = 0; l < kLists; ++l) {
                if (m.ref[l][blk] < 0 || !m.refPic[l][blk]) continue;
                mcLuma(*m.refPic[l][blk], x, y, m.mv[l][blk][0], m.mv[l][blk][1], 4, 4, pl[l]);
                p[l] = pl[l];
            }
            if (!p[0] && !p[1]) continue;  // a damaged stream: no reference
            combine(p[0], p[1], m.ref[0][blk], m.ref[1][blk], 0, 4, 4, &cur_.Y[static_cast<std::size_t>(y * W + x)], W);
            for (int c = 0; c < 2; ++c) {
                const std::uint8_t* q[kLists] = {0, 0};
                for (int l = 0; l < kLists; ++l) {
                    if (!p[l]) continue;
                    const Frame& ref = *m.refPic[l][blk];
                    mcChroma(c ? ref.V : ref.U, ref.W / 2, ref.H / 2, x / 2, y / 2, m.mv[l][blk][0], m.mv[l][blk][1], 2, 2, pc[l]);
                    q[l] = pc[l];
                }
                std::vector<std::uint8_t>& dst = c ? cur_.V : cur_.U;
                combine(q[0], q[1], m.ref[0][blk], m.ref[1][blk], 1 + c, 2, 2, &dst[static_cast<std::size_t>((y / 2) * CW + x / 2)], CW);
            }
        }
    }

    // -----------------------------------------------------------------------
    // The macroblock layer (7.3.5).
    bool macroblock(int a) {
        Mb& m = mb(a);
        initMb(m);
        int type;
        if (sp_.cabac) {
            type = sp_.type == SliceI ? cabac_.mbTypeI(mbTypeInc(a)) : sp_.type == SliceP ? cabac_.mbTypeP() : cabac_.mbTypeB(mbTypeInc(a));
        } else {
            const std::uint32_t v = b_.ue();
            if (b_.err || v > static_cast<std::uint32_t>(kBIntra + kIPcm)) return false;
            type = static_cast<int>(v);
        }
        if (sp_.type == SliceP) {
            if (type < kPIntra) return interMbP(a, type);
            type -= kPIntra;
        } else if (sp_.type == SliceB) {
            if (type < kBIntra) return interMbB(a, type);
            type -= kBIntra;
        }
        if (type > kIPcm) return false;
        m.intra = true;
        if (type == kIPcm) return pcmMb(a);
        return intraMb(a, type);
    }

    bool pcmMb(int a) {
        Mb& m = mb(a);
        m.kind = MbPcm;
        m.cbp = 0x2f;  // all coded, for the neighbours' contexts
        m.dcCbf = 7;
        const int mx = a % mbW_, my = a / mbW_;
        const std::uint8_t* src;
        std::size_t at;
        if (sp_.cabac) {
            at = cabac_.alignedAfterTerminate() / 8;
        } else {
            b_.align();
            at = b_.pos / 8;
        }
        if (at + kPcmBytes > b_.bytes) return false;
        src = b_.p + at;
        for (int y = 0; y < 16; ++y)
            for (int x = 0; x < 16; ++x) cur_.Y[static_cast<std::size_t>((16 * my + y) * cur_.W + 16 * mx + x)] = *src++;
        for (int c = 0; c < 2; ++c)
            for (int y = 0; y < 8; ++y)
                for (int x = 0; x < 8; ++x) (c ? cur_.V : cur_.U)[static_cast<std::size_t>((8 * my + y) * (cur_.W / 2) + 8 * mx + x)] = *src++;
        if (sp_.cabac) cabac_.start(b_.p, b_.bytes, (at + kPcmBytes) * 8);  // 9.3.1.2
        else b_.pos = (at + kPcmBytes) * 8;
        setQp(m, 0);  // the deblocking filter takes qP = 0; QPY stays for the next macroblock
        lastQpDelta_ = 0;
        for (int i = 0; i < kBlocks; ++i) m.nz[i] = 16;
        for (int c = 0; c < 2; ++c)
            for (int i = 0; i < 4; ++i) m.nzc[c][i] = 16;
        return true;
    }

    // Intra4x4PredMode / Intra8x8PredMode of the neighbour 4x4 (x4, y4) for
    // the prediction of the mode (8.3.1.1, 8.3.2.1); -1: use DC.
    int neighbourMode(int a, int x4, int y4, const int* modes) const {
        int blk = 0;
        const int n = blockAt(a, x4, y4, blk);
        if (n != a && !intraAvail(n)) return -1;
        if (n == a) return modes[blk];
        return mb(n).kind == MbI4 ? mb(n).ipm[blk] : kDcPred;
    }

    bool intraMb(int a, int type) {
        Mb& m = mb(a);
        const bool i16 = type > 0;
        int predMode16 = 0, cbp = 0;
        int modes[16] = {0};
        m.kind = i16 ? MbI16 : MbI4;
        if (i16) {
            predMode16 = (type - 1) % 4;
            const int cbpChroma = ((type - 1) / 4) % 3;
            cbp = (type >= 13 ? 15 : 0) | cbpChroma << 4;
        } else {
            if (sp_.transform8x8) m.t8 = readTransform8x8(a);
            const int step = m.t8 ? 4 : 1;  // 8x8 blocks are luma4x4BlkIdx 0, 4, 8, 12
            for (int k = 0; k < kBlocks; k += step) {
                const int r = kBlkRaster[k], x4 = r & 3, y4 = r >> 2;
                const int ma = neighbourMode(a, x4 - 1, y4, modes), mbm = neighbourMode(a, x4, y4 - 1, modes);
                const int pred = ma < 0 || mbm < 0 ? kDcPred : std::min(ma, mbm);
                const bool usePred = sp_.cabac ? cabac_.prevIntraPredFlag() : b_.flag();
                int mode = pred;
                if (!usePred) {
                    const int rem = sp_.cabac ? cabac_.remIntraPred() : static_cast<int>(b_.u(3));
                    mode = rem < pred ? rem : rem + 1;
                }
                if (m.t8) {
                    for (int i = 0; i < 4; ++i) modes[r + (i & 1) + 4 * (i >> 1)] = mode;
                } else {
                    modes[r] = mode;
                }
            }
            for (int i = 0; i < kBlocks; ++i) m.ipm[i] = static_cast<std::int8_t>(modes[i]);
        }
        const int chromaMode = readChromaMode(a);
        if (chromaMode < 0) return false;
        m.chromaMode = static_cast<std::uint8_t>(chromaMode);
        if (!i16 && !readCbp(a, true, cbp)) return false;
        m.cbp = static_cast<std::uint8_t>(cbp);
        return residualAndReconstruct(a, i16, predMode16, modes, chromaMode);
    }

    // P macroblocks (Table 7-13): 0 P_L0_16x16, 1 16x8, 2 8x16, 3 P_8x8, 4 P_8x8ref0.
    bool interMbP(int a, int type) {
        Mb& m = mb(a);
        m.kind = MbInter;
        if (type < kP8x8) {
            const int shape = type == 0 ? Part16x16 : type == 1 ? Part16x8 : Part8x16;
            const int pred[2] = {PredL0, PredL0};
            if (!partitions(a, shape, pred)) return false;
        } else {
            int sub[4], shapes[4], preds[4];
            for (int i = 0; i < 4; ++i) {
                if (sp_.cabac) {
                    sub[i] = cabac_.subMbTypeP();
                } else {
                    const std::uint32_t v = b_.ue();
                    if (v > static_cast<std::uint32_t>(kMaxPSub) || b_.err) return false;
                    sub[i] = static_cast<int>(v);
                }
                shapes[i] = sub[i];
                preds[i] = PredL0;
            }
            if (!subPartitions(a, shapes, preds, type == kP8x8Ref0)) return false;
        }
        return interResidual(a, type >= kP8x8 ? subMinOk_ : true);
    }

    bool interMbB(int a, int type) {
        Mb& m = mb(a);
        m.kind = MbInter;
        if (type == kBDirect) {
            m.direct16 = true;
            Direct d;
            direct(a, d);
            for (int blk = 0; blk < kBlocks; ++blk)
                for (int l = 0; l < kLists; ++l) applyDirect(m, d, blk, l);
            interPredict(a, m);
            return interResidual(a, sp_.direct8x8);
        }
        if (type < kB8x8) {
            if (!partitions(a, kBTypes[type].shape, kBTypes[type].pred)) return false;
            return interResidual(a, true);
        }
        int shapes[4], preds[4];
        for (int i = 0; i < 4; ++i) {
            int s;
            if (sp_.cabac) {
                s = cabac_.subMbTypeB();
            } else {
                const std::uint32_t v = b_.ue();
                if (v > static_cast<std::uint32_t>(kMaxBSub) || b_.err) return false;
                s = static_cast<int>(v);
            }
            shapes[i] = kBSub[s].shape;
            preds[i] = kBSub[s].pred;  // PredNone: B_Direct_8x8
        }
        if (!subPartitions(a, shapes, preds, false)) return false;
        return interResidual(a, subMinOk_);
    }

    // mb_pred for 16x16, 16x8, 8x16 partitions (7.3.5.1): the reference
    // indices of both lists, then the motion vector differences.
    bool partitions(int a, int shape, const int* pred) {
        Mb& m = mb(a);
        const int n = shape == Part16x16 ? 1 : 2;
        int x4[2] = {0, 0}, y4[2] = {0, 0}, w4 = 4, h4 = 4, shapes[2] = {0, 0};
        if (shape == Part16x8) {
            y4[1] = 2;
            h4 = 2;
            shapes[0] = 1;
            shapes[1] = 2;
        } else if (shape == Part8x16) {
            x4[1] = 2;
            w4 = 2;
            shapes[0] = 3;
            shapes[1] = 4;
        }
        int ref[kLists][2] = {{-1, -1}, {-1, -1}};
        for (int l = 0; l < kLists; ++l)
            for (int p = 0; p < n; ++p) {
                if (!uses(pred[p], l)) continue;
                if (!readRefIdx(a, l, x4[p], y4[p], ref[l][p])) return false;
                for (int y = y4[p]; y < y4[p] + h4; ++y)
                    for (int x = x4[p]; x < x4[p] + w4; ++x) m.ref[l][4 * y + x] = static_cast<std::int8_t>(ref[l][p]);
            }
        for (int l = 0; l < kLists; ++l) {
            bool assigned[16] = {false};
            for (int p = 0; p < n; ++p) {
                int mv[2] = {0, 0}, d[2] = {0, 0};
                if (uses(pred[p], l)) {
                    if (!readMvd(a, l, x4[p], y4[p], d)) return false;
                    predictMv(a, x4[p], y4[p], w4, l, ref[l][p], shapes[p], assigned, mv);
                    mv[0] += d[0];
                    mv[1] += d[1];
                }
                for (int y = y4[p]; y < y4[p] + h4; ++y)
                    for (int x = x4[p]; x < x4[p] + w4; ++x) {
                        const int k = 4 * y + x;
                        setMotion(m, k, l, ref[l][p], mv);
                        m.mvd[l][k][0] = static_cast<std::uint8_t>(std::min(std::abs(d[0]), kMvdClamp));
                        m.mvd[l][k][1] = static_cast<std::uint8_t>(std::min(std::abs(d[1]), kMvdClamp));
                        assigned[k] = true;
                    }
            }
        }
        interPredict(a, m);
        return true;
    }

    // sub_mb_pred (7.3.5.2): shapes and preds per 8x8 (PredNone: direct).
    // Sets subMinOk_ (noSubMbPartSizeLessThan8x8Flag).
    bool subPartitions(int a, const int* shapes, const int* preds, bool ref0) {
        Mb& m = mb(a);
        bool anyDirect = false;
        subMinOk_ = true;
        for (int s = 0; s < 4; ++s) {
            if (preds[s] == PredNone) {
                anyDirect = true;
                if (!sp_.direct8x8) subMinOk_ = false;
            } else if (shapes[s] != Sub8x8) {
                subMinOk_ = false;
            }
        }
        Direct d;
        if (anyDirect) direct(a, d);
        int ref[kLists][4] = {{-1, -1, -1, -1}, {-1, -1, -1, -1}};
        for (int l = 0; l < kLists; ++l)
            for (int s = 0; s < 4; ++s) {
                const int sx = 2 * (s & 1), sy = 2 * (s >> 1);
                if (preds[s] == PredNone) {
                    for (int i = 0; i < 4; ++i) {
                        const int k = 4 * (sy + (i >> 1)) + sx + (i & 1);
                        m.direct[k] = 1;
                    }
                    continue;
                }
                if (!uses(preds[s], l)) continue;
                if (ref0) ref[l][s] = 0;
                else if (!readRefIdx(a, l, sx, sy, ref[l][s])) return false;
                for (int i = 0; i < 4; ++i) m.ref[l][4 * (sy + (i >> 1)) + sx + (i & 1)] = static_cast<std::int8_t>(ref[l][s]);
            }
        for (int l = 0; l < kLists; ++l) {
            bool assigned[16] = {false};
            for (int s = 0; s < 4; ++s) {
                const int sx = 2 * (s & 1), sy = 2 * (s >> 1);
                if (preds[s] == PredNone) {
                    for (int i = 0; i < 4; ++i) {
                        const int k = 4 * (sy + (i >> 1)) + sx + (i & 1);
                        applyDirect(m, d, k, l);
                        assigned[k] = true;
                    }
                    continue;
                }
                const int shape = shapes[s];
                const int n = shape == Sub8x8 ? 1 : shape == Sub4x4 ? 4 : 2;
                const int w4 = shape == Sub8x8 || shape == Sub8x4 ? 2 : 1, h4 = shape == Sub8x8 || shape == Sub4x8 ? 2 : 1;
                for (int p = 0; p < n; ++p) {
                    int x4 = sx, y4 = sy;
                    if (shape == Sub8x4) y4 += p;
                    else if (shape == Sub4x8) x4 += p;
                    else if (shape == Sub4x4) {
                        x4 += p & 1;
                        y4 += p >> 1;
                    }
                    int mv[2] = {0, 0}, dd[2] = {0, 0};
                    if (uses(preds[s], l)) {
                        if (!readMvd(a, l, x4, y4, dd)) return false;
                        predictMv(a, x4, y4, w4, l, ref[l][s], 0, assigned, mv);
                        mv[0] += dd[0];
                        mv[1] += dd[1];
                    }
                    for (int y = y4; y < y4 + h4; ++y)
                        for (int x = x4; x < x4 + w4; ++x) {
                            const int k = 4 * y + x;
                            setMotion(m, k, l, uses(preds[s], l) ? ref[l][s] : -1, mv);
                            m.mvd[l][k][0] = static_cast<std::uint8_t>(std::min(std::abs(dd[0]), kMvdClamp));
                            m.mvd[l][k][1] = static_cast<std::uint8_t>(std::min(std::abs(dd[1]), kMvdClamp));
                            assigned[k] = true;
                        }
                }
            }
        }
        interPredict(a, m);
        return true;
    }

    // coded_block_pattern, transform_size_8x8_flag and the residual of an
    // inter macroblock; t8Allowed: the partitions allow the 8x8 transform.
    bool interResidual(int a, bool t8Allowed) {
        Mb& m = mb(a);
        int cbp = 0;
        if (!readCbp(a, false, cbp)) return false;
        m.cbp = static_cast<std::uint8_t>(cbp);
        if ((cbp & 15) && sp_.transform8x8 && t8Allowed) m.t8 = readTransform8x8(a);
        return residualAndReconstruct(a, false, 0, 0, 0);
    }

    // -----------------------------------------------------------------------
    // Residuals.
    int totalCoeffAt(int a, int x4, int y4, bool& ok) const {
        int blk = 0;
        const int n = blockAt(a, x4, y4, blk);
        ok = n >= 0;
        return ok ? mb(n).nz[blk] : 0;
    }
    int nC(int a, int blk) const {  // raster blk of macroblock a
        const int x4 = blk & 3, y4 = blk >> 2;
        bool oa, ob;
        const int na = totalCoeffAt(a, x4 - 1, y4, oa), nb = totalCoeffAt(a, x4, y4 - 1, ob);
        return oa && ob ? (na + nb + 1) >> 1 : oa ? na : ob ? nb : 0;
    }
    int nCChroma(int a, int c, int blk) const {
        const int x = blk & 1, y = blk >> 1;
        int na = 0, nb = 0;
        bool oa = true, ob = true;
        if (x > 0) {
            na = mb(a).nzc[c][blk - 1];
        } else {
            const int n = nbA(a);
            oa = n >= 0;
            if (oa) na = mb(n).nzc[c][blk + 1];
        }
        if (y > 0) {
            nb = mb(a).nzc[c][blk - 2];
        } else {
            const int n = nbB(a);
            ob = n >= 0;
            if (ob) nb = mb(n).nzc[c][blk + 2];
        }
        return oa && ob ? (na + nb + 1) >> 1 : oa ? na : ob ? nb : 0;
    }

    // residual_block_cavlc: levels into coef[start ..] in scan order; total_coeff, or -1.
    int residualCavlc(int nc, int* coef, int start, int maxCoeff) {
        const Vlc* t = nc == -1 ? kCoeffTokenChromaDc : nc < 2 ? kCoeffToken0 : nc < 4 ? kCoeffToken2 : nc < 8 ? kCoeffToken4 : kCoeffToken8;
        const int tok = b_.vlc(t);
        if (tok < 0) return -1;
        const int total = tok >> 2, t1 = tok & 3;
        if (total > maxCoeff) return -1;
        if (!total) return 0;
        int level[16], run[16];
        int suffixLength = total > 10 && t1 < 3 ? 1 : 0;
        for (int i = 0; i < total; ++i) {
            if (i < t1) {
                level[i] = b_.flag() ? -1 : 1;
                continue;
            }
            int prefix = 0;
            while (!b_.u(1)) {
                if (++prefix > 31 || b_.err) return -1;
            }
            int code = (std::min(15, prefix) << suffixLength);
            const int size = prefix == 14 && suffixLength == 0 ? 4 : prefix >= 15 ? prefix - 3 : suffixLength;
            if (size) code += static_cast<int>(b_.u(size));
            if (prefix >= 15 && suffixLength == 0) code += 15;
            if (prefix >= 16) code += (1 << (prefix - 3)) - 4096;
            if (i == t1 && t1 < 3) code += 2;
            level[i] = code & 1 ? (-code - 1) >> 1 : (code + 2) >> 1;
            if (std::abs(level[i]) > kMaxLevel) return -1;
            if (suffixLength == 0) suffixLength = 1;
            if (std::abs(level[i]) > (3 << (suffixLength - 1)) && suffixLength < 6) ++suffixLength;
        }
        int zeros = 0;
        if (total < maxCoeff) {
            zeros = b_.vlc(nc == -1 ? kTotalZerosDc[total] : kTotalZeros[total]);
            if (zeros < 0 || zeros + total > maxCoeff) return -1;
        }
        for (int i = 0; i < total - 1; ++i) {
            if (zeros > 0) {
                run[i] = b_.vlc(kRunBefore[std::min(zeros, 7)]);
                if (run[i] < 0 || run[i] > zeros) return -1;
                zeros -= run[i];
            } else {
                run[i] = 0;
            }
        }
        run[total - 1] = zeros;
        int pos = -1;
        for (int i = total - 1; i >= 0; --i) {
            pos += run[i] + 1;
            coef[start + pos] = level[i];
        }
        return b_.err ? -1 : total;
    }

    // One residual block either way.  CAVLC: nc; CABAC: cat and the block's
    // position for coded_block_flag.  Levels into coef[start ..] (scan order).
    int residualBlock(int a, int nc, int cat, int x4, int y4, int c, int k, int* coef, int start, int maxCoeff) {
        if (!sp_.cabac) return residualCavlc(nc, coef, start, maxCoeff);
        if (cat != CatLuma8x8 && !cabac_.codedBlockFlag(cat, cbfInc(a, cat, x4, y4, c, k))) return 0;
        return cabac_.residual(cat, maxCoeff, coef + start);
    }

    // mb_qp_delta, the residual, and the reconstruction of macroblock a
    // (inter prediction is already in the picture).
    bool residualAndReconstruct(int a, bool i16, int predMode16, const int* modes, int chromaMode) {
        Mb& m = mb(a);
        const int cbp = m.cbp;
        if ((cbp & 0x3f) || i16) {
            int d;
            if (sp_.cabac) {
                const int kBin0 = lastQpDelta_ != 0 ? 1 : 0;
                if (!cabac_.qpDelta(kBin0, d)) return false;
            } else {
                d = b_.se();
            }
            if (d < kMinQpDelta || d > kMaxQpDelta) return false;
            qp_ = (qp_ + d + kQpRange) % kQpRange;
            lastQpDelta_ = d;
        } else {
            lastQpDelta_ = 0;
        }
        setQp(m, qp_);
        const LevelScale& ls = *sp_.scale;
        const int qm = qp_ % 6;
        const int list4Y = m.intra ? 0 : 3, list8 = m.intra ? 0 : 1;
        int luma[16][16];  // per raster block, raster positions, scaled
        int luma8[4][64];  // per 8x8 block (8x8 transform)
        int dcL[16] = {0};
        std::memset(luma, 0, sizeof luma);
        if (m.t8) std::memset(luma8, 0, sizeof luma8);
        if (i16) {
            int lv[16] = {0};
            const int t = residualBlock(a, nC(a, 0), CatLumaDc, 0, 0, 0, 0, lv, 0, 16);
            if (t < 0) return false;
            if (t) m.dcCbf |= 1;
            int c[16];
            for (int k = 0; k < 16; ++k) c[kZigzag[k]] = lv[k];
            lumaDcInverse(c, qp_, ls.s4[list4Y][qm][0], dcL);
        }
        for (int b8 = 0; b8 < 4; ++b8) {
            const int r0 = 8 * (b8 >> 1) + 2 * (b8 & 1);  // raster index of the 8x8's top-left 4x4
            if (!(cbp & (1 << b8))) continue;
            if (m.t8) {
                int lv[64] = {0};
                if (sp_.cabac) {
                    const int t = residualBlock(a, 0, CatLuma8x8, 0, 0, 0, 0, lv, 0, 64);
                    if (t < 0) return false;
                    for (int i = 0; i < 4; ++i) m.nz[r0 + (i & 1) + 4 * (i >> 1)] = static_cast<std::uint8_t>(t);
                } else {
                    for (int i = 0; i < 4; ++i) {  // four interleaved 4x4 lists (7.3.5.3.2)
                        const int r = r0 + (i & 1) + 4 * (i >> 1);
                        int l4[16] = {0};
                        const int t = residualCavlc(nC(a, r), l4, 0, 16);
                        if (t < 0) return false;
                        m.nz[r] = static_cast<std::uint8_t>(t);
                        for (int j = 0; j < 16; ++j) lv[4 * j + i] = l4[j];
                    }
                }
                for (int i = 0; i < 64; ++i)
                    if (lv[i]) luma8[b8][kZigzag8x8[i]] = dequant8(lv[i], ls.s8[list8][qm][kZigzag8x8[i]], qp_);
                continue;
            }
            for (int i = 0; i < 4; ++i) {
                const int r = r0 + (i & 1) + 4 * (i >> 1);
                const int x4 = r & 3, y4 = r >> 2;
                int lv[16] = {0};
                const int t = i16 ? residualBlock(a, nC(a, r), CatLumaAc, x4, y4, 0, 0, lv, 1, 15)
                                  : residualBlock(a, nC(a, r), CatLuma4x4, x4, y4, 0, 0, lv, 0, 16);
                if (t < 0) return false;
                m.nz[r] = static_cast<std::uint8_t>(t);
                for (int j = i16 ? 1 : 0; j < 16; ++j)
                    if (lv[j]) luma[r][kZigzag[j]] = dequant4(lv[j], ls.s4[list4Y][qm][kZigzag[j]], qp_);
            }
        }
        int dcC[2][4] = {{0}}, chroma[2][4][16];
        std::memset(chroma, 0, sizeof chroma);
        const int cbpC = cbp >> 4;
        if (cbpC) {
            for (int c = 0; c < 2; ++c) {
                int lv[4] = {0};
                const int t = residualBlock(a, -1, CatChromaDc, 0, 0, c, 0, lv, 0, 4);
                if (t < 0) return false;
                if (t) m.dcCbf |= static_cast<std::uint8_t>(2 << c);
                const int list = (m.intra ? 1 : 4) + c;
                chromaDcInverse(lv, m.qpc[c], ls.s4[list][m.qpc[c] % 6][0], dcC[c]);
            }
        }
        for (int c = 0; c < 2; ++c) {
            if (cbpC < 2) break;
            const int list = (m.intra ? 1 : 4) + c, qc = m.qpc[c];
            for (int k = 0; k < 4; ++k) {
                int lv[16] = {0};
                const int t = residualBlock(a, nCChroma(a, c, k), CatChromaAc, 0, 0, c, k, lv, 1, 15);
                if (t < 0) return false;
                m.nzc[c][k] = static_cast<std::uint8_t>(t);
                for (int j = 1; j < 16; ++j)
                    if (lv[j]) chroma[c][k][kZigzag[j]] = dequant4(lv[j], ls.s4[list][qc % 6][kZigzag[j]], qc);
            }
        }
        if (sp_.cabac ? cabac_.over() : b_.err) return false;

        // Reconstruction.
        const int mx = a % mbW_, my = a / mbW_, W = cur_.W, CW = W / 2;
        std::uint8_t* Y = &cur_.Y[static_cast<std::size_t>(16 * my * W + 16 * mx)];
        if (m.intra) {
            const int A = nbA(a), B = nbB(a), C = nbC(a), D = nbD(a);
            const bool aA = intraAvail(A), aB = intraAvail(B), aC = intraAvail(C), aD = intraAvail(D);
            if (i16) {
                IntraEdges e = {aA, aB, false, aD};
                if ((predMode16 == 0 && !aB) || (predMode16 == 1 && !aA) || (predMode16 == 3 && !(aA && aB && aD))) return false;
                predIntra16x16(predMode16, Y, W, e, Y, W);
            }
            if (m.t8) {
                for (int b8 = 0; b8 < 4; ++b8) {
                    const int x8 = b8 & 1, y8 = b8 >> 1;
                    std::uint8_t* blk = Y + 8 * y8 * W + 8 * x8;
                    IntraEdges e;
                    e.left = x8 > 0 || aA;
                    e.top = y8 > 0 || aB;
                    e.topLeft = x8 && y8 ? true : x8 ? aB : y8 ? aA : aD;
                    e.topRight = b8 == 0 ? aB : b8 == 1 ? aC : b8 == 2;
                    const int mode = modes[8 * y8 + 2 * x8];
                    if (!modeAllowed(mode, e)) return false;
                    predIntra8x8(mode, blk, W, e, blk, W);
                    if (cbp & (1 << b8)) idct8Add(luma8[b8], blk, W);
                }
            } else {
                for (int k = 0; k < kBlocks; ++k) {
                    const int r = kBlkRaster[k], x4 = r & 3, y4 = r >> 2;
                    std::uint8_t* blk = Y + 4 * y4 * W + 4 * x4;
                    if (!i16) {
                        IntraEdges e;
                        e.left = x4 > 0 || aA;
                        e.top = y4 > 0 || aB;
                        e.topLeft = x4 > 0 && y4 > 0 ? true : x4 > 0 ? aB : y4 > 0 ? aA : aD;
                        if (y4 == 0) e.topRight = x4 < 3 ? aB : aC;
                        else e.topRight = x4 < 3 && kRasterBlk[r - 4 + 1] < k;
                        const int mode = modes[r];
                        if (!modeAllowed(mode, e)) return false;
                        predIntra4x4(mode, blk, W, e, blk, W);
                    }
                    if (i16) luma[r][0] = dcL[4 * y4 + x4];
                    if (i16 || m.nz[r]) dequantIdctAdd(luma[r], blk, W);
                }
            }
            IntraEdges e = {aA, aB, false, aD};
            if ((chromaMode == 1 && !aA) || (chromaMode == 2 && !aB) || (chromaMode == 3 && !(aA && aB && aD))) return false;
            for (int c = 0; c < 2; ++c) {
                std::uint8_t* P = &(c ? cur_.V : cur_.U)[static_cast<std::size_t>(8 * my * CW + 8 * mx)];
                predIntraChroma(chromaMode, P, CW, e, P, CW);
            }
        } else if (m.t8) {
            for (int b8 = 0; b8 < 4; ++b8)
                if (cbp & (1 << b8)) idct8Add(luma8[b8], Y + 8 * (b8 >> 1) * W + 8 * (b8 & 1), W);
        } else {
            for (int r = 0; r < kBlocks; ++r)
                if (m.nz[r]) dequantIdctAdd(luma[r], Y + 4 * (r >> 2) * W + 4 * (r & 3), W);
        }
        if (cbpC) {
            for (int c = 0; c < 2; ++c) {
                std::uint8_t* P = &(c ? cur_.V : cur_.U)[static_cast<std::size_t>(8 * my * CW + 8 * mx)];
                for (int k = 0; k < 4; ++k) {
                    chroma[c][k][0] = dcC[c][k];
                    dequantIdctAdd(chroma[c][k], P + 4 * (k >> 1) * CW + 4 * (k & 1), CW);
                }
            }
        }
        return true;
    }

    // The Intra4x4 / 8x8 mode uses only samples that are there (8.3.1.2, 8.3.2.2).
    static bool modeAllowed(int mode, const IntraEdges& e) {
        return !(((mode == 0 || mode == 3 || mode == 7) && !e.top) || ((mode == 1 || mode == 8) && !e.left) ||
                 ((mode == 4 || mode == 5 || mode == 6) && !(e.top && e.left && e.topLeft)));
    }
};

}  // namespace

bool decodeSliceData(const SliceParams& sp, Frame& cur, std::vector<Mb>& mbs, int mbW, int mbH, Bits& b) {
    SliceDecoder d(sp, cur, mbs, mbW, mbH, b);
    return d.run();
}

void storeMotion(Frame& f, const std::vector<Mb>& mbs, int mbW, int mbH) {
    const int stride = 4 * mbW;
    f.motion.resize(static_cast<std::size_t>(stride * 4 * mbH));
    for (int a = 0; a < mbW * mbH; ++a) {
        const Mb& m = mbs[static_cast<std::size_t>(a)];
        const bool inter = m.slice >= 0 && !m.intra;
        const int mx = a % mbW, my = a / mbW;
        for (int blk = 0; blk < kBlocks; ++blk) {
            Motion& mo = f.motion[static_cast<std::size_t>((4 * my + (blk >> 2)) * stride + 4 * mx + (blk & 3))];
            for (int l = 0; l < kLists; ++l) {
                const bool used = inter && m.ref[l][blk] >= 0 && m.refPic[l][blk];
                mo.ref[l] = used ? m.ref[l][blk] : -1;
                mo.mv[l][0] = used ? m.mv[l][blk][0] : 0;
                mo.mv[l][1] = used ? m.mv[l][blk][1] : 0;
                mo.refId[l] = used ? m.refPic[l][blk]->id : 0;
            }
        }
    }
}

}  // namespace h264
}  // namespace dtv
