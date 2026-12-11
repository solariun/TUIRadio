// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/H264.cpp
//  Layer:  Library libtuiradio-dtv
//
//  The H.264 decoder's NAL units and parameter sets (SPS with scaling
//  matrices and VUI, PPS), slice headers, picture order count, reference
//  lists (P and B) and marking, concealment, and the output in POC order
//  (ITU-T H.264 clauses 7.3, 7.4, 8.2, C.4).  The slice data is
//  H264Slice.cpp, the sample reconstruction H264Recon.cpp.  See H264.h.
// ============================================================================
#include "H264.h"
#include "H264Internal.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <string>

namespace dtv {
namespace h264 {

namespace {

const int kMaxSps = 32, kMaxPps = 256;
const int kScalingLists = 8;   // 4:2:0: six 4x4 lists, two 8x8 (Table 7-2)
const int kScalingLists444 = 12;  // 4:4:4 sends six 8x8 (refused, but parsed)
const int kLists4 = 6;
const int kFlatScale = 16;     // Flat_4x4_16 / Flat_8x8_16
const int kMaxReorder = 16;    // the DPB never holds more frames
const int kMaxOutQueue = 32;   // pictures nobody took: the oldest go
const int kProfileBaseline = 66;
const int kBipredExplicit = 1, kBipredImplicit = 2;  // weighted_bipred_idc

// Default scaling lists (Tables 7-3, 7-4), in zig-zag order.
const std::uint8_t kDefault4x4Intra[16] = {6, 13, 13, 20, 20, 20, 28, 28, 28, 28, 32, 32, 32, 37, 37, 42};
const std::uint8_t kDefault4x4Inter[16] = {10, 14, 14, 20, 20, 20, 24, 24, 24, 24, 27, 27, 27, 30, 30, 34};
const std::uint8_t kDefault8x8Intra[64] = {6,  10, 10, 13, 11, 13, 16, 16, 16, 16, 18, 18, 18, 18, 18, 23, 23, 23, 23, 23, 23, 25,
                                           25, 25, 25, 25, 25, 25, 27, 27, 27, 27, 27, 27, 27, 27, 29, 29, 29, 29, 29, 29, 29, 31,
                                           31, 31, 31, 31, 31, 33, 33, 33, 33, 33, 36, 36, 36, 36, 38, 38, 38, 40, 40, 42};
const std::uint8_t kDefault8x8Inter[64] = {9,  13, 13, 15, 13, 15, 17, 17, 17, 17, 19, 19, 19, 19, 19, 21, 21, 21, 21, 21, 21, 22,
                                           22, 22, 22, 22, 22, 22, 24, 24, 24, 24, 24, 24, 24, 24, 25, 25, 25, 25, 25, 25, 25, 27,
                                           27, 27, 27, 27, 27, 28, 28, 28, 28, 28, 30, 30, 30, 30, 32, 32, 32, 33, 33, 35};
// Zig-zag scans: scan index -> raster (4x4: 8.5.6, 8x8: 8.5.7).
const int kZigzag4[16] = {0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15};
const int kZigzag8[64] = {0,  1,  8,  16, 9,  2,  3,  10, 17, 24, 32, 25, 18, 11, 4,  5,  12, 19, 26, 33, 40, 48,
                          41, 34, 27, 20, 13, 6,  7,  14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23,
                          30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63};

// The scaling lists a parameter set sends (7.3.2.1.1.1), in zig-zag order.
struct ScalingLists {
    bool present = false;                        // seq_ / pic_scaling_matrix_present_flag
    bool listPresent[kScalingLists444] = {false};
    bool useDefault[kScalingLists444] = {false};
    std::uint8_t list[kScalingLists444][64];

    static int size(int i) { return i < kLists4 ? 16 : 64; }
    static const std::uint8_t* defaults(int i) {
        return i < kLists4 ? (i < 3 ? kDefault4x4Intra : kDefault4x4Inter) : (i == kLists4 ? kDefault8x8Intra : kDefault8x8Inter);
    }
    // count lists; false if a delta is out of range.
    bool parse(Bits& b, int count) {
        const int kDeltaMin = -128, kDeltaMax = 127, kWrap = 256, kStart = 8;
        present = true;
        for (int i = 0; i < count; ++i) {
            listPresent[i] = b.flag();
            if (!listPresent[i]) continue;
            int last = kStart, next = kStart;
            for (int j = 0; j < size(i); ++j) {
                if (next != 0) {
                    const int delta = b.se();
                    if (delta < kDeltaMin || delta > kDeltaMax) return false;
                    next = (last + delta + kWrap) % kWrap;
                    useDefault[i] = j == 0 && next == 0;
                }
                list[i][j] = static_cast<std::uint8_t>(next == 0 ? last : next);
                last = list[i][j];
            }
        }
        return !b.err;
    }
};

struct Sps {
    bool valid = false;
    int profile = 0, level = 0, id = 0;
    int log2MaxFrameNum = 4, pocType = 0, log2MaxPocLsb = 4;
    bool deltaPocAlwaysZero = false;
    int offsetNonRef = 0, offsetTopBottom = 0;
    std::vector<int> offsetRefFrame;
    int maxRefFrames = 1;
    bool gapsAllowed = false;
    int mbW = 0, mbH = 0;
    bool frameMbsOnly = true, direct8x8 = false;
    int cropL = 0, cropR = 0, cropT = 0, cropB = 0;
    ScalingLists scaling;
    int reorder = -1;  // max_num_reorder_frames (VUI), -1 if not sent
    const char* unsupported = 0;
};

struct Pps {
    bool valid = false;
    int id = 0, spsId = 0;
    bool cabac = false, bottomFieldPocPresent = false;
    int sliceGroups = 1, numRefIdxDefault[2] = {1, 1};
    bool weighted = false;
    int bipredIdc = 0;  // weighted_bipred_idc
    int initQp = 26, chromaQpOffset = 0, chromaQpOffset2 = 0;
    bool deblockControl = false, constrainedIntra = false, redundantPicCntPresent = false;
    bool transform8x8 = false;
    ScalingLists scaling;
    const char* unsupported = 0;
};

struct RefMod {
    int idc, value;
};
struct Mmco {
    int op, a, b;
};

struct SliceHeader {
    int firstMb = 0, type = 0, ppsId = 0, frameNum = 0, idrPicId = 0;
    int pocLsb = 0, deltaPocBottom = 0, deltaPoc[2] = {0, 0}, redundantPicCnt = 0;
    bool directSpatial = false;
    int numRefIdx[2] = {0, 0};
    std::vector<RefMod> mods[2];
    bool idr = false;
    int nalRefIdc = 0;
    // pred_weight_table: [list][ref][Y, Cb, Cr]
    int lumaLog2 = 0, chromaLog2 = 0;
    int weight[2][kMaxRefs][3] = {{{0}}}, offset[2][kMaxRefs][3] = {{{0}}};
    bool noOutputOfPrior = false, longTermRef = false, adaptive = false;
    std::vector<Mmco> mmcos;
    int cabacInitIdc = 0;
    int qpDelta = 0, dbIdc = 0, dbA = 0, dbB = 0;
};

// MaxDpbMbs of Table A-1 by level_idc; the DPB size in frames for a picture of mbs macroblocks.
int maxDpbFrames(int level, int mbs) {
    static const int kLevels[][2] = {{9, 396},     {10, 396},    {11, 900},    {12, 2376},   {13, 2376},  {20, 2376},
                                     {21, 4752},   {22, 8100},   {30, 8100},   {31, 18000},  {32, 20480}, {40, 32768},
                                     {41, 32768},  {42, 34816},  {50, 110400}, {51, 184320}, {52, 184320}};
    const int kHighest = 696320;  // levels 6 ff.
    int maxMbs = kHighest;
    for (std::size_t i = 0; i < sizeof kLevels / sizeof kLevels[0]; ++i)
        if (kLevels[i][0] == level) maxMbs = kLevels[i][1];
    return std::max(1, std::min(kMaxReorder, maxMbs / std::max(1, mbs)));
}

}  // namespace

// ---------------------------------------------------------------------------
struct Decoder::Impl {
    Stats stats;
    const char* refusal = "";
    std::vector<std::uint8_t> stream;
    std::vector<std::pair<std::size_t, long long> > ptsMarks;  // stream offset -> pts
    std::size_t consumed = 0;  // stream bytes already handed out (for ptsMarks)
    Sps sps[kMaxSps];
    Pps pps[kMaxPps];

    // The picture being decoded.
    FramePtr cur;
    bool inPicture = false;
    SliceHeader first;  // its first slice's header
    const Sps* csps = 0;
    const Pps* cpps = 0;
    std::vector<Mb> mbs;
    int mbW = 0, mbH = 0, sliceNum = 0;
    bool curHasMmco5 = false;
    long long curPts = -1;

    // References and order.
    std::vector<FramePtr> dpb;  // reference frames
    FramePtr last;               // the last picture decoded (concealment)
    std::deque<Picture> out;
    std::vector<Picture> pending;  // decoded, waiting for their turn in POC order (C.4.5.3)
    std::uint32_t nextId = 0;
    int maxLongTermIdx = -1;     // "no long-term frame indices"
    int prevRefFrameNum = 0;
    int prevPocMsb = 0, prevPocLsb = 0, prevFrameNumOffset = 0, prevFrameNum = 0;
    bool prevMmco5 = false;

    // The slice being decoded.
    SliceHeader sh;
    std::vector<Frame*> refList[kLists];
    LevelScale levelScale;  // the picture's scaling matrices

    // -----------------------------------------------------------------------
    void reset() {
        stream.clear();
        ptsMarks.clear();
        consumed = 0;
        for (int i = 0; i < kMaxSps; ++i) sps[i] = Sps();
        for (int i = 0; i < kMaxPps; ++i) pps[i] = Pps();
        cur.reset();
        inPicture = false;
        dpb.clear();
        last.reset();
        out.clear();
        pending.clear();
        maxLongTermIdx = -1;
        prevRefFrameNum = prevPocMsb = prevPocLsb = prevFrameNumOffset = prevFrameNum = 0;
        prevMmco5 = false;
        stats = Stats();
        refusal = "";
    }

    void decode(const std::uint8_t* p, std::size_t n, long long pts) {
        if (pts >= 0) ptsMarks.push_back(std::make_pair(consumed + stream.size(), pts));
        stream.insert(stream.end(), p, p + n);
        // NAL units end where the next start code begins.
        std::size_t start = findStart(0);
        while (start != std::string::npos) {
            const std::size_t next = findStart(start + 3);
            if (next == std::string::npos) break;
            std::size_t end = next;
            while (end > start + 3 && stream[end - 1] == 0) --end;
            nal(start + 3, end);
            start = next;
        }
        const std::size_t keep = start == std::string::npos ? (stream.size() > 3 ? stream.size() - 3 : 0) : start;
        stream.erase(stream.begin(), stream.begin() + static_cast<std::ptrdiff_t>(keep));
        consumed += keep;
        if (stream.size() > (8u << 20)) {  // no start code in 8 MB: garbage
            consumed += stream.size();
            stream.clear();
        }
    }

    void flush() {
        std::size_t start = findStart(0);
        if (start != std::string::npos) {
            std::size_t end = stream.size();
            while (end > start + 3 && stream[end - 1] == 0) --end;
            nal(start + 3, end);
        }
        consumed += stream.size();
        stream.clear();
        finishPicture();
        bump(0);
    }

    std::size_t findStart(std::size_t from) const {
        for (std::size_t i = from; i + 2 < stream.size(); ++i)
            if (stream[i] == 0 && stream[i + 1] == 0 && stream[i + 2] == 1) return i;
        return std::string::npos;
    }

    long long ptsAt(std::size_t offset) {
        long long pts = -1;
        std::size_t used = 0;
        for (std::size_t i = 0; i < ptsMarks.size() && ptsMarks[i].first <= offset; ++i) {
            pts = ptsMarks[i].second;
            used = i + 1;
        }
        ptsMarks.erase(ptsMarks.begin(), ptsMarks.begin() + static_cast<std::ptrdiff_t>(used));
        return pts;
    }

    // -----------------------------------------------------------------------
    void nal(std::size_t from, std::size_t to) {
        if (to <= from) return;
        ++stats.nals;
        const std::uint8_t h = stream[from];
        if (h & 0x80) return;  // forbidden_zero_bit
        const int refIdc = (h >> 5) & 3, type = h & 31;
        std::vector<std::uint8_t> rbsp;
        rbsp.reserve(to - from);
        int zeros = 0;
        for (std::size_t i = from + 1; i < to; ++i) {
            const std::uint8_t b = stream[i];
            if (zeros >= 2 && b == 3) {
                zeros = 0;
                continue;
            }
            rbsp.push_back(b);
            zeros = b == 0 ? zeros + 1 : 0;
        }
        if (rbsp.empty()) return;
        Bits bs;
        bs.init(&rbsp[0], rbsp.size());
        switch (type) {
        case 7: parseSps(bs); break;
        case 8: parsePps(bs); break;
        case 1:
        case 5: slice(bs, refIdc, type == 5, consumed + from); break;
        case 2: refuse("data partitioning"); break;
        case 9:
        case 10:
        case 11: finishPicture(); break;
        default: break;
        }
    }

    void parseSps(Bits& b) {
        Sps s;
        s.profile = static_cast<int>(b.u(8));
        b.u(8);  // constraint flags
        s.level = static_cast<int>(b.u(8));
        s.id = static_cast<int>(b.ue());
        if (s.id >= kMaxSps) return;
        if (s.profile == 100 || s.profile == 110 || s.profile == 122 || s.profile == 244 || s.profile == 44 ||
            s.profile == 83 || s.profile == 86 || s.profile == 118 || s.profile == 128 || s.profile == 138 ||
            s.profile == 139 || s.profile == 134 || s.profile == 135) {
            const std::uint32_t cf = b.ue();
            const bool separatePlanes = cf == 3 && b.flag();
            const std::uint32_t bdl = b.ue(), bdc = b.ue();
            const bool bypass = b.flag();  // qpprime_y_zero_transform_bypass_flag
            if (b.flag() && !s.scaling.parse(b, cf != 3 ? kScalingLists : kScalingLists444)) return;
            if (bypass) s.unsupported = "lossless (transform bypass)";
            if (cf != 1) s.unsupported = separatePlanes ? "separate colour planes" : "chroma format other than 4:2:0";
            if (bdl || bdc) s.unsupported = "more than 8 bits";
        }
        s.log2MaxFrameNum = static_cast<int>(b.ue()) + 4;
        s.pocType = static_cast<int>(b.ue());
        if (s.pocType == 0) {
            s.log2MaxPocLsb = static_cast<int>(b.ue()) + 4;
        } else if (s.pocType == 1) {
            s.deltaPocAlwaysZero = b.flag();
            s.offsetNonRef = b.se();
            s.offsetTopBottom = b.se();
            const std::uint32_t n = b.ue();
            if (n > 255) return;
            for (std::uint32_t i = 0; i < n; ++i) s.offsetRefFrame.push_back(b.se());
        } else if (s.pocType != 2) {
            return;
        }
        s.maxRefFrames = static_cast<int>(b.ue());
        s.gapsAllowed = b.flag();
        s.mbW = static_cast<int>(b.ue()) + 1;
        s.mbH = static_cast<int>(b.ue()) + 1;
        s.frameMbsOnly = b.flag();
        if (!s.frameMbsOnly) {
            b.u(1);
            s.unsupported = "interlaced video (field pictures / MBAFF)";
        }
        s.direct8x8 = b.flag();
        if (b.flag()) {
            s.cropL = static_cast<int>(b.ue());
            s.cropR = static_cast<int>(b.ue());
            s.cropT = static_cast<int>(b.ue());
            s.cropB = static_cast<int>(b.ue());
        }
        if (b.err || s.mbW > 256 || s.mbH > 256 || s.log2MaxFrameNum > 16 || s.log2MaxPocLsb > 16 || s.maxRefFrames > 16)
            return;
        if (2 * (s.cropL + s.cropR) >= 16 * s.mbW || 2 * (s.cropT + s.cropB) >= 16 * s.mbH) s.cropL = s.cropR = s.cropT = s.cropB = 0;
        if (b.flag()) parseVui(b, s);  // a damaged VUI only loses the reorder depth
        s.valid = true;
        sps[s.id] = s;
    }

    // vui_parameters (E.1.1), for max_num_reorder_frames.
    static void parseVui(Bits& b, Sps& s) {
        const int kExtendedSar = 255, kMaxCpb = 32;
        if (b.flag() && b.u(8) == static_cast<std::uint32_t>(kExtendedSar)) b.u(32);  // aspect ratio
        if (b.flag()) b.u(1);                                                         // overscan
        if (b.flag()) {                                                               // video signal type
            b.u(4);
            if (b.flag()) b.u(24);
        }
        if (b.flag()) {  // chroma location
            b.ue();
            b.ue();
        }
        if (b.flag()) {  // timing
            b.u(32);
            b.u(32);
            b.u(1);
        }
        bool hrd = false;
        for (int k = 0; k < 2; ++k) {  // NAL and VCL HRD
            if (!b.flag()) continue;
            hrd = true;
            const std::uint32_t cpb = b.ue() + 1;
            if (cpb > static_cast<std::uint32_t>(kMaxCpb)) return;
            b.u(8);
            for (std::uint32_t i = 0; i < cpb; ++i) {
                b.ue();
                b.ue();
                b.u(1);
            }
            b.u(20);
        }
        if (hrd) b.u(1);  // low_delay_hrd_flag
        b.u(1);           // pic_struct_present_flag
        if (b.err || !b.flag()) return;
        b.u(1);
        for (int i = 0; i < 4; ++i) b.ue();
        const std::uint32_t reorder = b.ue();
        b.ue();  // max_dec_frame_buffering
        if (!b.err && reorder <= static_cast<std::uint32_t>(kMaxReorder)) s.reorder = static_cast<int>(reorder);
    }

    void parsePps(Bits& b) {
        Pps p;
        p.id = static_cast<int>(b.ue());
        p.spsId = static_cast<int>(b.ue());
        if (p.id >= kMaxPps || p.spsId >= kMaxSps) return;
        p.cabac = b.flag();
        p.bottomFieldPocPresent = b.flag();
        p.sliceGroups = static_cast<int>(b.ue()) + 1;
        if (p.sliceGroups > 1) {
            p.unsupported = "slice groups (FMO)";
            pps[p.id] = p;  // refused, but known
            pps[p.id].valid = true;
            return;
        }
        for (int l = 0; l < kLists; ++l) p.numRefIdxDefault[l] = static_cast<int>(b.ue()) + 1;
        p.weighted = b.flag();
        p.bipredIdc = static_cast<int>(b.u(2));
        p.initQp = 26 + b.se();
        b.se();  // qs
        p.chromaQpOffset = b.se();
        p.deblockControl = b.flag();
        p.constrainedIntra = b.flag();
        p.redundantPicCntPresent = b.flag();
        p.chromaQpOffset2 = p.chromaQpOffset;
        if (b.more()) {
            p.transform8x8 = b.flag();
            // 8x8 lists only with the 8x8 transform; 4:4:4 (six of them) is refused anyway.
            if (b.flag() && !p.scaling.parse(b, kLists4 + (p.transform8x8 ? 2 : 0))) return;
            p.chromaQpOffset2 = b.se();
        }
        const int kMaxOffset = 12, kMaxBipred = 2;
        if (b.err || p.numRefIdxDefault[0] > kMaxRefs || p.numRefIdxDefault[1] > kMaxRefs || p.initQp < 0 || p.initQp > 51 ||
            p.chromaQpOffset < -kMaxOffset || p.chromaQpOffset > kMaxOffset || p.chromaQpOffset2 < -kMaxOffset ||
            p.chromaQpOffset2 > kMaxOffset || p.bipredIdc > kMaxBipred)
            return;
        p.valid = true;
        pps[p.id] = p;
    }

    // The picture's scaling matrices from its SPS and PPS with the
    // fall-back rules A and B (Table 7-2), into levelScale.
    void scalingMatrices(const Sps& s, const Pps& p) {
        std::uint8_t seq[kScalingLists][64], pic[kScalingLists][64];
        auto resolve = [](const ScalingLists& sl, std::uint8_t out[kScalingLists][64], const std::uint8_t fallB[kScalingLists][64]) {
            for (int i = 0; i < kScalingLists; ++i) {
                const int n = ScalingLists::size(i);
                const std::uint8_t* src;
                if (!sl.present) {
                    std::memset(out[i], kFlatScale, 64);
                    continue;
                }
                if (sl.listPresent[i]) src = sl.useDefault[i] ? ScalingLists::defaults(i) : sl.list[i];
                else if (i == 0 || i == 3 || i >= kLists4) src = fallB ? fallB[i] : ScalingLists::defaults(i);  // rule B / A
                else src = out[i - 1];
                std::memmove(out[i], src, static_cast<std::size_t>(n));
            }
        };
        resolve(s.scaling, seq, 0);
        if (p.scaling.present) resolve(p.scaling, pic, s.scaling.present ? seq : 0);
        else std::memcpy(pic, seq, sizeof pic);
        std::uint8_t r4[kLists4][16], r8[2][64];
        for (int i = 0; i < kLists4; ++i)
            for (int k = 0; k < 16; ++k) r4[i][kZigzag4[k]] = pic[i][k];
        for (int i = 0; i < 2; ++i)
            for (int k = 0; k < 64; ++k) r8[i][kZigzag8[k]] = pic[kLists4 + i][k];
        buildLevelScale(r4, r8, levelScale);
    }

    void refuse(const char* why) {
        refusal = why;
        ++stats.refusedSlices;
    }

    // -----------------------------------------------------------------------
    bool parseRefMods(Bits& b, std::vector<RefMod>& mods) {
        const int kMaxMods = 64, kEnd = 3;
        if (!b.flag()) return true;
        for (int i = 0; i < kMaxMods; ++i) {
            RefMod m;
            m.idc = static_cast<int>(b.ue());
            if (m.idc == kEnd) return true;
            if (m.idc > kEnd || b.err) return false;
            m.value = static_cast<int>(b.ue());
            mods.push_back(m);
        }
        return false;
    }

    // pred_weight_table (7.3.3.2).
    bool parseWeights(Bits& b, SliceHeader& h) {
        const int kMaxLog2 = 7, kMin = -128, kMax = 127;
        h.lumaLog2 = static_cast<int>(b.ue());
        h.chromaLog2 = static_cast<int>(b.ue());
        if (h.lumaLog2 > kMaxLog2 || h.chromaLog2 > kMaxLog2) return false;
        for (int l = 0; l < (h.type == SliceB ? 2 : 1); ++l) {
            for (int i = 0; i < h.numRefIdx[l]; ++i) {
                h.weight[l][i][0] = 1 << h.lumaLog2;
                h.offset[l][i][0] = 0;
                for (int c = 1; c < 3; ++c) {
                    h.weight[l][i][c] = 1 << h.chromaLog2;
                    h.offset[l][i][c] = 0;
                }
                // Sent weights and offsets are -128 .. 127; the inferred weight may be 128.
                auto ok = [&](int w, int o) { return w >= kMin && w <= kMax && o >= kMin && o <= kMax; };
                if (b.flag()) {
                    h.weight[l][i][0] = b.se();
                    h.offset[l][i][0] = b.se();
                    if (!ok(h.weight[l][i][0], h.offset[l][i][0])) return false;
                }
                if (b.flag()) {
                    for (int c = 1; c < 3; ++c) {
                        h.weight[l][i][c] = b.se();
                        h.offset[l][i][c] = b.se();
                        if (!ok(h.weight[l][i][c], h.offset[l][i][c])) return false;
                    }
                }
            }
        }
        return !b.err;
    }

    bool parseSliceHeader(Bits& b, SliceHeader& h, int refIdc, bool idr) {
        const int kSliceTypes = 5, kMaxCabacInitIdc = 2, kMaxDbIdc = 2, kMaxDbOffset = 12;
        h = SliceHeader();
        h.idr = idr;
        h.nalRefIdc = refIdc;
        h.firstMb = static_cast<int>(b.ue());
        h.type = static_cast<int>(b.ue() % kSliceTypes);
        h.ppsId = static_cast<int>(b.ue());
        if (h.ppsId >= kMaxPps || !pps[h.ppsId].valid) return ++stats.refusedSlices, false;  // joined mid-stream: wait for the parameter sets
        const Pps& p = pps[h.ppsId];
        if (p.unsupported) return refuse(p.unsupported), false;
        if (!sps[p.spsId].valid) return ++stats.refusedSlices, false;
        const Sps& s = sps[p.spsId];
        if (s.unsupported) return refuse(s.unsupported), false;
        if (h.type == SliceSP || h.type == SliceSI) return refuse("SP / SI slices"), false;
        h.frameNum = static_cast<int>(b.u(s.log2MaxFrameNum));
        if (idr) h.idrPicId = static_cast<int>(b.ue());
        if (s.pocType == 0) {
            h.pocLsb = static_cast<int>(b.u(s.log2MaxPocLsb));
            if (p.bottomFieldPocPresent) h.deltaPocBottom = b.se();
        } else if (s.pocType == 1 && !s.deltaPocAlwaysZero) {
            h.deltaPoc[0] = b.se();
            if (p.bottomFieldPocPresent) h.deltaPoc[1] = b.se();
        }
        if (p.redundantPicCntPresent) h.redundantPicCnt = static_cast<int>(b.ue());
        if (h.type == SliceB) h.directSpatial = b.flag();
        if (h.type != SliceI) {
            h.numRefIdx[0] = p.numRefIdxDefault[0];
            if (h.type == SliceB) h.numRefIdx[1] = p.numRefIdxDefault[1];
            if (b.flag()) {
                h.numRefIdx[0] = static_cast<int>(b.ue()) + 1;
                if (h.type == SliceB) h.numRefIdx[1] = static_cast<int>(b.ue()) + 1;
            }
            if (h.numRefIdx[0] > kMaxRefs || h.numRefIdx[1] > kMaxRefs) return false;
            if (!parseRefMods(b, h.mods[0])) return false;
            if (h.type == SliceB && !parseRefMods(b, h.mods[1])) return false;
            if (((p.weighted && h.type == SliceP) || (p.bipredIdc == kBipredExplicit && h.type == SliceB)) && !parseWeights(b, h))
                return false;
        }
        if (refIdc) {
            if (idr) {
                h.noOutputOfPrior = b.flag();
                h.longTermRef = b.flag();
            } else if ((h.adaptive = b.flag())) {
                for (int i = 0; i < 66; ++i) {
                    Mmco m = {static_cast<int>(b.ue()), 0, 0};
                    if (m.op == 0) break;
                    if (m.op > 6 || b.err) return false;
                    if (m.op == 1 || m.op == 3) m.a = static_cast<int>(b.ue());
                    if (m.op == 2) m.a = static_cast<int>(b.ue());
                    if (m.op == 3 || m.op == 6) m.b = static_cast<int>(b.ue());
                    if (m.op == 4) m.a = static_cast<int>(b.ue());
                    h.mmcos.push_back(m);
                }
            }
        }
        if (p.cabac && h.type != SliceI) {
            h.cabacInitIdc = static_cast<int>(b.ue());
            if (h.cabacInitIdc > kMaxCabacInitIdc) return false;
        }
        h.qpDelta = b.se();
        if (p.deblockControl) {
            h.dbIdc = static_cast<int>(b.ue());
            if (h.dbIdc > kMaxDbIdc) return false;
            if (h.dbIdc != 1) {
                h.dbA = 2 * b.se();
                h.dbB = 2 * b.se();
                if (h.dbA < -kMaxDbOffset || h.dbA > kMaxDbOffset || h.dbB < -kMaxDbOffset || h.dbB > kMaxDbOffset) return false;
            }
        }
        const int qpv = p.initQp + h.qpDelta;
        if (qpv < 0 || qpv > 51) return false;
        if (h.firstMb >= s.mbW * s.mbH) return false;
        return !b.err;
    }

    bool newPicture(const SliceHeader& h) const {
        if (!inPicture) return true;
        const Sps& s = *csps;
        return h.frameNum != first.frameNum || h.ppsId != first.ppsId || (h.nalRefIdc == 0) != (first.nalRefIdc == 0) ||
               h.idr != first.idr || (h.idr && h.idrPicId != first.idrPicId) ||
               (s.pocType == 0 && (h.pocLsb != first.pocLsb || h.deltaPocBottom != first.deltaPocBottom)) ||
               (s.pocType == 1 && (h.deltaPoc[0] != first.deltaPoc[0] || h.deltaPoc[1] != first.deltaPoc[1]));
    }

    void slice(Bits& b, int refIdc, bool idr, std::size_t offset) {
        SliceHeader h;
        if (!parseSliceHeader(b, h, refIdc, idr)) {
            if (*refusal == 0) refusal = "damaged slice header";
            ++stats.errorSlices;
            return;
        }
        if (h.redundantPicCnt > 0) return;  // the primary picture is used
        ++stats.slices;
        const Pps& p = pps[h.ppsId];
        const Sps& s = sps[p.spsId];
        if (newPicture(h)) {
            finishPicture();
            if (inPicture) return;
            startPicture(h, &s, &p, ptsAt(offset));
        }
        sh = h;
        if (h.type != SliceI && !buildRefLists()) {
            ++stats.errorSlices;
            return;
        }
        ++sliceNum;
        SliceParams sp;
        sp.type = h.type;
        sp.num = sliceNum;
        sp.firstMb = h.firstMb;
        sp.qp = p.initQp + h.qpDelta;
        sp.cabac = p.cabac;
        sp.cabacInitIdc = h.cabacInitIdc;
        sp.constrainedIntra = p.constrainedIntra;
        sp.transform8x8 = p.transform8x8;
        sp.direct8x8 = s.direct8x8;
        sp.directSpatial = h.directSpatial;
        sp.chromaQpOffset[0] = p.chromaQpOffset;
        sp.chromaQpOffset[1] = p.chromaQpOffset2;
        for (int l = 0; l < kLists; ++l) {
            sp.numRefIdx[l] = h.numRefIdx[l];
            sp.refList[l] = refList[l];
        }
        if ((h.type == SliceP && p.weighted) || (h.type == SliceB && p.bipredIdc == kBipredExplicit)) {
            sp.weightMode = WeightExplicit;
            sp.log2Wd[0] = h.lumaLog2;
            sp.log2Wd[1] = h.chromaLog2;
            std::memcpy(sp.weight, h.weight, sizeof sp.weight);
            std::memcpy(sp.offset, h.offset, sizeof sp.offset);
        } else if (h.type == SliceB && p.bipredIdc == kBipredImplicit) {
            sp.weightMode = WeightImplicit;
        }
        sp.poc = cur->poc;
        sp.dbIdc = h.dbIdc;
        sp.dbA = h.dbA;
        sp.dbB = h.dbB;
        sp.scale = &levelScale;
        if (!decodeSliceData(sp, *cur, mbs, mbW, mbH, b)) ++stats.errorSlices;
    }

    // -----------------------------------------------------------------------
    void startPicture(const SliceHeader& h, const Sps* s, const Pps* p, long long pts) {
        const int maxFrameNum = 1 << s->log2MaxFrameNum;
        if (h.idr) {
            prevRefFrameNum = 0;
        } else if (h.frameNum != prevRefFrameNum && h.frameNum != (prevRefFrameNum + 1) % maxFrameNum && !dpb.empty()) {
            fillFrameNumGap(h.frameNum, s);
        }
        csps = s;
        cpps = p;
        first = h;
        mbW = s->mbW;
        mbH = s->mbH;
        mbs.assign(static_cast<std::size_t>(mbW * mbH), Mb());
        sliceNum = 0;
        cur = std::make_shared<Frame>();
        cur->alloc(16 * mbW, 16 * mbH);
        cur->id = newId();
        cur->frameNum = h.frameNum;
        cur->idr = h.idr;
        cur->pts = pts;
        cur->poc = computePoc(h, *s);
        curHasMmco5 = false;
        for (std::size_t i = 0; i < h.mmcos.size(); ++i)
            if (h.mmcos[i].op == 5) curHasMmco5 = true;
        if (h.idr) {
            // All references go; with no_output_of_prior_pics nothing waits anyway.
            for (std::size_t i = 0; i < dpb.size(); ++i) dpb[i]->shortRef = dpb[i]->longRef = false;
            dpb.clear();
        }
        scalingMatrices(*s, *p);
        inPicture = true;
    }

    std::uint32_t newId() {
        if (++nextId == 0) ++nextId;  // 0 means "no picture"
        return nextId;
    }

    // Missing frame_num values: frames copied from the latest, as references.
    void fillFrameNumGap(int frameNum, const Sps* s) {
        const int maxFrameNum = 1 << s->log2MaxFrameNum;
        int fn = (prevRefFrameNum + 1) % maxFrameNum;
        for (int n = 0; fn != frameNum && n < 16; ++n, fn = (fn + 1) % maxFrameNum) {
            FramePtr g = std::make_shared<Frame>();
            if (last && last->W == 16 * s->mbW && last->H == 16 * s->mbH) *g = *last;
            else g->alloc(16 * s->mbW, 16 * s->mbH);
            g->id = newId();
            g->motion.clear();  // no motion: a direct prediction from it sees intra blocks
            g->frameNum = fn;
            g->shortRef = true;
            g->longRef = false;
            g->longTermIdx = -1;
            slidingWindow(s, fn);
            dpb.push_back(g);
            prevRefFrameNum = fn;
        }
    }

    int computePoc(const SliceHeader& h, const Sps& s) {
        const int maxFrameNum = 1 << s.log2MaxFrameNum;
        if (s.pocType == 0) {
            const int maxLsb = 1 << s.log2MaxPocLsb;
            if (h.idr) prevPocMsb = prevPocLsb = 0;
            int msb = prevPocMsb;
            if (h.pocLsb < prevPocLsb && prevPocLsb - h.pocLsb >= maxLsb / 2) msb += maxLsb;
            else if (h.pocLsb > prevPocLsb && h.pocLsb - prevPocLsb > maxLsb / 2) msb -= maxLsb;
            const int top = msb + h.pocLsb, bottom = top + h.deltaPocBottom;
            if (h.nalRefIdc) {
                pendingMsb = msb;
                pendingLsb = h.pocLsb;
            }
            return std::min(top, bottom);
        }
        int frameNumOffset = 0;
        if (!h.idr) frameNumOffset = (prevMmco5 ? 0 : prevFrameNumOffset) + (prevFrameNum > h.frameNum ? maxFrameNum : 0);
        pendingFrameNumOffset = frameNumOffset;
        if (s.pocType == 2) {
            if (h.idr) return 0;
            return h.nalRefIdc ? 2 * (frameNumOffset + h.frameNum) : 2 * (frameNumOffset + h.frameNum) - 1;
        }
        const int n = static_cast<int>(s.offsetRefFrame.size());
        int abs = n ? frameNumOffset + h.frameNum : 0;
        if (!h.nalRefIdc && abs > 0) --abs;
        int expected = 0;
        if (abs > 0) {
            int delta = 0;
            for (int i = 0; i < n; ++i) delta += s.offsetRefFrame[static_cast<std::size_t>(i)];
            const int cycles = (abs - 1) / n, inCycle = (abs - 1) % n;
            expected = cycles * delta;
            for (int i = 0; i <= inCycle; ++i) expected += s.offsetRefFrame[static_cast<std::size_t>(i)];
        }
        if (!h.nalRefIdc) expected += s.offsetNonRef;
        const int top = expected + h.deltaPoc[0], bottom = top + s.offsetTopBottom + h.deltaPoc[1];
        return std::min(top, bottom);
    }
    int pendingMsb = 0, pendingLsb = 0, pendingFrameNumOffset = 0;

    // -----------------------------------------------------------------------
    void computePicNums() {
        const int maxFrameNum = 1 << csps->log2MaxFrameNum;
        for (std::size_t i = 0; i < dpb.size(); ++i) {
            Frame& f = *dpb[i];
            if (f.shortRef) f.frameNumWrap = f.frameNum > first.frameNum ? f.frameNum - maxFrameNum : f.frameNum;
        }
    }

    // The reference picture lists of the slice (8.2.4): initial order,
    // then the modifications.
    bool buildRefLists() {
        computePicNums();
        std::vector<Frame*> st, lt;
        for (std::size_t i = 0; i < dpb.size(); ++i) {
            if (dpb[i]->shortRef) st.push_back(dpb[i].get());
            else if (dpb[i]->longRef) lt.push_back(dpb[i].get());
        }
        std::sort(lt.begin(), lt.end(), [](const Frame* a, const Frame* b) { return a->longTermIdx < b->longTermIdx; });
        std::vector<Frame*> init[kLists];
        if (sh.type == SliceP) {  // 8.2.4.2.1: descending PicNum
            init[0] = st;
            std::sort(init[0].begin(), init[0].end(), [](const Frame* a, const Frame* b) { return a->frameNumWrap > b->frameNumWrap; });
        } else {  // 8.2.4.2.3: before the current picture (POC descending), after it (ascending); L1 the other way
            const int poc = cur->poc;
            std::vector<Frame*> before, after;
            for (std::size_t i = 0; i < st.size(); ++i) (st[i]->poc < poc ? before : after).push_back(st[i]);
            std::sort(before.begin(), before.end(), [](const Frame* a, const Frame* b) { return a->poc > b->poc; });
            std::sort(after.begin(), after.end(), [](const Frame* a, const Frame* b) { return a->poc < b->poc; });
            init[0] = before;
            init[0].insert(init[0].end(), after.begin(), after.end());
            init[1] = after;
            init[1].insert(init[1].end(), before.begin(), before.end());
        }
        for (int l = 0; l < kLists; ++l) init[l].insert(init[l].end(), lt.begin(), lt.end());
        if (sh.type == SliceB && init[1].size() > 1 && init[0] == init[1]) std::swap(init[1][0], init[1][1]);
        // Lost references: predict from what there is (concealment).
        Frame* any = !st.empty() ? st[0] : !lt.empty() ? lt[0] : last ? last.get() : 0;
        if (!any) return false;
        for (int l = 0; l < kLists; ++l) {
            refList[l].clear();
            if (sh.numRefIdx[l] > 0) modifyList(init[l], st, lt, sh.mods[l], sh.numRefIdx[l], refList[l], any);
        }
        return true;
    }

    // 8.2.4.3 on one list: list keeps n entries.
    void modifyList(std::vector<Frame*> list, const std::vector<Frame*>& st, const std::vector<Frame*>& lt,
                    const std::vector<RefMod>& mods, int n, std::vector<Frame*>& out, Frame* any) {
        list.resize(static_cast<std::size_t>(n), 0);
        const int maxPicNum = 1 << csps->log2MaxFrameNum, currPicNum = first.frameNum;
        int pred = currPicNum, idx = 0;
        for (std::size_t m = 0; m < mods.size() && idx < n; ++m) {
            Frame* pick = 0;
            if (mods[m].idc < 2) {
                const int d = mods[m].value + 1;
                int noWrap = mods[m].idc == 0 ? pred - d : pred + d;
                if (noWrap < 0) noWrap += maxPicNum;
                else if (noWrap >= maxPicNum) noWrap -= maxPicNum;
                pred = noWrap;
                const int picNum = noWrap > currPicNum ? noWrap - maxPicNum : noWrap;
                for (std::size_t i = 0; i < st.size(); ++i)
                    if (st[i]->frameNumWrap == picNum) pick = st[i];
            } else {
                for (std::size_t i = 0; i < lt.size(); ++i)
                    if (lt[i]->longTermIdx == mods[m].value) pick = lt[i];
            }
            if (!pick) continue;  // a lost reference: the list stays as it is
            list.insert(list.begin() + idx, pick);
            for (std::size_t k = static_cast<std::size_t>(idx) + 1; k < list.size(); ++k)
                if (list[k] == pick) {
                    list.erase(list.begin() + static_cast<std::ptrdiff_t>(k));
                    break;
                }
            list.resize(static_cast<std::size_t>(n));
            ++idx;
        }
        for (std::size_t i = 0; i < list.size(); ++i)
            if (!list[i]) list[i] = any;
        out = list;
    }

    void slidingWindow(const Sps* s, int) {
        int numShort = 0, numLong = 0;
        for (std::size_t i = 0; i < dpb.size(); ++i) {
            numShort += dpb[i]->shortRef;
            numLong += dpb[i]->longRef;
        }
        while (numShort + numLong >= std::max(1, s->maxRefFrames) && numShort > 0) {
            std::size_t victim = dpb.size();
            for (std::size_t i = 0; i < dpb.size(); ++i)
                if (dpb[i]->shortRef && (victim == dpb.size() || dpb[i]->frameNumWrap < dpb[victim]->frameNumWrap)) victim = i;
            dpb.erase(dpb.begin() + static_cast<std::ptrdiff_t>(victim));
            --numShort;
        }
    }

    void markReferences() {
        computePicNums();
        const SliceHeader& h = first;
        if (h.idr) {
            dpb.clear();
            if (h.longTermRef) {
                cur->longRef = true;
                cur->longTermIdx = 0;
                maxLongTermIdx = 0;
            } else {
                cur->shortRef = true;
                maxLongTermIdx = -1;
            }
        } else {
            bool currentLong = false;
            if (h.adaptive) {
                const int maxFrameNum = 1 << csps->log2MaxFrameNum;
                for (std::size_t k = 0; k < h.mmcos.size(); ++k) {
                    const Mmco& m = h.mmcos[k];
                    if (m.op == 1 || m.op == 3) {
                        int picNum = first.frameNum - (m.a + 1);
                        if (picNum < -maxFrameNum) continue;
                        for (std::size_t i = 0; i < dpb.size(); ++i) {
                            if (!dpb[i]->shortRef || dpb[i]->frameNumWrap != picNum) continue;
                            if (m.op == 1) {
                                dpb[i]->shortRef = false;
                            } else {
                                for (std::size_t j = 0; j < dpb.size(); ++j)
                                    if (dpb[j]->longRef && dpb[j]->longTermIdx == m.b) dpb[j]->longRef = false;
                                dpb[i]->shortRef = false;
                                dpb[i]->longRef = true;
                                dpb[i]->longTermIdx = m.b;
                            }
                        }
                    } else if (m.op == 2) {
                        for (std::size_t i = 0; i < dpb.size(); ++i)
                            if (dpb[i]->longRef && dpb[i]->longTermIdx == m.a) dpb[i]->longRef = false;
                    } else if (m.op == 4) {
                        maxLongTermIdx = m.a - 1;
                        for (std::size_t i = 0; i < dpb.size(); ++i)
                            if (dpb[i]->longRef && dpb[i]->longTermIdx > maxLongTermIdx) dpb[i]->longRef = false;
                    } else if (m.op == 5) {
                        for (std::size_t i = 0; i < dpb.size(); ++i) dpb[i]->shortRef = dpb[i]->longRef = false;
                        maxLongTermIdx = -1;
                    } else if (m.op == 6) {
                        for (std::size_t i = 0; i < dpb.size(); ++i)
                            if (dpb[i]->longRef && dpb[i]->longTermIdx == m.b) dpb[i]->longRef = false;
                        cur->longRef = true;
                        cur->longTermIdx = m.b;
                        currentLong = true;
                    }
                }
            } else {
                slidingWindow(csps, 0);
            }
            if (!currentLong) cur->shortRef = true;
        }
        dpb.erase(std::remove_if(dpb.begin(), dpb.end(), [](const FramePtr& f) { return !f->shortRef && !f->longRef; }), dpb.end());
        // Too many (a damaged stream): the oldest short-term go.
        while (static_cast<int>(dpb.size()) >= std::max(1, csps->maxRefFrames)) {
            std::size_t victim = 0;
            for (std::size_t i = 1; i < dpb.size(); ++i)
                if (dpb[i]->frameNumWrap < dpb[victim]->frameNumWrap) victim = i;
            dpb.erase(dpb.begin() + static_cast<std::ptrdiff_t>(victim));
        }
        dpb.push_back(cur);
    }

    void finishPicture() {
        if (!inPicture) return;
        inPicture = false;
        // Concealment: the macroblocks no slice reached.
        int lost = 0;
        const Frame* src = last && last->W == cur->W && last->H == cur->H ? last.get() : 0;
        for (int a = 0; a < mbW * mbH; ++a) {
            Mb& m = mbs[static_cast<std::size_t>(a)];
            if (m.slice >= 0) continue;
            ++lost;
            const int mx = a % mbW, my = a / mbW;
            for (int y = 0; y < 16; ++y)
                for (int x = 0; x < 16; ++x) {
                    const std::size_t i = static_cast<std::size_t>((16 * my + y) * cur->W + 16 * mx + x);
                    cur->Y[i] = src ? src->Y[i] : 128;
                }
            for (int y = 0; y < 8; ++y)
                for (int x = 0; x < 8; ++x) {
                    const std::size_t i = static_cast<std::size_t>((8 * my + y) * (cur->W / 2) + 8 * mx + x);
                    cur->U[i] = src ? src->U[i] : 128;
                    cur->V[i] = src ? src->V[i] : 128;
                }
        }
        deblockPicture(*cur, mbs, mbW, mbH);
        // A later B picture's co-located blocks (Baseline has no B slices).
        if (first.nalRefIdc && csps->profile != kProfileBaseline) storeMotion(*cur, mbs, mbW, mbH);
        cur->concealed = lost;
        stats.concealedMbs += static_cast<unsigned long long>(lost);

        if (first.nalRefIdc) {
            markReferences();
            prevRefFrameNum = curHasMmco5 ? 0 : first.frameNum;
            if (csps->pocType == 0) {
                prevPocMsb = curHasMmco5 ? 0 : pendingMsb;
                prevPocLsb = curHasMmco5 ? 0 : pendingLsb;
            }
        }
        prevFrameNumOffset = pendingFrameNumOffset;
        prevFrameNum = curHasMmco5 ? 0 : first.frameNum;
        prevMmco5 = curHasMmco5;

        // Output in POC order (C.4.5.3): an IDR picture or memory_management_control_operation 5
        // starts a new count, so everything before it goes out first.
        if (first.idr || curHasMmco5) bump(0);
        if (curHasMmco5) cur->poc = 0;  // tempPicOrderCnt subtracted (8.2.1)
        Picture pic;
        const Sps& s = *csps;
        const int cl = 2 * s.cropL, cr = 2 * s.cropR, ct = 2 * s.cropT, cb = 2 * s.cropB;
        pic.width = cur->W - cl - cr;
        pic.height = cur->H - ct - cb;
        pic.pts = cur->pts;
        pic.poc = cur->poc;
        pic.idr = cur->idr;
        pic.concealedMbs = lost;
        pic.y.resize(static_cast<std::size_t>(pic.width * pic.height));
        for (int y = 0; y < pic.height; ++y)
            std::memcpy(&pic.y[static_cast<std::size_t>(y * pic.width)], &cur->Y[static_cast<std::size_t>((y + ct) * cur->W + cl)],
                        static_cast<std::size_t>(pic.width));
        const int cw = pic.width / 2, ch = pic.height / 2;
        pic.u.resize(static_cast<std::size_t>(cw * ch));
        pic.v.resize(static_cast<std::size_t>(cw * ch));
        for (int y = 0; y < ch; ++y) {
            const std::size_t from = static_cast<std::size_t>((y + ct / 2) * (cur->W / 2) + cl / 2);
            std::memcpy(&pic.u[static_cast<std::size_t>(y * cw)], &cur->U[from], static_cast<std::size_t>(cw));
            std::memcpy(&pic.v[static_cast<std::size_t>(y * cw)], &cur->V[from], static_cast<std::size_t>(cw));
        }
        pending.push_back(pic);
        bump(reorderDepth(s));
        ++stats.pictures;
        refusal = "";  // decoding again
        last = cur;
        cur.reset();
    }

    // How many decoded pictures may wait for one with a lower POC: the VUI's
    // max_num_reorder_frames, else none for Baseline (no B slices) and for
    // POC type 2 (output order is decoding order), else the DPB size.
    int reorderDepth(const Sps& s) const {
        if (s.reorder >= 0) return s.reorder;
        if (s.profile == kProfileBaseline || s.pocType == 2) return 0;
        return maxDpbFrames(s.level, s.mbW * s.mbH);
    }

    // Outputs the waiting pictures, lowest POC first, until keep are left.
    void bump(int keep) {
        while (static_cast<int>(pending.size()) > keep) {
            std::size_t first = 0;
            for (std::size_t i = 1; i < pending.size(); ++i)
                if (pending[i].poc < pending[first].poc) first = i;
            out.push_back(std::move(pending[first]));
            pending.erase(pending.begin() + static_cast<std::ptrdiff_t>(first));
            if (out.size() > static_cast<std::size_t>(kMaxOutQueue)) out.pop_front();
        }
    }
};

// ---------------------------------------------------------------------------
Decoder::Decoder() : d_(new Impl) { d_->reset(); }
Decoder::~Decoder() {}
void Decoder::reset() { d_->reset(); }
void Decoder::decode(const std::uint8_t* p, std::size_t n, long long pts) { d_->decode(p, n, pts); }
void Decoder::flush() { d_->flush(); }
const Stats& Decoder::stats() const { return d_->stats; }
const char* Decoder::lastRefusal() const { return d_->refusal; }

bool Decoder::takePicture(Picture& out) {
    if (d_->out.empty()) return false;
    out = std::move(d_->out.front());
    d_->out.pop_front();
    return true;
}

void toRgb(const Picture& p, std::vector<std::uint8_t>& rgb) {
    rgb.resize(static_cast<std::size_t>(p.width * p.height * 3));
    const int cw = p.width / 2;
    for (int y = 0; y < p.height; ++y) {
        for (int x = 0; x < p.width; ++x) {
            const int Y = p.y[static_cast<std::size_t>(y * p.width + x)] - 16;
            const std::size_t ci = static_cast<std::size_t>((y / 2) * cw + std::min(x / 2, cw - 1));
            const int U = (ci < p.u.size() ? p.u[ci] : 128) - 128, V = (ci < p.v.size() ? p.v[ci] : 128) - 128;
            const int c = 298 * Y;
            std::uint8_t* o = &rgb[static_cast<std::size_t>((y * p.width + x) * 3)];
            o[0] = clip1((c + 409 * V + 128) >> 8);
            o[1] = clip1((c - 100 * U - 208 * V + 128) >> 8);
            o[2] = clip1((c + 516 * U + 128) >> 8);
        }
    }
}

}  // namespace h264
}  // namespace dtv
