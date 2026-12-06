// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/HevcParse.cpp
//  Layer:  Library libtuiradio-dtv
//
//  What this file does
//  -------------------
//  The HEVC decoder's high level (ITU-T H.265):
//
//    * Annex B: start codes, NAL unit headers (7.3.1), emulation prevention
//      removed with a map back to the NAL bytes (entry points count them);
//    * parameter sets: SPS with profile_tier_level, scaling lists (7.3.4),
//      short-term reference picture sets with inter-RPS prediction (7.3.7),
//      long-term references, the VUI's colour description; PPS with tiles;
//      the tile layout and scan conversions (6.5);
//    * slice segment headers (7.3.6) incl. reference list modification and
//      weighted prediction tables; dependent slice segments;
//    * picture order count (8.3.1), the reference picture set and marking
//      (8.3.2), missing references made up (8.3.3), reference picture lists
//      (8.3.4);
//    * random access: decoding starts at an IRAP picture, RASL pictures of a
//      CRA we started at are skipped;
//    * the slice data handed to CtuDecoder: substream by substream, with
//      the context variables of wavefronts and dependent slice segments,
//      tiles on several threads when allowed;
//    * picture end: concealment of what was not decoded, the loop filters,
//      border padding, the motion kept for temporal prediction, and the
//      decoded picture buffer with its output ("bumping") order (C.5.2).
// ============================================================================
#include "Hevc.h"
#include "HevcDecoder.h"

#include <algorithm>
#include <deque>
#include <string>
#include <thread>

namespace dtv {
namespace hevc {

// ---------------------------------------------------------------- frames --

void Frame::alloc(int width, int height, int chromaFormat, int bd, int bdc) {
    (void)chromaFormat;
    const int p = 80, cp = 40;
    const int ncw = (width + 1) / 2, nch = (height + 1) / 2;
    if (width != w || height != h || bufY.empty()) {
        w = width;
        h = height;
        cw = ncw;
        ch = nch;
        pad = p;
        cpad = cp;
        stride = w + 2 * pad;
        cstride = cw + 2 * cpad;
        bufY.assign(static_cast<std::size_t>(stride) * static_cast<std::size_t>(h + 2 * pad), 0);
        bufU.assign(static_cast<std::size_t>(cstride) * static_cast<std::size_t>(ch + 2 * cpad), 0);
        bufV.assign(bufU.size(), 0);
        colStride = (w + 15) / 16;
        col.assign(static_cast<std::size_t>(colStride * ((h + 15) / 16)), ColMv());
    }
    Y = &bufY[static_cast<std::size_t>(pad * stride + pad)];
    U = &bufU[static_cast<std::size_t>(cpad * cstride + cpad)];
    V = &bufV[static_cast<std::size_t>(cpad * cstride + cpad)];
    bitDepth = bd;
    bitDepthC = bdc;
    shortRef = longRef = output = missing = irap = false;
    pts = -1;
    concealed = 0;
    latency = 0;
}

namespace {
void extendPlane(Pel* p, int w, int h, int stride, int pad) {
    for (int y = 0; y < h; ++y) {
        Pel* row = p + static_cast<std::ptrdiff_t>(y) * stride;
        std::fill(row - pad, row, row[0]);
        std::fill(row + w, row + w + pad, row[w - 1]);
    }
    for (int y = 1; y <= pad; ++y) {
        std::memcpy(p - static_cast<std::ptrdiff_t>(y) * stride - pad, p - pad, sizeof(Pel) * static_cast<std::size_t>(w + 2 * pad));
        std::memcpy(p + static_cast<std::ptrdiff_t>(h - 1 + y) * stride - pad, p + static_cast<std::ptrdiff_t>(h - 1) * stride - pad,
                    sizeof(Pel) * static_cast<std::size_t>(w + 2 * pad));
    }
}
}  // namespace

void Frame::extendBorders() {
    extendPlane(Y, w, h, stride, pad);
    extendPlane(U, cw, ch, cstride, cpad);
    extendPlane(V, cw, ch, cstride, cpad);
}

namespace {

// ------------------------------------------------------------ scaling lists --

const std::uint8_t kDefaultIntra[64] = {16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 17, 16, 17, 16, 17, 18, 17, 18, 18, 17, 18, 21,
                                        19, 20, 21, 20, 19, 21, 24, 22, 22, 24, 24, 22, 22, 24, 25, 25, 27, 30, 27, 25, 25, 29,
                                        31, 35, 35, 31, 29, 36, 41, 44, 41, 36, 47, 54, 54, 47, 65, 70, 65, 88, 88, 115};
const std::uint8_t kDefaultInter[64] = {16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 17, 17, 17, 17, 17, 18, 18, 18, 18, 18, 18, 20,
                                        20, 20, 20, 20, 20, 20, 24, 24, 24, 24, 24, 24, 24, 24, 25, 25, 25, 25, 25, 25, 25, 28,
                                        28, 28, 28, 28, 28, 33, 33, 33, 33, 33, 41, 41, 41, 41, 54, 54, 54, 71, 71, 91};

// Up-right diagonal scan of an n x n block (6.5.3): position -> (x, y).
void diagScan(int n, std::uint8_t* xs, std::uint8_t* ys) {
    int i = 0, x = 0, y = 0;
    while (i < n * n) {
        while (y >= 0) {
            if (x < n && y < n) {
                xs[i] = static_cast<std::uint8_t>(x);
                ys[i] = static_cast<std::uint8_t>(y);
                ++i;
            }
            --y;
            ++x;
        }
        y = x;
        x = 0;
    }
}

struct RawLists {
    std::uint8_t list[4][6][64];
    int dc[4][6];
    void setDefault() {
        for (int s = 0; s < 4; ++s)
            for (int m = 0; m < 6; ++m) {
                for (int i = 0; i < 64; ++i) list[s][m][i] = s == 0 ? 16 : (m < 3 ? kDefaultIntra[i] : kDefaultInter[i]);
                dc[s][m] = 16;
            }
    }
};

bool parseScalingListData(Bits& b, RawLists& r) {
    r.setDefault();
    for (int sizeId = 0; sizeId < 4; ++sizeId)
        for (int matrixId = 0; matrixId < 6; matrixId += sizeId == 3 ? 3 : 1) {
            const int coefNum = std::min(64, 1 << (4 + (sizeId << 1)));
            if (!b.u1()) {
                const unsigned delta = b.ue();
                if (delta) {
                    const int ref = matrixId - static_cast<int>(delta) * (sizeId == 3 ? 3 : 1);
                    if (ref < 0) return false;
                    std::memcpy(r.list[sizeId][matrixId], r.list[sizeId][ref], 64);
                    r.dc[sizeId][matrixId] = r.dc[sizeId][ref];
                } else {
                    for (int i = 0; i < 64; ++i)
                        r.list[sizeId][matrixId][i] = sizeId == 0 ? 16 : (matrixId < 3 ? kDefaultIntra[i] : kDefaultInter[i]);
                    r.dc[sizeId][matrixId] = 16;
                }
            } else {
                int next = 8;
                if (sizeId > 1) {
                    const int dc = b.se() + 8;
                    if (dc < 1 || dc > 255) return false;
                    next = dc;
                    r.dc[sizeId][matrixId] = dc;
                }
                for (int i = 0; i < coefNum; ++i) {
                    const int d = b.se();
                    if (d < -128 || d > 127) return false;
                    next = (next + d + 256) % 256;
                    r.list[sizeId][matrixId][i] = static_cast<std::uint8_t>(next);
                }
            }
        }
    return !b.over;
}

void scalingFactors(const RawLists& r, ScalingList& out) {
    std::uint8_t x4[16], y4[16], x8[64], y8[64];
    diagScan(4, x4, y4);
    diagScan(8, x8, y8);
    for (int sizeId = 0; sizeId < 4; ++sizeId)
        for (int m = 0; m < 6; ++m) {
            std::vector<std::uint8_t>& f = out.factor[sizeId][m];
            if (sizeId == 3 && m != 0 && m != 3) {
                f.clear();
                continue;
            }
            const int n = 4 << sizeId;
            f.assign(static_cast<std::size_t>(n * n), 16);
            if (sizeId == 0) {
                for (int i = 0; i < 16; ++i) f[static_cast<std::size_t>(y4[i] * 4 + x4[i])] = r.list[0][m][i];
            } else {
                const int rep = n / 8;
                for (int i = 0; i < 64; ++i)
                    for (int j = 0; j < rep; ++j)
                        for (int k = 0; k < rep; ++k)
                            f[static_cast<std::size_t>((y8[i] * rep + j) * n + x8[i] * rep + k)] = r.list[sizeId][m][i];
                if (sizeId > 1) f[0] = static_cast<std::uint8_t>(r.dc[sizeId][m]);
            }
        }
}

// ------------------------------------------------------- reference sets --

bool parseStRps(Bits& b, int idx, int num, const std::vector<ShortTermRps>& sets, ShortTermRps& out) {
    bool inter = false;
    if (idx != 0) inter = b.u1();
    if (inter) {
        unsigned deltaIdx = 1;
        if (idx == num) deltaIdx = b.ue() + 1;
        if (deltaIdx > static_cast<unsigned>(idx)) return false;
        const int sign = static_cast<int>(b.u1());
        const unsigned absDelta = b.ue() + 1;
        if (absDelta > 32768) return false;
        const int deltaRps = (1 - 2 * sign) * static_cast<int>(absDelta);
        const ShortTermRps& R = sets[static_cast<std::size_t>(idx - static_cast<int>(deltaIdx))];
        const int nd = R.numDelta();
        bool usedBy[33], useDelta[33];
        for (int j = 0; j <= nd; ++j) {
            usedBy[j] = b.u1();
            useDelta[j] = usedBy[j] ? true : (b.u1() != 0);
        }
        // (7-61)
        int i = 0;
        ShortTermRps o;
        int s0[33], s1[33];
        bool u0[33], u1[33];
        for (int j = R.numPositive - 1; j >= 0; --j) {
            const int d = R.deltaPoc[R.numNegative + j] + deltaRps;
            if (d < 0 && useDelta[R.numNegative + j] && i < 16) s0[i] = d, u0[i++] = usedBy[R.numNegative + j];
        }
        if (deltaRps < 0 && useDelta[nd] && i < 16) s0[i] = deltaRps, u0[i++] = usedBy[nd];
        for (int j = 0; j < R.numNegative; ++j) {
            const int d = R.deltaPoc[j] + deltaRps;
            if (d < 0 && useDelta[j] && i < 16) s0[i] = d, u0[i++] = usedBy[j];
        }
        o.numNegative = i;
        // (7-62)
        i = 0;
        for (int j = R.numNegative - 1; j >= 0; --j) {
            const int d = R.deltaPoc[j] + deltaRps;
            if (d > 0 && useDelta[j] && i < 16) s1[i] = d, u1[i++] = usedBy[j];
        }
        if (deltaRps > 0 && useDelta[nd] && i < 16) s1[i] = deltaRps, u1[i++] = usedBy[nd];
        for (int j = 0; j < R.numPositive; ++j) {
            const int d = R.deltaPoc[R.numNegative + j] + deltaRps;
            if (d > 0 && useDelta[R.numNegative + j] && i < 16) s1[i] = d, u1[i++] = usedBy[R.numNegative + j];
        }
        o.numPositive = i;
        for (int k = 0; k < o.numNegative; ++k) o.deltaPoc[k] = s0[k], o.used[k] = u0[k];
        for (int k = 0; k < o.numPositive; ++k) o.deltaPoc[o.numNegative + k] = s1[k], o.used[o.numNegative + k] = u1[k];
        out = o;
    } else {
        const unsigned nn = b.ue(), np = b.ue();
        if (nn > 16 || np > 16) return false;
        out.numNegative = static_cast<int>(nn);
        out.numPositive = static_cast<int>(np);
        int poc = 0;
        for (int k = 0; k < out.numNegative; ++k) {
            const unsigned d = b.ue() + 1;
            if (d > 32768) return false;
            poc -= static_cast<int>(d);
            out.deltaPoc[k] = poc;
            out.used[k] = b.u1();
        }
        poc = 0;
        for (int k = 0; k < out.numPositive; ++k) {
            const unsigned d = b.ue() + 1;
            if (d > 32768) return false;
            poc += static_cast<int>(d);
            out.deltaPoc[out.numNegative + k] = poc;
            out.used[out.numNegative + k] = b.u1();
        }
    }
    return !b.over;
}

void skipProfileTierLevel(Bits& b, int maxSubMinus1, Sps& s) {
    b.u(2);
    b.u(1);
    s.profile = static_cast<int>(b.u(5));
    b.u(32);
    b.u(4);
    b.u(32);
    b.u(12);
    s.level = static_cast<int>(b.u(8));
    bool pp[8] = {false}, lp[8] = {false};
    for (int i = 0; i < maxSubMinus1; ++i) {
        pp[i] = b.u1();
        lp[i] = b.u1();
    }
    if (maxSubMinus1 > 0)
        for (int i = maxSubMinus1; i < 8; ++i) b.u(2);
    for (int i = 0; i < maxSubMinus1; ++i) {
        if (pp[i]) {
            b.u(32);
            b.u(32);
            b.u(24);
        }
        if (lp[i]) b.u(8);
    }
}

int ceilLog2i(int v) { return v <= 1 ? 0 : ceilLog2(static_cast<unsigned>(v)); }


}  // namespace

// ================================================================== Impl ==

struct Decoder::Impl {
    Stats stats;
    std::string refusal;
    bool skipNonRef = false;
    int threads = 1;

    // Annex B
    std::vector<std::uint8_t> stream;
    std::size_t scanFrom = 0;
    std::vector<std::pair<std::size_t, long long> > ptsMarks;
    std::size_t consumed = 0;
    std::vector<std::uint8_t> rbsp;
    std::vector<std::size_t> epN;  // NAL byte index of every emulation prevention byte

    // parameter sets
    std::vector<Sps> spss = std::vector<Sps>(16);
    std::vector<Pps> ppss = std::vector<Pps>(64);
    unsigned psGeneration = 1;
    std::vector<unsigned> spsGen = std::vector<unsigned>(16, 0), ppsGen = std::vector<unsigned>(64, 0);

    // sequence state
    bool waitIrap = true, afterEos = true, skipRasl = false;
    int prevTid0Poc = 0;
    int decodeOrder = 0;

    // picture buffer
    std::vector<FramePtr> dpb, pool;
    std::deque<Picture> out;

    // the picture being decoded
    bool inPic = false, skippingPic = false;
    FramePtr cur;
    Sps sps;
    Pps pps;
    Layout layout;
    unsigned layoutSpsGen = 0, layoutPpsGen = 0;
    PicContext pic;
    std::vector<int> tileFirstTs;
    int nalType = 0;
    bool picOutput = true;
    std::vector<Frame*> stBefore, stAfter, ltCurr;
    std::vector<bool> ltCurrIsLt;
    SliceHeader indep;   // the last independent slice segment's header
    bool haveIndep = false;
    SliceCtx slctx;
    bool sliceRefsOk = false;
    std::vector<std::uint8_t> dsContexts, wppContexts;
    bool haveDs = false;

    // ------------------------------------------------------------ Annex B --
    void decode(const std::uint8_t* p, std::size_t n, long long pts) {
        if (pts >= 0) ptsMarks.push_back(std::make_pair(consumed + stream.size(), pts));
        stream.insert(stream.end(), p, p + n);
        std::size_t start = findStart(0, true);
        while (start != std::string::npos) {
            const std::size_t next = findStart(std::max(start + 3, scanFrom), false);
            if (next == std::string::npos) {
                scanFrom = stream.size() > 3 ? stream.size() - 3 : 0;
                if (scanFrom < start + 3) scanFrom = start + 3;
                break;
            }
            std::size_t end = next;
            while (end > start + 3 && stream[end - 1] == 0) --end;
            nal(start + 3, end);
            start = next;
            scanFrom = 0;
        }
        std::size_t keep;
        if (start == std::string::npos) keep = stream.size() > 3 ? stream.size() - 3 : 0;
        else keep = start;
        stream.erase(stream.begin(), stream.begin() + static_cast<std::ptrdiff_t>(keep));
        consumed += keep;
        scanFrom = scanFrom > keep ? scanFrom - keep : 0;
        if (stream.size() > (16u << 20)) {  // no start code in 16 MB: garbage
            consumed += stream.size();
            stream.clear();
            scanFrom = 0;
        }
    }

    std::size_t findStart(std::size_t from, bool first) const {
        (void)first;
        for (std::size_t i = from; i + 2 < stream.size(); ++i)
            if (stream[i + 2] <= 1 && stream[i] == 0 && stream[i + 1] == 0 && stream[i + 2] == 1) return i;
        return std::string::npos;
    }

    void flush() {
        const std::size_t start = findStart(0, true);
        if (start != std::string::npos) {
            std::size_t end = stream.size();
            while (end > start + 3 && stream[end - 1] == 0) --end;
            nal(start + 3, end);
        }
        consumed += stream.size();
        stream.clear();
        scanFrom = 0;
        finishPicture();
        while (bump()) {
        }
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

    void unescape(std::size_t from, std::size_t to) {
        rbsp.clear();
        epN.clear();
        rbsp.reserve(to - from);
        int zeros = 0;
        for (std::size_t i = from; i < to; ++i) {
            const std::uint8_t c = stream[i];
            if (zeros >= 2 && c == 3) {
                epN.push_back(i - from);
                zeros = 0;
                continue;
            }
            rbsp.push_back(c);
            zeros = c == 0 ? zeros + 1 : 0;
        }
    }
    // NAL byte index -> RBSP byte index, and back.
    std::size_t rbspPos(std::size_t n) const {
        std::size_t k = 0;
        while (k < epN.size() && epN[k] < n) ++k;
        return n - k;
    }
    std::size_t nalPos(std::size_t r) const {
        std::size_t k = 0;
        while (k < epN.size() && epN[k] - k <= r) ++k;
        return r + k;
    }

    void refuse(const char* why) {
        ++stats.refusedSlices;
        refusal = why;
    }

    // ----------------------------------------------------------------- NAL --
    void nal(std::size_t from, std::size_t to) {
        if (to < from + 2) return;
        ++stats.nals;
        const std::uint8_t h0 = stream[from], h1 = stream[from + 1];
        if (h0 & 0x80) return;
        const int type = (h0 >> 1) & 63;
        const int layer = ((h0 & 1) << 5) | (h1 >> 3);
        const int tid = (h1 & 7) - 1;
        if (tid < 0 || layer != 0) return;
        if (inPic && ((type >= VPS_NUT && type <= AUD_NUT) || type == SEI_PREFIX || (type >= 41 && type <= 44) || (type >= 48 && type <= 55)))
            finishPicture();
        if (type == EOS_NUT || type == EOB_NUT) {
            finishPicture();
            afterEos = true;
            return;
        }
        if (type == SPS_NUT || type == PPS_NUT) {
            unescape(from, to);
            Bits b(rbsp.data(), rbsp.size());
            b.pos = 16;
            if (type == SPS_NUT) parseSps(b);
            else parsePps(b);
            return;
        }
        if (type > CRA_NUT || (type >= 10 && type <= 15)) return;
        unescape(from, to);
        slice(type, tid, from);
    }

    // ----------------------------------------------------------------- SPS --
    void parseSps(Bits& b) {
        Sps s;
        b.u(4);
        s.maxSubLayers = static_cast<int>(b.u(3)) + 1;
        if (s.maxSubLayers > 7) return;
        b.u1();
        skipProfileTierLevel(b, s.maxSubLayers - 1, s);
        const unsigned id = b.ue();
        if (id >= 16) return;
        s.id = static_cast<int>(id);
        s.chromaFormat = static_cast<int>(b.ue());
        if (s.chromaFormat == 3) b.u1();
        s.width = static_cast<int>(b.ue());
        s.height = static_cast<int>(b.ue());
        if (b.u1()) {
            const int sub = s.chromaFormat == 1 || s.chromaFormat == 2 ? 2 : 1;
            const int subH = s.chromaFormat == 1 ? 2 : 1;
            s.confLeft = static_cast<int>(std::min(b.ue(), 4096u)) * sub;
            s.confRight = static_cast<int>(std::min(b.ue(), 4096u)) * sub;
            s.confTop = static_cast<int>(std::min(b.ue(), 4096u)) * subH;
            s.confBottom = static_cast<int>(std::min(b.ue(), 4096u)) * subH;
        }
        s.bitDepth = static_cast<int>(b.ue()) + 8;
        s.bitDepthC = static_cast<int>(b.ue()) + 8;
        s.log2MaxPocLsb = static_cast<int>(b.ue()) + 4;
        if (s.log2MaxPocLsb > 16) return;
        const bool subOrdering = b.u1();
        for (int i = subOrdering ? 0 : s.maxSubLayers - 1; i < s.maxSubLayers; ++i) {
            s.maxDecPicBuffering = static_cast<int>(std::min(b.ue(), 15u)) + 1;
            s.maxNumReorder = static_cast<int>(std::min(b.ue(), 15u));
            s.maxLatencyIncrease = static_cast<int>(std::min(b.ue(), 1000000u));
        }
        s.log2MinCb = static_cast<int>(b.ue()) + 3;
        s.log2Ctb = s.log2MinCb + static_cast<int>(std::min(b.ue(), 8u));
        s.log2MinTb = static_cast<int>(b.ue()) + 2;
        s.log2MaxTb = s.log2MinTb + static_cast<int>(std::min(b.ue(), 8u));
        s.maxTrDepthInter = static_cast<int>(std::min(b.ue(), 8u));
        s.maxTrDepthIntra = static_cast<int>(std::min(b.ue(), 8u));
        s.scalingListEnabled = b.u1();
        if (s.scalingListEnabled) {
            RawLists r;
            r.setDefault();
            s.spsScalingListPresent = b.u1();
            if (s.spsScalingListPresent && !parseScalingListData(b, r)) return;
            scalingFactors(r, s.scaling);
        }
        s.amp = b.u1();
        s.sao = b.u1();
        s.pcm = b.u1();
        if (s.pcm) {
            s.pcmBitDepth = static_cast<int>(b.u(4)) + 1;
            s.pcmBitDepthC = static_cast<int>(b.u(4)) + 1;
            s.log2MinPcm = static_cast<int>(b.ue()) + 3;
            s.log2MaxPcm = s.log2MinPcm + static_cast<int>(std::min(b.ue(), 8u));
            s.pcmLoopFilterDisabled = b.u1();
        }
        const unsigned nRps = b.ue();
        if (nRps > 64) return;
        s.rps.resize(nRps);
        for (unsigned i = 0; i < nRps; ++i)
            if (!parseStRps(b, static_cast<int>(i), static_cast<int>(nRps), s.rps, s.rps[i])) return;
        s.longTermRefsPresent = b.u1();
        if (s.longTermRefsPresent) {
            const unsigned n = b.ue();
            if (n > 32) return;
            s.numLtSps = static_cast<int>(n);
            for (int i = 0; i < s.numLtSps; ++i) {
                s.ltPocLsbSps[i] = static_cast<int>(b.u(s.log2MaxPocLsb));
                s.ltUsedSps[i] = b.u1();
            }
        }
        s.temporalMvp = b.u1();
        s.strongIntraSmoothing = b.u1();
        if (b.u1()) {  // VUI: as far as the colour description
            if (b.u1()) {
                if (b.u(8) == 255) b.u(32);
            }
            if (b.u1()) b.u1();
            if (b.u1()) {
                b.u(3);
                s.fullRange = b.u1();
                if (b.u1()) {
                    b.u(8);
                    b.u(8);
                    s.matrixCoeffs = static_cast<int>(b.u(8));
                }
            }
        }
        if (b.over) return;
        // what this decoder does
        if (s.chromaFormat != 1 || s.bitDepth > 10 || s.bitDepthC != s.bitDepth || s.width <= 0 || s.height <= 0 ||
            s.width > 8192 || s.height > 4352 || s.log2Ctb < 4 || s.log2Ctb > 6 || s.log2MinCb > s.log2Ctb ||
            s.log2MinTb >= s.log2MinCb || s.log2MaxTb > std::min(s.log2Ctb, 5) || (s.width & ((1 << s.log2MinCb) - 1)) ||
            (s.height & ((1 << s.log2MinCb) - 1)) || (s.pcm && (s.pcmBitDepth > s.bitDepth || s.pcmBitDepthC > s.bitDepthC ||
                                                               s.log2MaxPcm > std::min(s.log2Ctb, 5)))) {
            refusal = "the stream's sequence parameters are outside HEVC Main / Main 10 4:2:0";
            return;
        }
        if (s.confLeft + s.confRight >= s.width || s.confTop + s.confBottom >= s.height) s.confLeft = s.confRight = s.confTop = s.confBottom = 0;
        s.ctbSize = 1 << s.log2Ctb;
        s.picWCtb = (s.width + s.ctbSize - 1) >> s.log2Ctb;
        s.picHCtb = (s.height + s.ctbSize - 1) >> s.log2Ctb;
        s.picSizeCtb = s.picWCtb * s.picHCtb;
        s.minTbW = s.picWCtb << (s.log2Ctb - s.log2MinTb);
        s.minTbH = s.picHCtb << (s.log2Ctb - s.log2MinTb);
        s.valid = true;
        spss[id] = s;
        spsGen[id] = ++psGeneration;
    }

    // ----------------------------------------------------------------- PPS --
    void parsePps(Bits& b) {
        Pps p;
        const unsigned id = b.ue(), spsId = b.ue();
        if (id >= 64 || spsId >= 16) return;
        p.id = static_cast<int>(id);
        p.spsId = static_cast<int>(spsId);
        p.dependentSliceSegments = b.u1();
        p.outputFlagPresent = b.u1();
        p.numExtraSliceHeaderBits = static_cast<int>(b.u(3));
        p.signDataHiding = b.u1();
        p.cabacInitPresent = b.u1();
        p.numRefIdxL0Default = static_cast<int>(std::min(b.ue(), 15u)) + 1;
        p.numRefIdxL1Default = static_cast<int>(std::min(b.ue(), 15u)) + 1;
        p.initQp = 26 + clip3(-100, 100, b.se());
        p.constrainedIntraPred = b.u1();
        p.transformSkip = b.u1();
        p.cuQpDeltaEnabled = b.u1();
        if (p.cuQpDeltaEnabled) p.diffCuQpDeltaDepth = static_cast<int>(std::min(b.ue(), 3u));
        p.cbQpOffset = clip3(-12, 12, b.se());
        p.crQpOffset = clip3(-12, 12, b.se());
        p.sliceChromaQpOffsetsPresent = b.u1();
        p.weightedPred = b.u1();
        p.weightedBipred = b.u1();
        p.transquantBypass = b.u1();
        p.tiles = b.u1();
        p.entropySync = b.u1();
        if (p.tiles) {
            p.numTileCols = static_cast<int>(std::min(b.ue(), 63u)) + 1;
            p.numTileRows = static_cast<int>(std::min(b.ue(), 63u)) + 1;
            p.uniformSpacing = b.u1();
            if (!p.uniformSpacing) {
                for (int i = 0; i < p.numTileCols - 1; ++i) p.colWidthMinus1.push_back(static_cast<int>(std::min(b.ue(), 1023u)));
                for (int i = 0; i < p.numTileRows - 1; ++i) p.rowHeightMinus1.push_back(static_cast<int>(std::min(b.ue(), 1023u)));
            }
            p.loopFilterAcrossTiles = b.u1();
        }
        p.loopFilterAcrossSlices = b.u1();
        p.deblockingControlPresent = b.u1();
        if (p.deblockingControlPresent) {
            p.deblockingOverrideEnabled = b.u1();
            p.ppsDeblockingDisabled = b.u1();
            if (!p.ppsDeblockingDisabled) {
                p.betaOffsetDiv2 = clip3(-6, 6, b.se());
                p.tcOffsetDiv2 = clip3(-6, 6, b.se());
            }
        }
        p.ppsScalingListPresent = b.u1();
        if (p.ppsScalingListPresent) {
            RawLists r;
            if (!parseScalingListData(b, r)) return;
            scalingFactors(r, p.scaling);
        }
        p.listsModificationPresent = b.u1();
        p.log2ParMrgLevel = static_cast<int>(std::min(b.ue(), 4u)) + 2;
        p.sliceHeaderExtensionPresent = b.u1();
        if (b.over) return;
        p.valid = true;
        ppss[id] = p;
        ppsGen[id] = ++psGeneration;
    }

    // -------------------------------------------------------------- layout --
    bool buildLayout() {
        const Sps& s = sps;
        const Pps& p = pps;
        Layout& L = layout;
        const int W = s.picWCtb, H = s.picHCtb;
        const int nc = p.tiles ? p.numTileCols : 1, nr = p.tiles ? p.numTileRows : 1;
        if (nc > W || nr > H) return false;
        std::vector<int> cw(static_cast<std::size_t>(nc)), rh(static_cast<std::size_t>(nr));
        if (!p.tiles || p.uniformSpacing) {
            for (int i = 0; i < nc; ++i) cw[static_cast<std::size_t>(i)] = ((i + 1) * W) / nc - (i * W) / nc;
            for (int j = 0; j < nr; ++j) rh[static_cast<std::size_t>(j)] = ((j + 1) * H) / nr - (j * H) / nr;
        } else {
            int sum = 0;
            for (int i = 0; i < nc - 1; ++i) sum += cw[static_cast<std::size_t>(i)] = p.colWidthMinus1[static_cast<std::size_t>(i)] + 1;
            if (sum >= W) return false;
            cw[static_cast<std::size_t>(nc - 1)] = W - sum;
            sum = 0;
            for (int j = 0; j < nr - 1; ++j) sum += rh[static_cast<std::size_t>(j)] = p.rowHeightMinus1[static_cast<std::size_t>(j)] + 1;
            if (sum >= H) return false;
            rh[static_cast<std::size_t>(nr - 1)] = H - sum;
        }
        L.colBd.assign(static_cast<std::size_t>(nc + 1), 0);
        L.rowBd.assign(static_cast<std::size_t>(nr + 1), 0);
        for (int i = 0; i < nc; ++i) L.colBd[static_cast<std::size_t>(i + 1)] = L.colBd[static_cast<std::size_t>(i)] + cw[static_cast<std::size_t>(i)];
        for (int j = 0; j < nr; ++j) L.rowBd[static_cast<std::size_t>(j + 1)] = L.rowBd[static_cast<std::size_t>(j)] + rh[static_cast<std::size_t>(j)];
        const int n = W * H;
        L.rsToTs.assign(static_cast<std::size_t>(n), 0);
        L.tsToRs.assign(static_cast<std::size_t>(n), 0);
        L.tileId.assign(static_cast<std::size_t>(n), 0);
        L.ctbTileCol.assign(static_cast<std::size_t>(n), 0);
        L.ctbTileRow.assign(static_cast<std::size_t>(n), 0);
        for (int rs = 0; rs < n; ++rs) {
            const int tbX = rs % W, tbY = rs / W;
            int tx = 0, ty = 0;
            for (int i = 0; i < nc; ++i)
                if (tbX >= L.colBd[static_cast<std::size_t>(i)]) tx = i;
            for (int j = 0; j < nr; ++j)
                if (tbY >= L.rowBd[static_cast<std::size_t>(j)]) ty = j;
            int v = 0;
            for (int i = 0; i < tx; ++i) v += rh[static_cast<std::size_t>(ty)] * cw[static_cast<std::size_t>(i)];
            for (int j = 0; j < ty; ++j) v += W * rh[static_cast<std::size_t>(j)];
            v += (tbY - L.rowBd[static_cast<std::size_t>(ty)]) * cw[static_cast<std::size_t>(tx)] + tbX - L.colBd[static_cast<std::size_t>(tx)];
            L.rsToTs[static_cast<std::size_t>(rs)] = v;
            L.tsToRs[static_cast<std::size_t>(v)] = rs;
            L.ctbTileCol[static_cast<std::size_t>(rs)] = tx;
            L.ctbTileRow[static_cast<std::size_t>(rs)] = ty;
        }
        int t = 0;
        tileFirstTs.assign(static_cast<std::size_t>(nc * nr + 1), n);
        for (int j = 0; j < nr; ++j)
            for (int i = 0; i < nc; ++i, ++t)
                for (int y = L.rowBd[static_cast<std::size_t>(j)]; y < L.rowBd[static_cast<std::size_t>(j + 1)]; ++y)
                    for (int x = L.colBd[static_cast<std::size_t>(i)]; x < L.colBd[static_cast<std::size_t>(i + 1)]; ++x) {
                        const int ts = L.rsToTs[static_cast<std::size_t>(y * W + x)];
                        L.tileId[static_cast<std::size_t>(ts)] = t;
                        tileFirstTs[static_cast<std::size_t>(t)] = std::min(tileFirstTs[static_cast<std::size_t>(t)], ts);
                    }
        const int sh = s.log2Ctb - s.log2MinTb;
        L.minTbAddrZs.assign(static_cast<std::size_t>(s.minTbW * s.minTbH), 0);
        for (int y = 0; y < s.minTbH; ++y)
            for (int x = 0; x < s.minTbW; ++x) {
                const int rs = W * (y >> sh) + (x >> sh);
                int v = L.rsToTs[static_cast<std::size_t>(rs)] << (sh * 2);
                for (int i = 0; i < sh; ++i) {
                    const int m = 1 << i;
                    v += (m & x ? m * m : 0) + (m & y ? 2 * m * m : 0);
                }
                L.minTbAddrZs[static_cast<std::size_t>(y * s.minTbW + x)] = v;
            }
        return true;
    }

    // -------------------------------------------------------- slice header --
    bool parseSliceHeader(Bits& b, int type, SliceHeader& h, const Sps*& sp, const Pps*& pp) {
        h.firstSliceInPic = b.u1();
        if (type >= BLA_W_LP && type <= 23) h.noOutputOfPriorPics = b.u1();
        const unsigned ppsId = b.ue();
        if (ppsId >= 64 || !ppss[ppsId].valid) {
            refuse("a slice names a picture parameter set the stream has not sent");
            return false;
        }
        const Pps& P = h.firstSliceInPic ? ppss[ppsId] : pps;
        if (!h.firstSliceInPic && static_cast<int>(ppsId) != pps.id) {
            refuse("slices of one picture name different parameter sets");
            return false;
        }
        if (!spss[static_cast<std::size_t>(P.spsId)].valid) {
            refuse(refusal.empty() ? "a slice's sequence parameter set is missing or not supported" : refusal.c_str());
            return false;
        }
        const Sps& S = h.firstSliceInPic ? spss[static_cast<std::size_t>(P.spsId)] : sps;
        sp = &S;
        pp = &P;
        h.ppsId = static_cast<int>(ppsId);
        h.dependent = false;
        h.segmentAddress = 0;
        if (!h.firstSliceInPic) {
            if (P.dependentSliceSegments) h.dependent = b.u1();
            h.segmentAddress = static_cast<int>(b.u(ceilLog2i(S.picSizeCtb)));
            if (h.segmentAddress >= S.picSizeCtb) {
                refuse("a slice segment address is past the picture");
                return false;
            }
        }
        if (h.dependent) {
            if (!haveIndep) {
                refuse("a dependent slice segment without its slice");
                return false;
            }
            const int seg = h.segmentAddress;
            const bool first = h.firstSliceInPic;
            h = indep;
            h.dependent = true;
            h.firstSliceInPic = first;
            h.segmentAddress = seg;
        } else {
            h.sliceAddrRs = h.segmentAddress;
            for (int i = 0; i < P.numExtraSliceHeaderBits; ++i) b.u1();
            const unsigned st = b.ue();
            if (st > 2) {
                refuse("a slice type that does not exist");
                return false;
            }
            h.type = static_cast<int>(st);
            h.picOutput = P.outputFlagPresent ? b.u1() != 0 : true;
            h.pocLsb = 0;
            h.rps = ShortTermRps();
            h.numLtSps = h.numLtPics = 0;
            h.temporalMvp = false;
            if (!isIdr(type)) {
                h.pocLsb = static_cast<int>(b.u(S.log2MaxPocLsb));
                h.shortTermRpsSpsFlag = b.u1();
                if (!h.shortTermRpsSpsFlag) {
                    if (!parseStRps(b, static_cast<int>(S.rps.size()), static_cast<int>(S.rps.size()), S.rps, h.rps)) {
                        refuse("a broken reference picture set");
                        return false;
                    }
                } else {
                    if (S.rps.empty()) {
                        refuse("a slice uses a reference picture set the SPS does not have");
                        return false;
                    }
                    h.shortTermRpsIdx = S.rps.size() > 1 ? static_cast<int>(b.u(ceilLog2i(static_cast<int>(S.rps.size())))) : 0;
                    if (h.shortTermRpsIdx >= static_cast<int>(S.rps.size())) {
                        refuse("a reference picture set index past the SPS's");
                        return false;
                    }
                    h.rps = S.rps[static_cast<std::size_t>(h.shortTermRpsIdx)];
                }
                if (S.longTermRefsPresent) {
                    if (S.numLtSps > 0) h.numLtSps = static_cast<int>(std::min(b.ue(), 33u));
                    h.numLtPics = static_cast<int>(std::min(b.ue(), 33u));
                    if (h.numLtSps + h.numLtPics > 32) {
                        refuse("too many long-term references");
                        return false;
                    }
                    for (int i = 0; i < h.numLtSps + h.numLtPics; ++i) {
                        if (i < h.numLtSps) {
                            const int idx = S.numLtSps > 1 ? static_cast<int>(b.u(ceilLog2i(S.numLtSps))) : 0;
                            if (idx >= S.numLtSps) {
                                refuse("a long-term reference index past the SPS's");
                                return false;
                            }
                            h.pocLsbLt[i] = S.ltPocLsbSps[idx];
                            h.usedByCurrPicLt[i] = S.ltUsedSps[idx];
                        } else {
                            h.pocLsbLt[i] = static_cast<int>(b.u(S.log2MaxPocLsb));
                            h.usedByCurrPicLt[i] = b.u1();
                        }
                        h.deltaPocMsbPresent[i] = b.u1();
                        h.deltaPocMsbCycleLt[i] = h.deltaPocMsbPresent[i] ? static_cast<int>(std::min(b.ue(), 1u << 24)) : 0;
                        if (i != 0 && i != h.numLtSps) h.deltaPocMsbCycleLt[i] += h.deltaPocMsbCycleLt[i - 1];
                    }
                }
                if (S.temporalMvp) h.temporalMvp = b.u1();
            }
            h.saoLuma = h.saoChroma = false;
            if (S.sao) {
                h.saoLuma = b.u1();
                h.saoChroma = b.u1();
            }
            h.numRefIdx[0] = h.numRefIdx[1] = 0;
            h.refListModification[0] = h.refListModification[1] = false;
            h.mvdL1Zero = h.cabacInit = false;
            h.collocatedFromL0 = true;
            h.collocatedRefIdx = 0;
            h.hasWeights = false;
            h.maxNumMergeCand = 5;
            if (h.type != SliceI) {
                h.numRefIdx[0] = P.numRefIdxL0Default;
                h.numRefIdx[1] = h.type == SliceB ? P.numRefIdxL1Default : 0;
                if (b.u1()) {
                    h.numRefIdx[0] = static_cast<int>(std::min(b.ue(), 14u)) + 1;
                    if (h.type == SliceB) h.numRefIdx[1] = static_cast<int>(std::min(b.ue(), 14u)) + 1;
                }
                const int total = numPicTotalCurr(h);
                if (P.listsModificationPresent && total > 1) {
                    const int bits = ceilLog2i(total);
                    for (int X = 0; X < (h.type == SliceB ? 2 : 1); ++X) {
                        h.refListModification[X] = b.u1();
                        if (h.refListModification[X])
                            for (int i = 0; i < h.numRefIdx[X]; ++i) h.listEntry[X][i] = static_cast<int>(b.u(bits));
                    }
                }
                if (h.type == SliceB) h.mvdL1Zero = b.u1();
                if (P.cabacInitPresent) h.cabacInit = b.u1();
                if (h.temporalMvp) {
                    if (h.type == SliceB) h.collocatedFromL0 = b.u1();
                    if ((h.collocatedFromL0 && h.numRefIdx[0] > 1) || (!h.collocatedFromL0 && h.numRefIdx[1] > 1)) {
                        h.collocatedRefIdx = static_cast<int>(std::min(b.ue(), 15u));
                        if (h.collocatedRefIdx >= h.numRefIdx[h.collocatedFromL0 ? 0 : 1]) {
                            refuse("the collocated picture index is past its list");
                            return false;
                        }
                    }
                }
                if ((P.weightedPred && h.type == SliceP) || (P.weightedBipred && h.type == SliceB)) {
                    if (!predWeightTable(b, h, S)) {
                        refuse("a broken weighted prediction table");
                        return false;
                    }
                }
                const unsigned five = b.ue();
                if (five > 4) {
                    refuse("a merge candidate count out of range");
                    return false;
                }
                h.maxNumMergeCand = 5 - static_cast<int>(five);
            }
            h.qpDelta = b.se();
            h.cbQpOffset = h.crQpOffset = 0;
            if (P.sliceChromaQpOffsetsPresent) {
                h.cbQpOffset = clip3(-12, 12, b.se());
                h.crQpOffset = clip3(-12, 12, b.se());
            }
            bool override = false;
            if (P.deblockingOverrideEnabled) override = b.u1();
            h.deblockingDisabled = P.ppsDeblockingDisabled;
            h.betaOffsetDiv2 = P.betaOffsetDiv2;
            h.tcOffsetDiv2 = P.tcOffsetDiv2;
            if (override) {
                h.deblockingDisabled = b.u1();
                if (!h.deblockingDisabled) {
                    h.betaOffsetDiv2 = clip3(-6, 6, b.se());
                    h.tcOffsetDiv2 = clip3(-6, 6, b.se());
                }
            }
            h.loopFilterAcrossSlices = P.loopFilterAcrossSlices;
            if (P.loopFilterAcrossSlices && (h.saoLuma || h.saoChroma || !h.deblockingDisabled)) h.loopFilterAcrossSlices = b.u1();
            const int off = 6 * (S.bitDepth - 8);
            h.sliceQpY = P.initQp + h.qpDelta;
            if (h.sliceQpY < -off || h.sliceQpY > 51) {
                refuse("a slice QP out of range");
                return false;
            }
        }
        h.entryPoints.clear();
        if (P.tiles || P.entropySync) {
            const unsigned n = b.ue();
            if (n > static_cast<unsigned>(S.picSizeCtb)) {
                refuse("too many entry points");
                return false;
            }
            if (n) {
                const unsigned len = b.ue() + 1;
                if (len > 32) {
                    refuse("entry point offsets wider than 32 bits");
                    return false;
                }
                h.entryPoints.resize(n);
                for (unsigned i = 0; i < n; ++i) h.entryPoints[i] = b.u(static_cast<int>(len)) + 1;
            }
        }
        if (P.sliceHeaderExtensionPresent) {
            const unsigned len = b.ue();
            if (len > 256) {
                refuse("a slice header extension too long");
                return false;
            }
            for (unsigned i = 0; i < len; ++i) b.u(8);
        }
        // byte_alignment(): a 1, then zeros
        if (!b.u1()) {
            refuse("a slice header that does not end where it should");
            return false;
        }
        while (!b.byteAligned()) b.u1();
        if (b.over) {
            refuse("a slice header cut short");
            return false;
        }
        h.dataOffset = b.pos >> 3;
        return true;
    }

    static int numPicTotalCurr(const SliceHeader& h) {
        int n = 0;
        for (int i = 0; i < h.rps.numDelta(); ++i) n += h.rps.used[i] ? 1 : 0;
        for (int i = 0; i < h.numLtSps + h.numLtPics; ++i) n += h.usedByCurrPicLt[i] ? 1 : 0;
        return n;
    }

    bool predWeightTable(Bits& b, SliceHeader& h, const Sps& S) {
        PredWeight& w = h.pw;
        const unsigned ld = b.ue();
        if (ld > 7) return false;
        w.lumaLog2Denom = static_cast<int>(ld);
        const int cd = static_cast<int>(ld) + b.se();
        if (cd < 0 || cd > 7) return false;
        w.chromaLog2Denom = cd;
        for (int X = 0; X < (h.type == SliceB ? 2 : 1); ++X) {
            bool lf[16], cf[16];
            for (int i = 0; i < h.numRefIdx[X]; ++i) lf[i] = b.u1();
            for (int i = 0; i < h.numRefIdx[X]; ++i) cf[i] = b.u1();
            for (int i = 0; i < h.numRefIdx[X]; ++i) {
                w.lw[X][i] = 1 << w.lumaLog2Denom;
                w.lo[X][i] = 0;
                if (lf[i]) {
                    const int dw = b.se();
                    if (dw < -128 || dw > 127) return false;
                    w.lw[X][i] += dw;
                    const int o = b.se();
                    if (o < -128 || o > 127) return false;
                    w.lo[X][i] = o * (1 << (S.bitDepth - 8));
                }
                for (int j = 0; j < 2; ++j) {
                    w.cw[X][i][j] = 1 << w.chromaLog2Denom;
                    w.co[X][i][j] = 0;
                }
                if (cf[i])
                    for (int j = 0; j < 2; ++j) {
                        const int dw = b.se();
                        if (dw < -128 || dw > 127) return false;
                        w.cw[X][i][j] += dw;
                        const int dOff = b.se();
                        if (dOff < -512 || dOff > 511) return false;
                        const int o = clip3(-128, 127, (128 + dOff - ((128 * w.cw[X][i][j]) >> w.chromaLog2Denom)));
                        w.co[X][i][j] = o * (1 << (S.bitDepthC - 8));
                    }
            }
        }
        h.hasWeights = true;
        return !b.over;
    }

    // --------------------------------------------------------------- slice --
    void slice(int type, int tid, std::size_t nalOffset) {
        ++stats.slices;
        Bits b(rbsp.data(), rbsp.size());
        b.pos = 16;
        // first_slice_segment_in_pic_flag decides whether a picture ends here
        if (rbsp.size() < 3) return;
        const bool first = (rbsp[2] & 0x80) != 0;
        if (first) {
            finishPicture();
            skippingPic = false;
            // pictures not decoded
            if (waitIrap && !isIrap(type)) {
                skippingPic = true;
                ++stats.skippedPictures;
                return;
            }
            if (isRasl(type) && skipRasl && !isIrap(type)) {
                skippingPic = true;
                ++stats.skippedPictures;
                return;
            }
            // A sub-layer non-reference picture is still a reference for the higher
            // temporal sub-layers: only one in the highest sub-layer is never used.
            if (skipNonRef && isSubLayerNonRef(type) && sps.valid && tid >= sps.maxSubLayers - 1) {
                skippingPic = true;
                ++stats.skippedPictures;
                return;
            }
        } else if (skippingPic || !inPic) {
            return;
        }
        SliceHeader h;
        const Sps* S = 0;
        const Pps* P = 0;
        if (!parseSliceHeader(b, type, h, S, P)) {
            if (first) skippingPic = true;
            return;
        }
        if (first) {
            if (!startPicture(type, tid, h, *S, *P, nalOffset)) {
                skippingPic = true;
                return;
            }
        }
        if (!h.dependent) {
            indep = h;
            haveIndep = true;
            if (!buildRefLists(h)) {
                ++stats.errorSlices;
                return;
            }
        }
        decodeSliceData(h);
    }

    // ------------------------------------------------------- picture start --
    bool startPicture(int type, int tid, const SliceHeader& h, const Sps& S, const Pps& P, std::size_t nalOffset) {
        const bool spsChanged = &S != &sps && (S.width != sps.width || S.height != sps.height || !sps.valid);
        sps = S;
        pps = P;
        const unsigned sg = spsGen[static_cast<std::size_t>(P.spsId)], pg = ppsGen[static_cast<std::size_t>(P.id)];
        if (sg != layoutSpsGen || pg != layoutPpsGen) {
            if (!buildLayout()) {
                refuse("a tile layout that does not fit the picture");
                layoutSpsGen = layoutPpsGen = 0;
                return false;
            }
            layoutSpsGen = sg;
            layoutPpsGen = pg;
        }
        nalType = type;
        const bool irap = isIrap(type);
        const bool noRaslOutput = irap && (isIdr(type) || isBla(type) || afterEos || waitIrap);
        if (irap) {
            skipRasl = noRaslOutput;
            waitIrap = false;
        }
        afterEos = false;
        // POC (8.3.1)
        const int maxLsb = 1 << sps.log2MaxPocLsb;
        int msb;
        if (irap && noRaslOutput) {
            msb = 0;
        } else {
            const int prevLsb = prevTid0Poc & (maxLsb - 1), prevMsb = prevTid0Poc - prevLsb;
            if (h.pocLsb < prevLsb && prevLsb - h.pocLsb >= maxLsb / 2) msb = prevMsb + maxLsb;
            else if (h.pocLsb > prevLsb && h.pocLsb - prevLsb > maxLsb / 2) msb = prevMsb - maxLsb;
            else msb = prevMsb;
        }
        const int poc = msb + h.pocLsb;
        if (tid == 0 && !isRasl(type) && !isRadl(type) && !isSubLayerNonRef(type)) prevTid0Poc = poc;
        // a new coded video sequence: what is left goes out, the references go
        if (irap && noRaslOutput) {
            while (bump()) {
            }
            dpb.clear();
            if (spsChanged) pool.clear();
        }
        // reference picture set (8.3.2)
        applyRps(h, poc, irap && noRaslOutput);
        // C.5.2.2: room in the picture buffer
        removeUnused();
        for (;;) {
            int waiting = 0;
            bool late = false;
            for (std::size_t i = 0; i < dpb.size(); ++i)
                if (dpb[i]->output) {
                    ++waiting;
                    if (sps.maxLatencyIncrease && dpb[i]->latency >= sps.maxNumReorder + sps.maxLatencyIncrease - 1) late = true;
                }
            if (!(waiting > sps.maxNumReorder || late || static_cast<int>(dpb.size()) >= sps.maxDecPicBuffering + 1)) break;
            if (!bump()) break;
            removeUnused();
        }
        // the new picture
        cur = newFrame();
        Frame& f = *cur;
        f.poc = poc;
        f.irap = irap;
        f.pts = ptsAt(consumed + nalOffset);
        f.decodeOrder = ++decodeOrder;
        f.cropLeft = sps.confLeft;
        f.cropRight = sps.confRight;
        f.cropTop = sps.confTop;
        f.cropBottom = sps.confBottom;
        f.matrixCoeffs = sps.matrixCoeffs;
        f.fullRange = sps.fullRange;
        picOutput = h.picOutput && !(isRasl(type) && skipRasl);
        pic.sps = &sps;
        pic.pps = &pps;
        pic.layout = &layout;
        pic.frame = cur.get();
        pic.poc = poc;
        pic.blkW = sps.width / 4;
        pic.blkH = sps.height / 4;
        Blk empty;
        std::memset(&empty, 0, sizeof empty);
        empty.slice = -1;
        empty.refIdx[0] = empty.refIdx[1] = -1;
        pic.blk.assign(static_cast<std::size_t>(pic.blkW * pic.blkH), empty);
        pic.sao.assign(static_cast<std::size_t>(sps.picSizeCtb), SaoParams());
        pic.ctbSlice.assign(static_cast<std::size_t>(sps.picSizeCtb), -1);
        pic.slices.clear();
        pic.anySao = pic.anyDeblock = false;
        haveIndep = false;
        haveDs = false;
        inPic = true;
        ++stats.pictures;
        return true;
    }

    FramePtr newFrame() {
        FramePtr f;
        for (std::size_t i = 0; i < pool.size(); ++i)
            if (pool[i].use_count() == 1 && pool[i]->w == sps.width && pool[i]->h == sps.height) {
                f = pool[i];
                pool.erase(pool.begin() + static_cast<std::ptrdiff_t>(i));
                break;
            }
        if (!f) f = std::make_shared<Frame>();
        f->alloc(sps.width, sps.height, sps.chromaFormat, sps.bitDepth, sps.bitDepthC);
        return f;
    }

    void removeUnused() {
        for (std::size_t i = 0; i < dpb.size();)
            if (!dpb[i]->isRef() && !dpb[i]->output) {
                if (pool.size() < 4) pool.push_back(dpb[i]);
                dpb.erase(dpb.begin() + static_cast<std::ptrdiff_t>(i));
            } else {
                ++i;
            }
    }

    void applyRps(const SliceHeader& h, int poc, bool newCvs) {
        stBefore.clear();
        stAfter.clear();
        ltCurr.clear();
        if (newCvs || isIdr(nalType)) {
            for (std::size_t i = 0; i < dpb.size(); ++i) dpb[i]->shortRef = dpb[i]->longRef = false;
            return;
        }
        const int maxLsb = 1 << sps.log2MaxPocLsb;
        std::vector<Frame*> keep;
        // long-term first
        std::vector<Frame*> ltFound;
        for (int i = 0; i < h.numLtSps + h.numLtPics; ++i) {
            int pocLt = h.pocLsbLt[i];
            const bool full = h.deltaPocMsbPresent[i];
            if (full) pocLt += poc - h.deltaPocMsbCycleLt[i] * maxLsb - (poc & (maxLsb - 1));
            Frame* found = 0;
            for (std::size_t k = 0; k < dpb.size() && !found; ++k) {
                Frame* f = dpb[k].get();
                if (!f->isRef()) continue;
                if (full ? f->poc == pocLt : (f->poc & (maxLsb - 1)) == pocLt) found = f;
            }
            if (!found && h.usedByCurrPicLt[i]) found = missingRef(pocLt, true);
            if (found) {
                ltFound.push_back(found);
                if (h.usedByCurrPicLt[i]) ltCurr.push_back(found);
            }
        }
        for (int i = 0; i < h.rps.numDelta(); ++i) {
            const int p = poc + h.rps.deltaPoc[i];
            Frame* found = 0;
            for (std::size_t k = 0; k < dpb.size() && !found; ++k) {
                Frame* f = dpb[k].get();
                if (f->shortRef && f->poc == p && std::find(ltFound.begin(), ltFound.end(), f) == ltFound.end()) found = f;
            }
            if (!found && h.rps.used[i]) found = missingRef(p, false);
            if (!found) continue;
            keep.push_back(found);
            if (h.rps.used[i]) (i < h.rps.numNegative ? stBefore : stAfter).push_back(found);
        }
        for (std::size_t k = 0; k < dpb.size(); ++k) {
            Frame* f = dpb[k].get();
            if (std::find(ltFound.begin(), ltFound.end(), f) != ltFound.end()) {
                f->longRef = true;
                f->shortRef = false;
            } else if (std::find(keep.begin(), keep.end(), f) == keep.end()) {
                f->shortRef = f->longRef = false;
            }
        }
    }

    // 8.3.3: a reference that is not there (lost, or before where we
    // started) is made up as a grey picture.
    Frame* missingRef(int poc, bool longTerm) {
        FramePtr f = newFrame();
        std::fill(f->bufY.begin(), f->bufY.end(), static_cast<Pel>(1 << (sps.bitDepth - 1)));
        std::fill(f->bufU.begin(), f->bufU.end(), static_cast<Pel>(1 << (sps.bitDepthC - 1)));
        std::fill(f->bufV.begin(), f->bufV.end(), static_cast<Pel>(1 << (sps.bitDepthC - 1)));
        f->poc = poc;
        f->missing = true;
        f->shortRef = !longTerm;
        f->longRef = longTerm;
        f->output = false;
        dpb.push_back(f);
        return f.get();
    }

    bool buildRefLists(const SliceHeader& h) {
        slctx.sh = h;
        for (int X = 0; X < 2; ++X)
            for (int i = 0; i < 16; ++i) slctx.refs[X][i] = RefPic();
        slctx.noBackwardPred = true;
        sliceRefsOk = true;
        if (h.type == SliceI) return true;
        const int total = static_cast<int>(stBefore.size() + stAfter.size() + ltCurr.size());
        if (total == 0) {
            refuse("a P / B slice with no reference pictures");
            sliceRefsOk = false;
            return false;
        }
        for (int X = 0; X < (h.type == SliceB ? 2 : 1); ++X) {
            std::vector<RefPic> temp;
            const int n = std::max(h.numRefIdx[X], total);
            while (static_cast<int>(temp.size()) < n) {
                const std::vector<Frame*>& a = X == 0 ? stBefore : stAfter;
                const std::vector<Frame*>& c = X == 0 ? stAfter : stBefore;
                for (std::size_t i = 0; i < a.size() && static_cast<int>(temp.size()) < n; ++i) temp.push_back(rp(a[i], false));
                for (std::size_t i = 0; i < c.size() && static_cast<int>(temp.size()) < n; ++i) temp.push_back(rp(c[i], false));
                for (std::size_t i = 0; i < ltCurr.size() && static_cast<int>(temp.size()) < n; ++i) temp.push_back(rp(ltCurr[i], true));
            }
            for (int i = 0; i < h.numRefIdx[X]; ++i) {
                const int e = h.refListModification[X] ? h.listEntry[X][i] : i;
                if (e < 0 || e >= static_cast<int>(temp.size())) {
                    refuse("a reference list entry past the list");
                    sliceRefsOk = false;
                    return false;
                }
                slctx.refs[X][i] = temp[static_cast<std::size_t>(e)];
                if (slctx.refs[X][i].poc > pic.poc) slctx.noBackwardPred = false;
            }
        }
        return true;
    }
    static RefPic rp(Frame* f, bool lt) {
        RefPic r;
        r.f = f;
        r.poc = f->poc;
        r.longTerm = lt;
        return r;
    }

    // --------------------------------------------------------- slice data --
    bool trAvailable(int rs, const SliceHeader& h) const {
        const int W = sps.picWCtb;
        if (rs < W) return false;
        const int tr = rs - W + 1;
        const int tc = layout.ctbTileCol[static_cast<std::size_t>(rs)];
        if ((rs % W) + 1 >= layout.colBd[static_cast<std::size_t>(tc + 1)]) return false;
        if (layout.tileId[static_cast<std::size_t>(layout.rsToTs[static_cast<std::size_t>(tr)])] !=
            layout.tileId[static_cast<std::size_t>(layout.rsToTs[static_cast<std::size_t>(rs)])])
            return false;
        const int s = pic.ctbSlice[static_cast<std::size_t>(tr)];
        return s >= 0 && pic.slices[static_cast<std::size_t>(s)].sliceAddrRs == h.sliceAddrRs;
    }

    void decodeSliceData(const SliceHeader& h) {
        if (!sliceRefsOk) return;
        if (pic.slices.size() >= 32000) return;
        SliceInfo si;
        si.sliceAddrRs = h.sliceAddrRs;
        si.deblockingDisabled = h.deblockingDisabled;
        si.betaOffsetDiv2 = h.betaOffsetDiv2;
        si.tcOffsetDiv2 = h.tcOffsetDiv2;
        si.loopFilterAcrossSlices = h.loopFilterAcrossSlices;
        si.cbQpOffsetPps = pps.cbQpOffset;
        si.crQpOffsetPps = pps.crQpOffset;
        for (int X = 0; X < 2; ++X)
            for (int i = 0; i < 16; ++i) {
                si.refList[X][i] = slctx.refs[X][i].f;
                si.refPoc[X][i] = slctx.refs[X][i].poc;
                si.refLt[X][i] = slctx.refs[X][i].longTerm;
            }
        if (!h.deblockingDisabled) pic.anyDeblock = true;
        if (h.saoLuma || h.saoChroma) pic.anySao = true;
        pic.slices.push_back(si);
        slctx.sh.dependent = h.dependent;
        slctx.sh.segmentAddress = h.segmentAddress;
        slctx.sh.entryPoints = h.entryPoints;
        slctx.sh.dataOffset = h.dataOffset;
        slctx.sliceIdx = static_cast<int>(pic.slices.size()) - 1;
        const int W = sps.picWCtb;
        int ts = layout.rsToTs[static_cast<std::size_t>(h.segmentAddress)];
        if (pic.ctbSlice[static_cast<std::size_t>(h.segmentAddress)] >= 0) {
            ++stats.errorSlices;  // (a repeated slice)
            return;
        }
        // tiles on threads
        if (threads > 1 && pps.tiles && !pps.entropySync && !h.entryPoints.empty() && decodeTilesParallel(h, ts)) return;
        std::unique_ptr<CtuDecoder> dec(new CtuDecoder(pic, slctx));
        const std::uint8_t* ctx = 0;
        {
            const int rs = h.segmentAddress;
            const bool firstInTile = ts == 0 || layout.tileId[static_cast<std::size_t>(ts)] != layout.tileId[static_cast<std::size_t>(ts - 1)];
            const bool rowStart = pps.entropySync && rs % W == layout.colBd[static_cast<std::size_t>(layout.ctbTileCol[static_cast<std::size_t>(rs)])];
            if (firstInTile) ctx = 0;
            else if (rowStart) ctx = trAvailable(rs, h) && !wppContexts.empty() ? wppContexts.data() : 0;
            else if (h.dependent && haveDs) ctx = dsContexts.data();
        }
        std::size_t pos = h.dataOffset * 8;
        for (;;) {
            bool end = false;
            std::size_t endPos = 0;
            const bool ok = dec->decodeSubstream(rbsp.data(), rbsp.size(), pos, ts, end, ctx, pps.entropySync ? &wppContexts : 0, &endPos);
            if (!ok) {
                ++stats.errorSlices;
                haveDs = false;
                return;
            }
            if (end) {
                if (pps.dependentSliceSegments) {
                    dsContexts.assign(dec->contexts(), dec->contexts() + CTX_COUNT);
                    haveDs = true;
                }
                return;
            }
            pos = endPos;
            const int rs = layout.tsToRs[static_cast<std::size_t>(ts)];
            if (pps.tiles && layout.tileId[static_cast<std::size_t>(ts)] != layout.tileId[static_cast<std::size_t>(ts - 1)]) ctx = 0;
            else ctx = trAvailable(rs, h) && !wppContexts.empty() ? wppContexts.data() : 0;
        }
    }

    bool decodeTilesParallel(const SliceHeader& h, int ts0) {
        const std::size_t n = h.entryPoints.size() + 1;
        std::vector<std::size_t> start(n), stop(n);
        std::vector<int> firstTs(n);
        std::size_t nal = nalPos(h.dataOffset);
        start[0] = h.dataOffset;
        firstTs[0] = ts0;
        for (std::size_t k = 1; k < n; ++k) {
            nal += h.entryPoints[k - 1];
            start[k] = rbspPos(nal);
            if (start[k] <= start[k - 1] || start[k] > rbsp.size()) return false;
            const int t = layout.tileId[static_cast<std::size_t>(firstTs[k - 1])];
            firstTs[k] = tileFirstTs[static_cast<std::size_t>(t + 1)];
            if (firstTs[k] >= sps.picSizeCtb) return false;
        }
        for (std::size_t k = 0; k < n; ++k) stop[k] = k + 1 < n ? start[k + 1] : rbsp.size();
        const int workers = std::min(threads, static_cast<int>(n));
        std::vector<char> okv(n, 0), endv(n, 0);
        std::vector<int> endTs(n, 0);
        const std::uint8_t* base = rbsp.data();
        auto work = [&](int w) {
            std::unique_ptr<CtuDecoder> dec(new CtuDecoder(pic, slctx));
            for (std::size_t k = static_cast<std::size_t>(w); k < n; k += static_cast<std::size_t>(workers)) {
                int ts = firstTs[k];
                bool end = false;
                std::size_t endPos = 0;
                okv[k] = dec->decodeSubstream(base + start[k], stop[k] - start[k], 0, ts, end, 0, 0, &endPos) ? 1 : 0;
                endv[k] = end ? 1 : 0;
                endTs[k] = ts;
            }
        };
        std::vector<std::thread> pool2;
        for (int w = 1; w < workers; ++w) pool2.push_back(std::thread(work, w));
        work(0);
        for (std::size_t i = 0; i < pool2.size(); ++i) pool2[i].join();
        for (std::size_t k = 0; k < n; ++k) {
            const bool last = k + 1 == n;
            if (!okv[k] || (last != (endv[k] != 0)) || (!last && endTs[k] != firstTs[k + 1])) {
                ++stats.errorSlices;
                break;
            }
        }
        haveDs = false;
        return true;
    }

    // ---------------------------------------------------------- picture end --
    void finishPicture() {
        if (!inPic) return;
        inPic = false;
        Frame& f = *cur;
        // concealment: CTBs no slice reached
        int missing = 0;
        for (int rs = 0; rs < sps.picSizeCtb; ++rs)
            if (pic.ctbSlice[static_cast<std::size_t>(rs)] < 0) ++missing;
        if (missing) {
            const Frame* src = 0;
            int best = 1 << 30;
            for (std::size_t i = 0; i < dpb.size(); ++i) {
                const Frame* r = dpb[i].get();
                if (r->missing || r == &f || r->w != f.w || r->h != f.h) continue;
                const int d = std::abs(r->poc - f.poc);
                if (d < best) best = d, src = r;
            }
            for (int rs = 0; rs < sps.picSizeCtb; ++rs) {
                if (pic.ctbSlice[static_cast<std::size_t>(rs)] >= 0) continue;
                const int x0 = (rs % sps.picWCtb) << sps.log2Ctb, y0 = (rs / sps.picWCtb) << sps.log2Ctb;
                const int x1 = std::min(x0 + sps.ctbSize, f.w), y1 = std::min(y0 + sps.ctbSize, f.h);
                for (int y = y0; y < y1; ++y)
                    for (int x = x0; x < x1; ++x)
                        f.Y[static_cast<std::ptrdiff_t>(y) * f.stride + x] =
                            src ? src->Y[static_cast<std::ptrdiff_t>(y) * src->stride + x] : static_cast<Pel>(1 << (sps.bitDepth - 1));
                for (int y = y0 / 2; y < y1 / 2; ++y)
                    for (int x = x0 / 2; x < x1 / 2; ++x) {
                        f.U[static_cast<std::ptrdiff_t>(y) * f.cstride + x] =
                            src ? src->U[static_cast<std::ptrdiff_t>(y) * src->cstride + x] : static_cast<Pel>(1 << (sps.bitDepthC - 1));
                        f.V[static_cast<std::ptrdiff_t>(y) * f.cstride + x] =
                            src ? src->V[static_cast<std::ptrdiff_t>(y) * src->cstride + x] : static_cast<Pel>(1 << (sps.bitDepthC - 1));
                    }
            }
            f.concealed = missing;
            stats.concealedCtbs += static_cast<unsigned long long>(missing);
        }
        if (pic.anyDeblock) deblockPicture(pic);
        if (pic.anySao && sps.sao) saoPicture(pic);
        f.extendBorders();
        // the motion later pictures predict from (one per 16x16, its top-left 4x4)
        for (int y = 0; y < f.h; y += 16)
            for (int x = 0; x < f.w; x += 16) {
                ColMv& c = f.col[static_cast<std::size_t>((y >> 4) * f.colStride + (x >> 4))];
                const Blk& b = pic.at(x, y);
                std::memset(&c, 0, sizeof c);
                if (b.slice < 0 || (b.flags & BlkIntra)) continue;
                const SliceInfo& s = pic.slices[static_cast<std::size_t>(b.slice)];
                c.predFlags = b.predFlags;
                for (int X = 0; X < 2; ++X)
                    if ((b.predFlags >> X) & 1) {
                        const int r = clip3(0, 15, b.refIdx[X]);
                        c.mv[X][0] = b.mv[X][0];
                        c.mv[X][1] = b.mv[X][1];
                        c.refPoc[X] = s.refPoc[X][r];
                        if (s.refLt[X][r]) c.longTerm = static_cast<std::uint8_t>(c.longTerm | (1 << X));
                    }
            }
        f.shortRef = true;
        f.output = picOutput;
        f.latency = 0;
        for (std::size_t i = 0; i < dpb.size(); ++i)
            if (dpb[i]->output) ++dpb[i]->latency;
        dpb.push_back(cur);
        cur.reset();
        pic.frame = 0;
        // C.5.2.3
        for (;;) {
            int waiting = 0;
            bool late = false;
            for (std::size_t i = 0; i < dpb.size(); ++i)
                if (dpb[i]->output) {
                    ++waiting;
                    if (sps.maxLatencyIncrease && dpb[i]->latency >= sps.maxNumReorder + sps.maxLatencyIncrease - 1) late = true;
                }
            if (!(waiting > sps.maxNumReorder || late)) break;
            if (!bump()) break;
        }
    }

    // Outputs the waiting picture with the smallest POC.
    bool bump() {
        Frame* best = 0;
        for (std::size_t i = 0; i < dpb.size(); ++i)
            if (dpb[i]->output && (!best || dpb[i]->poc < best->poc)) best = dpb[i].get();
        if (!best) return false;
        best->output = false;
        emit(*best);
        return true;
    }

    void emit(const Frame& f) {
        Picture p;
        p.width = f.w - f.cropLeft - f.cropRight;
        p.height = f.h - f.cropTop - f.cropBottom;
        p.bitDepth = f.bitDepth;
        p.pts = f.pts;
        p.poc = f.poc;
        p.irap = f.irap;
        p.concealedCtbs = f.concealed;
        p.bt709 = !(f.matrixCoeffs == 5 || f.matrixCoeffs == 6);
        p.fullRange = f.fullRange;
        p.y.resize(static_cast<std::size_t>(p.width * p.height));
        for (int y = 0; y < p.height; ++y)
            std::memcpy(&p.y[static_cast<std::size_t>(y * p.width)], f.Y + static_cast<std::ptrdiff_t>(y + f.cropTop) * f.stride + f.cropLeft,
                        sizeof(Pel) * static_cast<std::size_t>(p.width));
        const int cw = (p.width + 1) / 2, ch = (p.height + 1) / 2;
        p.u.resize(static_cast<std::size_t>(cw * ch));
        p.v.resize(p.u.size());
        for (int y = 0; y < ch; ++y) {
            const std::ptrdiff_t o = static_cast<std::ptrdiff_t>(y + f.cropTop / 2) * f.cstride + f.cropLeft / 2;
            std::memcpy(&p.u[static_cast<std::size_t>(y * cw)], f.U + o, sizeof(Pel) * static_cast<std::size_t>(cw));
            std::memcpy(&p.v[static_cast<std::size_t>(y * cw)], f.V + o, sizeof(Pel) * static_cast<std::size_t>(cw));
        }
        out.push_back(std::move(p));
        if (out.size() > 64) out.pop_front();
    }

    void reset() {
        stream.clear();
        scanFrom = 0;
        ptsMarks.clear();
        consumed = 0;
        inPic = skippingPic = false;
        cur.reset();
        dpb.clear();
        pool.clear();
        out.clear();
        waitIrap = afterEos = true;
        skipRasl = false;
        prevTid0Poc = 0;
        haveIndep = haveDs = false;
        wppContexts.clear();
        for (std::size_t i = 0; i < spss.size(); ++i) spss[i].valid = false;
        for (std::size_t i = 0; i < ppss.size(); ++i) ppss[i].valid = false;
        layoutSpsGen = layoutPpsGen = 0;
        refusal.clear();
        stats = Stats();
    }
};

Decoder::Decoder() : d_(new Impl) {}
Decoder::~Decoder() {}
void Decoder::reset() { d_->reset(); }
void Decoder::decode(const std::uint8_t* p, std::size_t n, long long pts) { d_->decode(p, n, pts); }
void Decoder::flush() { d_->flush(); }
const Stats& Decoder::stats() const { return d_->stats; }
const char* Decoder::lastRefusal() const { return d_->refusal.c_str(); }
void Decoder::setSkipNonReference(bool on) { d_->skipNonRef = on; }
void Decoder::setThreads(int n) { d_->threads = std::max(1, std::min(n, 16)); }

bool Decoder::takePicture(Picture& out) {
    if (d_->out.empty()) return false;
    out = std::move(d_->out.front());
    d_->out.pop_front();
    return true;
}

// ------------------------------------------------------------------- RGB --

void toRgb(const Picture& p, std::vector<std::uint8_t>& rgb, int outW, int outH) {
    if (outW <= 0 || outH <= 0) {
        outW = p.width;
        outH = p.height;
    }
    rgb.assign(static_cast<std::size_t>(outW) * static_cast<std::size_t>(outH) * 3, 0);
    if (p.width <= 0 || p.height <= 0 || p.y.size() < static_cast<std::size_t>(p.width * p.height)) return;
    const int cw = (p.width + 1) / 2;
    const int sh = p.bitDepth - 8;
    // BT.709 / BT.601, limited or full range, in 1/256
    int ky, krv, kgu, kgv, kbu, y0;
    if (p.fullRange) {
        ky = 256;
        y0 = 0;
        if (p.bt709) krv = 403, kgu = 48, kgv = 120, kbu = 475;
        else krv = 359, kgu = 88, kgv = 183, kbu = 454;
    } else {
        ky = 298;
        y0 = 16;
        if (p.bt709) krv = 459, kgu = 55, kgv = 136, kbu = 541;
        else krv = 409, kgu = 100, kgv = 208, kbu = 516;
    }
    std::vector<int> xs(static_cast<std::size_t>(outW));
    for (int x = 0; x < outW; ++x) xs[static_cast<std::size_t>(x)] = static_cast<int>((static_cast<long long>(x) * p.width + p.width / (2 * outW)) / outW);
    for (int oy = 0; oy < outH; ++oy) {
        const int y = static_cast<int>((static_cast<long long>(oy) * p.height + p.height / (2 * outH)) / outH);
        const std::uint16_t* ly = &p.y[static_cast<std::size_t>(y * p.width)];
        const std::size_t crow = static_cast<std::size_t>((y / 2) * cw);
        std::uint8_t* o = &rgb[static_cast<std::size_t>(oy) * static_cast<std::size_t>(outW) * 3];
        for (int ox = 0; ox < outW; ++ox, o += 3) {
            const int x = xs[static_cast<std::size_t>(ox)];
            const int Y = (ly[x] >> sh) - y0;
            const std::size_t ci = crow + static_cast<std::size_t>(x / 2);
            const int U = (ci < p.u.size() ? p.u[ci] >> sh : 128) - 128, V = (ci < p.v.size() ? p.v[ci] >> sh : 128) - 128;
            const int c = ky * Y;
            o[0] = static_cast<std::uint8_t>(clip3(0, 255, (c + krv * V + 128) >> 8));
            o[1] = static_cast<std::uint8_t>(clip3(0, 255, (c - kgu * U - kgv * V + 128) >> 8));
            o[2] = static_cast<std::uint8_t>(clip3(0, 255, (c + kbu * U + 128) >> 8));
        }
    }
}

}  // namespace hevc
}  // namespace dtv
