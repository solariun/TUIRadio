// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/H264.cpp
//  Layer:  Library libtuiradio-dtv
//
//  The H.264 Baseline decoder's parsing (ITU-T H.264 clauses 7 and 9) and
//  its decoding process for pictures, references and macroblocks (clause
//  8); the sample reconstruction is in H264Recon.cpp.  See H264.h.
// ============================================================================
#include "H264.h"
#include "H264Internal.h"
#include "H264Tables.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <string>

namespace dtv {
namespace h264 {

namespace {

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
    bool frameMbsOnly = true;
    int cropL = 0, cropR = 0, cropT = 0, cropB = 0;
    const char* unsupported = 0;
};

struct Pps {
    bool valid = false;
    int id = 0, spsId = 0;
    bool cabac = false, bottomFieldPocPresent = false;
    int sliceGroups = 1, numRefIdxDefault = 1;
    bool weighted = false;
    int initQp = 26, chromaQpOffset = 0;
    bool deblockControl = false, constrainedIntra = false, redundantPicCntPresent = false;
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
    int numRefIdx = 1;
    std::vector<RefMod> mods;
    bool idr = false;
    int nalRefIdc = 0;
    // weighted prediction
    int lumaLog2 = 0, chromaLog2 = 0;
    std::vector<int> lw, lo, cw[2], co[2];
    bool noOutputOfPrior = false, longTermRef = false, adaptive = false;
    std::vector<Mmco> mmcos;
    int qpDelta = 0, dbIdc = 0, dbA = 0, dbB = 0;
};

enum { SliceP = 0, SliceB = 1, SliceI = 2, SliceSP = 3, SliceSI = 4 };

const int kZigzag[16] = {0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15};
// luma4x4BlkIdx -> raster 4x4 index within the macroblock.
const int kBlkRaster[16] = {0, 1, 4, 5, 2, 3, 6, 7, 8, 9, 12, 13, 10, 11, 14, 15};
// raster -> luma4x4BlkIdx
const int kRasterBlk[16] = {0, 1, 4, 5, 2, 3, 6, 7, 8, 9, 12, 13, 10, 11, 14, 15};

}  // namespace

// ---------------------------------------------------------------------------
struct Decoder::Impl {
    Stats stats;
    const char* refusal = "";
    std::vector<std::uint8_t> stream;
    std::vector<std::pair<std::size_t, long long> > ptsMarks;  // stream offset -> pts
    std::size_t consumed = 0;  // stream bytes already handed out (for ptsMarks)
    Sps sps[32];
    Pps pps[256];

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
    int maxLongTermIdx = -1;     // "no long-term frame indices"
    int prevRefFrameNum = 0;
    int prevPocMsb = 0, prevPocLsb = 0, prevFrameNumOffset = 0, prevFrameNum = 0;
    bool prevMmco5 = false;

    // The slice being decoded.
    SliceHeader sh;
    std::vector<Frame*> refList;
    int qp = 26;

    // -----------------------------------------------------------------------
    void reset() {
        stream.clear();
        ptsMarks.clear();
        consumed = 0;
        for (int i = 0; i < 32; ++i) sps[i] = Sps();
        for (int i = 0; i < 256; ++i) pps[i] = Pps();
        cur.reset();
        inPicture = false;
        dpb.clear();
        last.reset();
        out.clear();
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
        case 9:
        case 10:
        case 11: finishPicture(); break;
        default: break;
        }
    }

    void parseSps(Bits& b) {
        Sps s;
        s.profile = static_cast<int>(b.u(8));
        b.u(8);
        s.level = static_cast<int>(b.u(8));
        s.id = static_cast<int>(b.ue());
        if (s.id > 31) return;
        if (s.profile == 100 || s.profile == 110 || s.profile == 122 || s.profile == 244 || s.profile == 44 ||
            s.profile == 83 || s.profile == 86 || s.profile == 118 || s.profile == 128 || s.profile == 138 ||
            s.profile == 139 || s.profile == 134 || s.profile == 135) {
            const std::uint32_t cf = b.ue();
            if (cf == 3) b.u(1);
            const std::uint32_t bdl = b.ue(), bdc = b.ue();
            b.u(1);
            if (b.flag()) s.unsupported = "scaling matrices";
            if (cf != 1) s.unsupported = "chroma format other than 4:2:0";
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
            s.unsupported = "interlaced video";
        }
        b.u(1);  // direct_8x8_inference
        if (b.flag()) {
            s.cropL = static_cast<int>(b.ue());
            s.cropR = static_cast<int>(b.ue());
            s.cropT = static_cast<int>(b.ue());
            s.cropB = static_cast<int>(b.ue());
        }
        if (b.err || s.mbW > 256 || s.mbH > 256 || s.log2MaxFrameNum > 16 || s.log2MaxPocLsb > 16 || s.maxRefFrames > 16)
            return;
        if (2 * (s.cropL + s.cropR) >= 16 * s.mbW || 2 * (s.cropT + s.cropB) >= 16 * s.mbH) s.cropL = s.cropR = s.cropT = s.cropB = 0;
        s.valid = true;
        sps[s.id] = s;
    }

    void parsePps(Bits& b) {
        Pps p;
        p.id = static_cast<int>(b.ue());
        p.spsId = static_cast<int>(b.ue());
        if (p.id > 255 || p.spsId > 31) return;
        p.cabac = b.flag();
        p.bottomFieldPocPresent = b.flag();
        p.sliceGroups = static_cast<int>(b.ue()) + 1;
        if (p.sliceGroups > 1) {
            p.unsupported = "slice groups (FMO)";
            pps[p.id] = p;  // refused, but known
            pps[p.id].valid = true;
            return;
        }
        p.numRefIdxDefault = static_cast<int>(b.ue()) + 1;
        b.ue();  // l1
        p.weighted = b.flag();
        b.u(2);  // weighted_bipred_idc
        p.initQp = 26 + b.se();
        b.se();  // qs
        p.chromaQpOffset = b.se();
        p.deblockControl = b.flag();
        p.constrainedIntra = b.flag();
        p.redundantPicCntPresent = b.flag();
        if (b.more()) {
            if (b.flag()) p.unsupported = "8x8 transforms";
        }
        if (p.cabac) p.unsupported = "CABAC";
        if (b.err || p.numRefIdxDefault > 32 || p.initQp < 0 || p.initQp > 51 || p.chromaQpOffset < -12 || p.chromaQpOffset > 12)
            return;
        p.valid = true;
        pps[p.id] = p;
    }

    void refuse(const char* why) {
        refusal = why;
        ++stats.refusedSlices;
    }

    // -----------------------------------------------------------------------
    bool parseSliceHeader(Bits& b, SliceHeader& h, int refIdc, bool idr) {
        h = SliceHeader();
        h.idr = idr;
        h.nalRefIdc = refIdc;
        h.firstMb = static_cast<int>(b.ue());
        h.type = static_cast<int>(b.ue() % 5);
        h.ppsId = static_cast<int>(b.ue());
        if (h.ppsId > 255 || !pps[h.ppsId].valid) return ++stats.refusedSlices, false;  // joined mid-stream: wait for the parameter sets
        const Pps& p = pps[h.ppsId];
        if (p.unsupported) return refuse(p.unsupported), false;
        if (!sps[p.spsId].valid) return ++stats.refusedSlices, false;
        const Sps& s = sps[p.spsId];
        if (s.unsupported) return refuse(s.unsupported), false;
        if (h.type == SliceB) return refuse("B slices"), false;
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
        h.numRefIdx = p.numRefIdxDefault;
        if (h.type == SliceP) {
            if (b.flag()) h.numRefIdx = static_cast<int>(b.ue()) + 1;
            if (h.numRefIdx > 32) return false;
            if (b.flag()) {
                for (int i = 0; i < 64; ++i) {
                    RefMod m;
                    m.idc = static_cast<int>(b.ue());
                    if (m.idc == 3) break;
                    if (m.idc > 3 || b.err) return false;
                    m.value = static_cast<int>(b.ue());
                    h.mods.push_back(m);
                }
            }
            if (p.weighted) {
                h.lumaLog2 = static_cast<int>(b.ue());
                h.chromaLog2 = static_cast<int>(b.ue());
                if (h.lumaLog2 > 7 || h.chromaLog2 > 7) return false;
                for (int i = 0; i < h.numRefIdx; ++i) {
                    int w = 1 << h.lumaLog2, o = 0;
                    if (b.flag()) {
                        w = b.se();
                        o = b.se();
                    }
                    h.lw.push_back(w);
                    h.lo.push_back(o);
                    for (int c = 0; c < 2; ++c) {
                        h.cw[c].push_back(1 << h.chromaLog2);
                        h.co[c].push_back(0);
                    }
                    if (b.flag()) {
                        for (int c = 0; c < 2; ++c) {
                            h.cw[c].back() = b.se();
                            h.co[c].back() = b.se();
                        }
                    }
                }
            }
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
        h.qpDelta = b.se();
        if (p.deblockControl) {
            h.dbIdc = static_cast<int>(b.ue());
            if (h.dbIdc > 2) return false;
            if (h.dbIdc != 1) {
                h.dbA = 2 * b.se();
                h.dbB = 2 * b.se();
                if (h.dbA < -12 || h.dbA > 12 || h.dbB < -12 || h.dbB > 12) return false;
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
        if (h.type == SliceP && !buildRefList()) {
            ++stats.errorSlices;
            return;
        }
        ++sliceNum;
        qp = p.initQp + h.qpDelta;
        if (!sliceData(b)) ++stats.errorSlices;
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
        inPicture = true;
    }

    // Missing frame_num values: frames copied from the latest, as references.
    void fillFrameNumGap(int frameNum, const Sps* s) {
        const int maxFrameNum = 1 << s->log2MaxFrameNum;
        int fn = (prevRefFrameNum + 1) % maxFrameNum;
        for (int n = 0; fn != frameNum && n < 16; ++n, fn = (fn + 1) % maxFrameNum) {
            FramePtr g = std::make_shared<Frame>();
            if (last && last->W == 16 * s->mbW && last->H == 16 * s->mbH) *g = *last;
            else g->alloc(16 * s->mbW, 16 * s->mbH);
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

    bool buildRefList() {
        computePicNums();
        std::vector<Frame*> st, lt;
        for (std::size_t i = 0; i < dpb.size(); ++i) {
            if (dpb[i]->shortRef) st.push_back(dpb[i].get());
            else if (dpb[i]->longRef) lt.push_back(dpb[i].get());
        }
        std::sort(st.begin(), st.end(), [](const Frame* a, const Frame* b) { return a->frameNumWrap > b->frameNumWrap; });
        std::sort(lt.begin(), lt.end(), [](const Frame* a, const Frame* b) { return a->longTermIdx < b->longTermIdx; });
        std::vector<Frame*> list(st);
        list.insert(list.end(), lt.begin(), lt.end());
        const int n = sh.numRefIdx;
        list.resize(static_cast<std::size_t>(n), 0);
        // Modification (8.2.4.3).
        const int maxPicNum = 1 << csps->log2MaxFrameNum, currPicNum = first.frameNum;
        int pred = currPicNum, idx = 0;
        for (std::size_t m = 0; m < sh.mods.size() && idx < n; ++m) {
            Frame* pick = 0;
            if (sh.mods[m].idc < 2) {
                const int d = sh.mods[m].value + 1;
                int noWrap = sh.mods[m].idc == 0 ? pred - d : pred + d;
                if (noWrap < 0) noWrap += maxPicNum;
                else if (noWrap >= maxPicNum) noWrap -= maxPicNum;
                pred = noWrap;
                const int picNum = noWrap > currPicNum ? noWrap - maxPicNum : noWrap;
                for (std::size_t i = 0; i < st.size(); ++i)
                    if (st[i]->frameNumWrap == picNum) pick = st[i];
            } else {
                for (std::size_t i = 0; i < lt.size(); ++i)
                    if (lt[i]->longTermIdx == sh.mods[m].value) pick = lt[i];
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
        // Lost references: predict from what there is (concealment).
        Frame* any = !st.empty() ? st[0] : !lt.empty() ? lt[0] : last ? last.get() : 0;
        if (!any) return false;
        for (std::size_t i = 0; i < list.size(); ++i)
            if (!list[i]) list[i] = any;
        refList = list;
        return true;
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
        deblockPicture(*cur, mbs, mbW, mbH, cpps->chromaQpOffset);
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

        // Output (Baseline has no reordering: decoding order).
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
        out.push_back(pic);
        if (out.size() > 32) out.pop_front();
        ++stats.pictures;
        refusal = "";  // decoding again
        last = cur;
        cur.reset();
    }

    // -----------------------------------------------------------------------
    // Macroblocks.
    bool available(int addr) const {
        return addr >= 0 && addr < mbW * mbH && mbs[static_cast<std::size_t>(addr)].slice == sliceNum;
    }
    // The macroblock left / above / above-right / above-left of addr, or -1.
    int nbA(int a) const { return a % mbW > 0 && available(a - 1) ? a - 1 : -1; }
    int nbB(int a) const { return a >= mbW && available(a - mbW) ? a - mbW : -1; }
    int nbC(int a) const { return a >= mbW && a % mbW < mbW - 1 && available(a - mbW + 1) ? a - mbW + 1 : -1; }
    int nbD(int a) const { return a >= mbW && a % mbW > 0 && available(a - mbW - 1) ? a - mbW - 1 : -1; }
    bool intraAvail(int n) const {
        return n >= 0 && (!cpps->constrainedIntra || mbs[static_cast<std::size_t>(n)].intra);
    }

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

    int totalCoeffAt(int a, int x4, int y4, bool& ok) {
        int blk = 0;
        const int n = blockAt(a, x4, y4, blk);
        ok = n >= 0;
        return ok ? mbs[static_cast<std::size_t>(n)].nz[blk] : 0;
    }
    int nC(int a, int blk) {  // raster blk of macroblock a
        const int x4 = blk & 3, y4 = blk >> 2;
        bool oa, ob;
        const int na = totalCoeffAt(a, x4 - 1, y4, oa), nb = totalCoeffAt(a, x4, y4 - 1, ob);
        return oa && ob ? (na + nb + 1) >> 1 : oa ? na : ob ? nb : 0;
    }
    int nCChroma(int a, int c, int blk) {
        const int x = blk & 1, y = blk >> 1;
        int na = 0, nb = 0;
        bool oa = true, ob = true;
        if (x > 0) na = mbs[static_cast<std::size_t>(a)].nzc[c][blk - 1];
        else {
            const int n = nbA(a);
            oa = n >= 0;
            if (oa) na = mbs[static_cast<std::size_t>(n)].nzc[c][blk + 1];
        }
        if (y > 0) nb = mbs[static_cast<std::size_t>(a)].nzc[c][blk - 2];
        else {
            const int n = nbB(a);
            ob = n >= 0;
            if (ob) nb = mbs[static_cast<std::size_t>(n)].nzc[c][blk + 2];
        }
        return oa && ob ? (na + nb + 1) >> 1 : oa ? na : ob ? nb : 0;
    }

    // residual_block_cavlc: levels into coef[start ..] in scan order; total_coeff, or -1.
    int residualBlock(Bits& b, int nc, int* coef, int start, int maxCoeff) {
        const Vlc* t = nc == -1 ? kCoeffTokenChromaDc : nc < 2 ? kCoeffToken0 : nc < 4 ? kCoeffToken2 : nc < 8 ? kCoeffToken4 : kCoeffToken8;
        const int tok = b.vlc(t);
        if (tok < 0) return -1;
        const int total = tok >> 2, t1 = tok & 3;
        if (total > maxCoeff) return -1;
        if (!total) return 0;
        int level[16], run[16];
        int suffixLength = total > 10 && t1 < 3 ? 1 : 0;
        for (int i = 0; i < total; ++i) {
            if (i < t1) {
                level[i] = b.flag() ? -1 : 1;
                continue;
            }
            int prefix = 0;
            while (!b.u(1)) {
                if (++prefix > 31 || b.err) return -1;
            }
            int code = (std::min(15, prefix) << suffixLength);
            const int size = prefix == 14 && suffixLength == 0 ? 4 : prefix >= 15 ? prefix - 3 : suffixLength;
            if (size) code += static_cast<int>(b.u(size));
            if (prefix >= 15 && suffixLength == 0) code += 15;
            if (prefix >= 16) code += (1 << (prefix - 3)) - 4096;
            if (i == t1 && t1 < 3) code += 2;
            level[i] = code & 1 ? (-code - 1) >> 1 : (code + 2) >> 1;
            if (suffixLength == 0) suffixLength = 1;
            if (std::abs(level[i]) > (3 << (suffixLength - 1)) && suffixLength < 6) ++suffixLength;
        }
        int zeros = 0;
        if (total < maxCoeff) {
            zeros = b.vlc(nc == -1 ? kTotalZerosDc[total] : kTotalZeros[total]);
            if (zeros < 0 || zeros + total > maxCoeff) return -1;
        }
        for (int i = 0; i < total - 1; ++i) {
            if (zeros > 0) {
                run[i] = b.vlc(kRunBefore[std::min(zeros, 7)]);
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
        return b.err ? -1 : total;
    }

    bool sliceData(Bits& b) {
        int addr = sh.firstMb;
        const int total = mbW * mbH;
        bool more = true;
        while (more) {
            if (sh.type != SliceI) {
                const std::uint32_t skip = b.ue();
                if (b.err || addr + static_cast<int>(skip) > total) return false;
                for (std::uint32_t i = 0; i < skip; ++i) skipMb(addr++);
                if (skip) {
                    more = b.more();
                    if (!more) break;
                }
            }
            if (addr >= total) return false;
            if (!macroblock(b, addr)) {
                mbs[static_cast<std::size_t>(addr)].slice = -1;  // concealed later
                return false;
            }
            ++addr;
            more = b.more();
        }
        return true;
    }

    void initMb(Mb& m) {
        m = Mb();
        m.slice = sliceNum;
        m.dbIdc = sh.dbIdc;
        m.dbA = sh.dbA;
        m.dbB = sh.dbB;
    }

    void setQp(Mb& m, int q) {
        m.qp = q;
        m.qpc[0] = m.qpc[1] = chromaQp(q, cpps->chromaQpOffset);
    }

    // Motion vector prediction (8.4.1.3).
    struct Nb {
        bool avail;
        int ref;
        int mv[2];
        const Frame* pic;
    };
    Nb neighbour(int a, int x4, int y4, const bool* assigned) {
        Nb r = {false, -1, {0, 0}, 0};
        int blk = 0;
        const int n = blockAt(a, x4, y4, blk);
        if (n < 0) return r;
        if (n == a && !assigned[blk]) return r;
        const Mb& m = mbs[static_cast<std::size_t>(n)];
        r.avail = true;
        if (m.intra) return r;
        r.ref = m.ref[blk];
        r.mv[0] = m.mv[blk][0];
        r.mv[1] = m.mv[blk][1];
        return r;
    }
    // shape: 0 normal, 1 16x8 top, 2 16x8 bottom, 3 8x16 left, 4 8x16 right
    void predictMv(int a, int x4, int y4, int w4, int ref, int shape, const bool* assigned, int* mvp) {
        Nb A = neighbour(a, x4 - 1, y4, assigned), B = neighbour(a, x4, y4 - 1, assigned), C = neighbour(a, x4 + w4, y4 - 1, assigned);
        if (!C.avail) C = neighbour(a, x4 - 1, y4 - 1, assigned);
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

    void skipMb(int a) {
        Mb& m = mbs[static_cast<std::size_t>(a)];
        initMb(m);
        m.kind = MbSkip;
        setQp(m, qp);
        bool assigned[16] = {false};
        int mv[2] = {0, 0};
        const Nb A = neighbour(a, -1, 0, assigned), B = neighbour(a, 0, -1, assigned);
        const bool zero = !A.avail || !B.avail || (A.ref == 0 && !A.mv[0] && !A.mv[1]) || (B.ref == 0 && !B.mv[0] && !B.mv[1]);
        if (!zero) predictMv(a, 0, 0, 4, 0, 0, assigned, mv);
        for (int i = 0; i < 16; ++i) {
            m.mv[i][0] = static_cast<std::int16_t>(mv[0]);
            m.mv[i][1] = static_cast<std::int16_t>(mv[1]);
            m.ref[i] = 0;
            m.refPic[i] = refList[0];
        }
        interPredict(a, m);
    }

    // Prediction of an inter macroblock from its motion vectors, per 4x4.
    void interPredict(int a, const Mb& m) {
        const int mx = a % mbW, my = a / mbW;
        std::uint8_t pl[16 * 16], pc[16 * 16];
        // Per partition of equal motion: 4x4 granularity is exact (the
        // filters work per sample), so predict each 4x4 block.
        for (int blk = 0; blk < 16; ++blk) {
            const int bx = blk & 3, by = blk >> 2;
            const Frame& ref = *m.refPic[blk];
            const int x = 16 * mx + 4 * bx, y = 16 * my + 4 * by;
            mcLuma(ref, x, y, m.mv[blk][0], m.mv[blk][1], 4, 4, pl);
            const int ri = m.ref[blk];
            const bool w = cpps->weighted && ri >= 0 && ri < static_cast<int>(sh.lw.size());
            for (int yy = 0; yy < 4; ++yy)
                for (int xx = 0; xx < 4; ++xx) {
                    int v = pl[yy * 16 + xx];
                    if (w) v = weigh(v, sh.lumaLog2, sh.lw[static_cast<std::size_t>(ri)], sh.lo[static_cast<std::size_t>(ri)]);
                    cur->Y[static_cast<std::size_t>((y + yy) * cur->W + x + xx)] = static_cast<std::uint8_t>(v);
                }
            for (int c = 0; c < 2; ++c) {
                const std::vector<std::uint8_t>& src = c ? ref.V : ref.U;
                std::vector<std::uint8_t>& dst = c ? cur->V : cur->U;
                mcChroma(src, ref.W / 2, ref.H / 2, x / 2, y / 2, m.mv[blk][0], m.mv[blk][1], 2, 2, pc);
                for (int yy = 0; yy < 2; ++yy)
                    for (int xx = 0; xx < 2; ++xx) {
                        int v = pc[yy * 16 + xx];
                        if (w) v = weigh(v, sh.chromaLog2, sh.cw[c][static_cast<std::size_t>(ri)], sh.co[c][static_cast<std::size_t>(ri)]);
                        dst[static_cast<std::size_t>((y / 2 + yy) * (cur->W / 2) + x / 2 + xx)] = static_cast<std::uint8_t>(v);
                    }
            }
        }
    }
    static int weigh(int v, int log2, int w, int o) {
        return clip1(log2 >= 1 ? ((v * w + (1 << (log2 - 1))) >> log2) + o : v * w + o);
    }

    bool readRefIdx(Bits& b, int& r) {
        if (sh.numRefIdx <= 1) return (r = 0), true;
        r = sh.numRefIdx == 2 ? !b.flag() : static_cast<int>(b.ue());
        return r < sh.numRefIdx && !b.err;
    }

    bool macroblock(Bits& b, int a) {
        Mb& m = mbs[static_cast<std::size_t>(a)];
        initMb(m);
        int type = static_cast<int>(b.ue());
        if (b.err) return false;
        if (sh.type == SliceP) {
            if (type < 5) return interMb(b, a, type);
            type -= 5;
        }
        if (type > 25) return false;
        m.intra = true;
        for (int i = 0; i < 16; ++i) {
            m.ref[i] = -1;
            m.refPic[i] = 0;
        }
        if (type == 25) return pcmMb(b, a);
        return intraMb(b, a, type);
    }

    bool pcmMb(Bits& b, int a) {
        Mb& m = mbs[static_cast<std::size_t>(a)];
        m.kind = MbPcm;
        b.align();
        const int mx = a % mbW, my = a / mbW;
        for (int y = 0; y < 16; ++y)
            for (int x = 0; x < 16; ++x) cur->Y[static_cast<std::size_t>((16 * my + y) * cur->W + 16 * mx + x)] = static_cast<std::uint8_t>(b.u(8));
        for (int c = 0; c < 2; ++c)
            for (int y = 0; y < 8; ++y)
                for (int x = 0; x < 8; ++x)
                    (c ? cur->V : cur->U)[static_cast<std::size_t>((8 * my + y) * (cur->W / 2) + 8 * mx + x)] = static_cast<std::uint8_t>(b.u(8));
        setQp(m, 0);
        for (int i = 0; i < 16; ++i) m.nz[i] = 16;
        for (int c = 0; c < 2; ++c)
            for (int i = 0; i < 4; ++i) m.nzc[c][i] = 16;
        return !b.err;
    }

    bool intraMb(Bits& b, int a, int type) {
        Mb& m = mbs[static_cast<std::size_t>(a)];
        const bool i16 = type > 0;
        int predMode16 = 0, cbp = 0;
        int modes[16] = {0};
        m.kind = i16 ? MbI16 : MbI4;
        if (i16) {
            predMode16 = (type - 1) % 4;
            const int cbpChroma = ((type - 1) / 4) % 3;
            cbp = (type >= 13 ? 15 : 0) | cbpChroma << 4;
        } else {
            const int A = nbA(a), B = nbB(a);
            for (int k = 0; k < 16; ++k) {  // in luma4x4BlkIdx order
                const int r = kBlkRaster[k], x4 = r & 3, y4 = r >> 2;
                int blkA = 0, blkB = 0;
                const int na = x4 > 0 ? a : (intraAvail(A) ? A : -1);
                const int nb = y4 > 0 ? a : (intraAvail(B) ? B : -1);
                blkA = 4 * y4 + ((x4 + 3) & 3);
                blkB = 4 * ((y4 + 3) & 3) + x4;
                int pred;
                if (na < 0 || nb < 0) {
                    pred = 2;
                } else {
                    const Mb& ma = mbs[static_cast<std::size_t>(na)];
                    const Mb& mb = mbs[static_cast<std::size_t>(nb)];
                    const int ma2 = ma.kind == MbI4 ? (na == a ? modes[blkA] : ma.ipm[blkA]) : 2;
                    const int mb2 = mb.kind == MbI4 ? (nb == a ? modes[blkB] : mb.ipm[blkB]) : 2;
                    pred = std::min(ma2, mb2);
                }
                if (b.flag()) {
                    modes[r] = pred;
                } else {
                    const int rem = static_cast<int>(b.u(3));
                    modes[r] = rem < pred ? rem : rem + 1;
                }
            }
            for (int i = 0; i < 16; ++i) m.ipm[i] = static_cast<std::int8_t>(modes[i]);
        }
        const int chromaMode = static_cast<int>(b.ue());
        if (chromaMode > 3) return false;
        if (!i16) {
            const std::uint32_t code = b.ue();
            if (code > 47) return false;
            cbp = kCbpIntra[code];
        }
        return residualAndReconstruct(b, a, cbp, i16, predMode16, modes, chromaMode);
    }

    bool interMb(Bits& b, int a, int type) {
        Mb& m = mbs[static_cast<std::size_t>(a)];
        m.kind = MbInter;
        int refIdx[4] = {0, 0, 0, 0};
        int nParts = type == 0 ? 1 : type < 3 ? 2 : 4;
        int sub[4] = {0, 0, 0, 0};
        if (type >= 3) {
            for (int i = 0; i < 4; ++i) {
                sub[i] = static_cast<int>(b.ue());
                if (sub[i] > 3) return false;
            }
            if (type == 3)
                for (int i = 0; i < 4; ++i)
                    if (!readRefIdx(b, refIdx[i])) return false;
        } else {
            for (int i = 0; i < nParts; ++i)
                if (!readRefIdx(b, refIdx[i])) return false;
        }
        bool assigned[16] = {false};
        auto setPart = [&](int x4, int y4, int w4, int h4, int ref, const int* mv) {
            for (int y = y4; y < y4 + h4; ++y)
                for (int x = x4; x < x4 + w4; ++x) {
                    const int k = 4 * y + x;
                    m.mv[k][0] = static_cast<std::int16_t>(mv[0]);
                    m.mv[k][1] = static_cast<std::int16_t>(mv[1]);
                    m.ref[k] = static_cast<std::int8_t>(ref);
                    m.refPic[k] = refList[static_cast<std::size_t>(ref)];
                    assigned[k] = true;
                }
        };
        auto readMvd = [&](int* d) {
            d[0] = b.se();
            d[1] = b.se();
            return !b.err;
        };
        if (type < 3) {
            for (int p = 0; p < nParts; ++p) {
                int d[2];
                if (!readMvd(d)) return false;
                int x4 = 0, y4 = 0, w4 = 4, h4 = 4, shape = 0;
                if (type == 1) {
                    y4 = 2 * p;
                    h4 = 2;
                    shape = 1 + p;
                } else if (type == 2) {
                    x4 = 2 * p;
                    w4 = 2;
                    shape = 3 + p;
                }
                int mvp[2];
                predictMv(a, x4, y4, w4, refIdx[p], shape, assigned, mvp);
                const int mv[2] = {mvp[0] + d[0], mvp[1] + d[1]};
                setPart(x4, y4, w4, h4, refIdx[p], mv);
            }
        } else {
            for (int s = 0; s < 4; ++s) {
                const int sx = 2 * (s & 1), sy = 2 * (s >> 1);
                const int n = sub[s] == 0 ? 1 : sub[s] == 3 ? 4 : 2;
                const int w4 = sub[s] == 0 || sub[s] == 1 ? 2 : 1, h4 = sub[s] == 0 || sub[s] == 2 ? 2 : 1;
                for (int p = 0; p < n; ++p) {
                    int d[2];
                    if (!readMvd(d)) return false;
                    int x4 = sx, y4 = sy;
                    if (sub[s] == 1) y4 += p;
                    else if (sub[s] == 2) x4 += p;
                    else if (sub[s] == 3) {
                        x4 += p & 1;
                        y4 += p >> 1;
                    }
                    int mvp[2];
                    predictMv(a, x4, y4, w4, refIdx[s], 0, assigned, mvp);
                    const int mv[2] = {mvp[0] + d[0], mvp[1] + d[1]};
                    setPart(x4, y4, w4, h4, refIdx[s], mv);
                }
            }
        }
        const std::uint32_t code = b.ue();
        if (code > 47 || b.err) return false;
        const int cbp = kCbpInter[code];
        interPredict(a, m);
        return residualAndReconstruct(b, a, cbp, false, 0, 0, 0);
    }

    // mb_qp_delta, the residual, and the reconstruction of macroblock a
    // (inter prediction is already in the picture).
    bool residualAndReconstruct(Bits& b, int a, int cbp, bool i16, int predMode16, const int* modes, int chromaMode) {
        Mb& m = mbs[static_cast<std::size_t>(a)];
        if (cbp || i16) {
            const int d = b.se();
            if (d < -26 || d > 25) return false;
            qp = (qp + d + 52) % 52;
        }
        setQp(m, qp);
        int luma[16][16];  // per raster block, raster positions
        int dcL[16] = {0};
        std::memset(luma, 0, sizeof luma);
        if (i16) {
            int lv[16] = {0};
            const int t = residualBlock(b, nC(a, 0), lv, 0, 16);
            if (t < 0) return false;
            int c[16];
            for (int k = 0; k < 16; ++k) c[kZigzag[k]] = lv[k];
            lumaDcInverse(c, qp, dcL);
        }
        for (int k = 0; k < 16; ++k) {
            const int r = kBlkRaster[k];
            if (!(cbp & (1 << (k / 4)))) {
                m.nz[r] = 0;
                continue;
            }
            int lv[16] = {0};
            const int t = i16 ? residualBlock(b, nC(a, r), lv, 1, 15) : residualBlock(b, nC(a, r), lv, 0, 16);
            if (t < 0) return false;
            m.nz[r] = static_cast<std::uint8_t>(t);
            for (int i = i16 ? 1 : 0; i < 16; ++i)
                if (lv[i]) luma[r][kZigzag[i]] = scale4x4(lv[i], kZigzag[i], qp);
        }
        int dcC[2][4] = {{0}}, chroma[2][4][16];
        std::memset(chroma, 0, sizeof chroma);
        const int cbpC = cbp >> 4;
        if (cbpC) {
            for (int c = 0; c < 2; ++c) {
                int lv[4] = {0};
                if (residualBlock(b, -1, lv, 0, 4) < 0) return false;
                chromaDcInverse(lv, m.qpc[c], dcC[c]);
            }
        }
        for (int c = 0; c < 2; ++c) {
            for (int k = 0; k < 4; ++k) {
                if (cbpC < 2) {
                    m.nzc[c][k] = 0;
                    continue;
                }
                int lv[16] = {0};
                const int t = residualBlock(b, nCChroma(a, c, k), lv, 1, 15);
                if (t < 0) return false;
                m.nzc[c][k] = static_cast<std::uint8_t>(t);
                for (int i = 1; i < 16; ++i)
                    if (lv[i]) chroma[c][k][kZigzag[i]] = scale4x4(lv[i], kZigzag[i], m.qpc[c]);
            }
        }
        if (b.err) return false;

        // Reconstruction.
        const int mx = a % mbW, my = a / mbW, W = cur->W, CW = W / 2;
        std::uint8_t* Y = &cur->Y[static_cast<std::size_t>(16 * my * W + 16 * mx)];
        if (m.intra) {
            const int A = nbA(a), B = nbB(a), C = nbC(a), D = nbD(a);
            const bool aA = intraAvail(A), aB = intraAvail(B), aC = intraAvail(C), aD = intraAvail(D);
            if (i16) {
                IntraEdges e = {aA, aB, false, aD};
                if ((predMode16 == 0 && !aB) || (predMode16 == 1 && !aA) || (predMode16 == 3 && !(aA && aB && aD))) return false;
                predIntra16x16(predMode16, Y, W, e, Y, W);
            }
            for (int k = 0; k < 16; ++k) {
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
                    if (((mode == 0 || mode == 3 || mode == 7) && !e.top) || ((mode == 1 || mode == 8) && !e.left) ||
                        ((mode == 4 || mode == 5 || mode == 6) && !(e.top && e.left && e.topLeft)))
                        return false;
                    predIntra4x4(mode, blk, W, e, blk, W);
                }
                if (i16) luma[r][0] = dcL[4 * y4 + x4];
                if (i16 || m.nz[r]) dequantIdctAdd(luma[r], blk, W);
            }
            IntraEdges e = {aA, aB, false, aD};
            if ((chromaMode == 1 && !aA) || (chromaMode == 2 && !aB) || (chromaMode == 3 && !(aA && aB && aD))) return false;
            for (int c = 0; c < 2; ++c) {
                std::uint8_t* P = &(c ? cur->V : cur->U)[static_cast<std::size_t>(8 * my * CW + 8 * mx)];
                predIntraChroma(chromaMode, P, CW, e, P, CW);
            }
        } else {
            for (int r = 0; r < 16; ++r)
                if (m.nz[r]) dequantIdctAdd(luma[r], Y + 4 * (r >> 2) * W + 4 * (r & 3), W);
        }
        if (cbpC) {
            for (int c = 0; c < 2; ++c) {
                std::uint8_t* P = &(c ? cur->V : cur->U)[static_cast<std::size_t>(8 * my * CW + 8 * mx)];
                for (int k = 0; k < 4; ++k) {
                    chroma[c][k][0] = dcC[c][k];
                    dequantIdctAdd(chroma[c][k], P + 4 * (k >> 1) * CW + 4 * (k & 1), CW);
                }
            }
        }
        return true;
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
