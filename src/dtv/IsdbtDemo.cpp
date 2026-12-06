// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/IsdbtDemo.cpp
//  Layer:  Library libtuiradio-dtv
//
//  The demo one-seg station: the test card's I_PCM H.264 writer and the
//  station around it.  See IsdbtDemo.h.
// ============================================================================
#include "IsdbtDemo.h"

#include "IsdbtTx.h"
#include "Ts.h"
#include "dsp/Filters.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>

namespace dtv {

namespace {

// ---------------------------------------------------------------------------
// RBSP writer.
struct BitWriter {
    std::vector<std::uint8_t> bytes;
    int used = 8;  // bits used in the last byte
    void bit(unsigned b) {
        if (used == 8) {
            bytes.push_back(0);
            used = 0;
        }
        if (b) bytes.back() |= static_cast<std::uint8_t>(0x80u >> used);
        ++used;
    }
    void u(unsigned v, int k) {
        for (int i = k - 1; i >= 0; --i) bit((v >> i) & 1u);
    }
    void ue(unsigned v) {
        const unsigned x = v + 1;
        int len = 0;
        while ((x >> len) > 1) ++len;
        u(0, len);
        u(x, len + 1);
    }
    void se(int v) { ue(v > 0 ? static_cast<unsigned>(2 * v - 1) : static_cast<unsigned>(-2 * v)); }
    void alignZero() {
        while (used != 8) bit(0);
    }
    void byte(std::uint8_t b) { u(b, 8); }
    void trailing() {
        bit(1);
        alignZero();
    }
};

// A NAL unit, start code and emulation prevention added.
void nal(std::uint8_t header, const std::vector<std::uint8_t>& rbsp, std::vector<std::uint8_t>& out) {
    const std::uint8_t sc[4] = {0, 0, 0, 1};
    out.insert(out.end(), sc, sc + 4);
    out.push_back(header);
    int zeros = 0;
    for (std::size_t i = 0; i < rbsp.size(); ++i) {
        if (zeros >= 2 && rbsp[i] <= 3) {
            out.push_back(3);
            zeros = 0;
        }
        out.push_back(rbsp[i]);
        zeros = rbsp[i] == 0 ? zeros + 1 : 0;
    }
}

// A 5x7 font for what the card writes.
struct Glyph {
    char c;
    const char* rows[7];
};
const Glyph kFont[] = {
    {'0', {" ### ", "#   #", "#  ##", "# # #", "##  #", "#   #", " ### "}},
    {'1', {"  #  ", " ##  ", "  #  ", "  #  ", "  #  ", "  #  ", " ### "}},
    {'2', {" ### ", "#   #", "    #", "   # ", "  #  ", " #   ", "#####"}},
    {'3', {"#####", "   # ", "  #  ", "   # ", "    #", "#   #", " ### "}},
    {'4', {"   # ", "  ## ", " # # ", "#  # ", "#####", "   # ", "   # "}},
    {'5', {"#####", "#    ", "#### ", "    #", "    #", "#   #", " ### "}},
    {'6', {"  ## ", " #   ", "#    ", "#### ", "#   #", "#   #", " ### "}},
    {'7', {"#####", "    #", "   # ", "  #  ", " #   ", " #   ", " #   "}},
    {'8', {" ### ", "#   #", "#   #", " ### ", "#   #", "#   #", " ### "}},
    {'9', {" ### ", "#   #", "#   #", " ####", "    #", "   # ", " ##  "}},
    {':', {"     ", "  #  ", "  #  ", "     ", "  #  ", "  #  ", "     "}},
    {'T', {"#####", "  #  ", "  #  ", "  #  ", "  #  ", "  #  ", "  #  "}},
    {'U', {"#   #", "#   #", "#   #", "#   #", "#   #", "#   #", " ### "}},
    {'I', {" ### ", "  #  ", "  #  ", "  #  ", "  #  ", "  #  ", " ### "}},
    {'R', {"#### ", "#   #", "#   #", "#### ", "# #  ", "#  # ", "#   #"}},
    {'A', {" ### ", "#   #", "#   #", "#####", "#   #", "#   #", "#   #"}},
    {'D', {"#### ", "#   #", "#   #", "#   #", "#   #", "#   #", "#### "}},
    {'O', {" ### ", "#   #", "#   #", "#   #", "#   #", "#   #", " ### "}},
    {'V', {"#   #", "#   #", "#   #", "#   #", "#   #", " # # ", "  #  "}},
};

struct Rgb3 {
    int r, g, b;
};

}  // namespace

// ---------------------------------------------------------------------------
struct TestCardEncoder::Impl {
    static const int W = kWidth, H = kHeight, MW = W / 16, MH = H / 16;
    std::vector<Rgb3> rgb;
    std::vector<std::uint8_t> yuv, sent;  // I420: the card now, and what the receiver has
    unsigned idrCount = 0;
    int frameNum = 0;

    Impl() : rgb(static_cast<std::size_t>(W * H)), yuv(static_cast<std::size_t>(W * H * 3 / 2)) {}

    void fill(int x0, int y0, int w, int h, Rgb3 c) {
        for (int y = std::max(0, y0); y < std::min(H, y0 + h); ++y)
            for (int x = std::max(0, x0); x < std::min(W, x0 + w); ++x) rgb[static_cast<std::size_t>(y * W + x)] = c;
    }
    void text(const char* s, int x, int y, int scale, Rgb3 c) {
        for (; *s; ++s, x += 6 * scale) {
            const Glyph* g = 0;
            for (std::size_t i = 0; i < sizeof kFont / sizeof kFont[0]; ++i)
                if (kFont[i].c == *s) g = &kFont[i];
            if (!g) continue;
            for (int r = 0; r < 7; ++r)
                for (int k = 0; k < 5; ++k)
                    if (g->rows[r][k] == '#') fill(x + k * scale, y + r * scale, scale, scale, c);
        }
    }

    void draw(long long n, long long seconds) {
        // 75 % colour bars, a grey ramp, a dark band with the name and the clock.
        const Rgb3 bars[7] = {{191, 191, 191}, {191, 191, 0}, {0, 191, 191}, {0, 191, 0}, {191, 0, 191}, {191, 0, 0}, {0, 0, 191}};
        for (int i = 0; i < 7; ++i) fill(i * W / 7, 0, (i + 1) * W / 7 - i * W / 7, 144, bars[i]);
        for (int i = 0; i < 8; ++i) {
            const int v = 16 + i * 239 / 7;
            fill(i * W / 8, 144, W / 8, 32, Rgb3{v, v, v});
        }
        fill(0, 176, W, 64, Rgb3{16, 24, 64});
        text("TUIRADIO TV", 8, 194, 2, Rgb3{235, 235, 235});
        char clock[16];
        const long long s = ((seconds % 86400) + 86400) % 86400;
        std::snprintf(clock, sizeof clock, "%02d:%02d:%02d", static_cast<int>(s / 3600), static_cast<int>(s / 60 % 60), static_cast<int>(s % 60));
        text(clock, 166, 187, 3, Rgb3{255, 220, 64});
        // The ball, bouncing over the bars.
        const int span = W - 2 * 12, step = static_cast<int>(n % (2 * span / 6)) * 6;
        const int cx = 12 + (step < span ? step : 2 * span - step), cy = 72;
        for (int y = cy - 12; y <= cy + 12; ++y)
            for (int x = cx - 12; x <= cx + 12; ++x) {
                const int d2 = (x - cx) * (x - cx) + (y - cy) * (y - cy);
                if (d2 <= 144) fill(x, y, 1, 1, d2 <= 100 ? Rgb3{255, 255, 255} : Rgb3{0, 0, 0});
            }
        // To I420 (BT.601, limited range).
        for (int y = 0; y < H; ++y)
            for (int x = 0; x < W; ++x) {
                const Rgb3& c = rgb[static_cast<std::size_t>(y * W + x)];
                yuv[static_cast<std::size_t>(y * W + x)] = static_cast<std::uint8_t>((66 * c.r + 129 * c.g + 25 * c.b + 128) / 256 + 16);
            }
        for (int y = 0; y < H / 2; ++y)
            for (int x = 0; x < W / 2; ++x) {
                int r = 0, g = 0, b = 0;
                for (int k = 0; k < 4; ++k) {
                    const Rgb3& c = rgb[static_cast<std::size_t>((2 * y + k / 2) * W + 2 * x + k % 2)];
                    r += c.r;
                    g += c.g;
                    b += c.b;
                }
                r /= 4, g /= 4, b /= 4;
                const std::size_t i = static_cast<std::size_t>(y * (W / 2) + x);
                yuv[static_cast<std::size_t>(W * H) + i] = static_cast<std::uint8_t>((-38 * r - 74 * g + 112 * b + 128) / 256 + 128);
                yuv[static_cast<std::size_t>(W * H * 5 / 4) + i] = static_cast<std::uint8_t>((112 * r - 94 * g - 18 * b + 128) / 256 + 128);
            }
    }

    bool mbDiffers(int a) const {
        const int mx = a % MW, my = a / MW;
        for (int y = 0; y < 16; ++y)
            if (std::memcmp(&yuv[static_cast<std::size_t>((16 * my + y) * W + 16 * mx)], &sent[static_cast<std::size_t>((16 * my + y) * W + 16 * mx)], 16))
                return true;
        for (int p = 0; p < 2; ++p) {
            const std::size_t base = static_cast<std::size_t>(W * H + p * W * H / 4);
            for (int y = 0; y < 8; ++y) {
                const std::size_t o = base + static_cast<std::size_t>((8 * my + y) * (W / 2) + 8 * mx);
                if (std::memcmp(&yuv[o], &sent[o], 8)) return true;
            }
        }
        return false;
    }
    void pcm(BitWriter& b, int a) {
        b.alignZero();
        const int mx = a % MW, my = a / MW;
        for (int y = 0; y < 16; ++y)
            for (int x = 0; x < 16; ++x) b.byte(yuv[static_cast<std::size_t>((16 * my + y) * W + 16 * mx + x)]);
        for (int p = 0; p < 2; ++p) {
            const std::size_t base = static_cast<std::size_t>(W * H + p * W * H / 4);
            for (int y = 0; y < 8; ++y)
                for (int x = 0; x < 8; ++x) b.byte(yuv[base + static_cast<std::size_t>((8 * my + y) * (W / 2) + 8 * mx + x)]);
        }
    }

    void write(long long n, long long seconds, std::vector<std::uint8_t>& out) {
        draw(n, seconds);
        const bool idr = n % kIdrEvery == 0 || sent.empty();
        if (idr) {
            BitWriter sps;
            sps.u(66, 8);    // Baseline
            sps.u(0xc0, 8);  // constraint_set0 and 1: Constrained Baseline
            sps.u(30, 8);    // level 3.0
            sps.ue(0);       // sps id
            sps.ue(0);       // log2_max_frame_num - 4: 16 frame numbers
            sps.ue(2);       // POC type 2 (output order = decoding order)
            sps.ue(1);       // one reference frame
            sps.bit(0);      // no gaps
            sps.ue(MW - 1);
            sps.ue(MH - 1);
            sps.bit(1);  // frame_mbs_only
            sps.bit(1);  // direct_8x8_inference
            sps.bit(0);  // no cropping
            sps.bit(0);  // no VUI
            sps.trailing();
            nal(0x67, sps.bytes, out);
            BitWriter pps;
            pps.ue(0);
            pps.ue(0);
            pps.bit(0);  // CAVLC
            pps.bit(0);
            pps.ue(0);  // one slice group
            pps.ue(0);  // one reference index
            pps.ue(0);
            pps.bit(0);  // no weighted prediction
            pps.u(0, 2);
            pps.se(0);  // QP 26
            pps.se(0);
            pps.se(0);
            pps.bit(1);  // deblocking control present (it is turned off)
            pps.bit(0);
            pps.bit(0);
            pps.trailing();
            nal(0x68, pps.bytes, out);
            frameNum = 0;
        } else {
            frameNum = (frameNum + 1) % 16;
        }
        BitWriter s;
        s.ue(0);              // first_mb_in_slice
        s.ue(idr ? 7 : 5);    // I / P, every slice of the picture
        s.ue(0);              // PPS
        s.u(static_cast<unsigned>(frameNum), 4);
        if (idr) {
            s.ue(idrCount++ & 0xff);  // idr_pic_id
        } else {
            s.bit(0);  // num_ref_idx_active_override
            s.bit(0);  // ref_pic_list_modification_flag_l0
        }
        if (idr) {
            s.bit(0);  // no_output_of_prior_pics
            s.bit(0);  // long_term_reference
        } else {
            s.bit(0);  // sliding window
        }
        s.se(0);  // slice_qp_delta
        s.ue(1);  // the deblocking filter off
        if (idr) {
            for (int a = 0; a < MW * MH; ++a) {
                s.ue(25);  // I_PCM
                pcm(s, a);
            }
        } else {
            unsigned skip = 0;
            for (int a = 0; a < MW * MH; ++a) {
                if (!mbDiffers(a)) {
                    ++skip;
                    continue;
                }
                s.ue(skip);
                skip = 0;
                s.ue(5 + 25);  // I_PCM in a P slice
                pcm(s, a);
            }
            if (skip) s.ue(skip);
        }
        s.trailing();
        nal(idr ? 0x65 : 0x41, s.bytes, out);
        sent = yuv;
    }
};

TestCardEncoder::TestCardEncoder() : d_(new Impl) {}
TestCardEncoder::~TestCardEncoder() {}
void TestCardEncoder::picture(long long n, long long seconds, std::vector<std::uint8_t>& out) { d_->write(n, seconds, out); }
const std::vector<std::uint8_t>& TestCardEncoder::lastYuv() const { return d_->sent; }

// ---------------------------------------------------------------------------
struct IsdbtDemoStation::Impl {
    double outRate;
    long long t0;
    int offset;
    isdbt::IsdbtTx tx;
    TsMux mux;
    TestCardEncoder card;
    long long symbols = 0;
    double symSeconds;
    long long nextPicture = 0;
    double nextSi = 0;
    bool direct;
    dsp::detail::Resampler rs;
    std::vector<isdbt::cf> iq;
    std::vector<float> re, im, ore, oim;
    std::deque<std::complex<float> > buf;
    std::vector<std::uint8_t> es, ts;

    static isdbt::TxConfig config() {
        isdbt::TxConfig c;
        c.mode = 3;
        c.guard = 8;
        c.mod = isdbt::Modulation::Qam16;
        c.rate = CodeRate::R2_3;
        c.interleave = 2;
        return c;
    }

    Impl(double rate, long long now, int off)
        : outRate(rate), t0(now), offset(off), tx(config()), symSeconds(tx.symbolSamples() / isdbt::kOneSegRate),
          direct(std::fabs(rate - isdbt::kOneSegRate) <= 1) {
        if (!direct) rs.setup(isdbt::kOneSegRate, rate, 230e3, 480e3, 60);
    }

    void si(double t) {
        const std::uint16_t sid = kServiceId, tsid = 0x0640, pmtPid = 0x1fc8, vpid = 0x0181;
        std::vector<std::pair<std::uint16_t, std::uint16_t> > progs;
        progs.push_back(std::make_pair(std::uint16_t(0), std::uint16_t(0x10)));
        progs.push_back(std::make_pair(sid, pmtPid));
        mux.putSection(0x0000, TsMux::pat(tsid, progs), ts);
        std::vector<EsInfo> streams(1);
        streams[0].pid = vpid;
        streams[0].type = StreamH264;
        mux.putSection(pmtPid, TsMux::pmt(sid, vpid, streams), ts);
        std::vector<TsMux::SdtEntry> sv(1);
        sv[0].id = sid;
        sv[0].type = 0xc0;
        sv[0].provider = "TUIRadio";
        sv[0].name = serviceName();
        mux.putSection(0x0011, TsMux::sdt(tsid, tsid, sv), ts);
        mux.putSection(0x0010, TsMux::nit(tsid, networkName()), ts);
        const long long local = t0 + 60LL * offset + static_cast<long long>(t);
        Event now, next;
        now.valid = next.valid = true;
        now.id = static_cast<std::uint16_t>(local / 3600);
        now.start = local - local % 3600;
        now.duration = 3600;
        now.name = "Test card";
        now.text = "Colour bars, a grey ramp and the clock";
        next = now;
        next.id = static_cast<std::uint16_t>(now.id + 1);
        next.start = now.start + 3600;
        next.name = "Test card, the next hour";
        mux.putSection(0x0027, TsMux::eitPf(sid, tsid, tsid, 0, now), ts);
        mux.putSection(0x0027, TsMux::eitPf(sid, tsid, tsid, 1, next), ts);
        mux.putSection(0x0014, TsMux::tot(local, offset), ts);
    }

    void block() {
        const double t = symbols * symSeconds;
        ts.clear();
        if (t >= nextSi) {
            si(t);
            nextSi += 0.25;
        }
        // Pictures 0.5 s ahead of their time (the IDR takes about a second
        // to send: the queue absorbs it); none while too much waits.
        while (nextPicture / 10.0 <= t + 0.5) {
            if (tx.queued() < 1500) {
                es.clear();
                card.picture(nextPicture, t0 + 60LL * offset + nextPicture / 10, es);
                const long long pts = 900000 + nextPicture * 9000;
                mux.putPes(0x0181, 0xe0, &es[0], es.size(), pts, pts, (pts - 45000) * 300, ts);
            }
            ++nextPicture;
        }
        if (!ts.empty()) tx.putPackets(&ts[0], ts.size() / 188);
        iq.clear();
        tx.modulate(4, iq);
        symbols += 4;
        if (direct) {
            buf.insert(buf.end(), iq.begin(), iq.end());
            return;
        }
        re.resize(iq.size());
        im.resize(iq.size());
        for (std::size_t i = 0; i < iq.size(); ++i) {
            re[i] = iq[i].real();
            im[i] = iq[i].imag();
        }
        ore.resize(rs.maxOutput(iq.size()) + 1);
        oim.resize(ore.size());
        const std::size_t k = rs.process(&re[0], &im[0], iq.size(), &ore[0], &oim[0]);
        for (std::size_t i = 0; i < k; ++i) buf.push_back(std::complex<float>(ore[i], oim[i]));
    }
};

IsdbtDemoStation::IsdbtDemoStation(double outRate, long long unixNow, int utcOffsetMinutes)
    : d_(new Impl(outRate, unixNow, utcOffsetMinutes)) {}
IsdbtDemoStation::~IsdbtDemoStation() {}

void IsdbtDemoStation::generate(std::complex<float>* out, std::size_t n) {
    while (d_->buf.size() < n) d_->block();
    std::copy(d_->buf.begin(), d_->buf.begin() + static_cast<std::ptrdiff_t>(n), out);
    d_->buf.erase(d_->buf.begin(), d_->buf.begin() + static_cast<std::ptrdiff_t>(n));
}

}  // namespace dtv
