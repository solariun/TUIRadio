// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Mtx.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The MTX monitor of Mtx.h: the audio resampled to the profile's rate,
//  MTX's streaming receiver, and each frame's payload read as MTX's link
//  layer writes it (mtx::unpack_frames: the link report, then the link
//  frames) or as the on-air test pattern (its "MTX TEST DE" line).
//
//  How it fits in
//  --------------
//  Uses MTX (external/MTX, MIT): mtx::StreamReceiver, mtx::unpack_frames,
//  mtx::mode_info; libtuiradio-dsp's Resampler; Ax25.h to read the AX.25
//  frames MTX's KISS modem carries.
//
//  Contributing
//  ------------
//  Keep the payload reading in step with MTX's src/mtx/link.hpp and its
//  on-air test (tools/mtx_radio.cpp); never change the submodule from here.
// ============================================================================
#include "Mtx.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <limits>

#include "Ax25.h"
#include "dsp/Filters.h"
#include "mtx/link.hpp"
#include "mtx/modem.hpp"
#include "mtx/stream.hpp"

namespace dec {

namespace {

const char* const kProfiles[] = {"ssb", "nfm", "wfm"};
const std::size_t kMaxKept = 2000;          // frames kept for takeFrames()
const std::size_t kMaxText = 256 * 1024;    // text waiting for takeText()
const std::size_t kMaxLinkLines = 64;       // link frames written per MTX frame
const char* const kTestPrefix = "MTX TEST DE ";
const char* const kDot = " \xC2\xB7 ";      // " · "

std::string fmt(const char* f, double v) {
    char b[64];
    std::snprintf(b, sizeof b, f, v);
    return b;
}

std::string preview(const std::vector<std::uint8_t>& b, std::size_t max) {
    std::string s;
    for (std::size_t i = 0; i < b.size() && i < max; ++i) s += b[i] >= 0x20 && b[i] < 0x7f ? static_cast<char>(b[i]) : '.';
    if (b.size() > max) s += "...";
    return s;
}

std::string hexOf(const std::vector<std::uint8_t>& b, std::size_t max) {
    std::string s;
    char x[4];
    for (std::size_t i = 0; i < b.size() && i < max; ++i) {
        std::snprintf(x, sizeof x, "%02X", b[i]);
        if (i) s += ' ';
        s += x;
    }
    if (b.size() > max) s += " ...";
    return s;
}

// The test pattern's ID line, when the frame's first codeword decoded and starts with it.
bool testLine(const mtx::RxFrame& f, std::string& id) {
    const std::size_t pre = std::char_traits<char>::length(kTestPrefix);
    if (f.cw_ok.empty() || !f.cw_ok[0] || f.payload.size() < pre) return false;
    if (std::string(f.payload.begin(), f.payload.begin() + static_cast<long>(pre)) != kTestPrefix) return false;
    std::size_t end = 0;
    while (end < f.payload.size() && end < 96 && f.payload[end] != '\n') ++end;
    id.assign(f.payload.begin(), f.payload.begin() + static_cast<long>(end));
    return true;
}

}  // namespace

std::vector<std::string> mtxProfiles() { return std::vector<std::string>(kProfiles, kProfiles + 3); }

struct MtxDecoder::Impl {
    Impl() : prof(mtx::find_profile("ssb")), audioRate(0), pushed(0), unixOffset(kNaN()), lastSnr(0), lastPpm(kNaN()), lastHeard(-1e9) { build(); }
    static double kNaN() { return std::numeric_limits<double>::quiet_NaN(); }

    const mtx::Profile* prof;
    std::unique_ptr<mtx::StreamReceiver> rx;
    double audioRate;
    dsp::detail::Resampler rs;
    std::vector<float> in, out;
    long long pushed;     // samples at the profile's rate given to the receiver
    double unixOffset;    // Unix time = stream time + offset (NaN: none given)
    std::deque<MtxFrameInfo> frames;
    std::string text;
    double lastSnr, lastPpm, lastHeard;
    std::string lastMode;

    void build() {
        rx.reset(new mtx::StreamReceiver(*prof));
        audioRate = 0;
        pushed = 0;
        lastHeard = -1e9;
    }
    double seconds(long long samples) const { return samples / static_cast<double>(prof->fs); }
    double stamp(double t) const { return unixOffset == unixOffset ? t + unixOffset : t; }
};

MtxDecoder::MtxDecoder() : impl_(new Impl), hex_(false), frames_(0), linkFrames_(0) {}

MtxDecoder::~MtxDecoder() {}

void MtxDecoder::reset() {
    const mtx::Profile* p = impl_->prof;
    impl_.reset(new Impl);
    impl_->prof = p;
    impl_->build();
    frames_ = linkFrames_ = 0;
}

bool MtxDecoder::setProfile(const std::string& name) {
    const mtx::Profile* p = mtx::find_profile(name);
    if (!p) return false;
    if (p != impl_->prof) {
        impl_->prof = p;
        impl_->build();
    }
    return true;
}

std::string MtxDecoder::profile() const { return impl_->prof->name; }

InputSpec MtxDecoder::input(double dialHz) const {
    (void)dialHz;
    const std::string p = impl_->prof->name;
    if (p == "nfm") return audioInput(dsp::Mode::NFM, 12500, 0);
    if (p == "wfm") return audioInput(dsp::Mode::NFM, 25000, 0);
    return audioInput(dsp::Mode::USB, 3000, 0);
}

double MtxDecoder::audioCenterHz() const { return (impl_->prof->low_hz() + impl_->prof->high_hz()) / 2; }

void MtxDecoder::setTimestamp(double unixSeconds) {
    if (!std::isfinite(unixSeconds)) return;
    impl_->unixOffset = unixSeconds - impl_->seconds(impl_->pushed);
}

double MtxDecoder::clockErrorPpm() const { return impl_->lastPpm; }

void MtxDecoder::takeText(std::string& out) {
    out += impl_->text;
    impl_->text.clear();
}

void MtxDecoder::takeFrames(std::vector<MtxFrameInfo>& out) {
    out.insert(out.end(), impl_->frames.begin(), impl_->frames.end());
    impl_->frames.clear();
}

Status MtxDecoder::status() const {
    const Impl& d = *impl_;
    Status s;
    const double now = d.seconds(d.pushed);
    s.signal = d.rx->dcd();
    s.locked = now - d.lastHeard < 30;
    s.snrDb = d.lastSnr;
    s.characters = linkFrames_;
    s.mode = std::string("MTX ") + d.prof->name;
    s.info = s.mode + kDot + fmt("%.0f frames", frames_) + fmt(", %.0f link frames", linkFrames_);
    if (!d.lastMode.empty()) s.info += kDot + d.lastMode + fmt(" at %.1f dB", d.lastSnr);
    if (s.signal) s.info += std::string(kDot) + "busy";
    return s;
}

void MtxDecoder::process(const float* audio, std::size_t n, double rate) {
    Impl& d = *impl_;
    const double fs = d.prof->fs;
    if (!audio || n == 0 || !(rate >= 8000 && rate <= 1e6)) return;
    const float* x = audio;
    std::size_t m = n;
    if (rate != fs) {
        if (rate != d.audioRate) {
            d.audioRate = rate;
            const double ny = std::min(rate, fs) / 2;
            d.rs.setup(rate, fs, std::min(ny * 0.9, d.prof->high_hz() + 200), ny, 60);
        }
        d.in.assign(audio, audio + n);
        d.out.resize(d.rs.maxOutput(n) + 1);
        m = d.rs.process(&d.in[0], 0, n, &d.out[0], 0);
        x = m ? &d.out[0] : 0;
    }
    if (!m) return;
    std::vector<mtx::RxFrame> got;
    d.rx->push(x, m, got);
    d.pushed += static_cast<long long>(m);
    for (std::size_t i = 0; i < got.size(); ++i) {
        const mtx::RxFrame& f = got[i];
        MtxFrameInfo info;
        info.time = d.stamp(d.seconds(static_cast<long long>(f.start)));
        info.mode = f.mode;
        info.modeName = f.mode >= 0 && f.mode < mtx::mode_count() ? mtx::mode_info(f.mode).name : "?";
        info.sender = f.seq;
        info.codewords = f.n_cw;
        info.codewordsOk = f.n_cw_ok;
        info.snrDb = std::isfinite(f.snr_db) ? f.snr_db : 0;
        info.offsetHz = std::isfinite(f.cfo_hz) ? f.cfo_hz : 0;
        info.clockPpm = std::isfinite(f.skew_ppm) ? f.skew_ppm : 0;
        ++frames_;
        d.lastSnr = info.snrDb;
        d.lastHeard = d.seconds(static_cast<long long>(f.start + f.length));
        d.lastMode = info.modeName;
        if (std::isfinite(f.skew_ppm) && f.n_cw_ok > 0) d.lastPpm = f.skew_ppm;

        std::string line = fmt("[%8.1f s] ", d.seconds(static_cast<long long>(f.start))) + "MTX " + d.prof->name + " " + info.modeName +
                           fmt(" from #%.0f", info.sender) + kDot + fmt("%.0f/", info.codewordsOk) + fmt("%.0f codewords", info.codewords) + kDot +
                           fmt("SNR %.1f dB", info.snrDb) + kDot + fmt("%+.1f Hz", info.offsetHz) + kDot + fmt("%+.0f ppm", info.clockPpm);
        if (testLine(f, info.testId)) {
            info.test = true;
            line += "\n  test pattern: " + info.testId + fmt(" (%.0f bytes)", static_cast<double>(f.payload.size()));
        } else if (f.n_cw_ok > 0) {
            mtx::LinkReport rep;
            const std::vector<std::vector<std::uint8_t> > links = mtx::unpack_frames(*d.prof, f, &rep);
            if (rep.from) {
                info.reportFrom = rep.from;
                line += fmt("\n  link report from %.0f", rep.from);
                std::string heard;
                for (std::size_t k = 0; k < rep.heard.size() && k < 16; ++k)
                    heard += (k ? ", " : "") + fmt("%.0f", rep.heard[k].first) + fmt(" at %.1f dB", rep.heard[k].second);
                line += heard.empty() ? std::string(": hears nobody yet") : ": hears " + heard;
            }
            info.linkFrames = static_cast<unsigned>(links.size());
            linkFrames_ += info.linkFrames;
            for (std::size_t k = 0; k < links.size() && k < kMaxLinkLines; ++k) {
                const std::vector<std::uint8_t>& b = links[k];
                Ax25Frame a;
                // mtx_modem carries the AX.25 frames as its KISS client gave them, the KISS command byte removed.
                if (!b.empty() && ax25ParseFrame(&b[0], b.size(), a)) {
                    line += "\n  AX.25: " + a.monitorLine();
                    if (a.aprs.kind != AprsKind::None) line += "  APRS " + aprsWhat(a.aprs) + " " + aprsDescribe(a.aprs);
                } else {
                    line += fmt("\n  %.0f bytes: ", static_cast<double>(b.size())) + preview(b, 120);
                }
                if (hex_) line += "\n    " + hexOf(b, 256);
            }
            if (links.size() > kMaxLinkLines) line += fmt("\n  ... and %.0f more link frames", static_cast<double>(links.size() - kMaxLinkLines));
        }
        if (f.n_cw_ok < f.n_cw) line += fmt("\n  %.0f codewords lost", f.n_cw - f.n_cw_ok);
        d.text += safeText(line, true) + "\n";
        if (d.text.size() > kMaxText) d.text.erase(0, d.text.size() - kMaxText);
        d.frames.push_back(info);
        while (d.frames.size() > kMaxKept) d.frames.pop_front();
    }
}

}  // namespace dec
