// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_mtx.cpp
//  Layer:  Tests (Library libtuiradio-decoders + MTX)
//
//  What this file does
//  -------------------
//  Self-checking test of the MTX monitor (Mtx.h) against MTX's own
//  transmitter (external/MTX: mtx::Modulator, mtx::pack_frames):
//    - ssb: a link frame (the link report, an AX.25 UI frame as MTX's KISS
//      modem carries it, other bytes) and an on-air test frame, on 48 kHz
//      audio with noise at 25 dB: both frames, the report, the AX.25 monitor
//      line, the test pattern's ID line, the sender, the codewords;
//    - the same at 44.1 kHz (the resampler);
//    - nfm (8 kHz) and wfm (24 kHz) frames heard at 48 kHz; the inputs each
//      profile asks for;
//    - noise alone gives nothing; NaN / Inf samples and absurd rates;
//    - Kind::Mtx made, named, parsed; the profile names; reset.
//
//  How it fits in
//  --------------
//  `make test` builds it with libtuiradio-decoders and libmtx.
// ============================================================================
#include "../src/decoders/Ax25Encoders.h"
#include "../src/decoders/Decoder.h"
#include "../src/decoders/Mtx.h"
#include "../src/dsp/Filters.h"

#include <cmath>
#include <cstdio>
#include <deque>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include "mtx/link.hpp"
#include "mtx/modem.hpp"

namespace {

int g_failures = 0, g_checks = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    std::fflush(stdout);
}

std::vector<std::uint8_t> bytes(std::size_t n, unsigned seed) {
    std::mt19937 rng(seed);
    std::vector<std::uint8_t> v(n);
    for (std::size_t i = 0; i < n; ++i) v[i] = static_cast<std::uint8_t>(rng());
    return v;
}

// One MTX frame of `mode` carrying `payload`, at the profile's rate, after `lead` seconds of silence.
void addFrame(const mtx::Profile& p, int mode, const std::vector<std::uint8_t>& payload, int seq, double lead, std::vector<float>& air) {
    mtx::Modulator mod(p);
    std::vector<float> a;
    if (!mod.modulate(mode, payload, static_cast<std::uint8_t>(seq), a)) return;
    air.resize(air.size() + static_cast<std::size_t>(lead * p.fs), 0.0f);
    air.insert(air.end(), a.begin(), a.end());
}

// The profile-rate audio as a receiver would give it: resampled to `rate`, noise for `snrDb` in 2500 Hz.
std::vector<float> asHeard(const std::vector<float>& a, double fs, double rate, double snrDb, unsigned seed) {
    dsp::detail::Resampler rs;
    rs.setup(fs, rate, std::min(fs, rate) * 0.45, std::min(fs, rate) * 0.5, 60);
    std::vector<float> in(a), out(rs.maxOutput(a.size()) + 1);
    out.resize(rs.process(&in[0], 0, in.size(), &out[0], 0));
    double p = 0;
    std::size_t on = 0;
    for (std::size_t i = 0; i < out.size(); ++i)
        if (out[i] != 0) p += static_cast<double>(out[i]) * out[i], ++on;
    p = on ? p / on : 0;
    std::mt19937 rng(seed);
    std::normal_distribution<double> g(0, std::sqrt(p * (rate / 2) / (2500.0 * std::pow(10.0, snrDb / 10))));
    for (std::size_t i = 0; i < out.size(); ++i) out[i] += static_cast<float>(g(rng));
    return out;
}

void feed(dec::MtxDecoder& d, const std::vector<float>& a, double rate) {
    const std::size_t block = static_cast<std::size_t>(rate * 0.02);
    for (std::size_t at = 0; at < a.size(); at += block) d.process(&a[at], std::min(block, a.size() - at), rate);
}

}  // namespace

int main() {
    // ---------------------------------------------------------- names
    {
        dec::MtxDecoder d;
        check(d.profile() == "ssb" && dec::mtxProfiles().size() == 3, "default profile ssb; three profiles", d.profile());
        check(!d.setProfile("nope") && d.setProfile("wfm") && d.profile() == "wfm" && d.setProfile("ssb"), "setProfile: known names only");
        std::unique_ptr<dec::Decoder> made = dec::makeDecoder(dec::Kind::Mtx);
        dec::Kind k, k2;
        check(made && made->kind() == dec::Kind::Mtx && dec::parseKind("mtx", k) && k == dec::Kind::Mtx && std::string(dec::kindName(k)) == "MTX" &&
                  std::string(dec::kindTitle(k)) == "MTX" && dec::parseKind("multitone", k2) && k2 == dec::Kind::Mtx,
              "Kind::Mtx: made, named, parsed");
        const dec::InputSpec hf = dec::inputFor(dec::Kind::Mtx, 14.1e6), vhf = dec::inputFor(dec::Kind::Mtx, 145e6);
        check(!hf.iq && hf.mode == dsp::Mode::USB && vhf.mode == dsp::Mode::NFM, "inputFor: USB below 30 MHz, NFM above");
        d.setProfile("wfm");
        const dec::InputSpec w = d.input(433e6);
        d.setProfile("nfm");
        const dec::InputSpec n = d.input(433e6);
        check(w.mode == dsp::Mode::NFM && w.filterHz == 25000 && n.mode == dsp::Mode::NFM && n.filterHz == 12500, "input(): nfm 12.5 kHz, wfm 25 kHz");
    }
    // ---------------------------------------------------------- ssb: a link frame and a test frame
    const mtx::Profile& ssb = *mtx::find_profile("ssb");
    std::vector<float> air;
    const std::vector<unsigned char> ui = dec::ax25UiFrame("N0CALL-1", "APRS", std::vector<std::string>(1, "WIDE1-1"), ">MTX link test");
    {
        std::deque<std::vector<std::uint8_t> > q;
        q.push_back(std::vector<std::uint8_t>(ui.begin(), ui.end()));
        q.push_back(bytes(200, 1));
        mtx::LinkReport rep;
        rep.from = 7;
        rep.heard.push_back(std::make_pair(static_cast<std::uint16_t>(3), 18.5));
        const std::vector<std::uint8_t> link = mtx::pack_frames(q, mtx::bytes_for_seconds(ssb, 6, 2.0), &rep);
        addFrame(ssb, 6, link, 7, 1.0, air);
        std::string t = "MTX TEST DE N0CALL ssb QPSK-1/2 #1\n";
        std::vector<std::uint8_t> test(t.begin(), t.end());
        const std::vector<std::uint8_t> rest = bytes(mtx::bytes_for_seconds(ssb, 4, 2.0) - test.size(), 2);
        test.insert(test.end(), rest.begin(), rest.end());
        addFrame(ssb, 4, test, 1, 1.0, air);
        air.resize(air.size() + 2 * ssb.fs, 0.0f);
    }
    {
        dec::MtxDecoder d;
        feed(d, asHeard(air, ssb.fs, 48000, 25, 3), 48000);
        std::vector<dec::MtxFrameInfo> f;
        d.takeFrames(f);
        std::string text;
        d.takeText(text);
        check(f.size() == 2, "ssb 48 kHz, 25 dB: both frames", std::to_string(f.size()) + "\n" + text);
        if (f.size() == 2) {
            check(f[0].mode == 6 && f[0].sender == 7 && f[0].codewordsOk == f[0].codewords && f[0].reportFrom == 7 && f[0].linkFrames == 2,
                  "the link frame: mode, sender, every codeword, the report, two link frames");
            check(f[1].mode == 4 && f[1].test && f[1].testId == "MTX TEST DE N0CALL ssb QPSK-1/2 #1", "the test frame: its ID line", f[1].testId);
            check(f[0].snrDb > 18 && f[0].snrDb < 32, "SNR near 25 dB", std::to_string(f[0].snrDb));
        }
        check(text.find("link report from 7: hears 3 at 18.5 dB") != std::string::npos, "text: the link report", text.substr(0, 600));
        check(text.find("AX.25: N0CALL-1>APRS") != std::string::npos && text.find("MTX link test") != std::string::npos, "text: the AX.25 frame's monitor line");
        check(text.find("test pattern: MTX TEST DE N0CALL") != std::string::npos, "text: the test pattern");
        check(d.frameCount() == 2 && d.linkFrameCount() == 2 && d.status().info.find("MTX ssb") != std::string::npos, "counts and status", d.status().info);
        d.reset();
        check(d.frameCount() == 0 && d.profile() == "ssb", "reset: forgets, keeps the profile");
    }
    {
        dec::MtxDecoder d;
        feed(d, asHeard(air, ssb.fs, 44100, 25, 4), 44100);
        std::vector<dec::MtxFrameInfo> f;
        d.takeFrames(f);
        check(f.size() == 2 && f[0].linkFrames == 2 && f[1].test, "ssb 44.1 kHz: the same two frames", std::to_string(f.size()));
    }
    // ---------------------------------------------------------- nfm and wfm
    const char* const fm[2] = {"nfm", "wfm"};
    for (int i = 0; i < 2; ++i) {
        const mtx::Profile& p = *mtx::find_profile(fm[i]);
        std::vector<float> a;
        addFrame(p, 8, bytes(mtx::bytes_for_seconds(p, 8, 2.0), 10 + i), 2, 0.5, a);
        a.resize(a.size() + 2 * p.fs, 0.0f);
        dec::MtxDecoder d;
        d.setProfile(fm[i]);
        feed(d, asHeard(a, p.fs, 48000, 30, 5 + i), 48000);
        std::vector<dec::MtxFrameInfo> f;
        d.takeFrames(f);
        check(f.size() == 1 && f[0].mode == 8 && f[0].codewordsOk == f[0].codewords, std::string(fm[i]) + " at 48 kHz, 30 dB: a 64QAM-2/3 frame, every codeword",
              f.empty() ? "nothing" : std::to_string(f[0].codewordsOk) + "/" + std::to_string(f[0].codewords));
    }
    // ---------------------------------------------------------- noise, bad input
    {
        dec::MtxDecoder d;
        std::vector<float> noise(48000 * 6);
        std::mt19937 rng(9);
        std::normal_distribution<double> g(0, 0.1);
        for (std::size_t i = 0; i < noise.size(); ++i) noise[i] = static_cast<float>(g(rng));
        feed(d, noise, 48000);
        check(d.frameCount() == 0, "noise alone: no frame");
        std::vector<float> bad(4800, std::numeric_limits<float>::quiet_NaN());
        bad[10] = std::numeric_limits<float>::infinity();
        d.process(&bad[0], bad.size(), 48000);
        d.process(&bad[0], bad.size(), 0);
        d.process(&bad[0], bad.size(), -5);
        d.process(&bad[0], bad.size(), std::numeric_limits<double>::quiet_NaN());
        d.process(0, 100, 48000);
        d.reset();
        feed(d, asHeard(air, ssb.fs, 48000, 25, 3), 48000);
        check(d.frameCount() == 2, "NaN, Inf and absurd rates do no harm: the frames still decode after a reset");
    }
    std::printf("%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
