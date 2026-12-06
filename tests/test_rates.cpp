// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_rates.cpp
//
//  What this test checks
//  ---------------------
//  Every decoder with a demo station works whatever the receiver's sample
//  rate: an RTL-SDR's 2.048 MS/s and a HackRF's 20 MS/s.  The whole chain as
//  the program runs it: the demo band (made at that rate, as fast as the
//  Radio takes it, not in real time) -> Radio (the stick placed as the
//  interface places it, DecoderPlan) -> Receiver or the IQ -> the decoder.
//  Each case runs until its station's text is decoded (or a time limit).
//
//  The slot-based modes (FT8, FT4, WSPR) and the time signals follow the
//  computer's clock, which a faster-than-real-time band would break: they
//  are checked at 20 MS/s live (`--demo -r 20M`), see spec.md.
//
//      bin/test_rates            every case at both rates
//      bin/test_rates NAME       one case (cw, rtty, psk31 ...)
// ============================================================================
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "app/DecoderPlan.h"
#include "app/Radio.h"
#include "app/Source.h"
#include "audio/AudioOutput.h"
#include "decoders/Decoder.h"

namespace {

int g_checks = 0, g_failures = 0;
void check(bool ok, const std::string& what, const std::string& detail = std::string()) {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", what.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    std::fflush(stdout);
}

std::string compact(const std::string& s) {
    std::string o;
    for (std::size_t i = 0; i < s.size(); ++i)
        if (s[i] != ' ' && s[i] != '\n' && s[i] != '\r') o += s[i];
    return o;
}

struct Case {
    const char* name;
    const char* decoder;  // as --decoder
    double hz;            // the station
    const char* marker;   // in the decoded text (spaces removed); "" = locked status
    double seconds;       // wall-clock limit at 20 MS/s
};

// One case at one rate: the text (or the status) shows the station.
void run(const Case& c, double rate) {
    using namespace app;
    dec::Kind kind;
    if (!dec::parseKind(c.decoder, kind)) {
        check(false, std::string(c.name) + ": decoder name");
        return;
    }
    Radio radio(makeDemoSource(rate, c.hz, false), audio::AudioOutput::createNull());
    RadioSettings rs;
    rs.frequency = c.hz;
    std::string error;
    if (!radio.start(rs, error)) {
        check(false, std::string(c.name) + ": the demo band", error);
        return;
    }
    DecoderPlan plan = planDecoder(kind, radio.settings().frequency);
    radio.setMode(plan.mode);
    if (plan.bandwidth > 0) radio.setBandwidth(plan.bandwidth);
    radio.setDecoderShift(plan.shift);
    radio.setCenterOnDial(plan.centerOnDial);
    radio.setDecoder(true, kind, plan.setup);

    const std::string want = compact(c.marker);
    std::string text, all;
    bool found = false;
    Snapshot sn;
    unsigned behind = 0;
    double rateSeen = 0;
    const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    double elapsed = 0;
    const double limit = c.seconds * (rate > 5e6 ? 1.0 : 0.5);
    while (!found && elapsed < limit) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        text.clear();
        radio.takeDecoderText(text);
        all += text;
        radio.snapshot(sn);
        behind = sn.decoderBlocksDropped;
        rateSeen = std::max(rateSeen, sn.sampleRateMeasured);
        found = want.empty() ? sn.decoder.locked : compact(all).find(want) != std::string::npos;
    }
    radio.stop();
    char what[200], detail[300];
    std::snprintf(what, sizeof what, "%-7s at %6.3f MS/s: %s", c.name, rate / 1e6, want.empty() ? "locked" : c.marker);
    std::string last = all.size() > 120 ? all.substr(all.size() - 120) : all;
    for (std::size_t i = 0; i < last.size(); ++i)
        if (last[i] == '\n') last[i] = '|';
    std::snprintf(detail, sizeof detail, "%.1f s, up to %.1f MS/s, decoder behind %u; %s: %s", elapsed, rateSeen / 1e6, behind,
                  sn.decoder.info.c_str(), last.c_str());
    check(found, what, detail);
}

}  // namespace

int main(int argc, char** argv) {
    static const Case kCases[] = {
        {"cw", "cw", 7275000, "TUIRADIO", 40},
        {"rtty", "rtty", 7312000, "TUIRADIO", 40},
        {"rtty50", "rtty", 7355000, "WEATHER BULLETIN", 40},
        {"psk31", "psk", 14071000, "de TUIRADIO", 50},
        {"psk63", "psk", 7042500, "quick brown", 50},
        {"navtex", "navtex", 518000, "Navigational warning", 80},
        {"dsc", "dsc", 8414500, "232123456", 60},
        {"ax25", "ax25", 144800000, "OFFgrid-SDR demo", 40},
        {"acars", "acars", 131550000, "G-OFFG", 40},
        {"vdl2", "vdl2", 136975000, "G-OFFG", 40},
        {"ais", "ais", 161975000, "235012345", 40},
        {"adsb", "adsb", 1090000000, "KLM65T", 40},
        {"hell", "hell", 14063500, "", 40},
        {"speedx", "speedx", 14110000, "CALL from N1TUI", 40},
        {"drm", "drm", 11700000, "", 60},
        {"dab", "dab", 223936000, "TUIRadio Classic", 60},
        {"isdbt", "isdbt", 473e6 + 1e6 / 7, "", 60},
    };
    const double rates[] = {2048000, 20000000};
    for (std::size_t i = 0; i < sizeof kCases / sizeof kCases[0]; ++i) {
        if (argc > 1 && std::strcmp(argv[1], kCases[i].name) != 0) continue;
        for (std::size_t r = 0; r < 2; ++r) run(kCases[i], rates[r]);
    }
    std::printf("%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
