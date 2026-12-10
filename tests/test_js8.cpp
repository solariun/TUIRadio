// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_js8.cpp
//
//  What this file does
//  -------------------
//  The JS8 modem (Js8Modem.h) and decoder (Js8.h):
//    - the CRC-12, the generator against the sparse checks, tone layout,
//      every 12-character frame through the information bits and back;
//    - belief propagation corrects noise; the frame comes back from audio
//      in every submode, with its frequency, time and SNR;
//    - weak signals: a fraction decoded near each submode's threshold;
//    - Js8Decoder fed audio as a sound card would give it (48 kHz, with
//      timestamps): a CQ, a heartbeat and a directed multi-frame message
//      from buildFrames() on their UTC periods, two speeds at once; the
//      assembled messages, stations (grid, distance), band activity, text;
//    - noise, silence, NaN and odd rates decode nothing and do not crash.
// ============================================================================
#include "../src/decoders/Decoder.h"
#include "../src/decoders/Js8.h"
#include "../src/decoders/Js8Message.h"
#include "../src/decoders/Js8Modem.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace {

int g_failures = 0, g_checks = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    std::fflush(stdout);
}

std::string str(const char* f, double v) {
    char b[96];
    std::snprintf(b, sizeof b, f, v);
    return b;
}

using namespace dec::js8;

// Gaussian noise of unit power per sample; a tone's amplitude for an SNR in 2500 Hz at rate fs.
double amplitudeFor(double snrDb, double fs) { return std::sqrt(2 * std::pow(10, snrDb / 10) * 2500 / (fs / 2)); }

void testCode() {
    // CRC: a known frame packs, a flipped bit is caught
    u8 b[11];
    check(packInfo("KN4CRDabc+-1", 3, b), "packInfo: a frame of the alphabet");
    check(!packInfo("KN4CRD abc+1", 3, b) && !packInfo("SHORT", 0, b), "packInfo: a space or a short frame refused");
    packInfo("KN4CRDabc+-1", 3, b);
    u8 info[kK];
    for (int i = 0; i < kK; ++i) info[i] = static_cast<u8>((b[i / 8] >> (7 - i % 8)) & 1);
    std::string f;
    int t = -1;
    check(unpackInfo(info, f, t) && f == "KN4CRDabc+-1" && t == 3, "unpackInfo: frame and type back", f);
    int caught = 0;
    for (int i = 0; i < kK; ++i) {
        info[i] ^= 1;
        caught += !unpackInfo(info, f, t);
        info[i] ^= 1;
    }
    check(caught == kK, "CRC-12: every single bit error caught", str("%.0f", caught));
    // the generator satisfies the sparse checks; every frame of random characters
    std::mt19937 rng(3);
    int good = 0, roundTrip = 0;
    for (int k = 0; k < 200; ++k) {
        std::string fr;
        for (int i = 0; i < 12; ++i) fr += alphabetChar(static_cast<int>(rng() % 64));
        const int b3 = static_cast<int>(rng() % 8);
        packInfo(fr, b3, b);
        for (int i = 0; i < kK; ++i) info[i] = static_cast<u8>((b[i / 8] >> (7 - i % 8)) & 1);
        u8 cw[kN];
        ldpcEncode(info, cw);
        good += ldpcCheck(cw) == 0;
        std::string back;
        int bb = -1;
        roundTrip += unpackInfo(cw + kK, back, bb) && back == fr && bb == b3;
    }
    check(good == 200, "LDPC: 200 codewords satisfy all 87 checks");
    check(roundTrip == 200, "200 random frames through the codeword and back");
    // tones: the Costas blocks where they belong, 3 bits a symbol
    u8 tones[kSymbols];
    encodeTones("0123456789AB", 1, Submode::Normal, tones);
    bool cs = true;
    for (int g = 0; g < 3; ++g)
        for (int k = 0; k < 7; ++k) cs = cs && tones[36 * g + k] == costas(Submode::Normal, g)[k];
    check(cs && costas(Submode::Normal, 0)[0] == 4, "Normal: the original Costas array (4 2 5 6 1 3 0) at 0, 36, 72");
    encodeTones("0123456789AB", 1, Submode::Fast, tones);
    check(tones[0] == 0 && tones[36] == 1 && tones[72] == 2, "Fast: the three modified arrays");
    bool range = true;
    for (int s = 0; s < kSymbols; ++s) range = range && tones[s] < 8;
    check(range, "tones 0-7");
    // belief propagation: a codeword with noisy likelihoods
    packInfo("HELLOworld12", 0, b);
    for (int i = 0; i < kK; ++i) info[i] = static_cast<u8>((b[i / 8] >> (7 - i % 8)) & 1);
    u8 cw[kN], out[kN];
    ldpcEncode(info, cw);
    std::normal_distribution<float> g(0, 1);
    float llr[kN];
    int flipped = 0;
    for (int i = 0; i < kN; ++i) {
        llr[i] = (cw[i] ? 1.f : -1.f) * 2.0f + 1.6f * g(rng);
        flipped += (llr[i] > 0) != (cw[i] != 0);
    }
    check(bpDecode(llr, 40, out) && std::equal(out, out + kN, cw), "belief propagation corrects " + str("%.0f", flipped) + " wrong bits");
    for (int i = 0; i < kN; ++i) llr[i] = g(rng);
    check(!bpDecode(llr, 40, out) || !unpackInfo(out + kK, f, t), "noise: no frame");
}

void testModem() {
    std::mt19937 rng(11);
    std::normal_distribution<float> g(0, 1);
    const char* frames[2] = {"KN4CRDabc+-1", "0123456789AB"};
    for (int mi = 0; mi < kSubmodes; ++mi) {
        const Submode m = static_cast<Submode>(mi);
        const SubmodeInfo& I = submodeInfo(m);
        const double fs = I.sampleRate;
        std::vector<float> x(static_cast<std::size_t>((I.period + 1.4) * fs), 0.f);
        const double f0[2] = {812.5, 1907.0};
        for (int k = 0; k < 2; ++k) {
            std::vector<float> s;
            synthesize(frames[k], k + 1, m, f0[k], fs, amplitudeFor(-8 - 4 * k, fs), s);
            const std::size_t off = static_cast<std::size_t>((1.0 + I.startDelay + 0.05 * k) * fs);
            for (std::size_t i = 0; i < s.size() && off + i < x.size(); ++i) x[off + i] += s[i];
        }
        for (std::size_t i = 0; i < x.size(); ++i) x[i] += g(rng);
        Engine e;
        DecodeOptions o;
        std::vector<Decode> out;
        e.decode(m, &x[0], x.size(), o, out);
        int got = 0;
        double worstF = 0, worstT = 0, worstS = 0;
        for (std::size_t i = 0; i < out.size(); ++i)
            for (int k = 0; k < 2; ++k)
                if (out[i].frame == frames[k] && out[i].bits3 == k + 1) {
                    ++got;
                    worstF = std::max(worstF, std::fabs(out[i].freq - f0[k]));
                    worstT = std::max(worstT, std::fabs(out[i].start / fs - (1.0 + I.startDelay + 0.05 * k)));
                    worstS = std::max(worstS, std::fabs(out[i].snr - (-8 - 4 * k)));
                }
        check(got == 2 && out.size() == 2, std::string(I.name) + ": two signals decoded, nothing else",
              str("%.0f decodes", static_cast<double>(out.size())));
        check(worstF < I.toneSpacing / 8 && worstT < I.symbolSeconds / 16 && worstS <= 2.5,
              std::string(I.name) + ": frequency, time and SNR right",
              str("%.2f Hz", worstF) + str(", %.4f s", worstT) + str(", SNR off %.0f dB", worstS));
    }
    // weak signals: at about each submode's threshold, some get through (and the strong margin is clean)
    const int thresholds[kSubmodes] = {-19, -16, -13, -22};
    for (int mi = 0; mi < kSubmodes; ++mi) {
        const Submode m = static_cast<Submode>(mi);
        const SubmodeInfo& I = submodeInfo(m);
        const double fs = I.sampleRate;
        int got = 0;
        for (int trial = 0; trial < 4; ++trial) {
            std::vector<float> x(static_cast<std::size_t>((I.period + 1.4) * fs), 0.f), s;
            synthesize(frames[0], 0, m, 1000 + 53 * trial, fs, amplitudeFor(thresholds[mi], fs), s);
            const std::size_t off = static_cast<std::size_t>((1.0 + I.startDelay) * fs);
            for (std::size_t i = 0; i < s.size(); ++i) x[off + i] += s[i];
            for (std::size_t i = 0; i < x.size(); ++i) x[i] += g(rng);
            Engine e;
            std::vector<Decode> out;
            e.decode(m, &x[0], x.size(), DecodeOptions(), out);
            for (std::size_t i = 0; i < out.size(); ++i) got += out[i].frame == frames[0];
        }
        check(got >= 3, std::string(I.name) + str(": at %.0f dB, at least 3 of 4", thresholds[mi]), str("%.0f", got));
    }
    // noise only: nothing (false decodes would show as garbage frames on the air)
    int falses = 0;
    for (int mi = 0; mi < kSubmodes; ++mi) {
        const SubmodeInfo& I = submodeInfo(static_cast<Submode>(mi));
        for (int trial = 0; trial < 3; ++trial) {
            std::vector<float> x(static_cast<std::size_t>((I.period + 1.4) * I.sampleRate));
            for (std::size_t i = 0; i < x.size(); ++i) x[i] = g(rng);
            Engine e;
            std::vector<Decode> out;
            e.decode(static_cast<Submode>(mi), &x[0], x.size(), DecodeOptions(), out);
            falses += static_cast<int>(out.size());
        }
    }
    check(falses == 0, "noise only, every submode, 12 periods: no decodes", str("%.0f", falses));
}

// Audio at 48 kHz from start (UTC seconds) for `seconds`, with transmissions placed on their periods.
struct Air {
    double start, rate;
    std::vector<float> x;
    Air(double t0, double seconds, double r) : start(t0), rate(r), x(static_cast<std::size_t>(seconds * r), 0.f) {}
    void send(const std::vector<std::pair<std::string, int> >& frames, Submode m, double firstPeriod, double f0, double snr) {
        const SubmodeInfo& I = submodeInfo(m);
        for (std::size_t k = 0; k < frames.size(); ++k) {
            std::vector<float> s;
            synthesize(frames[k].first, frames[k].second, m, f0, rate, amplitudeFor(snr, rate), s);
            const double t = firstPeriod + k * I.period + I.startDelay;
            const long off = static_cast<long>((t - start) * rate);
            for (std::size_t i = 0; i < s.size(); ++i)
                if (off + static_cast<long>(i) >= 0 && off + i < x.size()) x[static_cast<std::size_t>(off) + i] += s[i];
        }
    }
};

void testDecoder() {
    const double t0 = 1796860800.0 - 2.3;   // a little before 00:00:00 UTC, on a 30 s boundary
    const double rate = 48000;
    Air air(t0, 100, rate);
    // a CQ and a heartbeat (one frame each), a directed message over several frames (Normal), and a
    // directed query in Turbo at the same time
    std::vector<std::pair<std::string, int> > cq = buildFrames("K1ABC", "FN42", "CQ CQ CQ FN42");
    std::vector<std::pair<std::string, int> > hb = buildFrames("W2XYZ", "EM73", "@HB HEARTBEAT EM73");
    std::vector<std::pair<std::string, int> > msg =
        buildFrames("PY2GUS", "GG66", "K1ABC HELLO FROM BRAZIL, THE BAND IS OPEN TONIGHT");
    std::vector<std::pair<std::string, int> > q = buildFrames("DL1TST", "JO62", "W2XYZ SNR?");
    check(!cq.empty() && !hb.empty() && msg.size() >= 3 && !q.empty(), "buildFrames: the four messages",
          str("message frames %.0f", static_cast<double>(msg.size())));
    air.send(cq, Submode::Normal, 1796860800.0, 1000, -10);
    air.send(hb, Submode::Normal, 1796860800.0, 1500, -14);
    air.send(msg, Submode::Normal, 1796860815.0, 2100, -8);
    air.send(q, Submode::Turbo, 1796860806.0, 600, -6);
    std::mt19937 rng(5);
    std::normal_distribution<float> g(0, 0.05f);
    for (std::size_t i = 0; i < air.x.size(); ++i) air.x[i] += g(rng);

    dec::Js8Decoder d;
    d.setMyCall("K1ABC");
    d.setHome("JO22");
    std::string text, all;
    const std::size_t block = 1024;
    for (std::size_t o = 0; o < air.x.size(); o += block) {
        d.setTimestamp(t0 + o / rate);
        d.process(&air.x[o], std::min(block, air.x.size() - o), rate);
        d.takeText(text);
        all += text;
    }
    std::shared_ptr<const dec::Js8View> v = d.view();
    check(v && v->frames >= cq.size() + hb.size() + msg.size() + q.size(), "every frame heard",
          str("%.0f frames", v ? static_cast<double>(v->frames) : 0));
    bool sawCq = false, sawHb = false, sawMsg = false, sawQ = false, toMe = false;
    for (std::size_t i = 0; v && i < v->messages.size(); ++i) {
        const dec::Js8Message& m = v->messages[i];
        if (m.from == "K1ABC" && m.text.find("CQ") != std::string::npos) sawCq = true;
        if (m.from == "W2XYZ" && m.text.find("HEARTBEAT") != std::string::npos) sawHb = true;
        if (m.from == "PY2GUS" && m.to == "K1ABC" && m.complete && m.text.find("HELLO FROM BRAZIL, THE BAND IS OPEN TONIGHT") != std::string::npos) {
            sawMsg = true;
            toMe = m.toMe;
        }
        if (m.from == "DL1TST" && m.to == "W2XYZ" && m.submode == Submode::Turbo) sawQ = true;
    }
    check(sawCq, "a CQ from K1ABC");
    check(sawHb, "a heartbeat from W2XYZ");
    check(sawMsg, "the directed message, put together from its frames, complete");
    check(toMe, "... marked as to me (K1ABC)");
    check(sawQ, "a Turbo query at the same time, DL1TST to W2XYZ");
    bool grid = false, dist = false;
    for (std::size_t i = 0; v && i < v->stations.size(); ++i)
        if (v->stations[i].call == "W2XYZ") {
            grid = v->stations[i].grid == "EM73";
            dist = v->stations[i].distanceKm > 6000 && v->stations[i].distanceKm < 8000;
        }
    check(grid && dist, "stations: W2XYZ in EM73, about 7000 km from JO22");
    check(v && v->activity.size() >= 4, "band activity at four offsets", str("%.0f", v ? static_cast<double>(v->activity.size()) : 0));
    check(all.find("PY2GUS \xE2\x86\x92 K1ABC: ") != std::string::npos, "the text has the assembled message line");
    dec::Status s = d.status();
    check(s.mode == "JS8" && s.characters == v->frames, "status", s.info);
}

void testRobust() {
    dec::Js8Decoder d;
    std::vector<float> x(48000, 0.f);
    for (int k = 0; k < 40; ++k) d.process(&x[0], x.size(), 48000);   // 40 s of silence
    std::vector<float> bad(12000, std::numeric_limits<float>::quiet_NaN());
    d.process(&bad[0], bad.size(), 12000);                           // NaN, and a rate change
    d.process(&x[0], 100, std::numeric_limits<double>::infinity());  // nonsense rate: ignored
    d.process(0, 100, 48000);
    std::string t;
    d.takeText(t);
    check(d.view() && d.view()->frames == 0 && t.empty(), "silence, NaN, odd rates: nothing, no crash");
    // garbage frames still unpack to something printable, or nothing
    std::mt19937 rng(9);
    int ok = 0;
    for (int k = 0; k < 2000; ++k) {
        std::string fr;
        for (int i = 0; i < 12; ++i) fr += alphabetChar(static_cast<int>(rng() % 64));
        dec::Js8Heard h;
        h.time = 1796860800.0 + k;
        unpackFrame(fr, static_cast<int>(rng() % 8), h.frame);
        d.addHeard(h);
        ok += !h.frame.text.empty();
    }
    std::shared_ptr<const dec::Js8View> v = d.view();
    int unsafe = 0;
    for (std::size_t i = 0; i < v->messages.size(); ++i) unsafe += dec::safeText(v->messages[i].text) != v->messages[i].text;
    for (std::size_t i = 0; i < v->activity.size(); ++i) unsafe += dec::safeText(v->activity[i].text) != v->activity[i].text;
    d.takeText(t);
    unsafe += dec::safeText(t, true) != t;
    check(ok == 2000 && unsafe == 0 && !v->messages.empty(), "2000 random frames through the assembly: every text printable",
          str("%.0f unsafe", unsafe));
}

}  // namespace

int main() {
    testCode();
    testModem();
    testDecoder();
    testRobust();
    std::printf("%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
