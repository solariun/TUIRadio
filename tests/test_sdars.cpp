// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_sdars.cpp
//  Layer:  Tests (Library libtuiradio-decoders: Sdars)
//
//  What this file does
//  -------------------
//  Self-checking tests of the satellite radio carrier detector on synthetic
//  carriers (SdarsEncoders.h).  PASS / FAIL per check, nonzero exit on
//  failure:
//    - both formats (3.7584 and 1.64 MBd) at several levels and offsets:
//      found, MER, offset, symbol clock and constellation against the truth;
//    - the control with random phases stays empty;
//    - nothing found in noise, a plain carrier, QPSK of another symbol rate,
//      OFDM; two carriers beside each other told apart;
//    - the decoder: found and lost lines, status, a wrong rate, retuning,
//      reset, samples that are no numbers, its thread (busy, joined).
//
//  Contributing
//  ------------
//  Deterministic (fixed seeds) but for the thread test, which waits.
//  Synthetic signals only: nothing here was received from the air.
// ============================================================================
#include "decoders/Sdars.h"
#include "decoders/SdarsEncoders.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using dec::sdars::Cf;
using dec::enc::SdarsCarrier;

namespace {

int g_failures = 0, g_checks = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    std::fflush(stdout);
}
std::string str(const char* f, double a, double b = 0, double c = 0, double d = 0) {
    char t[200];
    std::snprintf(t, sizeof t, f, a, b, c, d);
    return t;
}

const std::size_t kBlock = static_cast<std::size_t>(dec::sdars::kBlockSeconds * dec::sdars::kRate);
const double kXm1a = 2333.465e6, kXm2a = 2335.305e6, kSirius1 = 2322.293e6;
const double kXmRate = 1.64e6, kSiriusRate = 3.7584e6;

double noiseFor(double symbolRate, double esN0Db) { return std::sqrt(dec::sdars::kRate / symbolRate / std::pow(10, esN0Db / 10)); }

// n samples of one carrier at its listed place, `offset` off.
std::vector<Cf> carrier(double symbolRate, double rolloff, double offset, double esN0Db, unsigned seed, double ppm = 0, std::size_t n = kBlock) {
    return dec::enc::sdarsIq(std::vector<SdarsCarrier>(1, SdarsCarrier(offset, symbolRate, rolloff, 1)), n, dec::sdars::kRate, noiseFor(symbolRate, esN0Db), seed, ppm);
}

void testMeasures() {
    dec::sdars::Analyser a;
    struct Case {
        double hz, rate, rolloff, offset, level, ppm;
    };
    const Case kCases[] = {{kXm1a, kXmRate, 0.15, 1500, 20, 0},       {kXm1a, kXmRate, 0.15, -58000, 12, 25},   {kXm1a, kXmRate, 0.15, 7000, 9, -20},
                           {kSirius1, kSiriusRate, 0.10, -1500, 20, 0}, {kSirius1, kSiriusRate, 0.10, 58000, 12, -25}, {kSirius1, kSiriusRate, 0.10, 100, 9, 10}};
    double control = 0;
    for (std::size_t i = 0; i < sizeof kCases / sizeof kCases[0]; ++i) {
        const Case& c = kCases[i];
        const std::vector<Cf> iq = carrier(c.rate, c.rolloff, c.offset, c.level, 11 + static_cast<unsigned>(i), c.ppm);
        const std::vector<dec::sdars::Measurement> v = a.analyse(&iq[0], iq.size(), c.hz);
        if (v.empty()) {
            check(false, "the listed carrier is looked for");
            continue;
        }
        const dec::sdars::Measurement& m = v[0];
        // A receiver clock that runs fast sees fewer symbols a second.
        check(m.found && std::fabs(m.merDb - c.level) < 0.5 && std::fabs(m.offsetHz - c.offset) < 10 && std::fabs(m.clockPpm + c.ppm) < 0.5,
              m.name + str(" at %.0f dB, %+.0f Hz, %+.0f ppm", c.level, c.offset, c.ppm),
              str("MER %.2f dB, %+.1f Hz, %+.2f ppm", m.merDb, m.offsetHz, m.clockPpm) + str(", lines %.0f and %.0f", m.symbolLine, m.fourthLine));
        control = std::max(control, std::max(m.controlSymbol, m.controlFourth));
        std::size_t right = 0;
        for (std::size_t k = 0; k < m.points.size(); ++k)
            right += std::fabs(std::fabs(m.points[k].real()) - 0.7071f) < 0.7071f && std::fabs(std::fabs(m.points[k].imag()) - 0.7071f) < 0.7071f;
        if (i == 0)
            check(m.points.size() > 400 && right == m.points.size() && m.symbolShape.size() % 2 == 1 && m.fourthShape.size() % 2 == 1 &&
                      m.symbolShape[m.symbolShape.size() / 2] > 100 && m.fourthShape[m.fourthShape.size() / 2] > 100,
                  "constellation points upright, the lines in the middle", str("%.0f points", static_cast<double>(m.points.size())));
    }
    check(control < 9, "random phases: both lines gone", str("at most %.1f standard deviations", control));

    int found = 0;
    for (unsigned s = 0; s < 6; ++s) {
        const std::vector<Cf> x = carrier(kXmRate, 0.15, 3000, 0, 40 + s), y = carrier(kSiriusRate, 0.10, 3000, 0, 50 + s);
        found += a.analyse(&x[0], x.size(), kXm1a)[0].found;
        found += a.analyse(&y[0], y.size(), kSirius1)[0].found;
    }
    check(found == 12, "Es/N0 0 dB is still found", str("%.0f of 12", found));

    // XM 1A and 2A side by side, one much weaker.
    std::vector<SdarsCarrier> two;
    two.push_back(SdarsCarrier(4000, kXmRate, 0.15, 1));
    two.push_back(SdarsCarrier(kXm2a - kXm1a + 4000, kXmRate, 0.15, 0.3));
    const std::vector<Cf> iq = dec::enc::sdarsIq(two, kBlock, dec::sdars::kRate, 0.2, 5);
    const std::vector<dec::sdars::Measurement> v = a.analyse(&iq[0], iq.size(), kXm1a);
    check(v.size() == 2 && v[0].found && v[1].found && v[0].merDb > v[1].merDb + 5 && std::fabs(v[1].offsetHz - 4000) < 20, "XM 1A and a weak XM 2A in one block",
          v.size() == 2 ? str("MER %.1f and %.1f dB", v[0].merDb, v[1].merDb) : "");
}

void testNothingThere() {
    dec::sdars::Analyser a;
    double worstSymbol = 0, worstFourth = 0;
    int found = 0;
    const double kPlaces[] = {kSirius1, kXm1a};
    for (unsigned s = 0; s < 30; ++s) {
        const std::vector<Cf> iq = dec::enc::sdarsIq(std::vector<SdarsCarrier>(), kBlock, dec::sdars::kRate, 1, 100 + s);
        const std::vector<dec::sdars::Measurement> v = a.analyse(&iq[0], iq.size(), kPlaces[s % 2]);
        for (std::size_t i = 0; i < v.size(); ++i) {
            found += v[i].found;
            worstSymbol = std::max(worstSymbol, v[i].symbolLine);
            worstFourth = std::max(worstFourth, v[i].fourthLine);
        }
    }
    check(!found, "noise alone: nothing", str("lines at most %.1f and %.1f", worstSymbol, worstFourth));

    std::vector<Cf> iq = dec::enc::sdarsIq(std::vector<SdarsCarrier>(), kBlock, dec::sdars::kRate, 0.5, 7);
    for (std::size_t i = 0; i < iq.size(); ++i) {
        const double w = 2 * 3.14159265358979323846 * std::fmod(12345.6 / dec::sdars::kRate * static_cast<double>(i), 1.0);
        iq[i] += Cf(static_cast<float>(5 * std::cos(w)), static_cast<float>(5 * std::sin(w)));
    }
    found = 0;
    for (int p = 0; p < 2; ++p) {
        const std::vector<dec::sdars::Measurement> v = a.analyse(&iq[0], iq.size(), kPlaces[p]);
        for (std::size_t i = 0; i < v.size(); ++i) found += v[i].found;
    }
    check(!found, "a plain carrier: nothing");

    iq = carrier(1.7e6, 0.15, 0, 20, 8);
    const std::vector<dec::sdars::Measurement> other = a.analyse(&iq[0], iq.size(), kXm1a);
    check(!other[0].found, "QPSK of 1.7 MBd: not XM", str("symbol line %.1f", other[0].symbolLine));

    // OFDM as the terrestrial repeaters send: 512 QPSK carriers, a guard.
    const int kSize = 1024, kGuard = 128;
    dsp::detail::Fft fft(kSize);
    std::vector<Cf> symbol(kSize), air;
    unsigned x = 9;
    while (air.size() < kBlock) {
        for (int k = 0; k < kSize; ++k) {
            x = x * 1664525 + 1013904223;
            symbol[k] = k < 256 || k >= 768 ? Cf(x & 0x10000 ? 1.f : -1.f, x & 0x20000 ? 1.f : -1.f) : Cf();
        }
        fft.forward(&symbol[0]);
        air.insert(air.end(), symbol.end() - kGuard, symbol.end());
        air.insert(air.end(), symbol.begin(), symbol.end());
    }
    found = 0;
    for (int p = 0; p < 2; ++p) {
        const std::vector<dec::sdars::Measurement> v = a.analyse(&air[0], kBlock, kPlaces[p]);
        for (std::size_t i = 0; i < v.size(); ++i) found += v[i].found;
    }
    check(!found, "OFDM: nothing");
    check(a.analyse(&air[0], 1000, kXm1a).empty() && a.analyse(&air[0], kBlock, 100e6).empty(), "too few samples, or no carrier listed: an empty list");
    const std::vector<Cf> silence(kBlock);
    const std::vector<dec::sdars::Measurement> v = a.analyse(&silence[0], kBlock, kXm1a);
    check(!v[0].found && std::isfinite(v[0].symbolLine) && std::isfinite(v[0].fourthLine), "silence: nothing, and finite");
}

void testDecoder() {
    dec::SdarsDecoder d;
    d.setSynchronous(true);
    check(d.kind() == dec::Kind::Sdars && d.wantsIq() && d.view() && d.view()->serial == 0, "a new decoder");
    const std::vector<Cf> on = carrier(kXmRate, 0.15, 2500, 12, 21), off = dec::enc::sdarsIq(std::vector<SdarsCarrier>(), kBlock, dec::sdars::kRate, 1, 22);
    std::string text;
    const std::size_t kPart = 16384;
    for (std::size_t i = 0; i < on.size(); i += kPart) d.processIq(&on[i], std::min(kPart, on.size() - i), dec::sdars::kRate, kXm1a, kXm1a);
    d.takeText(text);
    bool ascii = !text.empty() && text.find('\n') == text.size() - 1;
    for (std::size_t i = 0; i + 1 < text.size(); ++i) ascii = ascii && text[i] >= ' ' && text[i] < 127;
    check(ascii && text.find("found XM 1A 2333.465 MHz") != std::string::npos && text.find("not decoded") != std::string::npos, "one line when found", text.substr(0, text.size() - (text.empty() ? 0 : 1)));
    const dec::Status s = d.status();
    check(s.locked && s.signal && std::fabs(s.snrDb - 12) < 0.5 && s.info.find("encrypted") != std::string::npos, "status", s.info);
    text.clear();
    d.processIq(&on[0], on.size(), dec::sdars::kRate, kXm1a, kXm1a);
    d.takeText(text);
    check(text.empty() && d.view()->serial == 2, "not told twice");
    for (int i = 0; i < 2; ++i) d.processIq(&off[0], off.size(), dec::sdars::kRate, kXm1a, kXm1a);
    d.takeText(text);
    const bool patient = text.empty() && d.status().locked;
    d.processIq(&off[0], off.size(), dec::sdars::kRate, kXm1a, kXm1a);
    d.takeText(text);
    check(patient && text == "SDARS lost XM 1A 2333.465 MHz\n" && !d.status().locked, "lost after three blocks without it");

    d.processIq(&on[0], on.size(), 2.4e6, kXm1a, kXm1a);
    check(d.view()->serial == 5 && d.status().info.find("7.68") != std::string::npos, "another rate: nothing done, and said", d.status().info);
    d.processIq(&on[0], on.size(), dec::sdars::kRate, kXm1a, kXm1a);
    d.processIq(&off[0], 1000, dec::sdars::kRate, kSirius1, kSirius1);
    check(d.view()->serial == 0 && !d.status().locked, "retuned: from the start");
    std::vector<Cf> broken(on);
    for (std::size_t i = 0; i < broken.size(); i += 3) broken[i] = Cf(std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity());
    d.reset();
    d.processIq(&broken[0], broken.size(), dec::sdars::kRate, kXm1a, kXm1a);
    check(d.view()->serial == 1 && std::isfinite(d.view()->carriers[0].symbolLine) && std::isfinite(d.view()->carriers[0].merDb), "samples that are no numbers");
}

void testThread() {
    const std::vector<Cf> on = carrier(kXmRate, 0.15, 2500, 12, 21);
    std::unique_ptr<dec::SdarsDecoder> d(new dec::SdarsDecoder);
    const std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();
    for (int i = 0; i < 40; ++i) d->processIq(&on[0], on.size(), dec::sdars::kRate, kXm1a, kXm1a);  // 2 s of signal at once
    const double fed = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    const double kPatience = 20;
    while (d->view()->serial == 0 && std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count() < kPatience)
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    const std::shared_ptr<const dec::sdars::View> v = d->view();
    check(v->serial >= 1 && v->serial < 9 && v->carriers[0].found && fed < 1, "its own thread; samples dropped while it works",
          str("2 s fed in %.0f ms, a block analysed in %.0f ms", fed * 1e3, v->analysisMs));
    for (int i = 0; i < 20; ++i) {
        d.reset(new dec::SdarsDecoder);
        d->processIq(&on[0], on.size(), dec::sdars::kRate, kXm1a, kXm1a);
        if (i % 2) d->reset();
    }
    d.reset();
    check(true, "ended while at work, twenty times");
}

}  // namespace

int main() {
    testMeasures();
    testNothingThere();
    testDecoder();
    testThread();
    std::printf("%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
