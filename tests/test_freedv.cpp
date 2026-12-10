// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_freedv.cpp
//
//  What this file does
//  -------------------
//  FreeDvDecoder (src/decoders/FreeDv.h) end to end, as the program uses it:
//  speech (codec2's hts1a, 3 s, looped) -> Codec 2 -> the FreeDV modulator
//  (with a callsign in the text channel) -> 48 kHz, a frequency offset and
//  noise -> the decoder -> its 48 kHz speech, compared with Codec 2's own
//  decoding of the same frames:
//    - each mode (1600, 700D, 700E) locks in Auto, names itself, gives the
//      text, and its speech correlates with the reference;
//    - a mode chosen by hand hears only that mode;
//    - noise only: no sync, and silence (squelch on) / the band (off);
//    - the output keeps time with the input (no runaway buffer);
//    - NaN, silence, odd rates, tiny blocks: no crash.
//
//      make UPDATE=0 bin/test_freedv && bin/test_freedv [data directory, default tests/data]
// ============================================================================
#include "../src/codecs/Codec2.h"
#include "../src/decoders/Decoder.h"
#include "../src/decoders/FreeDv.h"
#include "../src/decoders/FreeDvModem.h"
#include "../src/dsp/Filters.h"

#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace {

int g_failures = 0, g_checks = 0;
std::string g_dir = "tests/data";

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

std::vector<short> speechFile() {
    std::vector<short> s;
    FILE* f = std::fopen((g_dir + "/codec2_hts1a.raw").c_str(), "rb");
    if (!f) return s;
    short b[1024];
    std::size_t n;
    while ((n = std::fread(b, sizeof(short), 1024, f)) > 0) s.insert(s.end(), b, b + n);
    std::fclose(f);
    return s;
}

using dec::freedv::Mode;

struct Air {
    std::vector<float> x48;          // what the radio hears, 48 kHz
    std::vector<float> reference8k;  // Codec 2's decoding of the frames sent
};

// The modem's signal moved up by hz (8 kHz, before transmit): FreeDV is USB audio, so a
// mistuned dial is a shifted audio spectrum.  Done with a phasing SSB shift: x + j*H{x}.
std::vector<float> shifted(const std::vector<float>& x, double hz) {
    if (hz == 0) return x;
    const int taps = 255, mid = taps / 2;
    std::vector<double> h(taps, 0);
    for (int k = 0; k < taps; ++k) {
        const int n = k - mid;
        if (n % 2 != 0) h[static_cast<std::size_t>(k)] = 2.0 / (3.14159265358979 * n) * (0.54 - 0.46 * std::cos(2 * 3.14159265358979 * k / (taps - 1)));
    }
    std::vector<float> y(x.size(), 0.f);
    const double w = 2 * 3.14159265358979 * hz / 8000;
    for (std::size_t i = 0; i < x.size(); ++i) {
        double hq = 0;
        for (int k = 0; k < taps; ++k) {
            const long j = static_cast<long>(i) - (k - mid);
            if (j >= 0 && j < static_cast<long>(x.size())) hq += h[static_cast<std::size_t>(k)] * x[static_cast<std::size_t>(j)];
        }
        y[i] = static_cast<float>(x[i] * std::cos(w * i) - hq * std::sin(w * i));
    }
    return y;
}

// `seconds` of FreeDV (mode m) carrying looped speech and `callsign`, after `lead` s of noise.
Air transmit(Mode m, const std::vector<short>& speech, double seconds, double lead, double offsetHz, double snrDb,
             const std::string& callsign, unsigned seed) {
    Air a;
    codec::Codec2 enc(m == Mode::Fdv1600 ? codec::Codec2::Mode1300 : codec::Codec2::Mode700C);
    codec::Codec2 refDec(m == Mode::Fdv1600 ? codec::Codec2::Mode1300 : codec::Codec2::Mode700C);
    dec::freedv::Tx tx(m);
    tx.setText(callsign + "\r");
    const int spf = enc.samplesPerFrame();
    std::vector<unsigned char> bits(static_cast<std::size_t>(enc.bytesPerFrame()));
    std::vector<float> mod8k(static_cast<std::size_t>(lead * 8000), 0.f), out, ref(static_cast<std::size_t>(spf));
    a.reference8k.assign(mod8k.size(), 0.f);   // (the reference on the air's clock: the lead is silence)
    std::size_t pos = 0;
    while (mod8k.size() < (lead + seconds) * 8000) {
        if (pos + static_cast<std::size_t>(spf) > speech.size()) pos = 0;
        enc.encode(&speech[pos], &bits[0]);
        pos += static_cast<std::size_t>(spf);
        refDec.decode(&bits[0], &ref[0]);
        a.reference8k.insert(a.reference8k.end(), ref.begin(), ref.end());
        out.clear();
        tx.putFrame(&bits[0], out);
        mod8k.insert(mod8k.end(), out.begin(), out.end());
    }
    mod8k.resize(mod8k.size() + 8000, 0.f);  // a second of nothing after
    mod8k = shifted(mod8k, offsetHz);   // a mistuned dial: the audio moved by offsetHz
    dsp::detail::Resampler up;
    up.setup(8000, 48000, 3600, 4000);
    std::vector<float> y(up.maxOutput(mod8k.size()) + 1);
    y.resize(up.process(&mod8k[0], 0, mod8k.size(), &y[0], 0));
    a.x48.swap(y);
    // noise for snrDb in 3 kHz: signal power measured over the transmission
    double p = 0;
    std::size_t on = 0;
    const std::size_t s0 = static_cast<std::size_t>((lead + 0.5) * 48000), s1 = static_cast<std::size_t>((lead + seconds) * 48000);
    for (std::size_t k = s0; k < s1 && k < a.x48.size(); ++k, ++on) p += a.x48[k] * a.x48[k];
    p /= std::max<std::size_t>(on, 1);
    const double noise = p / std::pow(10, snrDb / 10) * (24000.0 / 3000.0);
    std::mt19937 rng(seed);
    std::normal_distribution<float> g(0, static_cast<float>(std::sqrt(noise)));
    for (std::size_t k = 0; k < a.x48.size(); ++k) a.x48[k] += g(rng);
    return a;
}

struct Heard {
    std::string text;
    std::vector<float> speech8k;
    bool everSync = false;
    std::string mode;
    double maxPeak = 0;
};

Heard receive(dec::FreeDvDecoder& d, const std::vector<float>& x, std::size_t block = 1024) {
    Heard h;
    std::vector<float> st;
    std::string t;
    dsp::detail::Resampler down;
    down.setup(48000, 8000, 3600, 4000);
    for (std::size_t o = 0; o < x.size(); o += block) {
        const std::size_t n = std::min(block, x.size() - o);
        d.process(&x[o], n, 48000);
        d.takeText(t);
        h.text += t;
        if (d.inSync()) {
            h.everSync = true;
            h.mode = d.lockedMode();
        }
        if (std::getenv("FDV_DEBUG") && o % (48000 / 2) < block) std::printf("   t=%.1f %s\n", o / 48000.0, d.status().info.c_str());
        d.takeAudio(st);
        std::vector<float> mono(st.size() / 2);
        for (std::size_t i = 0; i < mono.size(); ++i) {
            mono[i] = st[2 * i];
            h.maxPeak = std::max(h.maxPeak, static_cast<double>(std::fabs(mono[i])));
        }
        if (mono.empty()) continue;
        std::vector<float> y(down.maxOutput(mono.size()) + 1);
        y.resize(down.process(&mono[0], 0, mono.size(), &y[0], 0));
        h.speech8k.insert(h.speech8k.end(), y.begin(), y.end());
    }
    return h;
}

// How alike the received speech is to the reference: the correlation of
// their log energy per 20 ms (the envelope a listener hears), at the best
// lag up to maxLag samples, over the received speech's middle 2 s.  Not the
// waveforms: Codec 2 rebuilds harmonic phases and unvoiced noise from its own
// history, so a decoder that started on another frame sounds the same with
// another waveform.
double bestCorrelation(const std::vector<float>& got, const std::vector<float>& ref, std::size_t maxLag) {
    const std::size_t F = 160;
    auto envelope = [F](const std::vector<float>& x) {
        std::vector<double> e(x.size() / F);
        for (std::size_t i = 0; i < e.size(); ++i) {
            double p = 1e-9;
            for (std::size_t k = 0; k < F; ++k) p += x[i * F + k] * x[i * F + k];
            e[i] = std::log10(p);
        }
        return e;
    };
    const std::vector<double> g = envelope(got), r = envelope(ref);
    const long L = 100, start = static_cast<long>(g.size()) / 2 - L / 2, maxL = static_cast<long>(maxLag / F);
    if (start < 0 || static_cast<std::size_t>(start + L) > g.size()) return 0;
    double best = 0;
    for (long lag = -maxL; lag <= maxL; ++lag) {
        const long r0 = start + lag;
        if (r0 < 0 || static_cast<std::size_t>(r0 + L) > r.size()) continue;
        double mg = 0, mr = 0;
        for (long k = 0; k < L; ++k) {
            mg += g[static_cast<std::size_t>(start + k)];
            mr += r[static_cast<std::size_t>(r0 + k)];
        }
        mg /= L;
        mr /= L;
        double sxy = 0, sxx = 0, syy = 0;
        for (long k = 0; k < L; ++k) {
            const double a = g[static_cast<std::size_t>(start + k)] - mg, b = r[static_cast<std::size_t>(r0 + k)] - mr;
            sxy += a * b;
            sxx += a * a;
            syy += b * b;
        }
        if (sxx > 0 && syy > 0) best = std::max(best, sxy / std::sqrt(sxx * syy));
    }
    return best;
}

void testModes(const std::vector<short>& speech) {
    const Mode modes[3] = {Mode::Fdv1600, Mode::Fdv700D, Mode::Fdv700E};
    const double snr[3] = {12, 6, 9};
    for (int i = 0; i < 3; ++i) {
        const Mode m = modes[i];
        const std::string name = dec::freedv::modeName(m);
        Air a = transmit(m, speech, 8, 1.0, 0, snr[i], "PY2GUS", 7 + i);
        dec::FreeDvDecoder d;
        Heard h = receive(d, a.x48);
        check(h.everSync && h.mode == name, name + ": Auto locks on it and names it", h.mode);
        check(h.text.find("[sync " + name) != std::string::npos, name + ": the sync line", h.text.substr(0, 60));
        check(h.text.find("text: PY2GUS") != std::string::npos, name + ": the callsign from the text channel");
        // the output keeps time: about as much speech out as air in (the second of tail and lead count as silence)
        const double outSeconds = h.speech8k.size() / 8000.0, inSeconds = a.x48.size() / 48000.0;
        check(std::fabs(outSeconds - inSeconds) < 1.0, name + ": the sound keeps time with the input",
              str("%.2f s out", outSeconds) + str(" for %.2f s in", inSeconds));
        const double c = bestCorrelation(h.speech8k, a.reference8k, 4000);
        check(c > 0.95, name + str(" at %.0f dB: the speech is Codec 2's own (envelope correlation)", snr[i]), str("%.3f", c));
        check(h.maxPeak < 1.0, name + ": the speech within full scale", str("peak %.2f", h.maxPeak));
    }
    // a mistuned dial: +40 Hz (700D), -40 Hz (1600)
    {
        Air a = transmit(Mode::Fdv700D, speech, 6, 0.5, 40, 8, "K1ABC", 31);
        dec::FreeDvDecoder d;
        Heard h = receive(d, a.x48);
        check(h.everSync && std::fabs(d.freqOffsetHz() - 40) < 5, "700D 40 Hz off the dial: locks, the offset measured",
              str("%+.1f Hz", d.freqOffsetHz()));
        check(bestCorrelation(h.speech8k, a.reference8k, 4000) > 0.95, "... and the speech is right");
        Air b = transmit(Mode::Fdv1600, speech, 6, 0.5, -40, 14, "K1ABC", 32);
        dec::FreeDvDecoder d2;
        Heard h2 = receive(d2, b.x48);
        check(h2.everSync && h2.mode == "1600" && std::fabs(d2.freqOffsetHz() + 40) < 8, "1600 40 Hz below: locks, the offset measured",
              str("%+.1f Hz", d2.freqOffsetHz()));
    }
    // by hand: 700E chosen, a 1600 signal is not heard
    {
        Air a = transmit(Mode::Fdv1600, speech, 5, 0.5, 0, 15, "W2XYZ", 41);
        dec::FreeDvDecoder d;
        d.setMode(dec::FreeDvDecoder::Mode700E);
        Heard h = receive(d, a.x48);
        check(!h.everSync, "700E chosen: a 1600 signal is not decoded");
        dec::FreeDvDecoder d2;
        d2.setMode(dec::FreeDvDecoder::Mode1600);
        Heard h2 = receive(d2, a.x48);
        check(h2.everSync && h2.mode == "1600", "1600 chosen: it is");
    }
}

void testNoise() {
    std::mt19937 rng(3);
    std::normal_distribution<float> g(0, 0.1f);
    std::vector<float> x(48000 * 20);
    for (std::size_t i = 0; i < x.size(); ++i) x[i] = g(rng);
    dec::FreeDvDecoder d;
    Heard h = receive(d, x);
    double rms = 0;
    for (std::size_t i = 0; i < h.speech8k.size(); ++i) rms += h.speech8k[i] * h.speech8k[i];
    rms = std::sqrt(rms / std::max<std::size_t>(1, h.speech8k.size()));
    // (1600's own false syncs on noise happen, as in codec2; its frames fail the squelch)
    check(h.mode != "700D" && h.mode != "700E", "noise, 20 s: 700D / 700E never lock", h.mode);
    check(rms < 1e-3, "noise, squelch on: silence", str("rms %.5f", rms));
    check(h.speech8k.size() > 19 * 8000, "noise: the sound still keeps time (silence)", str("%.1f s", h.speech8k.size() / 8000.0));
    dec::FreeDvDecoder d2;
    d2.setMode(dec::FreeDvDecoder::Mode700D);
    d2.setSquelch(false);
    Heard h2 = receive(d2, x);
    double rms2 = 0;
    for (std::size_t i = 0; i < h2.speech8k.size(); ++i) rms2 += h2.speech8k[i] * h2.speech8k[i];
    rms2 = std::sqrt(rms2 / std::max<std::size_t>(1, h2.speech8k.size()));
    check(rms2 > 0.03, "squelch off, no signal: the band as it is", str("rms %.3f", rms2));
}

void testRobust() {
    dec::FreeDvDecoder d;
    std::vector<float> nan(4800, std::numeric_limits<float>::quiet_NaN()), zero(4801, 0.f);
    d.process(&nan[0], nan.size(), 48000);
    d.process(&zero[0], zero.size(), 44100);   // a rate change
    d.process(&zero[0], 7, 12000);
    d.process(&zero[0], 100, std::numeric_limits<double>::infinity());
    d.process(0, 100, 48000);
    for (int k = 0; k < 2000; ++k) d.process(&zero[0], 1, 48000);
    std::vector<float> st;
    d.takeAudio(st);
    bool fin = true;
    for (std::size_t i = 0; i < st.size(); ++i) fin = fin && st[i] == st[i] && std::fabs(st[i]) < 1;
    check(fin && !d.inSync(), "NaN, silence, odd rates, one-sample blocks: finite silence, no sync");
    dec::Status s = d.status();
    check(s.mode == "FreeDV" && !s.locked && s.info.find("listening") != std::string::npos, "status while listening", s.info);
    check(dec::makeDecoder(dec::Kind::FreeDv) && std::string(dec::kindName(dec::Kind::FreeDv)) == "FREEDV", "the factory and its name");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc > 1) g_dir = argv[1];
    std::vector<short> speech = speechFile();
    check(speech.size() > 8000, "the speech sample (" + g_dir + "/codec2_hts1a.raw)");
    if (speech.size() > 8000) {
        testModes(speech);
        testNoise();
    }
    testRobust();
    std::printf("%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
