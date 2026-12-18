// ============================================================================
//  tuiradio-dsp - reusable C++11 radio signal processing (part of TUIRadio,
//  https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_audio.cpp
//  Layer:  Tests (library libtuiradio-dsp)
//
//  What this file does
//  -------------------
//  Self-checking test of dsp::AudioAnalyzer (the audio panel's numbers):
//  levels of known sines (RMS -3.01 dB for full scale, -23.01 dB for 0.1),
//  one channel silent, clipping, the delay (what plays now vs what was just
//  written), the spectrum's peak bin and level and its floor away from the
//  tone, two tones told apart, the scope's trigger on a rising zero
//  crossing, silence / NaN / rate change, and the cost.  Prints PASS/FAIL
//  per check, returns nonzero if anything failed.
//
//  How it fits in
//  --------------
//  Built and run by `make test`.
//
//  Contributing
//  ------------
//  Strict C++11; deterministic.
// ============================================================================
#include "dsp/AudioAnalyzer.h"

#include <algorithm>
#include <chrono>
#include <complex>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

int checks = 0, failures = 0;

void check(bool ok, const std::string& what, const std::string& detail = std::string()) {
    ++checks;
    if (!ok) ++failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", what.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

std::string f(const char* fmt, double a, double b = 0, double c = 0) {
    char buf[160];
    std::snprintf(buf, sizeof(buf), fmt, a, b, c);
    return buf;
}

const double kPi = 3.14159265358979323846;

// Stereo sines: left amplitude al at fl Hz, right ar at fr Hz.
std::vector<float> tones(double rate, double seconds, double fl, double al, double fr, double ar) {
    std::vector<float> v(static_cast<size_t>(rate * seconds) * 2);
    for (size_t i = 0; i < v.size() / 2; ++i) {
        v[2 * i] = static_cast<float>(al * std::sin(2 * kPi * fl * i / rate));
        v[2 * i + 1] = static_cast<float>(ar * std::sin(2 * kPi * fr * i / rate));
    }
    return v;
}

size_t peakBin(const std::vector<float>& db, size_t from, size_t to) {
    size_t best = from;
    for (size_t k = from; k < to && k < db.size(); ++k)
        if (db[k] > db[best]) best = k;
    return best;
}

}  // namespace

int main() {
    const double rate = 48000;
    // Levels.
    {
        dsp::AudioAnalyzer a;
        std::vector<float> s = tones(rate, 1, 1000, 1.0, 1000, 0.1);
        a.push(&s[0], s.size() / 2, rate);
        dsp::AudioLevels l = a.levels(0.1, 0);
        check(std::fabs(l.rmsL + 3.01) < 0.05, "full-scale sine: RMS -3.01 dB", f("%.3f dB", l.rmsL));
        check(std::fabs(l.rmsR + 23.01) < 0.05, "0.1 sine: RMS -23.01 dB", f("%.3f dB", l.rmsR));
        check(std::fabs(l.peakL) < 0.01 && std::fabs(l.peakR + 20) < 0.01, "peaks 0 and -20 dB", f("%.3f / %.3f", l.peakL, l.peakR));
        check(l.clipped, "a full-scale sine reaches 1.0: clipped");
        dsp::AudioAnalyzer b;
        std::vector<float> q = tones(rate, 0.2, 1000, 0.9, 1000, 0.9);
        b.push(&q[0], q.size() / 2, rate);
        check(!b.levels(0.1, 0).clipped, "a 0.9 sine is not clipped");
    }
    {
        dsp::AudioAnalyzer a;
        std::vector<float> s = tones(rate, 0.5, 440, 1.2, 440, 0);
        a.push(&s[0], s.size() / 2, rate);
        dsp::AudioLevels l = a.levels(0.05, 0);
        check(l.clipped && l.rmsR == -120 && l.peakR == -120, "over full scale: clipped; silent right channel: -120 dB",
              f("clipped %.0f, right %.1f", l.clipped, l.rmsR));
    }
    // Delay: 0.5 s of tone, then 0.5 s of silence.
    {
        dsp::AudioAnalyzer a;
        std::vector<float> s = tones(rate, 0.5, 1000, 0.5, 1000, 0.5);
        a.push(&s[0], s.size() / 2, rate);
        a.push(0, static_cast<size_t>(rate / 2), rate);
        dsp::AudioLevels now = a.levels(0.05, 0), then = a.levels(0.05, 0.7);
        check(now.rmsL == -120 && std::fabs(then.rmsL + 9.03) < 0.05, "delay: the newest is silent, 0.7 s back is the tone",
              f("now %.1f, 0.7 s back %.2f dB", now.rmsL, then.rmsL));
        dsp::AudioLevels before = a.levels(0.05, 5);
        check(before.rmsL == -120, "further back than kept: silence", f("%.1f", before.rmsL));
    }
    // Spectrum.
    {
        dsp::AudioAnalyzer a;
        std::vector<float> s = tones(rate, 1, 1500, 1.0, 1500, 1.0);
        a.push(&s[0], s.size() / 2, rate);
        std::vector<float> db;
        a.spectrum(4096, 0, db);
        const double binHz = rate / 4096;
        const size_t k = peakBin(db, 1, db.size());
        check(db.size() == 2049, "4096-point spectrum: 2049 bins", f("%.0f", db.size()));
        check(std::fabs(k * binHz - 1500) <= binHz, "peak at 1500 Hz", f("%.1f Hz", k * binHz));
        check(db[k] > -1.6 && db[k] <= 0.01, "full-scale sine's bin reads 0 dB (Hann scalloping < 1.5 dB)", f("%.2f dB", db[k]));
        const size_t far = static_cast<size_t>(4000 / binHz);
        check(db[far] < -90, "4 kHz away: below -90 dB", f("%.1f dB", db[far]));
    }
    {
        dsp::AudioAnalyzer a;
        std::vector<float> s = tones(rate, 1, 600, 0.5, 3000, 0.05);
        a.push(&s[0], s.size() / 2, rate);
        std::vector<float> db;
        a.spectrum(2048, 0, db);
        const double binHz = rate / 2048;
        const size_t k1 = peakBin(db, 1, static_cast<size_t>(1500 / binHz)), k2 = peakBin(db, static_cast<size_t>(1500 / binHz), db.size());
        // mono = (L + R) / 2: 0.25 -> -12 dB, 0.025 -> -32 dB (within scalloping)
        check(std::fabs(k1 * binHz - 600) <= binHz && std::fabs(k2 * binHz - 3000) <= binHz && db[k1] > -13.6 && db[k1] < -11.9 &&
                  db[k2] > -33.6 && db[k2] < -31.9,
              "two tones: 600 Hz at -12 dB, 3000 Hz at -32 dB", f("%.1f dB, %.1f dB", db[k1], db[k2]));
    }
    // Waveform: a 1 kHz sine starts on a rising zero crossing.
    {
        dsp::AudioAnalyzer a;
        std::vector<float> s = tones(rate, 0.3, 1000, 0.8, 1000, 0.8);
        // a phase that does not start at 0
        for (size_t i = 0; i < s.size() / 2; ++i) s[2 * i] = s[2 * i + 1] = static_cast<float>(0.8 * std::sin(2 * kPi * 1000 * i / rate + 1.1));
        a.push(&s[0], s.size() / 2, rate);
        std::vector<float> w;
        a.waveform(960, 0.01, w);
        check(w.size() == 960 && w[0] >= 0 && w[0] < 0.11 && w[1] > w[0], "scope: 960 samples from a rising zero crossing",
              f("w0 %.3f, w1 %.3f", w[0], w[1]));
        std::vector<float> w2;
        a.waveform(960, 0.0137, w2);
        check(w2[0] >= 0 && w2[0] < 0.11 && w2[1] > w2[0], "scope: stands still at another moment", f("w0 %.3f", w2[0]));
    }
    // Silence, NaN, rate change.
    {
        dsp::AudioAnalyzer a;
        std::vector<float> s = tones(rate, 0.2, 1000, 0.5, 1000, 0.5);
        s[100] = std::nanf("");
        a.push(&s[0], s.size() / 2, rate);
        std::vector<float> db;
        a.spectrum(1024, 0, db);
        bool finite = true;
        for (size_t k = 0; k < db.size(); ++k) finite = finite && db[k] == db[k];
        check(finite, "a NaN sample does no harm");
        a.push(&s[0], 100, 24000);
        check(a.rate() == 24000 && a.frames() == 100, "a new rate starts afresh", f("%.0f Hz, %.0f frames", a.rate(), a.frames()));
        dsp::AudioAnalyzer e;
        dsp::AudioLevels l = e.levels(0.05, 0);
        e.spectrum(512, 0, db);
        check(l.rmsL == -120 && db.size() == 257, "empty analyzer: silence, a spectrum of the right size");
    }
    // D74: the live constellation (the sound mixed down at one tone).
    {
        // recent(): the newest samples, oldest first, with the absolute
        // index of the first.
        dsp::AudioAnalyzer a;
        std::vector<float> s = tones(rate, 0.1, 1000, 0.5, 1000, 0.5);
        a.push(&s[0], s.size() / 2, rate);
        a.push(&s[0], s.size() / 2, rate);
        std::vector<float> m;
        unsigned long long first = 0;
        a.recent(500, 0, m, first);
        const size_t total = s.size();  // frames pushed: 2 x 4800
        check(m.size() == 500 && first == total - 500, "recent: 500 samples, the first at frame 9100", f("%.0f samples, first %.0f", m.size(), first));
        check(std::fabs(m[499] - s[2 * (s.size() / 2 - 1)]) < 1e-6, "recent: the last is the newest sample");
        a.recent(200, 0.001, m, first);  // 48 frames back
        check(first == total - 48 - 200, "recent: a delay moves the stretch back", f("first %.0f", first));
    }
    {
        // A steady 1000 Hz tone: one point, in the same place from frame to
        // frame (the mixer's phase follows the absolute index).
        dsp::AudioAnalyzer a;
        std::vector<float> s = tones(rate, 1, 1000, 0.5, 1000, 0.5);
        std::vector<float> m;
        std::vector<std::complex<float> > p1, p2;
        unsigned long long first = 0;
        a.push(&s[0], 12000, rate);
        a.recent(12000, 0, m, first);
        dsp::toneConstellation(&m[0], m.size(), first, rate, 1000, 480, p1);
        a.push(&s[0] + 2 * 12000, 7000, rate);  // 7000 more: not a whole number of cycles of the frame
        a.recent(12000, 0, m, first);
        dsp::toneConstellation(&m[0], m.size(), first, rate, 1000, 480, p2);
        std::complex<float> c1, c2;
        double spread = 0;
        for (size_t i = 0; i < p1.size(); ++i) c1 += p1[i];
        for (size_t i = 0; i < p2.size(); ++i) c2 += p2[i];
        c1 /= static_cast<float>(p1.size());
        c2 /= static_cast<float>(p2.size());
        for (size_t i = 0; i < p1.size(); ++i) spread = std::max(spread, static_cast<double>(std::abs(p1[i] - c1)));
        const double turn = std::fabs(std::arg(c2 / c1)) * 180 / kPi;
        check(p1.size() == 49, "a 0.25 s frame averaged over 10 ms: a dot every 5 ms", f("%.0f dots", p1.size()));
        check(std::fabs(std::abs(c1) - 1) < 0.02 && spread < 0.02, "steady tone: one point on the unit circle", f("|c| %.3f, spread %.4f", std::abs(c1), spread));
        check(turn < 1, "steady tone: the same place in the next frame", f("%.2f degrees", turn));
    }
    {
        // BPSK31 at 1000 Hz: two points half a turn apart.
        std::vector<float> s(static_cast<size_t>(rate) * 2);
        const double baud = 31.25;
        const size_t sym = static_cast<size_t>(rate / baud);
        unsigned lfsr = 0xACE1u;
        double sign = 1;
        for (size_t i = 0; i < s.size() / 2; ++i) {
            if (i % sym == 0) {
                lfsr = (lfsr >> 1) ^ (-(lfsr & 1u) & 0xB400u);
                sign = (lfsr & 1u) ? 1 : -1;
            }
            s[2 * i] = s[2 * i + 1] = static_cast<float>(0.5 * sign * std::sin(2 * kPi * 1000 * i / rate));
        }
        dsp::AudioAnalyzer a;
        a.push(&s[0], s.size() / 2, rate);
        std::vector<float> m;
        std::vector<std::complex<float> > pts;
        unsigned long long first = 0;
        a.recent(12000, 0, m, first);
        dsp::toneConstellation(&m[0], m.size(), first, rate, 1000, rate / baud, pts);
        // Fold the two points onto one (angle doubled) and see how many are near it.
        std::complex<double> fold;
        for (size_t i = 0; i < pts.size(); ++i) fold += std::pow(std::complex<double>(pts[i]), 2.0);
        const double axis = std::arg(fold) / 2;
        int near = 0, plus = 0;
        for (size_t i = 0; i < pts.size(); ++i) {
            const double d = std::remainder(std::arg(std::complex<double>(pts[i])) - axis, kPi);
            if (std::fabs(d) < 25 * kPi / 180 && std::abs(pts[i]) > 0.6) ++near;
            if (std::cos(std::arg(std::complex<double>(pts[i])) - axis) > 0) ++plus;
        }
        check(near >= static_cast<int>(pts.size() * 0.6), "BPSK31: most dots within 25 degrees of one axis", f("%.0f of %.0f", near, pts.size()));
        check(plus > static_cast<int>(pts.size() / 5) && plus < static_cast<int>(pts.size() * 4 / 5), "BPSK31: on both ends of it", f("%.0f of %.0f", plus, pts.size()));
    }
    {
        std::vector<std::complex<float> > pts(3);
        std::vector<float> m(100, 0.0f);
        dsp::toneConstellation(&m[0], m.size(), 0, rate, 1000, 480, pts);
        check(pts.empty(), "too short for one average: no dots");
        m.assign(12000, 0.0f);
        dsp::toneConstellation(&m[0], m.size(), 0, rate, 1000, 480, pts);
        check(pts.empty(), "silence: no dots (nothing to normalise)");
        dsp::toneConstellation(&m[0], m.size(), 0, 0, 1000, 480, pts);
        check(pts.empty(), "no rate: no dots");
        dsp::toneConstellation(&m[0], m.size(), 0, rate, std::nan(""), 480, pts);
        check(pts.empty(), "a NaN tone: no dots");
    }
    // Cost: what the interface asks 30 times a second.
    {
        dsp::AudioAnalyzer a;
        std::vector<float> s = tones(rate, 2, 1000, 0.5, 1200, 0.5);
        std::vector<float> db, w;
        typedef std::chrono::steady_clock Clock;
        Clock::time_point t0 = Clock::now();
        for (int i = 0; i < 300; ++i) {
            a.push(&s[0] + (i % 50) * 1600 * 2, 1600, rate);  // 1/30 s of sound
            a.spectrum(4096, 0.1, db);
            a.waveform(1440, 0.1, w);
            a.levels(0.05, 0.1);
        }
        const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count() / 300;
        check(ms < 2, "a frame (push 1/30 s, 4096 FFT, scope, levels) under 2 ms", f("%.3f ms = %.2f%% of a core at 30/s", ms, ms * 3));
    }
    std::printf("\n%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
