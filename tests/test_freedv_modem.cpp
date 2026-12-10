// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_freedv_modem.cpp
//
//  What this file does
//  -------------------
//  The FreeDV modems (src/decoders/FreeDvModem.h), 1600, 700D and 700E:
//    - sizes; Tx -> Rx bit-exact on a clean channel, text channel round trip;
//    - frequency offset (+/-50 Hz), sample clock offset (+/-100 ppm),
//      static two-path multipath (2 ms, -6 dB);
//    - AWGN at each mode's published threshold (SNR in 3 kHz, as codec2's
//      ch.c measures it); noise alone; NaN, silence, odd chunk sizes;
//    - golden values from codec2's own C (see below).
//  `test_freedv_modem --sweep` prints BER / frame-error curves instead.
//
//  Cross-check against the original C (codec2 310777b1, built in a scratch
//  directory with a stub speech codec; a driver called freedv_comptx_* and
//  freedv_comprx_fdmdv_1600 / freedv_comp_short_rx_ofdm on 16-bit samples),
//  10 December 2026, Apple clang, -O2:
//
//    mode   Tx samples vs C          C Tx -> this Rx          this Tx -> C Rx
//    1600   identical (32000)        93/93 frames = C Rx      93/93 = C Rx on C Tx
//    700D   max diff 0.005 / 16384   98/98 packets = C Rx     98/98 identical
//    700E   max diff 0.005 / 16384   98/98 packets = C Rx     98/98 identical
//
//  The same channel file (AWGN, +/-50 Hz, -100/+100 ppm, 2 ms echo, SNR -3
//  to +30 dB) through C and through this Rx: every 1600 frame identical;
//  OFDM packets identical with the identical FREEDV_RX_BIT_ERRORS flag,
//  SNR and offset, except at -1..-3 dB a few packets (700D 4/188, 700E
//  7/379) where LDPC gave up after 100 iterations and the float rounding
//  of fused multiply-adds decided the leftovers (-ffp-contract=off makes
//  those match and the OFDM Tx bit-exact, but moves 1600 Tx by 2.5/16384).
//  This file checks the C's Tx samples (kGolden) on every run.
//
//  Measured here, AWGN, 60 s a point, SNR in 3 kHz as codec2's ch.c
//  (`test_freedv_modem --sweep`); BER over the bits delivered in sync,
//  "lost" = codec frames missing or with any error:
//
//    SNR dB   1600 BER / lost   700D BER / lost   700E BER / lost
//      -3          -                .064 / .59         -
//      -2          -                .016 / .19      .19  / .97
//      -1          -                .002 / .03      .14  / .88
//       0     .10  / .99            .001 / .01      .077 / .57
//      +1     .069 / .97            .005 / .05      .028 / .25
//      +2     .045 / .90             0   / .01      .006 / .07
//      +3     .026 / .74             0   / .004     .002 / .02
//      +4     .017 / .57             0   / .01      .000 / .007
//      +6     .004 / .16             0   / 0        .000 / .003
//      +8     .0005/ .03             0   / 0         0   / 0
//
//  i.e. at the published thresholds (1600 +4, 700D -2, 700E +1 dB) the BER
//  is 1.5-3 %, where FreeDV speech becomes hard work.  1600 sends 40 of
//  its 52 bits uncoded, hence its high "lost" figure.  Noise alone: the
//  OFDM modes never sync (60 s); 1600 false-syncs ~3 % of the time, as its
//  C does, giving Golay-failed frames.
// ============================================================================
#include "../src/decoders/FreeDvModem.h"
#include "../src/dsp/Hilbert.h"

#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <cstring>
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

std::string fmt(const char* f, double a, double b = 0, double c = 0, double d = 0) {
    char buf[256];
    std::snprintf(buf, sizeof buf, f, a, b, c, d);
    return buf;
}

using namespace dec::freedv;

const Mode kModes[3] = {Mode::Fdv1600, Mode::Fdv700D, Mode::Fdv700E};

// --- test material -----------------------------------------------------------------
// Random codec frames from an LCG (reproducible anywhere), unpacked bits.
std::vector<std::vector<unsigned char> > makeFrames(Mode m, int n, unsigned seed) {
    std::vector<std::vector<unsigned char> > f(n, std::vector<unsigned char>(codecBits(m)));
    unsigned x = seed;
    for (int k = 0; k < n; k++)
        for (int i = 0; i < codecBits(m); i++) {
            x = x * 1103515245u + 12345u;
            f[k][i] = static_cast<unsigned char>((x >> 16) & 1);
        }
    return f;
}

std::vector<unsigned char> pack(const std::vector<unsigned char>& bits) {
    std::vector<unsigned char> b((bits.size() + 7) / 8, 0);
    for (size_t i = 0; i < bits.size(); i++) b[i / 8] = static_cast<unsigned char>(b[i / 8] | (bits[i] << (7 - i % 8)));
    return b;
}

std::vector<unsigned char> unpack(const std::vector<unsigned char>& bytes, int n) {
    std::vector<unsigned char> b(n);
    for (int i = 0; i < n; i++) b[i] = (bytes[i / 8] >> (7 - i % 8)) & 1;
    return b;
}

std::vector<float> modulate(Mode m, const std::vector<std::vector<unsigned char> >& frames, const std::string& text = "") {
    Tx tx(m);
    tx.setText(text);
    std::vector<float> out;
    for (size_t k = 0; k < frames.size(); k++) {
        std::vector<unsigned char> p = pack(frames[k]);
        tx.putFrame(&p[0], out);
    }
    return out;
}

// --- channel --------------------------------------------------------------------------------
struct Channel {
    double snrDb;        // SNR in 3 kHz; > 100 = no noise
    double foffHz;
    double ppm;          // receiver sample clock fast by this much
    int echoDelay;       // samples; 0 = none
    double echoGain;
    double leadSec;      // noise / silence before and after
    unsigned seed;
    Channel() : snrDb(200), foffHz(0), ppm(0), echoDelay(0), echoGain(0), leadSec(0.5), seed(1) {}
};

double gauss(std::mt19937& g) {
    // Box-Muller on mt19937 (std::normal_distribution differs between libraries)
    double u1 = (g() + 1.0) / 4294967297.0, u2 = g() / 4294967296.0;
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * 3.14159265358979323846 * u2);
}

std::vector<float> applyChannel(const std::vector<float>& tx, const Channel& c) {
    std::vector<float> x(tx);
    double pwr = 0;
    for (size_t i = 0; i < tx.size(); i++) pwr += double(tx[i]) * tx[i];
    pwr /= tx.empty() ? 1 : tx.size();
    if (c.echoDelay > 0) {
        for (size_t i = x.size(); i-- > static_cast<size_t>(c.echoDelay);) x[i] += static_cast<float>(c.echoGain * tx[i - c.echoDelay]);
    }
    if (c.foffHz != 0) {
        dsp::Hilbert h(129);
        std::vector<float> padded(x);
        padded.resize(x.size() + h.delay(), 0.0f);
        std::vector<std::complex<float> > a;
        h.process(&padded[0], padded.size(), a);
        for (size_t i = 0; i < x.size(); i++) {
            std::complex<float> s = a[i + h.delay()];
            double ph = 2.0 * 3.14159265358979323846 * c.foffHz * i / 8000.0;
            x[i] = static_cast<float>(s.real() * std::cos(ph) - s.imag() * std::sin(ph));
        }
    }
    if (c.ppm != 0) {
        // the receiver's clock runs fast: it takes samples at t = k (1 - ppm)
        const double ratio = 1.0 - c.ppm * 1e-6;
        const int half = 16;
        size_t nout = static_cast<size_t>((x.size() - 1) / ratio) - half;
        std::vector<float> y(nout, 0.0f);
        for (size_t k = 0; k < nout; k++) {
            double t = k * ratio;
            long i0 = static_cast<long>(std::floor(t));
            double acc = 0;
            for (long i = i0 - half + 1; i <= i0 + half; i++) {
                if (i < 0 || i >= static_cast<long>(x.size())) continue;
                double d = t - i;
                double sinc = std::fabs(d) < 1e-12 ? 1.0 : std::sin(3.14159265358979323846 * d) / (3.14159265358979323846 * d);
                double w = 0.5 + 0.5 * std::cos(3.14159265358979323846 * d / half);
                acc += x[i] * sinc * w;
            }
            y[k] = static_cast<float>(acc);
        }
        x.swap(y);
    }
    size_t lead = static_cast<size_t>(c.leadSec * 8000);
    std::vector<float> out(lead, 0.0f);
    out.insert(out.end(), x.begin(), x.end());
    out.insert(out.end(), lead, 0.0f);
    if (c.snrDb < 100) {
        std::mt19937 g(c.seed);
        double sigma = std::sqrt(pwr / (0.75 * std::pow(10.0, c.snrDb / 10.0)));
        for (size_t i = 0; i < out.size(); i++) out[i] += static_cast<float>(sigma * gauss(g));
    }
    return out;
}

// --- scoring --------------------------------------------------------------------------------
struct Score {
    int sent, received, correct, wrong, garbage, okFlagged, okButWrong, bitErrors, bitsCompared;
    float snr, foff;   // as they stood at the last frame of the signal (not noise after it)
    std::string text;
    Score()
        : sent(0), received(0), correct(0), wrong(0), garbage(0), okFlagged(0), okButWrong(0), bitErrors(0), bitsCompared(0), snr(0), foff(0) {}
    double ber() const { return bitsCompared ? double(bitErrors) / bitsCompared : 1.0; }
    double frameLoss() const { return sent ? 1.0 - double(correct) / sent : 1.0; }
};

// What a perfect receiver gives back: 1600 carries text in bit 2 and the
// receiver rebuilds it from bits 1 and 3 (codec2_rebuild_spare_bit).
std::vector<unsigned char> expected(Mode m, std::vector<unsigned char> f) {
    if (m == Mode::Fdv1600) f[2] = static_cast<unsigned char>(f[1] || f[3]);
    return f;
}

// The bits `ok` vouches for: all of them for LDPC, the 12 Golay-protected
// ones (0-7, 11-14) for 1600, whose other 40 bits travel uncoded.
bool vouchedBitsRight(Mode m, const std::vector<unsigned char>& e, const std::vector<unsigned char>& g) {
    for (int i = 0; i < codecBits(m); i++) {
        if (m == Mode::Fdv1600 && !(i < 8 || (i >= 11 && i < 15))) continue;
        if (e[i] != g[i]) return false;
    }
    return true;
}

// chunk: samples per process() call; 0 = 160, kRandomChunks = random 1..997
const size_t kRandomChunks = 1234567;

Score run(Mode m, const std::vector<std::vector<unsigned char> >& frames, const std::vector<float>& rxIn, size_t chunk = 0) {
    Rx rx(m);
    Score s;
    s.sent = static_cast<int>(frames.size());
    std::vector<std::vector<unsigned char> > got;
    std::vector<FrameInfo> infos;
    std::vector<float> foffs;
    size_t pos = 0;
    unsigned x = 7;
    while (pos < rxIn.size()) {
        size_t n = chunk ? chunk : 160;
        if (chunk == kRandomChunks) {
            x = x * 1103515245u + 12345u;
            n = 1 + (x >> 16) % 997;
        }
        n = std::min(n, rxIn.size() - pos);
        rx.process(&rxIn[pos], n);
        pos += n;
        std::vector<unsigned char> b;
        FrameInfo info;
        while (rx.takeFrame(b, &info)) {
            got.push_back(unpack(b, codecBits(m)));
            infos.push_back(info);
            foffs.push_back(rx.freqOffsetHz());
        }
    }
    s.received = static_cast<int>(got.size());
    s.text = rx.takeText();
    // Line each received frame up with the nearest transmitted one after the
    // last good match.  Only a near-exact match (<= 2 bits) moves the anchor:
    // frames decoded from noise while acquiring are random and must not drag
    // it forward (random 28 bits come within 2 of a frame 1 time in 600000).
    // Frames before the first and after the last near-exact match are the
    // receiver decoding noise (acquiring, or coasting after the signal ends):
    // garbage; those in between are the signal, with however many errors.
    int last = -1;
    const int n = codecBits(m);
    std::vector<int> bestK(got.size(), -1), bestDist(got.size(), n);
    int firstAnchor = -1, lastAnchor = -1;
    for (size_t g = 0; g < got.size(); g++) {
        for (int k = last + 1; k < static_cast<int>(frames.size()) && k <= last + 60; k++) {
            std::vector<unsigned char> e = expected(m, frames[k]);
            int d = 0;
            for (int i = 0; i < n; i++) d += e[i] != got[g][i];
            if (d < bestDist[g]) {
                bestDist[g] = d;
                bestK[g] = k;
            }
        }
        if (bestK[g] >= 0 && bestDist[g] <= 2) {
            last = bestK[g];
            if (firstAnchor < 0) firstAnchor = static_cast<int>(g);
            lastAnchor = static_cast<int>(g);
        }
    }
    for (size_t g = 0; g < got.size(); g++) {
        const int gi = static_cast<int>(g);
        if (infos[g].ok) s.okFlagged++;
        if (firstAnchor < 0 || gi < firstAnchor || gi > lastAnchor || bestK[g] < 0) {
            s.garbage++;
            if (infos[g].ok) s.okButWrong++;
            continue;
        }
        s.snr = infos[g].snrDb;
        s.foff = foffs[g];
        s.bitErrors += bestDist[g];
        s.bitsCompared += n;
        if (bestDist[g] == 0)
            s.correct++;
        else
            s.wrong++;
        if (infos[g].ok && !vouchedBitsRight(m, expected(m, frames[bestK[g]]), got[g])) s.okButWrong++;
    }
    return s;
}

std::string describe(const Score& s) {
    return fmt("frames %.0f/%.0f correct, %.0f with errors, %.0f garbage, ", s.correct, s.sent, s.wrong, s.garbage) +
           fmt("BER %.4f, SNR est %.1f dB, foff %.1f Hz", s.ber(), s.snr, s.foff);
}

// --- golden values from codec2's C ------------------------------------------------------------
// Frames: makeFrames(m, n, 1), text "HELLO DE VK5DGR ".  Samples at 16-bit
// scale (this Tx's output x 32768) at the given indices, as codec2's
// modulator wrote them.
struct Golden {
    Mode mode;
    int nframes;
    int idx[8];
    float val[8];
};
const Golden kGolden[] = {
    {Mode::Fdv1600, 50, {5, 777, 1601, 3333, 5000, 9999, 12345, 15000},
     {0.1014f, -1292.6229f, 765.3129f, 148.1447f, -483.5081f, 7918.2153f, -2422.2422f, -1397.3795f}},
    {Mode::Fdv700D, 200, {5, 777, 1601, 3333, 5000, 9999, 12345, 15000},
     {5.3624f, 8185.8384f, -10609.3682f, 1201.1935f, -7358.0933f, -11769.9404f, -13546.0889f, -8217.7412f}},
    {Mode::Fdv700E, 100, {5, 777, 1601, 3333, 5000, 9999, 12345, 15000},
     {19.9208f, 915.2537f, 5792.5811f, 11823.6709f, -14202.4766f, -2296.4463f, 7096.2393f, -3669.2512f}},
};

}  // namespace

// --sweep: BER and lost frames against SNR for each mode
static void sweep() {
    const double snrs[] = {-4, -3, -2, -1, 0, 1, 2, 3, 4, 5, 6, 8};
    for (int mi = 0; mi < 3; mi++) {
        Mode m = kModes[mi];
        int nframes = 60 * 8000 / samplesPerModemFrame(m) * codecFramesPerModemFrame(m);   // 60 s
        std::vector<std::vector<unsigned char> > frames = makeFrames(m, nframes, 11);
        std::vector<float> tx = modulate(m, frames, "SWEEP ");
        std::printf("mode %s\n  SNR3k   BER      lost/wrong  okFlag  okButWrong  snrEst\n", modeName(m));
        for (size_t k = 0; k < sizeof snrs / sizeof snrs[0]; k++) {
            Channel c;
            c.snrDb = snrs[k];
            c.seed = 100 + static_cast<unsigned>(k);
            Score s = run(m, frames, applyChannel(tx, c));
            std::printf("  %5.1f  %.4f   %.3f       %5d   %5d       %5.1f\n", snrs[k], s.ber(), s.frameLoss(), s.okFlagged, s.okButWrong, s.snr);
            std::fflush(stdout);
        }
    }
}

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "--sweep") == 0) {
        sweep();
        return 0;
    }
    // FREEDV_DUMP=dir writes the golden material (bits, Tx samples) for the C cross-check
    const char* dump = std::getenv("FREEDV_DUMP");

    // sizes
    check(codecBits(Mode::Fdv1600) == 52 && codecBytes(Mode::Fdv1600) == 7 && codecFramesPerModemFrame(Mode::Fdv1600) == 1,
          "1600: Codec2 1300 frames of 52 bits, one a modem frame");
    check(codecBits(Mode::Fdv700D) == 28 && codecBytes(Mode::Fdv700D) == 4 && codecFramesPerModemFrame(Mode::Fdv700D) == 4,
          "700D: Codec2 700C frames of 28 bits, four a modem frame");
    check(codecFramesPerModemFrame(Mode::Fdv700E) == 2 && samplesPerModemFrame(Mode::Fdv700E) == 640,
          "700E: two 700C frames per 640-sample modem frame");

    for (int mi = 0; mi < 3; mi++) {
        const Mode m = kModes[mi];
        const std::string mn = modeName(m);
        const int perFrame = samplesPerModemFrame(m) / codecFramesPerModemFrame(m);   // 320 = 40 ms

        // --- golden values from the C modulator ---
        for (size_t gi = 0; gi < sizeof kGolden / sizeof kGolden[0]; gi++) {
            const Golden& gd = kGolden[gi];
            if (gd.mode != m) continue;
            std::vector<std::vector<unsigned char> > frames = makeFrames(m, gd.nframes, 1);
            std::vector<float> tx = modulate(m, frames, "HELLO DE VK5DGR ");
            double maxd = 0;
            for (int k = 0; k < 8; k++)
                if (gd.idx[k] < static_cast<int>(tx.size())) maxd = std::max(maxd, std::fabs(tx[gd.idx[k]] * 32768.0 - gd.val[k]));
            check(maxd < 0.05, mn + ": Tx samples match codec2's modulator", fmt("max |diff| %.4f of 16384", maxd));
            if (dump) {
                std::string base = std::string(dump) + "/golden_" + mn;
                FILE* fb = std::fopen((base + ".u8").c_str(), "wb");
                FILE* fs = std::fopen((base + "_tx.f32").c_str(), "wb");
                if (fb && fs) {
                    for (size_t k = 0; k < frames.size(); k++) std::fwrite(&frames[k][0], 1, frames[k].size(), fb);
                    for (size_t k = 0; k < tx.size(); k++) {
                        float v = tx[k] * 32768.0f;
                        std::fwrite(&v, 4, 1, fs);
                    }
                }
                if (fb) std::fclose(fb);
                if (fs) std::fclose(fs);
            }
        }

        // --- clean round trip, text ---
        {
            int n = 20 * 8000 / perFrame;   // 20 s
            std::vector<std::vector<unsigned char> > frames = makeFrames(m, n, 3);
            std::vector<float> tx = modulate(m, frames, "CQ CQ DE PY2XYZ ");
            check(static_cast<int>(tx.size()) == n * perFrame, mn + ": Tx makes 320 samples per codec frame");
            float peak = 0;
            for (size_t i = 0; i < tx.size(); i++) peak = std::max(peak, std::fabs(tx[i]));
            // 700D/E clip at exactly 16384/32768; 1600 is not clipped and its
            // 16 carriers + pilot peak a little higher (as in codec2)
            check(peak > 0.3f && peak <= (m == Mode::Fdv1600 ? 0.6f : 0.5001f), mn + ": Tx peak about 0.5", fmt("%.3f", peak));
            // 40 dB: a quiet noise floor around the signal, as off air (on
            // digital silence the OFDM receivers coast through the tail
            // decoding all-zero packets, which are valid codewords)
            Channel c;
            c.snrDb = 40;
            Score s = run(m, frames, applyChannel(tx, c));
            // acquisition costs 0.2-0.3 s (codec2 alike: 93 of 100 frames on 4 s)
            check(s.wrong == 0 && s.garbage <= 12 && s.correct >= s.sent - 8,
                  mn + ": clean channel, every frame after acquisition bit-exact", describe(s));
            check(s.okFlagged >= s.correct && s.okButWrong == 0, mn + ": clean frames flagged ok, garbage not");
            check(s.text.find("DE PY2XYZ") != std::string::npos, mn + ": text channel round trip", "'" + s.text.substr(0, 40) + "'");
            check(s.snr > (m == Mode::Fdv1600 ? 15.0f : 7.0f), mn + ": SNR estimate high on a clean channel", fmt("%.1f dB", s.snr));

            // processing in odd chunks gives the same frames
            Score s2 = run(m, frames, applyChannel(tx, c), kRandomChunks);
            Score s3 = run(m, frames, applyChannel(tx, c), 1);
            check(s2.correct == s.correct && s3.correct == s.correct && s2.received == s.received && s3.received == s.received &&
                      s2.text == s.text && s3.text == s.text,
                  mn + ": random and 1-sample chunks give the same result");
        }

        // --- frequency offset, clock offset, multipath, with some noise ---
        {
            int n = 30 * 8000 / perFrame;
            std::vector<std::vector<unsigned char> > frames = makeFrames(m, n, 5);
            std::vector<float> tx = modulate(m, frames);
            const double offs[2] = {50, -50};
            for (int k = 0; k < 2; k++) {
                Channel c;
                c.foffHz = offs[k];
                c.snrDb = 10;
                Score s = run(m, frames, applyChannel(tx, c));
                check(s.frameLoss() < 0.05 && std::fabs(s.foff - offs[k]) < 2.0,
                      mn + fmt(": %+.0f Hz offset (SNR 10 dB)", offs[k]), describe(s));
            }
            const double ppms[2] = {100, -100};
            for (int k = 0; k < 2; k++) {
                Channel c;
                c.ppm = ppms[k];
                c.snrDb = 10;
                Score s = run(m, frames, applyChannel(tx, c));
                check(s.frameLoss() < 0.05, mn + fmt(": %+.0f ppm sample clock (SNR 10 dB, 30 s)", ppms[k]), describe(s));
            }
            {
                Channel c;
                c.echoDelay = 16;
                c.echoGain = 0.5;
                c.snrDb = 10;
                Score s = run(m, frames, applyChannel(tx, c));
                // 1600 has no cyclic prefix: the echo's ISI and the notches it
                // puts across the 16 carriers cost about 0.25 % BER (as in C)
                check(s.frameLoss() < (m == Mode::Fdv1600 ? 0.2 : 0.02), mn + ": two-path 2 ms, -6 dB echo (SNR 10 dB)", describe(s));
            }
        }

        // --- AWGN at the published threshold, and 3 dB above ---
        {
            int n = 60 * 8000 / perFrame;
            std::vector<std::vector<unsigned char> > frames = makeFrames(m, n, 9);
            std::vector<float> tx = modulate(m, frames);
            const double thr = m == Mode::Fdv1600 ? 4.0 : m == Mode::Fdv700D ? -2.0 : 1.0;
            Channel c;
            c.seed = 77;
            c.snrDb = thr;
            Score s = run(m, frames, applyChannel(tx, c));
            // measured: 1600 BER 1.6 % (40 of its 52 bits are uncoded, so 56 %
            // of frames carry an error), 700D 1.5 % / 19 %, 700E 3.0 % / 27 %
            const double maxBer = m == Mode::Fdv700E ? 0.04 : 0.025;
            const double maxLoss = m == Mode::Fdv1600 ? 0.7 : m == Mode::Fdv700D ? 0.3 : 0.35;
            check(s.ber() < maxBer && s.frameLoss() < maxLoss, mn + fmt(": AWGN %+.0f dB (published threshold)", thr),
                  describe(s) + fmt(", lost/wrong %.3f", s.frameLoss()));
            // HRA_56_56 has codewords of weight 4: near threshold the decoder
            // sometimes lands on the wrong one and all checks hold (about 2 %
            // of 700E frames; codec2 decodes the same)
            const int allowed = m == Mode::Fdv700E ? s.received / 25 : s.received / 50;
            check(s.okButWrong <= allowed, mn + ": few wrong frames flagged ok at threshold", fmt("%.0f of %.0f", s.okButWrong, s.received));

            c.snrDb = thr + 3;
            Score s3 = run(m, frames, applyChannel(tx, c));
            check(m == Mode::Fdv1600 ? s3.ber() < 0.005 : s3.frameLoss() < 0.03, mn + fmt(": AWGN %+.0f dB (3 dB above)", thr + 3),
                  describe(s3) + fmt(", lost/wrong %.3f", s3.frameLoss()));
        }

        // --- noise only, silence, NaN ---
        {
            std::vector<float> noise(60 * 8000);
            std::mt19937 g(123);
            for (size_t i = 0; i < noise.size(); i++) noise[i] = static_cast<float>(0.1 * gauss(g));
            Rx rx(m);
            int frames = 0, okFrames = 0, syncCalls = 0, calls = 0;
            for (size_t p = 0; p < noise.size(); p += 160) {
                rx.process(&noise[p], 160);
                calls++;
                if (rx.sync()) syncCalls++;
                std::vector<unsigned char> b;
                FrameInfo info;
                while (rx.takeFrame(b, &info)) {
                    frames++;
                    if (info.ok) okFrames++;
                }
            }
            // FreeDV's own receivers false-sync on noise now and then (the
            // 1600 one even on its tentative state); what matters is that
            // nothing comes out flagged good and sync does not persist.
            check(okFrames <= (m == Mode::Fdv1600 ? frames / 4 + 2 : 0) && syncCalls * 10 < calls,
                  mn + ": 60 s of noise: no good frames, rarely in sync",
                  fmt("%.0f frames (%.0f ok), in sync %.1f%% of the time", frames, okFrames, 100.0 * syncCalls / calls));
            std::string junk = rx.takeText();
            (void)junk;

            Rx rx2(m);
            std::vector<float> zeros(8000 * 5, 0.0f), nans(8000 * 2, std::numeric_limits<float>::quiet_NaN());
            std::vector<float> infs(4000, std::numeric_limits<float>::infinity()), huge(4000, 1e30f);
            rx2.process(&zeros[0], zeros.size());
            rx2.process(&nans[0], nans.size());
            rx2.process(&infs[0], infs.size());
            rx2.process(&huge[0], huge.size());
            rx2.process(&zeros[0], 1);
            rx2.process(&zeros[0], 0);
            std::vector<unsigned char> b;
            int k = 0;
            while (rx2.takeFrame(b)) k++;
            check(std::isfinite(rx2.snrDb()) && std::isfinite(rx2.freqOffsetHz()), mn + ": silence, NaN, inf, 1e30: estimates stay finite",
                  fmt("%.0f frames, snr %.1f, foff %.1f", k, rx2.snrDb(), rx2.freqOffsetHz()));

            // and it still decodes afterwards
            std::vector<std::vector<unsigned char> > fr = makeFrames(m, 10 * 8000 / perFrame, 13);
            std::vector<float> tx = modulate(m, fr);
            Channel c;
            std::vector<float> in = applyChannel(tx, c);
            rx2.process(&in[0], in.size());
            int good = 0;
            FrameInfo info;
            while (rx2.takeFrame(b, &info))
                if (info.ok) good++;
            check(good > static_cast<int>(fr.size()) / 2, mn + ": decodes after the garbage", fmt("%.0f good frames", good));
            rx2.reset();
            check(!rx2.sync() && rx2.pendingFrames() == 0, mn + ": reset");
        }
    }

    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
