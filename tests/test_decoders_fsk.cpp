// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_decoders_fsk.cpp
//  Layer:  Tests (library libtuiradio-decoders)
//
//  What this file does
//  -------------------
//  Self-checking test of the CW, RTTY, NAVTEX and DSC decoders against the
//  generators in FskEncoders.h.  Prints PASS/FAIL per check and returns
//  nonzero if anything failed.  At 48000 and 12000 Hz, with white noise
//  for 15 dB SNR in 3 kHz:
//    - CW at 20 and 35 WPM: the second sending decodes exactly (the first
//      is used to learn the speed);
//    - RTTY 45.45 Bd / 170 Hz and 50 Bd / 450 Hz, normal and reversed
//      (found automatically): the text line decodes exactly;
//    - NAVTEX: the message (header, subject, body) exactly;
//    - DSC: an all-ships safety call and a distress call (format,
//      category, nature, MMSI);
//    - RTTY overs separated by 3 s of band noise at the signal's level (as
//      a receiver's AGC delivers a looped station): every over after the
//      first decodes exactly, nothing else is printed, the speed holds;
//    - reset(): decoding again after reset() gives the same text;
//    - CW settings: a speed set by hand prints a short over ("R TU", too
//      few key-downs to learn from) that Auto never prints; Weak
//      sensitivity decodes a signal at -4 dB SNR that Normal drops;
//    - NAVTEX settings: the space tone set by hand decodes a station next
//      to a stronger one that the search takes instead; a reversed signal
//      decodes on Auto and Reverse, not on Normal, status().inverted says
//      which; DSC with the polarity and the tones set by hand;
//    - noise only (20 s): no text from any decoder (CW also on Weak and
//      with a speed set by hand);
//    - CPU: seconds of audio decoded per CPU second, per decoder at 48 kHz.
//
//  How it fits in
//  --------------
//  Build from the repository root (scratch output anywhere):
//    c++ -std=c++11 -O2 -Wall -Wextra -pedantic-errors -Isrc src/dsp/Fft.cpp \
//        src/decoders/Codes.cpp src/decoders/Cw.cpp src/decoders/Rtty.cpp \
//        src/decoders/Navtex.cpp src/decoders/FskEncoders.cpp \
//        tests/test_decoders_fsk.cpp -o test_decoders_fsk
//
//  Contributing
//  ------------
//  Add a check per new decoder feature; keep the run under ~30 s.
// ============================================================================
#include "decoders/Codes.h"
#include "decoders/Cw.h"
#include "decoders/FskEncoders.h"
#include "decoders/Navtex.h"
#include "decoders/Rtty.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <string>
#include <vector>

using namespace dec;

namespace {

int g_failures = 0, g_checks = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

std::string show(const std::string& s) {
    std::string r;
    for (std::size_t i = 0; i < s.size(); ++i) r += s[i] == '\n' ? std::string("\\n") : std::string(1, s[i]);
    return r.size() > 400 ? r.substr(r.size() - 400) : r;
}

// Feeds the audio in uneven blocks; returns the text and adds the CPU time.
std::string run(Decoder& d, const std::vector<float>& a, double rate, double* cpu = nullptr) {
    std::string text;
    const std::clock_t c0 = std::clock();
    std::size_t i = 0, k = 0;
    const std::size_t sizes[] = {1000, 4096, 333, 2048, 7};
    while (i < a.size()) {
        const std::size_t n = std::min(sizes[k++ % 5], a.size() - i);
        d.process(&a[i], n, rate);
        i += n;
        d.takeText(text);
    }
    if (cpu) *cpu += static_cast<double>(std::clock() - c0) / CLOCKS_PER_SEC;
    return text;
}

const double kSnrDb = 15;

void noisy(std::vector<float>& a, double amp, double rate, unsigned seed, double snrDb = kSnrDb) {
    enc::addWhiteNoise(a, enc::noiseRmsForSnr(amp * amp / 2, snrDb, rate), seed);
}

struct Cpu {
    Cpu() : audio(0), cpu(0) {}
    double audio, cpu;
};
Cpu g_cpu[4];   // CW, RTTY, NAVTEX, DSC (48 kHz only)

const double kAmp = 0.3;

// ---- CW ----
void testCw(double rate, double wpm) {
    const std::string msg = "CQ CQ DE TUIRADIO DESIGNED BY DIDDY 73";
    // (sent twice in one transmission: the first letters of a transmission go to learning the
    //  speed, and after a pause of over a second the first element can be cut short while the
    //  levels re-adapt, as in the browser: "missing the first letter or so is the better trade")
    std::vector<float> a = enc::cwAudio(msg + " " + msg, wpm, 700, rate, kAmp, 1.0, 2.5);
    noisy(a, kAmp, rate, 11);
    CwDecoder d;
    double cpu = 0;
    const std::string t = run(d, a, rate, &cpu);
    if (rate == 48000) { g_cpu[0].audio += a.size() / rate; g_cpu[0].cpu += cpu; }
    char name[96];
    std::snprintf(name, sizeof name, "CW %g WPM at %g Hz: second sending exact", wpm, rate);
    check(t.find(" " + msg + "\n") != std::string::npos, name, "got [" + show(t) + "]");
    std::snprintf(name, sizeof name, "CW %g WPM at %g Hz: speed and tone", wpm, rate);
    const Status s = d.status();
    char det[96];
    std::snprintf(det, sizeof det, "wpm %.1f tone %.1f", d.wpm(), s.toneHz);
    check(std::fabs(d.wpm() - wpm) < wpm * 0.15 && std::fabs(s.toneHz - 700) < 10, name, det);
    // reset: the same again
    d.reset();
    const std::string t2 = run(d, a, rate);
    std::snprintf(name, sizeof name, "CW %g WPM at %g Hz: reset() then the same text", wpm, rate);
    check(t2 == t, name, "got [" + show(t2) + "]");
}

// ---- CW settings ----
// A speed set by hand: "R TU" has 7 key-downs, fewer than the 10 learning needs, so Auto prints
// nothing; at 20 WPM set by hand, 4 are enough and the whole over is printed. (The tone is set by
// hand on both, so only the speed setting differs.)
void testCwFixedWpm(double rate) {
    const std::string over = "R TU";
    const double kWpm = 20, kTone = 700, kLead = 1.0, kTail = 2.5;
    const unsigned kSeed = 11;
    std::vector<float> a = enc::cwAudio(over, kWpm, kTone, rate, kAmp, kLead, kTail);
    noisy(a, kAmp, rate, kSeed);
    CwDecoder autoD;
    autoD.setFixedTone(kTone);
    const std::string none = run(autoD, a, rate);
    char name[96];
    std::snprintf(name, sizeof name, "CW fixed WPM at %g Hz: a 7-key-down over is not printed on Auto", rate);
    check(none.find(over) == std::string::npos, name, "got [" + show(none) + "]");
    CwDecoder d;
    d.setFixedTone(kTone);
    d.setFixedWpm(kWpm);
    const std::string t = run(d, a, rate);
    std::snprintf(name, sizeof name, "CW fixed WPM at %g Hz: 20 WPM by hand: the over exact", rate);
    check(t == over + "\n", name, "got [" + show(t) + "]");
    std::snprintf(name, sizeof name, "CW fixed WPM at %g Hz: speed held, kept by reset(), range 5-60", rate);
    const bool held = std::fabs(d.dotMs() - 1200 / kWpm) < 1e-9 && d.fixedWpm() == kWpm && std::fabs(d.wpm() - kWpm) < 1;
    d.reset();
    const bool kept = d.fixedWpm() == kWpm && std::fabs(d.dotMs() - 1200 / kWpm) < 1e-9;
    // (after reset() the tone set by hand is in use from the first sample, so the levels settle
    //  differently and the first dot of the transmission can go while they do: "N TU")
    const std::string t2 = run(d, a, rate);
    const bool again = t2.find("TU\n") != std::string::npos;
    CwDecoder r;
    r.setFixedWpm(61);
    const bool hi = r.fixedWpm() == 0;
    r.setFixedWpm(4.9);
    const bool lo = r.fixedWpm() == 0;
    char det[96];
    std::snprintf(det, sizeof det, "held %d kept %d again %d range %d%d [%s]", held, kept, again, hi, lo, show(t2).c_str());
    check(held && kept && again && hi && lo, name, det);
}

// Weak sensitivity: at -4 dB SNR (in 3 kHz) the two levels are under 4x apart, so Normal never
// takes the signal; Weak (2.8x, and the key-down level may vary more) prints the call.
void testCwWeak(double rate) {
    const std::string msg = "CQ CQ DE TUIRADIO TUIRADIO K";
    const double kWpm = 20, kTone = 700, kLead = 1.0, kTail = 2.5, kWeakSnrDb = -4;
    const unsigned kSeed = 3;
    std::vector<float> a = enc::cwAudio(msg, kWpm, kTone, rate, kAmp, kLead, kTail);
    noisy(a, kAmp, rate, kSeed, kWeakSnrDb);
    CwDecoder normal;
    const std::string none = run(normal, a, rate);
    char name[96];
    std::snprintf(name, sizeof name, "CW weak at %g Hz: -4 dB SNR: Normal prints no call", rate);
    check(none.find("CQ DE TUIRADIO") == std::string::npos, name, "got [" + show(none) + "]");
    CwDecoder d;
    d.setSensitivity(1);
    const std::string t = run(d, a, rate);
    std::snprintf(name, sizeof name, "CW weak at %g Hz: -4 dB SNR: Weak prints the call", rate);
    check(t.find("CQ DE TUIRADIO") != std::string::npos, name, "got [" + show(t) + "]");
    std::snprintf(name, sizeof name, "CW weak at %g Hz: sensitivity clamped 0..1, kept by reset()", rate);
    d.reset();
    const bool kept = d.sensitivity() == 1;
    d.setSensitivity(5);
    const bool hi = d.sensitivity() == 1;
    d.setSensitivity(-1);
    check(kept && hi && d.sensitivity() == 0, name);
}

// ---- RTTY ----
void testRtty(double rate, double baud, double shift, bool reverse) {
    const std::string line = "THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG 0123456789";
    std::string text = "RYRYRY CQ CQ CQ DE TUIRADIO K\n";
    for (int i = 0; i < 4; ++i) text += line + "\n";
    std::vector<float> a = enc::rttyAudio(text, baud, shift, 1500, rate, reverse, kAmp);
    noisy(a, kAmp, rate, 22);
    RttyDecoder d;
    double cpu = 0;
    const std::string t = run(d, a, rate, &cpu);
    if (rate == 48000) { g_cpu[1].audio += a.size() / rate; g_cpu[1].cpu += cpu; }
    char name[128];
    std::snprintf(name, sizeof name, "RTTY %g/%g %s at %g Hz: text exact", baud, shift, reverse ? "reversed" : "normal", rate);
    check(t.find("\n" + line + "\n") != std::string::npos, name, "got [" + show(t) + "]");
    const Status s = d.status();
    char det[128];
    std::snprintf(det, sizeof det, "mode %s mark %.1f space %.1f reverse %d", s.mode.c_str(), d.markHz(), d.spaceHz(), d.reverse());
    std::snprintf(name, sizeof name, "RTTY %g/%g %s at %g Hz: tones, speed, polarity found", baud, shift, reverse ? "reversed" : "normal", rate);
    check(std::fabs(s.baud - baud) < 0.01 && std::fabs(d.markHz() - (1500 + shift / 2)) < 8 &&
              std::fabs(d.spaceHz() - (1500 - shift / 2)) < 8 && d.reverse() == reverse,
          name, det);
    if (!reverse && baud < 46) {
        d.reset();
        const std::string t2 = run(d, a, rate);
        std::snprintf(name, sizeof name, "RTTY %g/%g at %g Hz: reset() then the same text", baud, shift, rate);
        check(t2 == t, name, "got [" + show(t2) + "]");
    }
}

// ---- RTTY tuned by hand (the audio spectrum's S / M markers) ----
// A pair the automatic search cannot take (300 Hz is no standard shift):
// nothing decoded on Auto; with the tones and speed set by hand, the text.
void testRttyManual(double rate) {
    const std::string line = "THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG 0123456789";
    std::string text = "RYRYRY DE TUIRADIO\n";
    for (int i = 0; i < 3; ++i) text += line + "\n";
    const double kShift = 300, kCentre = 1150, kBaud = 75;
    std::vector<float> a = enc::rttyAudio(text, kBaud, kShift, kCentre, rate, false, kAmp);
    noisy(a, kAmp, rate, 22);
    RttyDecoder autoD;
    const std::string none = run(autoD, a, rate);
    char name[128];
    std::snprintf(name, sizeof name, "RTTY manual at %g Hz: a 300 Hz shift is not found on Auto", rate);
    check(none.find(line) == std::string::npos, name, "got [" + show(none) + "]");
    RttyDecoder d;
    d.setManualTones(kCentre - kShift / 2, kCentre + kShift / 2);
    d.setFixedBaud(kBaud);
    const std::string t = run(d, a, rate);
    std::snprintf(name, sizeof name, "RTTY manual at %g Hz: tones and speed by hand: text exact", rate);
    check(t.find("\n" + line + "\n") != std::string::npos, name, "got [" + show(t) + "]");
    std::snprintf(name, sizeof name, "RTTY manual at %g Hz: the tones stay where they were put", rate);
    check(std::fabs(d.markHz() - (kCentre + kShift / 2)) < 0.01 && std::fabs(d.spaceHz() - (kCentre - kShift / 2)) < 0.01 &&
              d.manualTones() && d.status().shiftHz == kShift,
          name);
    // Reversed on the air, tones by hand, polarity left to the decoder: found.
    std::vector<float> r = enc::rttyAudio(text, 45.45, 170, 1500, rate, true, kAmp);
    noisy(r, kAmp, rate, 22);
    RttyDecoder rd;
    rd.setManualTones(1415, 1585);
    const std::string rt = run(rd, r, rate);
    std::snprintf(name, sizeof name, "RTTY manual at %g Hz: reversed signal, tones by hand: text and polarity", rate);
    check(rt.find("\n" + line + "\n") != std::string::npos && rd.reverse() && rd.status().inverted, name, "got [" + show(rt) + "]");
    // Back to Auto: the search works again.
    rd.setManualTones(0, 0);
    rd.reset();
    std::snprintf(name, sizeof name, "RTTY manual at %g Hz: (0, 0) is Auto again", rate);
    check(!rd.manualTones(), name);
}

// ---- RTTY overs with loud noise between them ----
// A looped station as a receiver with AGC delivers it: each over, then 3 s in which the AGC lifts
// the band noise to about the signal's level. (Once, the noise's flicker was read as 75 baud and
// the decoder stayed there: every over after the first gap came out as rubbish.)
std::vector<float> bandNoise(std::size_t n, double rms, double rate, unsigned seed) {
    std::vector<float> x(n, 0.f);
    enc::addWhiteNoise(x, 1.0, seed);
    const double a = 1 - std::exp(-2 * 3.14159265358979 * 2500 / rate);   // ~3 kHz passband
    double l1 = 0, l2 = 0, l3 = 0, hp = 0, sum = 0;
    for (std::size_t i = 0; i < n; ++i) {
        l1 += a * (x[i] - l1); l2 += a * (l1 - l2); l3 += a * (l2 - l3);
        hp += 0.01 * (l3 - hp);                                             // (and no DC)
        x[i] = static_cast<float>(l3 - hp);
        sum += x[i] * x[i];
    }
    const double g = rms / std::sqrt(sum / std::max<std::size_t>(1, n));
    for (std::size_t i = 0; i < n; ++i) x[i] = static_cast<float>(x[i] * g);
    return x;
}

void testRttyOvers(double rate, double baud, double shift) {
    const std::string over = "CQ CQ CQ DE TUIRADIO TUIRADIO PSE K";
    std::vector<float> a;
    const int kOvers = 5;
    for (int k = 0; k < kOvers; ++k) {
        std::vector<float> o = enc::rttyAudio("\n" + over + "\n", baud, shift, 1500, rate, false, kAmp);
        noisy(o, kAmp, rate, 60 + k);
        enc::append(a, o);
        enc::append(a, bandNoise(static_cast<std::size_t>(3 * rate), kAmp / std::sqrt(2.0), rate, 70 + k));
    }
    RttyDecoder d;
    const std::string t = run(d, a, rate);
    // every over after the first (which goes partly to finding tones and speed) exactly, and
    // nothing else: no rubbish from the noise between them
    int good = 0, bad = 0, line = 0;
    std::size_t p = 0;
    while (p < t.size()) {
        std::size_t e = t.find('\n', p);
        if (e == std::string::npos) e = t.size();
        const std::string l = t.substr(p, e - p);
        if (line++ > 0 && !l.empty()) { if (l == over) ++good; else ++bad; }
        p = e + 1;
    }
    char name[128], det[64];
    std::snprintf(name, sizeof name, "RTTY %g/%g at %g Hz: overs with loud noise between: each decodes", baud, shift, rate);
    std::snprintf(det, sizeof det, "%d good, %d bad; ", good, bad);
    check(good == kOvers - 1 && bad == 0, name, det + std::string("got [") + show(t) + "]");
    std::snprintf(name, sizeof name, "RTTY %g/%g at %g Hz: overs with loud noise between: speed kept", baud, shift, rate);
    check(std::fabs(d.status().baud - baud) < 0.01, name, d.status().mode);
}

// ---- NAVTEX ----
const std::string kNavBody = "051200 UTC OCT 26\nTUIRADIO NAVTEX TEST\nGALE WARNING: DOVER, WIGHT: SW 7 TO SEVERE GALE 9, VEERING NW LATER.";
const std::string kNavMsg = "ZCZC SA23\n" + kNavBody + "\nNNNN\n";
const std::string kNavWant = "Station S \xC2\xB7 Navigational warning \xC2\xB7 No. 23\n" + kNavBody + "\n\n";
const double kNavCentre = 1500, kNavShift = 170;
const int kNavPhasing = 144;

void testNavtex(double rate) {
    const std::string& body = kNavBody;
    const std::string& msg = kNavMsg;
    std::vector<float> a = enc::silence(0.5, rate);
    enc::append(a, enc::navtexAudio(msg, rate, 1500, kAmp, 144));
    noisy(a, kAmp, rate, 33);
    NavtexDecoder d;
    double cpu = 0;
    const std::string t = run(d, a, rate, &cpu);
    if (rate == 48000) { g_cpu[2].audio += a.size() / rate; g_cpu[2].cpu += cpu; }
    const std::string& want = kNavWant;
    char name[96];
    std::snprintf(name, sizeof name, "NAVTEX at %g Hz: message exact (header, subject, body)", rate);
    check(t == want, name, "got [" + show(t) + "]");
    std::snprintf(name, sizeof name, "NAVTEX at %g Hz: messages() holds it", rate);
    check(d.messages().size() == 1 && d.messages()[0].done && d.messages()[0].id == "SA23" && d.messages()[0].text == body, name);
    d.reset();
    const std::string t2 = run(d, a, rate);
    std::snprintf(name, sizeof name, "NAVTEX at %g Hz: reset() then the same text", rate);
    check(t2 == t, name, "got [" + show(t2) + "]");
}

// ---- NAVTEX settings ----
// The space tone by hand: a second station twice as loud 700 Hz higher, sending all the while.
// The search takes the stronger pair and our message is lost; with the space set to ours
// (1415 Hz), ours exactly (the other is 500 Hz away from both detectors).
void testNavtexManual(double rate) {
    const double kOtherCentre = 2200, kOtherAmp = 2 * kAmp, kSpace = kNavCentre - kNavShift / 2;
    std::string other = "ZCZC OE01\nOTHER STATION";
    for (int i = 0; i < 20; ++i) other += " TEXT";
    other += "\nNNNN\n";
    std::vector<float> a = enc::silence(0.5, rate);
    enc::append(a, enc::navtexAudio(kNavMsg, rate, kNavCentre, kAmp, kNavPhasing));
    const std::vector<float> b = enc::navtexAudio(other, rate, kOtherCentre, kOtherAmp, kNavPhasing);
    for (std::size_t i = 0; i < a.size() && i < b.size(); ++i) a[i] += b[i];
    noisy(a, kAmp, rate, 33);
    NavtexDecoder autoD;
    const std::string lost = run(autoD, a, rate);
    char name[112];
    std::snprintf(name, sizeof name, "NAVTEX manual at %g Hz: beside a stronger station, Auto loses ours", rate);
    check(lost.find("TUIRADIO NAVTEX TEST") == std::string::npos, name, "got [" + show(lost) + "]");
    NavtexDecoder d;
    d.setManualSpace(kSpace);
    const std::string t = run(d, a, rate);
    std::snprintf(name, sizeof name, "NAVTEX manual at %g Hz: space set by hand: our message exact", rate);
    check(t == kNavWant, name, "got [" + show(t) + "]");
    const Status s = d.status();
    std::snprintf(name, sizeof name, "NAVTEX manual at %g Hz: tones stay, kept by reset(), range 250-3000", rate);
    d.reset();
    const bool kept = d.manualSpace() == kSpace && d.spaceHz() == kSpace && d.markHz() == kSpace + kNavShift;
    NavtexDecoder r;
    r.setManualSpace(249);
    const bool lo = r.manualSpace() == 0;
    r.setManualSpace(3001);
    check(s.toneHz == kSpace + kNavShift && s.shiftHz == kNavShift && kept && lo && r.manualSpace() == 0, name);
}

// Polarity: the same message with the tones swapped (1 bits on the lower tone, as a receiver on
// the other sideband gives it). Auto and Reverse decode it, Normal does not; inverted says so.
void testNavtexPolarity(double rate) {
    std::vector<float> a = enc::silence(0.5, rate);
    enc::append(a, enc::fskAudio(enc::navtexBits(enc::navtexSlots(kNavMsg, kNavPhasing)), 100, kNavCentre, -kNavShift, rate, kAmp));
    noisy(a, kAmp, rate, 33);
    const int pols[] = {NavtexDecoder::kPolarityAuto, NavtexDecoder::kPolarityNormal, NavtexDecoder::kPolarityReverse};
    const char* names[] = {"Auto", "Normal", "Reverse"};
    for (int i = 0; i < 3; ++i) {
        NavtexDecoder d;
        d.setPolarity(pols[i]);
        const std::string t = run(d, a, rate);
        const bool expectText = pols[i] != NavtexDecoder::kPolarityNormal;
        char name[112];
        std::snprintf(name, sizeof name, "NAVTEX polarity at %g Hz: reversed signal on %s: %s", rate, names[i],
                      expectText ? "message exact, inverted" : "nothing");
        check(expectText ? t == kNavWant && d.status().inverted && d.polarity() == pols[i] : t.empty(), name,
              "got [" + show(t) + "]");
    }
    // the normal signal: Normal decodes it, not inverted; an unknown value is Auto
    std::vector<float> n = enc::silence(0.5, rate);
    enc::append(n, enc::navtexAudio(kNavMsg, rate, kNavCentre, kAmp, kNavPhasing));
    noisy(n, kAmp, rate, 33);
    NavtexDecoder d;
    d.setPolarity(NavtexDecoder::kPolarityNormal);
    const std::string t = run(d, n, rate);
    d.reset();
    const bool kept = d.polarity() == NavtexDecoder::kPolarityNormal;
    NavtexDecoder r;
    r.setPolarity(3);
    char name[112];
    std::snprintf(name, sizeof name, "NAVTEX polarity at %g Hz: normal signal on Normal: exact, not inverted; kept, 3 = Auto", rate);
    check(t == kNavWant && !d.status().inverted && kept && r.polarity() == NavtexDecoder::kPolarityAuto, name,
          "got [" + show(t) + "]");
}

// ---- DSC ----
// An all-ships safety call and a distress call, each after a dot pattern, the pair twice.
std::vector<float> dscTestAudio(double rate) {
    std::vector<int> bits = enc::dscBits(enc::dscAllShipsFields(108, "235009876"));
    std::vector<int> dots;
    for (int i = 0; i < 300; ++i) dots.push_back(i & 1);
    bits.insert(bits.end(), dots.begin(), dots.end());
    const std::vector<int> b2 = enc::dscBits(enc::dscDistressFields("232123456", 105));
    bits.insert(bits.end(), b2.begin(), b2.end());
    bits.insert(bits.end(), dots.begin(), dots.end());
    std::vector<int> twice(bits);
    twice.insert(twice.end(), bits.begin(), bits.end());   // the demo loops the pair
    std::vector<float> a = enc::silence(0.5, rate);
    enc::append(a, enc::dscAudio(twice, rate, 1500, kAmp));
    noisy(a, kAmp, rate, 44);
    return a;
}
const std::string kDscSafety = "Safety \xC2\xB7 all ships \xC2\xB7 from MMSI 235009876\n";
const std::string kDscDistress = "Distress (sinking) \xC2\xB7 all ships \xC2\xB7 from MMSI 232123456\n";

// DSC with the settings: polarity Normal and the tones by hand decode both calls (not inverted);
// Reverse reads every symbol upside down: no call.
void testDscSettings(double rate) {
    const std::vector<float> a = dscTestAudio(rate);
    DscDecoder autoD;
    run(autoD, a, rate);
    DscDecoder d;
    d.setPolarity(NavtexDecoder::kPolarityNormal);
    d.setManualSpace(kNavCentre - kNavShift / 2);
    const std::string t = run(d, a, rate);
    char name[112];
    std::snprintf(name, sizeof name, "DSC settings at %g Hz: Normal, tones by hand: both calls, not inverted", rate);
    check(t.find(kDscSafety) != std::string::npos && t.find(kDscDistress) != std::string::npos && !d.status().inverted &&
              !autoD.status().inverted && d.status().toneHz == kNavCentre + kNavShift / 2,
          name, "got [" + show(t) + "]");
    DscDecoder rev;
    rev.setPolarity(NavtexDecoder::kPolarityReverse);
    const std::string none = run(rev, a, rate);
    std::snprintf(name, sizeof name, "DSC settings at %g Hz: Reverse on a normal signal: no call, inverted", rate);
    check(none.find(kDscSafety) == std::string::npos && none.find(kDscDistress) == std::string::npos && rev.status().inverted,
          name, "got [" + show(none) + "]");
}

void testDsc(double rate) {
    const std::vector<float> a = dscTestAudio(rate);
    DscDecoder d;
    double cpu = 0;
    const std::string t = run(d, a, rate, &cpu);
    if (rate == 48000) { g_cpu[3].audio += a.size() / rate; g_cpu[3].cpu += cpu; }
    const std::string& safety = kDscSafety;
    const std::string& distress = kDscDistress;
    char name[96];
    std::snprintf(name, sizeof name, "DSC at %g Hz: safety call to all ships", rate);
    check(t.find(safety) != std::string::npos, name, "got [" + show(t) + "]");
    std::snprintf(name, sizeof name, "DSC at %g Hz: distress call (sinking)", rate);
    check(t.find(distress) != std::string::npos, name, "got [" + show(t) + "]");
    bool fields = false;
    for (std::size_t i = 0; i < d.calls().size(); ++i) {
        const DscCall& c = d.calls()[i];
        if (c.format == "Distress" && c.category == "Distress" && c.nature == "sinking" && c.from == "232123456") fields = true;
    }
    std::snprintf(name, sizeof name, "DSC at %g Hz: call fields (format, category, nature, MMSI)", rate);
    check(fields, name);
    std::snprintf(name, sizeof name, "DSC at %g Hz: no garbled calls", rate);
    {
        bool clean = true;
        std::size_t p = 0;
        while (p < t.size()) {
            const std::size_t e = t.find('\n', p);
            const std::string l = t.substr(p, e - p + 1);
            if (l != safety && l != distress) clean = false;
            p = e == std::string::npos ? t.size() : e + 1;
        }
        check(clean && !t.empty(), name, "got [" + show(t) + "]");
    }
    d.reset();
    const std::string t2 = run(d, a, rate);
    std::snprintf(name, sizeof name, "DSC at %g Hz: reset() then the same text", rate);
    check(t2 == t, name, "got [" + show(t2) + "]");
}

void testNoise(double rate) {
    std::vector<float> a = enc::silence(20, rate);
    noisy(a, kAmp, rate, 55);
    CwDecoder cw, cwWeak, cwFixed;
    cwWeak.setSensitivity(1);
    cwFixed.setFixedWpm(20);
    cwFixed.setSensitivity(1);
    RttyDecoder rtty;
    NavtexDecoder nav;
    DscDecoder dsc;
    const std::string t1 = run(cw, a, rate), t2 = run(rtty, a, rate), t3 = run(nav, a, rate), t4 = run(dsc, a, rate);
    char name[64];
    std::snprintf(name, sizeof name, "noise only 20 s at %g Hz: CW silent", rate);
    check(t1.empty(), name, "got [" + show(t1) + "]");
    const std::string t5 = run(cwWeak, a, rate), t6 = run(cwFixed, a, rate);
    std::snprintf(name, sizeof name, "noise only 20 s at %g Hz: CW Weak silent", rate);
    check(t5.empty(), name, "got [" + show(t5) + "]");
    std::snprintf(name, sizeof name, "noise only 20 s at %g Hz: CW Weak + 20 WPM by hand silent", rate);
    check(t6.empty(), name, "got [" + show(t6) + "]");
    std::snprintf(name, sizeof name, "noise only 20 s at %g Hz: RTTY silent", rate);
    check(t2.empty(), name, "got [" + show(t2) + "]");
    std::snprintf(name, sizeof name, "noise only 20 s at %g Hz: NAVTEX silent", rate);
    check(t3.empty(), name, "got [" + show(t3) + "]");
    std::snprintf(name, sizeof name, "noise only 20 s at %g Hz: DSC silent", rate);
    check(t4.empty(), name, "got [" + show(t4) + "]");
}

}  // namespace

int main() {
    const double rates[] = {48000, 12000};
    for (int r = 0; r < 2; ++r) {
        const double rate = rates[r];
        testCw(rate, 20);
        testCw(rate, 35);
        testCwFixedWpm(rate);
        testCwWeak(rate);
        testRtty(rate, 45.45, 170, false);
        testRtty(rate, 45.45, 170, true);
        testRtty(rate, 50, 450, false);
        testRtty(rate, 50, 450, true);
        testRttyManual(rate);
        testRttyOvers(rate, 45.45, 170);
        testRttyOvers(rate, 50, 450);
        testNavtex(rate);
        testNavtexManual(rate);
        testNavtexPolarity(rate);
        testDsc(rate);
        testDscSettings(rate);
        testNoise(rate);
    }
    const char* names[] = {"CW", "RTTY (with twin)", "NAVTEX", "DSC"};
    for (int i = 0; i < 4; ++i)
        if (g_cpu[i].cpu > 0)
            std::printf("CPU  %-17s %.0f s of 48 kHz audio per CPU second\n", names[i], g_cpu[i].audio / g_cpu[i].cpu);
    std::printf("%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
