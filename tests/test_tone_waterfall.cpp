// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_tone_waterfall.cpp
//  Layer:  Tests (DSP, app, the interface)
//
//  What this file does
//  -------------------
//  The tone waterfall and the coloured decodes (D58, §6o):
//    - dsp::ToneWaterfall: a row each 0.1 s whatever the block size, more
//      windows a hop when the hop is longer than the window, the queue
//      bounded, bins up to the top asked; FT8-like tones 6.25 Hz apart peak
//      in different columns; a sine's level; the CPU it costs per second of
//      sound (printed);
//    - the decodes' classes, labels and safety (ToneDecodes.h);
//    - the real interface offscreen (TestScreen, 160 x 50, the demo band):
//      the tone waterfall only for FT8 / FT4 / JS8 / MTX, its place (band
//      view, bar 1, tone waterfall, audio panel, bar 2, decoder panel), bar 2
//      moving the tone waterfall and the audio panel together (the audio
//      panel 6 rows, the band view unchanged), bar 1 trading the band view's
//      rows with the tone waterfall's, a resize going to the band view, the
//      sizes kept in the store; the big panel (m, P, JS8 p) with the tone
//      waterfall at its bottom only and its two bars; decode lines in their
//      colours, a label at its frequency's column, a hostile callsign shown
//      literally.
//  `--dump` prints the normal and the big layout (160 x 50) as text.
//  Prints PASS/FAIL per check; returns nonzero if anything failed.
//
//  How it fits in
//  --------------
//  Links the app (without main.o) and every library, as test_ui_layout.
// ============================================================================
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>
#include <sys/time.h>
#include <unistd.h>

#include <graphicx/actions.h>
#include <graphicx/testing.h>

#include "app/Options.h"
#include "app/Radio.h"
#include "app/Source.h"
#include "app/Store.h"
#include "app/ToneDecodes.h"
#include "app/Ui.h"
#include "dsp/ToneWaterfall.h"

namespace {

int g_checks = 0, g_failures = 0;
void check(bool ok, const std::string& what, const std::string& detail = std::string()) {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", what.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

const double kPi = 3.14159265358979323846;
const double kRate = 48000;
const std::size_t kBlock = 960;           // 20 ms, as the sound card's blocks
const double kFt8Spacing = 6.25;          // Hz between FT8's tones
const double kFt8Symbol = 0.16;           // seconds a symbol
const int kFt8Tones = 8;

// Stereo sound: a tone whose frequency each `hold` seconds steps through
// `tones` (Hz), amplitude a.
std::vector<float> toneSet(const std::vector<double>& tones, double hold, double a) {
    const std::size_t per = static_cast<std::size_t>(hold * kRate + 0.5);
    std::vector<float> out(2 * per * tones.size());
    double phase = 0;
    for (std::size_t k = 0; k < tones.size(); ++k)
        for (std::size_t i = 0; i < per; ++i) {
            phase += 2 * kPi * tones[k] / kRate;   // (continuous phase, as FSK)
            const float v = static_cast<float>(a * std::sin(phase));
            out[2 * (k * per + i)] = out[2 * (k * per + i) + 1] = v;
        }
    return out;
}

// Pushed block by block; the rows taken after each block (as the screen
// takes them each frame) into `rows`, unless null (left waiting).
void pushAll(dsp::ToneWaterfall& w, const std::vector<float>& stereo, double rate, std::size_t block, double t0,
             std::vector<dsp::ToneRow>* rows = 0) {
    const std::size_t frames = stereo.size() / 2;
    for (std::size_t at = 0; at < frames; at += block) {
        const std::size_t n = std::min(block, frames - at);
        w.push(&stereo[2 * at], n, rate, t0 + static_cast<double>(at + n - 1) / rate);
        if (rows) w.take(*rows);
    }
}

std::size_t peakBin(const std::vector<float>& db) {
    return static_cast<std::size_t>(std::max_element(db.begin(), db.end()) - db.begin());
}

// The DSP part.
void testDsp() {
    // ---- a row each hop, whatever the blocks
    {
        dsp::ToneWaterfall w;
        const double kOnBin = 171 * kRate / dsp::kToneFftSize;   // 1001.95 Hz: on a bin's centre
        std::vector<double> one(1, kOnBin);
        std::vector<dsp::ToneRow> rows;
        pushAll(w, toneSet(one, 10.0, 0.5), kRate, 333, 0, &rows);   // (odd blocks)
        bool even = rows.size() == 100;
        for (std::size_t i = 1; i < rows.size(); ++i) even = even && std::fabs(rows[i].time - rows[i - 1].time - dsp::kToneHopSeconds) < 1e-9;
        check(even, "rows: 100 in 10 s, 0.1 s apart (blocks of 333 frames)", std::to_string(rows.size()));
        check(w.ffts() == static_cast<std::size_t>(10 * kRate / (dsp::kToneFftSize / 2)),
              "48 kHz: an 8192-point FFT every 4096 samples (11.7 a second, 1-2 a hop)", std::to_string(w.ffts()) + " FFTs");
        check(!rows.empty() && std::fabs(rows.back().time - (10.0 - 1 / kRate)) < 1e-9, "a row's time: its hop's last sample");
        check(!rows.empty() && std::fabs(rows[0].binHz - kRate / dsp::kToneFftSize) < 1e-9 && rows[0].db.size() == dsp::kToneFftSize / 2 + 1,
              "bins of 5.86 Hz from 0 to half the rate");
        const std::size_t k = rows.empty() ? 0 : peakBin(rows.back().db);
        check(!rows.empty() && std::fabs(rows.back().db[k] - (-6.02)) < 0.1 && k == 171,
              "a sine of amplitude 0.5 on bin 171 (1002 Hz): its bin reads -6.02 dBFS", rows.empty() ? "" : std::to_string(rows.back().db[k]));
    }
    // ---- a short burst anywhere in a hop reaches that hop's row (48 and 96 kHz)
    {
        const double rates[] = {kRate, 2 * kRate};
        const double kBurstSeconds = 0.004, kBurstHz = 2000, kBurstAmplitude = 0.5;
        const double kHeardDb = -40;   // a 4 ms burst at -6 dB weight reads about -32 dBFS
        const int kPlaces = 20;        // places across a hop
        for (int ri = 0; ri < 2; ++ri) {
            const double rate = rates[ri];
            const std::size_t hop = static_cast<std::size_t>(dsp::kToneHopSeconds * rate + 0.5);
            int heard = 0;
            double weakest = 0;
            for (int place = 0; place < kPlaces; ++place) {
                dsp::ToneWaterfall w;
                std::vector<float> s(static_cast<std::size_t>(2 * rate), 0.0f);   // 1 s of silence...
                const std::size_t len = static_cast<std::size_t>(kBurstSeconds * rate);
                const std::size_t at = 5 * hop + place * (hop - len) / (kPlaces - 1);   // ...and a burst somewhere in hop 5
                for (std::size_t i = 0; i < len; ++i)
                    s[2 * (at + i)] = s[2 * (at + i) + 1] = static_cast<float>(kBurstAmplitude * std::sin(2 * kPi * kBurstHz * i / rate));
                std::vector<dsp::ToneRow> rows;
                pushAll(w, s, rate, kBlock, 0, &rows);
                // (in hop 5's row, or the next one's when it is in a window that ends after hop 5)
                double level = -200;
                for (std::size_t r = 5; r <= 6 && r < rows.size(); ++r) {
                    const std::size_t b = static_cast<std::size_t>(kBurstHz / rows[r].binHz + 0.5);
                    level = std::max(level, static_cast<double>(rows[r].db[b]));
                }
                weakest = place == 0 ? level : std::min(weakest, level);
                heard += level > kHeardDb;
            }
            check(heard == kPlaces, std::string("a 4 ms burst at any of 20 places in a hop is in its row or the next (") + (ri ? "96" : "48") + " kHz)",
                  std::to_string(heard) + " of 20, the weakest " + std::to_string(weakest) + " dBFS");
        }
    }
    // ---- the queue bounded, the top bin
    {
        dsp::ToneWaterfall w;
        w.setTopHz(3000);
        std::vector<double> one(1, 1500);
        pushAll(w, toneSet(one, 10.0, 0.1), kRate, kBlock, 0);   // (nobody takes them)
        std::vector<dsp::ToneRow> rows;
        w.take(rows);
        check(rows.size() == dsp::kMaxToneRows && w.dropped() == 100 - dsp::kMaxToneRows, "not taken: at most kMaxToneRows wait, the oldest dropped",
              std::to_string(rows.size()) + " kept, " + std::to_string(w.dropped()) + " dropped");
        check(!rows.empty() && rows[0].db.size() == static_cast<std::size_t>(3000 * dsp::kToneFftSize / kRate) + 1,
              "setTopHz(3000): bins 0 ... 3 kHz only", rows.empty() ? "" : std::to_string(rows[0].db.size()));
    }
    // ---- FT8-like: 8 tones 6.25 Hz apart, each peaks in its own column
    {
        const double kBase = 1000;
        std::vector<double> tones;
        for (int k = 0; k < kFt8Tones; ++k) tones.push_back(kBase + k * kFt8Spacing);
        // held three symbols each (as FT8's repeated symbols): some rows' windows lie inside one tone
        const double hold = 3 * kFt8Symbol;
        dsp::ToneWaterfall w;
        std::vector<dsp::ToneRow> rows;
        pushAll(w, toneSet(tones, hold, 0.3), kRate, kBlock, 0, &rows);
        const double window = dsp::kToneFftSize / kRate;
        std::vector<std::set<std::size_t> > peaks(kFt8Tones);
        for (std::size_t r = 0; r < rows.size(); ++r) {
            // (a row's windows end within its hop: the earliest starts a hop and a window back)
            const double end = rows[r].time, start = end - dsp::kToneHopSeconds - window;
            const int k = static_cast<int>(std::floor(start / hold));
            if (k < 0 || k >= kFt8Tones || end > (k + 1) * hold) continue;   // the window across two tones
            peaks[static_cast<std::size_t>(k)].insert(peakBin(rows[r].db));
        }
        bool clean = true, rising = true;
        std::set<std::size_t> all;
        std::string got;
        for (int k = 0; k < kFt8Tones; ++k) {
            const std::set<std::size_t>& p = peaks[static_cast<std::size_t>(k)];
            const std::size_t want = static_cast<std::size_t>(tones[static_cast<std::size_t>(k)] * dsp::kToneFftSize / kRate + 0.5);
            clean = clean && p.size() == 1 && *p.begin() == want;
            if (!p.empty()) {
                all.insert(*p.begin());
                got += std::to_string(*p.begin()) + " ";
                if (k > 0 && !peaks[static_cast<std::size_t>(k - 1)].empty()) rising = rising && *p.begin() > *peaks[static_cast<std::size_t>(k - 1)].begin();
            }
        }
        check(clean && rising && all.size() == static_cast<std::size_t>(kFt8Tones),
              "FT8's 8 tones, 6.25 Hz apart (1.07 bins): each in its own bin, one bin further each", got);
        // at FT8's own 0.16 s a symbol (a window, 0.17 s, always straddles two):
        dsp::ToneWaterfall f;
        std::vector<double> seq;
        for (int rep = 0; rep < 4; ++rep)
            for (int k = 0; k < kFt8Tones; ++k) seq.push_back(kBase + k * kFt8Spacing);
        std::vector<dsp::ToneRow> fr;
        pushAll(f, toneSet(seq, kFt8Symbol, 0.3), kRate, kBlock, 0, &fr);
        std::set<std::size_t> spread;
        for (std::size_t r = 0; r < fr.size(); ++r) spread.insert(peakBin(fr[r].db));
        check(spread.size() >= 6, "FT8 at its real speed: the rows' peaks spread over the tones' columns",
              std::to_string(spread.size()) + " different peak bins in " + std::to_string(fr.size()) + " rows");
    }
    // ---- CPU: per second of sound (48 kHz, bins to 3 kHz, as TUIRadio runs it)
    {
        dsp::ToneWaterfall w;
        w.setTopHz(3000);
        std::vector<double> tones;
        for (int k = 0; k < kFt8Tones; ++k) tones.push_back(1000 + k * kFt8Spacing);
        const double kSeconds = 60;
        std::vector<float> s;
        while (s.size() < static_cast<std::size_t>(2 * kSeconds * kRate)) {
            std::vector<float> part = toneSet(tones, kFt8Symbol, 0.3);
            s.insert(s.end(), part.begin(), part.end());
        }
        s.resize(static_cast<std::size_t>(2 * kSeconds * kRate));
        const std::chrono::steady_clock::time_point a = std::chrono::steady_clock::now();
        std::vector<dsp::ToneRow> rows;
        for (std::size_t at = 0; at < s.size() / 2; at += kBlock) {
            w.push(&s[2 * at], kBlock, kRate, static_cast<double>(at) / kRate);
            w.take(rows);   // (as the screen takes them)
            rows.clear();
        }
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count();
        const double perSecond = ms / kSeconds;
        check(perSecond < 10, "CPU: the tone waterfall costs well under 1 % of a core",
              std::to_string(perSecond) + " ms per second of sound (" + std::to_string(perSecond / 10) + " % of one core; " +
                  std::to_string(w.ffts()) + " FFTs)");
    }
}

// Classes, labels, safety.
void testClasses() {
    using app::DecodeClass;
    dec::FtxDecode d;
    d.text = "CQ G4OGR IO81";
    d.type = "CQ";
    d.cq = true;
    d.caller = "G4OGR";
    d.freq = 1234;
    d.slotTime = 1000;
    d.slotSeconds = 15;
    d.line = "120000 -10 +0.1 1234  CQ G4OGR IO81\n";
    app::ToneDecode t = app::ftxToneDecode(d);
    check(t.cls == DecodeClass::Cq && t.label == "G4OGR" && t.hz == 1234 && t.slotEnd == 1015 && t.line.find('\n') == std::string::npos,
          "FT8 CQ: class CQ, the caller labelled at its frequency, its slot's end; the line without its newline");
    d.text = "QRZ G4OGR IO81";
    check(app::ftxClass(d) == DecodeClass::Cq, "QRZ: as a CQ");
    dec::FtxDecode r;
    r.caller = "W9XYZ";
    r.callee = "K1ABC";
    const char* byes[] = {"RR73", "73", "RRR"};
    for (int i = 0; i < 3; ++i) {
        r.type = byes[i];
        check(app::ftxClass(r) == DecodeClass::Bye, std::string("goodbye: ") + byes[i]);
    }
    r.type = "report";
    check(app::ftxClass(r) == DecodeClass::Other, "a report: other");
    r.toMe = true;
    check(app::ftxClass(r) == DecodeClass::ToMe, "to my call: to me");
    r.type = "RR73";
    check(app::ftxClass(r) == DecodeClass::ToMe, "a goodbye to my call: still to me");
    dec::FtxDecode f;
    f.text = "TNX BOB 73";
    f.type = "text";
    check(app::ftxToneDecode(f).label == "TNX" && app::ftxClass(f) == DecodeClass::Other, "free text: its first word labelled");
    // JS8
    dec::Js8Line j;
    j.text = "120000 A  -5 +0.2 1500  K1ABC: @ALLCALL CQ CQ FN42";
    j.body = "K1ABC: @ALLCALL CQ CQ FN42";
    j.frame = true;
    j.cq = true;
    j.from = "K1ABC";
    j.offset = 1500;
    j.time = 990;
    j.periodSeconds = 15;
    t = app::js8ToneDecode(j);
    check(t.cls == DecodeClass::Cq && t.label == "K1ABC" && t.hz == 1500 && t.slotEnd == 1005, "JS8 CQ frame: CQ, its sender at its offset");
    j.cq = false;
    j.toMe = true;
    check(app::js8ToneDecode(j).cls == DecodeClass::ToMe, "JS8 directed to my call: to me");
    j.toMe = false;
    j.from.clear();
    j.body = "HELLO WORLD";
    check(app::js8ToneDecode(j).cls == DecodeClass::Other && app::js8ToneDecode(j).label == "HELLO", "JS8 data frame: other, its first word");
    j.frame = false;
    check(app::js8ToneDecode(j).label.empty(), "JS8 message line: no label (its frames have them)");
    // safety
    app::ToneDecode h;
    h.line = "[good]K1\x1b]0;pwn\x07 \x1b[2J";
    h.label = "[bad]\x1b[31m<X>\xE2\x80\xAE" "VERYLONGCALLSIGN";
    h.hz = 1000;
    h.slotEnd = 1;
    app::ToneDecode s = app::safeToneDecode(h);
    bool controls = false;
    for (std::size_t i = 0; i < s.line.size(); ++i) controls = controls || static_cast<unsigned char>(s.line[i]) < 0x20;
    for (std::size_t i = 0; i < s.label.size(); ++i) controls = controls || static_cast<unsigned char>(s.label[i]) < 0x20;
    check(!controls && s.line.compare(0, 8, "[good]K1") == 0 && s.label.compare(0, 5, "[bad]") == 0 && s.label.size() <= app::kMaxToneLabelBytes &&
              s.label.find("\xE2\x80\xAE") == std::string::npos,
          "hostile text: no control byte, no bidi override, the label cut short; tag-like text kept (shown literally)", s.label);
    h.hz = std::nan("");
    check(app::safeToneDecode(h).label.empty(), "a NaN frequency: no label");
}

// ---- the interface

void run(app::Ui& ui, gfx::ui::TestScreen& screen, double seconds) {
    const int frames = static_cast<int>(seconds * 30);
    for (int i = 0; i < frames; ++i) {
        ui.tick();
        screen.advance(1.0 / 30);
        std::this_thread::sleep_for(std::chrono::milliseconds(33));
    }
}

const std::string kGrip = "\xE2\x95\x90\xE2\x95\x90\xE2\x95\x90";   // ═══ (a bar's grip)
const int kMainRight = 118;
const int kAudioRows = 6;   // the audio panel, always                                         // the main area's last column at 160 (the side bar beyond)
const int kBar = 1;          // a bar between two panes

// Rows with a bar's grip left of the side bar.
std::vector<int> barRows(gfx::ui::TestScreen& s) {
    std::vector<int> out;
    for (int y = 0; y < s.rows(); ++y) {
        int x = 0, yy = 0;
        const std::string r = s.row(y);
        const std::size_t at = r.find(kGrip);
        if (at == std::string::npos) continue;
        // (a byte offset: the grip is in the middle of the main area, far left of the side bar)
        int col = 0;
        for (std::size_t i = 0; i < at; ++i) col += (static_cast<unsigned char>(r[i]) & 0xC0) != 0x80;
        (void)x;
        (void)yy;
        if (col < kMainRight) out.push_back(y);
    }
    return out;
}

int rowOf(gfx::ui::TestScreen& s, const std::string& text) {
    int x = 0, y = -1;
    return s.find(text, x, y) ? y : -1;
}

// The tone waterfall's title: "Tones" at column 0 (the toolbar's Tones
// button and the Settings panel's RTTY field are never there).
int toneRow(gfx::ui::TestScreen& s) {
    for (int y = 0; y < s.rows(); ++y)
        if (s.row(y).compare(0, 5, "Tones") == 0) return y;
    return -1;
}
int toneCount(gfx::ui::TestScreen& s) {
    int n = 0;
    for (int y = 0; y < s.rows(); ++y) n += s.row(y).compare(0, 5, "Tones") == 0;
    return n;
}

// The first `n` columns of a row (UTF-8).
std::string firstColumns(const std::string& row, int n) {
    std::size_t i = 0;
    for (int col = 0; i < row.size(); ++i) {
        if ((static_cast<unsigned char>(row[i]) & 0xC0) != 0x80 && col++ == n) break;
    }
    const std::string out = row.substr(0, i);
    const std::size_t end = out.find_last_not_of(' ');
    return end == std::string::npos ? std::string() : out.substr(0, end + 1);
}

int columnOf(const std::string& row, std::size_t byte) {
    int col = 0;
    for (std::size_t i = 0; i < byte && i < row.size(); ++i) col += (static_cast<unsigned char>(row[i]) & 0xC0) != 0x80;
    return col;
}

double nowSeconds() {
    timeval tv;
    gettimeofday(&tv, 0);
    return tv.tv_sec + tv.tv_usec * 1e-6;
}

bool sameRgb(const gfx::Rgb& a, const gfx::Rgb& b) { return a.r == b.r && a.g == b.g && a.b == b.b; }

void testInterface(bool dump) {
    char dir[] = "/tmp/tuiradio-tone-XXXXXX";
    if (!mkdtemp(dir)) return;
    setenv("TUIRADIO_CONFIG", dir, 1);
    const char* args[] = {"tuiradio", "--demo", "--no-audio", "-f", "14.074"};
    app::Options o;
    std::string err = app::parse(5, const_cast<char**>(args), o);
    o.findDevices = false;
    app::Store store;
    store.load(err);
    std::unique_ptr<app::Source> source = app::makeDemoSource(o.sampleRate, o.radio.frequency);
    app::Radio radio(std::move(source), audio::AudioOutput::createNull());
    if (!radio.start(o.radio, err)) {
        check(false, "radio start", err);
        return;
    }
    {
        app::Ui ui(radio, o, store);
        gfx::ui::TestScreen screen(ui.app(), 160, 50);
        run(ui, screen, 1.0);
        screen.key(gfx::terminal::KeyEscape);   // (the first-run welcome)
        run(ui, screen, 0.3);
        check(toneCount(screen) == 1 && barRows(screen).size() == 1, "no decoder: the tone waterfall (on by default), bar 1 only (no decoder panel)", screen.text());
        {
            // D74: the live constellation at the tone waterfall's right end.
            run(ui, screen, 1.0);
            const int tr = toneRow(screen);
            const size_t at = tr >= 0 ? screen.row(tr).find("constellation") : std::string::npos;
            check(at != std::string::npos && at > screen.row(tr).size() / 2, "D74: the constellation at the right end of the tone waterfall's row",
                  screen.text());
            check(tr >= 0 && screen.row(tr).find(" Hz", at) != std::string::npos, "D74: on the strongest tone (its frequency in the title)",
                  tr >= 0 ? screen.row(tr) : std::string());
            screen.resize(80, 50);
            run(ui, screen, 0.2);
            check(toneRow(screen) >= 0 && screen.row(toneRow(screen)).find("constellation") == std::string::npos,
                  "D74: a narrow window: the tone waterfall keeps its row, no constellation", screen.text());
            screen.resize(160, 50);
            run(ui, screen, 0.2);
        }
        int tone0 = -1;
        {
            // its first size: 16 % of the band view and itself, in rows (kept from then on)
            int audioTop = -1;
            for (int y = toneRow(screen) + 1; y < screen.rows() && audioTop < 0; ++y)
                if (screen.row(y).find("     0 ") == 0) audioTop = y;   // the audio panel's first row (its spectrum's 0 dB label)
            const int bandTop = rowOf(screen, "Freq: ") + 1;
            std::vector<int> b0 = barRows(screen);
            tone0 = audioTop - toneRow(screen);
            const int band0 = b0.empty() ? 0 : b0[0] - bandTop;
            check(audioTop > 0 && std::abs(tone0 - 0.16 * (tone0 + band0)) <= 1.0, "  its first size: 16 % of the band view and itself",
                  std::to_string(tone0) + " / " + std::to_string(band0));
        }
        ui.app().trigger("view.tones");
        run(ui, screen, 0.3);
        check(toneCount(screen) == 0 && barRows(screen).empty(), "no decoder, Tones off: the screen as before");
        ui.app().trigger("view.tones");
        run(ui, screen, 0.3);
        ui.app().trigger("decoder.CW");
        run(ui, screen, 0.5);
        check(toneCount(screen) == 1 && barRows(screen).size() == 2, "CW: the tone waterfall too, both bars", screen.text());
        ui.app().trigger("decoder.off");
        run(ui, screen, 0.3);

        ui.app().trigger("decoder.CW");
        ui.app().trigger("view.tones");   // (off: the usual screen's decoder panel, measured)
        run(ui, screen, 0.5);
        const int cwTop = rowOf(screen, "\xE2\x95\xAD\xE2\x94\x80 CW");   // "╭─ CW"
        const int cwDecRows = screen.rows() - 1 - cwTop;
        check(cwTop > 0, "CW, Tones off: its decoder panel", screen.text());
        ui.app().trigger("view.tones");
        radio.tune(14.074e6);
        ui.app().trigger("decoder.FT8");
        run(ui, screen, 1.5);
        if (dump) std::printf("---- normal view, FT8, 160 x 50\n%s\n----\n", screen.text().c_str());
        const int tones = toneRow(screen);
        std::vector<int> bars = barRows(screen);
        check(tones > 0 && toneCount(screen) == 1, "FT8: the tone waterfall, once", screen.text());
        check(bars.size() == 2 && bars[0] == tones - 1, "FT8: bar 1 right over the tone waterfall, bar 2 under it",
              bars.size() == 2 ? std::to_string(bars[0]) + ", " + std::to_string(bars[1]) : std::to_string(bars.size()) + " bars");
        if (bars.size() != 2 || tones < 0) return;
        const int bar1 = bars[0], bar2 = bars[1];
        const std::string kDecoderTitle = "\xE2\x95\xAD\xE2\x94\x80 FT8 ";   // "╭─ FT8 " (the decoder panel's top border)
        const int specTop = rowOf(screen, kDecoderTitle);
        const int specTop0 = rowOf(screen, "Freq: ") + 1;   // (the radio area's first row: the band view's top)
        check(specTop == bar2 + 1, "FT8: the decoder panel right under bar 2", std::to_string(specTop));
        const int toneRows = bar2 - tones - 6, bandRows = bar1 - specTop0;
        check(std::abs(screen.rows() - 1 - specTop - cwDecRows) <= 1,
              "FT8: the decoder panel its usual size (as CW's, a third of the radio area)",
              std::to_string(screen.rows() - 1 - specTop) + " vs " + std::to_string(cwDecRows));
        check(toneRows == tone0, "FT8: the tone waterfall keeps its rows (the decoder panel came from the band view), then the audio panel's 6 rows",
              std::to_string(toneRows) + " / " + std::to_string(bandRows));
        // the scale: 0 at the tone waterfall's left, the span at its right
        std::string scale = firstColumns(screen.row(tones), kMainRight + 1);   // (the side bar cut off)
        const std::size_t iqAt = scale.find("constellation");   // (D74: the waterfall ends where its constellation starts)
        if (iqAt != std::string::npos) scale = scale.substr(0, iqAt);
        const std::size_t zero = scale.find(" 0 ");
        const std::size_t last = scale.find_last_not_of(' ');
        // (the last label is the span: the audio panel's, "3.5k" for USB 3 kHz)
        const std::size_t lastWord = scale.rfind(' ', last);
        const double span = std::atof(scale.substr(lastWord + 1, last - lastWord - 1).c_str()) * 1000;
        int audioZero = 0, audioRow = -1;
        for (int y = tones + 1; y < bar2; ++y)
            if (screen.row(y).find("       0        500") == 0) audioRow = y;   // the audio spectrum's axis
        (void)audioZero;
        check(zero != std::string::npos && columnOf(scale, zero + 1) == 7 && span >= 3000 && audioRow > tones,
              "the scale: 0 Hz at column 7 (under the band waterfall's left edge) to the audio panel's span at the right", scale);
        const int wfLeft = 7, wfRight = columnOf(scale, last) + 1, wfWidth = wfRight - wfLeft;
        // rows come in (made in the audio path, ~10 a second)
        bool painted = false;
        for (int x = wfLeft; x < wfRight && !painted; ++x)
            painted = !sameRgb(screen.at(x, tones + 1).bg, gfx::rgb(0, 0, 0)) || !sameRgb(screen.at(x, tones + 1).fg, gfx::rgb(0, 0, 0));
        check(painted, "rows drawn under the scale");

        // ---- bar 2 up 4 rows: the decoder panel 4 taller; only the band view gives the rows (the tone waterfall and the audio panel keep theirs)
        // (4: the band view's least is the strip's 9 rows, D72)
        const int midX = 58, kUp = 4;
        screen.drag(midX, bar2, midX, bar2 - kUp);
        run(ui, screen, 0.3);
        std::vector<int> b2 = barRows(screen);
        const int tones2 = toneRow(screen);
        if (b2.size() != 2 || tones2 < 0) {
            check(false, "bar 2 dragged: two bars", screen.text());
            return;
        }
        const int band2 = b2[0] - specTop0, tone2 = b2[1] - tones2 - 6;
        check(b2[1] == bar2 - kUp && rowOf(screen, kDecoderTitle) == b2[1] + 1, "bar 2 dragged up 4: the decoder panel 4 rows taller",
              std::to_string(b2[0]) + ", " + std::to_string(b2[1]));
        check(band2 == bandRows - kUp && tone2 == toneRows && b2[0] == bar1 - kUp,
              "  the band view 4 rows shorter, the tone waterfall unchanged (bar 1 moved with it)",
              std::to_string(bandRows) + "/" + std::to_string(toneRows) + " -> " + std::to_string(band2) + "/" + std::to_string(tone2));
        check(store.has("split_tone_decoder"), "  kept in the store (split_tone_decoder)");
        // ---- bar 2 dragged further up: stops where the band view is at its least (the tone waterfall keeps its rows)
        screen.drag(midX, b2[1], midX, 0);
        run(ui, screen, 0.3);
        std::vector<int> bt = barRows(screen);
        check(bt.size() == 2 && toneRow(screen) == bt[0] + 1 && bt[1] - toneRow(screen) - 6 == toneRows,
              "bar 2 dragged to the top: stops at the band view's least, the tone waterfall still its rows",
              bt.size() == 2 ? std::to_string(bt[0]) + ", " + std::to_string(bt[1]) : "");
        // ---- bar 2 back: the band view back, the tone waterfall the same
        if (bt.size() == 2) screen.drag(midX, bt[1], midX, bar2);
        run(ui, screen, 0.3);
        check(barRows(screen) == bars && toneRow(screen) == tones, "bar 2 back down: every row where it started");
        // ---- bar 1 up 2: the band view 2 shorter, the tone waterfall 2 taller, bar 2 where it was
        screen.drag(midX, bar1, midX, bar1 - 2);
        run(ui, screen, 0.3);
        std::vector<int> b1 = barRows(screen);
        check(b1.size() == 2 && b1[0] == bar1 - 2 && b1[1] == bar2 && toneRow(screen) == tones - 2,
              "bar 1 dragged up 2: the band view 2 rows shorter, the tone waterfall 2 taller, bar 2 stays",
              b1.size() == 2 ? std::to_string(b1[0]) + ", " + std::to_string(b1[1]) : "");
        check(store.getNumber("tone_rows", 0) == toneRows + 2, "  kept in the store (tone_rows)", store.get("tone_rows"));
        if (b1.size() != 2) return;
        // ---- dragged too far: the tone waterfall keeps its least
        screen.drag(midX, b1[0], midX, b1[1] - 1);
        run(ui, screen, 0.3);
        std::vector<int> bx = barRows(screen);
        check(bx.size() == 2 && bx[1] - bx[0] - 1 == 3 + 6, "bar 1 dragged onto bar 2: the tone waterfall stops at its least (3 rows), the audio panel 6",
              bx.size() == 2 ? std::to_string(bx[0]) + ", " + std::to_string(bx[1]) : "");
        screen.drag(midX, bx[0], midX, b1[0]);   // (back where it was)
        run(ui, screen, 0.3);
        // ---- a taller window: every part grows (the decoder panel its share, the band view and the tone waterfall alike)
        std::vector<int> before = barRows(screen);
        const int toneBefore = before.size() == 2 ? before[1] - toneRow(screen) - 6 : 0;
        screen.resize(160, 70);
        run(ui, screen, 0.3);
        std::vector<int> after = barRows(screen);
        const int toneAfter = after.size() == 2 ? after[1] - toneRow(screen) - 6 : 0;
        check(before.size() == 2 && after.size() == 2 && after[0] > before[0] && toneAfter == toneBefore && screen.rows() - 1 - after[1] > 50 - 1 - before[1],
              "a window 20 rows taller: the band view and the decoder panel taller, the tone waterfall as it was",
              after.size() == 2 ? std::to_string(after[0]) + ", " + std::to_string(after[1]) + " tone " + std::to_string(toneAfter) : "");
        // ---- a small window: the audio panel goes first, the rest keep their least
        screen.resize(100, 30);
        run(ui, screen, 0.5);
        if (dump) std::printf("---- normal view, FT8, 100 x 30\n%s\n----\n", screen.text().c_str());
        check(toneCount(screen) == 1 && !screen.contains("2.5k       3k") && rowOf(screen, kDecoderTitle) > toneRow(screen),
              "100 x 30: the tone waterfall over the decoder panel, no room for the audio panel", screen.text());
        screen.resize(160, 50);
        run(ui, screen, 0.3);
        check(barRows(screen) == before, "back to 160 x 50: the bars where they were (the sizes asked for kept)");

        // ---- the toolbar's Tones button: lit while on; off, the screen as for any decoder
        {
            const gfx::Theme& th = ui.app().theme();
            int tx = 0, ty = 0;
            check(screen.find(" Tones ", tx, ty) && ty < specTop0 && sameRgb(screen.at(tx + 1, ty).bg, th.accent), "toolbar: Tones, lit (the tone waterfall on)");
            ui.app().trigger("view.tones");
            run(ui, screen, 0.3);
            check(toneCount(screen) == 0 && barRows(screen).size() == 1 && barRows(screen)[0] == before[1], "Tones off: no tone waterfall; one bar, the decoder's, where bar 2 was", screen.text());
            check(rowOf(screen, kDecoderTitle) == before[1] + 1, "  the decoder panel the same size as with Tones on (one size for both bars)");
            {
                // dragged here, kept there: the decoder bar down 2, then Tones on: bar 2 2 rows down too
                screen.drag(58, before[1], 58, before[1] + 2);
                run(ui, screen, 0.3);
                std::vector<int> bo = barRows(screen);
                check(bo.size() == 1 && bo[0] == before[1] + 2 && rowOf(screen, kDecoderTitle) == bo[0] + 1, "Tones off: the decoder bar dragged down 2, the decoder panel 2 shorter");
                ui.app().trigger("view.tones");
                run(ui, screen, 0.3);
                std::vector<int> bn = barRows(screen);
                check(bn.size() == 2 && bn[1] == before[1] + 2, "  Tones on: bar 2 is there too (one size)");
                screen.drag(58, bn[1], 58, before[1]);   // (back)
                run(ui, screen, 0.3);
                ui.app().trigger("view.tones");
                run(ui, screen, 0.3);
            }
            check(screen.find(" Tones ", tx, ty) && !sameRgb(screen.at(tx + 1, ty).bg, th.accent), "  the button no longer lit");
            check(store.get("tone_waterfall") == "0", "  kept in the store (tone_waterfall)");
            ui.app().trigger("view.tones");
            run(ui, screen, 0.5);
            check(toneCount(screen) == 1 && barRows(screen) == before, "Tones on again: the tone waterfall back, the bars where they were");
        }

        // ---- the toolbar's Waterfall button: the band waterfall hidden, the spectrum takes its rows
        {
            const gfx::Theme& th = ui.app().theme();
            const std::string kHalfBlock = "\xE2\x96\x80";   // "▀" (the band waterfall's cells)
            int wx = 0, wy = 0;
            const int above = before.size() == 2 ? before[0] - 1 : 0;   // the band view's last row
            check(screen.find(" Waterfall ", wx, wy) && wy < specTop0 && sameRgb(screen.at(wx + 1, wy).bg, th.accent), "toolbar: Waterfall, lit (the band waterfall on)");
            check(screen.row(above).find(kHalfBlock) != std::string::npos, "  the band view's last row is the waterfall");
            ui.app().trigger("view.waterfall");
            run(ui, screen, 0.3);
            check(screen.row(above).find(kHalfBlock) == std::string::npos && barRows(screen) == before && toneCount(screen) == 1,
                  "Waterfall off: the spectrum down to bar 1, the bars and the tone waterfall where they were", screen.text());
            check(screen.find(" Waterfall ", wx, wy) && !sameRgb(screen.at(wx + 1, wy).bg, th.accent) && store.get("band_waterfall") == "0",
                  "  the button no longer lit, kept in the store (band_waterfall)");
            ui.app().trigger("view.waterfall");
            run(ui, screen, 0.3);
            check(screen.row(above).find(kHalfBlock) != std::string::npos, "Waterfall on again: the band waterfall back");
        }

        // ---- coloured lines, labels (the tone waterfall made taller first: bar 1 up 5)
        {
            std::vector<int> bl = barRows(screen);
            if (bl.size() == 2) screen.drag(midX, bl[0], midX, bl[0] - 5);
            run(ui, screen, 1.0);
            bl = barRows(screen);
            const int toneTop = toneRow(screen), toneBottom = bl.size() == 2 ? bl[1] - 6 : 0;   // (the audio panel under it)
            const gfx::Theme& th = ui.app().theme();
            const double now = nowSeconds();
            struct Injected {
                const char* line;
                app::DecodeClass cls;
                const char* label;
                double hz;
                gfx::Rgb want;
            } inj[] = {
                {"999901 -10 +0.1 1200  CQ TT1CQ FN42", app::DecodeClass::Cq, "TT1CQ", 1200, th.good},
                {"999902 -10 +0.1 1700  N0CALL TT2ME -05", app::DecodeClass::ToMe, "TT2ME", 1700, th.bad},
                {"999903 -10 +0.1 2200  TT3XX TT3BY RR73", app::DecodeClass::Bye, "TT3BY", 2200, th.dim},
                {"999904 -10 +0.1  700  TT4XX TT4OT R-07", app::DecodeClass::Other, "TT4OT", 700, th.text},
                {"999905 -10 +0.1 2700  [good]K1\x1b]0;pwn\x07 [/]", app::DecodeClass::Other, "[bad]\x1b[2J<X>", 2700, th.text},
            };
            for (std::size_t i = 0; i < sizeof inj / sizeof inj[0]; ++i) {
                app::ToneDecode d;
                d.line = inj[i].line;
                d.cls = inj[i].cls;
                d.label = inj[i].label;
                d.hz = inj[i].hz;
                d.slotEnd = now - 0.3;   // a moment ago: a few rows down
                radio.injectToneDecode(d);
            }
            run(ui, screen, 0.5);
            if (dump) std::printf("---- normal view, FT8, decodes injected, 160 x 50\n%s\n----\n", screen.text().c_str());
            for (std::size_t i = 0; i < 4; ++i) {
                int x = 0, y = 0;
                const bool found = screen.find(std::string(inj[i].line).substr(0, 6), x, y);
                check(found && sameRgb(screen.at(x, y).fg, inj[i].want) && sameRgb(screen.at(x + 30, y).fg, inj[i].want),
                      std::string("decoder panel: the line in its colour (") + (i == 0 ? "CQ: good" : i == 1 ? "to me: bad" : i == 2 ? "RR73: dim" : "other: text") + ")");
                int lx = 0, ly = 0;
                const bool labelled = screen.find(inj[i].label, lx, ly);
                const int want = wfLeft + static_cast<int>(std::floor(inj[i].hz / span * wfWidth));
                check(labelled && ly > toneTop && ly < toneBottom && std::abs(lx - want) <= 1 && sameRgb(screen.at(lx, ly).fg, inj[i].want),
                      std::string("tone waterfall: ") + inj[i].label + " at its frequency's column, in its colour",
                      std::to_string(lx) + "," + std::to_string(ly) + " want x " + std::to_string(want));
            }
            // hostile: the tags and escapes shown as text, never acted on
            check(screen.contains("[good]K1?]0;pwn? [/]"), "a hostile decode line: tag-like text shown literally, escapes as '?'");
            int hx = 0, hy = 0;
            check(screen.find("[bad]?[2J<X>", hx, hy) && hy > toneTop && hy < toneBottom && sameRgb(screen.at(hx, hy).fg, th.text),
                  "a hostile callsign on the tone waterfall: shown literally, in its line's colour");
        }

        // ---- a line across the row where a slot begins (FT8: every 15 s)
        {
            const double kSlot = 15;
            const double start = nowSeconds(), target = (std::floor(start / kSlot) + 1) * kSlot + 0.5;   // half a second past the next slot's start (5 rows down)
            while (nowSeconds() < target) run(ui, screen, 0.1);
            const double wait = nowSeconds() - start;
            const gfx::Theme& th = ui.app().theme();
            std::vector<int> bl = barRows(screen);
            const int toneTop = toneRow(screen), toneBottom = bl.size() == 2 ? bl[1] - kAudioRows : 0;
            int lineRow = -1;
            for (int y = toneTop + 1; y < toneBottom && lineRow < 0; ++y) {
                int dimCells = 0;
                for (int x = wfLeft; x < wfRight; ++x) dimCells += sameRgb(screen.at(x, y).fg, th.dim) || sameRgb(screen.at(x, y).bg, th.dim);
                // (most of the row: the demo band's own decodes may label that row too)
                if (dimCells * 10 >= wfWidth * 8) lineRow = y;
            }
            check(lineRow > toneTop, "FT8: a slot's start is a line across the tone waterfall (the theme's dim)",
                  std::to_string(lineRow) + " (" + std::to_string(wait) + " s waited)");
        }

        // (the decoder bar back where it started: its size is shared with the big panel's)
        {
            std::vector<int> bnow = barRows(screen);
            if (bnow.size() == 2 && bnow[1] != bar2) screen.drag(58, bnow[1], 58, bar2);
            run(ui, screen, 0.3);
        }
        // ---- the big panel: m (the map), the tone waterfall at its bottom only
        screen.key('m');
        run(ui, screen, 0.5);
        if (dump) std::printf("---- big panel (m), FT8, 160 x 50\n%s\n----\n", screen.text().c_str());
        {
            const int map = rowOf(screen, "FT8 map"), t = toneRow(screen);
            std::vector<int> bb = barRows(screen);
            check(map > 0 && t > map && toneCount(screen) == 1, "m: the map big, the tone waterfall under it, once",
                  std::to_string(map) + " / " + std::to_string(t));
            check(bb.size() == 3 && bb[0] == map - 1 && bb[1] == t - 1, "m: a bar under the band strip, a bar over the tone waterfall, the decoder bar",
                  bb.size() == 3 ? std::to_string(bb[0]) + ", " + std::to_string(bb[1]) : std::to_string(bb.size()));
            ui.app().trigger("view.tones");
            run(ui, screen, 0.3);
            check(toneCount(screen) == 0 && barRows(screen).size() == 1 && rowOf(screen, "FT8 map") > 0,
                  "m, Tones off: the strip over the map, no tone waterfall, the decoder bar only", screen.text());
            ui.app().trigger("view.tones");
            run(ui, screen, 0.5);
            check(toneCount(screen) == 1 && barRows(screen) == bb, "m, Tones on again: as before");
            ui.app().trigger("view.waterfall");
            run(ui, screen, 0.3);
            check(bb.size() == 3 && screen.row(bb[0] - 1).find("\xE2\x96\x80") == std::string::npos && barRows(screen) == bb,
                  "m, Waterfall off: the strip is the spectrum alone, the bars where they were");
            ui.app().trigger("view.waterfall");
            run(ui, screen, 0.3);
            if (bb.size() == 3) {
                // (at 50 rows the map is short: the tone waterfall gives its rows first, then the strip)
                const std::string kTitle = "\xE2\x95\xAD\xE2\x94\x80 FT8  ";   // the decoder panel's top border
                // (no audio panel under it: the strip carries the sound, D72)
                const int toneGiven = rowOf(screen, kTitle) - kBar - t;
                const int stripGiven = bb[0] - rowOf(screen, "20m Ham Band");   // (the strip: the spectrum's title row to its bar)
                check(toneGiven == 3 && stripGiven == 6, "m: 50 rows: the tone waterfall at its least (3), then the strip (6)",
                      std::to_string(toneGiven) + ", " + std::to_string(stripGiven));
                screen.drag(58, bb[1], 58, bb[1] - 2);
                run(ui, screen, 0.3);
                check(toneRow(screen) == t, "m: 50 rows: the tone waterfall's bar up 2 refused (the map keeps its rows first)");
                // (a taller window: the strip and the tone waterfall get the rows asked for, 9 and 10; the map more than its 14)
                screen.resize(160, 80);
                run(ui, screen, 0.5);
                if (dump) std::printf("---- big panel (m), FT8, 160 x 80\n%s\n----\n", screen.text().c_str());
                std::vector<int> b80 = barRows(screen);
                const int t80 = toneRow(screen), map80 = rowOf(screen, "FT8 map");
                check(b80.size() == 3 && rowOf(screen, kTitle) - kBar - t80 == 10 && b80[0] - rowOf(screen, "20m Ham Band") == 9,
                      "m: 80 rows: the strip's 9 rows, the tone waterfall's 10",
                      std::to_string(rowOf(screen, kTitle) - kBar - t80));
                if (b80.size() == 3) {
                    screen.drag(58, b80[0], 58, b80[0] - 2);
                    run(ui, screen, 0.3);
                    check(rowOf(screen, "FT8 map") == map80 - 2 && toneRow(screen) == t80,
                          "m: 80 rows: the strip's bar up 2: the strip shorter, the map taller, the tone waterfall stays");
                    screen.drag(58, b80[1], 58, b80[1] - 2);
                    run(ui, screen, 0.3);
                    check(toneRow(screen) == t80 - 2 && rowOf(screen, "FT8 map") == map80 - 2,
                          "m: 80 rows: the tone waterfall's bar up 2: 2 rows taller, the strip stays");
                }
                check(store.getNumber("tone_strip_rows", 0) == 9 - 2 && store.getNumber("tone_big_rows", 0) == 12,
                      "m: both kept (tone_strip_rows 7, tone_big_rows 12)", store.get("tone_strip_rows") + " / " + store.get("tone_big_rows"));
                screen.resize(160, 50);
                run(ui, screen, 0.3);
            }
        }
        // P: the dashboard, the same bars
        ui.app().trigger("ftx.dashboard");
        run(ui, screen, 0.5);
        check(screen.contains("FT8 dashboard") && toneCount(screen) == 1 && toneRow(screen) > rowOf(screen, "FT8 dashboard"),
              "the dashboard: the tone waterfall at its bottom", screen.text());
        ui.app().trigger("ftx.dashboard");
        run(ui, screen, 0.3);
        if (screen.contains("[m - mini]")) screen.key('m');
        run(ui, screen, 0.3);
        check(barRows(screen).size() == 2 && toneRow(screen) == barRows(screen)[0] + 1, "back to the normal view: bar 1 over the tone waterfall");

        // ---- FT4, MTX: shown; JS8: its page with the tone waterfall at the bottom
        ui.app().trigger("decoder.FT4");
        run(ui, screen, 0.5);
        check(toneCount(screen) == 1, "FT4: the tone waterfall");
        ui.app().trigger("decoder.MTX");
        run(ui, screen, 0.5);
        check(toneCount(screen) == 1, "MTX: the tone waterfall");
        radio.tune(7078000);
        ui.app().trigger("decoder.JS8");
        run(ui, screen, 1.0);
        if (dump) std::printf("---- big panel (JS8 p), 160 x 50\n%s\n----\n", screen.text().c_str());
        {
            const int band = rowOf(screen, "band activity"), t = toneRow(screen);
            check(screen.contains("call activity") && t > band && toneCount(screen) == 1 && t > rowOf(screen, "messages"),
                  "JS8 (its page): the tone waterfall at the bottom, once", std::to_string(band) + " / " + std::to_string(t));
        }
        screen.key('p');
        run(ui, screen, 0.5);
        check(!screen.contains("call activity") && toneCount(screen) == 1 && barRows(screen).size() == 2,
              "JS8, p: the normal view with the tone waterfall and both bars");
        ui.app().trigger("decoder.off");
        run(ui, screen, 0.3);
        check(toneCount(screen) == 1 && barRows(screen).size() == 1, "decoder off: the tone waterfall stays, bar 1 only");
    }
    radio.stop();
}

}  // namespace

int main(int argc, char** argv) {
    const bool dump = argc > 1 && std::strcmp(argv[1], "--dump") == 0;
    testDsp();
    testClasses();
    testInterface(dump);
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
