// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_ui_layout.cpp
//  Layer:  Tests (the interface)
//
//  What this file does
//  -------------------
//  Runs TUIRadio's real interface offscreen on the demo band, through
//  Graphicx's TestScreen, and checks what a user would see and do:
//    - the layout at 160, 100 and 80 columns: the header, the toolbar
//      (one or more rows), the side panel (34 / 28 columns, then none), the
//      audio panel, the status bar;
//    - every key has something to click: each action with a key is in a
//      toolbar menu or is a toolbar button;
//    - menus by mouse: Tune > Up 1 MHz retunes, Radio > Mute mutes;
//    - the decoder panel: RTTY text, the Hell strip, the DAB station list;
//    - ISDB-T: the demo's one-seg station: its test card, service, programme
//      and signal on the TV screen, P back and forth;
//    - dialogs: the frequency prompt by a click on the frequency, a wrong
//      frequency refused, a right one tuned;
//    - the help screen lists the keys from the action table.
//  Prints PASS/FAIL per check; returns nonzero if anything failed.
//
//  How it fits in
//  --------------
//  Links the app (without main.o) and every library (see the Makefile's
//  bin/test_ui_layout rule).  Uses Ui::app() and Ui::tick(), and a fresh
//  settings directory (TUIRADIO_CONFIG), with no sound (--no-audio).
//
//  Contributing
//  ------------
//  The demo band runs in real time, so the decoder checks wait (in real
//  seconds) for text; keep their waits generous and their checks loose
//  enough for a slow machine.
// ============================================================================
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <string>
#include <iterator>
#include <fstream>
#include <sys/stat.h>
#include <thread>
#include <vector>
#include <unistd.h>

#include <graphicx/actions.h>
#include <graphicx/testing.h>

#include "app/TvBadge.h"
#include "app/Bands.h"
#include "app/Bookmarks.h"
#include "decoders/Decoder.h"
#include "app/Options.h"
#include "app/Server.h"
#include "app/Radio.h"
#include "app/Source.h"
#include "app/Store.h"
#include "app/Ui.h"
#include "icom/Profiles.h"

namespace {

// The demo band dressed as a HackRF (gain stages, a baseband filter, an id
// "hackrf:..."): the Settings panel's HackRF rows without the board.  Its
// samples are the demo's, moved from the demo's queue into its own.
// A receiver that runs any rate from 2 to 20 MS/s (as a HackRF): the demo
// band's samples, whatever rate it is set to (for the decoders that need a
// fast receiver: DVB-T2 starts, finds nothing, and its screen can be used).
class FastDemo : public app::Source {
public:
    explicit FastDemo(double centre) : inner_(app::makeDemoSource(2048000, centre)), rate_(2048000), running_(false) {}
    ~FastDemo() { stop(); }
    bool start(std::string& error) {
        if (!inner_->start(error)) return false;
        running_ = true;
        pump_ = std::thread([this]() {
            std::vector<std::uint8_t> block;
            while (running_)
                if (inner_->queue().pop(block, 50)) queue_.push(&block[0], block.size());
        });
        return true;
    }
    void stop() {
        running_ = false;
        if (pump_.joinable()) pump_.join();
        inner_->stop();
    }
    std::string name() const { return "fast demo"; }
    double sampleRate() const { return rate_; }
    bool setSampleRate(double hz) {
        if (!(hz >= 2e6 && hz <= 20e6)) return false;
        rate_ = hz;
        return true;
    }
    std::vector<RateRange> sampleRateRanges() const {
        const RateRange r = {2e6, 20e6};
        return std::vector<RateRange>(1, r);
    }
    double centerFrequency() const { return inner_->centerFrequency(); }
    bool setCenterFrequency(double hz) { return inner_->setCenterFrequency(hz); }
    bool setGain(double dB) { return inner_->setGain(dB); }
    std::vector<double> gains() const { return inner_->gains(); }
    double maxFrequency() const { return 6e9; }

private:
    std::unique_ptr<app::Source> inner_;
    std::atomic<double> rate_;
    std::atomic<bool> running_;
    std::thread pump_;
};

const char* const kStagedAdvice = "TEST ADVICE: old firmware";
const char* const kStagedHeadline = "TEST ADVICE";

class StagedDemo : public app::Source {
public:
    StagedDemo(double rate, double centre) : inner_(app::makeDemoSource(rate, centre)), running_(false), filter_(0) {
        app::GainStages g = {16, 24, false, kAmpDb};
        stages_ = g;
    }
    ~StagedDemo() { stop(); }
    bool start(std::string& error) {
        if (!inner_->start(error)) return false;
        running_ = true;
        pump_ = std::thread([this]() {
            std::vector<std::uint8_t> block;
            while (running_)
                if (inner_->queue().pop(block, 50)) queue_.push(&block[0], block.size());
        });
        return true;
    }
    void stop() {
        running_ = false;
        if (pump_.joinable()) pump_.join();
        inner_->stop();
    }
    std::string name() const { return "staged demo"; }
    double sampleRate() const { return inner_->sampleRate(); }
    bool setSampleRate(double hz) { return inner_->setSampleRate(hz); }
    double centerFrequency() const { return inner_->centerFrequency(); }
    bool setCenterFrequency(double hz) { return inner_->setCenterFrequency(hz); }
    bool setGain(double dB) {
        if (dB >= 0) {
            app::GainStages g = {0, 0, false, kAmpDb};
            g.lna = std::min(40, static_cast<int>(dB) / 8 * 8);
            g.vga = static_cast<int>(dB) - g.lna;
            stages_ = g;
        }
        return true;
    }
    std::vector<double> gains() const { return std::vector<double>(1, 0.0); }
    std::string deviceId() const { return "hackrf:test"; }
    std::string advice() const { return kStagedAdvice; }
    bool hasGainStages() const { return true; }
    bool setGainStages(const app::GainStages& g) {
        stages_ = g;
        stages_.ampDb = kAmpDb;
        return true;
    }
    app::GainStages gainStages() const { return stages_; }
    app::GainStageLimits gainStageLimits() const {
        app::GainStageLimits l = {40, 8, 62, 2, std::string(), std::string()};
        return l;
    }
    bool setBasebandFilter(double hz) {
        filter_ = hz;
        return true;
    }
    std::vector<double> basebandFilters() const { return std::vector<double>(1, 1750000.0); }

private:
    static const int kAmpDb = 14;
    std::unique_ptr<app::Source> inner_;
    std::atomic<bool> running_;
    std::thread pump_;
    app::GainStages stages_;
    double filter_;
};

int checks = 0, failures = 0;

void check(bool ok, const std::string& what, const std::string& detail = std::string()) {
    ++checks;
    if (!ok) ++failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", what.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

// Real time passes (the demo band), the interface updates and draws.
// Clicks the left (false) or right (true) arrow of the control bar's box
// called `label` ("Vol", "Gain" ...).  false when the box is not on screen.
bool clickArrow(gfx::ui::TestScreen& screen, const std::string& label, bool right) {
    int x, y;
    if (!screen.find(label + ": \xE2\x97\x80", x, y)) return false;
    const int left = x + gfx::ui::columns(label) + 2;
    if (!right) {
        screen.click(left, y);
        return true;
    }
    const std::string rowText = screen.row(y);
    // the first right arrow after the box's left one
    int col = 0;
    for (std::size_t i = 0; i < rowText.size();) {
        std::size_t len = 1;
        const unsigned char c = static_cast<unsigned char>(rowText[i]);
        if (c >= 0xF0) len = 4;
        else if (c >= 0xE0) len = 3;
        else if (c >= 0xC0) len = 2;
        if (col > left && rowText.compare(i, len, "\xE2\x96\xB6") == 0) {
            screen.click(col, y);
            return true;
        }
        i += len;
        ++col;
    }
    return false;
}

// Clicks the check box ("[ ]" / "[x]") on the row of the Settings panel's
// field called `label`.  false when it is not on screen.
// A Settings field's control: the first row where `label` has a "[" after
// it (a toolbar button of the same name has none).
bool clickField(gfx::ui::TestScreen& screen, const std::string& label) {
    for (int y = 0; y < screen.rows(); ++y) {
        const std::string rowText = screen.row(y);
        const std::size_t at = rowText.find(label);
        if (at == std::string::npos) continue;
        int col = 0;
        bool past = false;
        for (std::size_t i = 0; i < rowText.size();) {
            std::size_t len = 1;
            const unsigned char c = static_cast<unsigned char>(rowText[i]);
            if (c >= 0xF0) len = 4;
            else if (c >= 0xE0) len = 3;
            else if (c >= 0xC0) len = 2;
            if (i >= at + label.size()) past = true;
            if (past && rowText[i] == '[') {
                screen.click(col + 1, y);
                return true;
            }
            i += len;
            ++col;
        }
    }
    return false;
}

void run(app::Ui& ui, gfx::ui::TestScreen& screen, double seconds) {
    const int frames = static_cast<int>(seconds * 30);
    for (int i = 0; i < frames; ++i) {
        ui.tick();
        screen.advance(1.0 / 30);
        std::this_thread::sleep_for(std::chrono::milliseconds(33));
    }
}

bool rowHas(gfx::ui::TestScreen& s, int y, const std::string& text) { return s.row(y).find(text) != std::string::npos; }

}  // namespace

int main() {
    char dir[] = "/tmp/tuiradio-test-XXXXXX";
    if (!mkdtemp(dir)) return 1;
    setenv("TUIRADIO_CONFIG", dir, 1);

    const char* args[] = {"tuiradio", "--demo", "--no-audio", "-f", "100.3"};
    app::Options o;
    std::string err = app::parse(5, const_cast<char**>(args), o);
    o.findDevices = false;  // (no real receiver offered, whatever is plugged in)
    app::Store store;
    store.load(err);
    std::unique_ptr<app::Source> source = app::makeDemoSource(o.sampleRate, o.radio.frequency);
    app::Radio radio(std::move(source), audio::AudioOutput::createNull());
    if (!radio.start(o.radio, err)) {
        std::printf("FAIL  radio start: %s\n", err.c_str());
        return 1;
    }
    {
        app::Ui ui(radio, o, store);
        gfx::ui::TestScreen screen(ui.app(), 160, 50);
        run(ui, screen, 1.5);

        // ---- layout, wide
        // (160 x 50: the dial is 5 rows high, the modes, info and lights
        // centred beside it, the unit on its last row)
        check(rowHas(screen, 1, "WFM") && rowHas(screen, 1, "CW"), "header: the mode buttons", screen.row(1));
        check(rowHas(screen, 3, "RDS") && rowHas(screen, 4, "MHz"), "header: lights and unit", screen.row(3) + " / " + screen.row(4));
        check(screen.row(5).empty() && rowHas(screen, 6, "Decoder \xE2\x96\xBE") && rowHas(screen, 6, "Tools \xE2\x96\xBE"),
              "toolbar under the header, a blank row between (easier to click)", screen.row(5) + " / " + screen.row(6));
        check(screen.row(6).find("Device \xE2\x96\xBE") != std::string::npos &&
                  screen.row(6).find("Device \xE2\x96\xBE") < screen.row(6).find("Decoder \xE2\x96\xBE"),
              "the Device menu comes first in the toolbar", screen.row(6));
        // (its first item, EMERGENCY, is red on purpose: D61; the bar is measured past it)
        const int gapX = static_cast<int>(screen.row(6).find("EMERGENCY")) + 10;
        const gfx::Rgb red = screen.at(1, 6).bg;
        check(screen.at(gapX, 6).bg == screen.at(159, 6).bg && screen.at(gapX, 6).bg == screen.at(screen.row(6).find("Device"), 6).bg &&
                  !(screen.at(gapX, 6).bg == screen.at(gapX, 5).bg) && !(red == screen.at(gapX, 6).bg) && red.r > red.g && red.r > red.b,
              "toolbar: one colour side to side, as a menu bar; EMERGENCY first, red",
              std::to_string(red.r) + "," + std::to_string(red.g) + "," + std::to_string(red.b));
        check(screen.row(7).find("Quit") == std::string::npos && screen.row(6).find("Quit") != std::string::npos,
              "toolbar: one row at 160 columns, EMERGENCY included", screen.row(6));
        screen.key(gfx::terminal::KeyEscape);  // (the first-run welcome message)
        check(store.get("device").empty(), "the demo band is not saved as the receiver to open at start (D42)");
        const bool clicked = screen.clickText("Device \xE2\x96\xBE");
        check(clicked && screen.contains("Demo band (simulated stations)") &&
                  screen.contains("rtl_tcp server...") && screen.contains("SDRconnect (SDRplay)..."),
              "Device menu: the receivers on the bus, the demo band, the network ones", screen.text());
        screen.key(gfx::terminal::KeyEscape);
        screen.key('I');
        check(screen.contains("Demo band (simulated stations)"), "I opens the Device menu");
        screen.key(gfx::terminal::KeyEscape);
        check(screen.contains("Bands") && screen.contains("Settings"), "side panel at 160 columns: the lists and the Settings panel");
        {
            // Step on the grid: up / down go to the next multiple of the step.
            const double was = radio.settings().frequency;
            radio.tune(100350000);
            ui.app().trigger("tune.up");
            const double up = radio.settings().frequency;
            radio.tune(100350000);
            ui.app().trigger("tune.down");
            const double down = radio.settings().frequency;
            check(up == 100400000 && down == 100300000, "step: up / down to the next 100 kHz on the grid (100.35 -> 100.4 / 100.3)",
                  std::to_string(up) + " " + std::to_string(down));
            radio.tune(was);
            // [match]: the step becomes the bandwidth (WFM 150 kHz); a smaller step clears it.
            check(screen.clickText("[match]"), "[match] beside the step");
            run(ui, screen, 0.2);
            check(screen.contains("Step: \xE2\x97\x80 150 kHz"), "[match]: the step is the bandwidth (150 kHz)", screen.row(7));
            radio.tune(100000000);
            ui.app().trigger("tune.up");
            check(radio.settings().frequency == 100050000, "[match]: up one step on the 150 kHz grid (100.0 -> 100.05)",
                  std::to_string(radio.settings().frequency));
            radio.tune(was);
            ui.app().trigger("tune.stepDown");
            run(ui, screen, 0.2);
            check(screen.contains("Step: \xE2\x97\x80 100 kHz"), "a smaller step: back on the list (100 kHz)", screen.row(7));
            // Settings: [-] folds every section, [+] opens them; Display right under Radio.
            check(screen.clickText("[-]"), "Settings: [-] at the panel's top right");
            run(ui, screen, 0.2);
            int tx = 0, yRadio = -1, yDisplay = -1, yFm = -1;
            screen.find("\xE2\x96\xB6 Radio", tx, yRadio);
            screen.find("\xE2\x96\xB6 Display", tx, yDisplay);
            screen.find("\xE2\x96\xB6 Frequency Manager", tx, yFm);
            check(!screen.contains("Sample rate") && yRadio > 0 && yDisplay > yRadio && yDisplay < yFm,
                  "Settings: [-] folds every section; Display comes right after Radio", screen.text());
            check(screen.clickText("[+]"), "Settings: [+] beside it");
            run(ui, screen, 0.2);
            check(screen.contains("Sample rate"), "Settings: [+] opens them again");
            // (back as built: Source and Radio open, the rest folded)
            screen.clickText("[-]");
            run(ui, screen, 0.1);
            screen.clickText("\xE2\x96\xB6 Source");
            run(ui, screen, 0.1);
            screen.clickText("\xE2\x96\xB6 Radio");
            run(ui, screen, 0.1);
        }
        {
            // The Bands list follows the dial: the band tuned in is the
            // highlighted row (ListBox's selection colour behind it).
            auto highlighted = [&](const std::string& name, const std::string& group) {
                const gfx::ui::Surface& sf = ui.app().surface();
                for (int yy = 0; yy < sf.height(); ++yy) {
                    const std::string r = screen.row(yy);
                    if (r.find(name) == std::string::npos || r.find(group) == std::string::npos) continue;
                    const gfx::Theme& th = ui.app().theme();
                    const gfx::Rgb unfocused = gfx::lerp(th.panel, th.accent, 0.5);  // (ListBox's selection, not focused)
                    for (int xx = sf.width() / 2; xx < sf.width(); ++xx)
                        if (sf.at(xx, yy).bg == unfocused || sf.at(xx, yy).bg == th.focus) return true;
                }
                return false;
            };
            const double f0 = radio.settings().frequency;
            radio.tune(7.1e6);
            run(ui, screen, 0.2);
            check(highlighted("40 m", "Amate") && !highlighted("FM broadcast", "Broad"),
                  "Bands list: tuned to 7.1 MHz, 40 m is the highlighted row");
            radio.tune(f0);
            run(ui, screen, 0.2);
            check(highlighted("FM broadcast", "Broad") && !highlighted("40 m", "Amate"),
                  "Bands list: back on 100.3 MHz, FM broadcast is highlighted again");
        }
        check(screen.contains("L \xE2\x96\xAE") || screen.contains("L \xE2\x96\xAF"), "audio panel: the L level meter");
        check(rowHas(screen, 49, "demo (simulated stations)"), "status bar on the last row", screen.row(49));
        check(rowHas(screen, 48, "RDS"), "RDS line above it", screen.row(48));

        // ---- every key has something to click
        {
            std::vector<std::string> missing;
            const std::vector<std::unique_ptr<gfx::ui::Action> >& all = ui.app().actions().all();
            // What the toolbar offers: its buttons and its menus' items.
            std::string offered = screen.row(5) + screen.row(6);
            for (size_t i = 0; i < all.size(); ++i) {
                const gfx::ui::Action& a = *all[i];
                if (a.keys.empty()) continue;
                bool found = offered.find(a.currentLabel()) != std::string::npos;
                const char* menus[] = {"Device", "Decoder", "Tune", "Radio", "Filters", "Monitor", "View", "Memory", "Tools"};
                for (size_t m = 0; m < 9 && !found; ++m) {
                    screen.clickText(std::string(menus[m]) + " \xE2\x96\xBE");
                    found = screen.contains(a.currentLabel());
                    screen.key(gfx::terminal::KeyEscape);
                }
                // The emergency panel's channel keys: its channel list's rows are their mouse (D61).
                if (!found && a.id.compare(0, 12, "emergency.ch") == 0) found = true;
                // The mode keys 1-7 are the mode buttons in the header.
                if (!found && a.id.compare(0, 5, "mode.") == 0) found = screen.row(1).find(a.label) != std::string::npos;
                if (!found) missing.push_back(a.id);
            }
            std::string list;
            for (size_t i = 0; i < missing.size(); ++i) list += missing[i] + " ";
            check(missing.empty(), "every action with a key is a toolbar button, a menu item or a mode button", list);
        }

        // ---- the control bar, by mouse (every everyday control visible)
        {
            screen.key(gfx::terminal::KeyEscape);
            const double v0 = radio.settings().volume;
            check(clickArrow(screen, "Vol", true) && radio.settings().volume > v0 + 0.04, "control bar: Vol \xE2\x96\xB6 raises the volume");
            check(clickArrow(screen, "Vol", false) && std::abs(radio.settings().volume - v0) < 0.001, "control bar: Vol \xE2\x97\x80 lowers it");
            run(ui, screen, 0.1);
            check(ui.app().focused() == 0, "control bar: a click leaves the keyboard to tuning (by the next frame)");
            const double f1 = radio.settings().frequency;
            check(clickArrow(screen, "Freq", true) && radio.settings().frequency > f1, "control bar: Freq \xE2\x96\xB6 tunes up one step");
            check(clickArrow(screen, "Freq", false) && std::abs(radio.settings().frequency - f1) < 1, "control bar: Freq \xE2\x97\x80 tunes back");
            for (int i = 0; i < 80 && radio.settings().gainDb >= 0; ++i) clickArrow(screen, "Gain", false);
            clickArrow(screen, "Gain", true);
            check(radio.gains().empty() ? app::isAutoGain(radio.settings().gainDb) : !app::isAutoGain(radio.settings().gainDb),
                  "control bar: Gain \xE2\x96\xB6 from auto sets a manual gain (the demo band has no steps: stays auto)");
            for (int i = 0; i < 80 && radio.settings().gainDb >= 0; ++i) clickArrow(screen, "Gain", false);
            check(app::isAutoGain(radio.settings().gainDb) && screen.contains("Gain: \xE2\x97\x80 auto"), "control bar: Gain \xE2\x97\x80 down to automatic");
            const double sq0 = radio.settings().squelchDb;
            clickArrow(screen, "Squelch", true);
            check(radio.settings().squelchDb > sq0, "control bar: Squelch \xE2\x96\xB6 opens the squelch level");
            clickArrow(screen, "Squelch", false);
            check(screen.clickText("Mute") && radio.settings().muted, "control bar: Mute mutes");
            check(screen.clickText("Mute") && !radio.settings().muted, "control bar: Mute again unmutes");
            check(clickArrow(screen, "Filter", true) && clickArrow(screen, "Step", true), "control bar: Filter and Step arrows are there");
            clickArrow(screen, "Step", false);
        }

        // ---- the Settings panel (SDR++'s Source / Radio sections)
        {
            screen.key(gfx::terminal::KeyEscape);
            check(screen.contains("\xE2\x96\xBC Source") && screen.contains("\xE2\x96\xBC Radio") &&
                      screen.contains("IQ correction") && screen.contains("Invert IQ") && screen.contains("Sample rate") &&
                      screen.contains("PPM correction") && screen.contains("Auto gain"),
                  "Settings: the Source section's options", screen.text());
            check(!screen.contains("RTL AGC") && !screen.contains("Offset tuning") && !screen.contains("Direct sampling") &&
                      !screen.contains("LNA gain"),
                  "Settings: the demo band shows no RTL-SDR or HackRF rows (D35)", screen.text());
            check(radio.settings().iqCorrection && clickField(screen, "IQ correction") && !radio.settings().iqCorrection,
                  "Settings: IQ correction off by a click");
            check(clickField(screen, "IQ correction") && radio.settings().iqCorrection, "Settings: and on again");
            check(!radio.settings().invertIq && clickField(screen, "Invert IQ") && radio.settings().invertIq, "Settings: Invert IQ on");
            clickField(screen, "Invert IQ");
            // The Radio section follows the radio: DSB picked in the header shows in it.
            check(screen.clickText("DSB") && radio.settings().mode == dsp::Mode::DSB, "header: the DSB mode button");
            run(ui, screen, 0.1);
            check(screen.contains("[ DSB"), "Settings: the Mode field shows DSB", screen.text());
            screen.clickText("WFM");
            // Folding a section.
            check(screen.clickText("\xE2\x96\xBC Source") && screen.contains("\xE2\x96\xB6 Source") && !screen.contains("PPM correction"),
                  "Settings: a click on \xE2\x96\xBC Source folds it");
            check(screen.contains("Noise reduction") && screen.contains("Decode RDS"), "Settings: the Radio section moves up into view");
            check(radio.settings().rds && clickField(screen, "Decode RDS") && !radio.settings().rds, "Settings: Decode RDS off");
            clickField(screen, "Decode RDS");
            check(!radio.settings().audioHighPass && clickField(screen, "High pass") && radio.settings().audioHighPass, "Settings: High pass on");
            clickField(screen, "High pass");
            check(screen.clickText("\xE2\x96\xB6 Source") && screen.contains("PPM correction"), "Settings: and unfolds again");
        }

        // ---- a receiver with gain stages (a HackRF, D35): its own Source rows
        {
            std::string e;
            check(!screen.contains(kStagedAdvice), "the demo band has no advice to show");
            check(radio.switchSource(std::unique_ptr<app::Source>(new StagedDemo(o.sampleRate, o.radio.frequency)), e),
                  "a HackRF-like receiver switched in", e);
            run(ui, screen, 0.3);
            // D73: the receiver's own warning, shown when it is switched to.
            check(screen.contains(kStagedAdvice), "a receiver's advice (old HackRF firmware) is shown when switched to", screen.text());
            ui.app().notify("another notice", 1);
            run(ui, screen, 0.2);
            check(!screen.contains(kStagedAdvice) && screen.contains(kStagedHeadline),
                  "a later notice replaces the advice; its headline stays in the status bar", screen.text());
            // D42: the receiver in use is remembered for the next start (the
            // demo band never is).
            check(store.get("device") == "hackrf:test", "the HackRF in use is saved as device (D42)", store.get("device"));
            check(screen.contains("LNA gain") && screen.contains("VGA gain") && screen.contains("Amp (+14 dB)") &&
                      screen.contains("Baseband filter") && screen.contains("Auto gain"),
                  "Settings: a HackRF shows LNA, VGA, Amp, Baseband filter, Auto gain", screen.text());
            check(!screen.contains("RTL AGC") && !screen.contains("Offset tuning") && !screen.contains("Direct sampling") &&
                      !screen.contains("Tuner AGC"),
                  "Settings: and none of the RTL-SDR's rows", screen.text());
            const app::GainStages g0 = radio.gainStages();
            check(g0.lna == 16 && g0.vga == 24 && !g0.amp && radio.currentGainDb() == 40,
                  "HackRF: manual LNA 16 / VGA 24 / Amp off by default (not the software control)");
            check(clickField(screen, "Amp (+14 dB)") && radio.gainStages().amp && radio.settings().stageAmp &&
                      radio.currentGainDb() == 54,
                  "Settings: Amp on by a click (54 dB)");
            clickField(screen, "Amp (+14 dB)");
            const double rtlGain = radio.settings().gainDb;
            radio.setGain(30);
            check(radio.gainStages().total() == 30 && radio.settings().gainDb == rtlGain,
                  "HackRF: the control bar's gain splits over the stages and leaves the RTL-SDR's gain alone");
            radio.setGain(app::kAutoGain);
            check(app::isAutoGain(radio.currentGainDb()) && radio.settings().stageAutoGain, "HackRF: Gain down to auto = the software control");
            radio.setStageAutoGain(false);
            check(radio.currentGainDb() == 30 && !radio.settings().stageAutoGain, "HackRF: auto off keeps the gain where it was");
            check(radio.switchSource(app::makeDemoSource(o.sampleRate, o.radio.frequency), e), "back to the demo band", e);
            run(ui, screen, 0.2);
            check(store.get("device") == "hackrf:test", "back on the demo band: the HackRF stays the one to open at start");
            run(ui, screen, 0.3);
            check(!screen.contains(kStagedHeadline), "back on the demo band: the headline goes with the HackRF", screen.text());
            check(!screen.contains("LNA gain") && screen.contains("PPM correction"), "Settings: the HackRF rows go with it", screen.text());
        }

        // ---- RTTY by hand (D39): the Decoder section and the S / M markers
        {
            ui.app().trigger("decoder.RTTY");
            run(ui, screen, 0.4);
            screen.clickText("\xE2\x96\xBC Source");
            screen.clickText("\xE2\x96\xBC Radio");
            run(ui, screen, 0.2);
            check(screen.contains("Decoder: RTTY") && screen.contains("Tones") && screen.contains("Speed") &&
                      screen.contains("Polarity") && screen.contains("Grab signal"),
                  "RTTY: the Decoder section while RTTY decodes", screen.text());
            check(clickField(screen, "Tones"), "RTTY: Tones opens");
            screen.key(gfx::terminal::KeyDown);
            screen.key(gfx::terminal::KeyEnter);
            run(ui, screen, 0.3);
            check(store.get("rtty_tones") == "manual", "RTTY: Tones Manual (saved)");
            // The markers' labels on the audio spectrum: M and S on the manual colour.
            auto findMarker = [&ui](char label, int& mx, int& my) {
                const gfx::ui::Surface& sf = ui.app().surface();
                for (int yy = sf.height() / 2; yy < sf.height(); ++yy)
                    for (int xx = 0; xx < sf.width() / 2; ++xx)
                        if (sf.at(xx, yy).ch == static_cast<std::uint32_t>(label) && sf.at(xx, yy).bg == ui.app().theme().warn) {
                            mx = xx;
                            my = yy;
                            return true;
                        }
                return false;
            };
            int mx = 0, my = 0, sx = 0, sy = 0;
            check(findMarker('M', mx, my) && findMarker('S', sx, sy) && sx < mx, "RTTY: S and M marked on the audio spectrum, S left of M");
            const double mark0 = store.getNumber("rtty_mark", 0);
            screen.drag(mx, my + 2, mx + 6, my + 2);
            run(ui, screen, 0.2);
            check(store.getNumber("rtty_mark", 0) > mark0 + 50, "RTTY: dragging M to the right raises the mark tone (saved)");
            check(findMarker('M', mx, my) && findMarker('S', sx, sy), "RTTY: the markers follow");
            screen.drag(sx, sy + 2, mx + 4, sy + 2);  // S past M
            run(ui, screen, 0.2);
            check(store.get("rtty_polarity") == "reverse" && store.getNumber("rtty_space", 0) > store.getNumber("rtty_mark", 0),
                  "RTTY: S dragged past M: polarity Reverse (the drag updates the controls)");
            check(screen.contains("Reverse"), "RTTY: the Polarity field shows Reverse", screen.text());
            check(screen.clickText("[ Reset to Auto ]") && store.get("rtty_tones") == "auto" && store.get("rtty_polarity") == "auto",
                  "RTTY: Reset to Auto");
            // Auto + lock: the pair found, the dial follows it (centred: the dial on the signal)
            check(clickField(screen, "Tones"), "RTTY: Tones opens again");
            screen.key(gfx::terminal::KeyDown);
            screen.key(gfx::terminal::KeyDown);
            screen.key(gfx::terminal::KeyEnter);
            run(ui, screen, 0.3);
            check(store.get("rtty_tones") == "lock", "RTTY: Tones Auto + lock (saved)");
            const double fBefore = radio.settings().frequency;
            radio.tune(7312000 + 170);  // the 45/170 station, 170 Hz off
            double fLock = 0;
            for (int k = 0; k < 40 && std::fabs(fLock - 7312000) > 15; ++k) {
                run(ui, screen, 0.25);
                fLock = radio.settings().frequency;
            }
            check(std::fabs(fLock - 7312000) <= 15, "RTTY: Auto + lock brings the dial onto the station (7.312 MHz) from 170 Hz off",
                  std::to_string(fLock));
            check(screen.clickText("[ Reset to Auto ]") && store.get("rtty_tones") == "auto", "RTTY: back to Auto");
            radio.tune(fBefore);  // (back where the later checks expect the dial)
            ui.app().trigger("decoder.off");
            run(ui, screen, 0.3);
            check(!screen.contains("Decoder: RTTY"), "RTTY: the Decoder section goes with the decoder", screen.text());
            screen.clickText("\xE2\x96\xB6 Source");
            screen.clickText("\xE2\x96\xB6 Radio");
        }

        // ---- Every decoder tunable (D39, §8b.2): CW on the demo band's CW station
        {
            const double f0 = radio.settings().frequency;
            radio.tune(7.275e6);
            ui.app().trigger("decoder.CW");
            run(ui, screen, 4.0);  // (the tone found)
            screen.clickText("\xE2\x96\xBC Source");
            screen.clickText("\xE2\x96\xBC Radio");
            run(ui, screen, 0.2);
            check(screen.contains("Decoder: CW") && screen.contains("Speed (WPM)") && screen.contains("Sensitivity") &&
                      screen.contains("Tone filter"),
                  "CW: the Decoder section with its controls", screen.text());
            check(clickField(screen, "Speed (WPM)"), "CW: Speed opens");
            for (int k = 0; k < 6; ++k) screen.key(gfx::terminal::KeyDown);  // Auto 5 10 12 15 18 [20]
            screen.key(gfx::terminal::KeyEnter);
            run(ui, screen, 0.2);
            check(store.getNumber("dec_cw_wpm", 0) == 20, "CW: Speed 20 WPM chosen and saved");
            // The tone found, marked T on the audio spectrum (Auto colour); dragged: a tone by hand.
            int tx = -1, ty = -1;
            const gfx::ui::Surface& sf = ui.app().surface();
            int fx = 0, fy = 0;
            const int below = screen.find("Freq: ", fx, fy) ? fy + 1 : 0;   // (under the toolbar: its lit Tones button is no marker)
            for (int yy = below; yy < sf.height() && tx < 0; ++yy)
                for (int xx = 0; xx < sf.width() / 2; ++xx)
                    if (sf.at(xx, yy).ch == 'T' && (sf.at(xx, yy).bg == ui.app().theme().good || sf.at(xx, yy).bg == ui.app().theme().warn)) {
                        tx = xx;
                        ty = yy;
                        break;
                    }
            check(tx >= 0, "CW: the tone found is marked T on the audio spectrum", screen.text());
            if (tx >= 0) {
                screen.drag(tx, ty + 2, tx + 4, ty + 2);
                run(ui, screen, 0.2);
                check(store.getNumber("dec_cw_tone", 0) > 0, "CW: T dragged: a tone by hand (saved)");
            }
            check(screen.clickText("[ Reset to Auto ]") && !store.has("dec_cw_wpm") && !store.has("dec_cw_tone"),
                  "CW: Reset to Auto clears the hand settings");
            ui.app().trigger("decoder.ACARS");
            run(ui, screen, 0.3);
            check(screen.contains("Decoder: ACARS") && screen.contains("Nothing to tune"),
                  "ACARS: nothing to tune, said so", screen.text());
            ui.app().trigger("decoder.off");
            run(ui, screen, 0.2);
            // FT8: the world map beside the decoded text, a marker on each station heard
            // with a locator (the demo band's FT8 dial: CQs from IO91, JO62, IL18, ...).
            radio.setLocator("FN31pr");
            radio.tune(14.074e6);
            ui.app().trigger("decoder.FT8");
            bool mapped = false;
            for (int k = 0; k < 50 && !mapped; ++k) {  // a slot is 15 s: up to two slots and the decode
                run(ui, screen, 1.0);
                mapped = screen.contains("FT8 map [m - full] \xC2\xB7 ") && !screen.contains("FT8 map [m - full] \xC2\xB7 0 stations");
            }
            check(mapped, "FT8: the map beside the text, stations on it", screen.text());
            int mapX = -1, callX = -1;
            struct Col {  // a byte offset in a row as a screen column (UTF-8)
                static int of(const std::string& r, size_t at) {
                    int n = 0;
                    for (size_t i = 0; i < at && i < r.size(); ++i) n += (static_cast<unsigned char>(r[i]) & 0xC0) != 0x80;
                    return n;
                }
            };
            for (int yy = 0; yy < 50 && callX < 0; ++yy) {
                const std::string r = screen.row(yy);
                const size_t m = r.find("FT8 map");
                if (m != std::string::npos) mapX = Col::of(r, m);
                if (mapX < 0 || m != std::string::npos) continue;
                const char* calls[] = {"G4OGR", "DL1OGS", "EA8OGR", "K1OGS", "VK2OGS", "PA3OGR", "JA1OGR"};
                for (size_t c = 0; c < 7 && callX < 0; ++c) {
                    const size_t at = r.rfind(calls[c]);
                    if (at != std::string::npos && Col::of(r, at) > mapX) callX = Col::of(r, at);
                }
            }
            check(callX > mapX && mapX > 0, "FT8: a station's call drawn on the map", screen.text());
            check(screen.contains("\xE2\x86\x92 ") && (screen.contains("calls anyone (CQ)") || screen.contains("answers") || screen.contains("you are")),
                  "FT8: each message explained in plain words", screen.text());
            // P: the dashboard in place of the spectrum, the decoder panel's map kept
            ui.app().trigger("ftx.dashboard");
            run(ui, screen, 1.5);
            check(screen.contains("FT8 dashboard") && screen.contains("Most heard:") && screen.contains("Distance") && screen.contains("Sort"),
                  "FT8 dashboard: filters, summary", screen.text());
            // (since D58 the tone waterfall shares the room: at 50 rows the charts have none left; 60 rows give them theirs)
            screen.resize(160, 60);
            run(ui, screen, 0.5);
            check(screen.contains("FT8 dashboard") && screen.contains("stations by distance"), "FT8 dashboard: charts (160 x 60)", screen.text());
            screen.resize(160, 50);
            run(ui, screen, 0.5);
            check(screen.contains("FT8 map"), "FT8 dashboard: the decoder panel's map still there");
            check(store.get("ftx_dash", "") == "1", "FT8 dashboard: remembered");
            bool listed = false;
            for (int yy = 0; yy < 50 && !listed; ++yy) {
                const std::string r = screen.row(yy);
                listed = r.find("Heard") == std::string::npos && (r.find("G4OGR") != std::string::npos || r.find("DL1OGS") != std::string::npos) &&
                         r.find("Most heard") == std::string::npos && r.find("\xE2\x86\x92") == std::string::npos;
            }
            check(listed, "FT8 dashboard: stations in the table", screen.text());
            ui.app().trigger("ftx.dashboard");
            run(ui, screen, 0.3);
            check(!screen.contains("FT8 dashboard") && store.get("ftx_dash", "") == "0", "FT8 dashboard: P again: the spectrum back");
            // m: the map big in place of the spectrum (the strip above), not the next mode
            {
                int mx = 0, myBefore = -1, myBig = -1, myAfter = -1;
                screen.find("FT8 map", mx, myBefore);
                const dsp::Mode modeBefore = radio.settings().mode;
                screen.key('m');
                run(ui, screen, 0.5);
                screen.find("FT8 map", mx, myBig);
                check(myBig >= 0 && myBig < myBefore - 10 && radio.settings().mode == modeBefore && store.get("ftx_map", "") == "1",
                      "FT8 map: m shows it big above the decoder panel (the mode unchanged)",
                      std::to_string(myBefore) + " -> " + std::to_string(myBig));
                check(screen.contains("[m - mini]") && !screen.contains("[m - full]"), "FT8 map: big, its title says m goes back to mini");
                check(screen.contains("SNR dB") && screen.contains("dim = older slot") && screen.contains("+10"), "FT8 map: big, the colour legend at its top left");
                check(myBig >= 9 && screen.contains("FT8 ") && !screen.contains("FT8 dashboard"),
                      "FT8 map: the spectrum and waterfall a strip above it", screen.text());
                screen.key('m');
                run(ui, screen, 0.3);
                screen.find("FT8 map", mx, myAfter);
                check(myAfter == myBefore && store.get("ftx_map", "") == "0", "FT8 map: m again: back beside the text");
                check(screen.contains("[m - full]"), "FT8 map: small, its title says m makes it full", screen.row(myAfter));
                check(!screen.contains("dim = older slot"), "FT8 map: small, no colour legend");
            }
            ui.app().trigger("decoder.off");
            run(ui, screen, 0.2);
            check(!screen.contains("FT8 map"), "FT8 off: the map goes");
            // SSTV / weather fax: m the picture big (the decoder panel gives its
            // place up), s the pixel style through Graphicx's modes.
            {
                ui.app().trigger("decoder.SSTV");
                run(ui, screen, 0.5);
                check(screen.contains("[m - big] [s - half]"), "SSTV: the title shows m (big) and s (style)", screen.text());
                int px = 0, pyBefore = -1, pyBig = -1;
                screen.find("[m - big]", px, pyBefore);
                const dsp::Mode modeBefore = radio.settings().mode;
                const double sqlBefore = radio.settings().squelchDb;
                screen.key('m');
                run(ui, screen, 0.5);
                screen.find("[m - small]", px, pyBig);
                check(pyBig >= 9 && pyBig < pyBefore - 10 && radio.settings().mode == modeBefore && store.get("picture_big", "") == "1",
                      "SSTV: m shows the picture big under the spectrum strip (the mode unchanged)",
                      std::to_string(pyBefore) + " -> " + std::to_string(pyBig));
                screen.key('s');
                run(ui, screen, 0.3);
                check(screen.contains("[s - quadrants]") && store.get("picture_pixels", "") == "quadrants" && radio.settings().squelchDb == sqlBefore,
                      "SSTV: s goes to the next pixel style (not the squelch)", screen.text());
                for (int k = 0; k < 3; ++k) screen.key('s');
                run(ui, screen, 0.3);
                check(screen.contains("[s - dots]"), "SSTV: s cycles on through braille and ASCII to dots");
                screen.key('s');
                run(ui, screen, 0.3);
                check(screen.contains("[s - half]") && store.get("picture_pixels", "") == "half", "SSTV: and back to half blocks");
                // The fax shares the big view and the style.
                ui.app().trigger("decoder.FAX");
                run(ui, screen, 0.5);
                check(screen.contains("[m - small] [s - half]"), "FAX: the same big view (remembered)", screen.text());
                screen.key('m');
                run(ui, screen, 0.3);
                int pyAfter = -1;
                screen.find("[m - big]", px, pyAfter);
                check(pyAfter > pyBig + 10 && store.get("picture_big", "") == "0", "FAX: m again: back in the decoder panel");
                ui.app().trigger("decoder.off");
                run(ui, screen, 0.2);
                check(!screen.contains("[m - big]"), "picture decoders off: the hints go", screen.text());
            }
            radio.tune(f0);
            screen.clickText("\xE2\x96\xB6 Source");
            screen.clickText("\xE2\x96\xB6 Radio");
            run(ui, screen, 0.2);
        }

        // ---- Frequency Manager, band plan, theme (D36, D37)
        {
            run(ui, screen, 0.2);
            screen.clickText("\xE2\x96\xBC Source");
            screen.clickText("\xE2\x96\xBC Radio");
            check(screen.clickText("\xE2\x96\xB6 Frequency Manager") && screen.contains("Add here") &&
                      screen.contains("General"),  // (its "Bookmark names" further down, below a 5-row dial)
                  "Frequency Manager: its section opens with the General list", screen.text());
            const size_t before = store.memoriesIn("General").size();
            check(screen.clickText("[ Add here ]") && screen.contains("Add bookmark"), "Frequency Manager: Add here asks a name");
            screen.key(gfx::terminal::KeyEnter);
            run(ui, screen, 0.1);
            const std::vector<size_t> general = store.memoriesIn("General");
            check(general.size() == before + 1 && std::abs(store.memories[general.back()].hz - radio.settings().frequency) < 1,
                  "Frequency Manager: the frequency you are on saved in General");
            check(screen.clickText("[ New list ]"), "Frequency Manager: New list asks a name");
            screen.type("DX");
            screen.key(gfx::terminal::KeyEnter);
            run(ui, screen, 0.1);
            check(store.findList("DX") && screen.contains("[ DX"), "Frequency Manager: a new list, chosen at once", screen.text());
            // Import SDR++'s own file into the lists.
            const std::string path = std::string(dir) + "/fm.json";
            {
                std::FILE* f = std::fopen(path.c_str(), "w");
                std::fputs("{\"lists\": {\"Shortwave\": {\"bookmarks\": {\"Radio Brasil\": {\"bandwidth\": 2946.3, "
                           "\"frequency\": 6140050.0, \"mode\": 2}}, \"showOnWaterfall\": true}}}",
                           f);
                std::fclose(f);
            }
            check(screen.clickText("[ Import ]") && screen.contains("Import bookmarks"), "Frequency Manager: Import asks a file");
            for (size_t i = 0; i < app::sdrppBookmarksPath().size(); ++i) screen.key(gfx::terminal::KeyBackspace);
            screen.type(path);
            screen.key(gfx::terminal::KeyEnter);
            run(ui, screen, 0.1);
            const std::vector<size_t> sw = store.memoriesIn("Shortwave");
            check(sw.size() == 1 && store.memories[sw[0]].mode == dsp::Mode::AM && store.memories[sw[0]].hz == 6140050,
                  "Frequency Manager: SDR++'s file imported (Shortwave: Radio Brasil, AM)");
            // A bookmark in view is drawn on the spectrum with its name.
            app::Memory near = {"MYMARK", radio.settings().frequency + 200e3, dsp::Mode::WFM, 0, "General"};
            store.addMemory(near);
            run(ui, screen, 0.3);
            check(screen.contains("MYMARK"), "Frequency Manager: a shown list's bookmark is named on the spectrum", screen.text());
            store.findList("General")->shown = false;
            run(ui, screen, 0.3);
            check(!screen.contains("MYMARK"), "Frequency Manager: a hidden list's bookmarks are not drawn");
            store.findList("General")->shown = true;
            screen.clickText("\xE2\x96\xBC Frequency Manager");
            // Band plan: General has "FM Broadcast" (87.5-108 MHz) over the demo band.
            check(screen.clickText("\xE2\x96\xB6 Band Plan") && screen.contains("Author: Ryzerth") &&
                      screen.contains("Country: Worldwide"),
                  "Band plan: its section shows the plan's country and author", screen.text());
            run(ui, screen, 0.3);
            check(screen.contains("FM Broadcast"), "Band plan: the band's name in the strip over the spectrum", screen.text());
            check(clickField(screen, "Show band plan"), "Band plan: switched off by a click");
            run(ui, screen, 0.3);
            check(!screen.contains("FM Broadcast"), "Band plan: and the strip is gone");
            clickField(screen, "Show band plan");
            screen.clickText("\xE2\x96\xBC Band Plan");
            // ICOM radios: a profile typed in and saved (privately), the
            // password never on screen, the radio in the Device list, deleted.
            {
                check(screen.clickText("\xE2\x96\xB6 ICOM radios") && screen.contains("Radio profile") && screen.contains("New radio") &&
                          screen.contains("Radio address") && screen.contains("Password"),
                      "ICOM radios: its section, a new radio's fields", screen.text());
                auto typeInto = [&](const std::string& label, const std::string& text) {
                    int x, y;
                    if (!screen.find(label, x, y)) return false;
                    screen.click(x + 18, y);
                    run(ui, screen, 0.05);
                    screen.type(text);
                    run(ui, screen, 0.05);
                    return true;
                };
                check(typeInto("Profile name", "Shack") && typeInto("Radio address", "192.168.7.7") && typeInto("User", "ham") &&
                          typeInto("Password", "s3cretPW"),
                      "ICOM radios: fields typed in", screen.text());
                check(!screen.contains("s3cretPW") && screen.contains("\xE2\x80\xA2\xE2\x80\xA2\xE2\x80\xA2"),
                      "ICOM radios: the password shown as dots", screen.text());
                check(screen.clickText("Save profile"), "ICOM radios: Save profile");
                run(ui, screen, 0.2);
                const std::string ini = std::string(dir) + "/icom.ini";
                struct stat st;
                std::ifstream f(ini.c_str());
                const std::string text((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
                check(stat(ini.c_str(), &st) == 0 && (st.st_mode & 0777) == 0600 && text.find("[Shack]") != std::string::npos &&
                          text.find("host = 192.168.7.7") != std::string::npos && text.find("password = s3cretPW") != std::string::npos,
                      "ICOM radios: saved in icom.ini, mode 0600", text);
                const std::vector<app::DeviceChoice> devs = app::availableDevices(radio.sourceId(), radio.sourceName());
                bool listed = false;
                for (size_t i = 0; i < devs.size(); ++i) listed = listed || (devs[i].id == "icom:Shack" && devs[i].label == "ICOM: Shack (network 192.168.7.7)");
                check(listed, "ICOM radios: in the Device list");
                check(screen.clickText("Delete profile"), "ICOM radios: Delete profile");
                run(ui, screen, 0.2);
                check(screen.contains("Delete the ICOM radio Shack") && screen.clickText("[ Delete ]"), "ICOM radios: asked first", screen.text());
                run(ui, screen, 0.2);
                std::ifstream g(ini.c_str());
                const std::string after((std::istreambuf_iterator<char>(g)), std::istreambuf_iterator<char>());
                check(after.find("[Shack]") == std::string::npos && after.find("s3cretPW") == std::string::npos, "ICOM radios: deleted", after);
                // Device > ICOM radios...: the list from icom.ini (written by
                // the API), a radio's Connect / Edit / Delete, New radio.
                {
                    icom::ProfileStore radios(ini);
                    icom::Profile p;
                    p.name = "Attic";
                    p.host = "192.168.9.9";
                    p.user = "op";
                    p.password = "pw9";
                    std::string err;
                    check(radios.add(p, err), "ICOM panel: a radio added through the API: " + err);
                    check(screen.clickText("Device \xE2\x96\xBE") && screen.contains("ICOM radios...") && screen.clickText("ICOM radios..."),
                          "ICOM panel: in the Device menu", screen.text());
                    run(ui, screen, 0.1);
                    check(screen.contains("Attic") && screen.contains("192.168.9.9:50001") && screen.contains("New radio..."),
                          "ICOM panel: the saved radio and New radio", screen.text());
                    check(screen.clickText("Attic"), "ICOM panel: a radio picked");
                    run(ui, screen, 0.1);
                    check(screen.contains("Connect") && screen.contains("Edit") && screen.contains("Delete") && !screen.contains("pw9"),
                          "ICOM panel: Connect, Edit, Delete (no password shown)", screen.text());
                    check(screen.clickText("Edit"), "ICOM panel: Edit", screen.text());
                    run(ui, screen, 0.2);
                    check(screen.contains("Radio address") && screen.contains("192.168.9.9"),
                          "ICOM panel: Edit opens its fields in Settings", screen.text());
                    check(screen.clickText("Device \xE2\x96\xBE") && screen.clickText("ICOM radios...") && screen.clickText("Attic"),
                          "ICOM panel: picked again", screen.text());
                    run(ui, screen, 0.1);
                    check(screen.clickText("Delete"), "ICOM panel: Delete", screen.text());
                    run(ui, screen, 0.1);
                    check(screen.contains("Delete the ICOM radio Attic") && screen.clickText("[ Delete ]"), "ICOM panel: asked first", screen.text());
                    run(ui, screen, 0.2);
                    std::vector<icom::Profile> left;
                    check(radios.list(left, err) && left.empty(), "ICOM panel: removed from icom.ini");
                    check(screen.contains("No radio yet") && screen.contains("New radio..."), "ICOM panel: back to the (empty) list", screen.text());
                    check(screen.clickText("New radio..."), "ICOM panel: New radio");
                    run(ui, screen, 0.2);
                    check(screen.contains("Profile name") && screen.contains("Radio address"), "ICOM panel: a new radio's fields", screen.text());
                }
                screen.clickText("\xE2\x96\xBC ICOM radios");
                run(ui, screen, 0.1);
            }
            // Display: Theme, Color map and Trace as choices.
            check(screen.clickText("\xE2\x96\xB6 Display") && screen.contains("Theme") && screen.contains("Color map") &&
                      screen.contains("Trace") && screen.contains("[ Shaded"),
                  "Display: Theme, Color map and Trace (Shaded by default)", screen.text());
            check(screen.clickText("[ Shaded") && screen.contains("ASCII line") && screen.contains("Line") &&
                      screen.contains("Filled"),
                  "Display: Trace offers Line, Shaded, Filled, ASCII and ASCII line", screen.text());
            screen.key(gfx::terminal::KeyEscape);
            run(ui, screen, 0.1);
            // Trace color: Theme by default; a colour of one's own for the line only.
            {
                const gfx::Rgb cyan = gfx::rgb(0, 220, 255);
                auto countColor = [&ui](gfx::Rgb c) {
                    int n = 0;
                    const gfx::ui::Surface& sf = ui.app().surface();
                    for (int yy = 0; yy < sf.height(); ++yy)
                        for (int xx = 0; xx < sf.width(); ++xx) n += sf.at(xx, yy).fg == c;
                    return n;
                };
                check(screen.contains("Trace color") && store.get("trace_color", "theme") == "theme" && countColor(cyan) == 0,
                      "Display: Trace color, Theme by default", screen.text());
                check(clickField(screen, "Trace color") && screen.clickText("Cyan"), "Display: Trace color offers Cyan");
                run(ui, screen, 0.3);
                check(store.get("trace_color") == "Cyan" && countColor(cyan) > 20,
                      "Display: the spectrum's line drawn in the chosen colour (and saved)");
                check(clickField(screen, "Trace color"), "Display: back to Theme (the list's first item, by keys)");
                for (int k = 0; k < 15; ++k) screen.key(gfx::terminal::KeyUp);
                screen.key(gfx::terminal::KeyEnter);
                run(ui, screen, 0.3);
                check(store.get("trace_color") == "theme" && countColor(cyan) == 0, "Display: Theme again: the theme's colour, nothing cyan left");
            }
            const std::string themeBefore = ui.app().theme().name;
            ui.app().trigger("view.theme");
            run(ui, screen, 0.2);
            check(ui.app().theme().name != themeBefore, "Display: t still cycles the theme (the choice follows)");
            screen.clickText("\xE2\x96\xBC Display");
            screen.clickText("\xE2\x96\xB6 Source");
            screen.clickText("\xE2\x96\xB6 Radio");
            std::remove(path.c_str());
        }

        // ---- menus by mouse
        const double f0 = radio.settings().frequency;
        check(screen.clickText("Tune \xE2\x96\xBE") && screen.contains("Up 1 MHz"), "Tune menu opens under its button");
        screen.clickText("Up 1 MHz");
        check(std::abs(radio.settings().frequency - (f0 + 1e6)) < 1, "Tune > Up 1 MHz retunes by 1 MHz");
        screen.clickText("Radio \xE2\x96\xBE");
        {
            // (the menu's item: the control bar has a "Mute" of its own, above it with a big dial)
            int rx = 0, ry = 0;
            screen.find("Radio \xE2\x96\xBE", rx, ry);
            for (int y = ry + 1; y < ry + 6; ++y) {
                const std::string r = screen.row(y);
                const std::size_t at = r.find("Mute", 0);
                if (at == std::string::npos) continue;
                int col = 0;  // (columns, not bytes)
                for (std::size_t b = 0; b < at; ++b)
                    if ((static_cast<unsigned char>(r[b]) & 0xC0) != 0x80) ++col;
                if (col < rx || r.compare(at > 4 ? at - 4 : 0, 4, "[ ] ") == 0) continue;
                screen.click(col, y);
                break;
            }
        }
        check(radio.settings().muted, "Radio > Mute mutes");
        screen.key(' ');
        check(!radio.settings().muted, "Space unmutes (the same action)");

        // ---- the frequency prompt, by a click on the big frequency
        screen.click(5, 1);
        check(screen.contains("MHz / kHz / Hz:"), "a click on the frequency asks for one");
        run(ui, screen, 0.05);
        const std::string dialText = app::formatFrequency(radio.settings().frequency);
        check(screen.contains(dialText), "the prompt starts with the dial, to edit", dialText);
        screen.type("abc");
        screen.key(gfx::terminal::KeyEnter);
        check(screen.contains("not a frequency"), "a wrong frequency is refused, the prompt stays");
        for (size_t i = 0; i < 3 + dialText.size(); ++i) screen.key(gfx::terminal::KeyBackspace);
        screen.type("7312.5k");
        screen.key(gfx::terminal::KeyEnter);
        check(std::abs(radio.settings().frequency - 7312500) < 1 && !ui.app().popupOpen(), "a good one tunes and closes it");

        // ---- decoder panel: RTTY text
        ui.app().trigger("decoder.RTTY");
        run(ui, screen, 12);
        check(screen.contains("RTTY") && screen.contains("TUIRADIO"), "RTTY decoder panel shows decoded text");
        check(screen.contains("Monitor RTTY") && screen.contains("DWD weather") && screen.contains("4.583"),
              "the side list gains an RTTY tab with its channels (DWD weather 4.583 MHz)", screen.text());

        // ---- help: from the action table
        screen.key(gfx::terminal::KeyF1);
        check(screen.contains("Tuning") && screen.contains("Up 1 MHz"), "F1 lists the keys from the actions");
        screen.key(gfx::terminal::KeyEnter);

        // ---- narrower: side panel 28, then none; the toolbar wraps
        screen.resize(100, 40);
        run(ui, screen, 0.2);
        check(screen.contains("Bands"), "side panel at 100 columns");
        check(rowHas(screen, 4, "Scan") || rowHas(screen, 4, "Tools"), "toolbar wraps onto a second row", screen.row(4));
        screen.resize(80, 30);
        run(ui, screen, 0.3);
        check(screen.contains("Freq: \xE2\x97\x80") && screen.contains("Vol: \xE2\x97\x80") && screen.contains("Gain: \xE2\x97\x80"),
              "80 columns: the control bar is still there (two rows)", screen.text());
        run(ui, screen, 0.2);
        check(!screen.contains("Bands") && !screen.contains("\xE2\x96\xBC Source"), "no side panel at 80 columns");
        screen.key(',');
        run(ui, screen, 0.2);
        check(screen.contains("\xE2\x96\xBC Source") && screen.contains("PPM correction"), ", shows the Settings panel in place of the spectrum (80 columns)");
        screen.key(gfx::terminal::KeyEscape);
        screen.key(',');
        run(ui, screen, 0.2);
        check(!screen.contains("\xE2\x96\xBC Source"), ", again: back to the spectrum");
        check(rowHas(screen, 6, "Quit") || rowHas(screen, 5, "Quit") || rowHas(screen, 4, "Quit"), "the whole toolbar still reachable",
              screen.row(5) + " / " + screen.row(6));
        check(screen.contains("RTTY"), "decoder panel still there at 80 columns");

        // ---- Hell strip and DAB station list
        screen.resize(160, 50);
        ui.app().trigger("decoder.off");
        radio.tune(223.936e6);
        ui.app().trigger("decoder.DAB");
        run(ui, screen, 8);
        check(screen.contains("TUIRadio Classic") && screen.contains("TUIRadio Plus"), "DAB: the station list", screen.text());
        ui.app().trigger("decoder.off");
        run(ui, screen, 0.3);
        check(!screen.contains("TUIRadio Classic"), "decoder off: the panel goes");

        // ---- VARA HF: the seeds learned from the air, a beacon, the panel
        radio.tune(7105000);
        ui.app().trigger("decoder.VARA");
        run(ui, screen, 2);
        check(screen.contains("VARA") && screen.contains("learning"), "VARA: the panel opens, learning the seeds", screen.text());
        for (int i = 0; i < 90 && !screen.contains("beacon from"); ++i) run(ui, screen, 1);
        check(screen.contains("beacon from"), "VARA: a beacon decoded from the demo station", screen.text());
        check(screen.contains("c04586"), "VARA: the seeds learned and shown", screen.text());
        if (const char* dump = std::getenv("TUIRADIO_DUMP")) {
            FILE* f = std::fopen(dump, "w");
            if (f) {
                std::fputs(screen.text().c_str(), f);
                std::fclose(f);
            }
        }
        ui.app().trigger("decoder.off");
        run(ui, screen, 0.3);

        // ---- the network: this receiver shared; a server found and listed
        {
            store.setNumber("server_port", 41394);
            ui.app().trigger("net.share");
            run(ui, screen, 0.3);
            check(screen.contains("SHARED :41394"), "Share this receiver: SHARED in the status bar", screen.text());
            app::DiscoveryBeacon other;
            app::ServerInfo info;
            info.id = "0badc0de";
            info.name = "ui-test-server";
            info.port = 1299;
            info.device = "RTL-SDR";
            info.centerHz = 1090e6;
            info.maxClients = 4;
            std::string e;
            other.start([info]() { return info; }, e);
            ui.app().trigger("net.servers");
            bool listed = false, self = false;
            for (int k = 0; k < 20 && !(listed && self); ++k) {
                run(ui, screen, 0.25);
                listed = screen.contains("ui-test-server") && screen.contains(":1299");
                self = screen.contains("(this one)");
            }
            check(listed, "Network servers: a server on the network listed (name, address)", screen.text());
            check(self, "Network servers: this one shown as itself (not to pick)");
            screen.key(gfx::terminal::KeyEscape);
            run(ui, screen, 0.2);
            check(!ui.app().popupOpen(), "Network servers: Esc closes it");
            other.stop();
            ui.app().trigger("net.share");
            run(ui, screen, 0.2);
            check(!screen.contains("SHARED :") && store.get("share") == "0", "Share again: no longer shared (saved)");
        }

        // ---- AUTO on the demo VARA station: VARA found, the decoder confirms it
        app::Snapshot snap;
        radio.tune(7104800);
        run(ui, screen, 0.5);
        // (the recording holds a second signal, ~740 Hz above 7.105 MHz, that AUTO may pick when it is the one on
        //  air during the listen; AUTO is pressed again until it settles on the beacons' dial)
        bool started = false, onBeacons = false;
        for (int tries = 0; tries < 10 && !onBeacons; ++tries) {
            ui.app().trigger("auto");
            run(ui, screen, 7);  // (the listen is 2 s, twice when unsure; the demo's frames come and go)
            radio.snapshot(snap);
            const bool vara = snap.decoderOn && snap.decoderKind == dec::Kind::Vara;
            started = started || vara;
            onBeacons = vara && std::abs(radio.settings().frequency - 7105000) <= 100;
            if (!onBeacons) radio.tune(7104800);
        }
        check(started && onBeacons, "AUTO: the demo VARA station found, VARA's decoder started on its dial", screen.text());
        bool confirmed = false;
        for (int i = 0; i < 90 && !confirmed; ++i) {
            run(ui, screen, 1);
            confirmed = radio.varaConfirmed();
        }
        radio.snapshot(snap);
        check(confirmed && snap.decoderOn && snap.decoderKind == dec::Kind::Vara, "AUTO: the VARA decoder confirmed it (seeds or a frame)");
        ui.app().trigger("decoder.off");
        run(ui, screen, 0.3);

        // ---- JS8: the screen (band activity, call activity, messages), p back and forth
        {
            radio.tune(7078000);
            ui.app().trigger("decoder.JS8");
            run(ui, screen, 1);
            app::Snapshot sn;
            radio.snapshot(sn);
            check(sn.decoderOn && sn.decoderKind == dec::Kind::Js8, "JS8: the decoder on");
            check(radio.settings().dataMode && radio.settings().bandwidth == 3000 && screen.contains("DATA"),
                  "JS8: DATA turned on as it starts (the DATA button before the modes), USB 3 kHz");
            check(screen.contains("band activity") && screen.contains("call activity") && screen.contains("messages") &&
                      screen.contains("Callsign") && screen.contains("next decode"),
                  "JS8: the screen with band activity, call activity and messages", screen.text());
            screen.key('p');
            run(ui, screen, 0.5);
            check(!screen.contains("call activity"), "JS8, p: the radio's view");
            screen.key('p');
            run(ui, screen, 0.5);
            check(screen.contains("call activity"), "JS8, p again: the JS8 screen");
            // band activity's bottom border is a bar: dragged up, the panes under it taller (kept in the store)
            // (160 columns: JS8's narrow layout, call activity under band activity)
            {
                int mx = 0, my = 0;
                const bool found = screen.find("call activity", mx, my);
                screen.drag(mx, my - 1, mx, my - 6);
                run(ui, screen, 0.2);
                int nx = 0, ny = 0;
                screen.find("call activity", nx, ny);
                check(found && ny == my - 5, "JS8: band activity's bottom border dragged up 5 rows: the panes under it 5 rows taller",
                      std::to_string(my) + " -> " + std::to_string(ny));
                check(store.has("split_js8") && store.getNumber("split_js8", 0) > 0 && store.getNumber("split_js8", 0) < 0.6,
                      "JS8: the bar's place saved (split_js8)", store.get("split_js8"));
                // wide (200 columns): band activity over the messages, the same bar
                screen.resize(200, 50);
                run(ui, screen, 0.2);
                int wx = 0, wy = 0;
                const bool wide = screen.find("messages", wx, wy) && screen.find("call activity", nx, ny) && ny < wy;
                screen.drag(wx, wy - 1, wx, wy + 3);
                run(ui, screen, 0.2);
                int vx = 0, vy = 0;
                screen.find("messages", vx, vy);
                check(wide && vy == wy + 4, "JS8 wide: band activity over the messages, its border dragged down 4 rows",
                      std::to_string(wy) + " -> " + std::to_string(vy));
                screen.resize(160, 50);
                run(ui, screen, 0.2);
            }
            // the side bar: the lists' bottom border dragged down, Settings lower (kept in the store)
            {
                auto findRight = [&screen](const std::string& t, int& x, int& y) {
                    for (int r = 0; r < screen.rows(); ++r) {
                        const std::string row = screen.row(r);
                        const std::size_t at = row.find(t);
                        if (at != std::string::npos && at > row.size() / 2) {
                            int px = 0, py = 0;
                            if (screen.find(t, px, py) && py == r) { x = px; y = r; return true; }
                            x = 130; y = r;   // (the column in cells is only needed roughly: the side bar)
                            return true;
                        }
                    }
                    return false;
                };
                int sx = 0, sy = 0;
                const bool found = findRight(" Settings ", sx, sy);
                screen.drag(140, sy - 1, 140, sy + 4);
                run(ui, screen, 0.2);
                int tx = 0, ty = 0;
                findRight(" Settings ", tx, ty);
                check(found && ty == sy + 5, "side bar: the lists' bottom border dragged down 5 rows: Settings 5 rows lower",
                      std::to_string(sy) + " -> " + std::to_string(ty));
                check(store.has("split_side") && store.getNumber("split_side", 0) > 1.0 / 3, "side bar: the border's place saved (split_side)",
                      store.get("split_side"));
            }
            ui.app().trigger("decoder.off");
            run(ui, screen, 0.3);
            check(!radio.settings().dataMode, "JS8 off: DATA back off (it was off before)");
            screen.key('0');
            run(ui, screen, 0.3);
            check(radio.settings().dataMode, "0: DATA on by hand");
            ui.app().trigger("decoder.JS8");
            run(ui, screen, 1);
            ui.app().trigger("decoder.off");
            run(ui, screen, 0.3);
            check(radio.settings().dataMode, "DATA set by hand stays on after a decoder stops");
            screen.key('0');
            run(ui, screen, 0.3);
            check(!radio.settings().dataMode, "0 again: DATA off");
        }

        // ---- ADS-B: the demo's six aircraft on the flight map, in the table
        {
            radio.tune(1090000000);
            ui.app().trigger("decoder.ADSB");
            run(ui, screen, 1);
            app::Snapshot sn;
            radio.snapshot(sn);
            check(sn.decoderOn && sn.decoderKind == dec::Kind::Adsb && std::fabs(sn.centerHz - 1090e6) < 1,
                  "ADS-B: the decoder on, the stick centred on 1090 MHz (the demo keeps its 2.048 MS/s)", std::to_string(sn.centerHz));
            bool all = false;
            for (int i = 0; i < 25 && !all; ++i) {
                run(ui, screen, 1);
                all = screen.contains("KLM1023") && screen.contains("DLH4XY") && screen.contains("BAW432") && screen.contains("6 on the map");
            }
            check(all, "ADS-B: the flight map and table show the demo's six aircraft", all ? std::string() : screen.text());
            check(screen.contains("ADS-B 1090 MHz") && screen.contains("Flight") && screen.contains("Sqk") && screen.contains("events"),
                  "ADS-B: the panel's title, the table's columns, the events");
            bool arrows = false, coast = 0;
            int dots = 0;
            for (int y = 0; y < screen.rows(); ++y)
                for (int x = 0; x < screen.columns(); ++x) {
                    const std::uint32_t c = screen.at(x, y).ch;
                    arrows = arrows || (c >= 0x2190 && c <= 0x2199);
                    dots += c > 0x2800 && c <= 0x28ff ? 1 : 0;
                }
            coast = dots > 200;
            check(arrows && coast, "ADS-B: aircraft drawn as arrows over the built-in coastline", std::to_string(dots) + " braille cells");
            check(screen.contains("7700"), "ADS-B: the demo's emergency squawk (7700) in the table", screen.contains("7700") ? std::string() : screen.text());
            int x, y;
            check(screen.find("BAW432", x, y), "ADS-B: an aircraft in the table");
            screen.click(x, y);
            run(ui, screen, 0.6);
            check(screen.contains("FL"), "ADS-B: a row picked: the aircraft selected on the map (its altitude shown)");
            screen.key('p');
            run(ui, screen, 0.5);
            check(!screen.contains("on the map") && screen.contains("KLM1023"), "p: back to the radio's view, the events in the decoder panel");
            screen.key('p');
            run(ui, screen, 0.5);
            // The strip: the spectrum's trace (Braille) in the rows just above
            // the full view's title.
            auto stripAbove = [&](const char* title) {
                int tx, ty, cells = 0;
                if (!screen.find(title, tx, ty)) return 0;
                for (int y = std::max(0, ty - 9); y < ty; ++y)
                    for (int x = 0; x < screen.columns(); ++x) {
                        const std::uint32_t c = screen.at(x, y).ch;
                        cells += c > 0x2800 && c <= 0x28ff ? 1 : 0;
                    }
                return cells;
            };
            check(screen.contains("on the map"), "p again: the flight map");
            check(stripAbove("[p: radio view]") > 20, "the flight map keeps the spectrum and waterfall as a strip above it", std::to_string(stripAbove("[p: radio view]")) + " trace cells");
            ui.app().trigger("decoder.off");
            run(ui, screen, 0.3);
            check(!screen.contains("on the map"), "decoder off: the radio's view again");
        }

        // ---- GNSS (D63-D65): the dial goes to L1, the bias-tee left off (asked for only),
        // the GNSS screen (sky, C/N0, satellites, position, map), p toggles
        {
            radio.tune(100e6);
            radio.setBiasTee(false);
            ui.app().trigger("decoder.GNSS");
            run(ui, screen, 1);
            app::Snapshot sn;
            radio.snapshot(sn);
            check(sn.decoderOn && sn.decoderKind == dec::Kind::Gnss && std::fabs(radio.settings().frequency - 1575.42e6) < 1,
                  "GNSS: the decoder on, the dial on L1 (1575.42 MHz)", std::to_string(radio.settings().frequency));
            run(ui, screen, 0.3);
            check(!radio.settings().biasTee && screen.contains("|  antenna power off"),
                  "GNSS: the bias-tee left off (D63: only when asked), the header says so", screen.contains("|  antenna power off") ? "" : screen.text());
            {  // R6q.20: Settings > Decoder: GNSS holds the command line's options; antenna power asks first
                screen.clickText("\xE2\x96\xBC Source");
                screen.clickText("\xE2\x96\xBC Radio");
                run(ui, screen, 0.3);
                // The panel is narrow: each field scrolled into view in turn.
                int sx = 0, sy = 0;
                const bool section = screen.find("Decoder: GNSS", sx, sy);
                const int kWheelTicks = 120;
                const auto scrollTo = [&](const std::string& text) {
                    for (int k = 0; k < kWheelTicks && section; ++k) screen.wheel(sx, sy, true);
                    run(ui, screen, 0.1);
                    for (int k = 0; k < kWheelTicks && section && !screen.contains(text); ++k) {
                        screen.wheel(sx, sy, false);
                        run(ui, screen, 0.05);
                    }
                    return screen.contains(text);
                };
                const char* wanted[] = {"NMEA output", "RINEX orbits", "Fix as locator", "Antenna power", "3.3-5 V DC",
                                        "[ Use the fix ]", "ough place", "[ Apply GNSS ]"};
                std::string missing;
                for (std::size_t k = 0; k < sizeof wanted / sizeof wanted[0]; ++k)
                    if (!scrollTo(wanted[k])) missing += std::string(wanted[k]) + "; ";
                check(section && missing.empty(), "GNSS Settings: NMEA, RINEX orbits, set locator, antenna power with its warning, the fix button, the rough place",
                      missing.empty() ? "" : "missing: " + missing + "\n" + screen.text());
                const bool asked = scrollTo("Antenna power") && clickField(screen, "Antenna power");
                run(ui, screen, 0.3);
                const bool dialog = screen.contains("Turn it on?") && screen.contains("Keep off");
                const bool stillOff = !radio.settings().biasTee;
                screen.clickText("Keep off");
                run(ui, screen, 0.3);
                check(asked && dialog && stillOff && !radio.settings().biasTee, "GNSS Settings: antenna power asks first; Keep off leaves it off",
                      dialog ? "" : screen.text());
                clickField(screen, "Antenna power");
                run(ui, screen, 0.3);
                screen.clickText("Power on");
                run(ui, screen, 0.3);
                const bool on = radio.settings().biasTee;
                clickField(screen, "Antenna power");
                run(ui, screen, 0.3);
                check(on && !radio.settings().biasTee && !screen.contains("Turn it on?"), "GNSS Settings: Power on turns it on; off again at once, no question");
                clickField(screen, "Antenna power");  // asked, then GNSS stopped before the answer
                run(ui, screen, 0.3);
                const bool askedAgain = screen.contains("Turn it on?");
                ui.app().trigger("decoder.off");
                run(ui, screen, 0.3);
                screen.clickText("Power on");
                run(ui, screen, 0.3);
                check(askedAgain && !radio.settings().biasTee, "GNSS Settings: Power on after GNSS stopped leaves it off (D63)");
                ui.app().trigger("decoder.GNSS");
                run(ui, screen, 0.5);
                scrollTo("Decoder: GNSS");
                check(!store.has("bias_tee") && !store.has("dec_gnss_bias"), "GNSS Settings: antenna power never saved (D63)");
                scrollTo("Decoder: GNSS");
                screen.clickText("\xE2\x96\xB6 Source");
                screen.clickText("\xE2\x96\xB6 Radio");
                run(ui, screen, 0.2);
            }
            {
                int bx, by;
                run(ui, screen, 0.3);
                const bool seen = screen.find("Bias-tee", bx, by);
                if (seen) screen.click(bx - 2, by);
                run(ui, screen, 0.3);
                const bool asked = screen.contains("Turn it on?") && screen.contains("GNSS stops") && !radio.settings().biasTee;
                screen.clickText("Keep off");
                run(ui, screen, 0.3);
                const bool keptOff = !radio.settings().biasTee;
                check(seen && asked && keptOff, "GNSS: the header's Bias-tee asks first (D71); Keep off leaves it off",
                      asked ? "" : screen.text());
                if (seen) screen.click(bx - 2, by);
                run(ui, screen, 0.3);
                screen.clickText("Power on");
                run(ui, screen, 0.3);
                const bool on = radio.settings().biasTee;
                if (seen) screen.click(bx - 2, by);
                run(ui, screen, 0.3);
                const bool offAgain = !radio.settings().biasTee && !screen.contains("Turn it on?");
                if (seen) screen.click(bx - 2, by);  // on, for the stop below
                run(ui, screen, 0.3);
                screen.clickText("Power on");
                run(ui, screen, 0.3);
                check(seen && on && offAgain && radio.settings().biasTee, "GNSS: the header's Bias-tee: Power on turns it on, off at once, on again");
            }
            bool shown = false;
            for (int i = 0; i < 10 && !shown; ++i) {
                run(ui, screen, 0.5);
                shown = screen.contains(" Sky ") && screen.contains("C/N0") && screen.contains("No fix") && screen.contains("searching PRN");
            }
            check(shown, "GNSS: the sky, the C/N0 bars, no fix, the receiver searching", shown ? std::string() : screen.text());
            check(screen.contains("0 tracked") && screen.contains("interference cut"),
                  "GNSS: the demo's carriers near L1 are cut, so nothing false is tracked", screen.contains("0 tracked") ? "" : screen.text());
            int tx, ty;
            if (screen.find(" Position ", tx, ty)) screen.click(tx + 2, ty);
            run(ui, screen, 0.5);
            check(screen.contains("Use as my position") && screen.contains("Fix") && screen.contains("TTFF"), "GNSS: the Position tab, the button");
            if (screen.find(" Signals ", tx, ty)) screen.click(tx + 2, ty);
            run(ui, screen, 0.5);
            check(screen.contains("Satellites") && screen.contains("Acquisition") && screen.contains("Doppler"), "GNSS: the Signals tab: the table, the heatmap");
            screen.key('p');
            run(ui, screen, 0.5);
            check(!screen.contains("C/N0"), "p: the radio's view");
            screen.key('p');
            run(ui, screen, 0.5);
            check(screen.contains("C/N0") || screen.contains("Satellites"), "p again: the GNSS screen");
            ui.app().trigger("decoder.off");
            run(ui, screen, 0.3);
            check(!radio.settings().biasTee && !screen.contains("Satellites") && !screen.contains("C/N0"),
                  "GNSS off: the bias-tee switched on in GNSS goes back off, the radio's view");
            ui.app().trigger("decoder.GNSS");
            run(ui, screen, 0.5);
            radio.setBiasTee(true);  // (as the header toggle)
            const bool onAgain = radio.settings().biasTee;
            ui.app().trigger("decoder.ADSB");  // straight to another decoder
            run(ui, screen, 0.5);
            check(onAgain && !radio.settings().biasTee, "GNSS to ADS-B directly: the bias-tee back off too");
            ui.app().trigger("decoder.off");
            run(ui, screen, 0.3);
            radio.setBiasTee(true);  // on before GNSS: left on, during and after
            ui.app().trigger("decoder.GNSS");
            run(ui, screen, 0.5);
            const bool stayed = radio.settings().biasTee && !screen.contains("|  antenna power off");  // (the header, not the status line)
            ui.app().trigger("decoder.off");
            run(ui, screen, 0.3);
            check(stayed && radio.settings().biasTee, "GNSS: a bias-tee already on stays on, and after the stop", std::string(stayed ? "" : "during ") + (radio.settings().biasTee ? "" : "after"));
            radio.setBiasTee(false);
        }

        // ---- D71: the Source section's Bias T asks too (outside GNSS: no put-back sentence)
        {
            radio.setBiasTee(false);
            run(ui, screen, 0.3);
            // The block above set the radio directly, past the toggle: if the box
            // still shows on, a click turns it off (no question for off).
            for (int y = 0; y < screen.rows(); ++y)
                if (screen.row(y).find("Bias T") != std::string::npos && screen.row(y).find("[\xE2\x9C\x94]") != std::string::npos) {
                    clickField(screen, "Bias T");
                    run(ui, screen, 0.3);
                    break;
                }
            const bool seen = clickField(screen, "Bias T");
            run(ui, screen, 0.3);
            const bool asked = screen.contains("Turn it on?") && !screen.contains("GNSS stops") && !radio.settings().biasTee;
            screen.clickText("Keep off");
            run(ui, screen, 0.3);
            check(seen && asked && !radio.settings().biasTee, "Source: Bias T asks first (D71); Keep off leaves it off",
                  seen ? (asked ? "" : screen.text()) : "no Bias T field\n" + screen.text());
            clickField(screen, "Bias T");
            run(ui, screen, 0.3);
            screen.clickText("Power on");
            run(ui, screen, 0.3);
            const bool on = radio.settings().biasTee;
            clickField(screen, "Bias T");
            run(ui, screen, 0.3);
            check(on && !radio.settings().biasTee && !screen.contains("Turn it on?"), "Source: Bias T Power on turns it on; off at once, no question");
            radio.setBiasTee(false);
        }

        // ---- ISDB-T: the demo's one-seg station on channel 14, its test card on the TV screen
        {
            radio.tune(473.5e6);  // off the channel: starting the decoder tunes to it
            ui.app().trigger("decoder.ISDBT");
            run(ui, screen, 0.5);
            app::Snapshot sn;
            radio.snapshot(sn);
            check(sn.decoderOn && sn.decoderKind == dec::Kind::Isdbt && std::fabs(radio.settings().frequency - (473e6 + 1e6 / 7)) < 1,
                  "ISDB-T: the decoder on, tuned to channel 14 (473.143 MHz)", std::to_string(radio.settings().frequency));
            // The card's yellow and magenta bars on screen (cells coloured like
            // them, in either colour of the cell): the fewer of the two.
            auto pictureCells = [&]() {
                int yellow = 0, magenta = 0;
                for (int y = 0; y < screen.rows(); ++y)
                    for (int x = 0; x < screen.columns(); ++x) {
                        const gfx::ui::Cell& c = screen.at(x, y);
                        const gfx::Rgb cs[2] = {c.fg, c.bg};
                        bool ye = false, ma = false;
                        for (int k = 0; k < 2; ++k) {
                            ye = ye || (cs[k].r > 140 && cs[k].g > 140 && cs[k].b < 70);
                            ma = ma || (cs[k].r > 140 && cs[k].b > 140 && cs[k].g < 70);
                        }
                        yellow += ye;
                        magenta += ma;
                    }
                return std::min(yellow, magenta);
            };
            bool shown = false;
            for (int i = 0; i < 30 && !shown; ++i) {
                run(ui, screen, 1);
                shown = screen.contains("TUIRadio TV") && screen.contains("Test card") && pictureCells() > 100;
            }
            check(shown, "ISDB-T: the test card on the TV screen, with the service and the programme",
                  std::to_string(pictureCells()) + " bar cells; " + screen.text());
            check(screen.contains("TV 14") && screen.contains("TUIRadio Demo") && screen.contains("16QAM 2/3") && screen.contains("MER"),
                  "ISDB-T: the channel and network in the title, the modulation and MER in the signal table");
            check(screen.contains("constellation") && screen.contains("Station clock"), "ISDB-T: the constellation, the station's clock");
            {  // The channel badge (D54, §6k): big letters over the picture's top-left corner for 5 s; Space is not Mute here
                auto badgeCells = [&]() {
                    const gfx::Theme& th = ui.app().theme();
                    int n = 0;
                    for (int y = 0; y < screen.rows(); ++y)
                        for (int x = 0; x < screen.columns(); ++x) {
                            const gfx::ui::Cell& c = screen.at(x, y);
                            const bool block = c.ch == 0x2580 || c.ch == 0x2584 || c.ch == 0x2588 || (c.ch >= 0x2596 && c.ch <= 0x259F);
                            const bool ink = c.fg == th.accent || c.fg == th.text, inkBg = c.bg == th.accent || c.bg == th.text;
                            if (block && ((ink && c.bg == th.panel) || (c.fg == th.panel && inkBg))) ++n;
                        }
                    return n;
                };
                screen.key('p');  // (the radio's view, then the big panel again: the badge comes back)
                run(ui, screen, 0.5);
                screen.key('p');
                run(ui, screen, 0.5);
                const int on = badgeCells();
                check(on > 40, "D54: entering the big panel shows the channel badge in big letters (number and name)", std::to_string(on) + " badge cells");
                run(ui, screen, app::kTvBadgeSeconds + 1);
                const int off = badgeCells();
                check(off == 0, "D54: the badge goes after 5 s", std::to_string(off) + " badge cells");
                const bool mutedBefore = radio.settings().muted;
                screen.key(' ');
                run(ui, screen, 0.5);
                check(radio.settings().muted == mutedBefore, "D54: Space in the big panel steps the programme, it does not mute");
            }
            {  // Record TS: the multiplex into a .ts file (here into the test's folder; the menu's goes to the Recorder's)
                std::string e, path;
                const bool started = radio.startTsRecording(std::string(dir) + "/mux", e, true, &path);
                run(ui, screen, 3);
                const bool shown = screen.contains("REC TS");
                ui.app().trigger("tv.record");  // (recording: the action stops it)
                run(ui, screen, 0.3);
                std::vector<unsigned char> b;
                if (std::FILE* f = std::fopen(path.c_str(), "rb")) {
                    unsigned char buf[65536];
                    std::size_t n;
                    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) b.insert(b.end(), buf, buf + n);
                    std::fclose(f);
                }
                bool synced = b.size() >= 188 * 100 && b.size() % 188 == 0;
                for (std::size_t i = 0; synced && i < b.size(); i += 188) synced = b[i] == 0x47;
                check(started && shown && synced && !radio.tsRecording() && path.size() > 3 && path.compare(path.size() - 3, 3, ".ts") == 0,
                      "ISDB-T: Record TS writes whole 188-byte packets to a .ts file; the status bar shows it; the action stops it",
                      path + ": " + std::to_string(b.size()) + " bytes " + e);
                std::remove(path.c_str());
            }
            screen.key('p');
            run(ui, screen, 0.5);
            check(screen.contains("TUIRadio TV") && screen.contains("p: big") && pictureCells() > 5,
                  "p: back to the radio's view; the picture stays in sight in a small TV panel", std::to_string(pictureCells()) + " bar cells; " + screen.text());
            screen.key('p');
            run(ui, screen, 0.5);
            // The strip: the spectrum's trace (Braille) in the rows just above
            // the full view's title.
            auto stripAbove = [&](const char* title) {
                int tx, ty, cells = 0;
                if (!screen.find(title, tx, ty)) return 0;
                for (int y = std::max(0, ty - 9); y < ty; ++y)
                    for (int x = 0; x < screen.columns(); ++x) {
                        const std::uint32_t c = screen.at(x, y).ch;
                        cells += c > 0x2800 && c <= 0x28ff ? 1 : 0;
                    }
                return cells;
            };
            check(pictureCells() > 100, "p again: the TV picture");
            // (> 15: the band takes 3 of the strip's 4 parts, the sound the last, D61)
            check(stripAbove("TV 14") > 15, "the TV screen keeps the spectrum and waterfall as a strip above it", std::to_string(stripAbove("TV 14")) + " trace cells");
            ui.app().trigger("decoder.off");
            run(ui, screen, 0.3);
            check(pictureCells() < 20, "decoder off: the radio's view again");
        }

        // ---- DVB-T2 (no demo multiplex).  The demo band runs at its one
        // rate, 2.048 MS/s: too slow, so the decoder is not started and a
        // message says what it needs (D49).  Then a receiver fast enough (a
        // test source that runs 2-20 MS/s): the decoder on, the channel and
        // the TV screen; Left / Right step the Europe channels.
        {
            radio.tune(571.5e6);  // off the channel: starting the decoder tunes to channel 33
            ui.app().trigger("decoder.DVBT2");
            run(ui, screen, 0.8);
            app::Snapshot sn;
            radio.snapshot(sn);
            check(!sn.decoderOn && sn.decoderRefused.find("DVB-T2 cannot start on") == 0 && screen.contains("needs 8.763 MS/s") &&
                      screen.contains("HackRF"),
                  "DVB-T2 on the demo band (2.048 MS/s): not started; a message says what it needs and what can (a HackRF)", screen.text());
            screen.key(gfx::terminal::KeyEscape);
            run(ui, screen, 0.3);
            std::string e;
            check(radio.switchSource(std::unique_ptr<app::Source>(new FastDemo(o.radio.frequency)), e), "a receiver that runs 2-20 MS/s switched in", e);
            radio.tune(571.5e6);
            ui.app().trigger("decoder.DVBT2");
            run(ui, screen, 0.8);
            radio.snapshot(sn);
            check(sn.decoderOn && sn.decoderKind == dec::Kind::Dvbt2 && std::fabs(radio.settings().frequency - 570e6) < 1,
                  "DVB-T2: the decoder on, tuned to channel 33 (570 MHz)", std::to_string(radio.settings().frequency) + " Hz");
            run(ui, screen, 0.5);
            radio.snapshot(sn);
            check(std::fabs(sn.sampleRate - 64e6 / 7) < 1, "DVB-T2: the receiver raised from 2.048 to exactly 64/7 MS/s",
                  std::to_string(sn.sampleRate));
            check(screen.contains("DVB-T2 TV 33"), "DVB-T2: the TV screen titled with the channel", screen.text());
            screen.key(gfx::terminal::KeyRight);
            run(ui, screen, 0.3);
            const double up = radio.settings().frequency;
            screen.key(gfx::terminal::KeyLeft);
            screen.key(gfx::terminal::KeyLeft);
            run(ui, screen, 0.3);
            check(std::fabs(up - 578e6) < 1 && std::fabs(radio.settings().frequency - 562e6) < 1 && screen.contains("DVB-T2 TV 32"),
                  "DVB-T2: Right / Left step the 8 MHz channels (578, then 562 MHz)", std::to_string(up));
            // Tuned by hand inside a channel: the title and the channels list
            // still say which channel it is.
            radio.tune(587.25e6);
            run(ui, screen, 0.3);
            check(screen.contains("DVB-T2 TV 35"), "DVB-T2: tuned by hand into channel 35 (586 MHz): the title follows", screen.text());
            check(screen.contains("\xE2\x96\xB8TV 35"), "DVB-T2: the channels list marks channel 35 too", [&]() { std::string o2; for (int y = 0; y < 60; ++y) if (screen.row(y).find("TV 3") != std::string::npos) o2 += screen.row(y).substr(screen.row(y).find("TV 3") > 4 ? screen.row(y).find("TV 3") - 4 : 0, 40) + "|"; return o2; }());
            check(!screen.contains("reading its signalling") && !screen.contains("DVB-T2 needs a receiver"),
                  "DVB-T2: the picture's place shows no picture yet (nothing on the air here)", screen.text());
            screen.key('p');
            run(ui, screen, 0.3);
            check(screen.contains("DVB-T2 35") && screen.contains("p: big"), "DVB-T2: p gives the radio's view with the small TV panel", screen.text());
            screen.key('p');
            run(ui, screen, 0.3);
            ui.app().trigger("decoder.off");
            run(ui, screen, 0.3);
            check(!screen.contains("DVB-T2 TV"), "decoder off: the radio's view again");
            run(ui, screen, 0.5);
            radio.snapshot(sn);
            check(std::fabs(sn.sampleRate - 2.048e6) < 1, "decoder off: the receiver's 2.048 MS/s given back", std::to_string(sn.sampleRate));
            check(radio.switchSource(app::makeDemoSource(o.sampleRate, o.radio.frequency), e), "back to the demo band", e);
            run(ui, screen, 0.3);

            // The channel that worked last time: DVB-T2 opens there.
            store.set("tv_channel_dvbt2", "642000000");
            radio.tune(100.3e6);
            ui.app().trigger("decoder.DVBT2");
            run(ui, screen, 0.3);
            screen.key(gfx::terminal::KeyEscape);  // (the receiver message)
            run(ui, screen, 0.2);
            check(std::fabs(radio.settings().frequency - 642e6) < 1, "DVB-T2: opens on the channel that worked last time (642 MHz)",
                  std::to_string(radio.settings().frequency) + " Hz");
            ui.app().trigger("decoder.off");
            run(ui, screen, 0.3);
        }

        // ---- TV made simple: ISDB-T remembers the channel that locked; a
        // silent channel says so and never scans by itself (only n does).
        {
            check(std::fabs(std::atof(store.get("tv_channel_isdbt", "").c_str()) - (473e6 + 1e6 / 7)) < 2,
                  "ISDB-T: the channel that locked is remembered (channel 14)", store.get("tv_channel_isdbt", "(none)"));
            radio.tune(509e6 + 1e6 / 7);  // channel 20: nothing on the demo band
            ui.app().trigger("decoder.ISDBT");
            run(ui, screen, 6);
            check(screen.contains("No ISDB-T signal on TV 20"), "ISDB-T: a silent channel: \"No ISDB-T signal on TV 20\"", screen.text());
            check(screen.contains("n scans every channel"), "ISDB-T: a silent channel: the screen says n scans", screen.text());
            run(ui, screen, 4);
            check(std::fabs(radio.settings().frequency - (509e6 + 1e6 / 7)) < 1e3,
                  "ISDB-T: after 10 s of nothing it stays on the channel (no scan unless n is pressed)",
                  std::to_string(radio.settings().frequency) + " Hz");
            screen.key('n');  // the user's scan
            run(ui, screen, 0.5);
            check(screen.contains("Scanning the TV channels"), "ISDB-T: n starts the scan", screen.text());
            screen.key('n');  // stops it
            run(ui, screen, 0.3);
            ui.app().trigger("decoder.off");
            run(ui, screen, 0.3);
        }

        // ---- SpeedX: the demo's conversation on 14.110 MHz, its datagrams in the panel
        {
            radio.tune(14110000);
            ui.app().trigger("decoder.SPEEDX");
            bool heard = false;
            for (int i = 0; i < 50 && !heard; ++i) {
                run(ui, screen, 1);
                heard = screen.contains("N0TUI>N1TUI") && screen.contains("Hello from the TUIRadio demo over SpeedX");
            }
            check(heard, "SpeedX: the demo conversation decoded, its datagram in the decoder panel", heard ? std::string() : screen.text());
            check(screen.contains("N0TUI-9>APRS") || !heard, "SpeedX: the APRS frame inside it read as AX.25");
            ui.app().trigger("decoder.off");
            run(ui, screen, 0.3);
        }
    }
    radio.stop();
    std::printf("\n%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
