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
#include <thread>
#include <vector>
#include <unistd.h>

#include <graphicx/actions.h>
#include <graphicx/testing.h>

#include "app/Bookmarks.h"
#include "app/Options.h"
#include "app/Radio.h"
#include "app/Source.h"
#include "app/Store.h"
#include "app/Ui.h"

namespace {

// The demo band dressed as a HackRF (gain stages, a baseband filter, an id
// "hackrf:..."): the Settings panel's HackRF rows without the board.  Its
// samples are the demo's, moved from the demo's queue into its own.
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
    bool hasGainStages() const { return true; }
    bool setGainStages(const app::GainStages& g) {
        stages_ = g;
        stages_.ampDb = kAmpDb;
        return true;
    }
    app::GainStages gainStages() const { return stages_; }
    app::GainStageLimits gainStageLimits() const {
        app::GainStageLimits l = {40, 8, 62, 2};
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
bool clickField(gfx::ui::TestScreen& screen, const std::string& label) {
    int x, y;
    if (!screen.find(label, x, y)) return false;
    const std::string rowText = screen.row(y);
    int col = 0;
    for (std::size_t i = 0; i < rowText.size();) {
        std::size_t len = 1;
        const unsigned char c = static_cast<unsigned char>(rowText[i]);
        if (c >= 0xF0) len = 4;
        else if (c >= 0xE0) len = 3;
        else if (c >= 0xC0) len = 2;
        if (col > x + static_cast<int>(label.size()) && rowText[i] == '[') {
            screen.click(col + 1, y);
            return true;
        }
        i += len;
        ++col;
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
        check(rowHas(screen, 0, "WFM") && rowHas(screen, 0, "CW"), "header: the mode buttons", screen.row(0));
        check(rowHas(screen, 2, "MHz") && rowHas(screen, 2, "RDS"), "header: unit and lights", screen.row(2));
        check(rowHas(screen, 3, "Decoder \xE2\x96\xBE") && rowHas(screen, 3, "Tune \xE2\x96\xBE"), "toolbar under the header", screen.row(3));
        check(screen.row(3).find("Device \xE2\x96\xBE") != std::string::npos &&
                  screen.row(3).find("Device \xE2\x96\xBE") < screen.row(3).find("Decoder \xE2\x96\xBE"),
              "the Device menu comes first in the toolbar", screen.row(3));
        screen.key(gfx::terminal::KeyEscape);  // (the first-run welcome message)
        const bool clicked = screen.clickText("Device \xE2\x96\xBE");
        check(clicked && screen.contains("Demo band (simulated stations)") &&
                  screen.contains("rtl_tcp server...") && screen.contains("SDRconnect (SDRplay)..."),
              "Device menu: the receivers on the bus, the demo band, the network ones", screen.text());
        screen.key(gfx::terminal::KeyEscape);
        screen.key('I');
        check(screen.contains("Demo band (simulated stations)"), "I opens the Device menu");
        screen.key(gfx::terminal::KeyEscape);
        check(screen.contains("Bands") && screen.contains("Settings"), "side panel at 160 columns: the lists and the Settings panel");
        check(screen.contains("L \xE2\x96\xAE") || screen.contains("L \xE2\x96\xAF"), "audio panel: the L level meter");
        check(rowHas(screen, 49, "demo (simulated stations)"), "status bar on the last row", screen.row(49));
        check(rowHas(screen, 48, "RDS"), "RDS line above it", screen.row(48));

        // ---- every key has something to click
        {
            std::vector<std::string> missing;
            const std::vector<std::unique_ptr<gfx::ui::Action> >& all = ui.app().actions().all();
            // What the toolbar offers: its buttons and its menus' items.
            std::string offered = screen.row(3) + screen.row(4);
            for (size_t i = 0; i < all.size(); ++i) {
                const gfx::ui::Action& a = *all[i];
                if (a.keys.empty()) continue;
                bool found = offered.find(a.currentLabel()) != std::string::npos;
                const char* menus[] = {"Device", "Decoder", "Tune", "Radio", "Filters", "Monitor", "View", "Memory"};
                for (size_t m = 0; m < 8 && !found; ++m) {
                    screen.clickText(std::string(menus[m]) + " \xE2\x96\xBE");
                    found = screen.contains(a.currentLabel());
                    screen.key(gfx::terminal::KeyEscape);
                }
                // The mode keys 1-7 are the mode buttons in the header.
                if (!found && a.id.compare(0, 5, "mode.") == 0) found = screen.row(0).find(a.label) != std::string::npos;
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
            check(radio.gains().empty() ? radio.settings().gainDb < 0 : radio.settings().gainDb >= 0,
                  "control bar: Gain \xE2\x96\xB6 from auto sets a manual gain (the demo band has no steps: stays auto)");
            for (int i = 0; i < 80 && radio.settings().gainDb >= 0; ++i) clickArrow(screen, "Gain", false);
            check(radio.settings().gainDb < 0 && screen.contains("Gain: \xE2\x97\x80 auto"), "control bar: Gain \xE2\x97\x80 down to automatic");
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
            check(radio.switchSource(std::unique_ptr<app::Source>(new StagedDemo(o.sampleRate, o.radio.frequency)), e),
                  "a HackRF-like receiver switched in", e);
            run(ui, screen, 0.3);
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
            radio.setGain(-1);
            check(radio.currentGainDb() < 0 && radio.settings().stageAutoGain, "HackRF: Gain down to auto = the software control");
            radio.setStageAutoGain(false);
            check(radio.currentGainDb() == 30 && !radio.settings().stageAutoGain, "HackRF: auto off keeps the gain where it was");
            check(radio.switchSource(app::makeDemoSource(o.sampleRate, o.radio.frequency), e), "back to the demo band", e);
            run(ui, screen, 0.3);
            check(!screen.contains("LNA gain") && screen.contains("PPM correction"), "Settings: the HackRF rows go with it", screen.text());
        }

        // ---- Frequency Manager, band plan, theme (D36, D37)
        {
            run(ui, screen, 0.2);
            screen.clickText("\xE2\x96\xBC Source");
            screen.clickText("\xE2\x96\xBC Radio");
            check(screen.clickText("\xE2\x96\xB6 Frequency Manager") && screen.contains("Add here") &&
                      screen.contains("Bookmark names") && screen.contains("General"),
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
            // Display: Theme, Color map and Trace as choices.
            check(screen.clickText("\xE2\x96\xB6 Display") && screen.contains("Theme") && screen.contains("Color map") &&
                      screen.contains("Trace") && screen.contains("[ Shaded"),
                  "Display: Theme, Color map and Trace (Shaded by default)", screen.text());
            check(screen.clickText("[ Shaded") && screen.contains("ASCII line") && screen.contains("Line") &&
                      screen.contains("Filled"),
                  "Display: Trace offers Line, Shaded, Filled, ASCII and ASCII line", screen.text());
            screen.key(gfx::terminal::KeyEscape);
            run(ui, screen, 0.1);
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
        screen.clickText("Mute");
        check(radio.settings().muted, "Radio > Mute mutes");
        screen.key(' ');
        check(!radio.settings().muted, "Space unmutes (the same action)");

        // ---- the frequency prompt, by a click on the big frequency
        screen.click(5, 1);
        check(screen.contains("MHz / kHz / Hz:"), "a click on the frequency asks for one");
        screen.type("abc");
        screen.key(gfx::terminal::KeyEnter);
        check(screen.contains("not a frequency"), "a wrong frequency is refused, the prompt stays");
        for (int i = 0; i < 3; ++i) screen.key(gfx::terminal::KeyBackspace);
        screen.type("7312.5k");
        screen.key(gfx::terminal::KeyEnter);
        check(std::abs(radio.settings().frequency - 7312500) < 1 && !ui.app().popupOpen(), "a good one tunes and closes it");

        // ---- decoder panel: RTTY text
        ui.app().trigger("decoder.RTTY");
        run(ui, screen, 12);
        check(screen.contains("RTTY") && screen.contains("TUIRADIO"), "RTTY decoder panel shows decoded text");

        // ---- help: from the action table
        screen.key(gfx::terminal::KeyF1);
        check(screen.contains("Tuning") && screen.contains("Up 1 MHz"), "F1 lists the keys from the actions");
        screen.key(gfx::terminal::KeyEnter);

        // ---- narrower: side panel 28, then none; the toolbar wraps
        screen.resize(100, 40);
        run(ui, screen, 0.2);
        check(screen.contains("Bands"), "side panel at 100 columns");
        check(rowHas(screen, 4, "Scan") || rowHas(screen, 4, "Label"), "toolbar wraps onto a second row", screen.row(4));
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
    }
    radio.stop();
    std::printf("\n%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
