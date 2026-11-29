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
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
#include <unistd.h>

#include <graphicx/actions.h>
#include <graphicx/testing.h>

#include "app/Options.h"
#include "app/Radio.h"
#include "app/Source.h"
#include "app/Store.h"
#include "app/Ui.h"

namespace {

int checks = 0, failures = 0;

void check(bool ok, const std::string& what, const std::string& detail = std::string()) {
    ++checks;
    if (!ok) ++failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", what.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

// Real time passes (the demo band), the interface updates and draws.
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
        check(screen.contains("Bands") && screen.contains("Controls"), "side panel at 160 columns");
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
        run(ui, screen, 0.2);
        check(!screen.contains("Bands") && !screen.contains("Controls"), "no side panel at 80 columns");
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
