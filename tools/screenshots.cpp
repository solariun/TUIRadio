// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tools/screenshots.cpp
//  Layer:  Developer tool (not part of the receiver)
//
//  What this file does
//  -------------------
//  Makes the README's pictures: runs the real interface offscreen on the
//  demo band (no hardware, no terminal) through Graphicx's TestScreen,
//  and saves what it draws as PNG files (Graphicx's screenshot()):
//
//      main.png          the whole screen, FM with RDS, at 240 x 70 (kShotCols x kShotRows)
//      controlbar.png    the header, toolbar and control bar
//      settings.png      the Settings panel (Source and Radio sections)
//      frequency-manager.png  its Frequency Manager and Band Plan sections
//      bandplan.png      the spectrum with the band plan strip and bookmarks (Shaded trace)
//      trace-ascii.png   the same in the ASCII trace
//      display.png       the Display section (theme, colours, trace, trace color)
//      rtty-decoder.png  the Decoder section while RTTY decodes
//      rtty-audio.png    S / M on the audio spectrum
//      device-menu.png   the Device menu open
//      radio-menu.png    the Radio menu open
//      rtty.png          the RTTY decoder printing text
//      dab.png           the DAB decoder's station list
//      vara.png          the VARA HF decoder panel (timeline, text, tones, spectrogram)
//      adsb.png          the ADS-B flight map, aircraft table and events
//      emergency.png     the emergency panel on its first channel
//      gnss.png          the GNSS screen after a simulated cold start (the
//                        demo has no GPS sky: gnss::SkySimulator, São Paulo)
//      narrow.png        an 80 x 30 window (the bar on two rows)
//
//    make screenshots          (writes docs/img/*.png)
//    bin/screenshots DIR       (anywhere)
//    bin/screenshots DIR gnss  (only gnss.png)
//
//  How it fits in
//  --------------
//  The same setup as tests/test_ui_layout.cpp: Options, Store (in a
//  temporary directory), Radio on the demo source, Ui, TestScreen.  The
//  pictures change only when the interface does, so they are kept in git.
// ============================================================================
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
#include <unistd.h>

#include <graphicx/actions.h>
#include <graphicx/export.h>
#include <graphicx/png.h>
#include <algorithm>
#include <graphicx/testing.h>

#include "app/GnssPanel.h"
#include "app/Options.h"
#include "app/Radio.h"
#include "app/Source.h"
#include "app/Store.h"
#include "app/Ui.h"
#include "audio/AudioOutput.h"
#include "gnss/Receiver.h"
#include "gnss/SkySimulator.h"

namespace {

// The virtual terminal the pictures are taken on (narrow.png keeps its own,
// small, size on purpose).
const int kShotCols = 240, kShotRows = 70;
const int kNarrowCols = 80, kNarrowRows = 30;

// Crops are found on the screen (a panel by its title, a menu under its
// label), so they follow the size and the layout.
const std::uint32_t kBoxTopLeft = 0x256D, kBoxTopRight = 0x256E, kBoxBottomLeft = 0x2570;
const std::uint32_t kBoxSide = 0x2502, kBoxTee = 0x251C, kRule = 0x2500, kWaterfallCell = 0x2580;
const int kMenuSearch = 3;      // a menu opens within this many columns of its label
const int kMenuLeftMargin = 12; // columns of the menu bar left of a menu's label, in its picture
const int kAudioRows = 8;       // the audio spectrum under the tones waterfall (S / M markers)
const int kScaleColumn = 7;     // the spectrum's first column past its dB labels

std::string g_dir;
int g_saved = 0, g_failed = 0;

struct Area {
    int x, y, w, h;
};

// The box that holds `title` (on its top border or inside it).
bool boxAround(const gfx::ui::TestScreen& s, const std::string& title, Area& a) {
    int x, y;
    if (!s.find(title, x, y)) return false;
    while (x > 0 && s.at(x, y).ch != kBoxTopLeft && s.at(x, y).ch != kBoxSide && s.at(x, y).ch != kBoxTee) --x;
    while (y > 0 && s.at(x, y).ch != kBoxTopLeft) --y;
    if (s.at(x, y).ch != kBoxTopLeft) return false;
    int r = x, b = y;
    while (r + 1 < s.columns() && s.at(r, y).ch != kBoxTopRight) ++r;
    while (b + 1 < s.rows() && s.at(x, b).ch != kBoxBottomLeft) ++b;
    a.x = x;
    a.y = y;
    a.w = r - x + 1;
    a.h = b - y + 1;
    return true;
}

// An open menu: from its label's row to the bottom of the box under it, with
// some of the menu bar on its left.
bool menuArea(const gfx::ui::TestScreen& s, const std::string& label, Area& a) {
    int lx, ly;
    if (!s.find(label, lx, ly)) return false;
    for (int x = std::max(0, lx - kMenuSearch); x <= lx + kMenuSearch && x < s.columns(); ++x) {
        if (s.at(x, ly + 1).ch != kBoxTopLeft) continue;
        int r = x, b = ly + 1;
        while (r + 1 < s.columns() && s.at(r, ly + 1).ch != kBoxTopRight) ++r;
        while (b + 1 < s.rows() && s.at(x, b).ch != kBoxBottomLeft) ++b;
        a.x = std::max(0, x - kMenuLeftMargin);
        a.y = ly;
        a.w = std::min(s.columns(), r + 2) - a.x;
        a.h = b - ly + 1;
        return true;
    }
    return false;
}

// The row of the control bar (Freq:): the header and toolbar end there.
int controlRow(const gfx::ui::TestScreen& s) {
    int x, y;
    return s.find("Freq:", x, y) ? y : 0;
}

// The spectrum: under the control bar, left of the side bar, down to the waterfall.
Area spectrumArea(const gfx::ui::TestScreen& s) {
    Area side;
    const int top = controlRow(s) + 1;
    int bottom = top;
    while (bottom < s.rows() && s.at(kScaleColumn, bottom).ch != kWaterfallCell) ++bottom;
    const int w = boxAround(s, "Bands", side) ? side.x : s.columns();
    Area a = {0, top, w, bottom - top};
    return a;
}

// The audio spectrum: the rows above the rule that ends the tones panel.
Area audioArea(const gfx::ui::TestScreen& s) {
    int x, y;
    Area a = {0, 0, s.columns() / 2, kAudioRows};
    if (!s.find("Tones  0", x, y)) return a;  // (the panel's scale, not the toolbar's Tones)
    int rule = y + 1;
    while (rule < s.rows() && s.at(0, rule).ch != kRule) ++rule;
    a.y = std::max(0, rule - kAudioRows);
    return a;
}

void run(app::Ui& ui, gfx::ui::TestScreen& screen, double seconds) {
    const int frames = static_cast<int>(seconds * 30);
    for (int i = 0; i < frames; ++i) {
        ui.tick();
        screen.advance(1.0 / 30);
        std::this_thread::sleep_for(std::chrono::milliseconds(33));
    }
}

// Saves the cells (x, y, w, h) of the last frame as DIR/name.png.
void shot(app::Ui& ui, const std::string& name, int x, int y, int w, int h) {
    if (w <= 0 || h <= 0) {
        std::printf("FAILED %s: nothing to crop\n", name.c_str());
        ++g_failed;
        return;
    }
    gfx::ui::ScreenshotOptions big;
    big.cellWidth = 12;   // (a 5x7 font at 2 x 3: sharp on a README)
    big.cellHeight = 24;
    const gfx::Image img = gfx::ui::screenshot(ui.app().surface(), gfx::rect(x, y, w, h), big);
    std::string error;
    const std::string path = g_dir + "/" + name + ".png";
    if (gfx::savePng(path, img, error)) {
        std::printf("saved %s (%dx%d)\n", path.c_str(), img.width(), img.height());
        ++g_saved;
    } else {
        std::printf("FAILED %s: %s\n", path.c_str(), error.c_str());
        ++g_failed;
    }
}

void shot(app::Ui& ui, const std::string& name, const Area& a) { shot(ui, name, a.x, a.y, a.w, a.h); }

// A panel by its title (a title not shown: a failed picture, not a wrong one).
void panelShot(app::Ui& ui, const gfx::ui::TestScreen& s, const std::string& name, const std::string& title) {
    Area a = {0, 0, 0, 0};
    boxAround(s, title, a);
    shot(ui, name, a);
}

void menuShot(app::Ui& ui, const gfx::ui::TestScreen& s, const std::string& name, const std::string& label) {
    Area a = {0, 0, 0, 0};
    menuArea(s, label, a);
    shot(ui, name, a);
}

// The GNSS screen: the panel alone, fed by the receiver on a simulated sky
// (8 satellites, 45 dB-Hz, São Paulo) after a cold start.
void gnssShot() {
    using namespace gnss;
    const double kDeg = kGpsPi / 180, kSeconds = 45;
    const int kWeek = 2345, kBlock = 20480;
    SimConfig c;
    c.receiver.lat = -23.55052 * kDeg;
    c.receiver.lon = -46.63331 * kDeg;
    c.receiver.height = 762;
    c.week = kWeek;
    c.tow = 309510 - 3;
    c.ppm = 1.5;
    c.iono = SkySimulator::typicalIono();
    c.utc.valid = true;
    c.utc.leap = c.utc.leapFuture = 18;
    c.utc.wnt = c.utc.wnlsf = kWeek % 256;
    c.utc.dn = 1;
    std::vector<Ephemeris> all = SkySimulator::constellation(kWeek, 309600);
    c.almanacSource = all;
    c.satellites = SkySimulator::visible(all, c, 8, 45);
    // two weaker ones, so the bars differ
    if (c.satellites.size() > 7) {
        c.satellites[6].cn0 = 38;
        c.satellites[7].cn0 = 41;
    }
    SkySimulator sky(c);
    ReceiverOptions opt;
    opt.threaded = false;
    Receiver rx(opt);
    std::vector<std::complex<float> > buf(kBlock);
    for (long long done = 0; done < static_cast<long long>(kSeconds * opt.sampleRate); done += kBlock) {
        sky.generate(&buf[0], buf.size());
        rx.process(&buf[0], buf.size());
    }
    gfx::ui::App app(gfx::theme("amber"));
    app::GnssPanel panel;
    app.setLayout(panel.layout());
    gfx::ui::TestScreen screen(app, kShotCols, kShotRows);
    panel.update(*rx.view(), app.theme());
    screen.advance(1.0 / 30);
    panel.update(*rx.view(), app.theme());
    screen.advance(1.0 / 30);
    gfx::ui::ScreenshotOptions big;
    big.cellWidth = 12;
    big.cellHeight = 24;
    const gfx::Image img = gfx::ui::screenshot(app.surface(), gfx::rect(0, 0, kShotCols, kShotRows), big);
    std::string error;
    const std::string path = g_dir + "/gnss.png";
    if (gfx::savePng(path, img, error)) {
        std::printf("saved %s (%dx%d)\n", path.c_str(), img.width(), img.height());
        ++g_saved;
    } else {
        std::printf("FAILED %s: %s\n", path.c_str(), error.c_str());
        ++g_failed;
    }
}

}  // namespace

int main(int argc, char** argv) {
    g_dir = argc > 1 ? argv[1] : "docs/img";
    if (argc > 2 && std::string(argv[2]) == "gnss") {  // (bin/screenshots DIR gnss: that picture only)
        gnssShot();
        return g_failed ? 1 : 0;
    }
    char config[] = "/tmp/tuiradio-shots-XXXXXX";
    if (!mkdtemp(config)) return 1;
    setenv("TUIRADIO_CONFIG", config, 1);

    const char* args[] = {"tuiradio", "--demo", "--no-audio", "-f", "100.3"};
    app::Options o;
    std::string err = app::parse(5, const_cast<char**>(args), o);
    o.findDevices = false;  // (no receiver plugged in here shows: its serial is not for a README)
    app::Store store;
    store.load(err);
    store.set("dec_adsb_lat", "52.31");  // (the ADS-B picture: the receiver at Schiphol, its range rings)
    store.set("dec_adsb_lon", "4.76");
    {
        // Bookmarks for the Frequency Manager's picture (and on the spectrum).
        app::Memory a = {"Classic", 99.4e6, dsp::Mode::WFM, 0, "General"};
        app::Memory b = {"Radio Brasil", 6140050, dsp::Mode::AM, 0, "General"};
        store.addMemory(a);
        store.addMemory(b);
    }
    app::Radio radio(app::makeDemoSource(o.sampleRate, o.radio.frequency), audio::AudioOutput::createNull());
    if (!radio.start(o.radio, err)) {
        std::printf("radio: %s\n", err.c_str());
        return 1;
    }
    {
        app::Ui ui(radio, o, store);
        gfx::ui::TestScreen screen(ui.app(), kShotCols, kShotRows);
        run(ui, screen, 1.0);
        screen.key(gfx::terminal::KeyEscape);  // (the first-run welcome)
        run(ui, screen, 5.0);                  // RDS, the waterfall fills
        shot(ui, "main", 0, 0, kShotCols, kShotRows);
        shot(ui, "controlbar", 0, 0, kShotCols, controlRow(screen) + 1);
        panelShot(ui, screen, "settings", "Settings");
        // The Frequency Manager and the Band Plan (Source and Radio folded).
        screen.clickText("\xE2\x96\xBC Source");
        screen.clickText("\xE2\x96\xBC Radio");
        screen.clickText("\xE2\x96\xB6 Frequency Manager");
        screen.clickText("\xE2\x96\xB6 Band Plan");
        run(ui, screen, 0.3);
        panelShot(ui, screen, "frequency-manager", "Settings");
        shot(ui, "bandplan", spectrumArea(screen));
        screen.clickText("\xE2\x96\xBC Band Plan");
        screen.clickText("\xE2\x96\xBC Frequency Manager");
        screen.clickText("\xE2\x96\xB6 Display");
        run(ui, screen, 0.3);
        panelShot(ui, screen, "display", "Settings");
        screen.clickText("\xE2\x96\xBC Display");
        screen.clickText("\xE2\x96\xB6 Radio");
        screen.clickText("\xE2\x96\xB6 Source");

        screen.clickText("Device \xE2\x96\xBE");
        run(ui, screen, 0.2);
        menuShot(ui, screen, "device-menu", "Device \xE2\x96\xBE");
        screen.key(gfx::terminal::KeyEscape);
        screen.clickText("Radio \xE2\x96\xBE");
        run(ui, screen, 0.2);
        menuShot(ui, screen, "radio-menu", "Radio \xE2\x96\xBE");
        screen.key(gfx::terminal::KeyEscape);

        radio.tune(7312500);
        ui.app().trigger("decoder.RTTY");
        run(ui, screen, 12);
        shot(ui, "rtty", 0, 0, kShotCols, kShotRows);
        // RTTY by hand (D39): the Decoder section, and S / M on the audio spectrum.
        screen.clickText("\xE2\x96\xBC Source");
        screen.clickText("\xE2\x96\xBC Radio");
        run(ui, screen, 0.3);
        panelShot(ui, screen, "rtty-decoder", "Settings");
        shot(ui, "rtty-audio", audioArea(screen));
        screen.clickText("\xE2\x96\xB6 Source");
        screen.clickText("\xE2\x96\xB6 Radio");

        screen.resize(kNarrowCols, kNarrowRows);
        run(ui, screen, 1.0);
        shot(ui, "narrow", 0, 0, kNarrowCols, kNarrowRows);

        screen.resize(kShotCols, kShotRows);
        ui.app().trigger("decoder.off");
        radio.tune(223.936e6);
        ui.app().trigger("decoder.DAB");
        run(ui, screen, 9);
        shot(ui, "dab", 0, 0, kShotCols, kShotRows);
        ui.app().trigger("decoder.off");

        radio.tune(7105000);
        ui.app().trigger("decoder.VARA");
        for (int i = 0; i < 90 && !screen.contains("beacon from"); ++i) run(ui, screen, 1);
        run(ui, screen, 14);  // a second look: more on the timeline
        panelShot(ui, screen, "vara", "VARA HF");
        ui.app().trigger("decoder.off");

        radio.tune(1090e6);
        ui.app().trigger("decoder.ADSB");
        for (int i = 0; i < 30 && !screen.contains("6 on the map"); ++i) run(ui, screen, 1);
        run(ui, screen, 20);  // trails
        shot(ui, "adsb", 0, controlRow(screen) + 1, kShotCols, kShotRows - 2 - controlRow(screen));
        ui.app().trigger("decoder.off");

        ui.app().trigger("emergency");  // (its log and recording go to the temporary folder)
        run(ui, screen, 0.5);
        screen.key('1');
        run(ui, screen, 0.5);
        screen.key('A');  // AUTO finds the demo's PSK125 station, as in test_emergency
        for (int i = 0; i < 45 && !screen.contains(" FORM "); ++i) run(ui, screen, 1);
        run(ui, screen, 1);
        shot(ui, "emergency", 0, 0, kShotCols, kShotRows);
        ui.app().trigger("emergency");
        ui.app().trigger("decoder.off");
    }
    {
        // The spectrum in the ASCII trace (Display > Trace: ASCII).
        radio.tune(100.3e6);
        store.set("trace", "ascii");
        app::Ui ui(radio, o, store);
        gfx::ui::TestScreen screen(ui.app(), kShotCols, kShotRows);
        run(ui, screen, 1.0);
        screen.key(gfx::terminal::KeyEscape);
        run(ui, screen, 2.0);
        shot(ui, "trace-ascii", spectrumArea(screen));
    }
    radio.stop();
    gnssShot();
    std::printf("%d pictures, %d failed\n", g_saved, g_failed);
    return g_failed ? 1 : 0;
}
