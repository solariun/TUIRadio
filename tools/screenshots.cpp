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
//      main.png          the whole screen, FM with RDS, at 160 x 50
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

std::string g_dir;
int g_saved = 0, g_failed = 0;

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
    gfx::ui::TestScreen screen(app, 160, 46);
    panel.update(*rx.view(), app.theme());
    screen.advance(1.0 / 30);
    panel.update(*rx.view(), app.theme());
    screen.advance(1.0 / 30);
    gfx::ui::ScreenshotOptions big;
    big.cellWidth = 12;
    big.cellHeight = 24;
    const gfx::Image img = gfx::ui::screenshot(app.surface(), gfx::rect(0, 0, 160, 46), big);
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
        gfx::ui::TestScreen screen(ui.app(), 160, 50);
        run(ui, screen, 1.0);
        screen.key(gfx::terminal::KeyEscape);  // (the first-run welcome)
        run(ui, screen, 5.0);                  // RDS, the waterfall fills
        shot(ui, "main", 0, 0, 160, 50);
        shot(ui, "controlbar", 0, 0, 160, 7);
        shot(ui, "settings", 119, 19, 41, 29);
        // The Frequency Manager and the Band Plan (Source and Radio folded).
        screen.clickText("\xE2\x96\xBC Source");
        screen.clickText("\xE2\x96\xBC Radio");
        screen.clickText("\xE2\x96\xB6 Frequency Manager");
        screen.clickText("\xE2\x96\xB6 Band Plan");
        run(ui, screen, 0.3);
        shot(ui, "frequency-manager", 119, 19, 41, 29);
        shot(ui, "bandplan", 0, 6, 120, 13);
        screen.clickText("\xE2\x96\xBC Band Plan");
        screen.clickText("\xE2\x96\xBC Frequency Manager");
        screen.clickText("\xE2\x96\xB6 Display");
        run(ui, screen, 0.3);
        shot(ui, "display", 119, 19, 41, 29);
        screen.clickText("\xE2\x96\xBC Display");
        screen.clickText("\xE2\x96\xB6 Radio");
        screen.clickText("\xE2\x96\xB6 Source");

        screen.clickText("Device \xE2\x96\xBE");
        run(ui, screen, 0.2);
        shot(ui, "device-menu", 0, 2, 64, 9);
        screen.key(gfx::terminal::KeyEscape);
        screen.clickText("Radio \xE2\x96\xBE");
        run(ui, screen, 0.2);
        shot(ui, "radio-menu", 30, 2, 50, 17);
        screen.key(gfx::terminal::KeyEscape);

        radio.tune(7312500);
        ui.app().trigger("decoder.RTTY");
        run(ui, screen, 12);
        shot(ui, "rtty", 0, 0, 160, 50);
        // RTTY by hand (D39): the Decoder section, and S / M on the audio spectrum.
        screen.clickText("\xE2\x96\xBC Source");
        screen.clickText("\xE2\x96\xBC Radio");
        run(ui, screen, 0.3);
        shot(ui, "rtty-decoder", 119, 19, 41, 29);
        shot(ui, "rtty-audio", 0, 28, 80, 8);
        screen.clickText("\xE2\x96\xB6 Source");
        screen.clickText("\xE2\x96\xB6 Radio");

        screen.resize(80, 30);
        run(ui, screen, 1.0);
        shot(ui, "narrow", 0, 0, 80, 30);

        screen.resize(160, 50);
        ui.app().trigger("decoder.off");
        radio.tune(223.936e6);
        ui.app().trigger("decoder.DAB");
        run(ui, screen, 9);
        shot(ui, "dab", 0, 0, 160, 50);
        ui.app().trigger("decoder.off");

        radio.tune(7105000);
        ui.app().trigger("decoder.VARA");
        for (int i = 0; i < 90 && !screen.contains("beacon from"); ++i) run(ui, screen, 1);
        run(ui, screen, 14);  // a second look: more on the timeline
        shot(ui, "vara", 0, 35, 120, 13);
        ui.app().trigger("decoder.off");

        radio.tune(1090e6);
        ui.app().trigger("decoder.ADSB");
        for (int i = 0; i < 30 && !screen.contains("6 on the map"); ++i) run(ui, screen, 1);
        run(ui, screen, 20);  // trails
        shot(ui, "adsb", 0, 6, 160, 43);
        ui.app().trigger("decoder.off");
    }
    {
        // The spectrum in the ASCII trace (Display > Trace: ASCII).
        radio.tune(100.3e6);
        store.set("trace", "ascii");
        app::Ui ui(radio, o, store);
        gfx::ui::TestScreen screen(ui.app(), 160, 50);
        run(ui, screen, 1.0);
        screen.key(gfx::terminal::KeyEscape);
        run(ui, screen, 2.0);
        shot(ui, "trace-ascii", 0, 6, 120, 13);
    }
    radio.stop();
    gnssShot();
    std::printf("%d pictures, %d failed\n", g_saved, g_failed);
    return g_failed ? 1 : 0;
}
