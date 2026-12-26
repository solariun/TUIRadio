// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   tests/test_worldview.cpp
//  Layer:  Tests (application: WorldView, SkyGlobe following a map, Ui)
//
//  What this file checks
//  ---------------------
//    - WorldView offscreen: the button changes the form; the place and the
//      width are kept there and back; the globe comes down to a near view,
//      turns when far and stands still when near; markers, their names,
//      trails and rings on the ground, hidden behind the earth; a click on a
//      marker; wheel and drag; the numbers a decoder may give (NaN, poles,
//      the date line); the time of a frame with many aircraft;
//    - the program on the demo band: the three screens with a world map, the
//      key, the button, each screen's form saved and read again.
//
//  Contributing
//  ------------
//  Synthetic places only.  Needs the application (without main.o).
// ============================================================================
#include <graphicx/actions.h>
#include <graphicx/testing.h>

#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <thread>
#include <unistd.h>

#include "app/Options.h"
#include "app/Radio.h"
#include "app/Source.h"
#include "app/Store.h"
#include "app/Ui.h"
#include "app/WorldMap.h"
#include "app/WorldView.h"
#include "audio/AudioOutput.h"

namespace {

using gfx::ui::MapView;

int checks = 0, failures = 0;

void check(bool ok, const std::string& what, const std::string& detail = std::string()) {
    ++checks;
    if (!ok) ++failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", what.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

std::string str(const char* format, ...) {
    char b[200];
    va_list a;
    va_start(a, format);
    std::vsnprintf(b, sizeof b, format, a);
    va_end(a);
    return b;
}

double seconds() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

const double kNoon = 1782043200;  // 2026-06-21 12:00 UTC
const int kColumns = 100, kRows = 40;
const double kNaN = std::numeric_limits<double>::quiet_NaN();

std::vector<MapView::Line> coast() {
    std::vector<app::MapLine> from;
    std::string error;
    app::loadWorldMap(from, error);
    std::vector<MapView::Line> out(from.size());
    for (size_t i = 0; i < from.size(); ++i) {
        out[i].style = from[i].style == app::MapLine::Border ? MapView::LineStyle::Border : MapView::LineStyle::Coast;
        for (size_t k = 0; k < from[i].lat.size(); ++k) out[i].points.push_back(MapView::Point(from[i].lat[k], from[i].lon[k]));
    }
    return out;
}

int differing(const gfx::Image& a, const gfx::Image& b) {
    int n = 0;
    for (int y = 0; y < a.height() && a.width() == b.width() && a.height() == b.height(); ++y)
        for (int x = 0; x < a.width(); ++x) {
            const gfx::Rgb p = a.get(x, y), q = b.get(x, y);
            n += p.r != q.r || p.g != q.g || p.b != q.b;
        }
    return n;
}

void testView() {
    const std::vector<MapView::Line> lines = coast();
    gfx::ui::App app(gfx::theme("amber"));
    app::WorldView w;
    app.setLayout(w.layout());
    app.onUnhandled = [&](const gfx::ui::Event& e) { w.handle(e); };
    gfx::ui::TestScreen screen(app, kColumns, kRows);
    w.map.setLines(lines).setHome(52, 5).setRings(-1);
    w.map.markers.push_back(MapView::Marker(52.8, 6.5, "TEST1"));
    w.map.markers[0].heading = 90;
    w.map.markers[0].detail = "FL100";
    w.map.markers.push_back(MapView::Marker(-52, -175, "FARSIDE"));
    w.show(52, 5, 400);
    double t = kNoon;
    const auto frames = [&](double seconds) {
        for (double end = t + seconds; t < end; t += 0.1) {
            w.update(t, app.theme());
            screen.frame();
        }
    };
    frames(0.2);
    check(!w.onGlobe() && w.globe.view.image.empty() && screen.contains("[ Globe ]") && screen.contains("TEST1"), "flat first; no globe is made until asked for");

    int forms = 0;
    bool form = false;
    w.onForm = [&](bool globe) {
        ++forms;
        form = globe;
    };
    screen.clickText("[ Globe ]");
    w.update(t, app.theme());
    const double far = w.globe.spanKm();
    screen.frame();
    check(w.onGlobe() && forms == 1 && form && screen.contains("[ Flat ]"), "the button gives the globe and says so");
    frames(3);
    check(far > 10000 && std::fabs(w.globe.spanKm() - 400) < 1, "it comes down from the whole earth to the map's width", str("%.0f to %.0f km", far, w.globe.spanKm()));
    check(std::fabs(w.globe.centerLat() - 52) < 1e-9 && std::fabs(w.globe.centerLon(t) - 5) < 1e-9, "over the same place, and stands still there");
    check(screen.contains("TEST1") && screen.contains("FL100") && screen.contains(" km") && !screen.contains("FARSIDE"),
          "a marker with its name and details, the rings' distances; not what is behind the earth", screen.text());

    // The same place on both forms: a cell's distance to the middle agrees near it.
    double gx = 0, gy = 0;
    const bool seen = w.globe.cellOf(52.8, 6.5, gx, gy);
    const double kmNorth = (kRows / 2.0 - gy) * w.globe.spanKm() / kRows, kmEast = (gx - kColumns / 2.0) * w.globe.spanKm() / (2.0 * kRows);
    check(seen && std::fabs(kmNorth - 89) < 8 && std::fabs(kmEast - 101) < 8, "it stands where it should: 101 km east, 89 km north", str("%.0f, %.0f km", kmEast, kmNorth));

    int picked = -1;
    w.map.onSelect = [&](int i) {
        picked = i;
        w.map.selected = i;
    };
    screen.click(static_cast<int>(gx), static_cast<int>(gy));
    check(picked == 0, "a click on a marker selects it");
    picked = -1;
    screen.clickText("TEST1");
    check(picked == 0, "a click on its name too");
    picked = -1;
    screen.click(3, kRows - 3);
    check(picked == -1, "a click beside it does not");

    const double before = w.globe.spanKm();
    screen.wheel(50, 20, false);
    const double wider = w.globe.spanKm(), lon = w.globe.centerLon(t);
    screen.drag(50, 20, 40, 20);
    check(wider > before && w.globe.centerLon(t) > lon + 0.5, "wheel and drag");
    screen.clickText("[ Flat ]");
    check(!w.onGlobe() && std::fabs(w.map.spanKm() - wider) < 1 && w.map.centerLon() > lon + 0.5, "back to flat: the place and width looked at are kept");

    // Widths the globe does not have come back unchanged.
    const double widths[] = {2, 20000};
    for (int i = 0; i < 2; ++i) {
        w.show(10, 20, widths[i]);
        w.setGlobe(true);
        frames(3);
        w.setGlobe(false);
        check(std::fabs(w.map.spanKm() - widths[i]) < 1e-6, "a width the globe cannot show is the map's again", str("%.0f km", w.map.spanKm()));
    }

    w.show(20, 0, 20000);
    w.setGlobe(true);
    frames(3);
    const double turning = w.globe.centerLon(t);
    frames(5);
    check(std::fabs(turning - w.globe.centerLon(t) - 15) < 1, "far away it turns", str("%.1f degrees in 5 s", turning - w.globe.centerLon(t)));
    w.setGlobe(false);
    check(w.map.centerLat() == 20 && w.map.centerLon() == 0 && w.map.spanKm() == 20000, "it only turned: the flat map is as it was");
    w.setGlobe(true);

    // Trails and the near view's lines are drawn; a trail hidden behind the earth is not.
    w.map.setRings(0);
    w.map.setHome(kNaN, kNaN);
    w.map.markers.clear();
    w.globe.setSpin(0);
    w.show(0, 0, 5000);
    frames(3);
    const gfx::Image bare = w.globe.view.image;
    w.map.markers.push_back(MapView::Marker(0, 170, "BACK"));
    w.map.markers[0].trail.push_back(MapView::Point(5, 160));
    w.globe.update(t - 0.1);
    const gfx::Image again = w.globe.view.image;
    w.map.markers[0] = MapView::Marker(0, 10, "FRONT");
    w.map.markers[0].trail.push_back(MapView::Point(0, -10));
    w.globe.update(t - 0.1);
    const int trail = differing(again, w.globe.view.image);
    w.map.markers.clear();
    w.globe.update(t - 0.1);
    check(!bare.empty() && differing(again, w.globe.view.image) == 0 && trail > 60, "a trail in front is drawn, one behind the earth is not", str("%d dots", trail));

    // What a decoder or a file may give.
    const double odd[][2] = {{kNaN, 0}, {0, kNaN}, {90, 0}, {-90, 180}, {0, 180}, {0, -180}, {1e300, 1e300}, {std::numeric_limits<double>::infinity(), 5}};
    for (size_t i = 0; i < sizeof odd / sizeof odd[0]; ++i) {
        MapView::Marker m(odd[i][0], odd[i][1], "ODD");
        m.heading = i % 2 ? 1e300 : 45;
        m.highlight = i % 3 == 0;
        for (size_t k = 0; k < sizeof odd / sizeof odd[0]; ++k) m.trail.push_back(MapView::Point(odd[k][0], odd[k][1]));
        w.map.markers.push_back(m);
        w.map.setHome(odd[i][0], odd[i][1]).setRings(i % 2 ? -1 : 1e-6);
        w.map.selected = static_cast<int>(i) * 7 - 3;
        w.show(odd[i][0], odd[i][1], odd[i][0]);
        frames(0.5);
    }
    check(std::isfinite(w.globe.spanKm()) && std::isfinite(w.globe.centerLat() + w.globe.centerLon(t)), "impossible places, headings, rings and selections: drawn or left out");
    const int sizes[][2] = {{1, 1}, {2, 60}, {7, 3}, {300, 100}, {kColumns, kRows}};
    for (int i = 0; i < 5; ++i) {
        screen.resize(sizes[i][0], sizes[i][1]);
        frames(0.3);
    }
    check(true, "sizes from 1 x 1 to 300 x 100");

    // Many aircraft with long trails, near and far.
    w.map.markers.clear();
    w.map.selected = -1;
    w.map.setHome(50, 8).setRings(-1);
    const int kAircraft = 300, kTrail = 400;
    for (int i = 0; i < kAircraft; ++i) {
        MapView::Marker m(48 + i % 20 * 0.2, 5 + i / 20 * 0.4, "AC" + std::to_string(i));
        m.heading = i;
        for (int k = 0; k < kTrail; ++k) m.trail.push_back(MapView::Point(m.lat + k * 0.002, m.lon - k * 0.003));
        w.map.markers.push_back(m);
    }
    const double spans[] = {400, 20000};
    for (int s = 0; s < 2; ++s) {
        w.show(50, 8, spans[s]);
        frames(2.5);
        const int kFrames = 20;
        const double begin = seconds();
        for (int i = 0; i < kFrames; ++i) w.update(t, app.theme());
        const double ms = (seconds() - begin) * 1e3 / kFrames;
        check(ms < 25, "a frame with 300 aircraft and 120 000 trail points", str("%.0f km: %.1f ms", spans[s], ms));
    }
}

// -------------------------------------------------------------- the program --

void run(app::Ui& ui, gfx::ui::TestScreen& screen, double seconds) {
    const int kPerSecond = 30;
    for (int i = 0; i < seconds * kPerSecond; ++i) {
        ui.tick();
        screen.advance(1.0 / kPerSecond);
        std::this_thread::sleep_for(std::chrono::milliseconds(1000 / kPerSecond));
    }
}

void testProgram() {
    char config[] = "/tmp/tuiradio-world-XXXXXX";
    if (!mkdtemp(config)) return check(false, "a folder for the settings");
    setenv("TUIRADIO_CONFIG", config, 1);
    const char* args[] = {"tuiradio", "--demo", "--no-audio", "-f", "100.3"};
    for (int pass = 0; pass < 2; ++pass) {
        app::Options o;
        std::string error = app::parse(5, const_cast<char**>(args), o);
        o.findDevices = false;
        app::Store store;
        store.load(error);
        if (pass == 0) {
            store.set("dec_adsb_lat", "52.31");
            store.set("dec_adsb_lon", "4.76");
        }
        app::Radio radio(app::makeDemoSource(o.sampleRate, o.radio.frequency), audio::AudioOutput::createNull());
        if (!radio.start(o.radio, error)) return check(false, "the demo band", error);
        app::Ui ui(radio, o, store);
        gfx::ui::TestScreen screen(ui.app(), 200, 60);
        run(ui, screen, 0.5);
        screen.key(gfx::terminal::KeyEscape);
        screen.key('o');
        run(ui, screen, 0.2);
        check(!screen.contains("[ Flat ]") && !screen.contains("[ Globe ]"), "no map on the screen: o does nothing");
        const struct {
            const char *decoder, *key;
            double hz;
        } kScreens[] = {{"ADSB", "adsb_globe", 1090e6}, {"FT8", "ftx_globe", 14.074e6}, {"GNSS", "gnss_globe", 1575.42e6}};
        for (int i = 0; i < 3; ++i) {
            const std::string name = kScreens[i].decoder;
            radio.tune(kScreens[i].hz);
            ui.app().trigger("decoder." + name);
            run(ui, screen, name == "ADSB" && pass == 0 ? 8 : 1);
            if (pass) {
                check(screen.contains(i == 1 ? "[ Globe ]" : "[ Flat ]"), name + ": the form of last time");
                continue;
            }
            const bool flat = screen.contains("[ Globe ]");
            screen.key('o');
            run(ui, screen, 2.5);
            const bool globe = screen.contains("[ Flat ]") && store.get(kScreens[i].key) == "1";
            check(flat && globe, name + ": flat at first, o gives the globe", screen.text());
            if (i == 0) check(screen.contains("KLM") && screen.contains(" km"), "ADS-B: aircraft and rings on the globe", screen.text());
            if (i == 0) {
                ui.app().trigger("observatory");
                run(ui, screen, 0.5);
                screen.key('o');
                run(ui, screen, 0.2);
                ui.app().trigger("observatory");
                run(ui, screen, 1);
                check(store.get("adsb_globe") == "1", "the Observatory over it: o does not change the map below");
            }
            if (i == 1) {
                screen.clickText("[ Flat ]");
                run(ui, screen, 0.3);
                check(screen.contains("[ Globe ]") && store.get(kScreens[i].key) == "0" && store.get("adsb_globe") == "1", "FT8: the button too; each screen keeps its own");
                screen.key('m');
                run(ui, screen, 0.3);
                screen.key('o');
                run(ui, screen, 0.3);
                check(screen.contains("[ Flat ]") && screen.contains("[m - mini]"), "FT8: the big map as a globe");
                screen.key('m');
                screen.key('o');
                run(ui, screen, 0.3);
            }
        }
        ui.app().trigger("decoder.off");
        run(ui, screen, 0.2);
        check(store.save(error), "settings written", error);
    }
}

}  // namespace

int main() {
    testView();
    testProgram();
    std::printf("\n%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
