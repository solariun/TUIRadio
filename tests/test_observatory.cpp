// ============================================================================
//  TUIRadio - a software-defined radio receiver in the terminal.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_observatory.cpp
//  Layer:  Tests
//
//  The Observatory (spec 6r): the band table, the tour's decisions, what the
//  SignalBook keeps, and the screen drawn offscreen at three sizes, in an
//  invented world (ObservatoryDemo.h).  With a file name: the wide screen's
//  picture is written there (PNG).
// ============================================================================
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <thread>

#include <unistd.h>

#include <graphicx/actions.h>
#include <graphicx/export.h>
#include <graphicx/png.h>
#include <graphicx/testing.h>

#include "ObservatoryDemo.h"
#include "app/Emergency.h"
#include "app/ObservatoryPanel.h"
#include "app/Options.h"
#include "app/Radio.h"
#include "app/Source.h"
#include "app/Store.h"
#include "app/Ui.h"
#include "app/WorldMap.h"
#include "audio/AudioOutput.h"

namespace {

int g_failed = 0;
void check(bool ok, const std::string& what) {
    std::printf("%s %s\n", ok ? "PASS" : "FAIL", what.c_str());
    g_failed += !ok;
}

const double kStart = 1.8e9, kTick = 0.05, kRate = 16e6;

struct Tour {
    Tour() : now(kStart), serial(0), decoding(false), kind(dec::Kind::Lte), hz(0), orders(0), taken(0) {}
    demo::World world;
    app::obs::Observatory o;
    app::SignalBook book;
    double now;
    unsigned serial;
    bool decoding;
    dec::Kind kind;
    double hz;
    int orders;
    double taken;
    std::map<std::string, std::set<long long> > dials;   // of each band's decoder

    void run(double seconds) {
        for (const double end = now + seconds; now < end; now += kTick) {
            if (!decoding) o.spectrum(now, world.spectrum(hz, kRate, 512), hz, kRate, ++serial);
            const app::obs::Order order = o.step(now, kRate);
            if (order.change) {
                ++orders;
                decoding = order.decode;
                kind = order.kind;
                hz = order.hz;
                taken = now;
                if (decoding) dials[o.bands()[static_cast<std::size_t>(order.band)].band.name].insert(static_cast<long long>(hz));
            }
            if (decoding && now - taken > 1) {
                book.take(world.views(kind, hz, now), now, hz, o);
                taken = now;
            }
        }
    }
};

void testTable() {
    using namespace app;
    const std::vector<obs::Band>& all = obs::allBands();
    std::string bad;
    std::set<std::string> names;
    for (std::size_t i = 0; i < all.size(); ++i) {
        const obs::Band& b = all[i];
        dec::Kind k;
        if (!(b.low < b.high) || !b.regions || !b.what[0] || !(b.rasterKhz > 0)) bad += std::string(" ") + b.name;
        if ((b.pick == obs::Pick::None) != !b.decoder[0]) bad += std::string(" ") + b.name + "(decoder)";
        if (b.decoder[0] && !dec::parseKind(b.decoder, k)) bad += std::string(" ") + b.name + ":" + b.decoder;
        if (b.pick == obs::Pick::Fixed && !(b.fixed >= b.low && b.fixed <= b.high)) bad += std::string(" ") + b.name + "(fixed)";
        if (!names.insert(b.name).second) bad += std::string(" twice:") + b.name;
    }
    check(bad.empty(), "bands: ranges, decoders and fixed carriers make sense" + bad);
    const std::size_t r1 = obs::bandsOf(emergency::kRegion1).size(), r2 = obs::bandsOf(emergency::kRegion2).size(), r3 = obs::bandsOf(emergency::kRegion3).size();
    check(r1 > 20 && r2 > 20 && r3 > 20 && obs::bandsOf(0).size() == all.size(), "bands: every region has its own list; 0 = all");
}

// A narrow channel's middle from a spectrum whose bins are wider than the
// raster's half: found through the whole path.
void testCarriers() {
    const double kSpan = 16e6, kLow = 390e6, kHigh = 395e6, kMid = (kLow + kHigh) / 2;
    int right = 0, tried = 0;
    const std::size_t sizes[] = {2048, 8192};
    for (std::size_t z = 0; z < 2; ++z)
        for (double hz = 390.5e6; hz < 394.5e6; hz += 112.5e3) {
            app::obs::Observatory o;
            o.setRegion(app::emergency::kRegion1);
            for (std::size_t i = 0; i < o.bands().size(); ++i)
                if (std::string(o.bands()[i].band.name) == "Emergency services TETRA") o.hold(static_cast<int>(i));
            const std::size_t bins = sizes[z];
            std::vector<float> db(bins);
            for (std::size_t k = 0; k < bins; ++k) {
                // a carrier 21 kHz wide: the share of the bin it covers
                const double bin = kSpan / static_cast<double>(bins), at = kMid + (static_cast<double>(k) - static_cast<double>(bins / 2)) * bin;
                const double share = std::max(0.0, std::min(at + bin / 2, hz + 10.5e3) - std::max(at - bin / 2, hz - 10.5e3)) / bin;
                db[k] = static_cast<float>(10 * std::log10(1e-9 + share * 1e-5) + 0.3 * std::sin(static_cast<double>(k) * 1.3));
            }
            app::obs::Order order;
            double now = kStart;
            for (unsigned i = 1; i < 60 && !order.decode; ++i, now += 0.1) {
                const app::obs::Order next = o.step(now, kSpan);
                if (next.change) order = next;
                o.spectrum(now, db, kMid, kSpan, i);
            }
            ++tried;
            right += order.decode && std::fabs(order.hz - hz) < 1;
        }
    check(right == tried, "carriers: tuned to the channel, " + std::to_string(right) + " of " + std::to_string(tried));
}

// The rate a tour asked for comes a moment later: no order before there is a
// rate, and the sweep is planned again when it moves.
void testRateMoves() {
    app::obs::Observatory o;
    o.setRegion(app::emergency::kRegion1);
    for (std::size_t i = 0; i < o.bands().size(); ++i)
        if (std::string(o.bands()[i].band.name) == "5G 700") o.hold(static_cast<int>(i));
    check(!o.step(kStart, 0).change, "sweep: nothing asked before the receiver has a rate");
    const double kSlow = 1e6, kFast = 16e6;
    const app::obs::Order slow = o.step(kStart + 0.1, kSlow), fast = o.step(kStart + 0.2, kFast);
    check(slow.change && fast.change && fast.hz - slow.hz > kSlow, "sweep: planned again for a faster rate");
}

void testTour() {
    Tour t;
    t.o.setRegion(app::emergency::kRegion1);
    t.o.setReach(1e6, 2e9);
    std::size_t reachable = 0;
    t.run(1200);
    std::string missed;
    for (std::size_t i = 0; i < t.o.bands().size(); ++i) {
        const app::obs::BandState& b = t.o.bands()[i];
        reachable += b.reachable;
        if (b.reachable != (b.visits > 0)) missed += std::string(" ") + b.band.name;
    }
    check(missed.empty() && reachable > 15 && t.o.tours() >= 1, "tour: every band in reach visited, none beyond it" + missed);
    const app::obs::BandState* lte = 0;
    for (std::size_t i = 0; i < t.o.bands().size(); ++i)
        if (std::string(t.o.bands()[i].band.name) == "LTE 1800") lte = &t.o.bands()[i];
    check(lte && lte->average.size() == app::obs::BandState::kBins && lte->peakDb > lte->floorDb + 15 && lte->occupied > 0.3, "tour: the band's spectrum put together from several tunings");
    check(t.dials["LTE 1800"].size() >= 5, "tour: a wide band is walked, visit after visit");
    bool near = t.dials["GSM 900"].size() >= 2;
    for (std::set<long long>::const_iterator i = t.dials["GSM 900"].begin(); i != t.dials["GSM 900"].end(); ++i) near &= *i > 925000000 && *i < 960000000;
    check(near, "tour: the GSM band is walked in its decoder's steps");
    check(t.dials["Emergency services TETRA"].size() >= 2, "tour: the strongest carriers in turn");
    check(!t.book.cells.empty() && t.book.pages > 0 && !t.book.networks.empty(), "tour: cells, pages and networks kept after their decoders stopped");

    t.o.hold(0);
    const int band = t.o.current();
    t.run(200);
    check(t.o.mode() == app::obs::Mode::Hold && t.o.current() == band, "hold: stays on one band");
    t.o.setMode(app::obs::Mode::Pause);
    const int before = t.orders;
    t.run(20);
    check(t.orders == before, "pause: no orders");
    t.o.setMode(app::obs::Mode::Tour);
    t.run(1);
    check(t.orders > before, "after a pause the tour tunes again at once");

    t.o.setCrisis(true);
    t.run(1);
    bool only = true;
    for (int i = 0; i < 300; ++i) {
        t.run(1);
        only = only && app::obs::crisisGroup(t.o.bands()[static_cast<std::size_t>(t.o.current())].band.group);
    }
    check(only, "crisis: only emergency services, pagers, air, sea and mobile networks");

    app::obs::Observatory none;
    none.setReach(1, 2);
    check(!none.step(kStart, kRate).change && none.current() < 0, "a receiver that reaches no band: nothing to do");
    // A receiver without spectra, and broken ones: the tour goes on.
    app::obs::Observatory deaf;
    std::vector<float> odd(64, std::numeric_limits<float>::quiet_NaN());
    double now = kStart;
    for (int i = 0; i < 4000; ++i, now += 0.1) {
        deaf.step(now, i % 3 ? 2e6 : std::numeric_limits<double>::quiet_NaN());
        deaf.spectrum(now, odd, deaf.dialHz(), 2e6, static_cast<unsigned>(i));
    }
    check(deaf.current() > 0, "no usable spectra: the tour does not stand still");
}

void testBook() {
    demo::World w;
    app::obs::Observatory o;
    app::SignalBook b;
    app::SignalViews v = w.views(dec::Kind::Pager, 169.65e6, kStart);
    b.take(v, kStart, 169.65e6, o);
    b.take(v, kStart + 1, 169.65e6, o);
    check(b.pages == 3 && b.alerts.size() == 3 && b.pagesUrgent == 2 && b.alertsTotal == 3, "book: the same view counted once; urgent pages marked");
    for (int i = 0; i < 1000; ++i) {
        dec::LteView* l = new dec::LteView(*w.views(dec::Kind::Lte, 700e6 + i * 1e5, kStart + i).lte);
        app::SignalViews x;
        x.lte.reset(l);
        b.take(x, kStart + i, 700e6, o);
        b.take(w.views(dec::Kind::Lte, 1992.5e6, kStart + i + 0.5), kStart + i, 1992.5e6, o);
        b.take(w.views(dec::Kind::Dmr, 440e6, kStart + i), kStart + i, 440e6 + i * 12500.0, o);
    }
    check(b.cells.size() <= app::SignalBook::kMaxCells && b.passages.size() <= app::SignalBook::kMaxPassages && b.alerts.size() <= app::SignalBook::kMaxAlerts &&
              b.networks.size() <= app::SignalBook::kMaxNetworks && o.events().size() <= app::obs::Observatory::kMaxEvents,
          "book: a flood stays within its limits");
    check(b.cells.front().satellite && !b.takeHeardSatellites().empty() && b.takeHeardSatellites().empty(), "book: satellites heard are handed on once");
    app::SignalBook g;
    v = w.views(dec::Kind::Gsm, 947.4e6, kStart);
    g.take(v, kStart, 947.4e6, o);
    g.take(w.views(dec::Kind::Gsm, 947.4e6, kStart + 1), kStart + 1, 947.4e6, o);
    double ppm = 0;
    bool sure = false;
    check(g.cells.size() == 3 && g.sib1s == 2 && g.cells.front().tech == "GSM" && g.cells.front().network.find("001-01") == 0 && g.cells.front().id == 51 &&
              g.takeClockError(kStart + 1, ppm, sure) && sure && std::fabs(ppm + 0.22) < 0.02,
          "book: GSM cells once each, and the clock from them");
    bool alarm = false;
    for (std::size_t i = 0; i < b.alerts.size(); ++i) alarm = alarm || (b.alerts[i].kind == "alarm" && b.alerts[i].urgent);
    check(alarm, "book: an emergency flag on a radio network is an urgent alert");
}

// The clock, from the cells: a receiver 10.8 ppm off hears them 8.6 kHz high
// at 796 MHz; it converges in one correction, and what was under way with the
// old one does not count twice.
void testClock() {
    const double kOff = 10.8, kDialHz = 796e6, kStepS = 0.5, kLateS = 2;
    demo::World w;
    app::obs::Observatory o;
    app::SignalBook b;
    double ppm = 0, left = 0, correctedAt = 0;
    int corrections = 0;
    for (int i = 0; i < 40; ++i) {
        const double now = kStart + i * kStepS;
        dec::LteView* l = new dec::LteView(*w.views(dec::Kind::Lte, kDialHz, now).lte);
        const double lateBy = now < correctedAt + kLateS ? 0 : ppm;  // (searches under way: the correction before)
        for (std::size_t k = 0; k < l->cells.size(); ++k) {
            l->cells[k].cell.haveMib = true;
            l->cells[k].cell.haveSib1 = false;
            l->cells[k].cell.offsetHz = l->cells[k].hz * (kOff + lateBy) * 1e-6;
        }
        app::SignalViews v;
        v.lte.reset(l);
        b.take(v, now, kDialHz, o);
        bool sure = true;
        if (b.takeClockError(now, left, sure) && !sure && std::fabs(left) > 0.1) {
            ppm -= left;
            correctedAt = now;
            ++corrections;
        }
    }
    check(corrections == 1 && std::fabs(ppm + kOff) < 0.01, "clock: corrected once (one cell alone: not to be kept), by " + std::to_string(ppm) + " ppm");
}

// What the interface and the receiver do to a tour.
void testLimits() {
    const double kTick = 0.1;
    app::obs::Observatory o;
    o.setRegion(app::emergency::kRegion1);
    int at = 0;
    for (std::size_t i = 0; i < o.bands().size(); ++i)
        if (std::string(o.bands()[i].band.name) == "5G 700") at = static_cast<int>(i);
    demo::World w;
    // a receiver too slow for 5G: the band is swept, its decoder never asked for again
    double now = kStart, hz = 0;
    int asked = 0;
    unsigned serial = 0;
    o.hold(at);
    for (int i = 0; i < 1200; ++i, now += kTick) {
        const app::obs::Order q = o.step(now, 2e6);
        if (q.change) hz = q.hz;
        if (q.change && q.decode) {
            ++asked;
            o.refused(now);
        }
        o.spectrum(now, w.spectrum(hz, 2e6, 512), hz, 2e6, ++serial);
    }
    check(asked == 1 && o.bands()[static_cast<std::size_t>(at)].visits > 1, "a decoder the receiver is too slow for: asked once, the band still swept");
    // the clock set back an hour in the middle of a sweep
    const unsigned before = o.bands()[static_cast<std::size_t>(at)].visits;
    now -= 3600;
    for (int i = 0; i < 900; ++i, now += kTick) {
        const app::obs::Order q = o.step(now, 2e6);
        if (q.change) hz = q.hz;
        o.spectrum(now, w.spectrum(hz, 2e6, 512), hz, 2e6, ++serial);
    }
    check(o.bands()[static_cast<std::size_t>(at)].visits > before, "the computer's clock set back: the sweep goes on");
    o.setMode(app::obs::Mode::Pause);
    o.setCrisis(true);
    check(o.mode() == app::obs::Mode::Pause && !o.step(now, 2e6).change, "crisis chosen while paused: the dial stays the user's");

    // The same calls under a network name that changes are not new ones.
    app::SignalBook b;
    app::SignalViews v = w.views(dec::Kind::Dmr, 440e6, kStart);
    for (int i = 0; i < 20 && (v.land->events.empty() || !v.land->events[0].emergency); ++i) v = w.views(dec::Kind::Dmr, 440e6, kStart);
    b.take(v, kStart, 440e6, o);
    const unsigned long long first = b.alertsTotal;
    dec::lmr::View* other = new dec::lmr::View(*v.land);
    other->network.name += " CC 2";
    v.land.reset(other);
    b.take(v, kStart + 1, 440e6, o);
    check(first > 0 && b.alertsTotal == first, "book: a changed network name does not repeat its calls");
}

// The whole program on the demo band: what the user had comes back.
void testProgram() {
    char dir[] = "/tmp/tuiradio-obs-XXXXXX";
    if (!mkdtemp(dir)) return check(false, "a folder for the settings");
    setenv("TUIRADIO_CONFIG", dir, 1);
    const char* args[] = {"tuiradio", "--demo", "--no-audio", "-f", "100.3"};
    app::Options options;
    std::string error = app::parse(5, const_cast<char**>(args), options);
    options.findDevices = false;
    app::Store store;
    store.load(error);
    app::Radio radio(app::makeDemoSource(options.sampleRate, options.radio.frequency), audio::AudioOutput::createNull());
    check(radio.start(options.radio, error), "the demo band starts");
    {
        app::Ui ui(radio, options, store);
        gfx::ui::TestScreen s(ui.app(), 240, 70);
        const auto run = [&](double seconds) {
            for (int i = 0; i < static_cast<int>(seconds * 30); ++i) {
                ui.tick();
                s.advance(1.0 / 30);
                std::this_thread::sleep_for(std::chrono::milliseconds(33));
            }
        };
        run(1);
        s.key(gfx::terminal::KeyEscape);
        run(0.5);
        const app::RadioSettings before = radio.settings();
        const double rate = radio.userSampleRate();
        const auto same = [&]() {
            const app::RadioSettings now = radio.settings();
            return now.frequency == before.frequency && now.mode == before.mode && now.muted == before.muted && now.ppm == before.ppm &&
                   now.fftSize == before.fftSize && now.bandwidth == before.bandwidth && radio.userSampleRate() == rate;
        };
        s.key('u');
        run(3);
        check(s.contains("RECEIVE ONLY") && s.contains("Mobile cells") && radio.settings().muted && radio.settings().frequency != before.frequency,
              "program: u opens the Observatory and the tour begins");
        s.key(gfx::terminal::KeyEscape);
        run(1);
        check(!s.contains("RECEIVE ONLY") && same(), "program: Esc closes it; dial, mode, filter, mute, rate and clock are back");
        s.key('u');
        run(1);
        radio.setPpm(7);  // (a calibration meanwhile)
        s.key('u');
        run(1);
        check(radio.settings().ppm == 7, "program: a clock correction the user set meanwhile stays");
        radio.setPpm(before.ppm);
        ui.app().trigger("emergency");
        run(0.5);
        ui.app().trigger("emergency.watch");
        run(2);
        check(s.contains("Pagers, calls, alarms") && radio.settings().muted, "program: the crisis watch runs in the emergency panel");
        s.key(gfx::terminal::KeyEscape);
        run(1);
        check(same(), "program: closing the emergency panel gives everything back");
    }
    radio.stop();
}

// The wave of the band looked at follows each spectrum, also on a later
// visit and while a decoder listens (it stood still between two sweeps).
void testWave() {
    Tour t;
    t.o.setRegion(0);
    t.o.setReach(1e6, 6e9);
    app::ObservatoryPanel p;
    app::SkyState sky;
    app::SignalViews live;
    gfx::ui::App app;
    app.setLayout(p.layout());
    gfx::ui::TestScreen s(app, 240, 70);
    t.run(1500);
    int sweeping = 0, listening = 0, still = 0, notRows = 0, cut = 0;
    std::vector<double> before;
    unsigned long long rows = 0;
    int band = -1;
    unsigned visits = 0;
    for (int i = 0; i < 1200; ++i) {
        t.run(kTick);
        if (t.decoding) {
            std::vector<float> db = t.world.spectrum(t.hz, kRate, 512);
            if (i % 20 == 0) db[db.size() / 2] = -5;  // (a burst)
            t.o.spectrum(t.now, db, t.hz, kRate, ++t.serial);
        }
        p.update(t.o, t.book, sky, live, true, t.now, app.theme());
        s.frame();
        const app::obs::BandState& b = t.o.bands()[static_cast<std::size_t>(t.o.current())];
        const std::vector<double>& wave = p.spectrum.series[1].y;
        if (band == t.o.current() && visits == b.visits && b.visits > 0 && rows != t.o.liveRows()) {
            ++(t.o.sweeping() ? sweeping : listening);
            still += wave == before;
            cut += *std::max_element(wave.begin(), wave.end()) > p.spectrum.yMax;
            for (std::size_t k = 0; k < b.live.size(); ++k)
                if (std::isfinite(b.live[k]) && std::fabs(wave[k] - b.live[k]) > 1e-3) {
                    ++notRows;
                    break;
                }
        }
        before = wave;
        rows = t.o.liveRows();
        band = t.o.current();
        visits = b.visits;
    }
    // A frequency stands in the same column of the wave and of the waterfall.
    const int widths[] = {240, 200, 150, 100, 80};
    for (std::size_t i = 0; i < sizeof widths / sizeof widths[0]; ++i) {
        s.resize(widths[i], 60);
        p.tabs.selected = 1;  // (narrow windows: the spectrum has a tab)
        p.update(t.o, t.book, sky, live, true, t.now, app.theme());
        s.frame();
        const gfx::Rect a = p.spectrum.plotArea(), w = p.waterfall.bounds;
        check(w.width > 0 && w.x == p.spectrum.bounds.x + a.x && w.width == a.width,
              "screen, " + std::to_string(widths[i]) + " columns: the waterfall right under the wave (" + std::to_string(p.spectrum.bounds.x + a.x) + " + " +
                  std::to_string(a.width) + ", " + std::to_string(w.x) + " + " + std::to_string(w.width) + ")");
    }
    check(sweeping > 20 && listening > 20 && still == 0 && notRows == 0 && cut == 0,
          "screen: the wave moves with every spectrum, sweeping and listening (" + std::to_string(sweeping) + ", " + std::to_string(listening) + "; still " +
              std::to_string(still) + ", not the last spectrum " + std::to_string(notRows) + ", cut at the top " + std::to_string(cut) + ")");
}

void testScreen(const char* picture) {
    Tour t;
    t.o.setRegion(0);
    t.o.setReach(1e6, 6e9);
    app::ObservatoryPanel p;
    app::SkyState sky;
    const std::vector<app::Satellite> sats = demo::World::satellites(kStart);
    std::vector<app::GlobeSatellite> on;
    const app::Observer here(40.7, -74.0, 0);
    for (std::size_t i = 0; i < sats.size(); ++i) {
        app::GlobeSatellite g;
        if (!sats[i].at(kStart + 1500, g.state)) continue;
        g.id = sats[i].elements().catalog;
        g.name = sats[i].name();
        g.constellation = sats[i].constellation();
        const app::LookAngles a = app::look(here, g.state);
        g.elevation = a.elevation;
        on.push_back(g);
        const app::OverheadRow r = {g.id, g.name, a.elevation, a.azimuth, a.rangeKm, 0, 0};
        if (a.elevation > 0) sky.overhead.push_back(r);
    }
    sky.satellites = sats.size();
    sky.haveObserver = true;
    sky.note = "invented orbits";
    p.globe.setObserver(here.latitude, here.longitude, "New York");
    p.globe.setCenter(25, -74);
    p.globe.setSatellites(on);
    std::vector<app::MapLine> map;
    std::string mapError;
    if (app::loadWorldMap(map, mapError)) {
        std::vector<gfx::ui::MapView::Line> lines(map.size());
        for (std::size_t i = 0; i < map.size(); ++i) {
            lines[i].style = map[i].style == app::MapLine::Border ? gfx::ui::MapView::LineStyle::Border
                             : map[i].style == app::MapLine::Water ? gfx::ui::MapView::LineStyle::Water : gfx::ui::MapView::LineStyle::Coast;
            for (std::size_t k = 0; k < map[i].lat.size(); ++k) lines[i].points.push_back(gfx::ui::MapView::Point(map[i].lat[k], map[i].lon[k]));
        }
        p.globe.setMapLines(lines);
    }
    gfx::ui::App app;
    app.setLayout(p.layout());
    gfx::ui::TestScreen s(app, 240, 70);
    app::SignalViews live;
    t.run(picture ? 4700 : 1500);  // (a picture: some tours, for the waterfall and the passages)
    int held = -2;
    p.onBand = [&](int band) { held = band; };
    for (int i = 0; i < 3; ++i) {
        p.update(t.o, t.book, sky, live, true, t.now + i, app.theme());
        s.frame();
    }
    check(s.contains("RECEIVE ONLY") && s.contains("Mobile cells") && s.contains("Overhead (") && s.contains("Radio networks") && s.contains("Bluetooth makers") &&
              s.contains("Pagers, calls, alarms") && s.contains("New here") && s.contains("001-01"),
          "screen, 240 x 70: every part is there");
    check(s.clickText("Business radio UHF") ? held >= 0 : true, "screen: a click on a band's name holds it");
    if (picture) {
        std::string error;
        gfx::ui::ScreenshotOptions big;
        big.cellWidth = 12;  // (as tools/screenshots.cpp)
        big.cellHeight = 24;
        check(gfx::savePng(picture, gfx::ui::screenshot(app, big), error), std::string("picture ") + picture + error);
    }
    const int sizes[][2] = {{150, 50}, {100, 30}, {60, 16}, {20, 6}};
    for (std::size_t i = 0; i < 4; ++i) {
        s.resize(sizes[i][0], sizes[i][1]);
        for (int tab = 0; tab < 8; ++tab) {
            p.tabs.selected = p.wideTabs.selected = tab;
            p.update(t.o, t.book, sky, live, tab % 2 == 0, t.now + tab, app.theme());
            s.frame();
        }
        check(i > 1 || s.contains("Bands") , "screen, " + std::to_string(sizes[i][0]) + " columns: drawn, every tab");
    }
}

}  // namespace

int main(int argc, char** argv) {
    testTable();
    testCarriers();
    testRateMoves();
    testTour();
    testBook();
    testClock();
    testLimits();
    testProgram();
    testWave();
    testScreen(argc > 1 ? argv[1] : 0);
    std::printf("%s\n", g_failed ? "FAILED" : "all passed");
    return g_failed ? 1 : 0;
}
