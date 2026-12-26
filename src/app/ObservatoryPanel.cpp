// ============================================================================
//  TUIRadio - a software-defined radio receiver in the terminal.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/ObservatoryPanel.cpp
//  Layer:  Application
//
//  See ObservatoryPanel.h.
// ============================================================================
#include "ObservatoryPanel.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <limits>

#include "../decoders/Ble.h"
#include "../decoders/LandMobile.h"
#include "../decoders/Lte.h"
#include "../decoders/Nr.h"
#include "../decoders/Pager.h"
#include "../decoders/Sdars.h"

namespace app {

using namespace gfx;
using namespace gfx::ui;

namespace {

const int kCardRows = 3;                  // name, spectrum, state
const std::size_t kCardPoints = 60;
const double kTableSeconds = 0.5;         // the tables are filled this often
const double kPassageHours = 1;           // the Starlink scatter's width
const double kPassageHz = 60e3;           // and half its height
const std::size_t kOverheadRows = 60, kCellRows = 100, kAlertLines = 300, kNetworkRows = 50, kMakerBars = 10;
const int kMaxBar = 12;
const std::size_t kMaxPointsShown = 1200;
const double kRecentSeconds = 60;         // "heard" stays bright this long
const double kFloorMargin = 6, kTopMargin = 8;
const int kPlotLabels = 7;  // columns of the wave's dB labels: the waterfall starts after them
const double kQuietDb = -200;  // below any spectrum

std::string fmt(const char* f, double a) {
    char b[160];
    std::snprintf(b, sizeof b, f, a);
    return b;
}

std::string clock(double t) {
    const std::time_t s = static_cast<std::time_t>(t);
    std::tm tm;
    char b[16] = "";
    if (gmtime_r(&s, &tm)) std::strftime(b, sizeof b, "%H:%M:%S", &tm);
    return b;
}

std::string cut(const std::string& s, std::size_t most) {
    if (s.size() <= most) return s;
    std::size_t n = most;
    while (n > 0 && (static_cast<unsigned char>(s[n]) & 0xC0) == 0x80) --n;
    return s.substr(0, n) + "\xE2\x80\xA6";
}

std::vector<double> asDoubles(const std::vector<float>& v) { return std::vector<double>(v.begin(), v.end()); }

// Bars as wide as the room allows.
void fitBars(BarChart& c) {
    const int n = static_cast<int>(c.bars.size());
    if (n && c.bounds.width > 0) c.barWidth = std::max(1, std::min(kMaxBar, (c.bounds.width - (n - 1) * c.gap) / n));
}

// Fewer points, each the highest of its share.
std::vector<double> peaks(const std::vector<float>& v, std::size_t n) {
    std::vector<double> out;
    if (v.empty()) return out;
    n = std::min(n, v.size());
    for (std::size_t i = 0; i < n; ++i) out.push_back(*std::max_element(v.begin() + static_cast<long>(i * v.size() / n), v.begin() + static_cast<long>((i + 1) * v.size() / n)));
    return out;
}

}  // namespace

void setUpAlerts(TextView& v) {
    v.title = "Pagers, calls, alarms";
    v.setMarkup(false);
    v.setMaxLines(kAlertLines);
    v.setPlaceholder("pages, radio calls and alarms, as they are heard; urgent ones in red");
}

void appendAlerts(TextView& v, const SignalBook& b, unsigned long long& shown, const Theme& t) {
    const std::size_t fresh = static_cast<std::size_t>(std::min<unsigned long long>(b.alertsTotal - std::min(shown, b.alertsTotal), b.alerts.size()));
    shown = b.alertsTotal;
    for (std::size_t i = fresh; i-- > 0;) {
        const Alert& a = b.alerts[i];
        const std::string line = clock(a.time) + " " + a.source + (a.kind.empty() ? "" : " " + a.kind) + (a.who.empty() ? "" : " " + a.who) + ": " + a.text;
        v.appendLine(dec::safeText(line), a.urgent ? t.bad : a.kind.empty() || a.kind == "radio" ? t.text : t.warn);
    }
}

std::string agoText(double now, double then) {
    const double s = std::max(0.0, now - then);
    if (!(then > 0)) return "-";
    return s < 60 ? fmt("%.0f s", s) : s < 3600 ? fmt("%.0f min", s / 60) : s < 86400 ? fmt("%.0f h", s / 3600) : fmt("%.0f d", s / 86400);
}

const char* compassPoint(double azimuth) {
    static const char* const kNames[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
    const int i = static_cast<int>(std::floor(azimuth / 45 + 0.5));
    return kNames[((i % 8) + 8) % 8];
}

Rgb groupColor(obs::Group g) {
    switch (g) {
        case obs::Group::Broadcast: return rgb(120, 170, 255);
        case obs::Group::Air: return rgb(90, 210, 230);
        case obs::Group::Sea: return rgb(60, 160, 220);
        case obs::Group::Safety: return rgb(255, 110, 100);
        case obs::Group::Pager: return rgb(255, 160, 70);
        case obs::Group::Mobile: return rgb(170, 130, 255);
        case obs::Group::Space: return rgb(255, 215, 110);
        case obs::Group::Sensors: return rgb(130, 220, 130);
        case obs::Group::Wifi: return rgb(110, 230, 180);
        case obs::Group::Amateur: return rgb(230, 130, 220);
    }
    return rgb(200, 200, 200);
}

ObservatoryPanel::ObservatoryPanel()
    : panel("Observatory"), bandsPanel("Bands"), spectrumPanel("Spectrum"), skyPanel("Sky"), passagesPanel("Direct to cell: Doppler, last hour"),
      pointsPanel("Constellation"), blePanel("Bluetooth makers"), airPanel("2.4 GHz channels"), carriersPanel("Satellite radio"), tour("Tour"),
      hold("Hold"), pause("Pause"), skip("Next"), region("Region"), crisis("Crisis"), orbits("Orbits"), close("Close"), firstCard_(0), cardsShown_(kObservatoryCards),
      shownBand_(-1), shownRows_(0), liveLow_(-100), liveHigh_(-60), shownEvents_(0), shownAlerts_(0), tablesAt_(0) {
    tour.onPress = [this]() { if (onTour) onTour(); };
    hold.onPress = [this]() { if (onBand) onBand(-1); };
    pause.onPress = [this]() { if (onPause) onPause(); };
    skip.onPress = [this]() { if (onSkip) onSkip(); };
    region.onPress = [this]() { if (onRegion) onRegion(); };
    crisis.onPress = [this]() { if (onCrisis) onCrisis(); };
    orbits.onPress = [this]() { if (onOrbits) onOrbits(); };
    close.onPress = [this]() { if (onClose) onClose(); };
    for (int i = 0; i < kObservatoryCards; ++i) {
        cardName[i].brackets = false;
        cardName[i].padded = false;
        cardName[i].onPress = [this, i]() { if (onBand) onBand(firstCard_ + i); };
    }
    spectrum.series.resize(2);
    spectrum.maxDecimation = true;
    spectrum.formatX = [](double v) { return fmt("%.4g", v); };
    spectrum.formatY = [](double v) { return fmt("%.0f", v); };
    spectrum.markerLabelsAtBottom = false;

    overhead.title = "Overhead";
    overhead.addColumn("Satellite", 0);
    overhead.addColumn("Up", 4, Align::Right);
    overhead.addColumn("To", 3);
    overhead.addColumn("km", 6, Align::Right);
    overhead.addColumn("Heard", 6, Align::Right);
    overhead.onSelect = [this](int row) {
        if (row >= 0 && row < static_cast<int>(overheadIds_.size()) && onSatellite) onSatellite(overheadIds_[static_cast<std::size_t>(row)]);
    };
    cells.title = "Mobile cells";
    cells.addColumn("Net", 7);
    cells.addColumn("MHz", 7, Align::Right);
    cells.addColumn("Cell", 4, Align::Right);
    cells.addColumn("Network", 0);
    cells.addColumn("dB", 3, Align::Right);
    cells.addColumn("Ago", 6, Align::Right);
    setUpAlerts(alerts);
    networks.title = "Radio networks";
    networks.addColumn("Network", 0);
    networks.addColumn("MHz", 8, Align::Right);
    networks.addColumn("Calls", 5, Align::Right);
    networks.addColumn("Encr.", 5, Align::Right);
    networks.addColumn("Ago", 6, Align::Right);
    Table* const tables[] = {&overhead, &cells, &networks};
    for (std::size_t i = 0; i < sizeof tables / sizeof tables[0]; ++i) tables[i]->selected = -1;

    passages.density = false;
    points.density = true;
    channels.barWidth = 1;
    channels.gap = 0;
    channels.min = 0;
    channels.max = 40;
    makers.barWidth = 3;
    carriers.barWidth = 4;
    carriers.min = 0;
    carriers.max = 20;
    events.title = "New here";
    events.setMarkup(false);
    events.setPlaceholder("what is heard for the first time is written here");
    static const char* const kTabs[] = {"Bands", "Spectrum", "Sky", "Cells", "Pagers, calls", "2.4 GHz", "Space", "Log"};
    for (std::size_t i = 0; i < sizeof kTabs / sizeof kTabs[0]; ++i) {
        tabs.tabs.push_back(kTabs[i]);
        if (i >= 2) wideTabs.tabs.push_back(kTabs[i]);
    }
}

Layout ObservatoryPanel::layout() {
    Layout cards = grid(2).gap(1);
    for (int i = 0; i < kObservatoryCards; ++i)
        cards.add(column()
                      .add(cardName[i], fixed(1))
                      .add(cardLine[i], fixed(1))
                      .add(cardState[i], fixed(1))
                      .showIf([this, i]() { return i < cardsShown_; }));
    Layout bandsArea = framed(bandsPanel, cards);
    Layout spectrumArea = framed(spectrumPanel, column().add(spectrumNote, fixed(1)).add(spectrum, flex(3)).add(row().add(spacer(), fixed(kPlotLabels)).add(waterfall, flex()), flex(2)));
    Layout skyArea = framed(skyPanel, column().add(globe.layout(), flex()).add(skyNote, fixed(1)));
    Layout passagesArea = framed(passagesPanel, column().add(passages, flex()).add(passagesNote, fixed(1)));
    Layout pointsArea = framed(pointsPanel, Layout(points));
    Layout bleArea = framed(blePanel, Layout(makers));
    Layout airArea = framed(airPanel, column().add(channels, flex()).add(blocksNote, fixed(1)));
    Layout carriersArea = framed(carriersPanel, Layout(carriers));

    Layout buttons = row().gap(1);
    Button* const all[] = {&tour, &hold, &pause, &skip, &region, &crisis, &orbits, &close};
    for (std::size_t i = 0; i < sizeof all / sizeof all[0]; ++i) buttons.add(*all[i], fit());
    Layout top = responsive()
                     .when(kObservatoryWideColumns, row().add(header, flex()).add(spacer(), fixed(1)).add(buttons, fit()))
                     .otherwise(column().add(header, fixed(1)).add(buttons, fixed(1)));
    Layout second = row().add(counters, flex()).add(spacer(), fixed(1)).add(progress, fixed(30));

    // Every part, as tab pages from `first` on.
    auto pages = [&](bool bands) {
        Layout s = stack();
        if (bands) s.add(bandsArea).add(spectrumArea);
        s.add(row().add(skyArea, flex(3)).add(overhead, flex(2)))
            .add(cells)
            .add(column().add(alerts, flex(3)).add(networks, flex(2)))
            .add(row().add(bleArea, flex()).add(airArea, flex()))
            .add(row().add(passagesArea, flex()).add(carriersArea, flex()).add(pointsArea, flex()))
            .add(events);
        Tabs* const t = bands ? &tabs : &wideTabs;
        const int last = static_cast<int>(t->tabs.size()) - 1;
        return column().add(*t, fixed(1)).add(s.page([t, last]() { return std::max(0, std::min(last, t->selected)); }), flex());
    };
    Layout full = column()
                      .add(row()
                               .add(bandsArea, percent(26))
                               .add(spectrumArea, flex(5))
                               .add(skyArea, flex(4)),
                           flex(3))
                      .add(row().add(cells, flex(4)).add(alerts, flex(4)).add(networks, flex(3)).add(overhead, flex(3)), flex(2))
                      .add(row()
                               .add(passagesArea, flex(3))
                               .add(pointsArea, flex(2))
                               .add(bleArea, flex(3))
                               .add(airArea, flex(3))
                               .add(carriersArea, flex(2))
                               .add(events, flex(4)),
                           flex(2));
    Layout wide = column()
                      .add(row().add(bandsArea, percent(36)).add(spectrumArea, flex()), flex())
                      .add(pages(false), flex());
    return framed(panel, column()
                             .add(top, fit())
                             .add(second, fixed(1))
                             .add(responsive().when(kObservatoryFullColumns, full).when(kObservatoryWideColumns, wide).otherwise(pages(true)), flex()));
}

void ObservatoryPanel::update(const obs::Observatory& o, const SignalBook& b, const SkyState& sky, const SignalViews& live, bool running,
                              double now, const Theme& t) {
    const obs::Mode mode = o.mode();
    const bool on = running && mode != obs::Mode::Pause;
    std::string h = std::string("RECEIVE ONLY  ") + clock(now) + " UTC  ";
    if (!on) h += "paused";
    else if (o.current() >= 0) {
        const obs::Band& band = o.bands()[static_cast<std::size_t>(o.current())].band;
        h += std::string(o.sweeping() ? "looking at " : "listening to ") + band.name + fmt(", %.3f MHz", o.dialHz() / 1e6) +
             (o.sweeping() || !band.decoder[0] ? "" : std::string(" (") + band.decoder + ")");
    }
    header.setText(h).setColor(on ? t.good : t.warn).setAttrs(Bold);
    tour.active = on && mode == obs::Mode::Tour;
    hold.active = on && mode == obs::Mode::Hold;
    pause.active = !on;
    crisis.active = o.crisis();
    progress.setValue(on ? o.progress(now) : 0);
    std::size_t lte = 0, nr = 0, space = 0;
    for (std::size_t i = 0; i < b.cells.size(); ++i) (b.cells[i].satellite ? space : b.cells[i].tech == "5G" ? nr : lte)++;
    counters.setText(fmt("tours %.0f", static_cast<double>(o.tours())) + fmt("  LTE %.0f", static_cast<double>(lte)) + fmt("  5G %.0f", static_cast<double>(nr)) +
                     fmt("  from space %.0f", static_cast<double>(space)) + fmt("  identities %.0f", static_cast<double>(b.sib1s)) +
                     fmt("  pages %.0f", static_cast<double>(b.pages)) + (b.pagesUrgent ? fmt(" (%.0f urgent)", static_cast<double>(b.pagesUrgent)) : "") +
                     fmt("  networks %.0f", static_cast<double>(b.networks.size())) + fmt("  Bluetooth %.0f", static_cast<double>(b.blePackets)) +
                     fmt("  overhead %.0f", static_cast<double>(sky.overhead.size())));
    updateCards(o, on, now, t);
    updateSpectrum(o, t);
    if (std::fabs(now - tablesAt_) >= kTableSeconds) {
        tablesAt_ = now;
        updateTables(b, sky, now, t);
        updateCharts(o, b, live, now, t);
    }
    updateEvents(o, t);
    globe.update(now);
}

void ObservatoryPanel::updateCards(const obs::Observatory& o, bool running, double now, const Theme& t) {
    const std::vector<obs::BandState>& bands = o.bands();
    // As many as fit (the frame's size as of the last draw), the page that
    // holds the band being visited.
    const int rows = std::max(1, (bandsPanel.bounds.height - 2 + 1) / (kCardRows + 1));
    cardsShown_ = std::max(1, std::min(kObservatoryCards, bandsPanel.bounds.height > 0 ? rows * 2 : kObservatoryCards));
    if (o.current() >= 0) firstCard_ = o.current() / cardsShown_ * cardsShown_;
    if (firstCard_ >= static_cast<int>(bands.size())) firstCard_ = 0;
    const int last = std::min(static_cast<int>(bands.size()), firstCard_ + cardsShown_);
    bandsPanel.title = fmt("Bands %.0f", firstCard_ + 1) + fmt("-%.0f", last) + fmt(" of %.0f", static_cast<double>(bands.size()));
    for (int i = 0; i < kObservatoryCards; ++i) {
        const std::size_t at = static_cast<std::size_t>(firstCard_ + i);
        const bool used = i < cardsShown_ && at < bands.size();
        cardName[i].visible = cardLine[i].visible = cardState[i].visible = used;
        if (!used) continue;
        const obs::BandState& s = bands[at];
        const bool here = running && static_cast<int>(at) == o.current();
        const Rgb colour = groupColor(s.band.group);
        cardName[i].setLabel((here ? (static_cast<long long>(now * 2) % 2 ? "\xE2\x96\xB6 " : "\xE2\x96\xB7 ") : "") + std::string(s.band.name));
        cardName[i].active = here;
        cardLine[i].values = peaks(s.average, static_cast<std::size_t>(std::max(8, cardLine[i].bounds.width > 0 ? cardLine[i].bounds.width : static_cast<int>(kCardPoints))));
        cardLine[i].useColor = true;
        cardLine[i].color = here ? colour : lerp(t.background, colour, 0.6);
        cardLine[i].min = s.floorDb - 2;
        cardLine[i].max = std::max(s.peakDb, s.floorDb + 20);
        std::string state;
        Rgb c = t.dim;
        if (!s.reachable) state = "beyond this receiver";
        else if (here && o.sweeping()) state = "looking...", c = t.accent;
        else if (here) state = fmt("listening on %.3f", o.dialHz() / 1e6), c = t.accent;
        else if (s.heard) {
            state = fmt("heard %.0f, ", static_cast<double>(s.heard)) + agoText(now, s.lastHeard) + " ago";
            c = now - s.lastHeard < kRecentSeconds ? t.good : lerp(t.background, t.good, 0.7);
        } else if (s.visits) {
            state = fmt("%.0f%% used", 100 * s.occupied) + fmt(", peak +%.0f dB", s.peakDb - s.floorDb);
            c = t.text;
        } else state = s.band.what;
        cardState[i].setText(state).setColor(c);
    }
}

void ObservatoryPanel::updateSpectrum(const obs::Observatory& o, const Theme& t) {
    int at = o.current();
    if (at < 0 || at >= static_cast<int>(o.bands().size())) {
        spectrumNote.setText("no band yet");
        return;
    }
    const obs::BandState& s = o.bands()[static_cast<std::size_t>(at)];
    const Rgb colour = groupColor(s.band.group);
    spectrumPanel.title = std::string(s.band.name) + fmt("  %.6g", s.band.low) + fmt("-%.6g MHz", s.band.high);
    spectrumNote.setText(std::string(s.band.what) +
                         (s.visits ? fmt("  |  floor %.0f dB", s.floorDb) + fmt(", strongest %.3f MHz", s.peakHz / 1e6) + fmt(" (+%.0f dB)", s.peakDb - s.floorDb) +
                                         fmt(", visit %.0f", s.visits)
                                   : "  |  first visit"));
    // The bins as last received; those not seen yet: the last sweep's average,
    // or on a first visit the lowest seen.
    std::vector<float> row = s.live.empty() ? s.average : s.live;
    float lowest = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i < row.size(); ++i)
        if (std::isfinite(row[i])) lowest = std::min(lowest, row[i]);
    if (!std::isfinite(lowest)) lowest = static_cast<float>(liveLow_);  // (a receiver's impossible samples)
    for (std::size_t i = 0; i < row.size(); ++i)
        if (!std::isfinite(row[i])) row[i] = s.visits ? s.average[i] : lowest;
    spectrum.setXRange(s.band.low, s.band.high);
    spectrum.series[0] = Plot::Series(asDoubles(s.highest), lerp(t.background, colour, 0.45), false);
    spectrum.series[1] = Plot::Series(asDoubles(row), colour, true);  // live, as the waterfall is
    if (s.visits) {
        spectrum.series.resize(3);
        spectrum.series[2] = Plot::Series(std::vector<double>(2, s.floorDb), t.dim, false);
    } else spectrum.series.resize(2);
    spectrum.markers.clear();
    if (!o.sweeping()) spectrum.markers.push_back(Plot::Marker(o.dialHz() / 1e6, t.accent, s.band.decoder));
    // The waterfall runs while the band is looked at; coming to another band
    // brings its earlier visits first.
    if (shownBand_ != at || shownName_ != s.band.name) {
        shownBand_ = at;
        shownName_ = s.band.name;
        waterfall.clear();
        liveHigh_ = kQuietDb;
        for (std::size_t i = s.history.size(); i-- > 0;) waterfall.addRow(s.history[i]);
    }
    if (shownRows_ != o.liveRows() && !s.live.empty()) {
        shownRows_ = o.liveRows();
        waterfall.addRow(row);
        if (!s.visits) liveLow_ = lowest;
        liveHigh_ = std::max(liveHigh_, static_cast<double>(*std::max_element(row.begin(), row.end())));
    }
    const double low = s.visits ? s.floorDb : liveLow_, high = s.visits ? s.peakDb : liveHigh_;
    // (a burst stands far over the average: the axis holds the highest seen in this look)
    spectrum.setYRange(low - kFloorMargin, std::max(std::max(high, liveHigh_), low + 20) + kTopMargin);
    waterfall.low = low - 2;
    waterfall.high = std::max(high, low + 25);
}

void ObservatoryPanel::updateTables(const SignalBook& b, const SkyState& sky, double now, const Theme& t) {
    overhead.rows.clear();
    overheadIds_.clear();
    for (std::size_t i = 0; i < sky.overhead.size() && i < kOverheadRows; ++i) {
        const OverheadRow& r = sky.overhead[i];
        overhead.rows.push_back({dec::safeText(r.name), fmt("%.0f\xC2\xB0", r.elevation), compassPoint(r.azimuth), fmt("%.0f", r.rangeKm), r.heard > 0 ? agoText(now, r.heard) : "-"});
        overheadIds_.push_back(r.id);
    }
    overhead.title = fmt("Overhead (%.0f)", static_cast<double>(sky.overhead.size()));
    skyNote.setText(sky.satellites ? fmt("%.0f satellites, ", static_cast<double>(sky.satellites)) + sky.note + (sky.haveObserver ? "" : "; set your locator to see who is overhead")
                                   : sky.note)
        .setColor(sky.satellites ? t.dim : t.warn);
    cells.rows.clear();
    for (std::size_t i = 0; i < b.cells.size() && i < kCellRows; ++i) {
        const CellRow& c = b.cells[i];
        static const char* const kState[] = {"", "heard", "frame read", "read"};
        const std::string who = !c.network.empty() ? c.network + (c.place.empty() ? "" : ", " + c.place) : kState[std::max(0, std::min(3, c.decoded))];
        cells.rows.push_back({c.satellite ? "space" : c.tech, fmt("%.1f", c.hz / 1e6), std::to_string(c.id), dec::safeText(who), fmt("%.0f", c.snrDb), agoText(now, c.last)});
    }
    cells.title = fmt("Mobile cells (%.0f)", static_cast<double>(b.cells.size()));
    appendAlerts(alerts, b, shownAlerts_, t);
    networks.rows.clear();
    for (std::size_t i = 0; i < b.networks.size() && i < kNetworkRows; ++i) {
        const NetworkRow& n = b.networks[i];
        networks.rows.push_back({dec::safeText(n.name) + (n.alarms ? " ALARM" : ""), fmt("%.4f", n.hz / 1e6), std::to_string(n.calls), std::to_string(n.encrypted), agoText(now, n.last)});
    }
}

void ObservatoryPanel::updateCharts(const obs::Observatory& o, const SignalBook& b, const SignalViews& live, double now, const Theme& t) {
    // Doppler against time: now at the right, higher frequency up.
    passages.points.clear();
    passages.range = 1;
    for (std::size_t i = 0; i < b.passages.size(); ++i) {
        const double x = 1 - 2 * (now - b.passages[i].time) / (kPassageHours * 3600);
        if (x < -1) break;
        const Scatter::Point p = {x, std::max(-1.0, std::min(1.0, b.passages[i].dopplerHz / kPassageHz))};
        passages.points.push_back(p);
    }
    passagesNote.setText(b.passages.empty() ? "nothing yet (not sent everywhere)"
                                            : fmt("last %+.1f kHz", b.passages.front().dopplerHz / 1e3) + fmt(", %.0f dB, ", b.passages.front().snrDb) + agoText(now, b.passages.front().time) + " ago")
        .setColor(t.dim);
    points.points.clear();
    std::vector<std::complex<float> > iq = b.points;
    if (iq.size() > kMaxPointsShown) iq.resize(kMaxPointsShown);
    for (std::size_t i = 0; i < iq.size(); ++i) {
        const Scatter::Point p = {iq[i].real(), iq[i].imag()};
        points.points.push_back(p);
    }
    pointsPanel.title = b.pointsOf.empty() ? "Constellation" : dec::safeText(b.pointsOf);
    makers.bars.clear();
    std::vector<std::pair<unsigned long long, std::string> > most;
    for (std::map<std::string, unsigned long long>::const_iterator i = b.makers.begin(); i != b.makers.end(); ++i) most.push_back(std::make_pair(i->second, i->first));
    std::sort(most.rbegin(), most.rend());
    for (std::size_t i = 0; i < most.size() && i < kMakerBars; ++i)
        makers.bars.push_back(BarChart::Bar(cut(dec::safeText(most[i].second), kMaxBar), static_cast<double>(most[i].first), groupColor(obs::Group::Wifi)));
    fitBars(makers);
    blePanel.title = fmt("Bluetooth makers  %.0f packets", static_cast<double>(b.blePackets)) + (live.ble ? fmt(", %.0f/s", b.bleRate) + fmt(", %.0f devices", b.bleDevices) : "") +
                     (b.drones.empty() ? "" : fmt(", %.0f DRONE", static_cast<double>(b.drones.size())));
    channels.bars.clear();
    for (std::size_t i = 0; i < o.bands().size(); ++i) {
        if (o.bands()[i].band.group != obs::Group::Wifi || !(o.bands()[i].band.low < 2500)) continue;
        const std::vector<obs::Occupancy> list = obs::channels24(o.bands()[i]);
        std::string best;  // of 1, 6 and 11, which do not overlap
        double quiet = 1e9;
        for (std::size_t k = 0; k < list.size(); ++k) {
            const bool wifi = list[k].label.compare(0, 5, "Wi-Fi") == 0, ble = list[k].label.compare(0, 3, "BLE") == 0;
            channels.bars.push_back(BarChart::Bar(std::string(), list[k].db, wifi ? groupColor(obs::Group::Wifi) : ble ? groupColor(obs::Group::Broadcast) : groupColor(obs::Group::Pager)));
            const std::string number = wifi ? list[k].label.substr(6) : std::string();
            if ((number == "1" || number == "6" || number == "11") && list[k].db < quiet) {
                quiet = list[k].db;
                best = number;
            }
        }
        blocksNote.setText((best.empty() ? "" : "Quietest " + best + "  ") + "Wi-Fi 1-13, Zigbee, BLE").setColor(t.dim);
    }
    carriers.bars.clear();
    for (std::size_t i = 0; i < b.carriers.size(); ++i)
        carriers.bars.push_back(BarChart::Bar(cut(b.carriers[i].name, kMaxBar), b.carriers[i].found ? std::max(0.5, b.carriers[i].merDb) : 0, b.carriers[i].found ? groupColor(obs::Group::Space) : t.dim));
    fitBars(carriers);
    carriersPanel.title = b.carriers.empty() ? "Satellite radio" : "SiriusXM, MER dB";
}

void ObservatoryPanel::updateEvents(const obs::Observatory& o, const Theme& t) {
    const std::size_t fresh = static_cast<std::size_t>(std::min<unsigned long long>(o.eventsTotal() - std::min(shownEvents_, o.eventsTotal()), o.events().size()));
    for (std::size_t i = fresh; i-- > 0;) {
        const obs::Event& e = o.events()[i];
        events.appendLine(clock(e.time) + " " + dec::safeText(e.text), e.urgent ? t.bad : lerp(t.text, groupColor(e.group), 0.6));
    }
    shownEvents_ = o.eventsTotal();
}

}  // namespace app
