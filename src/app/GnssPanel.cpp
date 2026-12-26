// ============================================================================
//  TUIRadio - a terminal software-defined radio in C++11
//  (https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/GnssPanel.cpp
//  Layer:  Application (the GNSS screen, D65)
//
//  What this file does
//  -------------------
//  GnssPanel (GnssPanel.h): the widgets, their layout, and their values
//  from a gnss::View.
//
//  How it fits in
//  --------------
//  Ui calls update() when Radio has a new view (a few times a second).
//
//  Contributing
//  ------------
//  Colours by state: used = good, tracking with data = accent, tracking
//  without = text, pulling in / searching = warn, predicted = dim.
// ============================================================================
#include "GnssPanel.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>

#include "gnss/Gnss.h"

using namespace gfx;
using namespace gfx::ui;

namespace app {

namespace {

const double kRadToDeg = 180.0 / gnss::kGpsPi;
const double kMinCn0Bar = 20, kMaxCn0Bar = 55;   // dB-Hz: the bars' scale
const double kCn0Reference = 35;                 // dB-Hz: the line on the bars (about where tracking ends)
const double kMpsToKmh = 3.6;
const int kPromptPoints = 250;
const double kMapSpanKm = 2.0, kWorldSpanKm = 20000;
const int kHeatmapRows = 24;

std::string fmt(const char* f, double a) {
    char b[96];
    std::snprintf(b, sizeof b, f, a);
    return b;
}

std::string latLon(double deg, char pos, char neg) {
    double a = std::fabs(deg);
    int d = static_cast<int>(a);
    double m = (a - d) * 60;
    char b[48];
    std::snprintf(b, sizeof b, "%d\xC2\xB0%07.4f' %c  (%.6f)", d, m, deg >= 0 ? pos : neg, deg);
    return b;
}

std::string utc(double unix) {
    if (!(unix > 0)) return "-";
    std::time_t whole = static_cast<std::time_t>(std::floor(unix));
    std::tm t;
    gmtime_r(&whole, &t);
    char b[48];
    std::snprintf(b, sizeof b, "%04d-%02d-%02d %02d:%02d:%04.1f", t.tm_year + 1900, t.tm_mon + 1, t.tm_mday, t.tm_hour, t.tm_min,
                  t.tm_sec + (unix - std::floor(unix)));
    return b;
}

bool tracking(const gnss::SatView& s) {
    return s.inChannel && s.state != gnss::SatState::Search && s.state != gnss::SatState::PullIn && s.state != gnss::SatState::Predicted;
}

}  // namespace

std::vector<std::string> gnssTableRow(const gnss::SatView& s) {
    std::vector<std::string> r;
    r.push_back(fmt("%3.0f", s.prn));
    r.push_back(gnss::satStateName(s.state));
    r.push_back(s.inChannel && s.cn0 > 0 ? fmt("%.0f", s.cn0) : "-");
    r.push_back(s.positionKnown ? fmt("%.0f", s.elevation * kRadToDeg) : "-");
    r.push_back(s.positionKnown ? fmt("%.0f", std::fmod(s.azimuth * kRadToDeg + 360, 360)) : "-");
    r.push_back(s.inChannel ? fmt("%+.0f", s.doppler) : "-");
    r.push_back(s.inChannel ? fmt("%.1f", s.codePhase) : "-");
    r.push_back(tracking(s) ? fmt("%.2f", s.lockMetric) : "-");
    r.push_back(s.used ? fmt("%+.1f", s.residual) : "-");
    return r;
}

Rgb gnssStateColor(gnss::SatState s, const Theme& t) {
    switch (s) {
        case gnss::SatState::Used: return t.good;
        case gnss::SatState::Ephemeris:
        case gnss::SatState::Frame: return t.accent;
        case gnss::SatState::Track:
        case gnss::SatState::BitSync: return t.text;
        case gnss::SatState::PullIn:
        case gnss::SatState::Search: return t.warn;
        case gnss::SatState::Predicted: return t.dim;
    }
    return t.dim;
}

GnssPanel::GnssPanel()
    : panel(" GNSS "), skyPanel(" Sky "), signalPanel(" C/N0 dB-Hz "), positionPanel(" Position "), scopePanel(" Scopes "),
      acqPanel(" Acquisition "), scatterPanel(" Fixes "), mapPanel(" Map "), usePosition("Use as my position"), deep("Deep search", false), biasTee("Bias-tee", false), selected_(0),
      mapCentred_(false), acqSearch_(0) {
    sky.setMask(10);
    table.columns.push_back(Table::Column("PRN", 4, Align::Right));
    table.columns.push_back(Table::Column("State", 7));
    table.columns.push_back(Table::Column("C/N0", 5, Align::Right));
    table.columns.push_back(Table::Column("El", 4, Align::Right));
    table.columns.push_back(Table::Column("Az", 4, Align::Right));
    table.columns.push_back(Table::Column("Doppler", 8, Align::Right));
    table.columns.push_back(Table::Column("Code", 7, Align::Right));
    table.columns.push_back(Table::Column("Lock", 5, Align::Right));
    table.columns.push_back(Table::Column("Resid", 6, Align::Right));
    table.title = "Satellites";
    table.sortable = false;
    table.autoSort = false;
    table.onSelect = [this](int row) {
        if (row < 0 || row >= static_cast<int>(tablePrns_.size())) return;
        selected_ = tablePrns_[static_cast<std::size_t>(row)];
        if (onSelect) onSelect(selected_);
    };
    sky.onSelect = [this](int i) {
        if (i < 0 || i >= static_cast<int>(skyPrns_.size())) return;
        selected_ = skyPrns_[static_cast<std::size_t>(i)];
        if (onSelect) onSelect(selected_);
    };
    cn0.min = kMinCn0Bar;
    cn0.max = kMaxCn0Bar;
    cn0.reference = kCn0Reference;
    epl.min = 0;
    epl.barWidth = 3;
    iq.setRange(0).setAxes(true).setTitle("Prompt I/Q");
    positions.setAxes(true).setTitle("E/N, m");
    position.setKeyWidth(10);
    position.wrapValues = false;
    acquisition.setThemeColormap();
    acqLabel.text = "No search yet";
    scopeLabel.text = "No satellite tracked";
    header.text = "Searching the sky";
    tabs.tabs.push_back("Sky");
    tabs.tabs.push_back("Signals");
    tabs.tabs.push_back("Position");
    tabs.tabs.push_back("Map");
    usePosition.onPress = [this]() {
        if (onUsePosition) onUsePosition();
    };
    deep.onChange = [this](bool on) {
        if (onDeepSearch) onDeepSearch(on);
    };
    biasTee.onChange = [this](bool on) {
        if (onBiasTee) onBiasTee(on);
    };
    world.show(0, 0, kWorldSpanKm);  // (until the first fix)
    world.map.showGrid = false;
}

void GnssPanel::setMapLines(const std::vector<MapView::Line>& lines) { world.map.setLines(lines); }

Layout GnssPanel::layout() {
    Layout skyArea = framed(skyPanel, Layout(sky));
    Layout barsArea = framed(signalPanel, Layout(cn0));
    Layout posArea = framed(positionPanel, column()
                                               .add(position, flex())
                                               .add(row().add(usePosition, fit()).add(spacer(), fixed(1)).add(deep, fit()).add(spacer(), flex()), fixed(1)));
    Layout scopes = framed(scopePanel, column()
                                           .add(scopeLabel, fixed(1))
                                           .add(row().add(iq, flex(3)).add(spacer(), fixed(1)).add(column().add(epl, flex(2)).add(dll, fixed(1)), flex(2)), flex()));
    Layout acq = framed(acqPanel, column().add(acqLabel, fixed(1)).add(acquisition, flex()));
    Layout fixes = framed(scatterPanel, Layout(positions));
    Layout mapArea = framed(mapPanel, world.layout());
    Layout top = row().add(header, flex()).add(spacer(), fixed(1)).add(biasTee, fit());
    Layout wide = column()
                      .add(top, fixed(1))
                      .add(row()
                               .add(skyArea, flex(3))
                               .add(column().add(barsArea, flex(2)).add(table, flex(3)), flex(5))
                               .add(posArea, flex(4).atLeast(44)),
                           flex(3))
                      .add(row().add(acq, flex(3)).add(scopes, flex(3)).add(fixes, flex(2)).add(mapArea, flex(3)), flex(2));
    Layout narrow = column()
                        .add(top, fixed(1))
                        .add(tabs, fixed(1))
                        .add(stack()
                                 .add(row().add(skyArea, flex()).add(barsArea, flex()))
                                 .add(column().add(table, flex(3)).add(row().add(acq, flex()).add(scopes, flex()), flex(2)))
                                 .add(row().add(posArea, flex(3)).add(fixes, flex(2)))
                                 .add(mapArea)
                                 .page([this]() { return std::max(0, std::min(3, tabs.selected)); }),
                             flex());
    return framed(panel, responsive().when(kGnssWideColumns, wide).otherwise(narrow));
}

void GnssPanel::update(const gnss::View& v, const Theme& t) {
    updateSky(v, t);
    updateScopes(v);
    updatePosition(v, t);
    // the header: one line, what the receiver is doing
    std::string h = !(v.haveFix && v.fix.valid) ? std::string("No fix")
                    : v.coarseTime ? fmt("3D fix (coarse time: codes and stored orbits), %.0f satellites", v.fix.used)
                                   : fmt("3D fix, %.0f satellites", v.fix.used);
    if (!biasTee.checked) h += "  |  antenna power off";  // (D63: on only when asked; set by the program before update)
    h += fmt("  |  %.0f tracked", v.tracked);
    if (v.searching) h += fmt("  |  searching PRN %.0f", v.searching);
    h += "  |  " + v.start + " start";
    h += fmt("  |  %.0f subframes", v.subframes);
    if (v.parityFailures) h += fmt(" (%.0f parity failures)", v.parityFailures);
    if (v.droppedSamples) h += fmt("  |  %.0f samples lost", static_cast<double>(v.droppedSamples));
    if (v.interferenceBins) h += fmt("  |  interference cut: %.0f bins", v.interferenceBins) + fmt(" (%.0f dB)", v.interferenceDb);
    header.text = h;
    // the acquisition heatmap: a new search only
    if (v.searches != acqSearch_ && v.acquisition.gridRows > 0) {
        acqSearch_ = v.searches;
        const gnss::AcqResult& a = v.acquisition;
        const int rows = std::min(a.gridRows, kHeatmapRows);
        std::vector<double> values(static_cast<std::size_t>(a.gridColumns * rows));
        // the rows nearest the peak's Doppler, highest Doppler at the top
        int peakRow = a.gridDopplerStep > 0 ? static_cast<int>(std::floor((a.doppler - a.gridDopplerLow) / a.gridDopplerStep + 0.5)) : 0;
        int first = std::max(0, std::min(a.gridRows - rows, peakRow - rows / 2));
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < a.gridColumns; ++c)
                values[static_cast<std::size_t>(r * a.gridColumns + c)] =
                    a.grid[static_cast<std::size_t>((first + rows - 1 - r) * a.gridColumns + c)];
        acquisition.setData(a.gridColumns, rows, values);
        acqLabel.text = fmt("PRN %.0f: ", a.prn) + (a.found ? "found" : "not found") + fmt(", peak %.1f", a.metric) +
                        fmt(" / %.1f needed", a.threshold) + (a.found ? fmt(", %+.0f Hz", a.doppler) + fmt(", %.1f chips", a.codePhase) : "");
    }
}

void GnssPanel::updateSky(const gnss::View& v, const Theme& t) {
    sky.markers.clear();
    skyPrns_.clear();
    cn0.bars.clear();
    table.rows.clear();
    tablePrns_.clear();
    int selIndex = -1, rowSel = -1;
    // in the table: satellites in a channel first, then the predicted ones
    std::vector<const gnss::SatView*> order;
    for (int pass = 0; pass < 2; ++pass)
        for (std::size_t i = 0; i < v.satellites.size(); ++i)
            if (v.satellites[i].inChannel == (pass == 0)) order.push_back(&v.satellites[i]);
    for (std::size_t i = 0; i < order.size(); ++i) {
        const gnss::SatView& s = *order[i];
        const Rgb c = gnssStateColor(s.state, t);
        if (s.positionKnown && s.elevation >= 0) {
            PolarPlot::Marker m(s.azimuth * kRadToDeg, s.elevation * kRadToDeg, fmt("%.0f", s.prn), c);
            m.filled = s.inChannel;
            if (s.prn == selected_) selIndex = static_cast<int>(sky.markers.size());
            sky.markers.push_back(m);
            skyPrns_.push_back(s.prn);
        }
        if (s.inChannel) cn0.bars.push_back(BarChart::Bar(fmt("%.0f", s.prn), s.cn0 > 0 ? s.cn0 : kMinCn0Bar, c));
        if (s.prn == selected_) rowSel = static_cast<int>(table.rows.size());
        table.rows.push_back(gnssTableRow(s));
        tablePrns_.push_back(s.prn);
    }
    sky.selected = selIndex;
    table.selected = rowSel;
}

void GnssPanel::updateScopes(const gnss::View& v) {
    const gnss::ScopeView& sc = v.scope;
    if (sc.prn == 0) {
        scopeLabel.text = "No satellite tracked";
        iq.points.clear();
        epl.bars.clear();
        dll.values.clear();
        return;
    }
    scopeLabel.text = fmt("PRN %.0f", sc.prn) + fmt(": carrier %+.1f Hz", sc.carrierHz) + fmt(", code %.3f Hz", sc.codeHz - gnss::kChipRate) +
                      " off 1.023 MHz";
    iq.points.clear();
    double peak = 0;
    std::size_t from = sc.prompts.size() > static_cast<std::size_t>(kPromptPoints) ? sc.prompts.size() - kPromptPoints : 0;
    for (std::size_t i = from; i < sc.prompts.size(); ++i) peak = std::max(peak, static_cast<double>(std::abs(sc.prompts[i])));
    for (std::size_t i = from; i < sc.prompts.size(); ++i) {
        Scatter::Point p = {peak > 0 ? sc.prompts[i].real() / peak : 0.0, peak > 0 ? sc.prompts[i].imag() / peak : 0.0};
        iq.points.push_back(p);
    }
    iq.range = 1.1;
    epl.bars.clear();
    epl.bars.push_back(BarChart::Bar("E", sc.early));
    epl.bars.push_back(BarChart::Bar("P", sc.prompt));
    epl.bars.push_back(BarChart::Bar("L", sc.late));
    epl.max = std::max(1e-9, static_cast<double>(std::max(sc.prompt, std::max(sc.early, sc.late))));
    dll.values.assign(sc.dll.begin(), sc.dll.end());
    dll.min = -0.5;
    dll.max = 0.5;
}

void GnssPanel::updatePosition(const gnss::View& v, const Theme& t) {
    position.clear();
    const bool fix = v.haveFix && v.fix.valid;
    position.add("Fix", fix ? fmt("3D, %.0f satellites", v.fix.used) : (v.fix.reason.empty() ? std::string("none") : "none: " + v.fix.reason),
                 fix ? Tone::Good : Tone::Warn);
    if (fix) {
        const double lat = v.fix.geo.lat * kRadToDeg, lon = v.fix.geo.lon * kRadToDeg;
        position.add("Latitude", latLon(lat, 'N', 'S'));
        position.add("Longitude", latLon(lon, 'E', 'W'));
        position.add("Height", fmt("%.1f m (WGS-84 ellipsoid)", v.fix.geo.height));
        position.add("Locator", gnss::maidenhead(lat, lon), t.accent);
        position.add("Speed", fmt("%.2f m/s", v.speedMps) + fmt(" (%.1f km/h)", v.speedMps * kMpsToKmh));
        position.add("Heading", v.speedMps >= 0.5 ? fmt("%.0f\xC2\xB0", v.headingDeg) : std::string("- (still)"));
        position.add("DOP", fmt("H %.1f", v.fix.hdop) + fmt("  V %.1f", v.fix.vdop) + fmt("  P %.1f", v.fix.pdop) + fmt("  T %.1f", v.fix.tdop) +
                                fmt("  G %.1f", v.fix.gdop));
        position.add("Accuracy", fmt("CEP %.1f m", v.fix.cep) + fmt(", 2DRMS %.1f m", v.fix.drms2) + fmt(" (sigma %.1f m)", v.fix.sigma),
                     v.fix.drms2 < 10 ? Tone::Good : v.fix.drms2 < 30 ? Tone::Warn : Tone::Bad);
    }
    position.add("UTC", v.timeKnown ? utc(v.unixUtc) + (v.leapFromSatellite ? "" : " (leap assumed)") : std::string("-"));
    if (v.timeKnown) position.add("GPS time", fmt("week %.0f", v.week) + fmt(", %.3f s", v.tow));
    position.add("TTFF", v.ttff > 0 ? fmt("%.1f s", v.ttff) + " (" + v.start + ")" : v.start + " start, " + fmt("%.0f s running", v.runSeconds));
    position.add("Clock", v.driftKnown ? fmt("%+.3f ppm (the stick's)", v.driftPpm) : std::string("-"));
    // the scatter: the last fixes around their mean, with CEP and 2DRMS
    positions.points.clear();
    positions.circles.clear();
    if (!v.history.empty()) {
        double mean[3] = {0, 0, 0};
        for (std::size_t i = 0; i < v.history.size(); ++i)
            for (int k = 0; k < 3; ++k) mean[k] += v.history[i].ecef[k] / static_cast<double>(v.history.size());
        gnss::Geodetic g = gnss::ecefToGeodetic(mean);
        for (std::size_t i = 0; i < v.history.size(); ++i) {
            double d[3] = {v.history[i].ecef[0] - mean[0], v.history[i].ecef[1] - mean[1], v.history[i].ecef[2] - mean[2]}, e[3];
            gnss::ecefToEnu(g, d, e);
            Scatter::Point p = {e[0], e[1]};
            positions.points.push_back(p);
        }
        if (fix) {
            positions.circles.push_back(Scatter::Circle(0, 0, v.fix.cep, "CEP"));
            Scatter::Circle d2(0, 0, v.fix.drms2, "2DRMS");
            d2.color = t.accent;
            d2.useColor = true;
            positions.circles.push_back(d2);
        }
        positions.range = 0;  // fitted (the circles count)
        scatterPanel.title = fmt(" Fixes (%.0f) ", static_cast<double>(v.history.size()));
    }
    // the map: the fix and its trail
    world.map.markers.clear();
    if (fix) {
        const double lat = v.fix.geo.lat * kRadToDeg, lon = v.fix.geo.lon * kRadToDeg;
        MapView::Marker m(lat, lon, gnss::maidenhead(lat, lon, 3));
        m.color = t.good;
        m.useColor = true;
        if (v.speedMps >= 0.5) m.heading = v.headingDeg;
        for (std::size_t i = 0; i < v.history.size(); ++i) {
            gnss::Geodetic hg = gnss::ecefToGeodetic(v.history[i].ecef);
            m.trail.push_back(MapView::Point(hg.lat * kRadToDeg, hg.lon * kRadToDeg));
        }
        world.map.markers.push_back(m);
        if (!mapCentred_) {
            world.show(lat, lon, kMapSpanKm);
            mapCentred_ = true;
        }
    }
}

}  // namespace app
