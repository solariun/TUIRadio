// ============================================================================
//  TUIRadio - a terminal software-defined radio in C++11
//  (https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/GnssPanel.h
//  Layer:  Application (the GNSS screen, D65)
//
//  What this file does
//  -------------------
//  The GNSS screen, all of it Graphicx widgets (D30): the sky plot (where
//  each satellite is, coloured by its state), C/N0 bars, the satellite
//  table, the last acquisition's code x Doppler heatmap, the selected
//  satellite's prompt I/Q and early / prompt / late scopes, the position
//  panel (fix, latitude, longitude, height, Maidenhead locator, UTC, speed,
//  heading, DOP, CEP, 2DRMS, TTFF, the stick's clock error), the scatter of
//  the last fixes with CEP and 2DRMS circles, and the map.  Wide windows
//  show everything; below kGnssWideColumns the parts are tabs.
//
//      GnssPanel g;
//      Layout area = g.layout();                 // once (it must outlive the layout)
//      g.update(*radio.gnssView(), app.theme()); // a few times a second
//      g.onSelect = [&](int prn) { ... };        // a click in the sky / table
//
//  How it fits in
//  --------------
//  Ui shows it in place of the spectrum when the GNSS decoder runs (p
//  toggles, as ADS-B); the buttons call back into Ui (use the position as
//  the station's, deep search).
//
//  Contributing
//  ------------
//  No drawing here (make check-no-render): widgets, layouts, numbers.
// ============================================================================
#ifndef TUIRADIO_APP_GNSSPANEL_H
#define TUIRADIO_APP_GNSSPANEL_H

#include <functional>
#include <string>
#include <vector>

#include <graphicx/charts.h>
#include <graphicx/controls.h>
#include <graphicx/layout.h>
#include <graphicx/maps.h>
#include <graphicx/widgets.h>
#include "WorldView.h"
#include "gnss/Receiver.h"

namespace app {

const int kGnssWideColumns = 140;  // below: tabs

// The row of the satellite table and the colour of a state (pure functions,
// tested in test_ui_layout).
std::vector<std::string> gnssTableRow(const gnss::SatView& s);
gfx::Rgb gnssStateColor(gnss::SatState s, const gfx::Theme& t);

class GnssPanel {
public:
    GnssPanel();
    gfx::ui::Layout layout();
    void update(const gnss::View& v, const gfx::Theme& t);
    // The world's coast lines for the map (Ui has them).
    void setMapLines(const std::vector<gfx::ui::MapView::Line>& lines);
    int selectedPrn() const { return selected_; }

    std::function<void(int)> onSelect;      // a satellite clicked (PRN)
    std::function<void()> onUsePosition;    // "Use as my position"
    std::function<void(bool)> onDeepSearch;
    std::function<void(bool)> onBiasTee;    // the header's Bias-tee toggle (D63)

    // the widgets (public for tests: their texts and markers)
    gfx::ui::Panel panel, skyPanel, signalPanel, positionPanel, scopePanel, acqPanel, scatterPanel, mapPanel;
    gfx::ui::PolarPlot sky;
    gfx::ui::BarChart cn0;
    gfx::ui::Table table;
    gfx::ui::Heatmap acquisition;
    gfx::ui::Label acqLabel, scopeLabel, header;
    gfx::ui::Scatter iq, positions;
    gfx::ui::BarChart epl;
    gfx::ui::Sparkline dll;
    gfx::ui::KeyValue position;
    WorldView world;                         // the fix on the map, flat or a globe
    gfx::ui::Button usePosition;
    gfx::ui::Toggle deep, biasTee;
    gfx::ui::Tabs tabs;

private:
    GnssPanel(const GnssPanel&);
    GnssPanel& operator=(const GnssPanel&);
    void updateSky(const gnss::View& v, const gfx::Theme& t);
    void updateScopes(const gnss::View& v);
    void updatePosition(const gnss::View& v, const gfx::Theme& t);
    std::vector<int> tablePrns_;   // the PRN of each table row
    std::vector<int> skyPrns_;     // the PRN of each sky marker
    int selected_;
    bool mapCentred_;
    unsigned long long acqSearch_;
};

}  // namespace app

#endif
