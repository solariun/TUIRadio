// ============================================================================
//  TUIRadio - a software-defined radio receiver in the terminal.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/ObservatoryPanel.h
//  Layer:  Application (the Observatory screen, spec 6r)
//
//  What this file does
//  -------------------
//  One screen for everything around: a card per band (its spectrum, its
//  state, what was heard), the band being visited (average, highest, floor
//  and the visits as a waterfall), the turning globe with the satellites
//  and who is overhead, mobile cells, satellites that telephones hear
//  (Doppler against time), pager messages and calls, radio networks,
//  Bluetooth makers, the 2.4 GHz channels, satellite radio, the last
//  constellation and the log of what is new.
//
//      ObservatoryPanel p;
//      Layout area = p.layout();       // once (it must outlive the layout)
//      p.update(observatory, book, sky, now, theme);   // every frame
//
//  Three sizes: kObservatoryFullColumns shows all of it, from
//  kObservatoryWideColumns the cards and the spectrum stay and the rest are
//  tabs, below that everything is a tab.
//
//  The arrangement follows esp32-space-observatory (Keven Crick, GPL-3.0).
//
//  Contributing
//  ------------
//  No drawing here (make check-no-render): widgets, layouts, numbers.  What
//  came over the air is shown with dec::safeText and never parsed as markup.
// ============================================================================
#ifndef TUIRADIO_APP_OBSERVATORYPANEL_H
#define TUIRADIO_APP_OBSERVATORYPANEL_H

#include <functional>
#include <string>
#include <vector>

#include <graphicx/charts.h>
#include <graphicx/controls.h>
#include <graphicx/layout.h>
#include <graphicx/views.h>
#include <graphicx/widgets.h>

#include "Observatory.h"
#include "SignalBook.h"
#include "SkyGlobe.h"

namespace app {

const int kObservatoryFullColumns = 200, kObservatoryWideColumns = 120;
const int kObservatoryCards = 40;

// A satellite above the horizon.
struct OverheadRow {
    int id;
    std::string name;
    double elevation, azimuth, rangeKm, dopplerHz;
    double heard;  // Unix seconds, 0 = not
};
struct SkyState {
    SkyState() : satellites(0), haveObserver(false) {}
    std::size_t satellites;            // known
    bool haveObserver;
    std::string note;                  // "orbits of 2026-12-26", "no orbits yet"
    std::vector<OverheadRow> overhead;  // highest first
};

// The list of pages, calls and alarms: here and on the emergency panel.
// appendAlerts() adds what came since `shown` (alertsTotal).
void setUpAlerts(gfx::ui::TextView& v);
void appendAlerts(gfx::ui::TextView& v, const SignalBook& b, unsigned long long& shown, const gfx::Theme& t);
// "3 s", "12 min", "5 h": how long ago.
std::string agoText(double now, double then);
// North-east ... from an azimuth.
const char* compassPoint(double azimuth);
gfx::Rgb groupColor(obs::Group g);

class ObservatoryPanel {
public:
    ObservatoryPanel();
    gfx::ui::Layout layout();
    void update(const obs::Observatory& o, const SignalBook& b, const SkyState& sky, const SignalViews& live, bool running, double now,
                const gfx::Theme& t);

    std::function<void(int)> onBand;        // a card clicked: hold that band
    std::function<void()> onTour, onPause, onSkip, onRegion, onCrisis, onOrbits, onClose;
    std::function<void(int)> onSatellite;   // a row of the overhead table (its id)

    // the widgets (public for tests: their texts)
    gfx::ui::Panel panel, bandsPanel, spectrumPanel, skyPanel, passagesPanel, pointsPanel, blePanel, airPanel, carriersPanel;
    gfx::ui::Label header, counters, spectrumNote, skyNote, passagesNote, blocksNote;
    gfx::ui::Button tour, hold, pause, skip, region, crisis, orbits, close;
    gfx::ui::ProgressBar progress;
    gfx::ui::Button cardName[kObservatoryCards];
    gfx::ui::Sparkline cardLine[kObservatoryCards];
    gfx::ui::Label cardState[kObservatoryCards];
    gfx::ui::Plot spectrum;
    gfx::ui::Waterfall waterfall;
    SkyGlobe globe;
    gfx::ui::Table overhead, cells, networks;
    gfx::ui::TextView alerts;
    gfx::ui::Scatter passages, points;
    gfx::ui::BarChart makers, channels, carriers;
    gfx::ui::TextView events;
    gfx::ui::Tabs tabs, wideTabs;

private:
    ObservatoryPanel(const ObservatoryPanel&);
    ObservatoryPanel& operator=(const ObservatoryPanel&);
    void updateCards(const obs::Observatory& o, bool running, double now, const gfx::Theme& t);
    void updateSpectrum(const obs::Observatory& o, const gfx::Theme& t);
    void updateTables(const SignalBook& b, const SkyState& sky, double now, const gfx::Theme& t);
    void updateCharts(const obs::Observatory& o, const SignalBook& b, const SignalViews& live, double now, const gfx::Theme& t);
    void updateEvents(const obs::Observatory& o, const gfx::Theme& t);

    int firstCard_;                 // the band of card 0
    int cardsShown_;
    int shownBand_;                 // the waterfall's band
    unsigned long long shownRows_;
    double liveLow_, liveHigh_;     // dB, before the first sweep is done
    std::string shownName_;
    unsigned long long shownEvents_, shownAlerts_;
    double tablesAt_;
    std::vector<int> overheadIds_;
};

}  // namespace app

#endif
