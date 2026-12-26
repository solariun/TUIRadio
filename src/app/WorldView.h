// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/app/WorldView.h
//  Layer:  Application (a world map, flat or as the turning globe)
//
//  What this file does
//  -------------------
//  The world map of a screen (ADS-B, FT8 / FT4, GNSS) in two forms of the
//  same thing: a Graphicx MapView, or the Observatory's globe following that
//  map (SkyGlobe::follow).  A button in the map's corner changes the form.
//  The map stays the one place that holds home, rings, markers and lines:
//
//      WorldView world;                        // must outlive the layout
//      root.add(world.layout());
//      world.map.setLines(coast);
//      world.show(52.3, 4.8, 400);             // both forms look there
//      world.map.markers.push_back(m);
//      world.onForm = [&](bool globe) { save(globe); };
//      app.onUnhandled = [&](const Event& e) { world.handle(e); };
//      world.update(unixSeconds, theme);       // before every frame it is on
//
//  How it fits in
//  --------------
//  The Ui owns one per screen and saves its form.  Changing the form keeps
//  the place in the middle and how much of the ground is seen: the globe
//  shows the whole earth first and comes down to it (kFlySeconds).
//
//  Contributing
//  ------------
//  No clock is read here and nothing is drawn here (make check-no-render).
// ============================================================================
#ifndef TUIRADIO_APP_WORLDVIEW_H
#define TUIRADIO_APP_WORLDVIEW_H

#include <functional>

#include <graphicx/layout.h>
#include <graphicx/maps.h>
#include <graphicx/widgets.h>

#include "SkyGlobe.h"

namespace app {

class WorldView {
public:
    WorldView();
    // Always the same node: it may stand in several pages of a stack.
    gfx::ui::Layout layout() const { return layout_; }

    void setGlobe(bool on);
    bool onGlobe() const { return onGlobe_; }
    std::function<void(bool)> onForm;      // the button changed the form

    void centre(double latDeg, double lonDeg);
    void show(double latDeg, double lonDeg, double spanKm);

    void update(double unixSeconds, const gfx::Theme& t);
    // A mouse event nobody else took; true when it was for the globe.
    bool handle(const gfx::ui::Event& e);

    gfx::ui::MapView map;
    SkyGlobe globe;
    gfx::ui::Button form;                  // names the form a press gives

private:
    WorldView(const WorldView&);
    WorldView& operator=(const WorldView&);
    gfx::ui::Layout layout_;
    void flyTo(double spanKm);
    bool onGlobe_, haveLines_, flying_, touched_;  // touched_: the user moved the globe
    double now_, flyStart_;    // flyStart_: < 0 until the first update after flyTo()
    double flyFrom_, flyTo_;   // km
    double mapSpan_;           // the map's when the globe came, and the globe's for it
    double globeSpan_;
};

}  // namespace app

#endif
