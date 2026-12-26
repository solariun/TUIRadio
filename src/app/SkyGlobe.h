// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/app/SkyGlobe.h
//  Layer:  Application (the globe with the satellites around it)
//
//  What this file does
//  -------------------
//  The turning earth with coast lines, a graticule and the night side where
//  the sun really leaves it, stars behind it, and satellites around it: a dot
//  each in its constellation's colour, bright and named when above the
//  observer's horizon, orbits as arcs, and a beam with rings from a satellite
//  just heard.  It is put together from Graphicx widgets (D30): a picture in
//  an ImageView, the names as Labels, placed by a Layout.
//
//      SkyGlobe globe;                         // must outlive the layout
//      root.add(globe.layout());
//      globe.setMapLines(world());             // once
//      globe.setObserver(-23.55, -46.63);
//      globe.setSatellites(list);              // once a second is enough
//      globe.setOrbits(rings);                 // once a minute is enough
//      globe.heard(44713, unixSeconds);
//      app.onUnhandled = [&](const Event& e) { globe.handle(e); };
//      globe.update(unixSeconds);              // before every frame
//
//  Drag turns the globe, the wheel zooms, a click on a satellite or its name
//  selects it (onSelect).  All movement comes from the time given to
//  update(): the same calls give the same picture.
//
//  The look (heights drawn compressed so that low, middle and geostationary
//  orbits share one screen, constellation colours, the beam with its pulses,
//  the flown path fading behind the satellite) follows the 3D sky of
//  esp32-space-observatory, observatory/static/sky3d.js, Copyright (C) 2026
//  Keven Crick, GPL-3.0-only.  The stars are decoration, not a catalogue.
//
//  How it fits in
//  --------------
//  Orbits.h gives the positions, WorldMap.h the coast lines (through the
//  same MapView lines the other maps use).  Between two setSatellites() the
//  satellites move on along their velocity.
//
//  Contributing
//  ------------
//  No clock is read here.  The picture's size follows view.bounds, which the
//  layout sets while a frame is made: a new size shows one frame later.
// ============================================================================
#ifndef TUIRADIO_APP_SKYGLOBE_H
#define TUIRADIO_APP_SKYGLOBE_H

#include <functional>
#include <string>
#include <vector>

#include <graphicx/layout.h>
#include <graphicx/maps.h>
#include <graphicx/widgets.h>

#include "Orbits.h"

namespace app {

const int kGlobeLabels = 14;       // names shown at once, at most
const double kGlobeMinZoom = 0.5, kGlobeMaxZoom = 12;

gfx::Rgb constellationColor(Constellation c);

struct GlobeSatellite {
    GlobeSatellite() : id(0), constellation(Constellation::Other), elevation(-90) {}
    int id;                 // unique, > 0 (the NORAD number)
    std::string name;       // safe text (Orbits.h makes it so)
    Constellation constellation;
    double elevation;       // degrees above the observer's horizon; > 0: bright, named
    OrbitState state;
};
struct GlobeOrbit {
    GlobeOrbit() : constellation(Constellation::Other), time(0) {}
    Constellation constellation;
    double time;             // when `ring` was made
    std::vector<Vec3> ring;  // Satellite::ring(time): starts at the satellite, km
};

class SkyGlobe {
public:
    SkyGlobe();
    // The globe's place in the program's layout (always the same node).
    gfx::ui::Layout layout() const { return layout_; }

    void setMapLines(const std::vector<gfx::ui::MapView::Line>& lines);  // tens of milliseconds
    void setObserver(double latDeg, double lonDeg, const std::string& label = "Here");
    void clearObserver() { haveObserver_ = false; }
    void setSatellites(const std::vector<GlobeSatellite>& satellites);
    void setOrbits(const std::vector<GlobeOrbit>& orbits) { orbits_ = orbits; }
    // Satellite `id` was received at `time` (Unix seconds): a beam to the
    // observer and rings for kHeardSeconds.
    void heard(int id, double time);
    static const double kHeardSeconds;

    // Draws the picture for this time into `view`, and places the names.
    void update(double unixSeconds);
    // A mouse event in screen cells; true when it was for the globe.
    bool handle(const gfx::ui::Event& e);

    // ---- the view
    void setCenter(double latDeg, double lonDeg);  // the place in the middle
    void setSpin(double degreesPerSecond);         // default 3; 0: still
    void setZoom(double factor);                   // 1: the whole sky
    double zoom() const { return zoom_; }
    double centerLat() const { return lat_; }
    double centerLon(double unixSeconds) const;
    void select(int id) { selected_ = id; }        // 0: none
    int selected() const { return selected_; }
    std::function<void(int)> onSelect;             // a click on a satellite
    // Where a satellite is drawn, in cells of `view` (as of the last
    // update()); false when it is hidden or outside.
    bool cellOf(int id, double& x, double& y) const;

    gfx::ui::ImageView view;                  // the picture (its `mode` may be changed)
    gfx::ui::Label labels[kGlobeLabels];

private:
    SkyGlobe(const SkyGlobe&);
    SkyGlobe& operator=(const SkyGlobe&);

    struct Spot {  // a satellite on the picture
        int index;
        float x, y, depth;
        bool shown;
    };
    struct Heard {
        int id;
        double time;
    };
    struct MapLevel {  // the map as pictures of halving size
        int width, height;
        std::vector<unsigned char> land, border;
    };
    struct Camera {
        Vec3 right, up, toward;
        double scale, cx, cy;
    };
    bool project(const Vec3& p, double& x, double& y, double& depth) const;
    void drawStars(double t);
    void drawEarth(double t);
    void drawOrbits(double t);
    void drawObserver(double t);
    void drawHeard(double t);
    void drawSatellites();
    void placeLabels();
    void blend(int x, int y, gfx::Rgb c, double amount);
    void dot(double x, double y, double radius, gfx::Rgb c, double amount);
    void soft(double x, double y, gfx::Rgb c, double amount);
    void segment(const Vec3& a, const Vec3& b, gfx::Rgb c, double amount);
    void ring(double x, double y, double radius, gfx::Rgb c, double amount);
    int satelliteAt(int cellX, int cellY) const;
    const Spot* spotOf(int id) const;

    gfx::ui::Layout layout_;
    std::vector<gfx::ui::Layout> places_;   // one per label: its padding is its place
    int labelIds_[kGlobeLabels];
    std::vector<MapLevel> map_;
    std::vector<GlobeSatellite> satellites_;
    std::vector<Vec3> drawn_;               // their places now, earth radii as drawn
    std::vector<Spot> spots_;
    std::vector<GlobeOrbit> orbits_;
    std::vector<Heard> heard_;
    Camera camera_;
    int across_, down_;                     // dots per cell
    bool haveObserver_;
    Vec3 observer_;
    std::string observerLabel_;
    double lat_, lon_, spin_, zoom_;
    double now_, spinFrom_;                 // spinFrom_: lon_ holds until then
    bool started_, pressed_, moved_;
    int pressX_, pressY_;
    int selected_;
};

}  // namespace app

#endif
