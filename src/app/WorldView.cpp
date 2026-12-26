// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/app/WorldView.cpp
//  Layer:  Application (a world map, flat or as the turning globe)
//
//  See WorldView.h.  The globe's picture of the map (its land mask) is made
//  the first time the globe is asked for.
// ============================================================================
#include "WorldView.h"

#include <algorithm>
#include <cmath>

namespace app {

namespace ui = gfx::ui;

namespace {

const double kWholeSpanKm = 12000;  // the earth fills the view's height
const double kFlySeconds = 2;
const double kSpin = 3;            // degrees a second
const double kSpinSpanKm = 9000;   // nearer than this the globe stands still: what is looked at stays

}  // namespace

WorldView::WorldView() : form("Globe"), layout_(ui::overlay()), onGlobe_(false), haveLines_(false), flying_(false), touched_(false), now_(0),
      flyStart_(-1), flyFrom_(kWholeSpanKm), flyTo_(kWholeSpanKm), mapSpan_(0), globeSpan_(0) {
    globe.follow(&map);
    form.onPress = [this]() {
        setGlobe(!onGlobe_);
        if (onForm) onForm(onGlobe_);
    };
    layout_.add(ui::stack().add(map).add(globe.layout()).page([this]() { return onGlobe_ ? 1 : 0; }))
        .add(ui::column().add(ui::row().add(ui::spacer(), ui::flex()).add(form, ui::fit()), ui::fixed(1)).add(ui::spacer(), ui::flex()));
}

void WorldView::setGlobe(bool on) {
    if (on == onGlobe_) return;
    onGlobe_ = on;
    form.setLabel(on ? "Flat" : "Globe");
    if (on) {
        globe.setCenter(map.centerLat(), map.centerLon());
        touched_ = false;
        globe.setSpanKm(kWholeSpanKm);
        mapSpan_ = map.spanKm();
        flyTo(mapSpan_);
        globeSpan_ = flyTo_;
        return;
    }
    flying_ = false;
    if (!touched_) return;  // (it only turned: the map is as it was)
    // Not zoomed: the map as wide as it was, also where the globe has no such width.
    const bool same = std::fabs(globe.spanKm() - globeSpan_) < 1e-6 * globeSpan_;
    map.setCenter(globe.centerLat(), globe.centerLon(now_)).setSpanKm(same ? mapSpan_ : globe.spanKm());
}

void WorldView::flyTo(double spanKm) {
    flyFrom_ = globe.spanKm();
    globe.setSpanKm(std::min(kWholeSpanKm, spanKm));
    flyTo_ = globe.spanKm();  // (within what the globe can show)
    globe.setSpanKm(flyFrom_);
    flying_ = true;
    flyStart_ = -1;
}

bool WorldView::handle(const ui::Event& e) {
    if (!onGlobe_ || !globe.handle(e)) return false;
    flying_ = false;
    touched_ = true;
    return true;
}

void WorldView::centre(double latDeg, double lonDeg) {
    map.setCenter(latDeg, lonDeg);
    globe.setCenter(map.centerLat(), map.centerLon());
}

void WorldView::show(double latDeg, double lonDeg, double spanKm) {
    centre(latDeg, lonDeg);
    map.setSpanKm(spanKm);
    if (!onGlobe_) return;
    mapSpan_ = map.spanKm();
    flyTo(mapSpan_);
    globeSpan_ = flyTo_;
}

void WorldView::update(double t, const gfx::Theme& theme) {
    now_ = t;
    if (!onGlobe_) return;
    if (!haveLines_ && !map.lines().empty()) {
        haveLines_ = true;
        globe.setMapLines(map.lines());
    }
    if (flying_) {
        if (flyStart_ < 0 || t < flyStart_) flyStart_ = t;  // (the clock may be set back)
        const double f = std::max(0.0, std::min(1.0, (t - flyStart_) / kFlySeconds)), eased = f * f * (3 - 2 * f);
        globe.setSpanKm(flyFrom_ * std::pow(flyTo_ / flyFrom_, eased));
        flying_ = f < 1;
    }
    globe.setMarkerColors(theme.accent, theme.bad);
    const double spin = !flying_ && globe.spanKm() > kSpinSpanKm ? kSpin : 0;
    if (spin != globe.spin()) globe.setSpin(spin);
    globe.update(t);
}

}  // namespace app
