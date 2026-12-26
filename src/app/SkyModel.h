// ============================================================================
//  TUIRadio - a software-defined radio receiver in the terminal.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/SkyModel.h
//  Layer:  Application (no user interface)
//
//  What this file does
//  -------------------
//  The Observatory's satellites (spec 6r): reads their orbits from
//  satellites.tle in the configuration folder, says every second where they
//  are and who is above the horizon, and fetches fresh orbits when asked.
//
//      SkyModel sky;
//      sky.load();
//      sky.update(now, haveObserver, lat, lon, globe);   // every frame
//      sky.fetch();                                      // the Orbits button
//
//  Fetching runs the system's `curl` (no shell, fixed addresses at
//  celestrak.org, nothing about the user in them) only when the user asks:
//  TUIRadio opens no connection to the internet by itself.  The answer is
//  data from outside: parsed by Orbits.h with its limits, and it replaces
//  the old file only when orbits were found in it.
// ============================================================================
#ifndef TUIRADIO_APP_SKYMODEL_H
#define TUIRADIO_APP_SKYMODEL_H

#include <map>
#include <string>
#include <vector>

#include <sys/types.h>

#include "ObservatoryPanel.h"
#include "Orbits.h"
#include "SkyGlobe.h"

namespace app {

class SkyModel {
public:
    SkyModel();
    ~SkyModel();
    static std::string path();             // the orbits' file
    void load();
    // Positions once a second, orbit rings once a minute, into the globe.
    void update(double now, bool haveObserver, double latDeg, double lonDeg, SkyGlobe& globe);
    // STARLINK-`number` was received.
    void heard(unsigned number, double now, SkyGlobe& globe);
    // Starts the download; false with a reason when it cannot.
    bool fetch(std::string& why);
    bool fetching() const { return child_ > 0; }
    // True once when a download has ended; `text`: what to say.
    bool poll(std::string& text);
    void setDial(double hz) { dialHz_ = hz; }  // for the Doppler column
    const SkyState& state() const { return state_; }

private:
    SkyModel(const SkyModel&);
    SkyModel& operator=(const SkyModel&);
    std::vector<Satellite> satellites_;
    std::map<int, double> heard_;          // by catalogue number
    SkyState state_;
    double updated_, ringed_, dialHz_, asked_;
    pid_t child_;
    std::string partial_;
};

}  // namespace app

#endif
