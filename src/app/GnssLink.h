// ============================================================================
//  TUIRadio - a terminal software-defined radio in C++11
//  (https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/GnssLink.h
//  Layer:  Application (GNSS outputs, D66)
//
//  What this file does
//  -------------------
//  What the GNSS receiver gives the rest of the world, the same in the
//  interface and headless: NMEA sentences once a second (--gnss-nmea),
//  gnss.ini when what it learnt changed (warm / hot starts), and the first
//  fix's locator (--gnss-set-locator).
//
//      GnssLink link;
//      std::string note = link.start(options);  // "NMEA on /dev/ttys012" (or why not)
//      std::string grid;
//      link.update(radio, grid);                // a few times a second
//      if (!grid.empty()) ...                   // the station's locator now
//      link.stop(radio);                        // gnss.ini written, NMEA closed
// ============================================================================
#ifndef TUIRADIO_APP_GNSSLINK_H
#define TUIRADIO_APP_GNSSLINK_H

#include <memory>
#include <string>

#include "NmeaOut.h"
#include "Options.h"
#include "Radio.h"

namespace app {

class GnssLink {
public:
    GnssLink();
    // NMEA opened, and on a HackRF its gain stages set for GPS (R6q.15);
    // returns what to tell (lines joined by "; ").
    std::string start(const Options& o, Radio& radio);
    void update(const Radio& radio, std::string& locatorToSet);
    // R6q.20, while running: the NMEA output closed and `target` opened
    // ("" = none); returns what to tell.  And whether the next fix sets the
    // station's locator.
    std::string setNmea(const std::string& target);
    void setLocatorFromFix(bool on);
    // gnss.ini saved, NMEA closed, the gain put back.
    void stop(Radio& radio);
    const NmeaOut& nmea() const { return nmea_; }

private:
    void save(const Radio& radio);
    NmeaOut nmea_;
    bool setLocator_, locatorDone_;
    long long second_;
    std::shared_ptr<const gnss::StoreData> saved_;
    bool gainSet_, gainWasAuto_;
    GainStages gainBefore_;
};

}  // namespace app

#endif
