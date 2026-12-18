// ============================================================================
//  TUIRadio - a terminal software-defined radio in C++11
//  (https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/GnssLink.cpp
//  Layer:  Application (GNSS outputs, D66)
//
//  What this file does
//  -------------------
//  GnssLink (GnssLink.h).
// ============================================================================
#include "GnssLink.h"

#include <cmath>

#include "DecoderPlan.h"
#include "gnss/Nmea.h"

namespace app {

namespace {
// R6q.15: the HackRF for a weak signal (measured, E98).
const bool kGpsAmp = true;
const int kGpsLnaDb = 32;
const int kGpsVgaDb = 50;
}  // namespace

GnssLink::GnssLink() : setLocator_(false), locatorDone_(false), second_(-1), gainSet_(false), gainWasAuto_(false) {
    gainBefore_ = GainStages();
}

std::string GnssLink::start(const Options& o, Radio& radio) {
    setLocator_ = o.gnssSetLocator;
    locatorDone_ = false;
    second_ = -1;
    saved_.reset();
    std::string note;
    if (!gainSet_ && isHackRfId(radio.sourceId()) && radio.hasGainStages()) {
        gainSet_ = true;
        gainWasAuto_ = radio.settings().stageAutoGain;
        gainBefore_ = radio.gainStages();
        GainStages g = gainBefore_;
        g.amp = kGpsAmp;
        g.lna = kGpsLnaDb;
        g.vga = kGpsVgaDb;
        radio.setGainStages(g);
        note = "HackRF gain for GPS: amp on, LNA 32, VGA 50 dB (put back at the stop)";
    }
    if (o.gnssNmea.empty()) return note;
    if (!note.empty()) note += "; ";
    if (nmea_.isOpen()) return note + "NMEA on " + nmea_.where();
    std::string error;
    if (!nmea_.open(o.gnssNmea, error)) return note + "no NMEA output: " + error;
    return note + "NMEA on " + nmea_.where();
}

void GnssLink::update(const Radio& radio, std::string& locatorToSet) {
    locatorToSet.clear();
    save(radio);
    std::shared_ptr<const gnss::View> v = radio.gnssView();
    if (!v) return;
    const long long s = static_cast<long long>(std::floor(v->runSeconds));
    if (s != second_) {  // once a second of the receiver's samples
        second_ = s;
        if (nmea_.isOpen()) nmea_.send(gnss::nmeaSentences(*v));
    }
    if (setLocator_ && !locatorDone_ && v->haveFix && v->fix.valid) {
        locatorDone_ = true;
        locatorToSet = gnss::maidenhead(v->fix.geo.lat * 180.0 / gnss::kGpsPi, v->fix.geo.lon * 180.0 / gnss::kGpsPi);
    }
}

void GnssLink::save(const Radio& radio) {
    std::shared_ptr<const gnss::StoreData> d = radio.gnssStore();
    if (!d || d == saved_) return;
    saved_ = d;  // one try per snapshot (a new one every 30 s): a full disk is not retried every frame
    saveGnssStore(*d);
}

std::string GnssLink::setNmea(const std::string& target) {
    nmea_.close();
    if (target.empty()) return "NMEA output off";
    std::string error;
    if (!nmea_.open(target, error)) return "no NMEA output: " + error;
    return "NMEA on " + nmea_.where();
}

void GnssLink::setLocatorFromFix(bool on) {
    if (on && !setLocator_) locatorDone_ = false;
    setLocator_ = on;
}

void GnssLink::stop(Radio& radio) {
    save(radio);
    nmea_.close();
    if (gainSet_) {
        gainSet_ = false;
        if (gainWasAuto_) radio.setStageAutoGain(true);
        else radio.setGainStages(gainBefore_);
    }
}

}  // namespace app
