// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Gnss.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  GnssDecoder (Gnss.h): a gnss::Receiver made at the first block's rate,
//  its View passed on, events written as text, the store refreshed.
//
//  How it fits in
//  --------------
//  dec::makeDecoder(Kind::Gnss) makes it; Radio feeds it IQ.
//
//  Contributing
//  ------------
//  Text lines are the program's events, one a line, plain ASCII.
// ============================================================================
#include "Gnss.h"

#include <cmath>
#include <cstdio>

#include "gnss/Rinex.h"

namespace dec {

namespace {

const double kRateTolerance = 1.0;  // S/s
const double kRadToDeg = 180.0 / gnss::kGpsPi;

std::string fmt(const char* f, double a) {
    char b[96];
    std::snprintf(b, sizeof b, f, a);
    return b;
}

}  // namespace

const double GnssDecoder::kStoreSeconds = 30.0;

GnssDecoder::GnssDecoder()
    : rate_(0), timestamp_(0), deep_(false), approxKnown_(false), approxLat_(0), approxLon_(0), selected_(0), view_(std::make_shared<gnss::View>()), storedAt_(-1e9),
      hadFix_(false), lastSerial_(0) {}

GnssDecoder::~GnssDecoder() {}

void GnssDecoder::makeReceiver(double rate) {
    gnss::ReceiverOptions o;
    o.sampleRate = rate;
    o.deepSearch = deep_;
    o.approxUnix = timestamp_;
    o.approxKnown = approxKnown_;
    o.approxLatDeg = approxLat_;
    o.approxLonDeg = approxLon_;
    rx_.reset(new gnss::Receiver(o));
    {
        std::lock_guard<std::mutex> lock(mutex_);
        rx_->load(loaded_, deviceId_);
    }
    rx_->select(selected_);
    rate_ = rate;
    lastSerial_ = 0;
}

void GnssDecoder::reset() {
    // What was learnt goes into the next receiver: a hot start after a retune.
    if (rx_) {
        std::lock_guard<std::mutex> lock(mutex_);
        loaded_ = rx_->store(deviceId_, loaded_);
    }
    rx_.reset();
    rate_ = 0;
    std::lock_guard<std::mutex> lock(mutex_);
    view_ = std::make_shared<gnss::View>();
    tracked_.clear();
    ephemeris_.clear();
    hadFix_ = false;
}

void GnssDecoder::process(const float*, std::size_t, double) {}

void GnssDecoder::setTimestamp(double unixSeconds) { timestamp_ = unixSeconds; }

void GnssDecoder::load(const gnss::StoreData& d, const std::string& deviceId) {
    std::lock_guard<std::mutex> lock(mutex_);
    loaded_ = d;
    deviceId_ = deviceId;
}

void GnssDecoder::addOrbits(const std::vector<gnss::Ephemeris>& orbits) {
    reset();
    std::lock_guard<std::mutex> lock(mutex_);
    gnss::mergeEphemerides(loaded_.ephemerides, orbits);
}

void GnssDecoder::setApproxPosition(double latDeg, double lonDeg) {
    approxKnown_ = true;
    approxLat_ = latDeg;
    approxLon_ = lonDeg;
}

void GnssDecoder::setDeepSearch(bool on) {
    deep_ = on;
    if (rx_) rx_->setDeepSearch(on);
}

void GnssDecoder::select(int prn) {
    selected_ = prn;
    if (rx_) rx_->select(prn);
}

void GnssDecoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double, double) {
    if (!(std::fabs(rate - kGnssRate) < kRateTolerance)) {
        rate_ = rate;
        rx_.reset();
        return;
    }
    if (!rx_) makeReceiver(rate);
    rx_->process(iq, n);
    std::shared_ptr<const gnss::View> v = rx_->view();
    if (v->serial == lastSerial_) return;
    lastSerial_ = v->serial;
    events(*v);
    std::lock_guard<std::mutex> lock(mutex_);
    view_ = v;
    // the store: once there is something worth keeping, every kStoreSeconds
    if ((v->haveFix || v->tracked > 0) && v->runSeconds - storedAt_ >= kStoreSeconds) {
        storedAt_ = v->runSeconds;
        store_ = std::make_shared<gnss::StoreData>(rx_->store(deviceId_, loaded_));
    }
}

void GnssDecoder::events(const gnss::View& v) {
    std::string out;
    std::map<int, bool> now, eph;
    for (std::size_t i = 0; i < v.satellites.size(); ++i) {
        const gnss::SatView& s = v.satellites[i];
        bool tracking = s.inChannel && s.state != gnss::SatState::Search && s.state != gnss::SatState::PullIn;
        if (tracking) now[s.prn] = true;
        if (s.hasEphemeris) eph[s.prn] = true;
        if (tracking && !tracked_.count(s.prn))
            out += std::string(gnss::systemName(s.system)) + " " + fmt("%.0f", s.prn) + " tracked, " + fmt("%.0f dB-Hz", s.cn0) + "\n";
        if (s.hasEphemeris && !ephemeris_.count(s.prn))
            out += std::string(gnss::systemName(s.system)) + " " + fmt("%.0f", s.prn) + ": ephemeris\n";
    }
    for (std::map<int, bool>::const_iterator it = tracked_.begin(); it != tracked_.end(); ++it)
        if (!now.count(it->first)) out += fmt("%.0f lost\n", it->first);
    tracked_.swap(now);
    ephemeris_.swap(eph);
    bool fix = v.haveFix && v.fix.valid;
    if (fix && !hadFix_) {
        double lat = v.fix.geo.lat * kRadToDeg, lon = v.fix.geo.lon * kRadToDeg;
        out += (v.ttff > 0 ? fmt("First fix in %.1f s", v.ttff) : std::string("Fix")) + " (" + v.start + " start): " +
               fmt("%.6f", lat) + fmt(", %.6f", lon) + fmt(", %.0f m, ", v.fix.geo.height) + gnss::maidenhead(lat, lon) +
               fmt(", %.0f satellites", v.fix.used) + fmt(", HDOP %.1f\n", v.fix.hdop);
    } else if (!fix && hadFix_) {
        out += "Fix lost\n";
    }
    hadFix_ = fix;
    if (out.empty()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    text_ += out;
}

void GnssDecoder::takeText(std::string& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    out += text_;
    text_.clear();
}

std::shared_ptr<const gnss::View> GnssDecoder::view() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return view_;
}

std::shared_ptr<const gnss::StoreData> GnssDecoder::storeSnapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return store_;
}

Status GnssDecoder::status() const {
    Status s;
    std::shared_ptr<const gnss::View> v = view();
    s.mode = "GPS L1 C/A";
    if (rate_ > 0 && !(std::fabs(rate_ - kGnssRate) < kRateTolerance)) {
        s.info = "GNSS needs exactly 2.048 MS/s";
        return s;
    }
    s.signal = v->tracked > 0;
    s.locked = v->haveFix && v->fix.valid;
    double cn0 = 0;
    int n = 0;
    for (std::size_t i = 0; i < v->satellites.size(); ++i)
        if (v->satellites[i].inChannel && v->satellites[i].cn0 > 0) {
            cn0 += v->satellites[i].cn0;
            ++n;
        }
    s.snrDb = n ? cn0 / n - 10 * std::log10(kGnssRate) : 0;  // (C/N0 over the band)
    s.quality = s.locked ? 1.0 / std::max(1.0, v->fix.hdop) : 0;
    s.info = fmt("%.0f tracked", v->tracked) + fmt(", %.0f used", v->used);
    if (s.locked) s.info += fmt(", fix HDOP %.1f", v->fix.hdop) + ", " +
                            gnss::maidenhead(v->fix.geo.lat * kRadToDeg, v->fix.geo.lon * kRadToDeg, 3);
    else if (v->searching) s.info += fmt(", searching PRN %.0f", v->searching);
    return s;
}

}  // namespace dec
