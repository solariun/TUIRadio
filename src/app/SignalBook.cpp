// ============================================================================
//  TUIRadio - a software-defined radio receiver in the terminal.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/SignalBook.cpp
//  Layer:  Application
//
//  See SignalBook.h.
// ============================================================================
#include "SignalBook.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "../decoders/Ble.h"
#include "../decoders/LandMobile.h"
#include "../decoders/Lte.h"
#include "../decoders/Gsm.h"
#include "../decoders/Nr.h"
#include "../decoders/Pager.h"
#include "../decoders/Sdars.h"

namespace app {

namespace {

const double kSameCarrierHz = 60e3;
const std::size_t kMaxTally = 300;
const std::size_t kMaxClockSamples = 100;
const std::size_t kClockSamples = 5;       // cells read, before the clock is believed
const double kClockSpreadPpm = 1, kClockSettleSeconds = 3;

std::string format(const char* f, double a) {
    char b[96];
    std::snprintf(b, sizeof b, f, a);
    return b;
}

// Totals from a decoder that starts again from nothing: what it added since
// the last look.
void add(std::map<std::string, unsigned long long>& total, std::map<std::string, unsigned long long>& before,
         const std::map<std::string, unsigned long long>& now, bool again) {
    if (again) before.clear();
    for (std::map<std::string, unsigned long long>::const_iterator i = now.begin(); i != now.end(); ++i) {
        unsigned long long& b = before[i->first];
        if (total.size() < kMaxTally || total.count(i->first)) total[i->first] += i->second - std::min(b, i->second);
        b = i->second;
    }
}

}  // namespace

SignalBook::SignalBook() { clear(); }

void SignalBook::clear() {
    cells.clear();
    passages.clear();
    alerts.clear();
    networks.clear();
    carriers.clear();
    makers.clear();
    services.clear();
    blePackets = pages = pagesUrgent = sib1s = alertsTotal = 0;
    bleDevices = 0;
    bleRate = 0;
    bleLevels.clear();
    bleTrace.clear();
    drones.clear();
    points.clear();
    pointsOf.clear();
    last_ = SignalViews();
    bleMakersBefore_.clear();
    bleServicesBefore_.clear();
    blePacketsBefore_ = pagesBefore_ = 0;
    lteLast_ = nrLast_ = gsmLast_ = 0;
    landEventAt_ = dialHz_ = 0;
    heardSatellites_.clear();
    clock_.clear();
    clockCells_.clear();
    clockFrom_ = 0;
}

void SignalBook::heard(double now, unsigned long long count, obs::Observatory& o) {
    if (std::fabs(o.dialHz() - dialHz_) < 1) o.heard(now, count);
}

void SignalBook::take(const SignalViews& v, double now, double dialHz, obs::Observatory& o) {
    dialHz_ = dialHz;
    if (v.lte && v.lte != last_.lte) lte(*v.lte, now, o);
    if (v.nr && v.nr != last_.nr) nr(*v.nr, now, o);
    if (v.gsm && v.gsm != last_.gsm) gsm(*v.gsm, now, o);
    if (v.ble && v.ble != last_.ble) ble(*v.ble, now, o);
    if (v.sdars && v.sdars != last_.sdars) sdars(*v.sdars, now, o);
    if (v.pager && v.pager != last_.pager) pager(*v.pager, now, o);
    if (v.land && v.land != last_.land) land(*v.land, now, o);
    last_ = v;
}

CellRow& SignalBook::cell(const std::string& tech, double hz, int id, double now, bool& fresh) {
    std::size_t at = 0;
    while (at < cells.size() && !(cells[at].id == id && cells[at].tech == tech && std::fabs(cells[at].hz - hz) < kSameCarrierHz)) ++at;
    fresh = at == cells.size();
    CellRow row;
    if (fresh) {
        row.tech = tech;
        row.hz = hz;
        row.id = id;
        row.first = now;
        if (cells.size() >= kMaxCells) cells.pop_back();
    } else {
        row = cells[at];
        cells.erase(cells.begin() + static_cast<long>(at));
    }
    row.last = now;
    cells.insert(cells.begin(), row);
    return cells.front();
}

void SignalBook::alert(const Alert& a) {
    alerts.push_front(a);
    ++alertsTotal;
    if (alerts.size() > kMaxAlerts) alerts.pop_back();
}

void SignalBook::lte(const dec::LteView& v, double now, obs::Observatory& o) {
    if (v.last == lteLast_) return;  // (a search that heard nothing)
    lteLast_ = v.last;
    unsigned long long heard = 0;
    for (std::size_t i = v.cells.size(); i-- > 0;) {
        const dec::LteCellView& c = v.cells[i];
        if (c.last != v.last || v.last == 0) continue;  // (not in the latest search)
        ++heard;
        bool fresh;
        CellRow& r = cell(c.cell.tdd ? "LTE TDD" : "LTE", c.hz, c.cell.id, now, fresh);
        r.snrDb = c.cell.snrDb;
        r.offsetHz = c.cell.offsetHz;
        if (c.cell.haveMib) r.widthMhz = c.cell.prb == 6 ? 1.4 : c.cell.prb / 5.0;
        r.decoded = std::max(r.decoded, c.cell.haveSib1 ? 3 : c.cell.haveMib ? 2 : 1);
        const bool read = c.cell.haveSib1 && !c.cell.sib1.networks.empty();
        const std::string mcc = read ? c.cell.sib1.networks[0].mcc : "", mnc = read ? c.cell.sib1.networks[0].mnc : "";
        r.satellite = dec::isDirectToCell(c.hz, mcc, mnc);
        if (c.cell.haveMib && !r.satellite) clockSample(now, c.cell.offsetHz / c.hz * 1e6, c.cell.id);
        const unsigned station = c.cell.sib1.cellIdentity >> 8, part = c.cell.sib1.cellIdentity & 0xFF;
        if (read) {
            const bool first = r.network.empty();
            r.network = c.network;
            r.place = r.satellite ? "satellite " + std::to_string(station) + " beam " + std::to_string(part)
                                  : "area " + std::to_string(c.cell.sib1.areaCode) + ", " + std::to_string(station) + "/" + std::to_string(part);
            if (first) {
                ++sib1s;
                o.event(now, r.satellite ? obs::Group::Space : obs::Group::Mobile, "sib1 " + r.network + r.place,
                        r.satellite ? "Starlink " + std::to_string(station) + " heard, a telephone cell from space"
                                    : r.network + " on " + format("%.1f MHz", r.hz / 1e6) + (c.cell.sib1.barred ? ", barred" : ""));
            }
        } else if (fresh)
            o.event(now, obs::Group::Mobile, "cell " + r.tech + format("%.1f", r.hz / 1e6) + "/" + std::to_string(r.id),
                    r.tech + " cell " + std::to_string(r.id) + " on " + format("%.1f MHz", r.hz / 1e6));
        if (r.satellite) {
            const Passage p = {now, c.cell.offsetHz, c.cell.snrDb, read ? station : 0};
            passages.push_front(p);
            if (passages.size() > kMaxPassages) passages.pop_back();
            if (read) heardSatellites_.push_back(station);
        }
    }
    if (heard && !v.points.empty()) {
        points = v.points;
        pointsOf = "LTE broadcast channel";
    }
    this->heard(now, heard, o);
}

void SignalBook::nr(const dec::nr::View& v, double now, obs::Observatory& o) {
    if (v.last == nrLast_) return;
    nrLast_ = v.last;
    unsigned long long heard = 0;
    for (std::size_t i = v.cells.size(); i-- > 0;) {
        const dec::nr::CellView& c = v.cells[i];
        if (c.last != v.last || v.last == 0) continue;
        ++heard;
        bool fresh;
        CellRow& r = cell("5G", c.cell.ssbHz, c.cell.id, now, fresh);
        r.snrDb = c.cell.snrDb;
        r.offsetHz = c.cell.offsetHz;
        r.decoded = std::max(r.decoded, c.cell.haveSib1 ? 3 : c.cell.haveMib ? 2 : 1);
        if (c.cell.haveMib) clockSample(now, c.cell.offsetHz / c.cell.ssbHz * 1e6, c.cell.id);
        if (c.cell.haveSib1 && !c.cell.sib1.access.empty() && !c.cell.sib1.access[0].networks.empty()) {
            const dec::nr::Plmn& p = c.cell.sib1.access[0].networks[0];
            const std::string mcc = p.mcc, mnc = p.mnc, name = dec::mobileNetworkName(mcc, mnc);
            const bool first = r.network.empty();
            r.network = mcc + "-" + mnc + (name.empty() ? "" : " " + name);
            if (first) {
                ++sib1s;
                o.event(now, obs::Group::Mobile, "5g " + r.network + format("%.1f", r.hz / 1e6), "5G " + r.network + " on " + format("%.1f MHz", r.hz / 1e6));
            }
        }
        if (fresh)
            o.event(now, obs::Group::Mobile, "cell 5G" + format("%.1f", r.hz / 1e6) + "/" + std::to_string(r.id),
                    "5G cell " + std::to_string(r.id) + " on " + format("%.1f MHz", r.hz / 1e6));
        if (!c.cell.points.empty()) {
            points = c.cell.points;
            pointsOf = "5G broadcast channel";
        }
    }
    this->heard(now, heard, o);
}

void SignalBook::gsm(const dec::gsm::View& v, double now, obs::Observatory& o) {
    if (v.last == gsmLast_) return;
    gsmLast_ = v.last;
    unsigned long long heard = 0;
    for (std::size_t i = v.cells.size(); i-- > 0;) {
        const dec::gsm::CellView& c = v.cells[i];
        if (c.last != v.last || v.last == 0) continue;
        ++heard;
        bool fresh;
        const int colour = c.cell.ncc * 10 + c.cell.bcc;  // (as a BSIC is written)
        CellRow& r = cell("GSM", c.cell.hz, colour, now, fresh);
        r.snrDb = c.cell.snrDb;
        r.offsetHz = c.cell.offsetHz;
        r.widthMhz = dec::gsm::kRasterHz / 1e6;
        r.decoded = std::max(r.decoded, c.cell.haveInfo ? 3 : 2);
        clockSample(now, c.cell.offsetHz / c.cell.hz * 1e6, c.cell.channel * 100 + colour);
        if (c.cell.haveInfo) {
            const dec::gsm::Info& n = c.cell.info;
            const std::string name = dec::mobileNetworkName(n.mcc, n.mnc);
            const bool first = r.network.empty();
            r.network = n.mcc + "-" + n.mnc + (name.empty() ? "" : " " + name);
            r.place = "area " + std::to_string(n.area) + (n.cell < 0 ? "" : ", cell " + std::to_string(n.cell));
            if (first) {
                ++sib1s;
                o.event(now, obs::Group::Mobile, "gsm " + r.network + r.place, "GSM " + r.network + " on " + format("%.1f MHz", r.hz / 1e6) + (n.barred ? ", barred" : ""));
            }
        } else if (fresh)
            o.event(now, obs::Group::Mobile, "cell GSM" + format("%.1f", r.hz / 1e6) + "/" + std::to_string(r.id),
                    "GSM cell " + std::to_string(r.id) + " on " + format("%.1f MHz", r.hz / 1e6));
        if (!c.cell.points.empty()) {
            points = c.cell.points;
            pointsOf = "GSM synchronisation";
        }
    }
    this->heard(now, heard, o);
}

void SignalBook::ble(const dec::BleView& v, double now, obs::Observatory& o) {
    const bool again = v.packets < blePacketsBefore_;
    const unsigned long long fresh = v.packets - (again ? 0 : blePacketsBefore_);
    blePacketsBefore_ = v.packets;
    blePackets += fresh;
    add(makers, bleMakersBefore_, v.makers, again);
    add(services, bleServicesBefore_, v.services, again);
    bleDevices = v.senders;
    bleRate = v.perSecond;
    bleLevels = v.levels;
    if (!v.trace.empty()) bleTrace = v.trace;
    for (std::map<std::string, unsigned long long>::const_iterator i = v.makers.begin(); i != v.makers.end(); ++i)
        o.event(now, obs::Group::Wifi, "ble " + i->first, "Bluetooth devices of " + i->first);
    drones.clear();
    for (std::map<std::string, dec::BleDrone>::const_iterator i = v.drones.begin(); i != v.drones.end(); ++i) {
        if (i->second.hasPosition) drones.push_back(std::make_pair(i->second.lat, i->second.lon));
        if (o.event(now, obs::Group::Air, "drone " + i->first, "a drone broadcasts its position nearby", true)) {
            Alert a;
            a.time = now;
            a.source = "Remote ID";
            a.kind = "drone";
            a.who = i->second.id;
            a.text = "a drone broadcasts its position nearby";
            alert(a);
        }
    }
    heard(now, fresh, o);
}

void SignalBook::pager(const dec::PagerView& v, double now, obs::Observatory& o) {
    const unsigned long long fresh = v.received - (v.received < pagesBefore_ ? 0 : pagesBefore_);
    pagesBefore_ = v.received;
    const std::size_t n = static_cast<std::size_t>(std::min<unsigned long long>(fresh, v.messages.size()));
    for (std::size_t i = n; i-- > 0;) {
        const dec::PagerMessage& m = v.messages[i];
        Alert a;
        a.time = m.time > 0 ? m.time : now;
        a.source = std::string(m.flex ? "FLEX " : "POCSAG ") + std::to_string(m.rate);
        a.kind = dec::alertName(m.alert);
        a.who = m.addresses.empty() ? "" : std::to_string(m.addresses[0]) + (m.addresses.size() > 1 ? " +" + std::to_string(m.addresses.size() - 1) : "");
        a.text = m.text.empty() ? "(" + m.type + ")" : m.text;
        a.urgent = m.urgent;
        alert(a);
        ++pages;
        pagesUrgent += m.urgent;
    }
    if (n) o.event(now, obs::Group::Pager, "pager " + v.mode, "pagers: " + v.mode);
    heard(now, fresh, o);
}

void SignalBook::land(const dec::lmr::View& v, double now, obs::Observatory& o) {
    if (!v.network.known && v.events.empty()) return;
    const std::string name = v.network.name;
    // (another decoder's events may be older than the last one's; the same
    // events under a changed network name are not new)
    double newest = 0;
    for (std::size_t i = 0; i < v.events.size(); ++i) newest = std::max(newest, v.events[i].time);
    if (newest < landEventAt_) landEventAt_ = 0;
    if (v.network.known) {
        std::size_t at = 0;
        const double hz = dialHz_;
        while (at < networks.size() && !(networks[at].name == name && std::fabs(networks[at].hz - hz) < 1e3)) ++at;
        NetworkRow r;
        if (at < networks.size()) {
            r = networks[at];
            networks.erase(networks.begin() + static_cast<long>(at));
        }
        r.name = name;
        r.hz = hz;
        r.last = now;
        r.good = v.framesGood;
        r.bad = v.framesBad;
        r.calls = r.encrypted = 0;
        for (std::size_t i = 0; i < v.calls.size(); ++i) {
            r.calls += v.calls[i].active;
            r.encrypted += v.calls[i].active && v.calls[i].encrypted;
        }
        for (std::size_t i = 0; i < v.events.size(); ++i) r.alarms += v.events[i].emergency && v.events[i].time > landEventAt_;
        networks.insert(networks.begin(), r);
        if (networks.size() > kMaxNetworks) networks.pop_back();
        o.event(now, obs::Group::Safety, "net " + name, name + " on " + format("%.4f MHz", hz / 1e6));
        heard(now, 1, o);
    }
    double latest = landEventAt_;
    for (std::size_t i = 0; i < v.events.size(); ++i) {
        const dec::lmr::Event& e = v.events[i];
        if (e.time <= landEventAt_) continue;
        latest = std::max(latest, e.time);
        if (e.network) continue;  // (the networks have their own table)
        Alert a;
        a.time = e.time > 0 ? e.time : now;
        a.source = name;
        a.kind = e.emergency ? "alarm" : "radio";
        a.text = e.text;
        a.urgent = e.emergency;
        alert(a);
        if (e.emergency) o.event(now, obs::Group::Safety, "alarm " + name + e.text, "alarm: " + e.text, true);
    }
    landEventAt_ = latest;
    if (!v.symbols.empty()) {
        points = v.symbols;
        pointsOf = name.empty() ? "symbols" : name;
    }
}

void SignalBook::sdars(const dec::sdars::View& v, double now, obs::Observatory& o) {
    unsigned long long heard = 0;
    for (std::size_t i = 0; i < v.carriers.size(); ++i) {
        const dec::sdars::Measurement& m = v.carriers[i];
        std::size_t at = 0;
        while (at < carriers.size() && carriers[at].name != m.name) ++at;
        if (at == carriers.size()) carriers.push_back(RadioCarrier());
        RadioCarrier& c = carriers[at];
        c.name = m.name;
        c.hz = m.hz;
        c.found = m.found;
        c.last = now;
        if (!m.found) continue;
        c.merDb = m.merDb;
        ++heard;
        o.event(now, obs::Group::Space, "sdars " + m.name, m.name + ": satellite radio carrier");
        if (!m.points.empty()) {
            points = m.points;
            pointsOf = m.name;
        }
    }
    this->heard(now, heard, o);
}

void SignalBook::restartClock(double now) {
    clock_.clear();
    clockCells_.clear();
    clockFrom_ = now + kClockSettleSeconds;
}

void SignalBook::clockSample(double now, double ppm, int cell) {
    if (now < clockFrom_ || !std::isfinite(ppm) || clock_.size() >= kMaxClockSamples) return;
    clock_.push_back(ppm);
    clockCells_.insert(cell);
}

bool SignalBook::takeClockError(double now, double& ppm, bool& sure) {
    if (clock_.size() < kClockSamples) return false;
    std::sort(clock_.begin(), clock_.end());
    const double middle = clock_[clock_.size() / 2];
    const bool agree = clock_[clock_.size() * 3 / 4] - clock_[clock_.size() / 4] < kClockSpreadPpm;
    sure = clockCells_.size() > 1;
    clock_.clear();
    clockCells_.clear();
    if (agree) {
        ppm = middle;
        restartClock(now);
    }
    return agree;
}

std::vector<unsigned> SignalBook::takeHeardSatellites() {
    std::vector<unsigned> v;
    v.swap(heardSatellites_);
    return v;
}

}  // namespace app
