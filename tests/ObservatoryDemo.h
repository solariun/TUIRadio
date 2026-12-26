// ============================================================================
//  TUIRadio - a software-defined radio receiver in the terminal.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/ObservatoryDemo.h
//  Layer:  Tests and tools
//
//  An invented radio world for the Observatory (spec 6r): spectra for any
//  tuning, decoder views and orbits.  Networks, cells, messages and satellites are made
//  up (the test network 001-01): nothing here was received.  Used by
//  tests/test_observatory.cpp and tools/screenshots.cpp.
// ============================================================================
#ifndef TUIRADIO_TESTS_OBSERVATORYDEMO_H
#define TUIRADIO_TESTS_OBSERVATORYDEMO_H

#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "app/Observatory.h"
#include "app/Orbits.h"
#include "app/Radio.h"
#include "app/SignalBook.h"
#include "decoders/Ble.h"
#include "decoders/LandMobile.h"
#include "decoders/Lte.h"
#include "decoders/GsmEncoders.h"
#include "decoders/Gsm.h"
#include "decoders/Nr.h"
#include "decoders/Pager.h"
#include "decoders/Sdars.h"

namespace demo {

class World {
public:
    World() : random_(7), serial_(0) {}

    // dBFS over span around centre: a floor, mobile blocks, narrow carriers.
    std::vector<float> spectrum(double centerHz, double spanHz, std::size_t bins = 2048) {
        std::normal_distribution<float> noise(0, 1.2f);
        std::vector<float> v(bins);
        for (std::size_t i = 0; i < bins; ++i) {
            const double mhz = (centerHz + ((static_cast<double>(i) + 0.5) / static_cast<double>(bins) - 0.5) * spanHz) / 1e6;
            v[i] = static_cast<float>(level(mhz)) + noise(random_);
        }
        return v;
    }
    static double level(double mhz) {
        const bool mobile = (mhz > 617 && mhz < 960) || (mhz > 1805 && mhz < 1990) || (mhz > 2110 && mhz < 2200) || (mhz > 2496 && mhz < 3980);
        if (mobile) {
            const double at = std::fmod(mhz, 15.0);
            return at > 0.6 && at < 9.4 ? -62 + 6 * std::sin(std::floor(mhz / 15) * 2.1) : -92;
        }
        if (mhz > 2400 && mhz < 2484) {
            double db = -90;
            const double wifi[] = {2412, 2437, 2462};
            const double power[] = {24, 12, 18};
            for (int k = 0; k < 3; ++k)
                if (std::fabs(mhz - wifi[k]) < 9) db = std::max(db, -90 + power[k]);
            return db;
        }
        if (mhz > 2320 && mhz < 2345) return std::fabs(mhz - 2322.3) < 1.9 || std::fabs(mhz - 2342.2) < 0.9 || std::fabs(mhz - 2333.5) < 0.9 ? -84 : -92;
        const double step = mhz < 200 ? 0.8 : 1.7, at = std::fmod(mhz, step);
        return std::fabs(at - step / 2) < step / 40 ? -58 + 14 * std::sin(std::floor(mhz / step) * 1.7) : -94;
    }

    // What the decoder `kind` would show at `now`.
    app::SignalViews views(dec::Kind kind, double hz, double now) {
        app::SignalViews v;
        ++serial_;
        if (kind == dec::Kind::Lte) {
            std::shared_ptr<dec::LteView> l(new dec::LteView());
            const bool space = std::fabs(hz - 1992.5e6) < 3e6;
            dec::LteCellView c;
            c.hz = hz;
            c.last = l->last = now;
            c.cell.id = space ? 12 : 100 + static_cast<int>(hz / 1e6) % 200;
            c.cell.snrDb = space ? 3 : 14;
            c.cell.offsetHz = space ? 45e3 * std::cos(now / 90) : 200;
            c.cell.haveMib = c.cell.haveSib1 = true;
            c.cell.prb = space ? 25 : 50;
            dec::lte::Plmn p;
            p.mcc = space ? "310" : "001";  // (direct to cell goes by its network's code)
            p.mnc = space ? "830" : "01";
            c.cell.sib1.networks.push_back(p);
            c.cell.sib1.areaCode = 1;
            c.cell.sib1.cellIdentity = space ? (11000u + serial_ % 5) << 8 : 0x10001;
            c.network = space ? "invented satellite" : "001-01 Test network";
            l->cells.push_back(c);
            l->points = qpsk(0.12);
            v.lte = l;
        } else if (kind == dec::Kind::Nr) {
            std::shared_ptr<dec::nr::View> n(new dec::nr::View());
            dec::nr::CellView c;
            c.last = n->last = now;
            c.cell.id = 501;
            c.cell.ssbHz = hz;
            c.cell.snrDb = 11;
            c.cell.haveMib = true;
            c.cell.points = qpsk(0.15);
            n->cells.push_back(c);
            v.nr = n;
        } else if (kind == dec::Kind::Gsm) {
            std::shared_ptr<dec::gsm::View> g(new dec::gsm::View());
            for (int i = 0; i < 3; ++i) {
                dec::gsm::CellView c;
                c.last = g->last = now;
                c.first = now - 60;
                c.hits = 12;
                c.cell.hz = std::floor(hz / 200e3) * 200e3 + (i - 1) * 1e6;
                c.cell.channel = dec::gsm::channelNumber(c.cell.hz);
                c.cell.ncc = 5;
                c.cell.bcc = 2 * i + 1;
                c.cell.snrDb = 18 - 5 * i;
                c.cell.offsetHz = -210 + i;
                c.cell.syncs = 26;
                c.cell.haveInfo = i < 2;
                c.cell.info.mcc = "001";
                c.cell.info.mnc = "01";
                c.cell.info.area = 1;
                c.cell.info.cell = 100 + i;
                c.cell.info.barred = i == 1;
                if (i < 2) {
                    c.cell.messages.push_back(dec::gsm::buildInfo3(c.cell.info));
                    c.cell.messages.push_back(dec::gsm::buildInfo4(c.cell.info));
                }
                g->cells.push_back(c);
            }
            v.gsm = g;
        } else if (kind == dec::Kind::Ble) {
            std::shared_ptr<dec::BleView> b(new dec::BleView());
            b->serial = serial_;
            b->packets = 240;
            b->perSecond = 48;
            b->senders = 17;
            static const char* const kNames[] = {"Example Watch", "", "Example Earbuds", "", "Example Lamp", "Sample Scale"};
            static const char* const kMakers[] = {"Garmin", "Apple", "Samsung", "Apple", "", ""};
            static const char* const kServices[] = {"Heart Rate", "", "", "Exposure Notification", "Battery", "Weight Scale"};
            for (int i = 0; i < 6; ++i) {
                dec::BleDevice d;
                d.address = 0xC0DE00000000ull + static_cast<unsigned>(i) * 0x1111u - (i % 2 ? 0x800000000000ull : 0);
                d.random = i != 4;
                d.lastType = i % 3 ? 0 : 4;
                d.name = kNames[i];
                d.maker = kMakers[i];
                d.service = kServices[i];
                d.levelDb = -48 - 5 * i;
                d.packets = 120u / static_cast<unsigned>(i + 1);
                d.firstSeen = now - 300 + 20 * i;
                d.lastSeen = now - (i == 5 ? 40 : 0.3 * i);
                b->devices.push_back(d);
            }
            b->makers["Apple"] = 120;
            b->makers["Samsung"] = 45;
            b->makers["Google"] = 31;
            b->makers["Microsoft"] = 22;
            b->makers["Garmin"] = 9;
            v.ble = b;
        } else if (kind == dec::Kind::Pager) {
            std::shared_ptr<dec::PagerView> p(new dec::PagerView());
            static const char* const kTexts[] = {"P 1 Exercise: fire alarm, Example Street 1", "A1 Exercise: ambulance to Sample Square", "Test page, please ignore"};
            for (int i = 2; i >= 0; --i) {
                dec::PagerMessage m;
                m.time = now - i;
                m.rate = 1600;
                m.flex = true;
                m.addresses.push_back(1000 + i);
                m.type = "alpha";
                m.text = kTexts[i];
                m.alert = dec::pagerAlert(m.text, m.urgent);
                p->messages.push_front(m);
            }
            p->received = 3;
            p->mode = "FLEX 1600";
            v.pager = p;
        } else if (kind == dec::Kind::Tetra || kind == dec::Kind::P25 || kind == dec::Kind::Dmr) {
            std::shared_ptr<dec::lmr::View> l(new dec::lmr::View());
            l->kind = kind;
            l->network.known = true;
            l->network.name = kind == dec::Kind::Tetra ? "TETRA 001-01 CC 1" : kind == dec::Kind::P25 ? "P25 NAC 293" : "DMR CC 1";
            dec::lmr::Call call;
            call.group = 9;
            call.source = 1001;
            call.start = now - 12;
            call.lastHeard = now;
            call.slot = 1;
            call.encrypted = kind != dec::Kind::Dmr;
            l->calls.push_back(call);
            dec::lmr::Event e;
            e.time = now;
            e.emergency = kind == dec::Kind::Dmr && serial_ / 5 % 4 == 0;
            e.text = e.emergency ? "exercise: emergency call, talkgroup 9" : kind == dec::Kind::Dmr ? "call, talkgroup 9" : "call, talkgroup 9, encrypted";
            if (serial_ % 5 == 0) l->events.push_back(e);
            v.land = l;
        } else if (kind == dec::Kind::Sdars) {
            std::shared_ptr<dec::sdars::View> s(new dec::sdars::View());
            const std::vector<dec::sdars::Carrier>& all = dec::sdars::carriers();
            for (std::size_t i = 0; i < all.size(); ++i) {
                dec::sdars::Measurement m;
                m.name = all[i].name;
                m.hz = all[i].hz;
                m.found = i != 1;
                m.merDb = 8 + static_cast<double>(i);
                s->carriers.push_back(m);
            }
            v.sdars = s;
        }
        return v;
    }

    // One packet of each of the devices of views(Kind::Ble).
    static std::vector<dec::BlePacket> packets(const dec::BleView& v, double now) {
        std::vector<dec::BlePacket> out;
        for (std::size_t i = 0; i < v.devices.size(); ++i) {
            const dec::BleDevice& d = v.devices[i];
            dec::BlePacket p;
            p.time = now;
            p.levelDb = d.levelDb;
            p.address = d.address;
            p.bytes.push_back(static_cast<unsigned char>(d.lastType | (d.random ? 0x40 : 0)));
            p.bytes.push_back(0);
            for (int k = 0; k < 6; ++k) p.bytes.push_back(static_cast<unsigned char>(d.address >> (8 * k)));
            const unsigned char flags[] = {2, 1, 6};
            p.bytes.insert(p.bytes.end(), flags, flags + 3);
            if (!d.name.empty()) {
                p.bytes.push_back(static_cast<unsigned char>(d.name.size() + 1));
                p.bytes.push_back(9);
                p.bytes.insert(p.bytes.end(), d.name.begin(), d.name.end());
            }
            p.bytes[1] = static_cast<unsigned char>(p.bytes.size() - 2);
            out.push_back(p);
        }
        return out;
    }

    // Made-up satellites, as a TLE file's text cannot be (no checksums): the
    // elements themselves.
    static std::vector<app::Satellite> satellites(double now) {
        std::vector<app::Satellite> out;
        struct Set { const char* name; int count; double inclination, motion; };
        static const Set kSets[] = {{"STARLINK-%d [DTC]", 160, 53, 15.78}, {"NAVSTAR %d", 24, 55, 2.0056}, {"GALILEO %d", 18, 56, 1.7047}, {"SXM-%d", 4, 0.05, 1.0027}, {"NOAA %d", 5, 98.7, 14.2}};
        int id = 90000;
        for (std::size_t s = 0; s < sizeof kSets / sizeof kSets[0]; ++s)
            for (int i = 0; i < kSets[s].count; ++i) {
                app::Elements e;
                char name[40];
                std::snprintf(name, sizeof name, kSets[s].name, (s ? 1 : 11000) + i);
                e.name = name;
                e.catalog = ++id;
                e.epoch = now - 3600;
                e.inclination = kSets[s].inclination;
                e.node = std::fmod(i * 137.5, 360.0);
                e.anomaly = std::fmod(i * 73.0, 360.0);
                e.eccentricity = 0.0005;
                e.motion = kSets[s].motion;
                app::Satellite sat;
                if (sat.init(e)) out.push_back(sat);
            }
        return out;
    }

private:
    std::vector<std::complex<float> > qpsk(float noise) {
        std::normal_distribution<float> n(0, noise);
        std::vector<std::complex<float> > v;
        for (int i = 0; i < 480; ++i) v.push_back(std::complex<float>((i & 1 ? 0.7f : -0.7f) + n(random_), (i & 2 ? 0.7f : -0.7f) + n(random_)));
        return v;
    }
    std::mt19937 random_;
    unsigned serial_;
};

}  // namespace demo

#endif
