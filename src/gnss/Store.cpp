// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Store.cpp
//  Layer:  Library libtuiradio-gnss
//
//  What this file does
//  -------------------
//  The warm/hot-start store's text format (Store.h).
//
//  How it fits in
//  --------------
//  Called by TUIRadio when GNSS starts and stops.
//
//  Contributing
//  ------------
//  Numbers are written with %.17g (exact round trip).  A line is refused
//  whole when any of its numbers is not finite or out of range.
// ============================================================================
#include "gnss/Store.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>

namespace gnss {

namespace {

const char* const kVersionLine = "version=1";
const int kEphFields = 31;
const int kAlmFields = 13;
const double kMinSqrtA = 2500.0, kMaxSqrtA = 8200.0;
const double kMaxEcc = 0.1;
// The largest magnitude each field of the navigation message can carry
// (IS-GPS-200 tables 20-I, 20-III, 20-VI: scale x 2^(bits-1)); a store value
// beyond it did not come from a satellite.
const double kMaxAf0 = 9.77e-4;       // s (22 bits x 2^-31; almanac 11 bits x 2^-20)
const double kMaxAf1 = 3.73e-9;       // s/s (16 bits x 2^-43; almanac 11 bits x 2^-38)
const double kMaxAf2 = 3.56e-15;      // s/s^2 (8 bits x 2^-55)
const double kMaxTgd = 5.97e-8;       // s (8 bits x 2^-31)
const double kMaxCrs = 1024.0;        // m (16 bits x 2^-5)
const double kMaxHarmonic = 6.11e-5;  // rad (cuc, cus, cic, cis: 16 bits x 2^-29)
const double kMaxDeltaN = 1.18e-8;    // rad/s (16 bits x 2^-43 semicircles)
const double kMaxIdot = 2.93e-9;      // rad/s (14 bits x 2^-43 semicircles)
const double kMaxOmegaDot = 2.99e-6;  // rad/s (24 bits x 2^-43 semicircles)
const double kMaxDriftPpm = 500.0;
const double kMaxAngle = 2 * kGpsPi + 1e-9;
const int kMaxWeek = 10000;
const std::size_t kMaxDeviceId = 64;
const std::size_t kMaxRecords = 256;

std::string num(double v) {
    char b[40];
    std::snprintf(b, sizeof b, "%.17g", v);
    return b;
}

bool splitNumbers(const std::string& s, std::vector<double>& out) {
    out.clear();
    std::size_t i = 0;
    while (i <= s.size()) {
        std::size_t j = s.find(',', i);
        if (j == std::string::npos) j = s.size();
        std::string f = s.substr(i, j - i);
        if (f.empty() || f.size() > 32) return false;
        char* end = 0;
        double v = std::strtod(f.c_str(), &end);
        if (!end || *end || !std::isfinite(v)) return false;
        out.push_back(v);
        i = j + 1;
        if (j == s.size()) break;
    }
    return true;
}

bool angleOk(double a) { return std::fabs(a) <= kMaxAngle; }
bool towOk(double t) { return t >= 0 && t < kWeekSeconds; }
bool intOk(double v, double lo, double hi) { return v >= lo && v <= hi && v == std::floor(v); }

bool ephFrom(const std::vector<double>& v, Ephemeris& e) {
    if (v.size() != static_cast<std::size_t>(kEphFields)) return false;
    if (!intOk(v[0], kGpsFirst, kQzssLast) || !validPrn(static_cast<int>(v[0]))) return false;
    if (!intOk(v[1], 0, kMaxWeek) || !intOk(v[2], 0, 1023) || !intOk(v[3], 0, 255) || !intOk(v[4], 0, 15) ||
        !intOk(v[5], 0, 63) || !intOk(v[6], 0, 1))
        return false;
    Ephemeris x;
    x.prn = static_cast<int>(v[0]);
    x.week = static_cast<int>(v[1]);
    x.iodc = static_cast<int>(v[2]);
    x.iode = static_cast<int>(v[3]);
    x.ura = static_cast<int>(v[4]);
    x.health = static_cast<int>(v[5]);
    x.fitFlag = v[6] != 0;
    x.tgd = v[7]; x.toc = v[8]; x.af0 = v[9]; x.af1 = v[10]; x.af2 = v[11];
    x.crs = v[12]; x.deltaN = v[13]; x.m0 = v[14]; x.cuc = v[15]; x.e = v[16]; x.cus = v[17]; x.sqrtA = v[18];
    x.toe = v[19]; x.cic = v[20]; x.omega0 = v[21]; x.cis = v[22]; x.i0 = v[23]; x.crc = v[24]; x.omega = v[25];
    x.omegaDot = v[26]; x.idot = v[27];
    // v[28..30]: reserved (0)
    if (!ephemerisPlausible(x)) return false;
    x.valid = true;
    e = x;
    return true;
}

}  // namespace

// Every value inside what the LNAV message can carry (Store.h).
bool ephemerisPlausible(const Ephemeris& x) {
    if (!(x.sqrtA >= kMinSqrtA && x.sqrtA <= kMaxSqrtA) || !(x.e >= 0 && x.e < kMaxEcc) || !towOk(x.toe) ||
        !towOk(x.toc) || !(std::fabs(x.af0) <= kMaxAf0) || !(std::fabs(x.tgd) <= kMaxTgd) || !angleOk(x.m0) ||
        !angleOk(x.omega0) || !angleOk(x.i0) || !angleOk(x.omega) || !(std::fabs(x.omegaDot) <= kMaxOmegaDot) ||
        !(std::fabs(x.deltaN) <= kMaxDeltaN) || !(std::fabs(x.idot) <= kMaxIdot) || !(std::fabs(x.af1) <= kMaxAf1) ||
        !(std::fabs(x.af2) <= kMaxAf2) || !(std::fabs(x.crs) <= kMaxCrs) || !(std::fabs(x.crc) <= kMaxCrs) ||
        !(std::fabs(x.cuc) <= kMaxHarmonic) || !(std::fabs(x.cus) <= kMaxHarmonic) || !(std::fabs(x.cic) <= kMaxHarmonic) ||
        !(std::fabs(x.cis) <= kMaxHarmonic))
        return false;
    return true;
}

namespace {

bool almFrom(const std::vector<double>& v, Almanac& a) {
    if (v.size() != static_cast<std::size_t>(kAlmFields)) return false;
    if (!intOk(v[0], kGpsFirst, kGpsLast) || !intOk(v[1], 0, kMaxWeek) || !intOk(v[2], 0, 255)) return false;
    Almanac x;
    x.prn = static_cast<int>(v[0]);
    x.week = static_cast<int>(v[1]);
    x.health = static_cast<int>(v[2]);
    x.e = v[3]; x.toa = v[4]; x.inclination = v[5]; x.omegaDot = v[6]; x.sqrtA = v[7]; x.omega0 = v[8];
    x.omega = v[9]; x.m0 = v[10]; x.af0 = v[11]; x.af1 = v[12];
    if (!(x.sqrtA >= kMinSqrtA && x.sqrtA <= kMaxSqrtA) || !(x.e >= 0 && x.e < kMaxEcc) || !towOk(x.toa) ||
        !angleOk(x.inclination) || !angleOk(x.omega0) || !angleOk(x.omega) || !angleOk(x.m0) ||
        !(std::fabs(x.omegaDot) <= kMaxOmegaDot) || !(std::fabs(x.af0) <= kMaxAf0) || !(std::fabs(x.af1) <= kMaxAf1))
        return false;
    x.valid = true;
    a = x;
    return true;
}

bool deviceIdOk(const std::string& s) {
    if (s.empty() || s.size() > kMaxDeviceId) return false;
    for (std::size_t i = 0; i < s.size(); ++i) {
        char c = s[i];
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == ':' || c == '-' ||
              c == '_' || c == '.'))
            return false;
    }
    return true;
}

}  // namespace

StoreData::StoreData() : haveFix(false), fixUnix(0) {
    for (int i = 0; i < 3; ++i) fixEcef[i] = 0;
}

std::string formatStore(const StoreData& d) {
    std::ostringstream o;
    o << kVersionLine << "\n";
    if (d.haveFix) o << "fix=" << num(d.fixEcef[0]) << "," << num(d.fixEcef[1]) << "," << num(d.fixEcef[2]) << "," << num(d.fixUnix) << "\n";
    for (std::map<std::string, double>::const_iterator it = d.drifts.begin(); it != d.drifts.end(); ++it)
        if (deviceIdOk(it->first)) o << "drift." << it->first << "=" << num(it->second) << "\n";
    if (d.iono.valid) {
        o << "iono=";
        for (int i = 0; i < 4; ++i) o << num(d.iono.alpha[i]) << ",";
        for (int i = 0; i < 4; ++i) o << num(d.iono.beta[i]) << (i < 3 ? "," : "\n");
    }
    if (d.utc.valid)
        o << "utc=" << num(d.utc.a0) << "," << num(d.utc.a1) << "," << num(d.utc.tot) << "," << d.utc.wnt << ","
          << d.utc.leap << "," << d.utc.wnlsf << "," << d.utc.dn << "," << d.utc.leapFuture << "\n";
    for (std::size_t i = 0; i < d.ephemerides.size(); ++i) {
        const Ephemeris& e = d.ephemerides[i];
        if (!e.valid) continue;
        double v[kEphFields] = {static_cast<double>(e.prn), static_cast<double>(e.week), static_cast<double>(e.iodc),
                                static_cast<double>(e.iode), static_cast<double>(e.ura), static_cast<double>(e.health),
                                e.fitFlag ? 1.0 : 0.0, e.tgd, e.toc, e.af0, e.af1, e.af2, e.crs, e.deltaN, e.m0, e.cuc,
                                e.e, e.cus, e.sqrtA, e.toe, e.cic, e.omega0, e.cis, e.i0, e.crc, e.omega, e.omegaDot,
                                e.idot, 0, 0, 0};
        o << "eph=";
        for (int k = 0; k < kEphFields; ++k) o << num(v[k]) << (k + 1 < kEphFields ? "," : "\n");
    }
    for (std::size_t i = 0; i < d.almanacs.size(); ++i) {
        const Almanac& a = d.almanacs[i];
        if (!a.valid) continue;
        double v[kAlmFields] = {static_cast<double>(a.prn), static_cast<double>(a.week), static_cast<double>(a.health), a.e,
                                a.toa, a.inclination, a.omegaDot, a.sqrtA, a.omega0, a.omega, a.m0, a.af0, a.af1};
        o << "alm=";
        for (int k = 0; k < kAlmFields; ++k) o << num(v[k]) << (k + 1 < kAlmFields ? "," : "\n");
    }
    return o.str();
}

bool parseStore(const std::string& text, StoreData& out) {
    if (text.size() > kStoreMaxBytes) return false;
    StoreData d;
    bool versioned = false;
    std::size_t i = 0;
    std::vector<double> v;
    while (i < text.size()) {
        std::size_t j = text.find('\n', i);
        if (j == std::string::npos) j = text.size();
        std::string line = text.substr(i, j - i);
        i = j + 1;
        if (!line.empty() && line[line.size() - 1] == '\r') line.erase(line.size() - 1);
        if (line.empty() || line.size() > kStoreMaxLine || line[0] == '#') continue;
        if (line == kVersionLine) {
            versioned = true;
            continue;
        }
        std::size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string key = line.substr(0, eq), val = line.substr(eq + 1);
        if (key.compare(0, 6, "drift.") == 0) {
            std::string id = key.substr(6);
            if (deviceIdOk(id) && splitNumbers(val, v) && v.size() == 1 && std::fabs(v[0]) <= kMaxDriftPpm &&
                d.drifts.size() < kMaxRecords)
                d.drifts[id] = v[0];
            continue;
        }
        if (!splitNumbers(val, v)) continue;
        if (key == "fix" && v.size() == 4) {
            double r = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
            if (r > 6.0e6 && r < 6.5e6 && v[3] >= 0 && v[3] < 1e11) {
                d.haveFix = true;
                for (int k = 0; k < 3; ++k) d.fixEcef[k] = v[k];
                d.fixUnix = v[3];
            }
        } else if (key == "iono" && v.size() == 8) {
            bool ok = true;
            for (int k = 0; k < 8; ++k) ok = ok && std::fabs(v[k]) < 1e7;
            if (ok) {
                for (int k = 0; k < 4; ++k) {
                    d.iono.alpha[k] = v[k];
                    d.iono.beta[k] = v[k + 4];
                }
                d.iono.valid = true;
            }
        } else if (key == "utc" && v.size() == 8) {
            if (std::fabs(v[0]) < 1 && std::fabs(v[1]) < 1e-3 && towOk(v[2]) && intOk(v[3], 0, 255) &&
                intOk(v[4], -50, 100) && intOk(v[5], 0, 255) && intOk(v[6], 0, 255) && intOk(v[7], -50, 100)) {
                d.utc.a0 = v[0];
                d.utc.a1 = v[1];
                d.utc.tot = v[2];
                d.utc.wnt = static_cast<int>(v[3]);
                d.utc.leap = static_cast<int>(v[4]);
                d.utc.wnlsf = static_cast<int>(v[5]);
                d.utc.dn = static_cast<int>(v[6]);
                d.utc.leapFuture = static_cast<int>(v[7]);
                d.utc.valid = true;
            }
        } else if (key == "eph" && d.ephemerides.size() < kMaxRecords) {
            Ephemeris e;
            if (ephFrom(v, e)) d.ephemerides.push_back(e);
        } else if (key == "alm" && d.almanacs.size() < kMaxRecords) {
            Almanac a;
            if (almFrom(v, a)) d.almanacs.push_back(a);
        }
    }
    if (!versioned) return false;
    out = d;
    return true;
}

bool saveStore(const std::string& path, const StoreData& d) {
    std::string text = formatStore(d);
    std::string tmp = path + ".tmp";
    std::FILE* f = std::fopen(tmp.c_str(), "wb");
    if (!f) return false;
    bool ok = std::fwrite(text.data(), 1, text.size(), f) == text.size();
    ok = (std::fclose(f) == 0) && ok;
    if (!ok || std::rename(tmp.c_str(), path.c_str()) != 0) {
        std::remove(tmp.c_str());
        return false;
    }
    return true;
}

bool loadStore(const std::string& path, StoreData& d) {
    std::FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return false;
    std::string text;
    char buf[4096];
    std::size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) {
        text.append(buf, n);
        if (text.size() > kStoreMaxBytes) break;
    }
    std::fclose(f);
    return parseStore(text, d);
}

}  // namespace gnss
