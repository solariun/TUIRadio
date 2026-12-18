// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Nmea.cpp
//  Layer:  Library libtuiradio-gnss
//
//  What this file does
//  -------------------
//  Builds NMEA 0183 sentences from a View (Nmea.h).
//
//  How it fits in
//  --------------
//  Called once a second by TUIRadio's NMEA output.
//
//  Contributing
//  ------------
//  No locale: numbers are formatted with snprintf on fixed formats.
// ============================================================================
#include "gnss/Nmea.h"

#include <cmath>
#include <cstdio>
#include <ctime>

namespace gnss {

namespace {

const double kMpsToKnots = 1.0 / 0.514444;
const double kMpsToKmh = 3.6;
const int kGsvPerSentence = 4;
const int kGsaSlots = 12;
const int kSbasNmeaOffset = 87;
const double kRadToDeg = 180.0 / kGpsPi;

std::string fmt(const char* f, double v) {
    char b[64];
    std::snprintf(b, sizeof b, f, v);
    return b;
}

std::string latField(double latDeg) {
    double a = std::fabs(latDeg);
    int d = static_cast<int>(a);
    double m = (a - d) * 60;
    char b[32];
    std::snprintf(b, sizeof b, "%02d%08.5f,%c", d, m, latDeg >= 0 ? 'N' : 'S');
    return b;
}

std::string lonField(double lonDeg) {
    double a = std::fabs(lonDeg);
    int d = static_cast<int>(a);
    double m = (a - d) * 60;
    char b[32];
    std::snprintf(b, sizeof b, "%03d%08.5f,%c", d, m, lonDeg >= 0 ? 'E' : 'W');
    return b;
}

int nmeaId(int prn) {
    if (systemOf(prn) == System::Sbas) return prn - kSbasNmeaOffset;
    return prn;
}

void utcParts(double unix, std::tm& t, double& seconds) {
    std::time_t whole = static_cast<std::time_t>(std::floor(unix));
    gmtime_r(&whole, &t);
    seconds = t.tm_sec + (unix - std::floor(unix));
}

std::string timeField(double unix) {
    std::tm t;
    double s;
    utcParts(unix, t, s);
    char b[32];
    std::snprintf(b, sizeof b, "%02d%02d%05.2f", t.tm_hour, t.tm_min, s);
    return b;
}

}  // namespace

std::string nmeaWrap(const std::string& body) {
    unsigned char cs = 0;
    for (std::size_t i = 0; i < body.size(); ++i) cs ^= static_cast<unsigned char>(body[i]);
    char b[8];
    std::snprintf(b, sizeof b, "*%02X\r\n", cs);
    return "$" + body + b;
}

bool nmeaChecksumOk(const std::string& line) {
    std::size_t star = line.find('*');
    if (line.empty() || line[0] != '$' || star == std::string::npos || star + 3 > line.size()) return false;
    unsigned char cs = 0;
    for (std::size_t i = 1; i < star; ++i) cs ^= static_cast<unsigned char>(line[i]);
    unsigned v = 0;
    if (std::sscanf(line.c_str() + star + 1, "%2X", &v) != 1) return false;
    return v == cs;
}

std::vector<std::string> nmeaSentences(const View& v) {
    std::vector<std::string> out;
    bool fix = v.haveFix && v.fix.valid;
    double lat = v.fix.geo.lat * kRadToDeg, lon = v.fix.geo.lon * kRadToDeg;
    std::string tf = v.timeKnown ? timeField(v.unixUtc) : std::string();
    std::string pos = fix ? latField(lat) + "," + lonField(lon) : std::string(",,,");
    // GGA
    char b[256];
    std::snprintf(b, sizeof b, "GPGGA,%s,%s,%d,%02d,%s,%s,M,0.0,M,,", tf.c_str(), pos.c_str(), fix ? 1 : 0, fix ? v.fix.used : 0,
                  fix ? fmt("%.1f", v.fix.hdop).c_str() : "", fix ? fmt("%.1f", v.fix.geo.height).c_str() : "");
    out.push_back(nmeaWrap(b));
    // RMC
    std::string date;
    if (v.timeKnown) {
        std::tm t;
        double s;
        utcParts(v.unixUtc, t, s);
        char d[16];
        std::snprintf(d, sizeof d, "%02d%02d%02d", t.tm_mday, t.tm_mon + 1, t.tm_year % 100);
        date = d;
    }
    std::string knots = fix ? fmt("%.2f", v.speedMps * kMpsToKnots) : std::string();
    std::string course = fix ? fmt("%.1f", v.headingDeg) : std::string();
    std::snprintf(b, sizeof b, "GPRMC,%s,%c,%s,%s,%s,%s,,,%c", tf.c_str(), fix ? 'A' : 'V', pos.c_str(), knots.c_str(),
                  course.c_str(), date.c_str(), fix ? 'A' : 'N');
    out.push_back(nmeaWrap(b));
    // GSA
    std::string gsa = std::string("GPGSA,A,") + (fix ? "3" : "1");
    int slots = 0;
    for (std::size_t i = 0; i < v.satellites.size() && slots < kGsaSlots; ++i)
        if (v.satellites[i].used) {
            gsa += fmt(",%.0f", nmeaId(v.satellites[i].prn));
            ++slots;
        }
    for (; slots < kGsaSlots; ++slots) gsa += ",";
    gsa += fix ? fmt(",%.1f", v.fix.pdop) + fmt(",%.1f", v.fix.hdop) + fmt(",%.1f", v.fix.vdop) : std::string(",,,");
    out.push_back(nmeaWrap(gsa));
    // GSV: satellites with a known position or in a channel
    std::vector<const SatView*> view;
    for (std::size_t i = 0; i < v.satellites.size(); ++i)
        if (v.satellites[i].inChannel || v.satellites[i].positionKnown) view.push_back(&v.satellites[i]);
    int total = static_cast<int>((view.size() + kGsvPerSentence - 1) / kGsvPerSentence);
    if (total == 0) total = 1;
    for (int s = 0; s < total; ++s) {
        std::snprintf(b, sizeof b, "GPGSV,%d,%d,%02d", total, s + 1, static_cast<int>(view.size()));
        std::string line = b;
        for (int k = 0; k < kGsvPerSentence; ++k) {
            std::size_t idx = static_cast<std::size_t>(s * kGsvPerSentence + k);
            if (idx >= view.size()) break;
            const SatView& sv = *view[idx];
            std::snprintf(b, sizeof b, ",%02d,", nmeaId(sv.prn));
            line += b;
            if (sv.positionKnown) line += fmt("%02.0f", sv.elevation * kRadToDeg) + "," + fmt("%03.0f", sv.azimuth * kRadToDeg);
            else line += ",";
            line += ",";
            if (sv.inChannel && sv.cn0 > 0) line += fmt("%02.0f", sv.cn0);
        }
        out.push_back(nmeaWrap(line));
    }
    // VTG
    std::snprintf(b, sizeof b, "GPVTG,%s,T,,M,%s,N,%s,K,%c", course.c_str(), knots.c_str(),
                  fix ? fmt("%.2f", v.speedMps * kMpsToKmh).c_str() : "", fix ? 'A' : 'N');
    out.push_back(nmeaWrap(b));
    // ZDA
    if (v.timeKnown) {
        std::tm t;
        double s;
        utcParts(v.unixUtc, t, s);
        std::snprintf(b, sizeof b, "GPZDA,%s,%02d,%02d,%04d,00,00", tf.c_str(), t.tm_mday, t.tm_mon + 1, t.tm_year + 1900);
        out.push_back(nmeaWrap(b));
    }
    return out;
}

}  // namespace gnss
