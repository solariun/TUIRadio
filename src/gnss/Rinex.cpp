// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Rinex.cpp
//  Layer:  Library libtuiradio-gnss
//
//  What this file does
//  -------------------
//  The RINEX 2/3 navigation reader (Rinex.h).
//
//  How it fits in
//  --------------
//  A record is one line with the satellite and the clock's epoch, then the
//  "broadcast orbit" lines of four 19-character numbers each:
//
//      G05 2026 12 15 12 00 00 af0 af1 af2          (RINEX 3; v2: " 5 26 12 15 12  0  0.0")
//          IODE  Crs   delta-n  M0
//          Cuc   e     Cus      sqrt(A)
//          toe   Cic   OMEGA0   Cis
//          i0    Crc   omega    OMEGA-dot
//          IDOT  L2    week     L2P
//          URA   SV health  TGD IODC
//          tx time  fit interval
//
//  Contributing
//  ------------
//  A record starts on a line whose first column holds a letter (v3) or
//  whose first two hold the PRN (v2); every other line continues it, so a
//  damaged record cannot shift the ones after it.
// ============================================================================
#include "gnss/Rinex.h"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>

#include "gnss/Store.h"

namespace gnss {

namespace {

const std::size_t kFieldWidth = 19;
const int kOrbitLines = 7;
const int kFieldsPerLine = 4;
const std::size_t kV2FirstField = 22, kV2OrbitField = 3;
const std::size_t kV3FirstField = 23, kV3OrbitField = 4;
const std::size_t kHeaderLabel = 60;
const std::size_t kMaxHeaderLines = 2000;
const double kNearestReach = 4 * 3600.0;  // s: the usual fit interval
const int kV2CenturyPivot = 80;            // yy < 80: 20yy
const int kMaxWeek = 10000;
const int kMinVersion = 1, kMaxVersion = 9;
const int kOrbitFullLines = 6;  // the last orbit line may stop after its first number
const int kHeaderNumbers = 3;   // af0, af1, af2
const int kMaxIode = 255, kMaxIodc = 1023, kMaxHealth = 63;
// IS-GPS-200 20.3.3.3.1.3: the URA index's upper bounds, metres.
const double kUraBounds[] = {2.4, 3.4, 4.85, 6.85, 9.65, 13.65, 24, 48, 96, 192, 384, 768, 1536, 3072, 6144};
const int kUraWorst = 15;
const double kFitHoursNominal = 4;
const double kDaySeconds = 86400.0;

bool blank(const std::string& s) { return s.find_first_not_of(' ') == std::string::npos; }

// A 19-wide Fortran number (D or E exponent); blank is 0.
bool field(const std::string& line, std::size_t at, double& v) {
    v = 0;
    if (at >= line.size()) return true;
    std::string f = line.substr(at, kFieldWidth);
    for (std::size_t i = 0; i < f.size(); ++i)
        if (f[i] == 'D' || f[i] == 'd') f[i] = 'E';
    const std::size_t a = f.find_first_not_of(' '), b = f.find_last_not_of(' ');
    if (a == std::string::npos) return true;
    f = f.substr(a, b - a + 1);
    char* end = 0;
    v = std::strtod(f.c_str(), &end);
    return end == f.c_str() + f.size() && std::isfinite(v);
}

// A small whole number in columns [at, at + width).
bool integer(const std::string& line, std::size_t at, std::size_t width, int lo, int hi, int& v) {
    if (at + width > line.size()) return false;
    std::string f = line.substr(at, width);
    const std::size_t a = f.find_first_not_of(' ');
    if (a == std::string::npos) return false;
    f = f.substr(a);
    char* end = 0;
    const long x = std::strtol(f.c_str(), &end, 10);
    if (end != f.c_str() + f.size() || x < lo || x > hi) return false;
    v = static_cast<int>(x);
    return true;
}

bool wholeIn(double v, int lo, int hi, int& out) {
    if (!(v >= lo && v <= hi) || v != std::floor(v)) return false;
    out = static_cast<int>(v);
    return true;
}

// Days from 1970-01-01 to a civil date (proleptic Gregorian).
long daysFromCivil(int y, int m, int d) {
    y -= m <= 2 ? 1 : 0;
    const long era = (y >= 0 ? y : y - 399) / 400;
    const long yoe = y - era * 400;
    const long doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const long doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}

void civilFromDays(long z, int& y, int& m, int& d) {
    z += 719468;
    const long era = (z >= 0 ? z : z - 146096) / 146097;
    const long doe = z - era * 146097;
    const long yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const long doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const long mp = (5 * doy + 2) / 153;
    d = static_cast<int>(doy - (153 * mp + 2) / 5 + 1);
    m = static_cast<int>(mp < 10 ? mp + 3 : mp - 9);
    y = static_cast<int>(yoe + era * 400 + (m <= 2 ? 1 : 0));
}

int uraIndex(double metres) {
    const int n = static_cast<int>(sizeof kUraBounds / sizeof kUraBounds[0]);
    for (int i = 0; i < n; ++i)
        if (metres <= kUraBounds[i]) return i;
    return kUraWorst;
}

bool readRecord(const std::vector<std::string>& lines, int major, Ephemeris& e) {
    if (lines.size() != static_cast<std::size_t>(kOrbitLines + 1)) return false;
    const std::string& h = lines[0];
    int prn = 0, year = 0, mon = 0, day = 0, hour = 0, min = 0;
    double sec = 0;
    std::size_t first, orbit;
    if (major == 2) {
        int yy = 0;
        if (!integer(h, 0, 2, kGpsFirst, kGpsLast, prn) || !integer(h, 3, 2, 0, 99, yy) || !integer(h, 6, 2, 1, 12, mon) ||
            !integer(h, 9, 2, 1, 31, day) || !integer(h, 12, 2, 0, 23, hour) || !integer(h, 15, 2, 0, 59, min) ||
            !field(h.substr(0, kV2FirstField), 17, sec))
            return false;
        year = yy < kV2CenturyPivot ? 2000 + yy : 1900 + yy;
        first = kV2FirstField;
        orbit = kV2OrbitField;
    } else {
        int n = 0, s = 0;
        if (h[0] == 'G') {
            if (!integer(h, 1, 2, kGpsFirst, kGpsLast, n)) return false;
            prn = n;
        } else if (h[0] == 'J') {
            if (!integer(h, 1, 2, 1, kQzssLast - kQzssFirst + 1, n)) return false;
            prn = kQzssFirst + n - 1;
        } else {
            return false;
        }
        if (!integer(h, 4, 4, 1980, 2200, year) || !integer(h, 9, 2, 1, 12, mon) || !integer(h, 12, 2, 1, 31, day) ||
            !integer(h, 15, 2, 0, 23, hour) || !integer(h, 18, 2, 0, 59, min) || !integer(h, 21, 2, 0, 60, s))
            return false;
        sec = s;
        first = kV3FirstField;
        orbit = kV3OrbitField;
    }
    if (!(sec >= 0 && sec <= 60)) return false;
    // A cut line must not read as zeros (a believable, wrong orbit).
    if (h.size() < first + kHeaderNumbers * kFieldWidth) return false;
    for (int r = 0; r < kOrbitLines; ++r) {
        const std::size_t need = orbit + (r < kOrbitFullLines ? kFieldsPerLine : 1) * kFieldWidth;
        if (lines[r + 1].size() < need) return false;
    }
    double af[3];
    for (int i = 0; i < 3; ++i)
        if (!field(h, first + i * kFieldWidth, af[i])) return false;
    double o[kOrbitLines][kFieldsPerLine];
    for (int r = 0; r < kOrbitLines; ++r)
        for (int c = 0; c < kFieldsPerLine; ++c)
            if (!field(lines[r + 1], orbit + c * kFieldWidth, o[r][c])) return false;
    Ephemeris x;
    x.prn = prn;
    x.af0 = af[0];
    x.af1 = af[1];
    x.af2 = af[2];
    if (!wholeIn(o[0][0], 0, kMaxIode, x.iode)) return false;
    x.crs = o[0][1];
    x.deltaN = o[0][2];
    x.m0 = o[0][3];
    x.cuc = o[1][0];
    x.e = o[1][1];
    x.cus = o[1][2];
    x.sqrtA = o[1][3];
    x.toe = o[2][0];
    x.cic = o[2][1];
    x.omega0 = o[2][2];
    x.cis = o[2][3];
    x.i0 = o[3][0];
    x.crc = o[3][1];
    x.omega = o[3][2];
    x.omegaDot = o[3][3];
    x.idot = o[4][0];
    if (!wholeIn(o[4][2], 0, kMaxWeek, x.week)) return false;
    if (!(o[5][0] >= 0)) return false;
    x.ura = uraIndex(o[5][0]);
    if (!wholeIn(o[5][1], 0, kMaxHealth, x.health)) return false;
    x.tgd = o[5][2];
    if (!wholeIn(o[5][3], 0, kMaxIodc, x.iodc)) return false;
    x.fitFlag = o[6][1] > kFitHoursNominal;
    // The clock's epoch, as seconds of its GPS week.
    const double gps = static_cast<double>(daysFromCivil(year, mon, day)) * kDaySeconds + hour * 3600.0 +
                       min * 60.0 + sec - kGpsEpochUnix;
    if (gps < 0) return false;
    x.toc = std::fmod(gps, kWeekSeconds);
    if (!ephemerisPlausible(x)) return false;
    x.valid = true;
    e = x;
    return true;
}

bool startsRecord(const std::string& line, int major) {
    if (line.empty()) return false;
    if (major == 2) return line.size() >= 2 && (std::isdigit(static_cast<unsigned char>(line[0])) || std::isdigit(static_cast<unsigned char>(line[1])));
    return std::isalpha(static_cast<unsigned char>(line[0])) != 0;
}

}  // namespace

bool parseRinexNav(const std::string& text, std::vector<Ephemeris>& out, std::string& why, int* skipped) {
    out.clear();
    int refused = 0;
    if (skipped) *skipped = 0;
    if (text.size() > kRinexMaxBytes) {
        why = "the file is too large for a navigation file";
        return false;
    }
    std::vector<std::string> lines;
    std::size_t at = 0;
    while (at < text.size()) {
        std::size_t nl = text.find('\n', at);
        if (nl == std::string::npos) nl = text.size();
        std::string l = text.substr(at, nl - at);
        if (!l.empty() && l[l.size() - 1] == '\r') l.erase(l.size() - 1);
        if (l.size() > kRinexMaxLine) {
            why = "a line is too long for RINEX";
            return false;
        }
        for (std::size_t i = 0; i < l.size(); ++i)
            if (static_cast<unsigned char>(l[i]) < 0x20 || static_cast<unsigned char>(l[i]) > 0x7e) {
                why = "the file is not text";
                return false;
            }
        if (lines.size() >= kRinexMaxLines) {
            why = "too many lines for a navigation file";
            return false;
        }
        lines.push_back(l);
        at = nl + 1;
    }
    if (lines.empty() || lines[0].size() < kHeaderLabel || lines[0].find("RINEX VERSION / TYPE", kHeaderLabel) == std::string::npos) {
        why = "no RINEX header";
        return false;
    }
    double version = 0;
    if (!field(lines[0].substr(0, 9), 0, version) || !(version >= kMinVersion && version < kMaxVersion + 1)) {
        why = "no RINEX version in the header";
        return false;
    }
    const int major = static_cast<int>(version);
    const char type = lines[0].size() > 20 ? lines[0][20] : ' ';
    const char system = lines[0].size() > 40 ? lines[0][40] : ' ';
    if (major == 2 && type != 'N') {
        why = "a RINEX 2 file that is not GPS navigation (type N)";
        return false;
    }
    if (major == 3 && (type != 'N' || (system != 'G' && system != 'J' && system != 'M'))) {
        why = "a RINEX 3 file that is not GPS, QZSS or mixed navigation";
        return false;
    }
    if (major != 2 && major != 3) {
        why = "only RINEX 2 and 3 navigation files are read";
        return false;
    }
    std::size_t i = 1;
    while (i < lines.size() && i <= kMaxHeaderLines && lines[i].find("END OF HEADER", kHeaderLabel < lines[i].size() ? kHeaderLabel : lines[i].size()) == std::string::npos)
        ++i;
    if (i >= lines.size() || i > kMaxHeaderLines) {
        why = "the header does not end";
        return false;
    }
    ++i;
    std::size_t records = 0;
    while (i < lines.size()) {
        if (blank(lines[i])) {
            ++i;
            continue;
        }
        if (!startsRecord(lines[i], major)) {
            ++refused;
            ++i;
            continue;
        }
        std::vector<std::string> rec(1, lines[i++]);
        while (i < lines.size() && !blank(lines[i]) && !startsRecord(lines[i], major)) rec.push_back(lines[i++]);
        if (++records > kRinexMaxRecords) {
            why = "too many records";
            out.clear();
            return false;
        }
        Ephemeris e;
        if (readRecord(rec, major, e)) out.push_back(e);
        else ++refused;
    }
    if (skipped) *skipped = refused;
    if (out.empty()) {
        why = "no usable GPS orbit in the file";
        return false;
    }
    return true;
}

std::string formatRinexNav(const std::vector<Ephemeris>& eph, int major) {
    const double kVersion2 = 2.11, kVersion3 = 3.04;
    const double kFitLong = 6;
    char line[kRinexMaxLine];
    std::string out;
    if (major == 2)
        std::snprintf(line, sizeof line, "%9.2f%11s%-20s%-20s%-20s\n", kVersion2, "", "N: GPS NAV DATA", "", "RINEX VERSION / TYPE");
    else
        std::snprintf(line, sizeof line, "%9.2f%11s%-20s%-20s%-20s\n", kVersion3, "", "N: GNSS NAV DATA", "M: MIXED", "RINEX VERSION / TYPE");
    out += line;
    std::snprintf(line, sizeof line, "%-20s%-20s%-20s%-20s\n", "tuiradio-gnss", "", "", "PGM / RUN BY / DATE");
    out += line;
    std::snprintf(line, sizeof line, "%60s%-20s\n", "", "END OF HEADER");
    out += line;
    for (std::size_t k = 0; k < eph.size(); ++k) {
        const Ephemeris& e = eph[k];
        const bool qzss = systemOf(e.prn) == System::Qzss;
        if (!e.valid || (!qzss && systemOf(e.prn) != System::Gps) || (qzss && major == 2)) continue;
        // the clock's epoch as a civil date (GPS time, as RINEX writes it)
        const double gps = e.week * kWeekSeconds + e.toc;
        const long days = static_cast<long>(std::floor((gps + kGpsEpochUnix) / kDaySeconds));
        long secs = static_cast<long>(gps + kGpsEpochUnix - days * kDaySeconds + 0.5);
        int y, m, d;
        civilFromDays(days, y, m, d);
        const int hh = static_cast<int>(secs / 3600), mi = static_cast<int>(secs / 60 % 60), ss = static_cast<int>(secs % 60);
        const std::size_t orbit = major == 2 ? kV2OrbitField : kV3OrbitField;
        if (major == 2)
            std::snprintf(line, sizeof line, "%2d %02d %2d %2d %2d %2d%5.1f%19.12E%19.12E%19.12E\n", e.prn, y % 100, m, d, hh, mi,
                          static_cast<double>(ss), e.af0, e.af1, e.af2);
        else
            std::snprintf(line, sizeof line, "%c%02d %04d %02d %02d %02d %02d %02d%19.12E%19.12E%19.12E\n", qzss ? 'J' : 'G',
                          qzss ? e.prn - kQzssFirst + 1 : e.prn, y, m, d, hh, mi, ss, e.af0, e.af1, e.af2);
        out += line;
        const int n = static_cast<int>(sizeof kUraBounds / sizeof kUraBounds[0]);
        const double ura = e.ura < n ? kUraBounds[e.ura] : 2 * kUraBounds[n - 1];
        const double rows[kOrbitLines][kFieldsPerLine] = {
            {static_cast<double>(e.iode), e.crs, e.deltaN, e.m0},
            {e.cuc, e.e, e.cus, e.sqrtA},
            {e.toe, e.cic, e.omega0, e.cis},
            {e.i0, e.crc, e.omega, e.omegaDot},
            {e.idot, 1, static_cast<double>(e.week), 0},
            {ura, static_cast<double>(e.health), e.tgd, static_cast<double>(e.iodc)},
            {e.toe, e.fitFlag ? kFitLong : kFitHoursNominal, 0, 0}};
        for (int r = 0; r < kOrbitLines; ++r) {
            std::snprintf(line, sizeof line, "%*s%19.12E%19.12E%19.12E%19.12E\n", static_cast<int>(orbit), "", rows[r][0], rows[r][1],
                          rows[r][2], rows[r][3]);
            out += line;
        }
    }
    return out;
}

std::vector<Ephemeris> nearestEphemerides(const std::vector<Ephemeris>& all, int week, double tow) {
    std::map<int, std::pair<double, Ephemeris> > best;
    for (std::size_t i = 0; i < all.size(); ++i) {
        const Ephemeris& e = all[i];
        if (!e.valid || e.health != 0) continue;
        const double dt = std::fabs((e.week - week) * kWeekSeconds + (e.toe - tow));
        if (dt > kNearestReach) continue;
        std::map<int, std::pair<double, Ephemeris> >::iterator it = best.find(e.prn);
        if (it == best.end() || dt < it->second.first) best[e.prn] = std::make_pair(dt, e);
    }
    std::vector<Ephemeris> out;
    for (std::map<int, std::pair<double, Ephemeris> >::iterator it = best.begin(); it != best.end(); ++it)
        out.push_back(it->second.second);
    return out;
}

void mergeEphemerides(std::vector<Ephemeris>& into, const std::vector<Ephemeris>& add) {
    for (std::size_t i = 0; i < add.size(); ++i) {
        bool replaced = false;
        for (std::size_t k = 0; k < into.size(); ++k)
            if (into[k].prn == add[i].prn) {
                into[k] = add[i];
                replaced = true;
            }
        if (!replaced) into.push_back(add[i]);
    }
}

}  // namespace gnss
