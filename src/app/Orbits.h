// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/app/Orbits.h
//  Layer:  Application (satellite orbits; no drawing, no threads, no clock)
//
//  What this file does
//  -------------------
//  Where satellites are.  Reads orbital elements (TLE / 3LE text, CelesTrak's
//  OMM as CSV or JSON), moves them with SGP4 (SDP4 for periods of 225 min and
//  more: GPS, Molniya, geostationary) and answers what a receiver asks:
//
//      std::vector<app::Satellite> sats;
//      app::OrbitsReport report;
//      std::string error;
//      if (app::readOrbits("starlink.txt", sats, report, error)) {
//          app::Observer me(-23.55, -46.63, 0.76);          // degrees, km
//          app::OrbitState s;
//          if (sats[0].at(unixSeconds, s)) {
//              app::LookAngles a = app::look(me, s);        // azimuth, elevation, range
//              double hz = app::dopplerHz(a, 1992.5e6);
//          }
//          std::vector<app::Pass> p = app::nextPasses(sats[0], me, unixSeconds, 24 * 3600, 10);
//      }
//
//  Times are Unix seconds (UTC, taken as UT1: under 0.9 s apart, at most
//  about 0.4 km on the ground).  SGP4 itself is good to about 1 km at the
//  elements' epoch and 1 to 3 km a day worse; it is not for collisions.
//
//  Sources
//  -------
//  The SGP4 / SDP4 theory: Hoots and Roehrich, Spacetrack Report No. 3
//  (1980), with the corrections of Vallado, Crawford, Hujsak and Kelso,
//  "Revisiting Spacetrack Report #3" (AIAA 2006-6753), WGS-72, "improved"
//  mode.  The pass search (a coarse scan that takes longer steps while the
//  satellite is far below the horizon, then refined) and the use of SGP4 for
//  the Doppler follow esp32-space-observatory's decoders/sgp4_passes.py,
//  Copyright (C) 2026 Keven Crick, GPL-3.0-only.
//
//  How it fits in
//  --------------
//  SkyGlobe shows these satellites.  Files come from the user or a download:
//  untrusted input, bounded here.  A Satellite never changes after init(), so
//  any number of threads may ask it.
//
//  Contributing
//  ------------
//  tests/test_orbits.cpp checks SGP4 against the published verification set;
//  run it after any change to a formula.
// ============================================================================
#ifndef TUIRADIO_APP_ORBITS_H
#define TUIRADIO_APP_ORBITS_H

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace app {

const std::size_t kMaxSatellites = 20000;
const std::size_t kMaxOrbitBytes = 16u << 20;
const std::size_t kMaxSatelliteName = 32;  // bytes
const double kEarthRadiusKm = 6378.137;    // WGS-84, equator

struct Vec3 {
    Vec3() : x(0), y(0), z(0) {}
    Vec3(double a, double b, double c) : x(a), y(b), z(c) {}
    double x, y, z;
};

// Which system a satellite belongs to, guessed from its name.
enum class Constellation {
    Starlink, StarlinkDirect, SiriusXm, Gps, Glonass, Galileo, Beidou, Weather, Station, Amateur, Iridium, Other
};
const int kConstellations = 12;
const char* constellationName(Constellation c);  // "Starlink", "Starlink direct to cell", ...
Constellation constellationOf(const std::string& name);

// Mean elements, as a TLE or an OMM gives them.
struct Elements {
    Elements() : catalog(0), epoch(0), inclination(0), node(0), perigee(0), anomaly(0), eccentricity(0), motion(0), bstar(0) {}
    std::string name;      // safe to show: printable, at most kMaxSatelliteName bytes
    int catalog;           // NORAD number
    double epoch;          // Unix seconds
    double inclination, node, perigee, anomaly;  // degrees
    double eccentricity;
    double motion;         // revolutions a day
    double bstar;          // 1 / earth radii
};

// Where a satellite is, turning with the earth (ECEF).
struct OrbitState {
    OrbitState() : time(0), latitude(0), longitude(0), heightKm(0), sunlit(false) {}
    double time;                 // Unix seconds
    Vec3 position, velocity;     // km, km/s, in the turning frame
    double latitude, longitude;  // degrees, WGS-84, of the point below
    double heightKm;
    bool sunlit;                 // false: in the earth's full shadow
};

class Satellite {
public:
    Satellite();
    // False when the elements describe no orbit (or one below the ground).
    bool init(const Elements& e);
    const Elements& elements() const { return elements_; }
    const std::string& name() const { return elements_.name; }
    Constellation constellation() const { return constellation_; }
    double periodMinutes() const;
    bool deepSpace() const { return deep_.get() != 0; }  // SDP4 in use

    // SGP4: minutes from the epoch -> TEME position (km) and velocity
    // (km/s).  False once the orbit has decayed or the theory fails, and
    // more than kMaxAgeDays from the epoch (kMaxResonantAgeDays for the
    // half-day and one-day orbits: GPS, Molniya, geostationary).
    bool propagate(double minutes, Vec3& position, Vec3& velocity) const;
    // The same at a Unix time, in the turning frame with the point below.
    bool at(double unixSeconds, OrbitState& state) const;
    // The orbit as it lies now: `points` positions over one turn, in the
    // earth-fixed frame of `unixSeconds` (a closed ring; empty on failure).
    std::vector<Vec3> ring(double unixSeconds, int points = 128) const;

    static const double kMaxAgeDays, kMaxResonantAgeDays;

private:
    struct Deep;
    void initDeep(double epochDays1950, double eccSq, double eccRest, double sini, double cosi);
    Elements elements_;
    Constellation constellation_;
    bool valid_, simple_;
    // SGP4's constants, named as in the papers
    double ecco_, inclo_, nodeo_, argpo_, mo_, no_, bstar_;
    double ao_, con41_, x1mth2_, x7thm1_, cc1_, cc4_, cc5_, d2_, d3_, d4_, delmo_, eta_, sinmao_;
    double argpdot_, mdot_, nodedot_, omgcof_, xmcof_, nodecf_, t2cof_, t3cof_, t4cof_, t5cof_, xlcof_, aycof_;
    std::shared_ptr<const Deep> deep_;
};

// ---- Reading elements

struct OrbitsReport {
    OrbitsReport() : read(0), skipped(0), replaced(0), full(false) {}
    std::size_t read;      // satellites given back
    std::size_t skipped;   // malformed lines, rows or records (bad checksum, field out of range ...)
    std::size_t replaced;  // the same satellite again: the newest elements stay
    bool full;             // stopped at kMaxSatellites
};
// The satellites in `text`: TLE, 3LE, OMM CSV or OMM JSON (found out from the
// text).  False with `error` when there are none or the text is too long.
bool parseOrbits(const std::string& text, std::vector<Satellite>& out, OrbitsReport& report, std::string& error);
// The same from a file (a regular file of at most kMaxOrbitBytes).
bool readOrbits(const std::string& path, std::vector<Satellite>& out, OrbitsReport& report, std::string& error);

// ---- Earth, sun, observer

// Greenwich mean sidereal time, radians 0..2 pi (IAU 1982).
double siderealAngle(double unixSeconds);
// Unit vector from the earth to the sun, earth-fixed (about 0.01 degrees).
Vec3 sunDirection(double unixSeconds);
Vec3 geodeticToEcef(double latDeg, double lonDeg, double heightKm);
void ecefToGeodetic(const Vec3& p, double& latDeg, double& lonDeg, double& heightKm);

struct Observer {
    Observer() : latitude(0), longitude(0), heightKm(0) {}
    Observer(double lat, double lon, double km) : latitude(lat), longitude(lon), heightKm(km) {}
    double latitude, longitude;  // degrees
    double heightKm;
};
struct LookAngles {
    LookAngles() : azimuth(0), elevation(0), rangeKm(0), rangeRate(0) {}
    double azimuth, elevation;  // degrees (azimuth from north through east)
    double rangeKm;
    double rangeRate;           // km/s, positive: going away
};
LookAngles look(const Observer& o, const OrbitState& s);
// The Doppler shift of a carrier at `hz` (positive while approaching).
double dopplerHz(const LookAngles& a, double hz);

struct Pass {
    Pass() : rise(0), peak(0), set(0), peakElevation(0), riseAzimuth(0), peakAzimuth(0), setAzimuth(0), risesBefore(false),
             setsAfter(false), sunlit(false) {}
    double rise, peak, set;  // Unix seconds; rise and set are at the lowest elevation asked for
    double peakElevation, riseAzimuth, peakAzimuth, setAzimuth;
    bool risesBefore;  // already up at `from`: rise = from
    bool setsAfter;    // still up at the end: set = the end
    bool sunlit;       // at the peak
};
// The passes above minElevation (degrees) between `from` and from + seconds
// (at most 30 days), in order; at most `most`.  A geostationary satellite in
// view is one pass over the whole time.
std::vector<Pass> nextPasses(const Satellite& s, const Observer& o, double from, double seconds, double minElevation,
                             std::size_t most = 100);

}  // namespace app

#endif
