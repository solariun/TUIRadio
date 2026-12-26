// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_orbits.cpp
//  Layer:  Tests (application: Orbits, SkyGlobe)
//
//  What this file does
//  -------------------
//  Self-checking tests; PASS / FAIL per check, nonzero exit on failure:
//    - SGP4 / SDP4 against the published verification set of Vallado et al.,
//      "Revisiting Spacetrack Report #3" (AIAA 2006-6753): elements from
//      SGP4-VER.TLE and states from tcppver.out as distributed with
//      python-sgp4 (github.com/brandon-rhodes/python-sgp4, sgp4/), nine
//      satellites: near earth, simplified drag, 12 h and 24 h resonance,
//      deep space without resonance, the report's own two cases;
//    - sidereal time and sun against Vallado's textbook examples 3-5, 5-1;
//      geodesy, look angles, Doppler (against differences of the range);
//    - passes against a scan second by second; geostationary; the shadow;
//    - TLE, 3LE, OMM CSV and JSON give the same orbit; malformed and hostile
//      input is skipped, counted and bounded;
//    - the constellation names; the time 10000 satellites take;
//    - SkyGlobe offscreen: sizes from 0 up, the same time the same picture,
//      day and night, names, a click, drag, wheel, a frame's time.
//
//  Contributing
//  ------------
//  Deterministic (no clock but for the timings).  Published values stay as
//  published.  Needs Orbits, SkyGlobe, Json, SafeText and libgraphicx.
// ============================================================================
#include "app/Orbits.h"
#include "app/SkyGlobe.h"
#include "app/SkyModel.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include <sys/stat.h>
#include <unistd.h>

#include <graphicx/testing.h>

using namespace app;

namespace {

int g_failures = 0, g_checks = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    std::fflush(stdout);
}
std::string str(const char* f, double a, double b = 0, double c = 0) {
    char t[200];
    std::snprintf(t, sizeof t, f, a, b, c);
    return t;
}
double seconds() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
double distance(const Vec3& a, const Vec3& b) { return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z)); }

struct Reference {
    const char *line1, *line2;
    double state[3][7];  // minutes, km, km/s
};
const Reference kReference[] = {
    {"1 00005U 58002B   00179.78495062  .00000023  00000-0  28098-4 0  4753",
     "2 00005  34.2682 348.7242 1859667 331.7664  19.3264 10.82419157413667",
     {{0.00000000, 7022.46529266, -1400.08296755, 0.03995155, 1.893841015, 6.405893759, 4.534807250},
      {2160.00000000, 190.19796988, 7746.96653614, 5110.00675412, -6.112325142, 1.527008184, -0.139152358},
      {4320.00000000, -9060.47373569, 4658.70952502, 813.68673153, -2.232832783, -4.110453490, -3.157345433}}},
    {"1 04632U 70093B   04031.91070959 -.00000084  00000-0  10000-3 0  9955",
     "2 04632  11.4628 273.1101 1450506 207.6000 143.9350  1.20231981 44145",
     {{0.00000000, 2334.11450085, -41920.44035349, -0.03867437, 2.826321032, -0.065091664, 0.570936053},
      {-5064.00000000, -32982.56870101, -11125.54996609, -6803.28472771, 0.617446996, -3.379240041, 0.085954707},
      {-4896.00000000, -15129.94694545, -36907.74526221, -3487.56256701, 2.581167187, -1.524204737, 0.504805763}}},
    {"1 06251U 62025E   06176.82412014  .00008885  00000-0  12808-3 0  3985",
     "2 06251  58.0579  54.0425 0030035 139.1568 221.1854 15.56387291  6774",
     {{0.00000000, 3988.31022699, 5498.96657235, 0.90055879, -3.290032738, 2.357652820, 6.496623475},
      {1440.00000000, -2777.14682335, -5663.16031708, -2462.54889123, 4.915493146, 0.123328992, -5.896495091},
      {2880.00000000, 1159.27802897, 5056.60175495, 4353.49418579, -5.968060341, -2.314790406, 4.230722669}}},
    {"1 08195U 75081A   06176.33215444  .00000099  00000-0  11873-3 0   813",
     "2 08195  64.1586 279.0717 6877146 264.7651  20.2257  2.00491383225656",
     {{0.00000000, 2349.89483350, -14785.93811562, 0.02119378, 2.721488096, -3.256811655, 4.498416672},
      {1440.00000000, 2890.80638268, -15446.43952300, 948.77010176, 2.654407490, -2.909344895, 4.486437362},
      {2880.00000000, 3417.20931586, -16038.79510665, 1894.74934058, 2.585515864, -2.596818146, 4.456882556}}},
    {"1 09998U 74033F   05148.79417928 -.00000112  00000-0  00000+0 0  4480",
     "2 09998   9.4958 313.1750 0270971 327.5225  30.8097  1.16186785 45878",
     {{0.00000000, 25532.98947267, -27244.26327953, -1.11572421, 2.410283885, 2.194175683, 0.545888526},
      {-1080.00000000, 37732.45438600, 288.18821054, 4643.87587495, 0.016652226, 3.225184410, 0.371669746},
      {-720.00000000, -8535.81598158, 38171.79073851, 3331.00311285, -3.043839958, -0.644462527, -0.445808894}}},
    {"1 11801U          80230.29629788  .01431103  00000-0  14311-1      13",
     "2 11801  46.7916 230.4354 7318036  47.4722  10.4117  2.28537848    13",
     {{0.00000000, 7473.37102491, 428.94748312, 5828.74846783, 5.107155391, 6.444680305, -0.186133297},
      {720.00000000, 14271.29083858, 24110.44309009, -4725.76320143, -0.320504528, 2.679841539, -2.084054355},
      {1440.00000000, 9787.87836256, 33753.32249667, -15030.79874625, -1.094251553, 0.923589906, -1.522311008}}},
    {"1 28057U 03049A   06177.78615833  .00000060  00000-0  35940-4 0  1836",
     "2 28057  98.4283 247.6961 0000884  88.1964 271.9322 14.35478080140550",
     {{0.00000000, -2715.28237486, -6619.26436889, -0.01341443, -1.008587273, 0.422782003, 7.385272942},
      {1440.00000000, 688.16056594, 4124.87618964, 5794.55994449, 2.810973665, 5.479585563, -4.224866316},
      {2880.00000000, 1788.42334580, 1990.50530957, -6640.59337725, -2.074169091, -6.683381288, -2.562777776}}},
    {"1 28626U 05008A   06176.46683397 -.00000205  00000-0  10000-3 0  2190",
     "2 28626   0.0019 286.9433 0000335  13.7918  55.6504  1.00270176  4891",
     {{0.00000000, 42080.71852213, -2646.86387436, 0.81851294, 0.193105177, 3.068688251, 0.000438449},
      {720.00000000, -42103.20138132, 2291.06228893, -0.13274964, -0.166974816, -3.070104560, -0.000311007},
      {1440.00000000, 42119.96263499, -1925.77567263, -0.19827433, 0.140521206, 3.071541613, 0.000179561}}},
    {"1 88888U          80275.98708465  .00073094  13844-3  66816-4 0    87",
     "2 88888  72.8435 115.9689 0086731  52.6988 110.5714 16.05824518  1058",
     {{0.00000000, 2328.96975262, -5995.22051338, 1719.97297192, 2.912073281, -0.983417956, -7.090816210},
      {720.00000000, 2567.56229695, -6112.50383922, 713.96374435, 2.440245751, 0.098109002, -7.319959258},
      {1440.00000000, 2742.55398832, -6079.67009123, -326.39012649, 1.948497651, 1.211072678, -7.356193131}}},
};

Satellite one(const std::string& text) {
    std::vector<Satellite> s;
    OrbitsReport r;
    std::string error;
    return parseOrbits(text, s, r, error) ? s[0] : Satellite();
}

const double kNoon = 1798286400;  // 2026-12-26 12:00 UTC

Elements circular(int id, const std::string& name, double motion, double inclination, double node, double anomaly) {
    Elements e;
    e.name = name;
    e.catalog = id;
    e.epoch = kNoon;
    e.motion = motion;
    e.inclination = inclination;
    e.node = node;
    e.anomaly = anomaly;
    e.eccentricity = 0.0003;
    e.bstar = 1e-5;
    return e;
}
Satellite made(const Elements& e) {
    Satellite s;
    s.init(e);
    return s;
}
// A geostationary satellite over a longitude.
Satellite stationary(int id, const std::string& name, double lon) {
    Elements e = circular(id, name, 1.0027379, 0.01, 0, 0);
    e.anomaly = std::fmod(siderealAngle(kNoon) * 57.29577951308232 + lon + 720, 360);
    return made(e);
}

void testVerificationSet() {
    double worst = 0, worstSpeed = 0;
    int deep = 0;
    for (std::size_t i = 0; i < sizeof kReference / sizeof kReference[0]; ++i) {
        const Reference& r = kReference[i];
        const Satellite s = one(std::string(r.line1) + "\n" + r.line2 + "\n");
        double off = 0;
        bool ok = true;
        for (int k = 0; k < 3; ++k) {
            const double* v = r.state[k];
            Vec3 p, q;
            ok = ok && s.propagate(v[0], p, q);
            off = std::max(off, distance(p, Vec3(v[1], v[2], v[3])));
            worstSpeed = std::max(worstSpeed, distance(q, Vec3(v[4], v[5], v[6])));
        }
        deep += s.deepSpace();
        worst = std::max(worst, off);
        check(ok && off < 1e-6, "SGP4 verification " + std::string(r.line1).substr(2, 5) + (s.deepSpace() ? " (deep space)" : ""), str("%.1e km off, to %.0f min", off, r.state[2][0]));
    }
    check(worst < 1e-6 && worstSpeed < 1e-8 && deep >= 5, "every reference state", str("worst %.1e km, %.1e km/s", worst, worstSpeed));
}

void testEarthAndSun() {
    // Vallado, Fundamentals of Astrodynamics: example 3-5 (1992-08-20 12:14 UT1).
    const double g = siderealAngle(714312840) * 57.29577951308232;
    check(std::fabs(g - 152.578788) < 1e-5, "sidereal time, example 3-5", str("%.6f degrees", g));
    // Example 5-1 (2006-04-02 00:00): right ascension 11.1409, declination 4.7884 degrees.
    const double t = 1143936000, gs = siderealAngle(t);
    const Vec3 s = sunDirection(t);
    const double ra = std::fmod((std::atan2(s.y, s.x) + gs) * 57.29577951308232 + 360, 360), dec = std::asin(s.z) * 57.29577951308232;
    check(std::fabs(ra - 11.1409) < 0.02 && std::fabs(dec - 4.7884) < 0.02, "sun, example 5-1", str("%.4f, %.4f degrees", ra, dec));
    double worst = 0;
    for (double lat = -89; lat < 90; lat += 7.7)
        for (double h = 0; h < 40000; h = h * 3 + 200) {
            double la, lo, km;
            ecefToGeodetic(geodeticToEcef(lat, 2 * lat, h), la, lo, km);
            worst = std::max(worst, std::max(std::fabs(km - h), 111 * std::max(std::fabs(la - lat), std::fabs(lo - 2 * lat))));
        }
    check(worst < 1e-6, "geodetic there and back", str("%.1e km", worst));
}

void testLook() {
    const Satellite s = made(circular(1, "LOW", 15.2, 53, 40, 10));
    OrbitState a, b, c;
    const double t = kNoon + 1234;
    check(s.at(t, a) && s.at(t - 0.5, b) && s.at(t + 0.5, c), "a state");
    const Vec3 v(c.position.x - b.position.x, c.position.y - b.position.y, c.position.z - b.position.z);
    check(distance(v, a.velocity) < 1e-3, "velocity in the turning frame is the position's change", str("%.1e km/s off", distance(v, a.velocity)));
    const Observer under(a.latitude, a.longitude, 0);
    LookAngles l = look(under, a);
    check(l.elevation > 89.999 && std::fabs(l.rangeKm - a.heightKm) < 1e-3, "straight up over the point below", str("%.4f degrees, %.3f of %.3f km", l.elevation, l.rangeKm, a.heightKm));
    const Observer me(a.latitude - 6, a.longitude + 5, 0.5);
    const double rate = look(me, c).rangeKm - look(me, b).rangeKm;
    l = look(me, a);
    check(std::fabs(rate - l.rangeRate) < 1e-3, "range rate", str("%.4f, differences %.4f km/s", l.rangeRate, rate));
    check(std::fabs(dopplerHz(l, 1992.5e6) + rate / 299792.458 * 1992.5e6) < 10 && dopplerHz(l, 1e9) * l.rangeRate < 0, "Doppler", str("%.0f Hz at 1992.5 MHz", dopplerHz(l, 1992.5e6)));
    // North-west of the observer: azimuth between 270 and 360.
    check(l.azimuth > 270 && l.azimuth < 360, "azimuth from north through east", str("%.1f", l.azimuth));
    // Geostationary from the textbook triangle on a sphere.
    const Satellite g = stationary(2, "GEO", -85);
    OrbitState gs;
    const bool ok = g.at(kNoon, gs);
    check(ok && g.deepSpace() && std::fabs(gs.longitude + 85) < 0.2 && std::fabs(gs.heightKm - 35786) < 60, "geostationary place", str("lon %.2f, %.0f km", gs.longitude, gs.heightKm));
    const double cosine = std::cos(40 * 0.017453292519943295) * std::cos(15 * 0.017453292519943295);
    const double expect = std::atan((cosine - 6378.137 / 42164) / std::sqrt(1 - cosine * cosine)) * 57.29577951308232;
    check(std::fabs(look(Observer(40, -100, 0), gs).elevation - expect) < 0.4, "geostationary elevation", str("%.2f, sphere %.2f", look(Observer(40, -100, 0), gs).elevation, expect));
}

void testPasses() {
    const Observer me(52.1, 5.2, 0.01);
    const double kDay = 86400;
    int right = 0, all = 0, expected = 0;
    double worstTime = 0, worstElevation = 0, took = 0;
    for (int n = 0; n < 6; ++n) {
        const Satellite s = made(circular(10 + n, "P", 15.6 - 0.4 * n, 51.6 + 8 * n, 50 * n, 70 * n));
        const double begin = seconds();
        const std::vector<Pass> p = nextPasses(s, me, kNoon, kDay, 10);
        took += seconds() - begin;
        // second by second
        std::vector<Pass> truth;
        bool up = false;
        for (double t = kNoon; t <= kNoon + kDay; t += 1) {
            OrbitState st;
            s.at(t, st);
            const double e = look(me, st).elevation;
            if (e >= 10 && !up) {
                truth.push_back(Pass());
                truth.back().rise = t;
            }
            if (e >= 10 && e > truth.back().peakElevation) {
                truth.back().peakElevation = e;
                truth.back().peak = t;
            }
            if (e < 10 && up) truth.back().set = t;
            up = e >= 10;
        }
        if (up) truth.back().set = kNoon + kDay;
        expected += static_cast<int>(truth.size());
        all += static_cast<int>(p.size());
        for (std::size_t i = 0; i < p.size() && i < truth.size(); ++i) {
            const double off = std::max(std::fabs(p[i].rise - truth[i].rise), std::fabs(p[i].set - truth[i].set));
            worstTime = std::max(worstTime, off);
            worstElevation = std::max(worstElevation, std::fabs(p[i].peakElevation - truth[i].peakElevation));
            right += off < 1.5;
        }
    }
    check(all == expected && right == expected && expected > 20 && worstElevation < 0.2, "passes over a day against a scan by the second",
          str("%.0f of %.0f", right, expected) + str(", within %.1f s, %.2f degrees; ", worstTime, worstElevation) + str("%.1f ms a satellite", took / 6 * 1e3));
    const std::vector<Pass> g = nextPasses(stationary(3, "GEO", 10), me, kNoon, kDay, 10);
    check(g.size() == 1 && g[0].risesBefore && g[0].setsAfter && g[0].set - g[0].rise == kDay, "geostationary: one pass, all day");
    check(nextPasses(stationary(3, "GEO", 190), me, kNoon, kDay, 0).empty(), "geostationary on the other side: none");
    check(nextPasses(Satellite(), me, kNoon, kDay, 0).empty() && nextPasses(made(circular(1, "P", 15, 60, 0, 0)), me, kNoon, -5, 0).empty(), "no orbit, no time: none");

    // The shadow: a low orbit is dark for about a third of each turn.
    const Satellite s = made(circular(20, "S", 15.5, 30, 0, 0));
    int dark = 0, wrong = 0;
    const int kSteps = 1000;
    for (int i = 0; i < kSteps; ++i) {
        OrbitState st;
        s.at(kNoon + i * 5.6, st);
        const Vec3 sun = sunDirection(st.time);
        const double along = st.position.x * sun.x + st.position.y * sun.y + st.position.z * sun.z;
        dark += !st.sunlit;
        wrong += !st.sunlit && along > 0;
    }
    check(dark > 300 && dark < 420 && wrong == 0, "in the earth's shadow part of the time", str("%.0f of 1000", dark));
}

const char* const kCsvHead = "OBJECT_NAME,OBJECT_ID,EPOCH,MEAN_MOTION,ECCENTRICITY,INCLINATION,RA_OF_ASC_NODE,ARG_OF_PERICENTER,MEAN_ANOMALY,EPHEMERIS_TYPE,"
                             "CLASSIFICATION_TYPE,NORAD_CAT_ID,ELEMENT_SET_NO,REV_AT_EPOCH,BSTAR,MEAN_MOTION_DOT,MEAN_MOTION_DDOT\n";
std::string csvRow(const std::string& name, int id) {
    return name + ",1958-002B,2000-06-27T18:50:19.733568,10.82419157,.1859667,34.2682,348.7242,331.7664,19.3264,0,U," + std::to_string(id) + ",475,41366,.28098E-4,2.3E-7,0\n";
}
std::string jsonRecord(const std::string& name, int id) {
    return "{\"OBJECT_NAME\":\"" + name + "\",\"EPOCH\":\"2000-06-27T18:50:19.733568\",\"MEAN_MOTION\":10.82419157,\"ECCENTRICITY\":\".1859667\",\"INCLINATION\":34.2682,"
           "\"RA_OF_ASC_NODE\":348.7242,\"ARG_OF_PERICENTER\":331.7664,\"MEAN_ANOMALY\":19.3264,\"NORAD_CAT_ID\":" + std::to_string(id) + ",\"BSTAR\":2.8098e-5}";
}

void testReading() {
    const std::string a = kReference[0].line1, b = kReference[0].line2, c = kReference[1].line1, d = kReference[1].line2;
    std::vector<Satellite> s;
    OrbitsReport r;
    std::string error;
    check(parseOrbits("0 VANGUARD 1\r\n" + a + "\r\n" + b + "\r\nDELTA 1 DEB\n" + c + "\n" + d + "\n", s, r, error) && s.size() == 2 && r.skipped == 0 &&
              s[0].name() == "VANGUARD 1" && s[1].name() == "DELTA 1 DEB" && s[1].elements().catalog == 4632,
          "3LE, with and without the 0, both line ends");
    Vec3 p, q, v;
    s[0].propagate(1000, p, v);
    const Satellite csv = one(kCsvHead + csvRow("\"VANGUARD, 1\"", 5)), json = one("[" + jsonRecord("VANGUARD \\u0031", 5) + "]");
    csv.propagate(1000, q, v);
    const double byCsv = distance(p, q);
    json.propagate(1000, q, v);
    check(csv.name() == "VANGUARD, 1" && byCsv < 0.001, "OMM CSV gives the TLE's orbit", str("%.1e km", byCsv));
    check(json.name() == "VANGUARD 1" && distance(p, q) < 0.001, "OMM JSON gives the TLE's orbit", str("%.1e km", distance(p, q)));

    std::string bad = a;
    bad[30] = bad[30] == '1' ? '2' : '1';
    check(!parseOrbits(bad + "\n" + b + "\n", s, r, error) && r.skipped > 0 && !error.empty(), "a wrong checksum is refused");
    check(parseOrbits("X\n" + bad + "\n" + b + "\nY\n" + c + "\n" + d + "\n", s, r, error) && s.size() == 1 && s[0].name() == "Y" && r.skipped > 0, "the next satellite is still read");
    check(!parseOrbits(a + "\n" + d + "\n", s, r, error), "lines of two satellites do not make one");
    check(parseOrbits(a + "\n" + b + "\n" + a + "\n" + b + "\n", s, r, error) && s.size() == 1 && r.replaced == 1, "the same satellite twice is one");
    const std::string evil = one(std::string("\x1b[2J\x07 E\xc2\x9bVIL\xff ") + std::string(300, 'x') + "\n" + a + "\n" + b + "\n").name();
    bool clean = !evil.empty() && evil.size() <= kMaxSatelliteName;
    for (std::size_t i = 0; i < evil.size(); ++i) clean = clean && evil[i] >= ' ' && evil[i] < 127;
    check(clean, "names are safe for a terminal", evil);
    const char* const kBroken[] = {"", "\n\n", "[", "[{", "{}", "[{\"OBJECT_NAME\":\"", "1 ", "2 ", "1 \n2 \n", "OBJECT_NAME,MEAN_MOTION\nx,1\n"};
    int refused = 0;
    for (std::size_t i = 0; i < sizeof kBroken / sizeof kBroken[0]; ++i) refused += !parseOrbits(kBroken[i], s, r, error) && s.empty() && !error.empty();
    check(refused == 10, "empty and cut short: refused with a reason");
    const char* const kFields[] = {"nan", "inf", "0x10", "1e999", "-1", "", "10.8 1"};
    refused = 0;
    for (int i = 0; i < 7; ++i) {
        std::string row = csvRow("N", 5);
        row.replace(row.find("10.82419157"), 11, kFields[i]);
        refused += !parseOrbits(kCsvHead + row, s, r, error) && r.skipped == 1;
    }
    check(refused == 7, "numbers that are none, or out of range");

    std::string many = "[";
    for (std::size_t i = 0; i < kMaxSatellites + 5; ++i) many += (i ? "," : "") + jsonRecord("S", static_cast<int>(i + 1));
    double begin = seconds();
    check(parseOrbits(many + "]", s, r, error) && s.size() == kMaxSatellites && r.full, "at most 20000", str("read in %.0f ms", (seconds() - begin) * 1e3));
    check(!parseOrbits(std::string(kMaxOrbitBytes + 1, ' '), s, r, error), "at most 16 MB");

    // Damaged text of every kind: never a crash, never an unusable satellite.
    unsigned x = 1;
    int read = 0, usable = 0;
    const std::string good[] = {"0 A\n" + a + "\n" + b + "\n" + c + "\n" + d + "\n", kCsvHead + csvRow("A", 5) + csvRow("B", 6), "[" + jsonRecord("A", 5) + "," + jsonRecord("B", 6) + "]"};
    for (int i = 0; i < 6000; ++i) {
        std::string t = good[i % 3];
        for (int k = 0; k < 1 + i % 5; ++k) {
            x = x * 1664525 + 1013904223;
            const std::size_t at = (x >> 8) % t.size();
            if (x & 0x40) t.erase(at, 1 + (x >> 20) % 9);
            else t[at] = static_cast<char>(x >> 24);
            if (t.empty()) t = " ";
        }
        parseOrbits(t, s, r, error);
        for (std::size_t k = 0; k < s.size(); ++k) {
            OrbitState st;
            ++read;
            usable += !s[k].at(s[k].elements().epoch + 5000, st) || std::isfinite(st.position.x + st.latitude + st.heightKm + st.velocity.z);
        }
    }
    check(read > 1000 && usable == read, "6000 damaged lists", str("%.0f satellites read, all with finite places or none", read));

    char dir[] = "/tmp/test_orbits_XXXXXX";
    if (!mkdtemp(dir)) {
        check(false, "a temporary directory");
        return;
    }
    const std::string file = std::string(dir) + "/a.txt", pipe = std::string(dir) + "/pipe";
    if (std::FILE* f = std::fopen(file.c_str(), "w")) {
        std::fputs((a + "\n" + b + "\n").c_str(), f);
        std::fclose(f);
    }
    check(readOrbits(file, s, r, error) && s.size() == 1, "from a file");
    check(!readOrbits(dir, s, r, error) && !readOrbits(file + "x", s, r, error) && mkfifo(pipe.c_str(), 0600) == 0 && !readOrbits(pipe, s, r, error), "not from a folder, nothing or a FIFO", error);
    unlink(file.c_str());
    unlink(pipe.c_str());
    rmdir(dir);
}

void testNames() {
    struct {
        const char* name;
        Constellation c;
    } const kNames[] = {{"STARLINK-1008", Constellation::Starlink}, {"STARLINK-11072 [DTC]", Constellation::StarlinkDirect}, {"SXM-9", Constellation::SiriusXm},
                        {"XM-5", Constellation::SiriusXm}, {"SIRIUS XM-6", Constellation::SiriusXm}, {"GPS BIIF-3  (PRN 24)", Constellation::Gps}, {"NAVSTAR 81 (USA 319)", Constellation::Gps},
                        {"COSMOS 2456 (GLONASS-M)", Constellation::Glonass}, {"GSAT0210 (GALILEO 13)", Constellation::Galileo}, {"BEIDOU-3 M1 (C19)", Constellation::Beidou},
                        {"NOAA 20 (JPSS-1)", Constellation::Weather}, {"METEOR-M2 3", Constellation::Weather}, {"ISS (ZARYA)", Constellation::Station}, {"CSS (TIANHE)", Constellation::Station},
                        {"OSCAR 7 (AO-7)", Constellation::Amateur}, {"IRIDIUM 106", Constellation::Iridium}, {"COSMOS 2251 DEB", Constellation::Other}, {"", Constellation::Other}};
    std::string wrong;
    for (std::size_t i = 0; i < sizeof kNames / sizeof kNames[0]; ++i)
        if (constellationOf(kNames[i].name) != kNames[i].c) wrong += std::string(kNames[i].name) + " -> " + constellationName(constellationOf(kNames[i].name)) + "; ";
    check(wrong.empty(), "constellations from names", wrong);
}

void testSpeed() {
    std::vector<Satellite> all;
    for (int i = 0; i < 10000; ++i) all.push_back(made(i % 20 ? circular(i, "S", 15.06, 53, i % 360, i * 7 % 360) : circular(i, "D", 2.0056, 55, i % 360, i * 7 % 360)));
    const Observer me(40, -75, 0);
    double begin = seconds(), sum = 0;
    int good = 0;
    for (std::size_t i = 0; i < all.size(); ++i) {
        OrbitState s;
        if (!all[i].at(kNoon + 4000, s)) continue;
        sum += look(me, s).elevation;
        ++good;
    }
    const double ms = (seconds() - begin) * 1e3;
    check(good == 10000 && std::isfinite(sum) && ms < 500, "10000 satellites (500 deep space), place and look angles", str("%.1f ms", ms));
}

// ---------------------------------------------------------------- globe --

std::vector<GlobeSatellite> globeSatellites(double t, const Observer& me, std::vector<GlobeOrbit>* orbits) {
    std::vector<GlobeSatellite> out;
    for (int i = 0; i < 500; ++i) {
        const Satellite s = i == 0 ? stationary(1, "SXM-9", -85) : made(circular(i + 1, "STARLINK-" + std::to_string(i), 15.06, 53, i % 20 * 18, std::fmod(i / 20 * 14.4 + i % 20 * 7, 360)));
        GlobeSatellite g;
        g.id = i + 1;
        g.name = s.name();
        g.constellation = s.constellation();
        if (!s.at(t, g.state)) continue;
        g.elevation = look(me, g.state).elevation;
        if (orbits && orbits->size() < 10 && g.elevation > 0) {
            GlobeOrbit o;
            o.constellation = g.constellation;
            o.time = t;
            o.ring = s.ring(t);
            orbits->push_back(o);
        }
        out.push_back(g);
    }
    return out;
}
bool same(const gfx::Image& a, const gfx::Image& b) {
    if (a.width() != b.width() || a.height() != b.height()) return false;
    for (int y = 0; y < a.height(); ++y)
        for (int x = 0; x < a.width(); ++x)
            if (a.get(x, y).r != b.get(x, y).r || a.get(x, y).g != b.get(x, y).g || a.get(x, y).b != b.get(x, y).b) return false;
    return true;
}

void testGlobe() {
    const Observer me(40.7, -74, 0);
    std::vector<GlobeOrbit> orbits;
    const std::vector<GlobeSatellite> sats = globeSatellites(kNoon, me, &orbits);
    check(sats.size() == 500 && orbits.size() == 10, "500 satellites and 10 orbits to show");
    gfx::ui::App app;
    SkyGlobe globe;
    app.setLayout(globe.layout());
    // A square island, 40 degrees wide, on the equator.
    std::vector<gfx::ui::MapView::Line> map(1);
    const double corners[][2] = {{-20, -80}, {20, -80}, {20, -40}, {-20, -40}, {-20, -80}};
    for (int i = 0; i < 5; ++i) map[0].points.push_back(gfx::ui::MapView::Point(corners[i][0], corners[i][1]));
    globe.setMapLines(map);
    globe.setObserver(me.latitude, me.longitude, "HOME");
    globe.setSatellites(sats);
    globe.setOrbits(orbits);
    globe.setCenter(10, -65);
    gfx::ui::TestScreen screen(app, 100, 40);
    app.onUnhandled = [&](const gfx::ui::Event& e) { globe.handle(e); };

    const int kSizes[][2] = {{1, 1}, {2, 1}, {1, 9}, {7, 3}, {30, 1}, {400, 3}, {300, 120}};
    for (int i = 0; i < 7; ++i) {
        screen.resize(kSizes[i][0], kSizes[i][1]);
        globe.heard(1, kNoon);
        globe.update(kNoon + 1);
        screen.frame();
    }
    globe.view.bounds = gfx::Rect();
    globe.update(kNoon + 1);
    check(globe.view.image.empty(), "sizes from nothing to 300 x 120");
    screen.resize(100, 40);
    globe.setCenter(10, -65);
    globe.setSpin(0);
    globe.update(kNoon);
    screen.frame();

    // Island and sea by day: green over blue, blue over green.
    const gfx::Image& im = globe.view.image;
    const int cx = im.width() / 2, cy = im.height() / 2;
    int green = 0, blue = 0;
    for (int y = -6; y <= 6; ++y)
        for (int x = -6; x <= 6; ++x) {
            green += im.get(cx + x, cy + 8 + y).g > im.get(cx + x, cy + 8 + y).b;
            blue += im.get(cx + 32 + x, cy + 8 + y).b > im.get(cx + 32 + x, cy + 8 + y).g;
        }
    check(green > 120 && blue > 120, "land and sea", str("%.0f and %.0f of 169 dots", green, blue));
    check(screen.contains("SXM-9") && screen.contains("HOME"), "names");
    const gfx::Image first = globe.view.image;
    globe.update(kNoon + 5);
    const bool moved = !same(first, globe.view.image);
    globe.update(kNoon);
    check(moved && same(first, globe.view.image), "the same time gives the same picture, another time another");
    globe.heard(1, kNoon - 1);
    globe.update(kNoon);
    check(!same(first, globe.view.image), "a satellite heard shows");
    globe.update(kNoon + SkyGlobe::kHeardSeconds);
    globe.update(kNoon);

    // Midnight on the island: darker than noon.
    long day = 0, night = 0;
    for (int half = 0; half < 2; ++half) {
        globe.setSatellites(std::vector<GlobeSatellite>());
        globe.setOrbits(std::vector<GlobeOrbit>());
        globe.update(kNoon + (half ? 16 : 4) * 3600.0);  // 16 UTC, 4 UTC at 60 degrees west: noon, midnight
        for (int y = -10; y <= 10; ++y)
            for (int x = -10; x <= 10; ++x) (half ? night : day) += globe.view.image.get(cx + x, cy + y).g;
    }
    check(day > 2 * night && night > 0, "the night side is dark", str("%.0f by day, %.0f by night", static_cast<double>(day), static_cast<double>(night)));
    globe.setSatellites(sats);
    globe.setOrbits(orbits);
    globe.update(kNoon);
    screen.frame();

    int clicked = 0;
    globe.onSelect = [&](int id) { clicked = id; };
    double x = 0, y = 0;
    const bool shown = globe.cellOf(1, x, y);
    screen.click(static_cast<int>(x), static_cast<int>(y));
    check(shown && clicked == 1 && globe.selected() == 1, "a click on a satellite selects it");
    clicked = 0;
    globe.select(0);
    globe.update(kNoon);
    screen.frame();
    screen.clickText("SXM-9");
    check(clicked == 1, "a click on its name too");
    const double lon = globe.centerLon(kNoon), lat = globe.centerLat(), zoom = globe.zoom();
    clicked = 0;
    screen.drag(50, 20, 40, 25);
    check(globe.centerLon(kNoon) > lon + 5 && globe.centerLat() > lat + 5 && clicked == 0, "drag turns the globe", str("%.1f, %.1f degrees", globe.centerLon(kNoon) - lon, globe.centerLat() - lat));
    screen.wheel(50, 20, true);
    const double closer = globe.zoom();
    for (int i = 0; i < 99; ++i) screen.wheel(50, 20, false);
    check(closer > zoom && globe.zoom() == kGlobeMinZoom, "the wheel zooms, within limits");
    globe.setZoom(1);
    globe.setCenter(10, -65);
    globe.setSpin(3);
    const double before = globe.centerLon(kNoon);
    check(std::fabs(before - globe.centerLon(kNoon + 10) - 30) < 1e-6, "the clock turns it", str("%.1f degrees in 10 s", before - globe.centerLon(kNoon + 10)));

    const int kFrames = 60;
    double begin = seconds();
    for (int i = 0; i < kFrames; ++i) {
        globe.heard(1, kNoon);
        globe.update(kNoon + i / 30.0);
        screen.frame();
    }
    const double ms = (seconds() - begin) * 1e3 / kFrames;
    check(ms < 8, "a frame at 100 x 40 with 500 satellites", str("%.2f ms, drawing the screen included", ms));
}

}  // namespace

// The fetch, with a curl of our own first found in the second folder of PATH
// (posix_spawnp tries each): the arguments, the file, the refusals.
void testFetch() {
    char dir[] = "/tmp/tuiradio-sky-XXXXXX";
    if (!mkdtemp(dir)) return check(false, "fetch: a folder");
    const std::string d = dir, bin = d + "/bin", curl = bin + "/curl", said = d + "/args", orbits = d + "/satellites.tle";
    mkdir(bin.c_str(), 0700);
    setenv("TUIRADIO_CONFIG", dir, 1);
    const std::string path = std::getenv("PATH") ? std::getenv("PATH") : "";
    setenv("PATH", (d + "/none:" + bin + ":/usr/bin:/bin").c_str(), 1);
    const auto script = [&](const std::string& body) {
        if (FILE* f = std::fopen(curl.c_str(), "w")) {
            std::fprintf(f, "#!/bin/sh\nprintf '%%s\\n' \"$@\" > '%s'\n%s\n", said.c_str(), body.c_str());
            std::fclose(f);
        }
        chmod(curl.c_str(), 0700);
    };
    const auto finish = [](app::SkyModel& m) {
        std::string text;
        for (int i = 0; i < 100 && !m.poll(text); ++i) usleep(50000);
        return text;
    };
    std::string why;
    {
        app::SkyModel m;
        script("exit 22");
        check(m.fetch(why), "fetch: curl found in the second folder of PATH", why);
        check(!m.fetch(why), "fetch: not twice at once", why);
        check(finish(m).find("no orbits received") != std::string::npos && access(orbits.c_str(), F_OK) != 0 && access((orbits + ".part").c_str(), F_OK) != 0,
              "fetch: refused by the server: said, nothing left behind");
        check(!m.fetch(why) && why.find("asked a moment ago") != std::string::npos, "fetch: a busy server is not asked again at once", why);
    }
    script(std::string("printf '%s\\n%s\\n%s\\n' 'TEST 1' '") + kReference[0].line1 + "' '" + kReference[0].line2 + "'");
    {
        app::SkyModel m;
        check(m.fetch(why), "fetch: started", why);
        const std::string text = finish(m);
        struct stat st;
        check(text.find("orbits of 1 satellite") != std::string::npos && m.state().satellites == 1 && stat(orbits.c_str(), &st) == 0 && (st.st_mode & 0777) == 0600,
              "fetch: received, loaded, private to the user", text);
        std::string args;
        if (FILE* f = std::fopen(said.c_str(), "r")) {
            char line[512];
            while (std::fgets(line, sizeof line, f)) args += line;
            std::fclose(f);
        }
        check(args.compare(0, 3, "-q\n") == 0 && args.find("--proto\n=https\n") != std::string::npos && args.find("http://") == std::string::npos,
              "fetch: no ~/.curlrc, https only");
    }
    {
        app::SkyModel m;
        check(!m.fetch(why) && why.find("less than 2 hours") != std::string::npos, "fetch: fresh orbits are not fetched again", why);
    }
    setenv("PATH", path.c_str(), 1);
    unsetenv("TUIRADIO_CONFIG");
    unlink(curl.c_str());
    unlink(said.c_str());
    unlink(orbits.c_str());
    rmdir(bin.c_str());
    rmdir(dir);
}

// A file made to be slow: half-day resonant orbits ten years old, each worked
// out from its epoch every second.
void testOldResonant() {
    const int kCount = 300;
    const double kDay = 86400;
    std::string text;
    for (int i = 0; i < kCount; ++i) {
        char a[80], b[80];
        std::snprintf(a, sizeof a, "1 %05dU 17001A   17001.00000000  .00000000  00000-0  00000-0 0  999", 10000 + i);
        std::snprintf(b, sizeof b, "2 %05d  63.4000 %8.4f 7000000 270.0000  10.0000  2.00560000    1", 10000 + i, static_cast<double>(i));
        for (int k = 0; k < 2; ++k) {
            const char* line = k ? b : a;
            int sum = 0;
            for (const char* p = line; *p; ++p) sum += *p >= '0' && *p <= '9' ? *p - '0' : *p == '-' ? 1 : 0;
            text += std::string(line) + static_cast<char>('0' + sum % 10) + "\n";
        }
    }
    std::vector<app::Satellite> s;
    app::OrbitsReport r;
    std::string error;
    app::parseOrbits(text, s, r, error);
    app::OrbitState state;
    const double from = seconds();
    std::size_t placed = 0;
    for (std::size_t i = 0; i < s.size(); ++i) placed += s[i].at(s[i].elements().epoch + 3600 * kDay, state);
    const double took = seconds() - from;
    check(s.size() == static_cast<std::size_t>(kCount) && placed == 0 && took < 0.02, "resonant orbits ten years old: refused, not integrated for a second",
          str("%.4f s, %.0f read", took, static_cast<double>(s.size())));
    check(!s.empty() && s[0].at(s[0].elements().epoch + 30 * kDay, state), "and a month old: placed");
}

int main() {
    testVerificationSet();
    testEarthAndSun();
    testLook();
    testPasses();
    testReading();
    testNames();
    testSpeed();
    testGlobe();
    testFetch();
    testOldResonant();
    std::printf("%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
