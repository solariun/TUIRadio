// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/SkySimulator.h
//  Layer:  Library libtuiradio-gnss (public header)
//
//  What this file does
//  -------------------
//  A synthetic GPS sky as complex baseband samples, with a known truth
//  (spec D67): for a receiver at a chosen place and GPS time, each chosen
//  satellite's C/A code, navigation data (subframes 1-5 with parity,
//  almanac pages, ionosphere and UTC page) and carrier, delayed by the true
//  geometry (light time computed in an inertial frame), the satellite
//  clock, the ionosphere (group delay on the code, advance on the carrier)
//  and the troposphere, at a chosen C/N0, with the receiver's oscillator
//  off by a chosen ppm (carrier and sample clock both), plus white noise.
//
//      gnss::SimConfig c;
//      c.receiver = {lat, lon, h};  c.week = 2345;  c.tow = 302400;
//      c.satellites = gnss::SkySimulator::visible(gnss::SkySimulator::constellation(c.week, toe), c, 8);
//      gnss::SkySimulator sky(c);
//      sky.generate(buffer, n);     // again and again: a continuous stream
//
//  How it fits in
//  --------------
//  The tests (tests/test_gnss*.cpp) prove the receiver against it; the demo
//  band uses it for a GNSS sky without an antenna.
//
//  Contributing
//  ------------
//  Every random draw goes through the seeded xorshift here (the same
//  numbers on every machine).  The geometry path is deliberately not the
//  receiver's (inertial frame here, Earth-rotation correction there).
// ============================================================================
#ifndef TUIRADIO_GNSS_SKYSIMULATOR_H
#define TUIRADIO_GNSS_SKYSIMULATOR_H

#include <complex>
#include <cstdint>
#include <map>
#include <vector>

#include "gnss/Gnss.h"

namespace gnss {

struct SimSatellite {
    SimSatellite();
    Ephemeris eph;
    double cn0;   // dB-Hz
    bool data;    // navigation data on (off: a pure pilot, for tests)
};

struct SimConfig {
    SimConfig();
    double sampleRate;
    Geodetic receiver;
    int week;
    double tow;           // true GPS time of the first sample
    double ppm;           // receiver oscillator error (positive: fast)
    double noiseSigma;    // per I and Q
    std::uint64_t seed;
    bool atmosphere;
    Iono iono;
    Utc utc;
    std::vector<SimSatellite> satellites;
    std::vector<Ephemeris> almanacSource;  // the whole constellation, for the almanac pages
};

class SkySimulator {
public:
    explicit SkySimulator(const SimConfig& c);
    // The next n samples of the stream.
    void generate(std::complex<float>* out, std::size_t n);
    // As unsigned bytes (RTL-SDR's .cu8), scaled so 3 sigma of noise is +-127.
    void generateU8(std::uint8_t* out, std::size_t n);
    long long samples() const { return sample_; }
    double trueTime(long long sample) const;
    const SimConfig& config() const { return c_; }
    // The truth for a satellite at true reception time t: pseudo-range
    // (geometric + clocks + atmosphere), Doppler (Hz), code phase (chips).
    bool truth(int prn, double t, double& range, double& doppler, double& codePhase) const;

    // A 32-satellite constellation of six planes (orbits like GPS's),
    // quantised to what the message can carry, reference time toe.
    static std::vector<Ephemeris> constellation(int week, double toe);
    // The ephemeris as the message carries it (encoded and decoded).
    static Ephemeris quantised(const Ephemeris& e);
    // Up to maxCount satellites above maskDeg at the config's time and place,
    // highest first, each at cn0 dB-Hz.
    static std::vector<SimSatellite> visible(const std::vector<Ephemeris>& all, const SimConfig& c, int maxCount,
                                             double cn0, double maskDeg = 10);
    // Ionosphere coefficients like a quiet day's broadcast.
    static Iono typicalIono();
    // The almanac the message carries for an ephemeris (reference toa).
    static Almanac almanacOf(const Ephemeris& e, double toa);

private:
    struct Sat {
        SimSatellite s;
        std::vector<std::int8_t> code;
        double amp;
        std::map<long, std::vector<std::uint8_t> > frames;  // subframe index -> 300 bits
        // per-chunk state
        double cp;           // chips
        long long ms;        // code epoch counter (satellite time / 1 ms)
        double chipStep;     // chips per sample
        std::uint32_t phase, phaseStep;
    };
    void signalAt(const Sat& s, double t, double& tsv, double& carrierCycles) const;
    const std::vector<std::uint8_t>& subframeBits(Sat& s, long index);
    double gauss();

    SimConfig c_;
    std::vector<Sat> sats_;
    long long sample_;
    std::uint64_t rng_[2];
    bool haveSpare_;
    double spare_;
    double rx_[3];
};

}  // namespace gnss

#endif
