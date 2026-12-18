// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/SkySimulator.cpp
//  Layer:  Library libtuiradio-gnss
//
//  What this file does
//  -------------------
//  The synthetic GPS sky (SkySimulator.h).
//
//  How it fits in
//  --------------
//  Tests and the demo band call generate() block after block.
//
//  Contributing
//  ------------
//  The signal of a 1 ms chunk is interpolated linearly between its two
//  ends (the range's curvature over 1 ms is under a micrometre).
// ============================================================================
#include "gnss/SkySimulator.h"

#include <algorithm>
#include <cmath>

#include "gnss/CaCode.h"
#include "gnss/Lnav.h"
#include "gnss/Orbit.h"

namespace gnss {

namespace {

const int kTableBits = 12;
const int kTableSize = 1 << kTableBits;
const double kTwoPi = 2 * 3.14159265358979323846;
const double kPhaseScale = 4294967296.0;
const double kTravelGuess = 0.075;
const int kLightTimeIterations = 4;
const double kMsPerSecond = 1000.0;
const double kDopplerStep = 1e-3;
const double kU8Scale = 127.5;
const double kU8Sigmas = 3.0;
const std::size_t kMaxFrames = 8;
// Constellation shape (GPS-like)
const int kPlanes = 6, kSlots = 4;
const double kInclination = 55.0;
const double kSqrtA = 5153.6;
const double kOmegaDot = -8.2e-9;    // rad/s
const double kDeltaN = 4.5e-9;       // rad/s
const double kIdot = 1.0e-10;        // rad/s
const int kExtraSats = 8;
const double kDeg = 3.14159265358979323846 / 180.0;
const double kToaStep = 4096.0;

struct SineTable {
    std::complex<float> v[kTableSize];
    SineTable() {
        for (int i = 0; i < kTableSize; ++i) {
            double a = kTwoPi * i / kTableSize;
            v[i] = std::complex<float>(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
        }
    }
};
const SineTable& sines() {
    static const SineTable t;
    return t;
}

std::uint32_t toPhase(double cycles) {
    double f = cycles - std::floor(cycles);
    return static_cast<std::uint32_t>(static_cast<std::uint64_t>(f * kPhaseScale) & 0xFFFFFFFFull);
}

void toInertial(const double e[3], double theta, double out[3]) {
    double c = std::cos(theta), s = std::sin(theta);
    out[0] = c * e[0] - s * e[1];
    out[1] = s * e[0] + c * e[1];
    out[2] = e[2];
}

}  // namespace

SimSatellite::SimSatellite() : cn0(45), data(true) {}

SimConfig::SimConfig() : sampleRate(2.048e6), week(2345), tow(302400), ppm(0), noiseSigma(1.0), seed(1), atmosphere(true) {
    receiver.lat = receiver.lon = receiver.height = 0;
    utc.valid = true;
}

SkySimulator::SkySimulator(const SimConfig& c) : c_(c), sample_(0), haveSpare_(false), spare_(0) {
    (void)sines();
    rng_[0] = c.seed * 0x9E3779B97F4A7C15ull + 1;
    rng_[1] = (c.seed + 7) * 0xBF58476D1CE4E5B9ull + 3;
    geodeticToEcef(c.receiver, rx_);
    double n0 = 2 * c.noiseSigma * c.noiseSigma / c.sampleRate;
    for (std::size_t i = 0; i < c.satellites.size(); ++i) {
        Sat s;
        s.s = c.satellites[i];
        s.code = caCode(s.s.eph.prn);
        if (s.code.empty()) continue;
        s.amp = std::sqrt(std::pow(10.0, s.s.cn0 / 10.0) * n0);
        s.cp = s.chipStep = 0;
        s.ms = 0;
        s.phase = s.phaseStep = 0;
        sats_.push_back(s);
    }
}

double SkySimulator::trueTime(long long sample) const {
    return c_.tow + sample / (c_.sampleRate * (1 + c_.ppm * 1e-6));
}

void SkySimulator::signalAt(const Sat& s, double t, double& tsv, double& carrierCycles) const {
    const Ephemeris& e = s.s.eph;
    double rxI[3];
    toInertial(rx_, kEarthRotation * (t - c_.tow), rxI);
    double tau = kTravelGuess, sat[3];
    for (int i = 0; i < kLightTimeIterations; ++i) {
        double tx = t - tau;
        satellitePosition(e, tx, sat);
        double satI[3];
        toInertial(sat, kEarthRotation * (tx - c_.tow), satI);
        double d[3] = {satI[0] - rxI[0], satI[1] - rxI[1], satI[2] - rxI[2]};
        tau = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) / kSpeedOfLight;
    }
    double ion = 0, tro = 0;
    if (c_.atmosphere) {
        double az, el;
        azimuthElevation(rx_, sat, az, el);
        ion = klobuchar(c_.iono, c_.receiver, az, el, t) * kSpeedOfLight;
        tro = troposphere(el, c_.receiver.height);
    }
    double txCode = t - tau - (ion + tro) / kSpeedOfLight;
    tsv = txCode + satelliteClock(e, txCode);
    double tauP = tau + (tro - ion) / kSpeedOfLight;
    double txCar = t - tauP;
    carrierCycles = kL1Hz * (satelliteClock(e, txCar) - tauP - c_.ppm * 1e-6 * (t - c_.tow));
}

bool SkySimulator::truth(int prn, double t, double& range, double& doppler, double& codePhase) const {
    for (std::size_t i = 0; i < sats_.size(); ++i) {
        if (sats_[i].s.eph.prn != prn) continue;
        double tsv, car, tsv2, car2;
        signalAt(sats_[i], t, tsv, car);
        signalAt(sats_[i], t + kDopplerStep, tsv2, car2);
        range = kSpeedOfLight * (t - tsv);
        doppler = (car2 - car) / kDopplerStep;
        double ms = tsv * kMsPerSecond;
        codePhase = (ms - std::floor(ms)) * kCodeLength;
        return true;
    }
    return false;
}

const std::vector<std::uint8_t>& SkySimulator::subframeBits(Sat& s, long index) {
    std::map<long, std::vector<std::uint8_t> >::iterator it = s.frames.find(index);
    if (it != s.frames.end()) return it->second;
    while (s.frames.size() >= kMaxFrames) s.frames.erase(s.frames.begin());
    int id = static_cast<int>(index % 5) + 1;
    int page = static_cast<int>((index / 5) % 25) + 1;
    long towCount = static_cast<long>((index + 1) % static_cast<long>(kWeekSeconds / kSubframeSeconds));
    std::uint32_t w[3][8], words[8];
    LnavSubframe sf;
    if (id <= 3) {
        encodeEphemeris(s.s.eph, w[0], w[1], w[2]);
        lnavFrame(id, towCount, w[id - 1], sf);
    } else {
        int almPrn = 0;
        if (id == 5 && page <= 24) almPrn = page;
        if (id == 4) {
            const int pages[] = {2, 3, 4, 5, 7, 8, 9, 10};
            for (int k = 0; k < 8; ++k)
                if (pages[k] == page) almPrn = 25 + k;
        }
        bool done = false;
        if (id == 4 && page == 18) done = encodeIonoUtc(c_.iono, c_.utc, words);
        if (!done && almPrn) {
            for (std::size_t k = 0; k < c_.almanacSource.size(); ++k)
                if (c_.almanacSource[k].prn == almPrn) {
                    double toa = std::floor(c_.almanacSource[k].toe / kToaStep) * kToaStep;
                    done = encodeAlmanac(almanacOf(c_.almanacSource[k], toa), words);
                }
        }
        if (!done) encodeDummyPage(words);
        lnavFrame(id, towCount, words, sf);
    }
    std::vector<std::uint8_t> bits(kSubframeBits);
    lnavSubframeBits(sf, &bits[0]);
    return s.frames[index] = bits;
}

double SkySimulator::gauss() {
    if (haveSpare_) {
        haveSpare_ = false;
        return spare_;
    }
    std::uint64_t r[2];
    for (int k = 0; k < 2; ++k) {
        std::uint64_t s1 = rng_[0];
        const std::uint64_t s0 = rng_[1];
        rng_[0] = s0;
        s1 ^= s1 << 23;
        rng_[1] = s1 ^ s0 ^ (s1 >> 17) ^ (s0 >> 26);
        r[k] = rng_[1] + s0;
    }
    double u1 = (static_cast<double>(r[0] >> 11) + 1.0) * (1.0 / 9007199254740992.0);
    double u2 = static_cast<double>(r[1] >> 11) * (1.0 / 9007199254740992.0);
    double mag = std::sqrt(-2.0 * std::log(u1));
    spare_ = mag * std::sin(kTwoPi * u2);
    haveSpare_ = true;
    return mag * std::cos(kTwoPi * u2);
}

void SkySimulator::generate(std::complex<float>* out, std::size_t n) {
    std::size_t chunk = static_cast<std::size_t>(c_.sampleRate / kMsPerSecond);
    const std::complex<float>* tab = sines().v;
    std::size_t done = 0;
    float sigma = static_cast<float>(c_.noiseSigma);
    while (done < n) {
        std::size_t m = std::min(chunk, n - done);
        double t0 = trueTime(sample_), t1 = trueTime(sample_ + static_cast<long long>(m));
        std::complex<float>* o = out + done;
        for (std::size_t i = 0; i < m; ++i) {
            float re = static_cast<float>(gauss()) * sigma, im = static_cast<float>(gauss()) * sigma;
            o[i] = std::complex<float>(re, im);
        }
        for (std::size_t k = 0; k < sats_.size(); ++k) {
            Sat& s = sats_[k];
            double tsv0, car0, tsv1, car1;
            signalAt(s, t0, tsv0, car0);
            signalAt(s, t1, tsv1, car1);
            double ms0 = std::floor(tsv0 * kMsPerSecond);
            s.ms = static_cast<long long>(ms0);
            s.cp = (tsv0 * kMsPerSecond - ms0) * kCodeLength;
            s.chipStep = (tsv1 - tsv0) * kChipRate / m;
            s.phase = toPhase(car0);
            s.phaseStep = static_cast<std::uint32_t>(static_cast<long long>(std::floor((car1 - car0) / m * kPhaseScale + 0.5)));
            float amp = static_cast<float>(s.amp);
            long long bitMs = s.ms / kMsPerBit;
            const std::vector<std::uint8_t>* frame = &subframeBits(s, static_cast<long>(bitMs / kSubframeBits));
            float sign = s.s.data && (*frame)[bitMs % kSubframeBits] ? -amp : amp;
            const std::int8_t* code = &s.code[0];
            double cp = s.cp, step = s.chipStep;
            std::uint32_t ph = s.phase, ps = s.phaseStep;
            for (std::size_t i = 0; i < m; ++i) {
                int chip = static_cast<int>(cp);
                o[i] += tab[ph >> (32 - kTableBits)] * (sign * code[chip]);
                ph += ps;
                cp += step;
                if (cp >= kCodeLength) {
                    cp -= kCodeLength;
                    ++s.ms;
                    long long b = s.ms / kMsPerBit;
                    if (b != bitMs) {
                        bitMs = b;
                        frame = &subframeBits(s, static_cast<long>(bitMs / kSubframeBits));
                        sign = s.s.data && (*frame)[bitMs % kSubframeBits] ? -amp : amp;
                    }
                }
            }
        }
        sample_ += static_cast<long long>(m);
        done += m;
    }
}

void SkySimulator::generateU8(std::uint8_t* out, std::size_t n) {
    std::vector<std::complex<float> > buf(n);
    generate(&buf[0], n);
    double k = kU8Scale / (kU8Sigmas * c_.noiseSigma);
    for (std::size_t i = 0; i < n; ++i) {
        double re = buf[i].real() * k + kU8Scale, im = buf[i].imag() * k + kU8Scale;
        out[2 * i] = static_cast<std::uint8_t>(std::max(0.0, std::min(255.0, std::floor(re + 0.5))));
        out[2 * i + 1] = static_cast<std::uint8_t>(std::max(0.0, std::min(255.0, std::floor(im + 0.5))));
    }
}

Ephemeris SkySimulator::quantised(const Ephemeris& e) {
    std::uint32_t w[3][8];
    if (!encodeEphemeris(e, w[0], w[1], w[2])) return Ephemeris();
    LnavSubframe sf[3];
    for (int i = 0; i < 3; ++i) lnavFrame(i + 1, 1, w[i], sf[i]);
    Ephemeris q;
    if (!decodeEphemeris(e.prn, sf, e.week, q)) return Ephemeris();
    return q;
}

std::vector<Ephemeris> SkySimulator::constellation(int week, double toe) {
    std::vector<Ephemeris> all;
    for (int prn = 1; prn <= kPlanes * kSlots + kExtraSats; ++prn) {
        int idx = prn - 1;
        int plane = idx < kPlanes * kSlots ? idx % kPlanes : (idx * 5) % kPlanes;
        int slot = idx < kPlanes * kSlots ? idx / kPlanes : idx - kPlanes * kSlots;
        Ephemeris e;
        e.prn = prn;
        e.week = week;
        e.iodc = e.iode = (prn + 10) & 0xFF;
        e.ura = 0;
        e.health = 0;
        e.toe = e.toc = toe;
        e.sqrtA = kSqrtA + 0.05 * prn;
        e.e = 0.004 + 0.0015 * (prn % 7);
        e.i0 = (kInclination + 0.3 * std::sin(prn * 1.3)) * kDeg;
        e.omega0 = std::remainder((plane * 60.0 + 2.0 * std::sin(prn * 0.7)) * kDeg, 2 * kGpsPi);
        e.m0 = std::remainder((slot * 90.0 + plane * 15.0 + 1.0 + (idx >= kPlanes * kSlots ? 45.0 : 0.0)) * kDeg, 2 * kGpsPi);
        e.omega = (std::fmod(prn * 37.0, 360.0) - 180.0) * kDeg;
        e.omegaDot = kOmegaDot;
        e.deltaN = kDeltaN;
        e.idot = kIdot * (prn % 2 ? 1 : -1);
        e.crs = 40.0 + prn;
        e.crc = 220.0 - prn;
        e.cuc = 4e-6 * std::sin(prn * 1.1);
        e.cus = 6e-6 * std::cos(prn * 0.9);
        e.cic = 1e-7;
        e.cis = -8e-8;
        e.af0 = 2e-5 * std::sin(prn * 2.3);
        e.af1 = 1e-12 * (prn % 3 - 1);
        e.af2 = 0;
        e.tgd = -5.1e-9;
        e.valid = true;
        all.push_back(quantised(e));
    }
    return all;
}

std::vector<SimSatellite> SkySimulator::visible(const std::vector<Ephemeris>& all, const SimConfig& c, int maxCount,
                                                double cn0, double maskDeg) {
    double rx[3];
    geodeticToEcef(c.receiver, rx);
    std::vector<std::pair<double, int> > up;
    for (std::size_t i = 0; i < all.size(); ++i) {
        if (!all[i].valid) continue;
        double p[3], az, el;
        satellitePosition(all[i], c.tow - kTravelGuess, p);
        azimuthElevation(rx, p, az, el);
        if (el >= maskDeg * kDeg) up.push_back(std::make_pair(-el, static_cast<int>(i)));
    }
    std::sort(up.begin(), up.end());
    std::vector<SimSatellite> out;
    for (std::size_t k = 0; k < up.size() && static_cast<int>(out.size()) < maxCount; ++k) {
        SimSatellite s;
        s.eph = all[up[k].second];
        s.cn0 = cn0;
        out.push_back(s);
    }
    return out;
}

Iono SkySimulator::typicalIono() {
    Iono io;
    io.valid = true;
    io.alpha[0] = 1.1176e-8;
    io.alpha[1] = 1.4901e-8;
    io.alpha[2] = -5.9605e-8;
    io.alpha[3] = -1.1921e-7;
    io.beta[0] = 90112;
    io.beta[1] = 0;
    io.beta[2] = -196608;
    io.beta[3] = -65536;
    return io;
}

Almanac SkySimulator::almanacOf(const Ephemeris& e, double toa) {
    Almanac a;
    a.prn = e.prn;
    a.week = e.week;
    a.health = e.health;
    a.e = e.e;
    a.toa = toa;
    a.inclination = e.i0;
    a.omegaDot = e.omegaDot;
    a.sqrtA = e.sqrtA;
    double dt = timeDiff(toa, e.toe);
    a.omega0 = std::remainder(e.omega0 + e.omegaDot * dt, 2 * kGpsPi);
    double n = std::sqrt(kMu / std::pow(e.sqrtA, 6.0)) + e.deltaN;
    a.m0 = std::remainder(e.m0 + n * dt, 2 * kGpsPi);
    a.omega = e.omega;
    a.af0 = e.af0 + e.af1 * timeDiff(toa, e.toc);
    a.af1 = e.af1;
    a.valid = true;
    return a;
}

}  // namespace gnss
