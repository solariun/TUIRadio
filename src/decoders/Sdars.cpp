// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/decoders/Sdars.cpp
//  Layer:  Library libtuiradio-decoders
//
//  How it works
//  ------------
//  1. The block is cut into snapshots of 8192 samples (1.07 ms); narrow
//     steady lines (the stick's DC, spurs) are taken out of their spectra.
//  2. Per carrier: shifted to zero and filtered in the spectrum, back to
//     time at twice the rate.  The envelope's power at the symbol rate
//     against the rates beside it is the symbol line.
//  3. The phases of that line in all snapshots give one symbol clock; the
//     signal is read at its instants, and the spectrum of the fourth power
//     of the symbols gives the fourth line and the offset.
//  4. If found: the constellation is turned upright and the MER taken; then
//     2 and 3 again with random phases (the control).
//
//  Method after esp32-space-observatory's sdars.py, Copyright (C) 2026 Keven
//  Crick, GPL-3.0-only (see Sdars.h).
// ============================================================================
#include "Sdars.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace dec {
namespace sdars {

namespace {

const double kPi = 3.14159265358979323846;
const int kSnapshot = 8192, kLarge = 2 * kSnapshot;
const double kFine = 2 * kRate;                    // after the inverse transform
const int kSteadyReach = 150, kSteadyStep = 30;    // bins
const float kSteadyTimes = 5;
const double kEnvelopeShare = 0.55;                // half the width kept for the symbol line, of the occupied one
const int kSideNear = 4, kSideFar = 24;            // bins beside the symbol line
const double kMostPpm = 60;                        // symbol clock error looked for
const double kMostOffset = 120e3;                  // carrier offset looked for (50 ppm)
const double kRecentre = 0.004;                    // of the symbol rate: further off, a second look
const int kEdgeSymbols = 2;
const float kPeakLimit = 1.5f;
const std::size_t kMostPoints = 512;
const int kShape = 24;                             // bins each side in fourthShape

float power(Cf a) { return a.real() * a.real() + a.imag() * a.imag(); }
std::complex<double> rotor(double turns) {
    const double a = 2 * kPi * (turns - std::floor(turns));
    return std::complex<double>(std::cos(a), std::sin(a));
}
double median(std::vector<float> v) {
    if (v.empty()) return 0;
    std::nth_element(v.begin(), v.begin() + static_cast<long>(v.size() / 2), v.end());
    return v[v.size() / 2];
}
// The mean of exponentially distributed powers, each an average of `n`, from
// their median.
double meanOf(const std::vector<float>& v, int n) { return std::max(1e-30, median(v) / (n > 1 ? 1 - 1 / (3.0 * n) : std::log(2.0))); }

double rootRaisedCosine(double f, double symbolRate, double rolloff) {
    const double a = std::fabs(f) / symbolRate, low = (1 - rolloff) / 2, high = (1 + rolloff) / 2;
    return a <= low ? 1 : a >= high ? 0 : std::cos(kPi / 2 * (a - low) / rolloff);
}

// The value between samples (four-point cubic).
Cf between(const std::vector<Cf>& z, double at) {
    const long i = static_cast<long>(std::floor(at));
    if (i < 1 || i + 2 >= static_cast<long>(z.size())) return Cf();
    const float f = static_cast<float>(at - static_cast<double>(i));
    const Cf a = z[i - 1], b = z[i], c = z[i + 1], d = z[i + 2];
    const float wa = -f * (f - 1) * (f - 2) / 6, wb = (f + 1) * (f - 1) * (f - 2) / 2, wc = -(f + 1) * f * (f - 2) / 2, wd = (f + 1) * f * (f - 1) / 6;
    return a * wa + b * wb + c * wc + d * wd;
}

}  // namespace

const std::size_t Analyser::kMinSamples = 4 * kSnapshot;

const std::vector<Carrier>& carriers() {
    // Published band plan as sdars.py lists it.
    static const Carrier kList[] = {{"Sirius TDM 1", 2322.293e6, 3.7584e6, 0.10}, {"Sirius TDM 2", 2330.207e6, 3.7584e6, 0.10},
                                    {"XM 1A", 2333.465e6, 1.64e6, 0.15},          {"XM 2A", 2335.305e6, 1.64e6, 0.15},
                                    {"XM 2B", 2342.205e6, 1.64e6, 0.15},          {"XM 1B", 2344.045e6, 1.64e6, 0.15}};
    static const std::vector<Carrier> all(kList, kList + sizeof kList / sizeof kList[0]);
    return all;
}

Analyser::Analyser() : small_(kSnapshot), large_(kLarge), snapshots_(0) {}

// Zeroes the bins of narrow lines: far over the median around them.
void Analyser::removeSteady() {
    std::vector<float> p(kSnapshot, 0.f), around(2 * kSteadyReach);
    for (std::size_t i = 0; i < spectra_.size(); ++i) p[i % kSnapshot] += power(spectra_[i]);
    std::vector<bool> steady(kSnapshot, false);
    for (int at = 0; at < kSnapshot; at += kSteadyStep) {
        for (int k = 0; k < 2 * kSteadyReach; ++k) around[k] = p[(at + k - kSteadyReach + kSnapshot) % kSnapshot];
        const double limit = kSteadyTimes * median(around);
        for (int k = at; k < std::min(kSnapshot, at + kSteadyStep); ++k) steady[k] = p[k] > limit;
    }
    for (std::size_t i = 0; i < spectra_.size(); ++i)
        if (steady[i % kSnapshot]) spectra_[i] = Cf();
}

// One snapshot's carrier at zero, filtered, at kFine.  rest: Hz it is still
// off (less than a bin).
void Analyser::baseband(const Cf* spectrum, double offsetHz, double symbolRate, double rolloff, bool matched, std::vector<Cf>& out, double& rest) const {
    const double bin = kRate / kSnapshot;
    const int shift = static_cast<int>(std::floor(offsetHz / bin + 0.5));
    rest = offsetHz - shift * bin;
    out.assign(kLarge, Cf());
    const double reach = symbolRate * (1 + rolloff) * (matched ? 0.5 : kEnvelopeShare);
    const int bins = static_cast<int>(reach / bin) + 1;
    for (int k = -bins; k <= bins; ++k) {
        const int from = k + shift;
        const double f = k * bin - rest;
        if (from < -kSnapshot / 2 || from >= kSnapshot / 2 || std::fabs(f) > reach) continue;
        const float w = matched ? static_cast<float>(rootRaisedCosine(f, symbolRate, rolloff)) : 1.f;
        // (conjugated: the forward transform then goes back to time)
        out[(k + kLarge) % kLarge] = std::conj(spectrum[(from + kSnapshot) % kSnapshot]) * w;
    }
    large_.forward(&out[0]);
    for (int i = 0; i < kLarge; ++i) out[i] = std::conj(out[i]);
}

void Analyser::look(double offsetHz, double symbolRate, double rolloff, const std::vector<Cf>& spectra, Measurement& m, double& offset) {
    const double spacing = kSnapshot / kRate;  // seconds between snapshots
    const double root = std::sqrt(static_cast<double>(snapshots_));
    std::vector<Cf> z, line(kLarge);
    std::vector<std::vector<Cf> > filtered(static_cast<std::size_t>(snapshots_));
    std::vector<std::complex<double> > phases(static_cast<std::size_t>(snapshots_));
    std::vector<float> near(2 * kSideFar + 1, 0.f);
    double rest = 0;

    // ---- the symbol line
    std::vector<Cf> turn(kLarge);
    for (int i = 0; i < kLarge; ++i) turn[i] = Cf(rotor(-symbolRate * i / kFine));
    for (int s = 0; s < snapshots_; ++s) {
        const Cf* spectrum = &spectra[static_cast<std::size_t>(s) * kSnapshot];
        baseband(spectrum, offsetHz, symbolRate, rolloff, false, z, rest);
        double mean = 0;
        for (int i = 0; i < kLarge; ++i) mean += power(z[i]);
        mean /= kLarge;
        for (int i = 0; i < kLarge; ++i) line[i] = turn[i] * static_cast<float>(power(z[i]) - mean);
        large_.forward(&line[0]);
        for (int k = -kSideFar; k <= kSideFar; ++k) near[k + kSideFar] += power(line[(k + kLarge) % kLarge]);

        std::vector<Cf>& y = filtered[s];
        baseband(spectrum, offsetHz, symbolRate, rolloff, true, y, rest);
        std::complex<double> sum;
        mean = 0;
        for (int i = 0; i < kLarge; ++i) mean += power(y[i]);
        mean /= kLarge;
        for (int i = 0; i < kLarge; ++i) sum += std::complex<double>(turn[i] * static_cast<float>(power(y[i]) - mean));
        phases[s] = sum * rotor(-symbolRate * spacing * s);  // as if all began together
    }
    std::vector<float> sides;
    for (int k = kSideNear; k <= kSideFar; ++k) {
        sides.push_back(near[kSideFar + k]);
        sides.push_back(near[kSideFar - k]);
    }
    const double side = meanOf(sides, snapshots_);
    m.symbolLine = (near[kSideFar] / side - 1) * root;
    m.symbolShape.clear();
    for (std::size_t i = 0; i < near.size(); ++i) m.symbolShape.push_back(static_cast<float>((near[i] / side - 1) * root));

    // ---- one symbol clock through the block
    const double turnsPerPpm = symbolRate * 1e-6 * spacing, kPpmStep = 1;
    double best = -1, ppm = 0;
    std::complex<double> start;
    for (double q = -kMostPpm; q <= kMostPpm; q += kPpmStep) {
        std::complex<double> sum;
        for (int s = 0; s < snapshots_; ++s) sum += phases[s] * rotor(-q * turnsPerPpm * s);
        if (std::norm(sum) > best) {
            best = std::norm(sum);
            ppm = q;
            start = sum;
        }
    }
    // (between the steps: the turn left from the first half to the second)
    std::complex<double> halves[2];
    for (int s = 0; s < snapshots_; ++s) halves[2 * s >= snapshots_] += phases[s] * rotor(-ppm * turnsPerPpm * s);
    const double more = std::arg(halves[1] * std::conj(halves[0])) / (2 * kPi) / (0.5 * snapshots_ * turnsPerPpm);
    if (std::fabs(more) < 2 * kPpmStep) {
        ppm += more;
        start = std::complex<double>();
        for (int s = 0; s < snapshots_; ++s) start += phases[s] * rotor(-ppm * turnsPerPpm * s);
    }
    m.clockPpm = ppm;
    const double clock = symbolRate * (1 + ppm * 1e-6), first = std::arg(start) / (2 * kPi);

    // ---- the symbols
    const int count = static_cast<int>(spacing * symbolRate * (1 - kMostPpm * 1e-6)) - 2 * kEdgeSymbols - 1;
    std::vector<std::vector<Cf> > symbols(static_cast<std::size_t>(snapshots_), std::vector<Cf>(static_cast<std::size_t>(count)));
    std::vector<double> when(static_cast<std::size_t>(snapshots_));  // of the first symbol, in the snapshot
    std::vector<float> sizes(static_cast<std::size_t>(count));
    std::vector<Cf> fourth(kSnapshot);
    std::vector<float> spectrum(kSnapshot, 0.f);
    for (int s = 0; s < snapshots_; ++s) {
        // The envelope's phase, turns, where the snapshot starts.
        const double phase = symbolRate * spacing * s + first + (clock - symbolRate) * spacing * (s - 0.5);
        const double t0 = (1 - (phase - std::floor(phase)) + kEdgeSymbols) / clock;
        when[s] = t0;
        std::complex<double> o = rotor(-rest * t0);
        const std::complex<double> step = rotor(-rest / clock);
        for (int k = 0; k < count; ++k) {
            symbols[s][k] = between(filtered[s], (t0 + k / clock) * kFine) * Cf(o);
            sizes[k] = std::abs(symbols[s][k]);
            o *= step;
        }
        const float middle = static_cast<float>(std::max(1e-30, median(sizes)));
        std::fill(fourth.begin(), fourth.end(), Cf());
        for (int k = 0; k < count; ++k) {
            if (sizes[k] <= 0) continue;
            const Cf a = symbols[s][k] / sizes[k] * std::min(sizes[k] / middle, kPeakLimit), b = a * a;
            fourth[k] = b * b;
        }
        small_.forward(&fourth[0]);
        for (int k = 0; k < kSnapshot; ++k) spectrum[k] += power(fourth[k]);
    }

    // ---- the fourth line
    const double bin = clock / kSnapshot, floorPower = meanOf(spectrum, snapshots_);
    const int reach = std::min(kSnapshot / 2 - kShape - 1, static_cast<int>(4 * kMostOffset / bin));
    int peak = 0;
    for (int k = -reach; k <= reach; ++k)
        if (spectrum[(k + kSnapshot) % kSnapshot] > spectrum[(peak + kSnapshot) % kSnapshot]) peak = k;
    const double p0 = spectrum[(peak + kSnapshot) % kSnapshot], pl = std::sqrt(spectrum[(peak - 1 + kSnapshot) % kSnapshot]), pr = std::sqrt(spectrum[(peak + 1 + kSnapshot) % kSnapshot]);
    m.fourthLine = (p0 / floorPower - 1) * root;
    m.fourthShape.clear();
    for (int k = peak - kShape; k <= peak + kShape; ++k) m.fourthShape.push_back(static_cast<float>((spectrum[(k + kSnapshot) % kSnapshot] / floorPower - 1) * root));
    const double pc = std::sqrt(p0), bend = pl - 2 * pc + pr, between01 = bend < 0 ? 0.5 * (pl - pr) / bend : 0;
    offset = (peak + between01) * bin / 4;

    // ---- upright: the constellation and the MER
    if (!(m.fourthLine > kFourthLimit)) return;
    double error = 0, gain = 0;
    m.points.clear();
    const std::size_t each = std::max<std::size_t>(1, static_cast<std::size_t>(snapshots_) * static_cast<std::size_t>(count) / kMostPoints + 1);
    std::size_t number = 0;
    for (int s = 0; s < snapshots_; ++s) {
        std::vector<Cf>& y = symbols[s];
        std::complex<double> half[2];
        double sum = 0;
        for (int k = 0; k < count; ++k) {
            y[k] *= Cf(rotor(-offset / clock * k));
            const Cf b = y[k] * y[k];
            half[2 * k >= count] += std::complex<double>(b * b);
            sum += power(y[k]);
        }
        // QPSK at 45 degrees has the fourth power -1.  What is left of the
        // offset turns it from the first half to the second.
        const double drift = std::arg(half[1] * std::conj(half[0])) / 4 / (0.5 * count);  // radians a symbol
        const double angle = (std::arg(half[0] * rotor(drift * 4 * count / 4 / (2 * kPi)) + half[1] * rotor(-drift * 4 * count / 4 / (2 * kPi))) + kPi) / 4;
        const double size = std::sqrt(std::max(1e-30, sum / count));
        double a = 0;
        std::vector<Cf> ideal(static_cast<std::size_t>(count));
        for (int k = 0; k < count; ++k) {
            y[k] *= Cf(rotor(-(angle + drift * (k - 0.5 * count)) / (2 * kPi))) / static_cast<float>(size);
            const float q = 0.70710678f;
            ideal[k] = Cf(y[k].real() < 0 ? -q : q, y[k].imag() < 0 ? -q : q);
            a += y[k].real() * ideal[k].real() + y[k].imag() * ideal[k].imag();
        }
        a /= count;
        gain += a * a;
        double e = 0;
        for (int k = 0; k < count; ++k, ++number) {
            e += power(y[k] - ideal[k] * static_cast<float>(a));
            if (number % each == 0 && a > 0) m.points.push_back(y[k] / static_cast<float>(a));
        }
        error += e / count;
    }
    m.merDb = 10 * std::log10(std::max(1e-30, gain) / std::max(1e-30, error));
}

Measurement Analyser::measure(double offsetHz, double symbolRate, double rolloff, bool control) {
    Measurement m;
    m.symbolRate = symbolRate;
    if (snapshots_ < 1) return m;
    if (control && control_.empty()) {
        // The same power in every bin, the phase drawn (xorshift, fixed seed).
        std::uint32_t r = 2463534242u;
        control_.resize(spectra_.size());
        for (std::size_t i = 0; i < spectra_.size(); ++i) {
            r ^= r << 13;
            r ^= r >> 17;
            r ^= r << 5;
            control_[i] = Cf(rotor(r / 4294967296.0)) * std::abs(spectra_[i]);
        }
    }
    const std::vector<Cf>& from = control ? control_ : spectra_;
    double offset = 0;
    look(offsetHz, symbolRate, rolloff, from, m, offset);
    if (m.fourthLine > kFourthLimit && std::fabs(offset) > kRecentre * symbolRate) {
        // Far off: the filter cut one side.  Again, on the carrier.
        const double more = offset;
        Measurement again = m;
        look(offsetHz + more, symbolRate, rolloff, from, again, offset);
        if (again.fourthLine > m.fourthLine) m = again;
        else offset = 0;
        offset += more;
    }
    m.offsetHz = offset;
    m.found = m.symbolLine > kSymbolLimit && m.fourthLine > kFourthLimit;
    return m;
}

std::vector<Measurement> Analyser::analyse(const Cf* iq, std::size_t n, double centerHz) {
    std::vector<Measurement> out;
    control_.clear();
    snapshots_ = n < kMinSamples ? 0 : static_cast<int>(std::min(n, static_cast<std::size_t>(2 * kBlockSeconds * kRate)) / kSnapshot);
    if (!snapshots_) return out;
    std::vector<Carrier> inside;
    for (std::size_t i = 0; i < carriers().size(); ++i) {
        const Carrier& c = carriers()[i];
        if (std::fabs(c.hz - centerHz) + c.symbolRate * (1 + c.rolloff) / 2 <= kBand / 2) inside.push_back(c);
    }
    spectra_.assign(iq, iq + static_cast<std::size_t>(snapshots_) * kSnapshot);
    for (int s = 0; s < snapshots_; ++s) {
        Cf* x = &spectra_[static_cast<std::size_t>(s) * kSnapshot];
        std::complex<double> mean;
        for (int i = 0; i < kSnapshot; ++i) mean += std::complex<double>(x[i]);
        const Cf m = Cf(mean / static_cast<double>(kSnapshot));
        for (int i = 0; i < kSnapshot; ++i) x[i] -= m;
        small_.forward(x);
    }
    removeSteady();
    for (std::size_t i = 0; i < inside.size(); ++i) {
        const Carrier& c = inside[i];
        Measurement m = measure(c.hz - centerHz, c.symbolRate, c.rolloff, false);
        if (m.found) {
            // (where the carrier really is)
            const Measurement none = measure(c.hz - centerHz + m.offsetHz, c.symbolRate, c.rolloff, true);
            m.controlSymbol = none.symbolLine;
            m.controlFourth = none.fourthLine;
            m.found = none.symbolLine < kSymbolLimit && none.fourthLine < kFourthLimit;
        }
        m.name = c.name;
        m.hz = c.hz;
        if (!m.found) {
            m.points.clear();
            m.merDb = m.offsetHz = m.clockPpm = 0;
        }
        out.push_back(m);
    }
    return out;
}

}  // namespace sdars

// ---------------------------------------------------------------- decoder --

namespace {
const double kEverySeconds = 0.25;  // from one block's start to the next
const double kRateTolerance = 1;    // S/s
const int kLostAfter = 3;           // blocks without it
}  // namespace

SdarsDecoder::SdarsDecoder()
    : timestamp_(0), center_(0), skip_(0), synchronous_(false), stop_(false), busy_(false), rateWrong_(false), jobCenter_(0), jobWhen_(0),
      generation_(0), jobGeneration_(0), view_(std::make_shared<sdars::View>()) {
    thread_ = std::thread(&SdarsDecoder::work, this);
}

SdarsDecoder::~SdarsDecoder() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    wake_.notify_all();
    thread_.join();
}

void SdarsDecoder::reset() {
    fill_.clear();
    skip_ = 0;
    std::lock_guard<std::mutex> lock(mutex_);
    ++generation_;  // (what the worker has in hand is not published)
    view_ = std::make_shared<sdars::View>();
    known_.clear();
    text_.clear();
}

void SdarsDecoder::process(const float*, std::size_t, double) {}

void SdarsDecoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double) {
    const bool wrong = !(std::fabs(rate - sdars::kRate) < kRateTolerance);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        rateWrong_ = wrong;
        if (wrong) return;
        if (centerHz != center_) {  // retuned: other carriers
            center_ = centerHz;
            ++generation_;
            known_.clear();
            view_ = std::make_shared<sdars::View>();
            fill_.clear();
            skip_ = 0;
        }
        if (busy_ && !synchronous_) {
            skip_ -= std::min(skip_, n);
            return;
        }
    }
    const std::size_t want = static_cast<std::size_t>(sdars::kBlockSeconds * sdars::kRate);
    while (n) {
        if (skip_) {
            const std::size_t drop = std::min(skip_, n);
            skip_ -= drop;
            iq += drop;
            n -= drop;
            continue;
        }
        const std::size_t take = std::min(n, want - fill_.size());
        for (std::size_t i = 0; i < take; ++i)
            fill_.push_back(std::isfinite(iq[i].real()) && std::isfinite(iq[i].imag()) ? iq[i] : sdars::Cf());
        iq += take;
        n -= take;
        if (fill_.size() < want) return;
        if (synchronous_) {
            unsigned generation;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                generation = generation_;
            }
            analyse(fill_, centerHz, timestamp_, generation);
            fill_.clear();
            continue;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            job_.swap(fill_);
            jobCenter_ = centerHz;
            jobWhen_ = timestamp_;
            jobGeneration_ = generation_;
            busy_ = true;
        }
        fill_.clear();
        const std::size_t every = static_cast<std::size_t>(kEverySeconds * sdars::kRate) - want;
        skip_ = every - std::min(every, n);
        wake_.notify_all();
        return;
    }
}

void SdarsDecoder::work() {
    std::vector<sdars::Cf> block;
    for (;;) {
        double center, when;
        unsigned generation;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            while (!stop_ && !busy_) wake_.wait(lock);
            if (stop_) return;
            block.swap(job_);
            center = jobCenter_;
            when = jobWhen_;
            generation = jobGeneration_;
        }
        analyse(block, center, when, generation);
        std::lock_guard<std::mutex> lock(mutex_);
        busy_ = false;
    }
}

void SdarsDecoder::analyse(const std::vector<sdars::Cf>& block, double centerHz, double when, unsigned generation) {
    const std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();
    std::shared_ptr<sdars::View> v = std::make_shared<sdars::View>();
    v->carriers = analyser_.analyse(&block[0], block.size(), centerHz);
    v->analysisMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
    v->centerHz = centerHz;
    v->time = when;

    std::lock_guard<std::mutex> lock(mutex_);
    if (generation != generation_) return;
    v->serial = view_->serial + 1;
    view_ = v;
    for (std::size_t i = 0; i < v->carriers.size(); ++i) {
        const sdars::Measurement& m = v->carriers[i];
        std::size_t k = 0;
        while (k < known_.size() && known_[k].name != m.name) ++k;
        char line[200];
        if (m.found && k == known_.size()) {
            const Known fresh = {m.name, 0};
            known_.push_back(fresh);
            std::snprintf(line, sizeof line, "SDARS found %s %.3f MHz: QPSK %.4f MBd, MER %.1f dB, %+.1f kHz, lines %.0f and %.0f sigma (encrypted, not decoded)\n",
                          m.name.c_str(), m.hz / 1e6, m.symbolRate / 1e6, m.merDb, m.offsetHz / 1e3, m.symbolLine, m.fourthLine);
            text_ += line;
        } else if (m.found) {
            known_[k].misses = 0;
        } else if (k < known_.size() && ++known_[k].misses >= kLostAfter) {
            std::snprintf(line, sizeof line, "SDARS lost %s %.3f MHz\n", m.name.c_str(), m.hz / 1e6);
            text_ += line;
            known_.erase(known_.begin() + static_cast<long>(k));
        }
    }
}

void SdarsDecoder::takeText(std::string& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    out += text_;
    text_.clear();
}

std::shared_ptr<const sdars::View> SdarsDecoder::view() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return view_;
}

Status SdarsDecoder::status() const {
    std::shared_ptr<const sdars::View> v;
    std::size_t known;
    bool wrong;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        v = view_;
        known = known_.size();
        wrong = rateWrong_;
    }
    Status s;
    s.mode = "SDARS";
    if (wrong) {
        s.info = "needs 7.68 MS/s";
        return s;
    }
    const sdars::Measurement* best = 0;
    for (std::size_t i = 0; i < v->carriers.size(); ++i)
        if (v->carriers[i].found && (!best || v->carriers[i].merDb > best->merDb)) best = &v->carriers[i];
    s.signal = s.locked = known > 0;
    if (best) {
        const double kNoiseMer = 2.44, kCleanMer = 20;
        char line[120];
        s.snrDb = best->merDb;
        s.quality = std::max(0.0, std::min(1.0, (best->merDb - kNoiseMer) / (kCleanMer - kNoiseMer)));
        s.baud = best->symbolRate;
        std::snprintf(line, sizeof line, "%s  MER %.1f dB  %+.1f kHz  encrypted", best->name.c_str(), best->merDb, best->offsetHz / 1e3);
        s.info = line;
    } else {
        s.info = !v->serial ? "listening" : v->carriers.empty() ? "no satellite carrier listed here" : known ? "fading" : "no carrier";
    }
    return s;
}

}  // namespace dec
