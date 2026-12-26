// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/GsmEncoders.cpp
//  Layer:  Library libtuiradio-decoders
//
//  See GsmEncoders.h.
// ============================================================================
#include "GsmEncoders.h"

#include <algorithm>
#include <cmath>
#include <random>

namespace dec {
namespace gsm {

namespace {

typedef std::vector<unsigned char> Bits;

const double kPi = 3.14159265358979323846;
const double kSlotSymbols = 156.25;
const double kGaussWidth = 0.44168;      // of the filter, symbols: sqrt(ln 2) / (2 pi 0.3)
const double kRamp = 2;                  // symbols before and after a burst
const int kPulse = 3;                    // a symbol's phase is done so many symbols from its middle
const int kTable = 1024;                 // steps of its table a symbol

double integral(double u) {  // of the Gaussian distribution
    const double v = u / kGaussWidth;
    return u * 0.5 * std::erfc(-v / std::sqrt(2.0)) + kGaussWidth * std::exp(-v * v / 2) / std::sqrt(2 * kPi);
}

const std::vector<double>& pulse() {
    static std::vector<double> t;
    if (t.empty())
        for (int i = 0; i <= 2 * kPulse * kTable; ++i) {
            const double x = static_cast<double>(i) / kTable - kPulse;
            t.push_back(integral(x + 0.5) - integral(x - 0.5));
        }
    return t;
}

// The phase of a burst at `s` symbols after the middle of its first bit.
struct Burst {
    explicit Burst(const Bits& bits) : turn(bits.size()), sum(bits.size() + 1, 0) {
        int before = 1;
        for (std::size_t i = 0; i < bits.size(); ++i) {
            turn[i] = bits[i] != before ? -1 : 1;
            before = bits[i];
            sum[i + 1] = sum[i] + turn[i];
        }
    }
    double phase(double s) const {
        const int n = static_cast<int>(turn.size()), first = std::max(0, static_cast<int>(std::floor(s)) - kPulse + 1);
        double p = sum[static_cast<std::size_t>(std::min(first, n))];
        for (int i = first; i < n && i < s + kPulse; ++i) {
            const double at = std::min<double>(2 * kPulse * kTable, (s - i + kPulse) * kTable);
            p += turn[static_cast<std::size_t>(i)] * pulse()[static_cast<std::size_t>(at)];
        }
        return p * kPi / 2;
    }
    std::vector<int> turn;
    std::vector<double> sum;
};

void append(Bits& b, const Bits& more) { b.insert(b.end(), more.begin(), more.end()); }
Bits text(const char* s) {
    Bits b;
    for (; *s; ++s) b.push_back(*s == '1');
    return b;
}

Bits normal(const Bits& data, int code) {
    Bits b(3, 0);
    b.insert(b.end(), data.begin(), data.begin() + 57);
    b.push_back(0);
    append(b, text(kTraining[code]));
    b.push_back(0);
    b.insert(b.end(), data.begin() + 57, data.end());
    b.resize(kBurstBits, 0);
    return b;
}

Bits synchronisation(const Transmission& t, unsigned frame) {
    const unsigned t1 = frame / (26 * 51), t2 = frame % 26, t3 = (frame % 51 - 1) / 10;
    const unsigned octets[] = {static_cast<unsigned>(t.ncc) << 5 | static_cast<unsigned>(t.bcc) << 2 | t1 >> 9, t1 >> 1 & 255, (t1 & 1) << 7 | t2 << 2 | t3 >> 1, t3 & 1};
    Bits d, coded;
    for (int i = 0; i < 25; ++i) d.push_back(octets[i / 8] >> (i % 8) & 1);
    append(d, parity10(&d[0], 25));
    convolve(d, coded);
    Bits b(3, 0);
    b.insert(b.end(), coded.begin(), coded.begin() + 39);
    b.insert(b.end(), kSchTraining, kSchTraining + 64);
    b.insert(b.end(), coded.begin() + 39, coded.end());
    b.resize(kBurstBits, 0);
    return b;
}

Bits blockPart(const Message& m, int burst, int code) {
    Bits d, coded, part(114);
    for (int i = 0; i < 8 * kMessageBytes; ++i) d.push_back(m[static_cast<std::size_t>(i / 8)] >> (i % 8) & 1);
    append(d, parity40(&d[0], 8 * kMessageBytes));
    convolve(d, coded);
    for (int k = burst; k < 456; k += 4) part[static_cast<std::size_t>(interleaved(k) % 114)] = coded[static_cast<std::size_t>(k)];
    return normal(part, code);
}

Bits dummy(int code, unsigned seed) {
    std::minstd_rand r(seed + 1);
    Bits d;
    for (int i = 0; i < 114; ++i) d.push_back(r() >> 12 & 1);
    return normal(d, code);
}

// Slot 0 of a frame (45.002 clause 7, table 3).
Bits slotZero(const Transmission& t, unsigned frame) {
    const int f = static_cast<int>(frame % 51);
    if (f % 10 == 0 && f < 50) return Bits(kBurstBits, 0);
    if (f % 10 == 1) return synchronisation(t, frame);
    const std::vector<Message>* from = f >= 2 && f <= 5 ? &t.messages : f < 50 ? &t.common : 0;
    if (!from || from->empty()) return dummy(t.bcc, frame);
    const int block = f <= 9 ? (f - 2) % 4 : (f % 10 - 2) % 4;
    return blockPart((*from)[frame / 51 % 8 % from->size()], block, t.bcc);
}

void area(Message& m, std::size_t at, const Info& i) {
    const unsigned third = i.mnc.size() == 3 ? static_cast<unsigned>(i.mnc[2] - '0') : 15;
    const auto digit = [](char c) { return static_cast<unsigned>(c - '0'); };
    m[at] = static_cast<unsigned char>(digit(i.mcc[1]) << 4 | digit(i.mcc[0]));
    m[at + 1] = static_cast<unsigned char>(third << 4 | digit(i.mcc[2]));
    m[at + 2] = static_cast<unsigned char>(digit(i.mnc[1]) << 4 | digit(i.mnc[0]));
    m[at + 3] = static_cast<unsigned char>(i.area >> 8);
    m[at + 4] = static_cast<unsigned char>(i.area);
}

}  // namespace

void addIq(std::vector<Cf>& iq, double rate, double carrierHz, double clockPpm, const Transmission& t) {
    const double clock = 1 + clockPpm * 1e-6, sample = 1 / (rate * clock), away = t.hz - carrierHz * clock;
    const double slot = kSlotSymbols / kSymbolRate;
    const long long last = static_cast<long long>(std::floor((static_cast<double>(iq.size()) * sample - t.startSeconds) / slot));
    for (long long s = static_cast<long long>(std::floor(-t.startSeconds / slot)) - 1; s <= last; ++s) {
        const long long f = s >= 0 ? s / 8 : (s - 7) / 8;
        const unsigned frame = static_cast<unsigned>(((static_cast<long long>(t.frame) + f) % kFrames + kFrames) % kFrames);
        const Burst burst(s - f * 8 ? dummy(t.bcc, static_cast<unsigned>(s & 0xFFFF)) : slotZero(t, frame));
        for (int path = 0; path < (t.echo != 0 ? 2 : 1); ++path) {
            const double begin = t.startSeconds + static_cast<double>(s) * slot + (path ? t.echoSymbols / kSymbolRate : 0);
            const double level = t.amplitude * (path ? t.echo : 1);
            const long long low = std::max<long long>(0, static_cast<long long>(std::ceil((begin - kRamp / kSymbolRate) / sample)));
            const long long high = std::min<long long>(static_cast<long long>(iq.size()) - 1, static_cast<long long>((begin + (kBurstBits - 1 + kRamp) / kSymbolRate) / sample));
            for (long long i = low; i <= high; ++i) {
                const double time = static_cast<double>(i) * sample, at = (time - begin) * kSymbolRate;
                const double edge = std::min(at, kBurstBits - 1 - at) + kRamp, up = edge < kRamp ? 0.5 - 0.5 * std::cos(kPi * edge / kRamp) : 1;
                const std::complex<double> v = std::polar(level * up, 2 * kPi * std::fmod(away * time, 1.0) + burst.phase(at));
                iq[static_cast<std::size_t>(i)] += Cf(static_cast<float>(v.real()), static_cast<float>(v.imag()));
            }
        }
    }
}

void addNoise(std::vector<Cf>& iq, double power, unsigned seed) {
    std::mt19937 random(seed);
    std::normal_distribution<float> g(0.f, static_cast<float>(std::sqrt(power / 2)));
    for (std::size_t i = 0; i < iq.size(); ++i) {
        const float re = g(random);
        iq[i] += Cf(re, g(random));
    }
}

Message buildInfo3(const Info& i) {
    Message m;
    m.fill(0x2B);  // (the padding)
    m[0] = 0x49;
    m[1] = 0x06;
    m[2] = 0x1B;
    m[3] = static_cast<unsigned char>(i.cell >> 8);
    m[4] = static_cast<unsigned char>(i.cell);
    area(m, 5, i);
    m[10] = m[11] = m[12] = m[13] = 0;
    m[14] = 0;
    m[15] = static_cast<unsigned char>(i.minLevelDbm + 111);
    m[16] = i.barred ? 2 : 0;
    m[17] = m[18] = 0;
    return m;
}

Message buildInfo4(const Info& i) {
    Message m;
    m.fill(0x2B);
    m[0] = 0x31;
    m[1] = 0x06;
    m[2] = 0x1C;
    area(m, 3, i);
    m[8] = 0;
    m[9] = static_cast<unsigned char>(i.minLevelDbm + 111);
    m[10] = i.barred ? 2 : 0;
    m[11] = m[12] = 0;
    return m;
}

}  // namespace gsm
}  // namespace dec
