// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/BleEncoders.cpp
//  Layer:  Library libtuiradio-decoders (tests and the demo)
//
//  See BleEncoders.h.
// ============================================================================
#include "BleEncoders.h"

#include <cmath>
#include <random>

#include "Ble.h"

namespace dec {

std::vector<unsigned char> blePdu(int type, unsigned sender, const std::vector<unsigned char>& data) {
    std::vector<unsigned char> p;
    p.push_back(static_cast<unsigned char>(type));
    p.push_back(static_cast<unsigned char>(6 + data.size()));
    std::mt19937 random(sender);
    for (int i = 0; i < 6; ++i) p.push_back(static_cast<unsigned char>(random()));
    p.insert(p.end(), data.begin(), data.end());
    return p;
}

void bleAd(std::vector<unsigned char>& data, int type, const std::vector<unsigned char>& value) {
    data.push_back(static_cast<unsigned char>(value.size() + 1));
    data.push_back(static_cast<unsigned char>(type));
    data.insert(data.end(), value.begin(), value.end());
}

std::vector<std::complex<float> > bleIq(const std::vector<std::vector<unsigned char> >& pdus, int channel, double offsetHz, float noise, int gap, unsigned seed) {
    const double kPi = 3.14159265358979323846, kRate = 4e6, kDeviation = 250e3;
    const int kPerBit = 4;
    // Gaussian of BT 0.5 over three bits
    std::vector<double> pulse(3 * kPerBit);
    double all = 0;
    for (std::size_t i = 0; i < pulse.size(); ++i) {
        const double t = (static_cast<double>(i) - (static_cast<double>(pulse.size()) - 1) / 2) / kPerBit;
        const double kWidth = 2 * kPi * 0.5 / std::sqrt(std::log(2.0));
        pulse[i] = 0.5 * (std::erf(kWidth * (t + 0.5) / std::sqrt(2.0)) - std::erf(kWidth * (t - 0.5) / std::sqrt(2.0)));
        all += pulse[i];
    }
    std::mt19937 random(seed);
    std::normal_distribution<float> g(0.f, 1.f);
    std::vector<std::complex<float> > out;
    double phase = 0;
    for (std::size_t p = 0; p < pdus.size(); ++p) {
        for (int i = 0; i < gap; ++i) out.push_back(std::complex<float>(g(random), g(random)) * noise);
        std::vector<unsigned char> body = pdus[p];
        const uint32_t crc = bleCrc(&body[0], body.size());
        for (int i = 0; i < 3; ++i) body.push_back(static_cast<unsigned char>(crc >> (8 * i)));
        bleWhiten(&body[0], body.size(), channel);
        std::vector<unsigned char> air(1, 0xAA);
        const uint32_t kAddress = 0x8E89BED6;
        for (int i = 0; i < 4; ++i) air.push_back(static_cast<unsigned char>(kAddress >> (8 * i)));
        air.insert(air.end(), body.begin(), body.end());
        std::vector<double> f(air.size() * 8 * kPerBit + pulse.size(), 0.0);
        for (std::size_t b = 0; b < air.size() * 8; ++b)
            for (std::size_t i = 0; i < pulse.size(); ++i) f[b * kPerBit + i] += (air[b / 8] >> (b % 8) & 1 ? 1 : -1) * pulse[i] * kPerBit / all;
        for (std::size_t i = 0; i < f.size(); ++i) {
            phase += 2 * kPi * (offsetHz + kDeviation * f[i]) / kRate;
            out.push_back(std::polar(1.f, static_cast<float>(std::fmod(phase, 2 * kPi))) + std::complex<float>(g(random), g(random)) * noise);
        }
    }
    for (int i = 0; i < gap + 12000; ++i) out.push_back(std::complex<float>(g(random), g(random)) * noise);
    return out;
}

}  // namespace dec
