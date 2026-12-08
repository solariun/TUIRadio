// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tools/msi-probe.cpp
//  Layer:  Tool (hardware check)
//
//  What this file does
//  -------------------
//  Opens the first MSi2500 board (MSI.SDR, SDRplay RSP1 ...), streams two
//  seconds and says whether the samples arrived at the rate asked, how
//  many the board skipped and their level.  Optionally saves them as raw
//  u8 IQ (rtl_sdr's format) to look at elsewhere.
//
//      bin/msi-probe [rate] [gain dB] [centre Hz] [file.cu8]
// ============================================================================
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>

#include "../src/msisdr/MsiSdr.h"

namespace {

std::string shown(const std::string& s) {
    std::string o;
    for (std::size_t i = 0; i < s.size(); ++i) o += s[i] >= 0x20 && s[i] < 0x7f ? s[i] : '?';
    return o;
}

}  // namespace

int main(int argc, char** argv) {
    std::vector<usb::DeviceInfo> boards = msisdr::MsiSdr::find();
    if (boards.empty()) {
        std::printf("No MSi2500 board found.\n");
        return 1;
    }
    for (std::size_t i = 0; i < boards.size(); ++i)
        std::printf("[%zu] %04x:%04x  %s / %s  serial %s\n", i, boards[i].vendorId, boards[i].productId,
                    shown(boards[i].manufacturer).c_str(), shown(boards[i].product).c_str(),
                    shown(boards[i].serial).c_str());
    msisdr::MsiSdr rf;
    if (!rf.open(boards[0])) {
        std::printf("Cannot open: %s\n", rf.error().c_str());
        return 1;
    }
    std::printf("Board: %s\n", shown(rf.boardName()).c_str());
    const std::uint32_t rate = argc > 1 ? static_cast<std::uint32_t>(std::strtoul(argv[1], 0, 10)) : 2048000;
    const double gainDb = argc > 2 ? std::atof(argv[2]) : 60;
    const std::uint64_t centre = argc > 3 ? std::strtoull(argv[3], 0, 10) : 100000000u;
    std::FILE* save = argc > 4 ? std::fopen(argv[4], "wb") : 0;
    if (!rf.setSampleRate(rate) || !rf.setCenterFrequency(centre) || !rf.setGain(gainDb)) {
        std::printf("Setup failed: %s\n", rf.error().c_str());
        return 1;
    }
    std::atomic<unsigned long long> samples(0), calls(0);
    std::atomic<int> peak(0);
    std::atomic<double> sumSq(0);
    std::vector<std::uint8_t> u;
    if (!rf.start([&](const std::int16_t* iq, std::size_t n) {
            double s = 0;
            int p = peak.load();
            for (std::size_t i = 0; i < 2 * n; ++i) {
                s += static_cast<double>(iq[i]) * iq[i];
                p = std::max(p, std::abs(static_cast<int>(iq[i])));
            }
            peak.store(p);
            sumSq.store(sumSq.load() + s);
            if (save) {
                u.resize(2 * n);
                msisdr::MsiSdr::toUnsigned(iq, &u[0], 2 * n);
                std::fwrite(&u[0], 1, u.size(), save);
            }
            samples += n;
            ++calls;
        })) {
        std::printf("Cannot stream: %s\n", rf.error().c_str());
        return 1;
    }
    const auto t0 = std::chrono::steady_clock::now();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    const unsigned long long early = rf.lostSamples(), s0 = samples.load();
    const auto t1 = std::chrono::steady_clock::now();
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    const unsigned long long late = rf.lostSamples(), s1 = samples.load();
    const double steady =
        (s1 - s0 + (late - early)) / std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count();
    rf.stop();
    if (save) std::fclose(save);
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const double got = samples / secs;
    const double rms = samples ? std::sqrt(sumSq.load() / (2.0 * samples)) : 0;
    std::printf("Sample rate %u Hz, centre %llu Hz, gain %.0f dB, IF filter %u Hz\n", rate,
                static_cast<unsigned long long>(centre), gainDb, rf.basebandFilter());
    std::printf("Received %llu samples in %llu packets over %.2f s: %.0f S/s (%.1f %%), %llu skipped by the board\n",
                static_cast<unsigned long long>(samples.load()), static_cast<unsigned long long>(calls.load()), secs,
                got, 100.0 * got / rate, static_cast<unsigned long long>(rf.lostSamples()));
    std::printf("Steady rate (received + skipped) %.0f S/s (%+.2f %% of the rate asked)\n", steady,
                100.0 * (steady - rate) / rate);
    std::printf("Skipped in the first 0.5 s: %llu, in the 1.5 s after: %llu\n", early, late - early);
    std::printf("Level %.1f dBFS rms, peak %d of 32767\n", rms > 0 ? 20 * std::log10(rms / 32768.0) : -99.0,
                peak.load());
    rf.close();
    return got < rate * 0.95 ? 2 : 0;
}
