// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tools/hackrf-probe.cpp
//  Layer:  Developer tool (not part of the receiver)
//
//  What this file does
//  -------------------
//  Smoke test for the in-software HackRF driver: lists the boards found,
//  opens the first, prints its board, firmware and serial number, tunes
//  100 MHz at 2.048 MS/s and 30 dB (or: hackrf-probe RATE_HZ GAIN_DB
//  [CENTRE_HZ [FILE.cu8]], FILE getting the raw samples as unsigned bytes),
//  streams for 2 seconds and reports the byte rate against the expected
//  one (2 bytes per sample), and the average signal level.
//
//  How it fits in
//  --------------
//  Uses only hackrf::HackRf (src/hackrf) and the USB layer (src/usb):
//    make tools    (bin/hackrf-probe)
//
//  Exit status: 0 = streamed fine, 1 = no board / error, 2 = data shortfall.
//
//  Contributing
//  ------------
//  USB strings come from the hardware: printed only through shown().
// ============================================================================
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>

#include "../src/hackrf/HackRf.h"

namespace {

std::string shown(const std::string& s) {
    std::string o;
    for (std::size_t i = 0; i < s.size(); ++i) o += s[i] >= 0x20 && s[i] < 0x7f ? s[i] : '?';
    return o;
}

}  // namespace

int main(int argc, char** argv) {
    std::vector<usb::DeviceInfo> boards = hackrf::HackRf::find();
    if (boards.empty()) {
        std::printf("No HackRF found.\n");
        return 1;
    }
    for (std::size_t i = 0; i < boards.size(); ++i)
        std::printf("[%zu] %04x:%04x  %s / %s  serial %s\n", i, boards[i].vendorId, boards[i].productId,
                    shown(boards[i].manufacturer).c_str(), shown(boards[i].product).c_str(),
                    shown(boards[i].serial).c_str());
    hackrf::HackRf rf;
    if (!rf.open(boards[0])) {
        std::printf("Cannot open: %s\n", rf.error().c_str());
        return 1;
    }
    std::printf("Board: %s, firmware %s, serial %s\n", rf.boardName().c_str(), shown(rf.firmwareVersion()).c_str(),
                rf.serialNumber().c_str());
    const std::uint32_t rate = argc > 1 ? static_cast<std::uint32_t>(std::strtoul(argv[1], 0, 10)) : 2048000;
    const double gainDb = argc > 2 ? std::atof(argv[2]) : 30;
    const std::uint64_t centre = argc > 3 ? std::strtoull(argv[3], 0, 10) : 100000000u;
    std::FILE* save = argc > 4 ? std::fopen(argv[4], "wb") : 0;  // raw u8 IQ, as rtl_sdr writes
    if (!rf.setSampleRate(rate) || !rf.setCenterFrequency(centre) || !rf.setGain(gainDb)) {
        std::printf("Setup failed: %s\n", rf.error().c_str());
        return 1;
    }
    std::atomic<unsigned long long> bytes(0), transfers(0);
    std::atomic<long long> sumSq(0);
    if (!rf.start([&](const std::int8_t* iq, std::size_t n) {
            long long s = 0;
            for (std::size_t i = 0; i < n; i += 64) s += iq[i] * iq[i];
            sumSq += s;
            if (save) {
                std::vector<std::uint8_t> u(n);
                hackrf::HackRf::toUnsigned(iq, &u[0], n);
                std::fwrite(&u[0], 1, n, save);
            }
            bytes += n;
            ++transfers;
        })) {
        std::printf("Cannot stream: %s\n", rf.error().c_str());
        return 1;
    }
    const auto t0 = std::chrono::steady_clock::now();
    std::this_thread::sleep_for(std::chrono::seconds(2));
    rf.stop();
    if (save) std::fclose(save);
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const double mbs = bytes / secs / 1e6, expected = 2.0 * rate / 1e6;
    const double rms = bytes ? std::sqrt(static_cast<double>(sumSq) / (bytes / 64.0)) : 0;
    std::printf("Sample rate %u Hz, centre %llu Hz, gain %.0f dB\n", rate, static_cast<unsigned long long>(centre), gainDb);
    std::printf("Received %llu bytes in %llu transfers over %.2f s: %.3f MB/s (expected %.3f MB/s), level %.1f dBFS\n",
                static_cast<unsigned long long>(bytes), static_cast<unsigned long long>(transfers), secs, mbs, expected,
                rms > 0 ? 20 * std::log10(rms / 128.0) : -99.0);
    rf.close();
    return mbs < expected * 0.95 ? 2 : 0;
}
