// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_msisdr.cpp
//
//  What this file does
//  -------------------
//  Tests the MSi2500 / MSi001 driver (src/msisdr) without a board.  The
//  register words are checked against values worked out by hand from the
//  Linux kernel drivers' formulas (msi2500.c, msi001.c), and FakeBoard, a
//  usb::Device, records the vendor requests and feeds isochronous packets
//  in the MSi2500's format (16-byte header with a sample counter, then
//  1008 bytes of samples per 1024).
//
//  Contributing
//  ------------
//  Request numbers and register words here are written out on purpose (not
//  taken from the driver): the test is the second, independent copy.
// ============================================================================
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "msisdr/MsiSdr.h"

namespace {

int g_pass = 0, g_fail = 0;

void check(bool ok, const std::string& what) {
    if (ok) ++g_pass;
    else {
        ++g_fail;
        std::printf("FAIL  %s\n", what.c_str());
    }
}

// One 1024-byte chunk: counter, then 252 pairs of 14-bit samples (value
// v for every I and -v for every Q).
void chunk14(std::vector<std::uint8_t>& out, std::uint32_t counter, int v) {
    const std::size_t at = out.size();
    out.resize(at + 1024, 0);
    out[at] = counter & 0xFF, out[at + 1] = (counter >> 8) & 0xFF, out[at + 2] = (counter >> 16) & 0xFF;
    out[at + 3] = counter >> 24;
    for (int i = 0; i < 504; ++i) {
        const int s = (i % 2 ? -v : v) & 0x3FFF;  // 14 bits, two's complement
        out[at + 16 + 2 * i] = s & 0xFF;
        out[at + 17 + 2 * i] = (s >> 8) & 0xFF;
    }
}

struct Log {
    std::vector<std::uint32_t> words;  // request 0x41, in order
    std::vector<std::string> events;   // "start", "stop", "alt1", "iso", "reset" ...
    usb::BulkCallback stream;
    bool silent;  // sends no samples (a stuck board)
    bool resetCalled;
    Log() : silent(false), resetCalled(false) {}
};

class FakeBoard : public usb::Device {
public:
    explicit FakeBoard(Log& log) : log_(log), counter_(0) {}
    int control(std::uint8_t requestType, std::uint8_t request, std::uint16_t value, std::uint16_t index,
                std::uint8_t*, std::uint16_t length, unsigned) {
        if (requestType != 0x40 || length != 0) return -1;
        if (request == 0x41) log_.words.push_back(static_cast<std::uint32_t>(index) << 16 | value);
        else if (request == 0x43) {
            log_.events.push_back("start");
            // The board answers at once: 40 packets of 3 chunks (30240 samples).
            for (int p = 0; p < 40 && !log_.silent && log_.stream; ++p) {
                std::vector<std::uint8_t> packet;
                for (int c = 0; c < 3; ++c, counter_ += 252) chunk14(packet, counter_, 1000);
                log_.stream(&packet[0], packet.size());
            }
        } else if (request == 0x45) log_.events.push_back("stop");
        else return -1;
        return 0;
    }
    int bulkRead(std::uint8_t, std::uint8_t*, std::size_t, unsigned) { return -1; }
    bool startStream(std::uint8_t, std::size_t, int, usb::BulkCallback) { return false; }
    bool setAltSetting(int alt) {
        log_.events.push_back("alt" + std::to_string(alt));
        return true;
    }
    bool startIsoStream(std::uint8_t endpoint, std::size_t packetSize, int packets, int, usb::BulkCallback cb) {
        log_.events.push_back(endpoint == 0x81 && packetSize == 3072 && packets % 8 == 0 ? "iso" : "iso?");
        log_.stream = cb;
        return true;
    }
    void stopStream() { log_.stream = usb::BulkCallback(); }
    bool reset() {
        log_.resetCalled = true;
        return true;
    }
    std::string lastError() const { return "fake"; }

private:
    Log& log_;
    std::uint32_t counter_;
};

bool has(const std::vector<std::uint32_t>& w, std::uint32_t word) {
    for (std::size_t i = 0; i < w.size(); ++i)
        if (w[i] == word) return true;
    return false;
}

// The MSi001 word w as the MSi2500 register 9 write that carries it.
std::uint32_t spi(std::uint32_t w) { return 0x09u | (w << 8); }

}  // namespace

int main() {
    // ---- register words, by hand from the kernel's formulas
    std::uint32_t reg3 = 0, reg4 = 0;
    // 2.048 MS/s: VCO 2.048 x 10 x 12 = 245.76 MHz (divider 10 is the first
    // >= 202 MHz) = 48 MHz x 5.12: N 5, fraction 0.12 x 2^21 = 251658.24.
    msisdr::MsiSdr::adcRegisters(2048000, 24e6, reg3, reg4);
    check(reg3 == 0x01151303u, "ADC 2.048 MS/s: register 3 (N 5, divider 10, band 1)");
    check(reg4 == 0x03D70A04u, "ADC 2.048 MS/s: register 4 (fraction 0x3D70A)");
    // 8 MS/s: VCO 8 x 4 x 12 = 384 MHz = 48 x 8 exactly, band 9.
    msisdr::MsiSdr::adcRegisters(8000000, 24e6, reg3, reg4);
    check(reg3 == 0x01980703u && reg4 == 0x00000004u, "ADC 8 MS/s: N 8, no fraction, divider 4, band 9");

    std::uint32_t r0 = 0, r5 = 0, r2 = 0;
    // 100.2 MHz: VHF (mode 0x42, LO / 32): 3206.4 MHz / 96 MHz = 33 + 2/5.
    check(msisdr::MsiSdr::tunerRegisters(100200000, 1536000, 24e6, r0, r5, r2), "tuner 100.2 MHz accepted");
    check(r0 == 0x4F420u, "tuner 100.2 MHz: register 0 (VHF, zero IF, 1.536 MHz filter, 24 MHz crystal)");
    check(r5 == 0x280055u && r2 == 0x210022u, "tuner 100.2 MHz: N 33, fraction 2/5");
    // 9.54 MHz: AM mode 2 (0xE1), converted up by 120 MHz, LO / 16:
    // 2072.64 MHz / 96 MHz = 21.59 = 21 + 59/100.
    check(msisdr::MsiSdr::tunerRegisters(9540000, 600000, 24e6, r0, r5, r2), "tuner 9.54 MHz accepted");
    check(((r0 >> 4) & 0xFF) == 0xE1 && ((r0 >> 14) & 7) == 2, "tuner 9.54 MHz: AM mode, 600 kHz filter");
    check(((r2 >> 16) & 0x3F) == 21 && ((r2 >> 4) & 0xFFF) == 59 && ((r5 >> 4) & 0xFFF) == 100,
          "tuner 9.54 MHz: N 21, fraction 59/100");
    // 1090 MHz: L band, LO / 2: 2180 / 96 = 22.708333 = 22 + 17/24.
    check(msisdr::MsiSdr::tunerRegisters(1090000000, 8000000, 24e6, r0, r5, r2) && ((r0 >> 4) & 0xFF) == 0x50 &&
              ((r2 >> 16) & 0x3F) == 22 && ((r2 >> 4) & 0xFFF) == 17 && ((r5 >> 4) & 0xFFF) == 24,
          "tuner 1090 MHz: L band, N 22, fraction 17/24");
    check(!msisdr::MsiSdr::tunerRegisters(50000, 600000, 24e6, r0, r5, r2) &&
              !msisdr::MsiSdr::tunerRegisters(2100000000ull, 600000, 24e6, r0, r5, r2),
          "tuner: 50 kHz and 2.1 GHz refused");

    check(msisdr::MsiSdr::gainRegister(true, true, 59) == 0x10001u, "gain register: everything on, IF 59 dB");
    check(msisdr::MsiSdr::gainRegister(false, false, 0) == 0x133B1u, "gain register: everything off, IF 0 dB");

    bool lna, mixer;
    int ifg;
    msisdr::MsiSdr::splitGain(60, lna, mixer, ifg);
    check(lna && mixer && ifg == 17, "splitGain 60 dB: LNA, mixer, IF 17");
    msisdr::MsiSdr::splitGain(30, lna, mixer, ifg);
    check(!lna && mixer && ifg == 11, "splitGain 30 dB: mixer, IF 11");
    msisdr::MsiSdr::splitGain(500, lna, mixer, ifg);
    check(lna && mixer && ifg == 59, "splitGain past the top: 102 dB");

    check(msisdr::MsiSdr::autoFilter(1300000) == 1536000 && msisdr::MsiSdr::autoFilter(2048000) == 1536000 &&
              msisdr::MsiSdr::autoFilter(3000000) == 5000000 && msisdr::MsiSdr::autoFilter(10000000) == 8000000,
          "automatic IF filter: 1.3 and 2.048 MS/s 1.536 MHz, 3 MS/s 5 MHz, 10 MS/s 8 MHz");

    // ---- the stream format
    {
        std::vector<std::uint8_t> packet;
        chunk14(packet, 1000, -8191);
        chunk14(packet, 1252, 8191);
        chunk14(packet, 1600, 5);  // 96 samples skipped before this chunk
        std::vector<std::int16_t> out(3 * 504);
        std::uint32_t next = 0;
        bool haveNext = false;
        std::uint64_t lost = 0;
        const std::size_t n = msisdr::MsiSdr::unpack(&packet[0], packet.size() + 100, false, &out[0], next, haveNext, lost);
        check(n == 756, "unpack: three chunks of 252 pairs (a partial chunk ignored)");
        check(out[0] == -32764 && out[1] == 32764 && out[504] == 32764 && out[505] == -32764,
              "unpack: 14-bit samples, sign extended and scaled to 16 bits");
        check(out[1008] == 20 && out[1009] == -20, "unpack: small values keep their sign");
        check(lost == 96 && next == 1852, "unpack: the counter's gap counted as skipped samples");
    }
    {
        std::int16_t in[4] = {32767, -32768, 0, -129};
        std::uint8_t out[4];
        msisdr::MsiSdr::toUnsigned(in, out, 4);
        check(out[0] == 255 && out[1] == 0 && out[2] == 128 && out[3] == 127, "toUnsigned: the top byte, rounded");
    }

    // ---- a session against the fake board
    Log log;
    usb::DeviceInfo info;
    info.vendorId = 0x1DF7, info.productId = 0x2500, info.path = "fake:1";
    msisdr::MsiSdr rf;
    check(rf.open(std::unique_ptr<usb::Device>(new FakeBoard(log)), info), "open on the fake board");
    check(log.events.size() >= 2 && log.events[0] == "stop" && log.events[1] == "alt0" &&
              !log.words.empty() && log.words.back() == spi(0),
          "open: any old stream stopped, alternate setting 0, tuner in standby");
    check(rf.setSampleRate(2048000) && rf.setCenterFrequency(100200000) && rf.setGain(60), "settings before start");
    log.words.clear();
    log.events.clear();
    std::size_t got = 0;
    check(rf.start([&got](const std::int16_t*, std::size_t n) { got += n; }), "start");
    check(has(log.words, spi(0x4F420u)) && has(log.words, spi(0x280055u)) && has(log.words, spi(0x210022u)),
          "start: the tuner set for 100.2 MHz");
    check(has(log.words, spi(0x102A1u)), "start: gain 60 dB = LNA, mixer, IF 17 (reduction 42)");
    check(has(log.words, 0x01151303u) && has(log.words, 0x03D70A04u) && has(log.words, 0x00009407u),
          "start: the ADC at 2.048 MS/s, 14-bit samples");
    check(log.events.size() == 3 && log.events[0] == "alt1" && log.events[1] == "iso" && log.events[2] == "start",
          "start: alternate setting 1, isochronous stream on 0x81, then the start request");
    check(got == 40 * 756u && rf.streaming() && rf.lostSamples() == 0, "start: the samples arrive, none skipped");

    log.words.clear();
    // 99.8 MHz: 3193.6 / 96 = 33 + 4/15.
    check(rf.setCenterFrequency(99800000) && has(log.words, spi(0x210042u)) && has(log.words, spi(0x2800F5u)),
          "retune while streaming: N 33, fraction 4/15");
    log.words.clear();
    check(rf.setIfGain(30) && log.words.size() == 1 && log.words[0] == spi(0x10000u | (29u << 4) | 1u),
          "IF gain while streaming: one gain write");
    check(!rf.setIfGain(60) && !rf.setSampleRate(500000) && !rf.setCenterFrequency(3000000000ull),
          "out of range: IF 60 dB, 0.5 MS/s, 3 GHz refused");

    log.events.clear();
    rf.stop();
    check(log.events.size() == 2 && log.events[0] == "stop" && log.events[1] == "alt0" && !rf.streaming(),
          "stop: the stop request, alternate setting 0");

    // ---- a board that starts but sends nothing: restarted, then reset
    log.silent = true;
    check(!rf.start([](const std::int16_t*, std::size_t) {}), "a silent board: start fails");
    check(log.resetCalled, "a silent board: the driver tried a reset on the bus");
    check(rf.error().find("unplug") != std::string::npos, "a silent board: the error says to replug it");
    check(!rf.isOpen(), "a silent board that did not come back: closed");

    std::printf("%d checks, %d failed\n", g_pass + g_fail, g_fail);
    return g_fail ? 1 : 0;
}
