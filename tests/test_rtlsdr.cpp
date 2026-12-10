// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_rtlsdr.cpp
//
//  What this file does
//  -------------------
//  Tests the RTL-SDR driver's tuner layer without a stick:
//    * the E4000's arithmetic (PLL, bands, RF filters, gain codes) against
//      values worked out by hand from librtlsdr's tuner_e4k.c;
//    * the whole RtlSdr class on a simulated stick (FakeStick: a
//      usb::Device that answers the RTL2832U's vendor requests and keeps an
//      I2C register file for an E4000), checking the registers it leaves;
//    * the FC0013 (D52): its PLL registers against librtlsdr's own C code
//      (golden values from a write-for-write comparison, spec E83), its
//      gain steps, and RtlSdr's own gain control fed clipping and quiet
//      samples through the stream (FakeFc0013).
//
//  Contributing
//  ------------
//  FakeStick decodes requests the way Rtl2832u.cpp encodes them (value =
//  address, index = block | 0x10 for writes).  To test another tuner, give
//  it a register file at that tuner's I2C address.
// ============================================================================
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rtlsdr/E4000.h"
#include "rtlsdr/FC0013.h"
#include "rtlsdr/RtlSdr.h"

using rtlsdr::detail::E4000;

namespace {

int g_pass = 0, g_fail = 0;

void check(bool ok, const std::string& what) {
    if (ok) ++g_pass;
    else {
        ++g_fail;
        std::printf("FAIL  %s\n", what.c_str());
    }
}

// A simulated RTL2832U with (optionally) an E4000 on its I2C bus.
class FakeStick : public usb::Device {
public:
    explicit FakeStick(bool withE4000) : e4k(withE4000), i2cReg(0) {
        if (e4k) tuner[0x02] = E4000::kChipId;
    }

    std::map<int, std::uint8_t> demod;   // (page << 16) | address -> value
    std::map<int, std::uint8_t> tuner;   // E4000 registers
    bool e4k;
    std::uint8_t i2cReg;                 // the register the next I2C read starts at

    int control(std::uint8_t requestType, std::uint8_t, std::uint16_t value, std::uint16_t index, std::uint8_t* data,
                std::uint16_t length, unsigned) {
        const bool write = (requestType & 0x80) == 0;
        const unsigned block = index & 0xff00u;
        if (block == 0x0600) {  // I2C
            if (value != E4000::kAddress || !e4k) return -1;  // nobody at that address: NAK
            if (write) {
                if (length < 1) return -1;
                i2cReg = data[0];
                for (std::uint16_t i = 1; i < length; ++i) tuner[static_cast<std::uint8_t>(data[0] + i - 1)] = data[i];
                return length;
            }
            for (std::uint16_t i = 0; i < length; ++i) data[i] = readTuner(static_cast<std::uint8_t>(i2cReg + i));
            return length;
        }
        if (block == 0x0000 && (value & 0xff) == 0x20) {  // demodulator: value = address << 8 | 0x20
            const int page = index & 0x0f;
            const int address = value >> 8;
            for (std::uint16_t i = 0; i < length; ++i) {
                if (write) demod[(page << 16) | (address + i)] = data[i];
                else data[i] = demod.count((page << 16) | (address + i)) ? demod[(page << 16) | (address + i)] : 0;
            }
            return length;
        }
        // USB and SYS blocks: accept writes, read zeros.
        if (!write)
            for (std::uint16_t i = 0; i < length; ++i) data[i] = 0;
        return length;
    }
    int bulkRead(std::uint8_t, std::uint8_t*, std::size_t, unsigned) { return 0; }
    bool startStream(std::uint8_t, std::size_t, int, usb::BulkCallback) { return true; }
    void stopStream() {}
    std::string lastError() const { return "NAK"; }

    std::uint8_t reg(std::uint8_t r) { return tuner.count(r) ? tuner[r] : 0; }
    std::uint8_t demodReg(int page, int address) { return demod[(page << 16) | address]; }
    // The RTL2832U's digital IF (page 1 regs 0x19-0x1b, 22-bit two's
    // complement of -IF * 2^22 / 28.8 MHz), in Hz.
    double ifHz() {
        std::int32_t m = ((demodReg(1, 0x19) & 0x3f) << 16) | (demodReg(1, 0x1a) << 8) | demodReg(1, 0x1b);
        if (m & 0x200000) m -= 0x400000;
        return -static_cast<double>(m) * 28.8e6 / 4194304.0;
    }
    // The E4000's oscillator from its PLL registers (Hz).
    double loHz() {
        static const int kR[] = {2, 4, 6, 8};
        static const int kR3[] = {0, 8, 12, 16, 24, 32, 40, 48};
        const int s7 = reg(0x0d);
        const int r = s7 & 0x08 ? kR3[s7 & 7] : kR[s7 & 3];
        return 28.8e6 * (reg(0x09) + (reg(0x0a) | (reg(0x0b) << 8)) / 65536.0) / (r ? r : 2);
    }

private:
    std::uint8_t readTuner(std::uint8_t r) {
        std::uint8_t v = reg(r);
        if (r == 0x07) {
            // SYNTH1 [0]: the PLL locks except in the 1.1-1.25 GHz stretch.
            const double fosc = 28.8e6;
            const int synth7 = reg(0x0d);
            static const int kR[] = {2, 4, 6, 8};  // R for two-phase rows (index 0..3)
            static const int kR3[] = {0, 8, 12, 16, 24, 32, 40, 48};  // three-phase rows (index 1..7)
            const int r8 = synth7 & 0x08 ? kR3[synth7 & 7] : kR[synth7 & 3];
            const double flo = fosc * (reg(0x09) + (reg(0x0a) | (reg(0x0b) << 8)) / 65536.0) / (r8 ? r8 : 2);
            v = static_cast<std::uint8_t>((v & ~1) | (flo >= 1.1e9 && flo < 1.25e9 ? 0 : 1));
        }
        return v;
    }
};

void testArithmetic() {
    // 100 MHz from 28.8 MHz: R = 32 (below 108.3 MHz), three-phase.
    E4000::Pll p = E4000::computePll(28800000, 100000000);
    check(p.r == 32 && p.synth7 == 0x0d && p.z == 111 && p.x == 7281 && p.flo == 99999989,
          "E4000 PLL: 100 MHz -> R 32, Z 111, X 7281, 99 999 989 Hz (librtlsdr's arithmetic)");
    // Every frequency of the range is reached within one PLL step.
    bool all = true;
    for (double f = 52e6; f <= 2.2e9; f += 997e3) {
        E4000::Pll q = E4000::computePll(28800000, static_cast<std::uint32_t>(f));
        const double step = 28.8e6 / 65536.0 / q.r;
        if (q.flo == 0 || std::fabs(q.flo - f) > step + 1) {
            all = false;
            std::printf("  %.0f Hz -> %u (R %d)\n", f, q.flo, q.r);
            break;
        }
    }
    check(all, "E4000 PLL: 52 MHz to 2.2 GHz, every 997 kHz, within one fractional step");
    check(E4000::computePll(28800000, 51000000).flo == 0 && E4000::computePll(28800000, 2300000000u).flo == 0,
          "E4000 PLL: below 52 MHz and above 2.2 GHz refused");
    check(E4000::computePll(15000000, 100000000).flo == 0 && E4000::computePll(31000000, 100000000).flo == 0,
          "E4000 PLL: a crystal outside 16-30 MHz refused");
    check(E4000::computePll(28800000, 1500000000u).r == 2 && E4000::computePll(28800000, 1500000000u).synth7 == 0,
          "E4000 PLL: above 1.2 GHz, R 2 and two-phase mixing");
    check(E4000::bandOf(139999999) == 0 && E4000::bandOf(140000000) == 1 && E4000::bandOf(349999999) == 1 &&
              E4000::bandOf(350000000) == 2 && E4000::bandOf(1134999999) == 2 && E4000::bandOf(1135000000) == 3,
          "E4000 bands: VHF2 / VHF3 / UHF / L edges at 140, 350 and 1135 MHz");
    check(E4000::rfFilterOf(2, 970000000) == 15 && E4000::rfFilterOf(2, 361000000) == 0 &&
              E4000::rfFilterOf(3, 1490000000) == 6 && E4000::rfFilterOf(0, 100000000) == 0,
          "E4000 RF filter: the nearest centre of the band's table");
    int lna = -1, mixer = -1;
    E4000::gainCodes(42, lna, mixer);
    bool top = lna == 14 && mixer == 12;
    E4000::gainCodes(-1, lna, mixer);
    bool bottom = lna == 0 && mixer == 4;
    E4000::gainCodes(29, lna, mixer);
    bool mid = lna == 13 && mixer == 4;
    E4000::gainCodes(30, lna, mixer);  // snaps to 29
    check(top && bottom && mid && lna == 13, "E4000 gain: LNA and mixer codes for 42, -1, 29 dB (and 30 -> 29)");
}

void testStick() {
    usb::DeviceInfo info;
    info.vendorId = 0x0bda;
    info.productId = 0x2838;
    info.product = "NESDR SMArt XTR";

    rtlsdr::RtlSdr none;
    check(!none.open(std::unique_ptr<usb::Device>(new FakeStick(false)), info) &&
              none.error().find("unsupported tuner") != std::string::npos,
          "RtlSdr: a stick with no known tuner reports it");

    FakeStick* fake = new FakeStick(true);
    rtlsdr::RtlSdr sdr;
    const bool opened = sdr.open(std::unique_ptr<usb::Device>(fake), info);
    check(opened && sdr.tunerName() == "E4000", "RtlSdr: the E4000 is found at 0xc8 (" + sdr.error() + ")");
    if (!opened) return;
    check(fake->demodReg(0, 0x08) == 0xcd && fake->demodReg(1, 0xb1) == 0x1b && fake->demodReg(1, 0x15) == 0x00,
          "E4000 open: both ADCs, zero-IF mode, spectrum not inverted");
    check(fake->demodReg(1, 0x19) == 0 && fake->demodReg(1, 0x1a) == 0 && fake->demodReg(1, 0x1b) == 0,
          "E4000 open: no digital IF shift");
    check((fake->reg(0x00) & 0x07) == 0x07 && fake->reg(0x7a) == 0x96 && fake->reg(0x86) == 0x51,
          "E4000 open: reset, clock output off, reference values written");
    check((fake->reg(0x1a) & 0x0f) == 0x09 && (fake->reg(0x20) & 1) == 1, "E4000 open: automatic gain by default");
    std::vector<double> g = sdr.gains();
    check(g.size() == 14 && g.front() == -1.0 && g.back() == 42.0, "RtlSdr: the E4000's 14 gain steps, -1 to 42 dB");
    check(sdr.maximumFrequency() == 2200000000u && sdr.minimumFrequency() == 52000000u,
          "RtlSdr: the E4000's range, 52 MHz to 2.2 GHz");

    check(sdr.setSampleRate(2048000), "RtlSdr: 2.048 MS/s");
    // D41: a HackRF's rate is refused and the rate in use is kept (it was
    // reported as 0 S/s once refused at the first setting, and crashed the DSP).
    check(!sdr.setSampleRate(20000000) && sdr.sampleRate() > 2000000, "RtlSdr: 20 MS/s refused, the rate in use kept");
    check(rtlsdr::RtlSdr::supportsRate(225001) && rtlsdr::RtlSdr::supportsRate(300000) &&
              !rtlsdr::RtlSdr::supportsRate(300001) && !rtlsdr::RtlSdr::supportsRate(900000) &&
              rtlsdr::RtlSdr::supportsRate(900001) && rtlsdr::RtlSdr::supportsRate(3200000) &&
              !rtlsdr::RtlSdr::supportsRate(3200001) && !rtlsdr::RtlSdr::supportsRate(225000),
          "RtlSdr::supportsRate: 225001-300000 and 900001-3200000 S/s, as librtlsdr");
    check(sdr.offsetTuning(), "E4000: offset tuning on by default");
    check((fake->reg(0x10) >> 4) == 11 && (fake->reg(0x11) >> 4) == 11 && (fake->reg(0x12) & 0x1f) == 12 &&
              (fake->reg(0x12) & 0x20) == 0,
          "E4000 bandwidth with offset tuning: the filters at twice the offset (3.48 MHz: mixer, RC and channel 3.4 MHz)");
    check(std::fabs(fake->ifHz() - 1740800) < 10, "offset tuning: the RTL2832U's IF is the offset, 0.85 x 2.048 MS/s = 1.7408 MHz");

    check(sdr.setCenterFrequency(100000000) && sdr.pllLocked(), "RtlSdr: 100 MHz tuned, PLL locked");
    check(std::fabs(fake->loHz() - (100e6 - 1740800)) < 500 && fake->reg(0x0d) == 0x0d && fake->reg(0x78) == 3 &&
              ((fake->reg(0x07) >> 1) & 3) == 0,
          "E4000 at 100 MHz: the oscillator 1.7408 MHz below (the DC spike out of the band), R 32, VHF2, bias 3");
    check(sdr.setCenterFrequency(1500000000u) && sdr.pllLocked(), "RtlSdr: 1.5 GHz tuned");
    check(((fake->reg(0x07) >> 1) & 3) == 3 && fake->reg(0x78) == 0 && (fake->reg(0x10) & 0x0f) == 6,
          "E4000 at 1.5 GHz: L band, bias 0, RF filter 6 (1490 MHz)");
    check(sdr.setCenterFrequency(1200000000u) && !sdr.pllLocked(),
          "RtlSdr: 1.2 GHz is set but reports the PLL unlocked (the E4000's gap)");
    check(!sdr.setCenterFrequency(2500000000u), "RtlSdr: 2.5 GHz refused (above the E4000)");

    check(sdr.setGain(42) && (fake->reg(0x14) & 0x0f) == 14 && (fake->reg(0x15) & 1) == 1 &&
              (fake->reg(0x1a) & 0x0f) == 0 && (fake->reg(0x20) & 1) == 0,
          "E4000 manual gain 42 dB: LNA 30 dB, mixer 12 dB, both manual");
    check(sdr.setGain(20) && (fake->reg(0x14) & 0x0f) == 10 && (fake->reg(0x15) & 1) == 0,
          "E4000 manual gain 20 dB -> 19 dB: LNA 15 dB, mixer 4 dB");
    check((fake->reg(0x16) & 1) == 1, "E4000 manual gain: IF stage 1 at +6 dB");
    check(sdr.setAutoGain() && (fake->reg(0x1a) & 0x0f) == 0x09 && (fake->reg(0x20) & 1) == 1 &&
              (fake->reg(0x16) & 1) == 0,
          "E4000 automatic gain: the chip's LNA and mixer AGC, IF stage 1 at -3 dB (no ADC clipping)");

    // Direct sampling below the tuner, then back.
    check(sdr.setDirectSampling(2) && sdr.minimumFrequency() == 0, "RtlSdr: direct sampling (Q) chosen");
    check(sdr.setCenterFrequency(10000000) && fake->demodReg(0, 0x06) == 0x90 && (fake->reg(0x00) & 0x02) == 0,
          "E4000: 10 MHz goes to direct sampling, the tuner in standby");
    check(sdr.setCenterFrequency(100000000) && fake->demodReg(1, 0x15) == 0x00 && fake->demodReg(1, 0xb1) == 0x1b &&
              std::fabs(fake->ifHz() - 1740800) < 10 && (fake->reg(0x00) & 0x02) != 0,
          "E4000: back at 100 MHz, the offset IF again, not inverted, tuner awake");
    check(sdr.setFrequencyCorrection(25) && sdr.setCenterFrequency(100000000) &&
              std::fabs(fake->loHz() * 28800720.0 / 28.8e6 - (100e6 - 1740800)) < 600,
          "RtlSdr: a ppm correction re-tunes the E4000 from the corrected crystal");
    // Offset tuning off: zero IF, the oscillator on the frequency (librtlsdr without offset tuning).
    sdr.setFrequencyCorrection(0);
    check(sdr.setOffsetTuning(false) && !sdr.offsetTuning() && std::fabs(fake->ifHz()) < 10 && fake->reg(0x09) == 111 &&
              std::fabs(fake->loHz() - 100e6) < 500,
          "offset tuning off: IF 0 and the oscillator on 100 MHz (Z 111)");
    check((fake->reg(0x12) & 0x1f) == 31, "offset tuning off: the filters back to the rate (channel 2.15 MHz)");
    check(sdr.setOffsetTuning(true) && std::fabs(fake->ifHz() - 1740800) < 10, "and on again");
    check(sdr.setSampleRate(2400000) && std::fabs(fake->ifHz() - 2040000) < 10 &&
              std::fabs(fake->loHz() - (100e6 - 2040000)) < 500,
          "a new rate moves the offset (2.4 MS/s: 2.04 MHz) and re-tunes");
    sdr.close();
}

}  // namespace

// ------------------------------------------------------------- FC0013 --

// A simulated RTL2832U with an FC0013 at 0xc6 (id 0xa3 at register 0); the
// stream's callback is kept so a test can push samples through it.
class FakeFc0013 : public usb::Device {
public:
    FakeFc0013() : i2cReg(0) { tuner[0x00] = rtlsdr::detail::FC0013::kChipId; }
    std::map<int, std::uint8_t> tuner;
    std::uint8_t i2cReg;
    std::mutex m;
    usb::BulkCallback stream;
    int control(std::uint8_t requestType, std::uint8_t, std::uint16_t value, std::uint16_t index, std::uint8_t* data,
                std::uint16_t length, unsigned) {
        const bool write = (requestType & 0x80) == 0;
        if ((index & 0xff00u) == 0x0600) {
            if (value != rtlsdr::detail::FC0013::kAddress) return -1;
            std::lock_guard<std::mutex> l(m);
            if (write) {
                if (length < 1) return -1;
                i2cReg = data[0];
                for (std::uint16_t i = 1; i < length; ++i) tuner[static_cast<std::uint8_t>(data[0] + i - 1)] = data[i];
                return length;
            }
            for (std::uint16_t i = 0; i < length; ++i) {
                const int r = static_cast<std::uint8_t>(i2cReg + i);
                data[i] = tuner.count(r) ? tuner[r] : 0;
            }
            return length;
        }
        if (!write)
            for (std::uint16_t i = 0; i < length; ++i) data[i] = 0;
        return length;
    }
    int bulkRead(std::uint8_t, std::uint8_t*, std::size_t, unsigned) { return 0; }
    bool startStream(std::uint8_t, std::size_t, int, usb::BulkCallback cb) {
        stream = cb;
        return true;
    }
    void stopStream() {}
    std::string lastError() const { return "NAK"; }
    std::uint8_t reg(int r) {
        std::lock_guard<std::mutex> l(m);
        return tuner.count(r) ? tuner[r] : 0;
    }
};

void testFc0013() {
    using rtlsdr::detail::FC0013;
    std::printf("\n== FC0013 (D52)\n");
    // Registers 1-6 as librtlsdr's fc0013_set_params() writes them (28.8 MHz
    // crystal, 6 MHz), from the write-for-write comparison with its C code.
    struct Golden {
        std::uint32_t hz;
        std::uint8_t r[6];
    } golden[] = {{100000000, {0x06, 0x1b, 0x1c, 0x71, 0x87, 0xaa}},
                  {145800000, {0x03, 0x1e, 0x00, 0x00, 0x27, 0xa8}},
                  {433920000, {0x09, 0x1d, 0x08, 0x88, 0x27, 0xaa}},
                  {1090000000, {0x07, 0x12, 0x31, 0xc7, 0x0f, 0xa2}}};
    int same = 0;
    for (std::size_t g = 0; g < sizeof golden / sizeof golden[0]; ++g) {
        const FC0013::Pll p = FC0013::computePll(28800000, golden[g].hz, FC0013::kBandwidth);
        bool ok = p.ok;
        for (int i = 0; i < 6; ++i) ok = ok && p.reg[i + 1] == golden[g].r[i];
        if (ok) ++same;
        else std::printf("      %u Hz: r1..6 %02x %02x %02x %02x %02x %02x\n", golden[g].hz, p.reg[1], p.reg[2], p.reg[3], p.reg[4], p.reg[5], p.reg[6]);
    }
    check(same == 4, "FC0013: PLL registers as librtlsdr's at 100, 145.8, 433.92 and 1090 MHz");
    check(!FC0013::computePll(28800000, 949628951u, FC0013::kBandwidth).ok,
          "FC0013: 949.63 MHz has no valid PLL setting (librtlsdr refuses it too)");
    check(FC0013::vhfTrackBits(150000000) == 0x1c && FC0013::vhfTrackBits(200000000) == 0x0c && FC0013::vhfTrackBits(250000000) == 0x04 &&
              FC0013::vhfTrackBits(433920000) == 0x1c,
          "FC0013: the VHF tracking filter by frequency (7 below 177.5 MHz, 3 to 205.5, 1 to 300, UHF)");
    check(FC0013::lnaCode(-99) == 0x02 && FC0013::lnaCode(58) == 0x0f && FC0013::lnaCode(197) == 0x10 && FC0013::lnaCode(500) == 0x10,
          "FC0013: LNA codes from librtlsdr's table (the first at or above, else the last)");

    FakeFc0013* fake = new FakeFc0013;
    rtlsdr::RtlSdr sdr;
    usb::DeviceInfo info;
    check(sdr.open(std::unique_ptr<usb::Device>(fake), info) && sdr.tunerName() == "FC0013", "RtlSdr: an FC0013 found at 0xc6 and opened");
    check(fake->reg(0x07) == 0x2a && fake->reg(0x0c) == 0xfe && (fake->reg(0x14) & 0xe0) == 0x40 && fake->reg(0x08) == 0xff,
          "FC0013: initialised as librtlsdr (0x07 = 0x0a | 0x20, 0x0c = 0xfc | 0x02, 0x14 high bits 0x40, 0x08 = 0xff)");
    const std::vector<double> g = sdr.gains();
    bool ascending = true;
    for (std::size_t i = 1; i < g.size(); ++i) ascending = ascending && g[i] > g[i - 1];
    check(g.size() == 28 && ascending && g.front() == -29.2 && g[5] == -9.9 && g.back() == 19.7,
          "FC0013: 28 gain steps, -29.2 ... 19.7 dB (5 IF-gain steps below librtlsdr's 23)");
    check(sdr.setGain(-21.2) && fake->reg(0x13) == 0x04 && (fake->reg(0x14) & 0x1f) == 0x02 && (fake->reg(0x0d) & 0x08) != 0,
          "FC0013: -21.2 dB = the lowest LNA code with IF gain 0x04, manual mode");
    check(sdr.setGain(18.4) && fake->reg(0x13) == 0x0a && (fake->reg(0x14) & 0x1f) == 0x14, "FC0013: 18.4 dB = LNA 0x14, IF gain librtlsdr's 0x0a");

    // RtlSdr's own gain control: clipping samples move it down at once, quiet ones up.
    sdr.setSampleRate(2048000);
    check(sdr.setAutoGain() && sdr.start([](const std::uint8_t*, std::size_t) {}), "automatic gain on, streaming");
    const std::size_t piece = 16384, decision = 2048000 * 2 / 5;  // (exactly 0.2 s of bytes: 50 pieces)
    std::vector<std::uint8_t> clip(piece), quiet(piece);
    for (std::size_t i = 0; i < piece; ++i) {
        clip[i] = i % 2 ? 255 : 0;
        quiet[i] = static_cast<std::uint8_t>(128 + (i % 3) - 1);
    }
    auto push = [&](const std::vector<std::uint8_t>& b, std::size_t bytes) {
        for (std::size_t n = 0; n < bytes; n += piece) fake->stream(&b[0], piece);
    };
    auto waitIf = [&](std::uint8_t want) {
        for (int i = 0; i < 100; ++i) {
            if (fake->reg(0x13) == want) return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        return false;
    };
    // It starts on -9.9 dB (LNA 0x02, IF 0x0a); clipping: 6 dB down -> -18.0 dB (IF 0x06).
    push(clip, decision);
    check(waitIf(0x06), "clipping samples: down 6 dB at once (-9.9 -> -18.0 dB, IF gain 0x06)");
    push(quiet, decision);
    check(waitIf(0x08), "quiet samples: up 4 dB (-18.0 -> -14.0 dB, IF gain 0x08)");
    push(quiet, decision);
    check(waitIf(0x0a) && (fake->reg(0x14) & 0x1f) == 0x02, "and again (-14.0 -> -9.9 dB: librtlsdr's lowest step, IF 0x0a)");
    sdr.stop();
    sdr.close();
}

int main() {
    testArithmetic();
    testStick();
    testFc0013();
    std::printf("%d checks, %d failed\n", g_pass + g_fail, g_fail);
    return g_fail ? 1 : 0;
}
