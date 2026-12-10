// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/rtlsdr/FC0013.cpp   (internal to src/rtlsdr)
//  Layer:  RTL-SDR driver (in software, no librtlsdr)
//
//  What this file does
//  -------------------
//  Implements FC0013.h: librtlsdr's tuner_fc0013.c and its fc0013_* glue
//  (GPL-2.0-or-later; Copyright 2012 Hans-Frieder Vogt, partly from
//  Fitipower's driver, Copyright 2010 Fitipower Integrated Technology Inc;
//  modified for librtlsdr by Steve Markgraf, Copyright 2012), ported to
//  C++11 value for value (spec D52).  The comments in quotes are the
//  original's.
// ============================================================================
#include "FC0013.h"

#include <cmath>
#include <cstdlib>

namespace rtlsdr {
namespace detail {

namespace {

// fc0013_init(): registers 1 ... 0x15 (index 0 is a dummy, not written).
const std::uint8_t kInit[] = {
    0x00,  // reg. 0x00: dummy
    0x09,  // reg. 0x01
    0x16,  // reg. 0x02
    0x00,  // reg. 0x03
    0x00,  // reg. 0x04
    0x17,  // reg. 0x05
    0x02,  // reg. 0x06: "LPF bandwidth"
    0x0a,  // reg. 0x07: "CHECK"
    0xff,  // reg. 0x08: "AGC Clock divide by 256, AGC gain 1/256, Loop Bw 1/8"
    0x6e,  // reg. 0x09: "Disable LoopThrough, Enable LoopThrough: 0x6f"
    0xb8,  // reg. 0x0a: "Disable LO Test Buffer"
    0x82,  // reg. 0x0b: "CHECK"
    0xfc,  // reg. 0x0c: "depending on AGC Up-Down mode, may need 0xf8"
    0x01,  // reg. 0x0d: "AGC Not Forcing & LNA Forcing, may need 0x02"
    0x00,  // reg. 0x0e
    0x00,  // reg. 0x0f
    0x00,  // reg. 0x10
    0x00,  // reg. 0x11
    0x00,  // reg. 0x12
    0x00,  // reg. 0x13
    0x50,  // reg. 0x14: "DVB-t High Gain, UHF. Middle Gain: 0x48, Low Gain: 0x40"
    0x01,  // reg. 0x15
};
const std::uint8_t kInitXtalBit = 0x20;   // reg 0x07 |= 0x20 (librtlsdr sets it for every crystal)
const std::uint8_t kInitDualMaster = 0x02;  // reg 0x0c |= 0x02 ("dual master", always set in librtlsdr)

// Registers.
const std::uint8_t kRegVcoCal = 0x0e;
const std::uint8_t kRegVhfFilter = 0x07;
const std::uint8_t kRegBand = 0x14;      // UHF / GPS enables (bits 5-7) and the LNA code (bits 0-4)
const std::uint8_t kRegMulti64 = 0x11;   // bit 2: the x64 multiplier
const std::uint8_t kRegVhfTrack = 0x1d;  // bits 2-4: the VHF tracking filter
const std::uint8_t kRegGainMode = 0x0d;  // bit 3: manual gain
const std::uint8_t kRegIfGain = 0x13;
const std::uint8_t kFixedIfGain = 0x0a;  // fc0013_set_gain_mode(): "set a fixed IF-gain for now"

const std::uint32_t kVhfLimit = 300000000;   // VHF filter below, UHF above
const std::uint32_t kHighVcoFrom = 3060000000u;

// fc0013_lna_gains[]: gain in tenths of a dB, the register code.  Ascending;
// the first entry at or above the asked gain is used (the last if none).
const int kLnaGains[][2] = {{-99, 0x02}, {-73, 0x03}, {-65, 0x05}, {-63, 0x04}, {-63, 0x00}, {-60, 0x07}, {-58, 0x01}, {-54, 0x06},
                            {58, 0x0f},  {61, 0x0e},  {63, 0x0d},  {65, 0x0c},  {67, 0x0b},  {68, 0x0a},  {70, 0x09},  {71, 0x08},
                            {179, 0x17}, {181, 0x16}, {182, 0x15}, {184, 0x14}, {186, 0x13}, {188, 0x12}, {191, 0x11}, {197, 0x10}};
const std::size_t kLnaCount = sizeof kLnaGains / sizeof kLnaGains[0];
// rtlsdr_get_tuner_gains(): the steps offered, tenths of a dB (with the
// IF gain at librtlsdr's fixed 0x0a).
const int kGains[] = {-99, -73, -65, -63, -60, -58, -54, 58, 61, 63, 65, 67, 68, 70, 71, 179, 181, 182, 184, 186, 188, 191, 197};
// An addition to librtlsdr (D52): steps below its lowest, made with the IF
// gain (register 0x13, about 2 dB a step) at the lowest LNA code.  librtlsdr's
// fixed 0x0a makes every LNA step from +5.8 dB up clip the RTL2832U's ADC on
// an amplified antenna (38-48 % of the samples at the rails, measured on a
// "Generic RTL2832U" FC0013 stick at 99.4 MHz); the dB are measured there
// against the -9.9 dB step: 0x08 -4.1, 0x06 -8.1, 0x04 -11.3, 0x02 -15.3,
// 0x00 -19.3 dB.
const int kLowLnaTenths = -99;
const int kLowSteps[][2] = {{-292, 0x00}, {-252, 0x02}, {-212, 0x04}, {-180, 0x06}, {-140, 0x08}};  // tenths, IF code

}  // namespace

bool FC0013::probe(Rtl2832u& rtl) {
    rtl.openI2C();
    bool found = false;
    try {
        found = rtl.getI2CReg(kAddress, 0x00) == kChipId;
    } catch (const IoError&) {
        // Nothing at 0xc6: the read NAKs.  Not an error.
    }
    rtl.closeI2C();
    return found;
}

FC0013::FC0013(Rtl2832u& rtl)
    : rtl_(rtl), xtal_(Rtl2832u::kXtalFrequency), pllLocked_(false), offsetTuning_(true), offset_(0) {}

std::uint8_t FC0013::read(std::uint8_t reg) { return rtl_.getI2CReg(kAddress, reg); }

void FC0013::write(std::uint8_t reg, std::uint8_t value) { rtl_.setI2CReg(kAddress, reg, value); }

void FC0013::open() {
    // The RTL2832U for a zero-IF tuner, as librtlsdr leaves it for anything
    // but an R82xx (rtlsdr_init_baseband): I and Q ADCs on, zero-IF mode,
    // no spectrum inversion, no digital IF shift.
    rtl_.setDemodReg(0, 0x08, 0xcd, 1);
    rtl_.setDemodReg(1, 0xb1, 0x1b, 1);
    rtl_.setDemodReg(1, 0x15, 0x00, 1);
    rtl_.setIfFrequency(0, 0);

    rtl_.openI2C();
    try {
        std::uint8_t reg[sizeof kInit];
        for (std::size_t i = 0; i < sizeof kInit; ++i) reg[i] = kInit[i];
        reg[0x07] |= kInitXtalBit;
        reg[0x0c] |= kInitDualMaster;
        for (std::size_t i = 1; i < sizeof kInit; ++i) write(static_cast<std::uint8_t>(i), reg[i]);
    } catch (...) {
        rtl_.closeI2C();
        throw;
    }
    rtl_.closeI2C();
}

bool FC0013::setOffsetTuning(bool on) {
    offsetTuning_ = on;
    return true;
}

void FC0013::setSampleRate(std::uint32_t hz) {
    offset_ = static_cast<std::uint32_t>(static_cast<std::uint64_t>(hz / 2) * 170 / 100);
}

std::uint8_t FC0013::vhfTrackBits(std::uint32_t freq) {
    if (freq <= 177500000) return 0x1c;  // "VHF Track: 7"
    if (freq <= 184500000) return 0x18;  // 6
    if (freq <= 191500000) return 0x14;  // 5
    if (freq <= 198500000) return 0x10;  // 4
    if (freq <= 205500000) return 0x0c;  // 3
    if (freq <= 219500000) return 0x08;  // 2
    if (freq < 300000000) return 0x04;   // 1
    return 0x1c;                         // "UHF and GPS"
}

FC0013::Pll FC0013::computePll(std::uint32_t xtal, std::uint32_t freq, std::uint32_t bandwidth) {
    Pll p;
    p.ok = false;
    p.vcoSelect = false;
    for (int i = 0; i < 7; ++i) p.reg[i] = 0;
    const std::uint32_t xtalHalf = xtal / 2;  // xtal_freq_div_2
    std::uint8_t multi;
    // "select frequency divider and the frequency of VCO"
    if (freq < 37084000) {  // freq * 96 < 3560000000
        multi = 96;
        p.reg[5] = 0x82;
        p.reg[6] = 0x00;
    } else if (freq < 55625000) {  // * 64
        multi = 64;
        p.reg[5] = 0x02;
        p.reg[6] = 0x02;
    } else if (freq < 74167000) {  // * 48
        multi = 48;
        p.reg[5] = 0x42;
        p.reg[6] = 0x00;
    } else if (freq < 111250000) {  // * 32
        multi = 32;
        p.reg[5] = 0x82;
        p.reg[6] = 0x02;
    } else if (freq < 148334000) {  // * 24
        multi = 24;
        p.reg[5] = 0x22;
        p.reg[6] = 0x00;
    } else if (freq < 222500000) {  // * 16
        multi = 16;
        p.reg[5] = 0x42;
        p.reg[6] = 0x02;
    } else if (freq < 296667000) {  // * 12
        multi = 12;
        p.reg[5] = 0x12;
        p.reg[6] = 0x00;
    } else if (freq < 445000000) {  // * 8
        multi = 8;
        p.reg[5] = 0x22;
        p.reg[6] = 0x02;
    } else if (freq < 593334000) {  // * 6
        multi = 6;
        p.reg[5] = 0x0a;
        p.reg[6] = 0x00;
    } else if (freq < 950000000) {  // * 4 < 3800000000
        multi = 4;
        p.reg[5] = 0x12;
        p.reg[6] = 0x02;
    } else {
        multi = 2;
        p.reg[5] = 0x0a;
        p.reg[6] = 0x02;
    }
    p.multi = multi;
    // (f_vco = freq * multi: a 32-bit product in C, then widened)
    const std::uint64_t fVco = static_cast<std::uint32_t>(freq * static_cast<std::uint32_t>(multi));
    if (fVco >= kHighVcoFrom) {
        p.reg[6] |= 0x08;
        p.vcoSelect = true;
    }
    // "From divided value (XDIV) determined the FA and FP value"
    std::uint16_t xdiv = static_cast<std::uint16_t>(fVco / xtalHalf);
    if ((fVco - static_cast<std::uint64_t>(xdiv) * xtalHalf) >= (xtalHalf / 2)) ++xdiv;
    std::uint8_t pm = static_cast<std::uint8_t>(xdiv / 8);
    std::uint8_t am = static_cast<std::uint8_t>(xdiv - (8 * pm));
    if (am < 2) {
        am = static_cast<std::uint8_t>(am + 8);
        pm = static_cast<std::uint8_t>(pm - 1);
    }
    if (pm > 31) {
        p.reg[1] = static_cast<std::uint8_t>(am + (8 * (pm - 31)));
        p.reg[2] = 31;
    } else {
        p.reg[1] = am;
        p.reg[2] = pm;
    }
    if (p.reg[1] > 15 || p.reg[2] < 0x0b) return p;  // "no valid PLL combination found"
    p.reg[6] |= 0x20;  // "fix clock out"
    // "From VCO frequency determines the XIN (fractional part of Delta Sigma
    // PLL) and divided value (XDIV)"
    std::uint16_t xin = static_cast<std::uint16_t>((fVco - (fVco / xtalHalf) * xtalHalf) / 1000);
    xin = static_cast<std::uint16_t>((static_cast<int>(xin) << 15) / static_cast<int>(xtalHalf / 1000));
    if (xin >= 16384) xin = static_cast<std::uint16_t>(xin + 32768);
    p.reg[3] = static_cast<std::uint8_t>(xin >> 8);
    p.reg[4] = static_cast<std::uint8_t>(xin & 0xff);
    p.reg[6] &= 0x3f;  // "bits 6 and 7 describe the bandwidth"
    if (bandwidth == 6000000) p.reg[6] |= 0x80;
    else if (bandwidth == 7000000) p.reg[6] |= 0x40;
    p.reg[5] |= 0x07;  // "modified for Realtek demod"
    p.ok = true;
    return p;
}

// fc0013_set_freq() -> fc0013_set_params(freq, 6 MHz).
std::int64_t FC0013::setFrequency(std::int64_t freq) {
    pllLocked_ = false;
    // Offset tuning: the oscillator sits `offset` below (librtlsdr:
    // set_freq(freq - offs_freq)); the RTL2832U's IF mixer moves it back.
    const std::int64_t lo = freq - static_cast<std::int64_t>(intermediateFrequency());
    if (lo <= 0 || lo > static_cast<std::int64_t>(0xffffffffu)) return 0;
    const std::uint32_t f = static_cast<std::uint32_t>(lo);
    const Pll p = computePll(xtal_, f, kBandwidth);
    // fc0013_set_vhf_track()
    const std::uint8_t track = read(kRegVhfTrack);
    write(kRegVhfTrack, static_cast<std::uint8_t>((track & 0xe3) | vhfTrackBits(f)));
    // The VHF filter below 300 MHz; UHF above ("enable UHF & disable GPS").
    const std::uint8_t vhf = read(kRegVhfFilter);
    const std::uint8_t band = read(kRegBand);
    if (f < kVhfLimit) {
        write(kRegVhfFilter, static_cast<std::uint8_t>(vhf | 0x10));
        write(kRegBand, static_cast<std::uint8_t>(band & 0x1f));
    } else {
        write(kRegVhfFilter, static_cast<std::uint8_t>(vhf & 0xef));
        write(kRegBand, static_cast<std::uint8_t>((band & 0x1f) | 0x40));
    }
    if (!p.ok) return 0;  // (librtlsdr: "no valid PLL combination found"; the filters are set already, as there)
    std::uint8_t reg6 = p.reg[6];
    for (int i = 1; i <= 6; ++i) write(static_cast<std::uint8_t>(i), p.reg[i]);
    const std::uint8_t m64 = read(kRegMulti64);
    write(kRegMulti64, static_cast<std::uint8_t>(p.multi == 64 ? (m64 | 0x04) : (m64 & 0xfb)));
    // "VCO Calibration", "VCO Re-Calibration if needed"
    write(kRegVcoCal, 0x80);
    write(kRegVcoCal, 0x00);
    write(kRegVcoCal, 0x00);
    const std::uint8_t cal = static_cast<std::uint8_t>(read(kRegVcoCal) & 0x3f);
    // "vco selection": the other VCO band when the calibration ran to its end.
    if (p.vcoSelect ? cal > 0x3c : cal < 0x02) {
        reg6 = static_cast<std::uint8_t>(p.vcoSelect ? (reg6 & ~0x08) : (reg6 | 0x08));
        write(0x06, reg6);
        write(kRegVcoCal, 0x80);
        write(kRegVcoCal, 0x00);
    }
    pllLocked_ = true;
    return freq;
}

// fc0013_set_gain_mode(): bit 3 of 0x0d; the IF gain fixed.
void FC0013::setGainMode(bool manual) {
    std::uint8_t mode = read(kRegGainMode);
    mode = manual ? static_cast<std::uint8_t>(mode | (1 << 3)) : static_cast<std::uint8_t>(mode & ~(1 << 3));
    write(kRegGainMode, mode);
    write(kRegIfGain, kFixedIfGain);
}

void FC0013::setAutoGain() { setGainMode(false); }

std::uint8_t FC0013::lnaCode(int tenths) {
    for (std::size_t i = 0; i < kLnaCount; ++i)
        if (kLnaGains[i][0] >= tenths || i + 1 == kLnaCount) return static_cast<std::uint8_t>(kLnaGains[i][1]);
    return static_cast<std::uint8_t>(kLnaGains[kLnaCount - 1][1]);
}

// rtlsdr_set_tuner_gain_mode(manual) + fc0013_set_lna_gain(tenths); below
// librtlsdr's lowest step, the lowest LNA code with a lower IF gain (D52).
void FC0013::setManualGain(double dB) {
    setGainMode(true);
    int tenths = static_cast<int>(std::floor(dB * 10 + 0.5));
    const std::size_t lows = sizeof kLowSteps / sizeof kLowSteps[0];
    int ifCode = -1;
    // Below halfway to librtlsdr's lowest step: the nearest IF-gain step.
    if (tenths < (kLowSteps[lows - 1][0] + kLowLnaTenths) / 2) {
        std::size_t best = 0;
        for (std::size_t i = 1; i < lows; ++i)
            if (std::abs(kLowSteps[i][0] - tenths) < std::abs(kLowSteps[best][0] - tenths)) best = i;
        ifCode = kLowSteps[best][1];
        tenths = kLowLnaTenths;
    }
    const std::uint8_t band = read(kRegBand);
    write(kRegBand, static_cast<std::uint8_t>((band & 0xe0) | lnaCode(tenths)));
    if (ifCode >= 0) write(kRegIfGain, static_cast<std::uint8_t>(ifCode));
}

std::vector<double> FC0013::gainSteps() const {
    std::vector<double> steps;
    for (std::size_t i = 0; i < sizeof kLowSteps / sizeof kLowSteps[0]; ++i) steps.push_back(kLowSteps[i][0] / 10.0);
    for (std::size_t i = 0; i < sizeof kGains / sizeof kGains[0]; ++i) steps.push_back(kGains[i] / 10.0);
    return steps;
}

}  // namespace detail
}  // namespace rtlsdr
