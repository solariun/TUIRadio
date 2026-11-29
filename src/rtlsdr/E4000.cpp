// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/rtlsdr/E4000.cpp
//  Layer:  RTL-SDR driver (in software, no librtlsdr)
//
//  What this file does
//  -------------------
//  The Elonics E4000 tuner (see E4000.h): initialisation, the fractional-N
//  PLL, band and RF filter selection, IF filters, LNA/mixer gain and the
//  chip's automatic gain.
//
//  How it fits in
//  --------------
//  Port of librtlsdr's tuner_e4k.c and the e4000_* functions of librtlsdr.c
//  (GPL-2.0+, Copyright 2012 Harald Welte <laforge@gnumonks.org>, Sylvain
//  Munaut, Dimitri Stolnikov, Hoernchen, Steve Markgraf).  Register names
//  in the comments are the data sheet's (E4K_REG_*).
//
//  Contributing
//  ------------
//  Each table below is librtlsdr's, in the same order; keep them that way
//  so the two can be compared line by line.  Every register write goes
//  through write() / setMask(); the I2C repeater is RtlSdr's job except in
//  open() and close().
// ============================================================================
#include "E4000.h"

#include <cmath>
#include <cstdlib>

namespace rtlsdr {
namespace detail {

const std::uint8_t E4000::kAddress;
const std::uint8_t E4000::kChipId;
const std::uint32_t E4000::kMinFrequency;
const std::uint64_t E4000::kMaxFrequency;

namespace {

// ---- registers (e4k_reg.h)
const std::uint8_t kMaster1 = 0x00;   // [0] reset, [1] normal (not standby), [2] power-on detect
const std::uint8_t kClkInp = 0x05;
const std::uint8_t kRefClk = 0x06;
const std::uint8_t kSynth1 = 0x07;    // [0] PLL lock, [2:1] band
const std::uint8_t kSynth3 = 0x09;    // Z
const std::uint8_t kSynth4 = 0x0a;    // X low
const std::uint8_t kSynth5 = 0x0b;    // X high
const std::uint8_t kSynth7 = 0x0d;    // [3] three-phase mixing, [2:0] R index
const std::uint8_t kFilt1 = 0x10;     // [7:4] mixer filter, [3:0] RF filter
const std::uint8_t kFilt2 = 0x11;     // [7:4] IF RC filter
const std::uint8_t kFilt3 = 0x12;     // [5] channel filter off, [4:0] channel filter
const std::uint8_t kGain1 = 0x14;     // [3:0] LNA gain
const std::uint8_t kGain2 = 0x15;     // [0] mixer gain 12 dB
const std::uint8_t kGain3 = 0x16;     // IF stages 1-4
const std::uint8_t kGain4 = 0x17;     // IF stages 5-6
const std::uint8_t kAgc1 = 0x1a;      // [3:0] AGC mode
const std::uint8_t kAgc4 = 0x1d;
const std::uint8_t kAgc5 = 0x1e;
const std::uint8_t kAgc6 = 0x1f;
const std::uint8_t kAgc7 = 0x20;      // [0] mixer gain automatic
const std::uint8_t kAgc11 = 0x24;     // [2:0] LNA gain enhancement
const std::uint8_t kDc5 = 0x2d;
const std::uint8_t kDcTime1 = 0x70;
const std::uint8_t kDcTime2 = 0x71;
const std::uint8_t kBias = 0x78;
const std::uint8_t kClkoutPwdn = 0x7a;

const std::uint8_t kAgcModeSerial = 0x0;            // LNA and IF gains set by us
const std::uint8_t kAgcModeIfSerialLnaAuto = 0x9;   // the chip's LNA AGC

const std::uint32_t kPllY = 65536;

std::uint32_t kHz(std::uint32_t k) { return k * 1000u; }

// PLL divider table (pll_vars): below `freq`, R = `mult`, register 0x0d = synth7.
struct PllRow {
    std::uint32_t freqKHz;
    std::uint8_t synth7;
    std::uint8_t mult;
};
const PllRow kPll[] = {
    {72400, (1 << 3) | 7, 48}, {81200, (1 << 3) | 6, 40}, {108300, (1 << 3) | 5, 32}, {162500, (1 << 3) | 4, 24},
    {216600, (1 << 3) | 3, 16}, {325000, (1 << 3) | 2, 12}, {350000, (1 << 3) | 1, 8}, {432000, (0 << 3) | 3, 8},
    {667000, (0 << 3) | 2, 6}, {1200000, (0 << 3) | 1, 4},
};

// RF tracking filter centres (rf_filt_center_uhf / _l), MHz.
const std::uint32_t kRfUhf[] = {360, 380, 405, 425, 450, 475, 505, 540, 575, 615, 670, 720, 760, 840, 890, 970};
const std::uint32_t kRfL[] = {1300, 1320, 1360, 1410, 1445, 1460, 1490, 1530,
                              1560, 1590, 1640, 1660, 1680, 1700, 1720, 1750};

// IF filters, kHz (mix_filter_bw, ifch_filter_bw, ifrc_filter_bw).
const std::uint32_t kMixBw[] = {27000, 27000, 27000, 27000, 27000, 27000, 27000, 27000,
                                4600,  4200,  3800,  3400,  3300,  2700,  2300,  1900};
const std::uint32_t kChanBw[] = {5500, 5300, 5000, 4800, 4600, 4400, 4300, 4100, 3900, 3800, 3700,
                                 3600, 3400, 3300, 3200, 3100, 3000, 2950, 2900, 2800, 2750, 2700,
                                 2600, 2550, 2500, 2450, 2400, 2300, 2280, 2240, 2200, 2150};
const std::uint32_t kRcBw[] = {21400, 21000, 17600, 14700, 12400, 10600, 9000, 7700,
                               6400,  5300,  4400,  3400,  2600,  1800,  1200, 1000};
enum { kFilterMix, kFilterChan, kFilterRc };
struct Field {
    std::uint8_t reg, shift, width;
};
const std::uint32_t* const kFilterBw[] = {kMixBw, kChanBw, kRcBw};
const std::size_t kFilterLen[] = {16, 32, 16};
const Field kFilterField[] = {{kFilt1, 4, 4}, {kFilt3, 0, 5}, {kFilt2, 4, 4}};

// IF stage gains, dB, by stage 1..6 (if_stage*_gain); register fields.
const int kIf1[] = {-3, 6};
const int kIf23[] = {0, 3, 6, 9};
const int kIf4[] = {0, 1, 2, 2};
const int kIf56[] = {3, 6, 9, 12, 15, 15, 15, 15};
const int* const kIfGain[] = {0, kIf1, kIf23, kIf23, kIf4, kIf56, kIf56};
const std::size_t kIfLen[] = {0, 2, 4, 4, 4, 8, 8};
const Field kIfField[] = {{0, 0, 0}, {kGain3, 0, 1}, {kGain3, 1, 2}, {kGain3, 3, 2},
                          {kGain3, 5, 2}, {kGain4, 0, 3}, {kGain4, 3, 3}};

// LNA gain in tenths of a dB -> register code (lnagain).
const int kLna[][2] = {{-50, 0}, {-25, 1}, {0, 4},    {25, 5},    {50, 6},    {75, 7},    {100, 8},
                       {125, 9}, {150, 10}, {175, 11}, {200, 12}, {250, 13}, {300, 14}};
// librtlsdr's e4k_gains, tenths of a dB.
const int kGains[] = {-10, 15, 40, 65, 90, 115, 140, 165, 190, 215, 240, 290, 340, 420};

template <typename T>
std::size_t closest(const T* values, std::size_t n, double target) {
    std::size_t best = 0;
    for (std::size_t i = 1; i < n; ++i)
        if (std::fabs(static_cast<double>(values[i]) - target) < std::fabs(static_cast<double>(values[best]) - target))
            best = i;
    return best;
}

std::uint8_t fieldMask(const Field& f) { return static_cast<std::uint8_t>(((1u << f.width) - 1u) << f.shift); }

}  // namespace

// ---------------------------------------------------------------- statics --

bool E4000::probe(Rtl2832u& rtl) {
    rtl.openI2C();
    bool found = false;
    try {
        found = rtl.getI2CReg(kAddress, 0x02) == kChipId;
    } catch (const IoError&) {
        // Nothing at 0xc8: the read NAKs.  Not an error.
    }
    rtl.closeI2C();
    return found;
}

E4000::Pll E4000::computePll(std::uint32_t fosc, std::uint32_t flo) {
    Pll p = {0, 0, 2, 0, 0};
    // is_fosc_valid(); and the tuner's range (an addition: librtlsdr lets
    // the PLL try anything and reports no lock).
    if (fosc < 16000000u || fosc > 30000000u) return p;
    if (flo < kMinFrequency || flo > kMaxFrequency) return p;
    for (std::size_t i = 0; i < sizeof kPll / sizeof kPll[0]; ++i)
        if (flo < kHz(kPll[i].freqKHz)) {
            p.synth7 = kPll[i].synth7;
            p.r = kPll[i].mult;
            break;
        }
    const std::uint64_t fvco = static_cast<std::uint64_t>(flo) * p.r;
    const std::uint64_t z = fvco / fosc;
    if (z > 255) return p;  // (an addition: Z is 8 bits; only a slow crystal near 2.2 GHz gets here)
    const std::uint64_t remainder = fvco - static_cast<std::uint64_t>(fosc) * z;
    const std::uint64_t x = remainder * kPllY / fosc;  // < 65536
    const std::uint64_t reached =
        (static_cast<std::uint64_t>(fosc) * z + static_cast<std::uint64_t>(fosc) * x / kPllY) / p.r;
    p.z = static_cast<std::uint8_t>(z);
    p.x = static_cast<std::uint16_t>(x);
    p.flo = static_cast<std::uint32_t>(reached);
    return p;
}

int E4000::bandOf(std::uint32_t flo) {
    if (flo < 140000000u) return 0;   // VHF2
    if (flo < 350000000u) return 1;   // VHF3
    if (flo < 1135000000u) return 2;  // UHF
    return 3;                         // L
}

int E4000::rfFilterOf(int band, std::uint32_t flo) {
    const double mhz = flo / 1e6;
    if (band == 2) return static_cast<int>(closest(kRfUhf, 16, mhz));
    if (band == 3) return static_cast<int>(closest(kRfL, 16, mhz));
    return 0;  // VHF: no tracking filter choice
}

void E4000::gainCodes(double dB, int& lnaCode, int& mixerGain) {
    const int g = kGains[closest(kGains, sizeof kGains / sizeof kGains[0], dB * 10)];
    mixerGain = g > 340 ? 12 : 4;
    int lna = g - mixerGain * 10;
    if (lna > 300) lna = 300;
    lnaCode = 0;
    for (std::size_t i = 0; i < sizeof kLna / sizeof kLna[0]; ++i)
        if (kLna[i][0] == lna) lnaCode = kLna[i][1];
}

std::vector<double> E4000::gainSteps() const {
    std::vector<double> steps;
    for (std::size_t i = 0; i < sizeof kGains / sizeof kGains[0]; ++i) steps.push_back(kGains[i] / 10.0);
    return steps;
}

// ------------------------------------------------------------- registers --

E4000::E4000(Rtl2832u& rtl)
    : rtl_(rtl), fosc_(Rtl2832u::kXtalFrequency), pllLocked_(false), offsetTuning_(true), offset_(0), rate_(0) {}

bool E4000::setOffsetTuning(bool on) {
    offsetTuning_ = on;
    return true;
}

void E4000::setSampleRate(std::uint32_t hz) {
    rate_ = hz;
    offset_ = static_cast<std::uint32_t>(static_cast<std::uint64_t>(hz / 2) * 170 / 100);
}

std::uint8_t E4000::read(std::uint8_t reg) { return rtl_.getI2CReg(kAddress, reg); }

void E4000::write(std::uint8_t reg, std::uint8_t value) { rtl_.setI2CReg(kAddress, reg, value); }

// e4k_reg_set_mask(): read, change the masked bits, write only if changed.
void E4000::setMask(std::uint8_t reg, std::uint8_t mask, std::uint8_t value) {
    const std::uint8_t old = read(reg);
    const std::uint8_t now = static_cast<std::uint8_t>((old & ~mask) | (value & mask));
    if (now != old) write(reg, now);
}

void E4000::setIfStageGain(int stage, int dB) {
    if (stage < 1 || stage > 6) return;
    for (std::size_t i = 0; i < kIfLen[stage]; ++i)
        if (kIfGain[stage][i] == dB) {
            const Field& f = kIfField[stage];
            setMask(f.reg, fieldMask(f), static_cast<std::uint8_t>(i << f.shift));
            return;
        }
}

void E4000::setIfFilter(int filter, std::uint32_t hz) {
    const std::size_t i = closest(kFilterBw[filter], kFilterLen[filter], hz / 1000.0);
    const Field& f = kFilterField[filter];
    setMask(f.reg, fieldMask(f), static_cast<std::uint8_t>(i << f.shift));
}

// e4k_enable_manual_gain()
void E4000::setManualMode(bool manual) {
    if (manual) {
        setMask(kAgc1, 0x0f, kAgcModeSerial);  // LNA gain: ours
        setMask(kAgc7, 0x01, 0);               // mixer gain: ours
    } else {
        setMask(kAgc1, 0x0f, kAgcModeIfSerialLnaAuto);  // LNA gain: the chip's AGC
        setMask(kAgc7, 0x01, 1);                        // mixer gain: automatic
        setMask(kAgc11, 0x07, 0);                       // no LNA gain enhancement
    }
}

// e4k_band_set()
void E4000::setBand(int band) {
    write(kBias, band == 3 ? 0 : 3);
    // librtlsdr: without clearing the band bits first there is a gap
    // between 325 and 350 MHz.
    setMask(kSynth1, 0x06, 0);
    setMask(kSynth1, 0x06, static_cast<std::uint8_t>(band << 1));
}

// --------------------------------------------------------------- the API --

void E4000::open() {
    // The RTL2832U for a zero-IF tuner (librtlsdr's direct-sampling-off
    // path for anything but an R82xx): I and Q ADCs on, zero-IF mode, no
    // spectrum inversion, no digital IF shift.
    rtl_.setDemodReg(0, 0x08, 0xcd, 1);  // page 0 reg 0x08: ADC_I and ADC_Q on
    rtl_.setDemodReg(1, 0xb1, 0x1b, 1);  // page 1 reg 0xb1: zero-IF, DC estimation, IQ compensation
    rtl_.setDemodReg(1, 0x15, 0x00, 1);  // page 1 reg 0x15: not inverted
    rtl_.setIfFrequency(0, 0);

    rtl_.openI2C();
    try {
        // A dummy access first: the chip does not acknowledge it.
        try {
            read(0);
        } catch (const IoError&) {
        }
        write(kMaster1, 0x07);  // reset, normal mode, clear the power-on flag
        write(kClkInp, 0x00);   // clock input
        write(kRefClk, 0x00);   // no clock output
        write(kClkoutPwdn, 0x96);
        // magic_init(): undocumented values from Elonics' reference code
        // (0x86: common-mode voltage 850 mV).
        write(0x7e, 0x01);
        write(0x7f, 0xfe);
        write(0x82, 0x00);
        write(0x86, 0x51);
        write(0x87, 0x7f);
        write(0x88, 0x00);
        write(0x89, 0x00);
        write(0x9f, 0x7f);
        write(0xa0, 0x07);
        // LNA AGC thresholds and loop rate.
        write(kAgc4, 0x10);
        write(kAgc5, 0x04);
        write(kAgc6, 0x1a);
        setMask(kAgc1, 0x0f, kAgcModeSerial);
        setMask(kAgc7, 0x01, 0);
        setManualMode(false);  // automatic gain until told otherwise
        // Moderate IF gains (librtlsdr's choice).
        setIfStageGain(1, 6);
        setIfStageGain(2, 0);
        setIfStageGain(3, 0);
        setIfStageGain(4, 0);
        setIfStageGain(5, 9);
        setIfStageGain(6, 9);
        // The narrowest filters, until setBandwidth().
        setIfFilter(kFilterMix, kHz(1900));
        setIfFilter(kFilterRc, kHz(1000));
        setIfFilter(kFilterChan, kHz(2150));
        setMask(kFilt3, 0x20, 0);  // channel filter on
        // No time-variant DC correction, no DC lookup table.
        setMask(kDc5, 0x03, 0);
        setMask(kDcTime1, 0x03, 0);
        setMask(kDcTime2, 0x03, 0);
    } catch (...) {
        rtl_.closeI2C();
        throw;
    }
    rtl_.closeI2C();
}

void E4000::close() {
    rtl_.openI2C();
    try {
        setMask(kMaster1, 0x02, 0);  // standby
    } catch (...) {
        rtl_.closeI2C();
        throw;
    }
    rtl_.closeI2C();
}

std::int64_t E4000::setFrequency(std::int64_t freq) {
    pllLocked_ = false;
    // Offset tuning: the oscillator sits `offset` below (librtlsdr:
    // set_freq(freq - offs_freq)); the RTL2832U's IF mixer moves it back.
    const std::int64_t lo = freq - static_cast<std::int64_t>(intermediateFrequency());
    if (lo < 0 || static_cast<std::uint64_t>(lo) > kMaxFrequency) return 0;
    const Pll p = computePll(fosc_, static_cast<std::uint32_t>(lo));
    if (p.flo == 0) return 0;
    // e4k_tune_params(): R and two/three-phase mixing, Z, X.
    write(kSynth7, p.synth7);
    write(kSynth3, p.z);
    write(kSynth4, static_cast<std::uint8_t>(p.x & 0xff));
    write(kSynth5, static_cast<std::uint8_t>(p.x >> 8));
    // (The VCO calibrates itself.)
    const int band = bandOf(p.flo);
    setBand(band);
    setMask(kFilt1, 0x0f, static_cast<std::uint8_t>(rfFilterOf(band, p.flo)));
    pllLocked_ = (read(kSynth1) & 0x01) != 0;
    return static_cast<std::int64_t>(p.flo) + intermediateFrequency();
}

// Automatic: the chip's LNA and mixer AGC.  An addition to librtlsdr:
// IF stage 1 at -3 dB instead of +6 dB, because with it at +6 the AGC
// drives the RTL2832U's ADC into clipping on ordinary FM signals
// (measured on a NESDR SMArt XTR: -13 dBFS with 0.1% of the samples at
// the rails, against -22 dBFS and none at -3 dB).
void E4000::setAutoGain() {
    setManualMode(false);
    setIfStageGain(1, -3);
}

// e4000_set_gain(): the mixer at 12 dB only for the top step, the LNA for
// the rest.
void E4000::setManualGain(double dB) {
    int lna = 0, mixer = 4;
    gainCodes(dB, lna, mixer);
    setManualMode(true);
    setIfStageGain(1, 6);  // (librtlsdr's value: the steps are calibrated with it)
    setMask(kGain1, 0x0f, static_cast<std::uint8_t>(lna));
    setMask(kGain2, 0x01, mixer == 12 ? 1 : 0);
}

// e4000_set_bw(): all three IF filters to the nearest of the rate.
void E4000::setBandwidth(std::uint32_t hz) {
    // With offset tuning the band reaches offset + rate / 2: librtlsdr opens
    // the filters to twice the offset.
    if (offsetTuning_ && offset_ > 0) hz = 2 * offset_;
    setIfFilter(kFilterMix, hz);
    setIfFilter(kFilterRc, hz);
    setIfFilter(kFilterChan, hz);
}

}  // namespace detail
}  // namespace rtlsdr
