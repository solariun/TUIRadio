// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/rtlsdr/E4000.h   (internal to src/rtlsdr)
//  Layer:  RTL-SDR driver (in software, no librtlsdr)
//
//  What this file does
//  -------------------
//  Declares rtlsdr::detail::E4000, the Elonics E4000 tuner: the chip of the
//  Nooelec NESDR SMArt XTR and of the first generation of RTL-SDR sticks.
//
//  The E4000 is a zero-IF tuner: its fractional-N PLL puts the local
//  oscillator on the wanted frequency and the I/Q mixer hands baseband
//  straight to both of the RTL2832U's ADCs (no digital IF shift, no
//  spectrum inversion).  Range: 52 MHz to 2.2 GHz, with a stretch around
//  1.1-1.25 GHz where the PLL usually does not lock (pllLocked() then says
//  false; the frequency is still set).
//
//    PLL      Flo = Fosc * (Z + X / 65536) / R, R from a table by frequency
//             (2..48, two- or three-phase mixing), Fvco 2.6-3.9 GHz.
//    bands    VHF2 < 140 MHz <= VHF3 < 350 MHz <= UHF < 1135 MHz <= L.
//    filters  an RF tracking filter per band, three IF filters (mixer, RC,
//             channel) set to the sample rate (setBandwidth).
//    gain     LNA (-5..+30 dB) and mixer (4 or 12 dB) together give
//             librtlsdr's 14 steps, -1 to 42 dB; the six IF stages stay at
//             moderate fixed values.  Automatic: the chip's own LNA and
//             mixer AGC, with IF stage 1 lowered to -3 dB (else the ADC
//             clips on ordinary FM stations).
//
//  How it fits in
//  --------------
//  Port of librtlsdr's tuner_e4k.c and its e4000_* glue in librtlsdr.c
//  (GPL-2.0+, Copyright 2012 Harald Welte, Sylvain Munaut, Dimitri
//  Stolnikov, Hoernchen, Steve Markgraf), which follows Elonics' data
//  sheet.  Implements detail::Tuner; RtlSdr picks it when the chip answers
//  0x40 at register 0x02 of I2C address 0xc8.
//
//  Threading/errors: called only from RtlSdr with the device lock held;
//  USB failures throw detail::IoError.
//
//  Contributing
//  ------------
//  Registers are read back from the chip (unlike the R82xx), so masked
//  writes read-modify-write: setMask().  The tables are librtlsdr's,
//  value for value; the arithmetic is the same 64-bit integer arithmetic
//  (computePll() is static so it can be tested without a stick).
// ============================================================================
#ifndef TUIRADIO_RTLSDR_E4000_H
#define TUIRADIO_RTLSDR_E4000_H

#include <cstdint>
#include <string>
#include <vector>

#include "Rtl2832u.h"
#include "Tuner.h"

namespace rtlsdr {
namespace detail {

class E4000 : public Tuner {
public:
    // I2C address (8-bit form as the RTL2832U bridge expects it), and the
    // id the chip answers at register 0x02.
    static const std::uint8_t kAddress = 0xc8;
    static const std::uint8_t kChipId = 0x40;
    static const std::uint32_t kMinFrequency = 52000000;
    static const std::uint64_t kMaxFrequency = 2200000000u;

    // True when an E4000 answers (opens/closes the I2C repeater).
    static bool probe(Rtl2832u& rtl);

    explicit E4000(Rtl2832u& rtl);

    std::string name() const override { return "E4000"; }
    void open() override;
    void close() override;

    std::int64_t setFrequency(std::int64_t freq) override;
    void setAutoGain() override;
    void setManualGain(double dB) override;
    void setBandwidth(std::uint32_t hz) override;

    void setXtalFrequency(std::uint32_t hz) override { fosc_ = hz; }
    // 0 without offset tuning; with it, the offset (the RTL2832U shifts by it).
    std::uint32_t intermediateFrequency() const override { return offsetTuning_ ? offset_ : 0; }
    // On by default: the E4000's DC spike is large (librtlsdr's offset tuning).
    bool setOffsetTuning(bool on) override;
    bool offsetTuning() const override { return offsetTuning_; }
    // The offset is 1.7 x half the rate (librtlsdr, after keenerd's 1/f
    // noise measurements): 1.74 MHz at 2.048 MS/s.
    void setSampleRate(std::uint32_t hz) override;
    bool invertedSpectrum() const override { return false; }
    std::uint32_t minimumFrequency() const override { return kMinFrequency + intermediateFrequency(); }
    std::uint64_t maximumFrequency() const override { return kMaxFrequency; }
    bool pllLocked() const override { return pllLocked_; }
    std::vector<double> gainSteps() const override;

    // ---- the arithmetic, exposed for tests
    struct Pll {
        std::uint32_t flo;     // the frequency reached (Hz), 0 = none
        std::uint8_t synth7;   // R index | three-phase bit (register 0x0d)
        std::uint8_t r;        // the divider
        std::uint8_t z;        // integer part of the multiplier
        std::uint16_t x;       // fractional part (/65536)
    };
    // PLL settings for `flo` Hz from the crystal `fosc` (16-30 MHz).
    static Pll computePll(std::uint32_t fosc, std::uint32_t flo);
    // The band (0 VHF2, 1 VHF3, 2 UHF, 3 L) and RF filter index for `flo`.
    static int bandOf(std::uint32_t flo);
    static int rfFilterOf(int band, std::uint32_t flo);
    // LNA and mixer settings (register values) for one of gainSteps().
    static void gainCodes(double dB, int& lnaCode, int& mixerGain);

private:
    std::uint8_t read(std::uint8_t reg);
    void write(std::uint8_t reg, std::uint8_t value);
    void setMask(std::uint8_t reg, std::uint8_t mask, std::uint8_t value);
    void setIfStageGain(int stage, int dB);
    void setIfFilter(int filter, std::uint32_t hz);
    void setManualMode(bool manual);
    void setBand(int band);

    Rtl2832u& rtl_;
    std::uint32_t fosc_;
    bool pllLocked_;
    bool offsetTuning_;
    std::uint32_t offset_;  // the oscillator's distance below the wanted frequency (Hz)
    std::uint32_t rate_;
};

}  // namespace detail
}  // namespace rtlsdr

#endif
