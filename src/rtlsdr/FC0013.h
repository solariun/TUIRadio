// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/rtlsdr/FC0013.h   (internal to src/rtlsdr)
//  Layer:  RTL-SDR driver (in software, no librtlsdr)
//
//  What this file does
//  -------------------
//  Declares rtlsdr::detail::FC0013, the Fitipower FC0013 tuner of many
//  "Generic RTL2832U" sticks (USB 0bda:2832).  A zero-IF tuner, as the
//  E4000: its fractional-N PLL puts the oscillator on the wanted frequency
//  and both of the RTL2832U's ADCs take I and Q at baseband.  22 MHz to
//  1.1 GHz.
//    PLL      f_vco = f x multi (96 ... 2 by frequency; the VCO's high band
//             from 3.06 GHz), xdiv = round(f_vco / (xtal / 2)) split into
//             pm (x 8) and am, the fraction `xin` in 1/32768 of xtal / 2.
//    filters  the VHF filter below 300 MHz, UHF above; a VHF tracking
//             filter by frequency; the channel filter at 6 MHz (librtlsdr
//             always asks for 6 MHz and never changes it).
//    gain     the LNA, librtlsdr's 23 steps from -9.9 to 19.7 dB with the
//             IF gain fixed at 0x0a; below them 5 steps down to -29.2 dB
//             with a lower IF gain; automatic: RtlSdr's own control over
//             these steps (additions to librtlsdr, D52: on a strong antenna
//             its fixed IF gain and the chip's AGC clip the ADC).
//
//  How it fits in
//  --------------
//  Port of librtlsdr's tuner_fc0013.c and its fc0013_* glue in librtlsdr.c
//  (GPL-2.0-or-later; Copyright 2012 Hans-Frieder Vogt, partly from
//  Fitipower's code, Copyright 2010 Fitipower Integrated Technology Inc;
//  modified for librtlsdr by Steve Markgraf), value for value (spec D52).
//  Implements detail::Tuner; RtlSdr picks it when register 0 of I2C
//  address 0xc6 reads 0xa3.
//  Threading/errors: called only from RtlSdr with the device lock held;
//  USB failures throw detail::IoError.
//
//  Contributing
//  ------------
//  The arithmetic is librtlsdr's 8-, 16- and 32-bit integer arithmetic,
//  wrap-arounds included: computePll() is static, so it is tested without
//  a stick (tests/test_rtlsdr.cpp).
// ============================================================================
#ifndef TUIRADIO_RTLSDR_FC0013_H
#define TUIRADIO_RTLSDR_FC0013_H

#include <cstdint>
#include <string>
#include <vector>

#include "Rtl2832u.h"
#include "Tuner.h"

namespace rtlsdr {
namespace detail {

class FC0013 : public Tuner {
public:
    // I2C address (8-bit form, as the RTL2832U bridge expects it) and the
    // id the chip answers at register 0.
    static const std::uint8_t kAddress = 0xc6;
    static const std::uint8_t kChipId = 0xa3;
    static const std::uint32_t kMinFrequency = 22000000;
    static const std::uint64_t kMaxFrequency = 1100000000u;
    // librtlsdr's fc0013_set_freq(): the channel filter it always asks for.
    static const std::uint32_t kBandwidth = 6000000;

    // True when an FC0013 answers (opens/closes the I2C repeater).
    static bool probe(Rtl2832u& rtl);

    explicit FC0013(Rtl2832u& rtl);

    std::string name() const override { return "FC0013"; }
    void open() override;
    void close() override {}  // (librtlsdr's fc0013_exit does nothing)

    std::int64_t setFrequency(std::int64_t freq) override;
    void setAutoGain() override;
    void setManualGain(double dB) override;
    // (librtlsdr's fc0013_set_bw does nothing: the filter stays at 6 MHz)

    void setXtalFrequency(std::uint32_t hz) override { xtal_ = hz; }
    // 0 without offset tuning; with it, the offset (the RTL2832U shifts by it).
    std::uint32_t intermediateFrequency() const override { return offsetTuning_ ? offset_ : 0; }
    // As the E4000: a zero-IF tuner's DC spike sits on the dial, so offset
    // tuning is on by default (librtlsdr's rtlsdr_set_offset_tuning).
    bool setOffsetTuning(bool on) override;
    bool offsetTuning() const override { return offsetTuning_; }
    // The offset is 1.7 x half the rate, as librtlsdr's.
    void setSampleRate(std::uint32_t hz) override;
    bool invertedSpectrum() const override { return false; }
    std::uint32_t minimumFrequency() const override { return kMinFrequency + intermediateFrequency(); }
    std::uint64_t maximumFrequency() const override { return kMaxFrequency; }
    // The FC0013 has no lock bit: true when the PLL could be set.
    bool pllLocked() const override { return pllLocked_; }
    // librtlsdr's 23 steps (-9.9 ... 19.7 dB) and, below them, 5 made with
    // the IF gain (-29.2 ... -14.0 dB; an addition, D52).
    std::vector<double> gainSteps() const override;
    // Automatic gain: RtlSdr's own control over these steps (the chip's AGC
    // settles with ~30 % of the samples clipping on a strong antenna, D52).
    bool softwareAutoGain() const override { return true; }

    // ---- the arithmetic, exposed for tests (fc0013_set_params)
    struct Pll {
        bool ok;                // false: "no valid PLL combination"
        std::uint8_t multi;     // the frequency multiplier
        std::uint8_t reg[7];    // registers 1 ... 6 (reg[0] unused), before the VCO re-selection
        bool vcoSelect;         // the VCO's high band was chosen (f_vco >= 3.06 GHz)
    };
    static Pll computePll(std::uint32_t xtal, std::uint32_t freq, std::uint32_t bandwidth);
    // The VHF tracking filter bits (register 0x1d, bits 2-4) for `freq`.
    static std::uint8_t vhfTrackBits(std::uint32_t freq);
    // The LNA register code (0x14, bits 0-4) for a gain in tenths of a dB.
    static std::uint8_t lnaCode(int tenths);

private:
    std::uint8_t read(std::uint8_t reg);
    void write(std::uint8_t reg, std::uint8_t value);
    void setGainMode(bool manual);

    Rtl2832u& rtl_;
    std::uint32_t xtal_;
    bool pllLocked_;
    bool offsetTuning_;
    std::uint32_t offset_;  // the oscillator's distance below the wanted frequency (Hz)
};

}  // namespace detail
}  // namespace rtlsdr

#endif
