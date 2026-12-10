// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/rtlsdr/Tuner.h   (internal to src/rtlsdr: the tuner contract)
//  Layer:  RTL-SDR driver (in software, no librtlsdr)
//
//  What this file does
//  -------------------
//  Declares rtlsdr::detail::Tuner, the interface every tuner chip driver
//  implements.  RtlSdr (the public class) talks to the tuner only through
//  it, so a new chip is one new class plus one probe in RtlSdr::open():
//
//      class MyTuner : public Tuner { ... };            // MyTuner.h / .cpp
//      if (MyTuner::probe(rtl)) tuner.reset(new MyTuner(rtl));  // RtlSdr.cpp
//
//  Drivers today:
//    R82xx    Rafael Micro R820T, R820T2, R828D (RTL-SDR Blog V3/V4, most
//             Nooelec NESDR SMArt sticks): low IF of 3.57 MHz.
//    E4000    Elonics E4000 (Nooelec NESDR SMArt XTR, early "ezcap"
//             sticks): zero IF, 52 MHz to 2.2 GHz with a gap near 1.1 GHz.
//    FC0013   Fitipower FC0013 ("Generic RTL2832U" sticks): zero IF,
//             22 MHz to 1.1 GHz.
//
//  How it fits in
//  --------------
//  A driver owns the tuner's registers and nothing else; it reaches them
//  through Rtl2832u's I2C repeater.  It also tells the RTL2832U how its
//  output looks (low or zero IF, inverted or not) in open(), because that
//  is part of the chip's analogue design.  Policy (direct sampling, what to
//  re-apply after a ppm change) stays in RtlSdr.cpp.
//
//  Threading/errors: called only from RtlSdr with its lock held; USB
//  failures throw detail::IoError, which RtlSdr turns into `false`.
//
//  Contributing
//  ------------
//  open() and close() open and close the I2C repeater themselves; every
//  other call expects RtlSdr to have opened it.  Keep the units: Hz as
//  integers, gain in dB as double.  A tuner without a feature keeps the
//  default (no-op) implementation rather than throwing.
// ============================================================================
#ifndef TUIRADIO_RTLSDR_TUNER_H
#define TUIRADIO_RTLSDR_TUNER_H

#include <cstdint>
#include <string>
#include <vector>

namespace rtlsdr {
namespace detail {

class Tuner {
public:
    virtual ~Tuner() {}

    // "R820T", "R828D", "E4000" ...
    virtual std::string name() const = 0;
    // RTL-SDR Blog V4 (an R828D with an HF upconverter); false elsewhere.
    virtual bool isBlogV4() const { return false; }

    // Powers up and initialises the tuner, and sets the RTL2832U for the
    // tuner's output (IF, ADC inputs, spectrum inversion).  Opens/closes
    // the I2C repeater itself.
    virtual void open() = 0;
    // Powers the tuner down (direct sampling, close).  Opens/closes the I2C
    // repeater itself.
    virtual void close() = 0;

    // ---- the calls below need the I2C repeater open (RtlSdr's job)
    // Tunes to `freq` Hz; returns the local oscillator frequency reached
    // (0 when the tuner cannot go there).  A PLL that did not lock still
    // returns the frequency: see pllLocked().
    virtual std::int64_t setFrequency(std::int64_t freq) = 0;
    virtual void setAutoGain() = 0;
    // Nearest supported gain (gainSteps()), in dB.
    virtual void setManualGain(double dB) = 0;
    // Analogue filter bandwidth for this sample rate (Hz).  Default: the
    // tuner keeps its own filters.
    virtual void setBandwidth(std::uint32_t /*hz*/) {}
    // Offset tuning (librtlsdr's rtlsdr_set_offset_tuning): a zero-IF tuner
    // puts its oscillator below the wanted frequency and the RTL2832U's
    // digital mixer shifts it back, so the DC spike falls outside the band.
    // false when the tuner has no use for it (a low-IF tuner).
    virtual bool setOffsetTuning(bool /*on*/) { return false; }
    virtual bool offsetTuning() const { return false; }
    // Called after the sample rate changes (the offset follows it).
    virtual void setSampleRate(std::uint32_t /*hz*/) {}

    // ---- properties
    // The reference crystal after the ppm correction (also feeds the PLL).
    virtual void setXtalFrequency(std::uint32_t hz) = 0;
    // The IF the tuner mixes to (0 = zero IF, I/Q at baseband).
    virtual std::uint32_t intermediateFrequency() const = 0;
    // Whether the RTL2832U must invert the spectrum of this tuner's output.
    virtual bool invertedSpectrum() const = 0;
    // Below this frequency the RTL2832U's direct sampling may take over.
    virtual std::uint32_t minimumFrequency() const = 0;
    // The highest frequency the tuner reaches (Hz).
    virtual std::uint64_t maximumFrequency() const = 0;
    // Whether the last setFrequency() got the PLL to lock.
    virtual bool pllLocked() const = 0;
    // The gain steps setManualGain() distinguishes, in dB, ascending.
    virtual std::vector<double> gainSteps() const = 0;
    // Automatic gain by RtlSdr's own control (it measures the samples and
    // moves gainSteps(), spec D52) instead of the chip's AGC: for a tuner
    // whose AGC drives the RTL2832U's ADC into clipping (the FC0013).
    virtual bool softwareAutoGain() const { return false; }
};

}  // namespace detail
}  // namespace rtlsdr

#endif
