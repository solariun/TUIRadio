// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/hackrf/HackRf.h
//  Layer:  HackRF driver (in software, no libhackrf, no libusb)
//
//  What this file does
//  -------------------
//  Declares hackrf::HackRf: a Great Scott Gadgets HackRF One (also the
//  Jawbreaker and the rad1o, which speak the same protocol), driven over
//  usb::Device.  It opens the board, reads its identity, sets sample rate,
//  frequency, the three gain stages, the baseband filter, frequency
//  correction and antenna power, and streams receive samples.
//
//      std::vector<usb::DeviceInfo> boards = hackrf::HackRf::find();
//      hackrf::HackRf rf;
//      if (boards.empty() || !rf.open(boards[0])) { /* rf.error() */ }
//      rf.setSampleRate(8000000);
//      rf.setCenterFrequency(433920000);
//      rf.setGain(30);                  // or setLnaGain / setVgaGain / setAmp
//      rf.start([](const std::int8_t* iq, std::size_t bytes) { ... });
//      rf.stop();
//
//  The board is a wideband receiver: 1 MHz to 6 GHz, 2 to 20 MS/s, signed
//  8-bit I/Q.  Its gain is three stages: the RF amplifier (0 or 14 dB), the
//  IF LNA (0-40 dB in 8 dB steps) and the baseband VGA (0-62 dB in 2 dB
//  steps); setGain() spreads one figure over them.  Opened at LNA 16 dB,
//  VGA 24 dB, amplifier off.  The hardware has no automatic gain:
//  setAutoGain() turns on the driver's own, which measures the samples as
//  they stream and moves the VGA (the LNA only when the VGA runs out, never
//  the RF amplifier) to keep them near -20 dBFS, backing off at once on
//  clipping; it decides on the USB thread and writes from a thread of its
//  own, so the stream never waits for a USB request.
//
//  How it fits in
//  --------------
//  Speaks the HackRF firmware's USB vendor requests as libhackrf (BSD-3-Clause,
//  Copyright Great Scott Gadgets, Michael Ossmann, Benjamin Vernoux, Jared
//  Boone) sends them; only the receive side is implemented (this is a
//  receiver).  The USB layer is the one the RTL-SDR driver uses
//  (src/usb), so a program can drive both kinds of hardware.
//
//  Threading
//  ---------
//  Control calls are serialised by a mutex, so one thread may retune while
//  samples flow.  The sample callback runs on the USB thread; it must not
//  call stop() or close().
//
//  Contributing
//  ------------
//  Every public call returns false + error() on failure and never throws.
//  Vendor request numbers and payload layouts are the firmware's: keep the
//  comments naming them (HACKRF_VENDOR_REQUEST_*).
// ============================================================================
#ifndef TUIRADIO_HACKRF_HACKRF_H
#define TUIRADIO_HACKRF_HACKRF_H

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "../usb/UsbDevice.h"

namespace hackrf {

// Called with raw interleaved signed 8-bit I,Q bytes (on the USB thread).
typedef std::function<void(const std::int8_t* iq, std::size_t bytes)> SampleCallback;

class HackRf {
public:
    // Limits of the hardware (HackRF One).
    static const std::uint64_t kMinFrequency = 1000000;      // 1 MHz
    static const std::uint64_t kMaxFrequency = 6000000000u;  // 6 GHz
    static const std::uint32_t kMinSampleRate = 2000000;     // 2 MS/s (below, the clock is not specified)
    static const std::uint32_t kMaxSampleRate = 20000000;    // 20 MS/s
    static const int kMaxLnaGain = 40;                       // dB, steps of 8
    static const int kMaxVgaGain = 62;                       // dB, steps of 2
    static const int kAmpGain = 14;                          // dB, on or off

    HackRf();
    ~HackRf();

    // Boards on the bus (HackRF One, Jawbreaker, rad1o).
    static std::vector<usb::DeviceInfo> find();

    // Opens the board.  false + error() on failure.
    bool open(const usb::DeviceInfo& info);
    // The same on a device opened elsewhere (another USB layer, a test
    // double); HackRf owns it from now on.
    bool open(std::unique_ptr<usb::Device> device, const usb::DeviceInfo& info);
    void close();
    bool isOpen() const;
    const std::string& error() const { return error_; }

    // ---- identity (read on open)
    std::string boardName() const;        // "HackRF One", "Jawbreaker", "rad1o", ...
    std::string firmwareVersion() const;  // e.g. "2024.02.1"
    std::string serialNumber() const;     // 32 hex digits ("" if not read)
    // A warning for firmware older than kLockFixFirmware, whose mixer can
    // lock 2.857 MHz off after a retune (spec D73, E100); "" when the
    // version is that or newer, or not of the form YYYY.MM.N.
    static const char* const kLockFixFirmware;  // "2026.01.3"
    static std::string firmwareAdvice(const std::string& version);
    std::string firmwareAdvice() const { return firmwareAdvice(firmwareVersion()); }

    // ---- tuning
    // 2-20 MS/s; the baseband filter follows (the widest below 3/4 of the
    // rate) unless setBasebandFilter() chose one.
    bool setSampleRate(std::uint32_t hz);
    std::uint32_t sampleRate() const;
    // 1 MHz - 6 GHz.
    bool setCenterFrequency(std::uint64_t hz);
    std::uint64_t centerFrequency() const;
    // The board's crystal error: frequency and sample rate are corrected
    // by it (the hardware has no correction of its own).
    bool setFrequencyCorrection(double ppm);
    double frequencyCorrection() const;
    // An explicit baseband filter (1.75-28 MHz, the nearest step below);
    // 0 = automatic (follows the sample rate).
    bool setBasebandFilter(std::uint32_t hz);
    // The MAX2837's filter steps, Hz (1.75 ... 28 MHz).
    static std::vector<std::uint32_t> basebandFilters();

    // ---- gain
    // The three stages directly (rounded down to their steps).
    bool setLnaGain(int dB);
    bool setVgaGain(int dB);
    bool setAmp(bool on);
    // One figure over the three stages (nearest of gains()): LNA first,
    // then VGA, the RF amplifier only for the top 14 dB.
    bool setGain(double dB);
    // The driver's software gain control (until a manual gain is set).
    bool setAutoGain();
    bool autoGain() const;
    // The gain the board has now (LNA + VGA + amplifier), dB; under
    // automatic gain, where the control has moved it.
    int currentGain() const;
    int lnaGain() const;
    int vgaGain() const;
    bool amp() const;
    std::vector<double> gains() const;    // 0-116 dB in 2 dB steps
    // How setGain(dB) splits (for display and tests).
    static void splitGain(double dB, int& lna, int& vga, bool& amp);

    // Power on the antenna port (3.3 V, for an active antenna or LNA).
    bool setAntennaPower(bool on);

    // ---- streaming
    // Starts receiving; bufferBytes per USB transfer (multiple of 512).
    bool start(SampleCallback callback, std::size_t bufferBytes = 32768, int transfers = 16);
    void stop();

    // Signed samples to the unsigned form most SDR code uses (127.5 = 0,
    // as an RTL-SDR's): out[i] = in[i] + 128.
    static void toUnsigned(const std::int8_t* in, std::uint8_t* out, std::size_t bytes);

private:
    HackRf(const HackRf&);
    HackRf& operator=(const HackRf&);

    struct Impl;
    std::unique_ptr<Impl> impl_;
    std::string error_;
};

}  // namespace hackrf

#endif
