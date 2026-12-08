// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/msisdr/MsiSdr.h
//  Layer:  MSi2500 + MSi001 driver (in software, no libmirisdr, no libusb)
//
//  What this file does
//  -------------------
//  Declares msisdr::MsiSdr: a receiver built on Mirics' MSi2500 USB
//  interface and MSi001 tuner, sold as the "MSI.SDR" / "MSI2500 SDR" boards,
//  the first SDRplay RSP1 (USB 1df7:2500) and the Hauppauge WinTV 133
//  (2040:d300).  It opens the board, sets sample rate, frequency, the three
//  gain stages and the tuner's IF filter, and streams receive samples.
//
//      std::vector<usb::DeviceInfo> boards = msisdr::MsiSdr::find();
//      msisdr::MsiSdr rf;
//      if (boards.empty() || !rf.open(boards[0])) { /* rf.error() */ }
//      rf.setSampleRate(2048000);
//      rf.setCenterFrequency(100000000);
//      rf.setGain(60);              // or setLnaGain / setMixerGain / setIfGain
//      rf.start([](const std::int16_t* iq, std::size_t samples) { ... });
//      rf.stop();
//
//  The board: about 100 kHz to 2 GHz, 1.3 to 10 MS/s (14-bit samples up to
//  6 MS/s, 8-bit above, the USB's limit), zero IF.  Gain is three stages:
//  the LNA (0 / 24 dB), the mixer (0 / 19 dB) and the IF amplifier (0-59 dB
//  in 1 dB steps); setGain() spreads one figure over them.  The hardware
//  has no automatic gain and neither has this driver.
//
//  How it fits in
//  --------------
//  The MSi2500 is driven with the vendor requests the Linux kernel's
//  msi2500 driver (Antti Palosaari, GPL-2.0) sends, and the MSi001 is
//  programmed through the MSi2500's SPI bridge with the register layout of
//  the kernel's msi001 driver; this is our own code written from that
//  description.  Samples come over an isochronous endpoint (0x81, alternate
//  setting 1, 3 x 1024 bytes a microframe), so it needs usb::Device's
//  isochronous stream (src/usb).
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
//  The register words are the kernel drivers': keep the comments that say
//  which register and bit each field is.
// ============================================================================
#ifndef TUIRADIO_MSISDR_MSISDR_H
#define TUIRADIO_MSISDR_MSISDR_H

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "../usb/UsbDevice.h"

namespace msisdr {

// Called with interleaved I,Q samples scaled to the full 16-bit range (on
// the USB thread); `samples` counts I/Q pairs.
typedef std::function<void(const std::int16_t* iq, std::size_t samples)> SampleCallback;

class MsiSdr {
public:
    static const std::uint64_t kMinFrequency = 100000;      // 100 kHz
    static const std::uint64_t kMaxFrequency = 2000000000;  // 2 GHz
    static const std::uint32_t kMinSampleRate = 1300000;    // the ADC's PLL needs >= 1.2 MS/s
    static const std::uint32_t kMaxSampleRate = 10000000;
    static const std::uint32_t kMax14BitRate = 6048000;     // 3 x 252 samples a 125 us microframe
    static const int kLnaGain = 24;                         // dB, on or off
    static const int kMixerGain = 19;                       // dB, on or off
    static const int kMaxIfGain = 59;                       // dB, steps of 1

    MsiSdr();
    ~MsiSdr();

    // Boards on the bus.
    static std::vector<usb::DeviceInfo> find();

    // Opens the board.  false + error() on failure.
    bool open(const usb::DeviceInfo& info);
    // The same on a device opened elsewhere (a test double); MsiSdr owns
    // it from now on.
    bool open(std::unique_ptr<usb::Device> device, const usb::DeviceInfo& info);
    void close();
    bool isOpen() const;
    const std::string& error() const { return error_; }
    std::string boardName() const;  // "MSi2500 SDR", "SDRplay RSP1", ...

    // ---- tuning
    // 1.3-10 MS/s.  While streaming the stream is restarted.
    bool setSampleRate(std::uint32_t hz);
    std::uint32_t sampleRate() const;
    // 100 kHz - 2 GHz.  The tuner's fractional synthesizer lands within a
    // few Hz; centerFrequency() says the one asked for.
    bool setCenterFrequency(std::uint64_t hz);
    std::uint64_t centerFrequency() const;
    // The board's crystal error: the tuner and the ADC follow it.
    bool setFrequencyCorrection(double ppm);
    double frequencyCorrection() const;
    // The tuner's IF filter (200 kHz ... 8 MHz, the nearest step at or
    // below); 0 = automatic (autoFilter()).
    bool setBasebandFilter(std::uint32_t hz);
    std::uint32_t basebandFilter() const;  // the one in use
    static std::vector<std::uint32_t> basebandFilters();
    // The automatic filter for a sample rate: the widest at or below it,
    // or the next one up when that keeps less than 60 % of the span
    // (1.3 MS/s: 1.536 MHz; 2.048: 1.536; 3: 5 MHz; 10: 8 MHz).
    static std::uint32_t autoFilter(std::uint32_t rateHz);

    // ---- gain
    bool setLnaGain(bool on);
    bool setMixerGain(bool on);
    bool setIfGain(int dB);  // 0-59
    // One figure (0-102 dB): the IF gain first, the mixer from 19 dB, the
    // LNA from 43 dB.
    bool setGain(double dB);
    bool lnaGain() const;
    bool mixerGain() const;
    int ifGain() const;
    int currentGain() const;
    std::vector<double> gains() const;  // 0-102 dB in 1 dB steps
    static void splitGain(double dB, bool& lna, bool& mixer, int& ifGain);

    // ---- streaming
    bool start(SampleCallback callback);
    void stop();
    bool streaming() const;
    // Samples the board said it skipped (its counter jumped) since start.
    std::uint64_t lostSamples() const;

    // Samples to the unsigned 8-bit form most SDR code uses (127.5 = 0):
    // the top 8 bits, rounded.
    static void toUnsigned(const std::int16_t* in, std::uint8_t* out, std::size_t values);

    // ---- register words (public for the tests)
    // The MSi2500's ADC synthesizer: registers 3 and 4 for `rateHz` from a
    // `refHz` crystal.
    static void adcRegisters(std::uint32_t rateHz, double refHz, std::uint32_t& reg3, std::uint32_t& reg4);
    // The MSi001's mode, synthesizer (registers 0, 5, 2) for `rfHz`; false
    // when out of range.
    static bool tunerRegisters(std::uint64_t rfHz, std::uint32_t filterHz, double refHz, std::uint32_t& reg0,
                               std::uint32_t& reg5, std::uint32_t& reg2);
    // The MSi001's gain register (1).
    static std::uint32_t gainRegister(bool lna, bool mixer, int ifGain);
    // Unpacks one isochronous packet (whole 1024-byte chunks: 16-byte
    // header, 1008 bytes of samples) into 16-bit I/Q; returns the samples
    // (pairs) written.  `next` follows the board's sample counter and
    // `lost` counts the gaps.
    static std::size_t unpack(const std::uint8_t* packet, std::size_t bytes, bool eightBit, std::int16_t* out,
                              std::uint32_t& next, bool& haveNext, std::uint64_t& lost);

private:
    MsiSdr(const MsiSdr&);
    MsiSdr& operator=(const MsiSdr&);

    struct Impl;
    std::unique_ptr<Impl> impl_;
    std::string error_;
};

}  // namespace msisdr

#endif
