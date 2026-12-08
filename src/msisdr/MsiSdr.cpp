// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/msisdr/MsiSdr.cpp
//  Layer:  MSi2500 + MSi001 driver
//
//  What this file does
//  -------------------
//  Implements msisdr::MsiSdr (see MsiSdr.h).  Three parts:
//
//    MSi2500 (the USB bridge)  vendor requests: 0x41 writes a register (a
//        32-bit word: wValue = low 16 bits, wIndex = high 16; the low byte
//        is the register number), 0x43 starts and 0x45 stops the stream.
//        Registers 3 and 4 hold the ADC clock's fractional-N synthesizer,
//        register 7 the sample format, register 9 is the SPI bridge to the
//        tuner.
//    MSi001 (the tuner)  24-bit words over that SPI bridge, the low 4 bits
//        the register: 0 mode / IF filter, 1 gain, 2 and 5 the LO
//        synthesizer, 6 the DC calibration.
//    The stream  isochronous packets of up to 3 x 1024 bytes; each 1024 is
//        a 16-byte header (a 32-bit sample counter first) and 1008 bytes
//        of I/Q: 252 pairs of 14-bit samples (in 16-bit words) or 504
//        pairs of 8-bit ones.
//
//  The LO synthesizer's fraction is a 12-bit numerator over a 12-bit
//  denominator; the denominator is searched for the closest fraction, and
//  what is still off (a few Hz at most) is turned out of the samples by a
//  small oscillator, so the centre is the one asked for.
// ============================================================================
#include "MsiSdr.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <thread>

namespace msisdr {

namespace {

const std::uint8_t kCmdWriteRegister = 0x41;
const std::uint8_t kCmdStartStreaming = 0x43;
const std::uint8_t kCmdStopStreaming = 0x45;
const std::uint8_t kRequestOut = 0x40;  // host-to-device, vendor, device
const unsigned kTimeoutMs = 2000;

const std::uint8_t kStreamEndpoint = 0x81;
const int kStreamAltSetting = 1;
const std::size_t kPacketBytes = 3 * 1024;  // high-bandwidth: 3 x 1024 a microframe
const int kPacketsPerTransfer = 64;         // 8 ms
const int kTransfers = 16;                  // 128 ms queued at the host

const double kRefHz = 24000000.0;  // the board's crystal

const std::uint32_t kFilters[] = {200000, 300000, 600000, 1536000, 5000000, 6000000, 7000000, 8000000};
const int kFilterCount = sizeof kFilters / sizeof kFilters[0];

std::uint64_t gcd64(std::uint64_t a, std::uint64_t b) {
    while (b) {
        std::uint64_t t = a % b;
        a = b;
        b = t;
    }
    return a;
}

// The filter register value (0-7) for a width in Hz (the nearest at or below).
int filterIndex(std::uint32_t hz) {
    int index = 0;
    for (int i = 0; i < kFilterCount; ++i)
        if (kFilters[i] <= hz) index = i;
    return index;
}

}  // namespace

// ---------------------------------------------------------------------------
//  Register words
// ---------------------------------------------------------------------------
void MsiSdr::adcRegisters(std::uint32_t rateHz, double refHz, std::uint32_t& reg3, std::uint32_t& reg4) {
    // reg 3: [7:0] 0x03, [9:8] power, [12:10] output divider (n -> 2n+2),
    // [15] fraction bit 20, [19:16] N, [23:20] a band by rate, [31:24] 0x01.
    // reg 4: [27:8] fraction bits 19:0.  VCO = rate x divider x 12, at
    // least 202 MHz; it runs off the crystal / 2.
    reg3 = 0x01000303u;
    reg4 = 0x00000004u;
    if (rateHz < 6000000) reg3 |= 0x1u << 20;
    else if (rateHz < 7000000) reg3 |= 0x5u << 20;
    else if (rateHz < 8500000) reg3 |= 0x9u << 20;
    else reg3 |= 0xDu << 20;
    unsigned divOut = 4;
    while (divOut < 14 && static_cast<double>(rateHz) * divOut * 12.0 < 202e6) divOut += 2;
    const double vco = static_cast<double>(rateHz) * divOut * 12.0;
    const double q = vco / (2.0 * refHz);
    std::uint32_t n = static_cast<std::uint32_t>(q);
    std::uint32_t k = static_cast<std::uint32_t>(std::floor((q - n) * 0x200000 + 0.5));
    if (k >= 0x200000) {
        k = 0;
        ++n;
    }
    reg3 |= (n & 0xFu) << 16;
    reg3 |= static_cast<std::uint32_t>(divOut / 2 - 1) << 10;
    reg3 |= ((k >> 20) & 1u) << 15;
    reg4 |= (k & 0xFFFFFu) << 8;
}

bool MsiSdr::tunerRegisters(std::uint64_t rfHz, std::uint32_t filterHz, double refHz, std::uint32_t& reg0,
                            std::uint32_t& reg5, std::uint32_t& reg2) {
    if (rfHz < kMinFrequency || rfHz > kMaxFrequency || !(refHz > 1e6)) return false;
    // Band: the front-end mode and the LO divider.  Below 50 MHz the
    // signal is first converted up by 5 x the crystal (120 MHz).
    std::uint32_t mode;
    unsigned divLo;
    if (rfHz <= 50000000u) mode = 0xE1, divLo = 16;        // AM mode 2
    else if (rfHz <= 108000000u) mode = 0x42, divLo = 32;  // VHF
    else if (rfHz <= 330000000u) mode = 0x44, divLo = 16;  // band III
    else if (rfHz <= 960000000u) mode = 0x48, divLo = 4;   // bands IV / V
    else mode = 0x50, divLo = 2;                           // L band
    const double up = (mode & 1u) ? 5.0 * refHz : 0.0;
    const double vco = (static_cast<double>(rfHz) + up) * divLo;
    const double unit = 4.0 * refHz;  // one step of N: 4 x the crystal (96 MHz)
    const double q = vco / unit;
    std::uint32_t n = static_cast<std::uint32_t>(q);
    const double frac = q - n;
    // The closest fraction num/den with den <= 4095.
    std::uint32_t bestNum = 0, bestDen = 1;
    double bestErr = frac;
    for (std::uint32_t den = 2; den <= 4095; ++den) {
        const std::uint32_t num = static_cast<std::uint32_t>(std::floor(frac * den + 0.5));
        const double err = std::fabs(frac - static_cast<double>(num) / den);
        if (err < bestErr) {
            bestErr = err, bestNum = num, bestDen = den;
            if (err < 1e-12) break;
        }
    }
    if (bestNum >= bestDen) {  // rounded up to a whole step
        ++n;
        bestNum = 0;
    }
    if (bestNum == 0) bestDen = 4095;
    const std::uint64_t g = gcd64(bestNum ? bestNum : bestDen, bestDen);
    if (bestNum) bestNum /= static_cast<std::uint32_t>(g), bestDen /= static_cast<std::uint32_t>(g);
    if (n > 63) return false;
    // reg 0: [3:0] 0, [11:4] mode, [13:12] IF mode (3 = zero IF),
    // [16:14] filter, [19:17] 2 (the xtal: 24 MHz), [23:20] 0.
    reg0 = 0u | (mode << 4) | (0x3u << 12) | (static_cast<std::uint32_t>(filterIndex(filterHz)) << 14) | (0x2u << 17);
    // reg 5: [15:4] the fraction's denominator, bits 19 and 21 set.
    reg5 = 5u | (bestDen << 4) | (1u << 19) | (1u << 21);
    // reg 2: [15:4] the numerator, [21:16] N.
    reg2 = 2u | (bestNum << 4) | (n << 16);
    return true;
}

std::uint32_t MsiSdr::gainRegister(bool lna, bool mixer, int ifGain) {
    ifGain = std::max(0, std::min(kMaxIfGain, ifGain));
    // reg 1: [9:4] IF gain reduction, [12] mixer off, [13] LNA off,
    // [16:14] 4 (the LNA gain reduction table).
    return 1u | (static_cast<std::uint32_t>(kMaxIfGain - ifGain) << 4) | ((mixer ? 0u : 1u) << 12) |
           ((lna ? 0u : 1u) << 13) | (4u << 14);
}

std::size_t MsiSdr::unpack(const std::uint8_t* p, std::size_t bytes, bool eightBit, std::int16_t* out,
                           std::uint32_t& next, bool& haveNext, std::uint64_t& lost) {
    const std::uint32_t per = eightBit ? 504u : 252u;  // pairs a chunk
    std::size_t written = 0;
    for (std::size_t off = 0; off + 1024 <= bytes; off += 1024) {
        const std::uint8_t* c = p + off;
        const std::uint32_t counter = static_cast<std::uint32_t>(c[0]) | static_cast<std::uint32_t>(c[1]) << 8 |
                                      static_cast<std::uint32_t>(c[2]) << 16 | static_cast<std::uint32_t>(c[3]) << 24;
        if (haveNext && counter != next) {
            const std::uint32_t gap = counter - next;
            if (gap < 0x10000000u) lost += gap;  // (a backwards jump is a restart, not a loss)
        }
        next = counter + per;
        haveNext = true;
        const std::uint8_t* s = c + 16;
        if (eightBit) {
            for (std::size_t i = 0; i < 2u * per; ++i)
                out[2 * written + i] = static_cast<std::int16_t>(static_cast<std::int8_t>(s[i]) * 256);
        } else {
            for (std::size_t i = 0; i < 2u * per; ++i) {
                int v = (s[2 * i] | (s[2 * i + 1] << 8)) & 0x3FFF;  // 14 bits, two's complement
                if (v & 0x2000) v -= 0x4000;
                out[2 * written + i] = static_cast<std::int16_t>(v * 4);
            }
        }
        written += per;
    }
    return written;
}

void MsiSdr::toUnsigned(const std::int16_t* in, std::uint8_t* out, std::size_t values) {
    for (std::size_t i = 0; i < values; ++i) {
        int v = (static_cast<int>(in[i]) + 128) >> 8;  // rounded top byte
        v = std::max(-128, std::min(127, v));
        out[i] = static_cast<std::uint8_t>(v + 128);
    }
}

void MsiSdr::splitGain(double dB, bool& lna, bool& mixer, int& ifGain) {
    int g = static_cast<int>(std::floor(dB + 0.5));
    g = std::max(0, std::min(kLnaGain + kMixerGain + kMaxIfGain, g));
    lna = g >= kMixerGain + kLnaGain;
    mixer = g >= kMixerGain;
    ifGain = std::min(kMaxIfGain, g - (lna ? kLnaGain : 0) - (mixer ? kMixerGain : 0));
}

std::uint32_t MsiSdr::autoFilter(std::uint32_t rateHz) {
    // The widest at or below the rate, or the next one up when that would
    // keep less than 60 % of the span (programs tune a station well off the
    // centre, clear of the DC spike: a filter narrower than that cuts it).
    int i = filterIndex(rateHz);
    if (kFilters[i] < 0.6 * rateHz && i + 1 < kFilterCount) ++i;
    return kFilters[i];
}

std::vector<std::uint32_t> MsiSdr::basebandFilters() {
    return std::vector<std::uint32_t>(kFilters, kFilters + kFilterCount);
}

// ---------------------------------------------------------------------------
//  Impl
// ---------------------------------------------------------------------------
struct MsiSdr::Impl {
    std::unique_ptr<usb::Device> dev;
    usb::DeviceInfo info;
    mutable std::mutex mutex;  // control calls
    std::uint32_t rate;
    std::uint64_t center;
    double ppm;
    std::uint32_t filterChoice;  // 0 = automatic
    bool lna, mixer;
    int ifGain;
    bool running;
    SampleCallback callback;

    // Stream state (the USB thread's, besides the atomics).
    std::vector<std::int16_t> samples;
    std::uint32_t next;
    bool haveNext;
    std::uint64_t lostCount;
    std::atomic<std::uint64_t> lost;
    std::atomic<std::uint64_t> received;  // samples since start
    std::atomic<bool> eightBit;
    std::atomic<double> shift;  // Hz still to turn out (the LO's residual)
    double phaseRe, phaseIm;    // the oscillator, unit length
    unsigned renorm;

    Impl()
        : rate(2048000), center(100000000), ppm(0), filterChoice(0), lna(true), mixer(true), ifGain(20),
          running(false), next(0), haveNext(false), lostCount(0), lost(0), received(0), eightBit(false), shift(0), phaseRe(1),
          phaseIm(0), renorm(0) {}

    double ref() const { return kRefHz * (1.0 + ppm * 1e-6); }
    std::uint32_t filter() const {
        if (filterChoice) return kFilters[filterIndex(filterChoice)];
        return autoFilter(rate);
    }

    bool writeRegister(std::uint32_t word) {
        return dev->control(kRequestOut, kCmdWriteRegister, static_cast<std::uint16_t>(word & 0xFFFF),
                            static_cast<std::uint16_t>(word >> 16), 0, 0, kTimeoutMs) >= 0;
    }
    // A 24-bit MSi001 word through the SPI bridge (register 9).
    bool writeTunerWord(std::uint32_t word) { return writeRegister(0x09u | ((word & 0xFFFFFFu) << 8)); }

    bool writeAdc() {
        std::uint32_t reg3, reg4;
        // The ADC clock is generated from the crystal: a ppm error moves the rate.
        adcRegisters(rate, ref(), reg3, reg4);
        const bool eight = rate > kMax14BitRate;
        eightBit.store(eight);
        const std::uint32_t reg7 = eight ? 0x000C9407u : 0x00009407u;  // 504 x 8-bit / 252 x 14-bit
        const std::uint32_t words[] = {0x00608008u, 0x00000C05u, 0x00020000u, 0x00480102u, 0x00F38008u, reg7, reg4, reg3};
        for (std::size_t i = 0; i < sizeof words / sizeof words[0]; ++i)
            if (!writeRegister(words[i])) return false;
        return true;
    }

    bool writeTuner(std::string& error) {
        std::uint32_t reg0, reg5, reg2;
        if (!tunerRegisters(center, filter(), ref(), reg0, reg5, reg2)) {
            error = "MSi001: frequency out of range";
            return false;
        }
        // The residual between what the synthesizer makes and the centre.
        const double r = ref();
        const std::uint32_t mode = (reg0 >> 4) & 0xFF;
        const unsigned divLo = center <= 50000000u ? 16 : center <= 108000000u ? 32 : center <= 330000000u ? 16
                               : center <= 960000000u ? 4 : 2;
        const double num = (reg2 >> 4) & 0xFFF, den = (reg5 >> 4) & 0xFFF, n = (reg2 >> 16) & 0x3F;
        const double lo = 4.0 * r * (n + num / den) / divLo - ((mode & 1u) ? 5.0 * r : 0.0);
        shift.store(lo - static_cast<double>(center));
        if (!writeTunerWord(0x00000Eu) || !writeTunerWord(0x000003u) || !writeTunerWord(reg0) ||
            !writeTunerWord(reg5) || !writeTunerWord(reg2) || !writeTunerWord(gainRegister(lna, mixer, ifGain)) ||
            !writeTunerWord(6u | (63u << 4) | (4095u << 10))) {
            error = "MSi001: " + dev->lastError();
            return false;
        }
        return true;
    }

    // The stream thread: unpack, turn out the residual, hand over.
    void onPacket(const std::uint8_t* data, std::size_t bytes) {
        const bool eight = eightBit.load();
        const std::size_t room = (bytes / 1024) * (eight ? 504u : 252u) * 2u;
        if (samples.size() < room) samples.resize(room);
        if (room == 0) return;
        const std::size_t n = unpack(data, bytes, eight, &samples[0], next, haveNext, lostCount);
        lost.store(lostCount);
        received.fetch_add(n);
        const double hz = shift.load();
        if (std::fabs(hz) > 0.5 && rate > 0) {
            // Multiply by exp(+j 2 pi hz t): the signal sits hz too low.
            const double w = 2.0 * M_PI * hz / rate, cr = std::cos(w), ci = std::sin(w);
            for (std::size_t i = 0; i < n; ++i) {
                const double re = samples[2 * i], im = samples[2 * i + 1];
                const double yr = re * phaseRe - im * phaseIm, yi = re * phaseIm + im * phaseRe;
                samples[2 * i] = static_cast<std::int16_t>(std::max(-32768.0, std::min(32767.0, yr)));
                samples[2 * i + 1] = static_cast<std::int16_t>(std::max(-32768.0, std::min(32767.0, yi)));
                const double pr = phaseRe * cr - phaseIm * ci;
                phaseIm = phaseRe * ci + phaseIm * cr;
                phaseRe = pr;
            }
            if (++renorm >= 64) {
                renorm = 0;
                const double m = std::sqrt(phaseRe * phaseRe + phaseIm * phaseIm);
                if (m > 0) phaseRe /= m, phaseIm /= m;
            }
        }
        if (n && callback) callback(&samples[0], n);
    }

    // Starts the stream and waits (at most half a second) for the first
    // 10 ms of samples.  Now and then a board starts, sends a packet or
    // none, and stays silent, and only a reset on the bus brings it back
    // (seen on an MSI.SDR clone): stopped and started once more, then reset
    // and opened again, before giving up.
    bool startLocked(std::string& error) {
        for (int attempt = 0; attempt < 3; ++attempt) {
            if (attempt == 2 && !resetBoard(error)) return false;
            if (!startOnce(error)) return false;
            const std::uint64_t enough = rate / 100;
            for (int i = 0; i < 50 && received.load() < enough; ++i)
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            if (received.load() >= enough) return true;
            stopLocked();
        }
        error = "MSi2500: the board sends no samples; unplug it and plug it in again";
        return false;
    }

    // Resets the board on the bus and opens it again (it comes back at the
    // same place: DeviceInfo::path).
    bool resetBoard(std::string& error) {
        dev->reset();
        dev.reset();
        std::this_thread::sleep_for(std::chrono::milliseconds(800));  // (gone from the bus first)
        for (int i = 0; i < 30; ++i) {  // then up to 3 s to enumerate again
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            const std::vector<usb::DeviceInfo> boards = MsiSdr::find();
            for (std::size_t k = 0; k < boards.size(); ++k) {
                if (boards[k].path != info.path) continue;
                std::string err;
                std::unique_ptr<usb::Device> d = usb::Device::open(boards[k], 0, err);
                if (d) {
                    dev = std::move(d);
                    return true;
                }
            }
        }
        error = "MSi2500: the board did not come back after a reset; unplug it and plug it in again";
        return false;
    }

    bool startOnce(std::string& error) {
        received.store(0);
        next = 0;
        haveNext = false;
        lostCount = 0;
        lost.store(0);
        if (!writeTuner(error)) return false;
        if (!writeAdc()) {
            error = "MSi2500: cannot set the sample rate: " + dev->lastError();
            return false;
        }
        if (!dev->setAltSetting(kStreamAltSetting)) {
            error = "MSi2500: " + dev->lastError();
            return false;
        }
        Impl* self = this;
        if (!dev->startIsoStream(kStreamEndpoint, kPacketBytes, kPacketsPerTransfer, kTransfers,
                                 [self](const std::uint8_t* d, std::size_t n) { self->onPacket(d, n); })) {
            error = "MSi2500: cannot start the stream: " + dev->lastError();
            dev->setAltSetting(0);
            return false;
        }
        if (dev->control(kRequestOut, kCmdStartStreaming, 0, 0, 0, 0, kTimeoutMs) < 0) {
            error = "MSi2500: start refused: " + dev->lastError();
            dev->stopStream();
            dev->setAltSetting(0);
            return false;
        }
        running = true;
        return true;
    }

    void stopLocked() {
        if (!running) return;
        running = false;
        dev->stopStream();
        dev->control(kRequestOut, kCmdStopStreaming, 0, 0, 0, 0, kTimeoutMs);
        dev->setAltSetting(0);
        writeTunerWord(0x000000u);  // tuner to standby
    }
};

// ---------------------------------------------------------------------------
//  MsiSdr
// ---------------------------------------------------------------------------
MsiSdr::MsiSdr() : impl_(new Impl) {}
MsiSdr::~MsiSdr() { close(); }

std::vector<usb::DeviceInfo> MsiSdr::find() {
    std::vector<std::pair<std::uint16_t, std::uint16_t> > ids;
    ids.push_back(std::make_pair(static_cast<std::uint16_t>(0x1DF7), static_cast<std::uint16_t>(0x2500)));
    ids.push_back(std::make_pair(static_cast<std::uint16_t>(0x2040), static_cast<std::uint16_t>(0xD300)));
    return usb::Device::find(ids);
}

bool MsiSdr::open(const usb::DeviceInfo& info) {
    std::string err;
    std::unique_ptr<usb::Device> d = usb::Device::open(info, 0, err);
    if (!d) {
        error_ = err.empty() ? std::string("cannot open the MSi2500") : err;
        return false;
    }
    return open(std::move(d), info);
}

bool MsiSdr::open(std::unique_ptr<usb::Device> device, const usb::DeviceInfo& info) {
    close();
    if (!device) {
        error_ = "no device";
        return false;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->dev = std::move(device);
    impl_->info = info;
    // Idle: the stream stopped (a program that died may have left it
    // running), alternate setting 0, the tuner in standby.
    impl_->dev->control(kRequestOut, kCmdStopStreaming, 0, 0, 0, 0, kTimeoutMs);
    impl_->dev->setAltSetting(0);
    if (!impl_->writeTunerWord(0x000000u)) {
        error_ = "MSi2500 does not answer: " + impl_->dev->lastError();
        impl_->dev.reset();
        return false;
    }
    error_.clear();
    return true;
}

void MsiSdr::close() {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->dev) return;
    impl_->stopLocked();
    impl_->dev.reset();
}

bool MsiSdr::isOpen() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->dev.get() != 0;
}

std::string MsiSdr::boardName() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->info.vendorId == 0x2040) return "Hauppauge WinTV 133";
    if (!impl_->info.product.empty()) return impl_->info.product;
    return "MSi2500 SDR";
}

bool MsiSdr::setSampleRate(std::uint32_t hz) {
    if (hz < kMinSampleRate || hz > kMaxSampleRate) {
        error_ = "sample rate out of range (1.3-10 MS/s)";
        return false;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->rate = hz;
    if (!impl_->dev || !impl_->running) return true;
    // The ADC is set at start: restart the stream.
    impl_->stopLocked();
    return impl_->startLocked(error_);
}

std::uint32_t MsiSdr::sampleRate() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->rate;
}

bool MsiSdr::setCenterFrequency(std::uint64_t hz) {
    if (hz < kMinFrequency || hz > kMaxFrequency) {
        error_ = "frequency out of range (100 kHz - 2 GHz)";
        return false;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->center = hz;
    if (!impl_->dev || !impl_->running) return true;
    return impl_->writeTuner(error_);
}

std::uint64_t MsiSdr::centerFrequency() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->center;
}

bool MsiSdr::setFrequencyCorrection(double ppm) {
    if (!(ppm > -500 && ppm < 500)) {
        error_ = "correction out of range";
        return false;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->ppm = ppm;
    if (!impl_->dev || !impl_->running) return true;
    impl_->stopLocked();
    return impl_->startLocked(error_);
}

double MsiSdr::frequencyCorrection() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->ppm;
}

bool MsiSdr::setBasebandFilter(std::uint32_t hz) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->filterChoice = hz;
    if (!impl_->dev || !impl_->running) return true;
    return impl_->writeTuner(error_);
}

std::uint32_t MsiSdr::basebandFilter() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->filter();
}

bool MsiSdr::setLnaGain(bool on) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->lna = on;
    return !impl_->dev || !impl_->running || impl_->writeTunerWord(gainRegister(impl_->lna, impl_->mixer, impl_->ifGain));
}

bool MsiSdr::setMixerGain(bool on) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->mixer = on;
    return !impl_->dev || !impl_->running || impl_->writeTunerWord(gainRegister(impl_->lna, impl_->mixer, impl_->ifGain));
}

bool MsiSdr::setIfGain(int dB) {
    if (dB < 0 || dB > kMaxIfGain) {
        error_ = "IF gain out of range (0-59 dB)";
        return false;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->ifGain = dB;
    return !impl_->dev || !impl_->running || impl_->writeTunerWord(gainRegister(impl_->lna, impl_->mixer, impl_->ifGain));
}

bool MsiSdr::setGain(double dB) {
    if (!(dB >= 0 && dB < 1000)) {
        error_ = "gain out of range";
        return false;
    }
    bool lna, mixer;
    int ifg;
    splitGain(dB, lna, mixer, ifg);
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->lna = lna;
    impl_->mixer = mixer;
    impl_->ifGain = ifg;
    return !impl_->dev || !impl_->running || impl_->writeTunerWord(gainRegister(lna, mixer, ifg));
}

bool MsiSdr::lnaGain() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->lna;
}
bool MsiSdr::mixerGain() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->mixer;
}
int MsiSdr::ifGain() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->ifGain;
}
int MsiSdr::currentGain() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return (impl_->lna ? kLnaGain : 0) + (impl_->mixer ? kMixerGain : 0) + impl_->ifGain;
}

std::vector<double> MsiSdr::gains() const {
    std::vector<double> g;
    for (int i = 0; i <= kLnaGain + kMixerGain + kMaxIfGain; ++i) g.push_back(i);
    return g;
}

bool MsiSdr::start(SampleCallback callback) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->dev) {
        error_ = "not open";
        return false;
    }
    impl_->stopLocked();
    impl_->callback = callback;
    return impl_->startLocked(error_);
}

void MsiSdr::stop() {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->dev) impl_->stopLocked();
}

bool MsiSdr::streaming() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->running;
}

std::uint64_t MsiSdr::lostSamples() const { return impl_->lost.load(); }

}  // namespace msisdr
