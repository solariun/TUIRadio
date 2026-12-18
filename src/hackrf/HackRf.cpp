// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/hackrf/HackRf.cpp
//  Layer:  HackRF driver (in software, no libhackrf, no libusb)
//
//  What this file does
//  -------------------
//  Implements hackrf::HackRf (see HackRf.h) with the firmware's USB vendor
//  requests:
//
//    #   request (HACKRF_VENDOR_REQUEST_*)  dir  value / index / data
//    1   SET_TRANSCEIVER_MODE               out  mode (0 off, 1 receive)
//    6   SAMPLE_RATE_SET                    out  8 bytes: u32 freq_hz, u32 divider (LE)
//    7   BASEBAND_FILTER_BANDWIDTH_SET      out  value bw & 0xffff, index bw >> 16
//    14  BOARD_ID_READ                      in   1 byte
//    15  VERSION_STRING_READ                in   up to 255 bytes of text
//    16  SET_FREQ                           out  8 bytes: u32 MHz, u32 Hz remainder (LE)
//    17  AMP_ENABLE                         out  value 0/1
//    18  BOARD_PARTID_SERIALNO_READ         in   24 bytes: u32 part id[2], serial[4]
//    19  SET_LNA_GAIN                       in   index = dB (multiple of 8), 1 byte ok
//    20  SET_VGA_GAIN                       in   index = dB (even), 1 byte ok
//    23  ANTENNA_ENABLE                     out  value 0/1
//
//  Samples arrive on bulk endpoint 0x81 as signed 8-bit I, Q.
//
//  How it fits in
//  --------------
//  Follows libhackrf's hackrf.c (BSD-3-Clause, Copyright Great Scott Gadgets,
//  Michael Ossmann, Benjamin Vernoux, Jared Boone): the same requests and
//  payloads, the same baseband filter table and rounding
//  (hackrf_compute_baseband_filter_bw), the filter set to 3/4 of the
//  sample rate as hackrf_set_sample_rate does.
//
//  Contributing
//  ------------
//  USB failures are IoError internally; every public method catches them
//  and returns false + error().  Payloads are built byte by byte (little-
//  endian), never by copying a struct.
// ============================================================================
#include "HackRf.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <atomic>
#include <condition_variable>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>

namespace hackrf {

const std::uint64_t HackRf::kMinFrequency;
const std::uint64_t HackRf::kMaxFrequency;
const std::uint32_t HackRf::kMinSampleRate;
const std::uint32_t HackRf::kMaxSampleRate;
const int HackRf::kMaxLnaGain;
const int HackRf::kMaxVgaGain;
const int HackRf::kAmpGain;

namespace {

class IoError : public std::runtime_error {
public:
    explicit IoError(const std::string& what) : std::runtime_error(what) {}
};

enum Request {
    kSetTransceiverMode = 1,
    kSampleRateSet = 6,
    kBasebandFilterSet = 7,
    kBoardIdRead = 14,
    kVersionStringRead = 15,
    kSetFreq = 16,
    kAmpEnable = 17,
    kPartIdSerialRead = 18,
    kSetLnaGain = 19,
    kSetVgaGain = 20,
    kAntennaEnable = 23,
};
enum { kModeOff = 0, kModeReceive = 1 };

const std::uint8_t kSampleEndpoint = 0x81;
const unsigned kTimeoutMs = 500;

// (vendor, product): HackRF One, Jawbreaker, rad1o.
const std::uint16_t kIds[][2] = {{0x1d50, 0x6089}, {0x1d50, 0x604b}, {0x1d50, 0xcc15}};

// The MAX2837's baseband filters (max2837_ft), Hz.
const std::uint32_t kFilters[] = {1750000, 2500000,  3500000,  5000000,  5500000,  6000000,  7000000,  8000000,
                                  9000000, 10000000, 12000000, 14000000, 15000000, 20000000, 24000000, 28000000};

// hackrf_compute_baseband_filter_bw(): the nearest filter at or below bw
// (the first one when bw is below it).
std::uint32_t filterFor(std::uint32_t bw) {
    const std::size_t n = sizeof kFilters / sizeof kFilters[0];
    std::size_t i = 0;
    while (i < n && kFilters[i] < bw) ++i;
    if (i == n) return kFilters[n - 1];
    if (i > 0 && kFilters[i] > bw) --i;
    return kFilters[i];
}

void putLe32(std::uint8_t* p, std::uint32_t v) {
    for (int i = 0; i < 4; ++i) p[i] = static_cast<std::uint8_t>(v >> (8 * i));
}

std::uint32_t le32(const std::uint8_t* p) {
    return p[0] | (std::uint32_t(p[1]) << 8) | (std::uint32_t(p[2]) << 16) | (std::uint32_t(p[3]) << 24);
}

}  // namespace

// ---------------------------------------------------------------------------
//  Impl: the open board and the state re-applied after a ppm change.
// ---------------------------------------------------------------------------
struct HackRf::Impl {
    std::unique_ptr<usb::Device> device;
    std::mutex mutex;
    int boardId;
    std::string version, serial;
    std::uint32_t rate;
    std::uint64_t frequency;
    double ppm;
    std::uint32_t filter;  // 0 = automatic
    int lna, vga;          // the gains last set (dB)
    bool amp, antenna;
    bool streaming;
    // The software gain control (the board has none): on with setAutoGain().
    // It decides on the USB thread (agcBlock) and writes the registers on a
    // thread of its own (agcLoop), so the stream never waits for a request.
    std::atomic<bool> agc;
    std::atomic<bool> agcReset;  // setAutoGain(): the USB thread clears its sums
    std::atomic<int> agcGain;    // the total last decided (LNA + VGA), dB
    double agcEnergy;            // the samples' energy since the last decision (USB thread only)
    std::uint64_t agcCount, agcClipped, agcBytes;
    std::mutex agcWake;          // guards agcPending / agcQuit for agcCv
    std::condition_variable agcCv;
    bool agcPending, agcQuit;
    int agcWanted;
    std::thread agcThread;

    Impl()
        : boardId(-1), rate(0), frequency(0), ppm(0), filter(0), lna(kDefaultLna), vga(kDefaultVga), amp(false),
          antenna(false), streaming(false), agc(false), agcReset(false), agcGain(kAgcStart), agcEnergy(0), agcCount(0),
          agcClipped(0), agcBytes(0), agcPending(false), agcQuit(false), agcWanted(0) {}

    ~Impl() { stopAgcThread(); }

    static const int kDefaultLna = 16;   // dB, at open (SDR++'s defaults)
    static const int kDefaultVga = 24;
    static const int kAgcStart = kDefaultLna + kDefaultVga;  // dB, where the control starts
    static const int kAgcMax = kMaxLnaGain + kMaxVgaGain;    // the RF amplifier left off (it overloads easily)
    static const int kLnaStep = 8;

    // Runs on the USB thread for every block: measures every 8th sample;
    // every 0.2 s of samples, decides.  Target: the RMS between -26 and
    // -12 dBFS with almost nothing at the rails; a clipping or loud signal
    // backs off 6 dB at once, a quiet one rises 4 dB.  The decision goes
    // to agcLoop (never a USB request here, never a wait on a request).
    void agcBlock(const std::int8_t* iq, std::size_t n) {
        if (!agc.load()) return;
        if (agcReset.exchange(false)) {
            agcEnergy = 0;
            agcCount = agcClipped = agcBytes = 0;
        }
        for (std::size_t i = 0; i < n; i += 8) {
            const int v = iq[i];
            agcEnergy += v * v;
            if (v >= 127 || v <= -127) ++agcClipped;
            ++agcCount;
        }
        agcBytes += n;
        if (rate == 0 || agcBytes < static_cast<std::uint64_t>(rate) * 2 / 5 || agcCount == 0) return;
        const double rms = 10 * std::log10(agcEnergy / agcCount / 16384.0 + 1e-12);
        const double clipped = static_cast<double>(agcClipped) / agcCount;
        agcEnergy = 0;
        agcCount = agcClipped = agcBytes = 0;
        int next = agcGain.load();
        if (clipped > 0.002 || rms > -12) next -= 6;
        else if (rms < -26) next += 4;
        next = next < 0 ? 0 : next > kAgcMax ? kAgcMax : next;
        if (next == agcGain.load()) return;
        agcGain = next;
        {
            std::lock_guard<std::mutex> wake(agcWake);  // (held for two stores: never waits on USB)
            agcWanted = next;
            agcPending = true;
        }
        agcCv.notify_one();
    }
    // The control's writer thread: sleeps until a decision or stop().
    void agcLoop() {
        for (;;) {
            int total = 0;
            {
                std::unique_lock<std::mutex> wake(agcWake);
                agcCv.wait(wake, [this]() { return agcPending || agcQuit; });
                if (agcQuit) return;
                agcPending = false;
                total = agcWanted;
            }
            std::lock_guard<std::mutex> lock(mutex);
            if (agc.load()) applyAgc(total);
        }
    }
    void startAgcThread() {
        stopAgcThread();
        agcQuit = false;
        agcPending = false;
        agcThread = std::thread(&Impl::agcLoop, this);
    }
    void stopAgcThread() {
        if (!agcThread.joinable()) return;
        {
            std::lock_guard<std::mutex> wake(agcWake);
            agcQuit = true;
        }
        agcCv.notify_one();
        agcThread.join();
    }
    // A total over LNA and VGA with as few writes as possible: the LNA
    // stays while the VGA can make up the rest (one request per step);
    // past that, the nearest LNA step that brings the VGA back in range.
    // The stage that goes down is written first, so the gain never passes
    // above either end on its way.  The amplifier is not touched.
    static void agcSplit(int total, int currentLna, int& l, int& v) {
        const int lowest = std::max(0, total - kMaxVgaGain);
        const int lnaLow = (lowest + kLnaStep - 1) / kLnaStep * kLnaStep;
        const int lnaHigh = std::min(kMaxLnaGain, total) / kLnaStep * kLnaStep;
        l = currentLna < lnaLow ? lnaLow : currentLna > lnaHigh ? lnaHigh : currentLna;
        v = total - l;
    }
    void applyAgc(int total) {
        int l = 0, v = 0;
        agcSplit(total, lna, l, v);
        try {
            if (l < lna) {
                setLna(l);
                if (v != vga) setVga(v);
            } else {
                if (v != vga) setVga(v);
                if (l != lna) setLna(l);
            }
        } catch (const std::exception&) {
            // (Unplugged: the stream stops by itself.)
        }
    }

    void setLna(int dB) {
        gainRequest(kSetLnaGain, dB);
        lna = dB;
    }
    void setVga(int dB) {
        gainRequest(kSetVgaGain, dB);
        vga = dB;
    }
    void setAmp(bool on) {
        out(kAmpEnable, on ? 1 : 0, 0, 0, 0);
        amp = on;
    }
    void setAntenna(bool on) {
        out(kAntennaEnable, on ? 1 : 0, 0, 0, 0);
        antenna = on;
    }
    // The RF path again: the firmware powers it down while the transceiver
    // is off and sets it up afresh when it starts receiving, so libhackrf's
    // hackrf_transfer tunes (and sets gains, amplifier and antenna power)
    // after hackrf_start_rx.  Done the same way here, right after switching
    // to receive.  Never the sample rate or the baseband filter: sent at
    // that moment they left the board streaming ~12.5 MS/s whatever rate
    // was asked (E61, measured on a HackRF One, firmware 2024.02.1); they
    // were set before the switch and the firmware keeps them.
    void applyAfterReceive() {
        applyFrequency();
        setAmp(amp);
        setAntenna(antenna);
        setLna(lna);
        setVga(vga);
    }

    void out(std::uint8_t request, std::uint16_t value, std::uint16_t index, std::uint8_t* data, std::uint16_t length) {
        const int n = device->control(0x40, request, value, index, data, length, kTimeoutMs);
        if (n != length)
            throw IoError("HackRF request " + std::to_string(request) + " failed: " + device->lastError());
    }
    int in(std::uint8_t request, std::uint16_t value, std::uint16_t index, std::uint8_t* data, std::uint16_t length) {
        const int n = device->control(0xc0, request, value, index, data, length, kTimeoutMs);
        if (n < 0) throw IoError("HackRF request " + std::to_string(request) + " failed: " + device->lastError());
        return n;
    }

    // The board's real frequency for a wanted one, given its crystal error.
    double corrected(double hz) const { return hz / (1.0 + ppm * 1e-6); }

    void applyRate() {
        if (rate == 0) return;
        const std::uint32_t r = static_cast<std::uint32_t>(std::floor(corrected(rate) + 0.5));
        std::uint8_t data[8];
        putLe32(data, r);  // freq_hz
        putLe32(data + 4, 1);  // divider
        out(kSampleRateSet, 0, 0, data, 8);
        applyFilter();
    }
    void applyFilter() {
        const std::uint32_t bw = filter ? filterFor(filter) : filterFor(static_cast<std::uint32_t>(0.75 * rate));
        out(kBasebandFilterSet, static_cast<std::uint16_t>(bw & 0xffff), static_cast<std::uint16_t>(bw >> 16), 0, 0);
    }
    void applyFrequency() {
        if (frequency == 0) return;
        const std::uint64_t f = static_cast<std::uint64_t>(std::floor(corrected(static_cast<double>(frequency)) + 0.5));
        std::uint8_t data[8];
        putLe32(data, static_cast<std::uint32_t>(f / 1000000u));
        putLe32(data + 4, static_cast<std::uint32_t>(f % 1000000u));
        out(kSetFreq, 0, 0, data, 8);
    }
    // SET_LNA_GAIN / SET_VGA_GAIN are IN requests answering one byte,
    // non-zero when the firmware took the value.
    void gainRequest(std::uint8_t request, int dB) {
        std::uint8_t ok = 0;
        if (in(request, 0, static_cast<std::uint16_t>(dB), &ok, 1) != 1 || ok == 0)
            throw IoError("HackRF refused gain " + std::to_string(dB) + " dB");
    }
};

// ---------------------------------------------------------------------------
//  Public API
// ---------------------------------------------------------------------------

const int HackRf::Impl::kDefaultLna;
const int HackRf::Impl::kDefaultVga;
const int HackRf::Impl::kAgcStart;
const int HackRf::Impl::kAgcMax;
const int HackRf::Impl::kLnaStep;

HackRf::HackRf() : impl_(new Impl) {}

HackRf::~HackRf() { close(); }

std::vector<usb::DeviceInfo> HackRf::find() {
    std::vector<std::pair<std::uint16_t, std::uint16_t> > ids;
    for (std::size_t i = 0; i < sizeof kIds / sizeof kIds[0]; ++i) ids.push_back(std::make_pair(kIds[i][0], kIds[i][1]));
    return usb::Device::find(ids);
}

bool HackRf::open(const usb::DeviceInfo& info) {
    std::string usbError;
    std::unique_ptr<usb::Device> device = usb::Device::open(info, 0, usbError);
    if (!device) {
        close();
        error_ = usbError.empty() ? std::string("Cannot open the HackRF") : usbError;
        return false;
    }
    return open(std::move(device), info);
}

bool HackRf::open(std::unique_ptr<usb::Device> device, const usb::DeviceInfo&) {
    close();
    if (!device) {
        error_ = "Cannot open the HackRF";
        return false;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->device = std::move(device);
    try {
        std::uint8_t id = 0xff;
        if (impl_->in(kBoardIdRead, 0, 0, &id, 1) != 1) throw IoError("HackRF: no board id");
        impl_->boardId = id;
        std::uint8_t text[255];
        int n = impl_->in(kVersionStringRead, 0, 0, text, sizeof text);
        impl_->version.clear();
        for (int i = 0; i < n && text[i]; ++i)
            impl_->version += text[i] >= 0x20 && text[i] < 0x7f ? static_cast<char>(text[i]) : '?';
        std::uint8_t ids[24];
        impl_->serial.clear();
        try {
            if (impl_->in(kPartIdSerialRead, 0, 0, ids, sizeof ids) == 24) {
                char hex[40];
                std::snprintf(hex, sizeof hex, "%08x%08x%08x%08x", le32(ids + 8), le32(ids + 12), le32(ids + 16),
                              le32(ids + 20));
                impl_->serial = hex;
            }
        } catch (const IoError&) {
            // (Old firmware: no serial number.)
        }
        impl_->out(kSetTransceiverMode, kModeOff, 0, 0, 0);
        impl_->setAmp(false);
        impl_->setAntenna(false);
        impl_->setLna(Impl::kDefaultLna);
        impl_->setVga(Impl::kDefaultVga);
    } catch (const std::exception& e) {
        error_ = e.what();
        impl_->device.reset();
        return false;
    }
    error_.clear();
    return true;
}

void HackRf::close() {
    if (!impl_->device) return;
    stop();
    std::lock_guard<std::mutex> lock(impl_->mutex);
    try {
        impl_->out(kAntennaEnable, 0, 0, 0, 0);  // never leave the antenna port powered
        impl_->out(kSetTransceiverMode, kModeOff, 0, 0, 0);
    } catch (const std::exception&) {
        // Unplugged: nothing left to switch off.
    }
    impl_->device.reset();
    Impl fresh;
    impl_->boardId = fresh.boardId;
    impl_->version.clear();
    impl_->serial.clear();
    impl_->rate = fresh.rate;
    impl_->frequency = fresh.frequency;
    impl_->ppm = fresh.ppm;
    impl_->filter = fresh.filter;
    impl_->lna = fresh.lna;
    impl_->vga = fresh.vga;
    impl_->amp = fresh.amp;
    impl_->antenna = fresh.antenna;
    impl_->agc = false;
    impl_->agcGain = Impl::kAgcStart;
    impl_->streaming = false;
}

bool HackRf::isOpen() const { return static_cast<bool>(impl_->device); }

std::string HackRf::boardName() const {
    switch (impl_->boardId) {
        case 0: return "Jellybean";
        case 1: return "Jawbreaker";
        case 2: return "HackRF One";
        case 3: return "rad1o";
        case 4: return "HackRF One r9";
        case -1: return std::string();
        default: return "HackRF (board " + std::to_string(impl_->boardId) + ")";
    }
}

std::string HackRf::firmwareVersion() const { return impl_->version; }

std::string HackRf::serialNumber() const { return impl_->serial; }

namespace {

const int kMaxVersionDigits = 6;  // per field: more is not a release number

// Reads digits at s[at], at most kMaxVersionDigits of them; false if none.
bool versionField(const std::string& s, std::size_t& at, int& value) {
    const std::size_t start = at;
    value = 0;
    while (at < s.size() && s[at] >= '0' && s[at] <= '9' && at - start < static_cast<std::size_t>(kMaxVersionDigits))
        value = value * 10 + (s[at++] - '0');
    return at > start && (at == s.size() || s[at] < '0' || s[at] > '9');
}

// "YYYY.MM.N" (a release's version string) into its three numbers.
bool releaseVersion(const std::string& s, int& year, int& month, int& patch) {
    std::size_t at = 0;
    if (!versionField(s, at, year) || at >= s.size() || s[at++] != '.') return false;
    if (!versionField(s, at, month) || at >= s.size() || s[at++] != '.') return false;
    return versionField(s, at, patch);
}

}  // namespace

const char* const HackRf::kLockFixFirmware = "2026.01.3";

std::string HackRf::firmwareAdvice(const std::string& version) {
    int year = 0, month = 0, patch = 0, fixYear = 0, fixMonth = 0, fixPatch = 0;
    if (!releaseVersion(version, year, month, patch)) return std::string();
    releaseVersion(kLockFixFirmware, fixYear, fixMonth, fixPatch);
    const bool older = year != fixYear ? year < fixYear : month != fixMonth ? month < fixMonth : patch < fixPatch;
    if (!older) return std::string();
    return "HackRF firmware " + version + " is older than " + kLockFixFirmware +
           ": after a retune it can tune 2.857 MHz off (a mixer lock fault, fixed in " + kLockFixFirmware +
           "); update it with hackrf_spiflash";
}

#define HACKRF_CALL(body)                    \
    if (!isOpen()) {                         \
        error_ = "HackRF not open";          \
        return false;                        \
    }                                        \
    std::lock_guard<std::mutex> lock(impl_->mutex); \
    try {                                    \
        body;                                \
    } catch (const std::exception& e) {      \
        error_ = e.what();                   \
        return false;                        \
    }                                        \
    return true;

bool HackRf::setSampleRate(std::uint32_t hz) {
    if (hz < kMinSampleRate || hz > kMaxSampleRate) {
        error_ = "Invalid sample rate: the HackRF takes 2-20 MS/s";
        return false;
    }
    HACKRF_CALL(impl_->rate = hz; impl_->applyRate())
}

std::uint32_t HackRf::sampleRate() const { return impl_->rate; }

bool HackRf::setCenterFrequency(std::uint64_t hz) {
    if (hz < kMinFrequency || hz > kMaxFrequency) {
        error_ = "Frequency out of the HackRF's range (1 MHz - 6 GHz)";
        return false;
    }
    HACKRF_CALL(impl_->frequency = hz; impl_->applyFrequency())
}

std::uint64_t HackRf::centerFrequency() const { return impl_->frequency; }

bool HackRf::setFrequencyCorrection(double ppm) {
    if (!std::isfinite(ppm) || std::fabs(ppm) > 1000) {
        error_ = "Frequency correction must be within +-1000 ppm";
        return false;
    }
    HACKRF_CALL(impl_->ppm = ppm; impl_->applyRate(); impl_->applyFrequency())
}

double HackRf::frequencyCorrection() const { return impl_->ppm; }

bool HackRf::setBasebandFilter(std::uint32_t hz) { HACKRF_CALL(impl_->filter = hz; if (impl_->rate) impl_->applyFilter()) }

bool HackRf::setLnaGain(int dB) {
    dB = dB < 0 ? 0 : dB > kMaxLnaGain ? kMaxLnaGain : dB;
    impl_->agc = false;
    HACKRF_CALL(impl_->setLna(dB & ~7))
}

bool HackRf::setVgaGain(int dB) {
    dB = dB < 0 ? 0 : dB > kMaxVgaGain ? kMaxVgaGain : dB;
    impl_->agc = false;
    HACKRF_CALL(impl_->setVga(dB & ~1))
}

bool HackRf::setAmp(bool on) {
    impl_->agc = false;
    HACKRF_CALL(impl_->setAmp(on))
}

void HackRf::splitGain(double dB, int& lna, int& vga, bool& amp) {
    const int top = kAmpGain + kMaxLnaGain + kMaxVgaGain;
    // Clamped as a double first: a huge value never reaches the int cast.
    const double d = std::isfinite(dB) ? std::max(0.0, std::min(static_cast<double>(top), dB)) : 0.0;
    const int g = static_cast<int>(std::floor(d / 2 + 0.5)) * 2;
    amp = g > kMaxLnaGain + kMaxVgaGain;
    int rest = g - (amp ? kAmpGain : 0);
    lna = rest / 8 * 8;
    if (lna > kMaxLnaGain) lna = kMaxLnaGain;
    vga = rest - lna;
    if (vga > kMaxVgaGain) vga = kMaxVgaGain;
}

bool HackRf::setGain(double dB) {
    int lna = 0, vga = 0;
    bool amp = false;
    splitGain(dB, lna, vga, amp);
    impl_->agc = false;
    HACKRF_CALL(impl_->setAmp(amp); impl_->setLna(lna); impl_->setVga(vga))
}

bool HackRf::setAutoGain() {
    // No AGC in the hardware: the driver's own (Impl::agcBlock), from 40 dB.
    if (!isOpen()) {
        error_ = "HackRF not open";
        return false;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    try {
        if (impl_->amp) impl_->setAmp(false);
    } catch (const std::exception& e) {
        error_ = e.what();
        return false;
    }
    impl_->applyAgc(Impl::kAgcStart);
    impl_->agcGain = Impl::kAgcStart;
    impl_->agcReset = true;
    impl_->agc = true;
    return true;
}

bool HackRf::autoGain() const { return impl_->agc.load(); }

int HackRf::currentGain() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->lna + impl_->vga + (impl_->amp ? kAmpGain : 0);
}

int HackRf::lnaGain() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->lna;
}

int HackRf::vgaGain() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->vga;
}

bool HackRf::amp() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->amp;
}

std::vector<std::uint32_t> HackRf::basebandFilters() {
    return std::vector<std::uint32_t>(kFilters, kFilters + sizeof kFilters / sizeof kFilters[0]);
}

std::vector<double> HackRf::gains() const {
    std::vector<double> steps;
    for (int g = 0; g <= kAmpGain + kMaxLnaGain + kMaxVgaGain; g += 2) steps.push_back(g);
    return steps;
}

bool HackRf::setAntennaPower(bool on) { HACKRF_CALL(impl_->setAntenna(on)) }

bool HackRf::start(SampleCallback callback, std::size_t bufferBytes, int transfers) {
    if (!isOpen()) {
        error_ = "HackRF not open";
        return false;
    }
    if (bufferBytes == 0 || bufferBytes % 512 != 0) {
        error_ = "Buffer size must be a non-zero multiple of 512 bytes";
        return false;
    }
    stop();
    std::lock_guard<std::mutex> lock(impl_->mutex);
    try {
        impl_->out(kSetTransceiverMode, kModeReceive, 0, 0, 0);
        impl_->applyAfterReceive();
    } catch (const std::exception& e) {
        error_ = e.what();
        return false;
    }
    Impl* im = impl_.get();
    usb::BulkCallback bulk = [callback, im](const std::uint8_t* data, std::size_t n) {
        const std::int8_t* iq = reinterpret_cast<const std::int8_t*>(data);
        im->agcBlock(iq, n);
        callback(iq, n);
    };
    if (!impl_->device->startStream(kSampleEndpoint, bufferBytes, transfers, bulk)) {
        error_ = impl_->device->lastError();
        try {
            impl_->out(kSetTransceiverMode, kModeOff, 0, 0, 0);
        } catch (const std::exception&) {
        }
        return false;
    }
    impl_->streaming = true;
    impl_->startAgcThread();
    return true;
}

void HackRf::stop() {
    if (!impl_->device || !impl_->streaming) return;
    impl_->device->stopStream();  // (not under the mutex: the stream thread never takes it)
    impl_->stopAgcThread();       // (nor this: its writer takes it)
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->streaming = false;
    try {
        impl_->out(kSetTransceiverMode, kModeOff, 0, 0, 0);
    } catch (const std::exception&) {
    }
}

void HackRf::toUnsigned(const std::int8_t* in, std::uint8_t* out, std::size_t bytes) {
    for (std::size_t i = 0; i < bytes; ++i) out[i] = static_cast<std::uint8_t>(static_cast<int>(in[i]) + 128);
}

}  // namespace hackrf
