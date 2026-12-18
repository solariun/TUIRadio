// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Source.h
//  Layer:  Application (where the IQ samples come from)
//
//  What this file does
//  -------------------
//  app::Source: a stream of unsigned 8-bit IQ bytes at a sample rate and a
//  centre frequency, from one of:
//    RtlSource    an RTL-SDR stick (src/rtlsdr, our own driver)
//    HackRfSource a HackRF One (src/hackrf, our own driver)
//    MsiSource    an MSi2500 / MSi001 board (MSI.SDR, SDRplay RSP1;
//                 src/msisdr, our own driver)
//    TcpSource    an rtl_tcp server on the network (host:port)
//    FileSource   a recording of raw u8 IQ (.cu8 / .iq / .bin; rtl_sdr's
//                 output), played in real time, looping
//    DemoSource   simulated stations (dsp::DemoSource), in real time
//  Every source delivers its bytes through a SampleQueue that the DSP
//  thread reads, so the radio code is the same for all of them.
// ============================================================================
#ifndef TUIRADIO_APP_SOURCE_H
#define TUIRADIO_APP_SOURCE_H

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace app {

// Blocks of bytes from the source thread to the DSP thread.  Bounded: when
// the DSP falls behind, the oldest blocks are dropped (and counted) rather
// than letting latency grow.
class SampleQueue {
public:
    explicit SampleQueue(std::size_t maxBlocks = 64);
    // Each block is stamped with the computer's clock (Unix seconds) when
    // it arrived: the time of its last sample, for the time decoders.
    void push(const std::uint8_t* data, std::size_t length);
    // Waits up to timeoutMs for a block; false on timeout.  arrived (if
    // given) receives the block's arrival time.
    bool pop(std::vector<std::uint8_t>& block, int timeoutMs, double* arrived = 0);
    void clear();
    unsigned dropped() const { return dropped_; }
    // A deeper queue (a network receiver's bursts after a stall).
    void setMaxBlocks(std::size_t n) {
        std::lock_guard<std::mutex> lock(mutex_);
        maxBlocks_ = n > 0 ? n : 1;
    }
    std::size_t size() const;

private:
    mutable std::mutex mutex_;
    std::condition_variable ready_;
    std::deque<std::vector<std::uint8_t> > blocks_;
    std::deque<double> times_;  // arrival time of each block
    std::vector<std::vector<std::uint8_t> > spare_;  // recycled buffers
    std::size_t maxBlocks_;
    std::atomic<unsigned> dropped_;
};

// A receiver's separate gain stages (a HackRF: LNA, VGA, RF amplifier; an
// MSi2500 board: LNA, IF gain, mixer).
struct GainStages {
    int lna, vga;  // dB
    bool amp;
    int ampDb;     // what the amplifier adds when on (filled by the source)
    int total() const { return lna + vga + (amp ? ampDb : 0); }
};
// Their ranges and steps (dB), and the names of the second and third
// stage when they are not "VGA gain" / "Amp (+14 dB)".
struct GainStageLimits {
    int maxLna, lnaStep, maxVga, vgaStep;
    std::string vgaName, ampName;
};

// Automatic gain, as a gain value (spec D52): far below any real gain, so
// that real negative gains (an FC0013's -29.2 ... -5.4 dB) are gains.
// Every source, the network server, the command line and the settings use
// these (before: any value below 0 meant automatic).
const double kAutoGain = -1000;
const double kMinGainDb = -50;  // the lowest real gain anyone may ask for
inline bool isAutoGain(double dB) { return !(dB > kAutoGain / 2); }  // (NaN: automatic)

class Source {
public:
    virtual ~Source() {}

    virtual bool start(std::string& error) = 0;
    virtual void stop() = 0;

    virtual std::string name() const = 0;        // shown in the status bar
    virtual double sampleRate() const = 0;
    virtual bool setSampleRate(double hz) = 0;
    virtual double centerFrequency() const = 0;
    virtual bool setCenterFrequency(double hz) = 0;
    // Gain in dB (may be negative), or kAutoGain for automatic.  gains(): the
    // steps (may be empty).
    virtual bool setGain(double dB) = 0;
    virtual std::vector<double> gains() const = 0;
    virtual bool setPpm(double) { return false; }
    virtual bool setBiasTee(bool) { return false; }
    virtual bool setDirectSampling(int) { return false; }
    // RTL-SDR only (false elsewhere): librtlsdr's offset tuning (E4000) and
    // the RTL2832U's digital AGC.
    virtual bool setOffsetTuning(bool) { return false; }
    virtual bool setRtlAgc(bool) { return false; }
    // HackRF only (false / empty elsewhere): the three gain stages set one
    // by one, and the baseband filter (Hz, 0 = automatic) with its steps.
    virtual bool hasGainStages() const { return false; }
    virtual bool setGainStages(const GainStages&) { return false; }
    virtual GainStages gainStages() const {
        GainStages g = {0, 0, false, 0};
        return g;
    }
    virtual GainStageLimits gainStageLimits() const {
        GainStageLimits l = {0, 1, 0, 1, std::string(), std::string()};
        return l;
    }
    virtual bool setBasebandFilter(double) { return false; }
    virtual std::vector<double> basebandFilters() const { return std::vector<double>(); }
    virtual bool tunable() const { return true; }  // files: no
    // The highest frequency it tunes to (Hz): the R82xx's 1.766 GHz unless
    // the source knows better (an E4000 stick: 2.2 GHz).
    virtual double maxFrequency() const { return 1.766e9; }
    // The lowest sample rate it runs at (a HackRF: 2 MS/s).
    virtual double minSampleRate() const { return 0; }
    // Every rate it can run, as ranges [low, high] in S/s (a fixed rate:
    // low = high).  The decoders' rate plan chooses from these (D49).
    struct RateRange {
        double low, high;
    };
    virtual std::vector<RateRange> sampleRateRanges() const {
        const RateRange only = {sampleRate(), sampleRate()};
        return std::vector<RateRange>(1, only);
    }
    virtual std::string lastError() const { return std::string(); }
    // Which receiver this is, as DeviceChoice::id ("rtl:<serial>",
    // "hackrf:<serial>", "demo", "tcp:<host:port>"; "" for the others).
    virtual std::string deviceId() const { return std::string(); }
    // A warning about the receiver itself ("" for none): a HackRF on
    // firmware that can tune 2.857 MHz off (D73).  "headline: details";
    // the status bar shows the headline while it is in use, a notice the
    // whole text when it starts.
    virtual std::string advice() const { return std::string(); }
    // Whether the Radio should reopen it when it fails or stops sending
    // (RTL-SDR sticks, HackRF boards, SDRconnect, rtl_tcp: yes; files and
    // the demo band never fail).
    virtual bool reconnectable() const { return true; }
    // A transceiver's receiver (ICOM): the blocks are not IQ but its
    // demodulated sound, 16-bit little-endian mono at sampleRate(); the
    // centre frequency is the radio's dial, and the mode is the radio's own
    // demodulator (setRadioMode: "USB", "LSB", "AM", "CW", "FM", "WFM").
    virtual bool audioSource() const { return false; }
    virtual bool setRadioMode(const std::string&) { return false; }
    // The transceiver's data mode (ICOM: USB-D, CI-V 1A 06), after its mode.
    virtual bool setRadioData(bool) { return false; }
    // Turned on the radio itself since the last call: true, with hz (0:
    // unchanged) and mode ("": unchanged).
    virtual bool takeRadioChange(double&, std::string&) { return false; }
    // The transceiver's antenna tuner (ICOM: its ATU, CI-V 1C 01 02; the
    // radio transmits a low carrier while it tunes).  tunerState: 0 idle,
    // 1 tuning, -1 the last start refused (no ATU, or not on this band).
    virtual bool hasTuner() const { return false; }
    virtual bool startTuner() { return false; }
    virtual int tunerState() const { return 0; }
    // The transceiver's own band scope (ICOM: CI-V 27 00, up to +-500 kHz
    // around the dial), wider than its sound: the newest whole sweep since
    // the last call, levels in dB (0 = the top of the radio's scale).
    struct ScopeFrame {
        ScopeFrame() : centerHz(0), spanHz(0) {}
        double centerHz, spanHz;
        std::vector<float> db;
    };
    virtual bool takeScope(ScopeFrame&) { return false; }
    // Its widths (Hz, the whole span; empty: no scope to set) and the one
    // asked for (setScopeSpan: one of them).
    virtual std::vector<double> scopeSpans() const { return std::vector<double>(); }
    virtual double scopeSpan() const { return 0; }
    virtual bool setScopeSpan(double) { return false; }

    SampleQueue& queue() { return queue_; }

protected:
    SampleQueue queue_;
};

// Factories.
std::unique_ptr<Source> makeRtlSource(int index);  // index into RtlSdr::find()
std::unique_ptr<Source> makeHackRfSource(int index);
std::unique_ptr<Source> makeMsiSource(int index);  // index into HackRf::find()
// rtl_tcp (or a TUIRadio server): maxHz / rate / center from its beacon (0 = the defaults).
// minRate / maxRate: the rates its server's beacon offers (D53); 0 = not told.
std::unique_ptr<Source> makeTcpSource(const std::string& hostPort, double maxHz = 0, double rate = 0, double center = 0, double minRate = 0,
                                      double maxRate = 0);

// The rates Settings > Sample rate offers for receiver `id` ("rtl:", "hackrf:",
// "msi:"; a network receiver, "tcp:", gets its server's receiver's list, told
// by `ranges`), sorted, with `current` added when the list lacks it.
std::vector<double> sampleRateChoices(const std::string& id, double current, const std::vector<Source::RateRange>& ranges);
// Whether a Source::deviceId() is a HackRF's ("hackrf:SERIAL").
bool isHackRfId(const std::string& id);
// An SDRplay RSP through SDRplay's SDRconnect (WebSocket API, port 5454).
std::unique_ptr<Source> makeSdrConnectSource(const std::string& hostPort);
std::unique_ptr<Source> makeFileSource(const std::string& path, double sampleRate, double centerHz);
// realTime false: the band as fast as the Radio takes it (tests), not paced
// at sampleRate.
std::unique_ptr<Source> makeDemoSource(double sampleRate, double centerHz, bool realTime = true);
// An ICOM transceiver from its profile (IcomSource.h); profiles in icomProfilesPath().
std::string icomProfilesPath();

// The receivers that can be chosen right now (the Device menu, --list):
// every RTL-SDR stick and HackRF board on the bus, then the demo band.
struct DeviceChoice {
    enum Kind { Rtl, HackRf, Demo, Network, Icom, Msi };  // Network: an rtl_tcp / TUIRadio server ("tcp:host:port"); Icom: a profile ("icom:<name>")
    Kind kind;
    int index;          // into RtlSdr::find() / HackRf::find() / MsiSdr::find()
    std::string label;  // "RTL-SDR: NESDR SMArt XTR (serial 00000001)", printable
    std::string id;     // as Source::deviceId() (to recognise the current one)
};
std::vector<DeviceChoice> availableDevices();
// The same, plus the receiver in use when it is a network one (so the
// Device list shows it, not the demo band).
std::vector<DeviceChoice> availableDevices(const std::string& currentId, const std::string& currentName);
// The setting that holds the receiver used last (its deviceId()).
const char* const kDeviceKey = "device";
// The receiver to open at start (D42): the index in `on` of the RTL-SDR stick
// or HackRF board whose id is `savedId`, or -1 (not on the bus, or not a USB
// receiver: the old rule applies).
int startDevice(const std::vector<DeviceChoice>& on, const std::string& savedId);
// Whether a Source::deviceId() is one to remember for the next start: an
// RTL-SDR stick or a HackRF board (never the demo band or a network source).
bool rememberDevice(const std::string& id);
std::unique_ptr<Source> makeSource(const DeviceChoice& choice, double sampleRate, double centerHz);

}  // namespace app

#endif
