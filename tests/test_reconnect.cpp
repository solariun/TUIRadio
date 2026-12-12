// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_reconnect.cpp
//
//  What this file does
//  -------------------
//  Tests the receiver link (Radio::watchLoop): a source that does not open
//  at start, then opens; one that stops sending (unplugged) and comes back;
//  the settings re-applied each time; the Device menu's switch that does
//  not keep trying; sources that are never reopened.  FakeSource stands in
//  for a stick: its start() fails while "unplugged", and while "plugged" a
//  thread pushes blocks like a USB stream.  The retry interval is shortened
//  (Radio::setRetrySeconds) so the test runs in seconds.
// ============================================================================
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>
#include <unistd.h>
#include <sys/stat.h>

#include "app/Radio.h"
#include "app/Source.h"
#include "audio/AudioOutput.h"

namespace {

int g_pass = 0, g_fail = 0;

void check(bool ok, const std::string& what) {
    if (ok) ++g_pass;
    else {
        ++g_fail;
        std::printf("FAIL  %s\n", what.c_str());
    }
}

class FakeSource : public app::Source {
public:
    std::atomic<bool> plugged;
    std::atomic<int> starts;
    std::atomic<double> lastGain, lastCenter;
    FakeSource() : plugged(false), starts(0), lastGain(-100), lastCenter(0), running_(false), center_(100e6) {}
    ~FakeSource() { stop(); }

    bool start(std::string& error) {
        ++starts;
        if (!plugged) {
            error = "no stick found (unplugged)";
            return false;
        }
        lastCenter = center_;
        running_ = true;
        thread_ = std::thread([this]() {
            std::vector<std::uint8_t> block(16384, 128);
            while (running_) {
                if (plugged) queue_.push(&block[0], block.size());
                std::this_thread::sleep_for(std::chrono::milliseconds(4));
            }
        });
        return true;
    }
    void stop() {
        running_ = false;
        if (thread_.joinable()) thread_.join();
    }
    std::string name() const { return "fake stick"; }
    double sampleRate() const { return 2048000; }
    bool setSampleRate(double) { return true; }
    double centerFrequency() const { return center_; }
    bool setCenterFrequency(double hz) {
        center_ = hz;
        return true;
    }
    bool setGain(double dB) {
        lastGain = dB;
        return true;
    }
    std::vector<double> gains() const { return std::vector<double>(1, 10.0); }
    std::string lastError() const { return plugged ? std::string() : std::string("USB device was unplugged"); }

private:
    std::atomic<bool> running_;
    std::thread thread_;
    double center_;
};

// A receiver with a strong DC offset (as a zero-IF tuner: the E4000, the
// HackRF): noise around I = 128 + 24, Q = 128 - 16.
class OffsetSource : public app::Source {
public:
    OffsetSource() : running_(false) {}
    ~OffsetSource() { stop(); }
    bool start(std::string&) {
        running_ = true;
        thread_ = std::thread([this]() {
            std::vector<std::uint8_t> block(16384);
            unsigned seed = 12345;
            while (running_) {
                for (std::size_t i = 0; i < block.size(); ++i) {
                    seed = seed * 1103515245u + 12345u;
                    const int noise = static_cast<int>((seed >> 16) % 13) - 6;
                    block[i] = static_cast<std::uint8_t>((i & 1 ? 112 : 152) + noise);
                }
                queue_.push(&block[0], block.size());
                std::this_thread::sleep_for(std::chrono::milliseconds(4));
            }
        });
        return true;
    }
    void stop() {
        running_ = false;
        if (thread_.joinable()) thread_.join();
    }
    std::string name() const { return "offset"; }
    double sampleRate() const { return 2048000; }
    bool setSampleRate(double) { return true; }
    double centerFrequency() const { return 100e6; }
    bool setCenterFrequency(double) { return true; }
    bool setGain(double) { return true; }
    std::vector<double> gains() const { return std::vector<double>(); }

private:
    std::atomic<bool> running_;
    std::thread thread_;
};

app::Snapshot snapOf(app::Radio& r) {
    app::Snapshot s;
    r.snapshot(s);
    return s;
}

// Waits up to `seconds` for cond().
template <typename F>
bool waitFor(double seconds, F cond) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(static_cast<long>(seconds * 1000));
    while (std::chrono::steady_clock::now() < end) {
        if (cond()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return cond();
}

}  // namespace

// A receiver asked for 2.048 MS/s that delivers a share of it, paced by the
// clock (P47: the FC0013 stick asked for 3.2 MS/s delivers 2.22).
class PacedShareSource : public app::Source {
public:
    explicit PacedShareSource(double share) : share_(share), running_(false) {}
    ~PacedShareSource() { stop(); }
    bool start(std::string&) {
        running_ = true;
        thread_ = std::thread([this]() {
            const std::size_t samples = 8192;
            std::vector<std::uint8_t> block(samples * 2, 128);
            const std::chrono::duration<double> every(samples / (kRate * share_));
            std::chrono::steady_clock::time_point next = std::chrono::steady_clock::now();
            while (running_) {
                queue_.push(&block[0], block.size());
                next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(every);
                std::this_thread::sleep_until(next);
            }
        });
        return true;
    }
    void stop() {
        running_ = false;
        if (thread_.joinable()) thread_.join();
    }
    std::string name() const { return "paced"; }
    double sampleRate() const { return kRate; }
    bool setSampleRate(double) { return true; }
    double centerFrequency() const { return 100e6; }
    bool setCenterFrequency(double) { return true; }
    bool setGain(double) { return true; }
    std::vector<double> gains() const { return std::vector<double>(); }

private:
    static constexpr double kRate = 2048000;
    double share_;
    std::atomic<bool> running_;
    std::thread thread_;
};
constexpr double PacedShareSource::kRate;

// D59: watched for the given seconds; true if rateShort was ever set.
bool everShort(double share, int seconds, double& measured) {
    app::RadioSettings s;
    std::string error;
    app::Radio radio(std::unique_ptr<app::Source>(new PacedShareSource(share)), audio::AudioOutput::createNull());
    if (!radio.start(s, error)) return false;
    bool seen = false;
    for (int i = 0; i < seconds * 10; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        const app::Snapshot sn = snapOf(radio);
        seen = seen || sn.rateShort;
        measured = sn.sampleRateMeasured;
    }
    radio.stop();
    return seen;
}

int main() {
    check(app::Radio::kRetrySeconds == 5, "the default retry interval is 5 s");
    // Every driver is under the same rule; only what cannot fail is not.
    check(app::makeRtlSource(0)->reconnectable() && app::makeHackRfSource(0)->reconnectable() &&
              app::makeSdrConnectSource("127.0.0.1:1")->reconnectable() && app::makeTcpSource("127.0.0.1:1")->reconnectable(),
          "RTL-SDR, HackRF, SDRconnect and rtl_tcp are reopened by the Radio");
    check(!app::makeDemoSource(2048000, 100e6)->reconnectable() &&
              !app::makeFileSource("/nonexistent.cu8", 2048000, 100e6)->reconnectable(),
          "the demo band and files are not (they cannot fail)");

    // D41: a rate the stick cannot run (a HackRF's, from the saved settings or
    // the Device menu) is refused before the stick is opened; the source keeps
    // its own rate instead of reporting 0 S/s once the stick refuses it.
    {
        std::unique_ptr<app::Source> rtl = app::makeRtlSource(0);
        const double before = rtl->sampleRate();
        check(!rtl->setSampleRate(20e6) && rtl->sampleRate() == before && before == 2048000,
              "RTL-SDR source: 20 MS/s refused, 2.048 MS/s kept");
        check(rtl->setSampleRate(2.4e6) && rtl->sampleRate() == 2.4e6, "RTL-SDR source: 2.4 MS/s taken");
        check(!rtl->setSampleRate(500e3) && rtl->sampleRate() == 2.4e6, "RTL-SDR source: 500 kS/s (between the ranges) refused");
    }

    // D42: the receiver used last, found again among those on the bus.
    {
        std::vector<app::DeviceChoice> on;
        const app::DeviceChoice a = {app::DeviceChoice::Rtl, 0, "RTL-SDR A", "rtl:A"};
        const app::DeviceChoice b = {app::DeviceChoice::Rtl, 1, "RTL-SDR B", "rtl:B"};
        const app::DeviceChoice ha = {app::DeviceChoice::HackRf, 0, "HackRF A", "hackrf:A"};
        const app::DeviceChoice hb = {app::DeviceChoice::HackRf, 1, "HackRF B", "hackrf:B"};
        const app::DeviceChoice demo = {app::DeviceChoice::Demo, 0, "Demo band", "demo"};
        on.push_back(a);
        on.push_back(b);
        on.push_back(ha);
        on.push_back(hb);
        on.push_back(demo);
        check(app::startDevice(on, "hackrf:B") == 3 && app::startDevice(on, "rtl:A") == 0,
              "startDevice: the saved receiver found by kind and serial");
        check(app::startDevice(on, "hackrf:C") == -1 && app::startDevice(on, "rtl:hackrf:A") == -1,
              "startDevice: a receiver not on the bus: none (the old rule applies)");
        check(app::startDevice(on, "demo") == -1 && app::startDevice(on, "") == -1 && app::startDevice(on, "tcp:x") == -1,
              "startDevice: the demo band, an empty or unknown id: none");
        check(app::rememberDevice("rtl:A") && app::rememberDevice("hackrf:B") && !app::rememberDevice("demo") &&
                  !app::rememberDevice("") && !app::rememberDevice("rtl_tcp 1.2.3.4"),
              "rememberDevice: only RTL-SDR sticks and HackRF boards");
    }

    // ---- a stick that is not plugged in at start
    FakeSource* fake = new FakeSource;
    app::Radio radio(std::unique_ptr<app::Source>(fake), audio::AudioOutput::createNull());
    radio.setRetrySeconds(0.2);
    app::RadioSettings s;
    s.frequency = 98.9e6;
    s.gainDb = 10;
    std::string error;
    check(radio.start(s, error) && error.empty(), "start succeeds without the stick (the program keeps running)");
    app::Snapshot sn = snapOf(radio);
    check(sn.sourceDown && sn.sourceStatus.find("unplugged") != std::string::npos,
          "the link is down, with the reason (" + sn.sourceStatus + ")");
    check(waitFor(0.7, [&]() { return fake->starts.load() >= 3; }), "it keeps trying, every interval");
    check(snapOf(radio).sourceDown, "still down while the stick is missing");
    // a decoder chosen while no samples flow shows as chosen (it showed CW, the default, and no check)
    radio.setDecoder(true, dec::Kind::Adsb, std::function<void(dec::Decoder&)>());
    sn = snapOf(radio);
    check(sn.decoderOn && sn.decoderKind == dec::Kind::Adsb, "a decoder chosen with the stick missing shows as chosen (ADSB, not CW)");
    radio.setDecoder(false, dec::Kind::Adsb, std::function<void(dec::Decoder&)>());
    check(!snapOf(radio).decoderOn, "and off again when turned off");

    fake->plugged = true;
    check(waitFor(1.0, [&]() { return !snapOf(radio).sourceDown; }), "the stick plugged in: the link comes back");
    sn = snapOf(radio);
    check(sn.reconnects == 1 && sn.sourceStatus.empty(), "one reconnection counted, no reason left");
    check(fake->lastGain.load() == 10, "the gain is set again on the reopened stick");
    check(std::fabs(fake->lastCenter.load() - (98.9e6 - 2048000 / 4.0)) < 1, "it reopens on the same centre frequency");

    // ---- unplugged while running, then back
    radio.tune(99.5e6);
    const double tunedCentre = fake->centerFrequency();
    fake->plugged = false;  // no more samples, and it will not open
    check(waitFor(1.5, [&]() { return snapOf(radio).sourceDown; }), "no samples for the interval: the link is down");
    check(snapOf(radio).sourceStatus.find("unplugged") != std::string::npos, "the reason is the source's own error");
    const int before = fake->starts.load();
    check(waitFor(0.8, [&]() { return fake->starts.load() >= before + 2; }), "and it is tried again, every interval");
    fake->plugged = true;
    check(waitFor(1.0, [&]() { return snapOf(radio).reconnects == 2 && !snapOf(radio).sourceDown; }),
          "plugged back: the link returns (second reconnection)");
    check(std::fabs(radio.settings().frequency - 99.5e6) < 1 && std::fabs(fake->lastCenter.load() - tunedCentre) < 1,
          "the dial and the centre are where they were before the unplug");
    check(waitFor(0.6, [&]() { return !snapOf(radio).sourceDown; }), "and it stays up while samples flow");

    // ---- the Device menu's switch: a receiver that does not open is not kept
    FakeSource* missing = new FakeSource;
    check(!radio.switchSource(std::unique_ptr<app::Source>(missing), error) && radio.sourceName() == "fake stick" &&
              !snapOf(radio).sourceDown,
          "switching to a receiver that does not open goes back to the previous one");
    radio.stop();

    // ---- sources that are never reopened
    app::Radio file(app::makeFileSource("/nonexistent/recording.cu8", 2048000, 100e6), audio::AudioOutput::createNull());
    check(!file.start(s, error) && !error.empty(), "a missing file fails the start (nothing to wait for)");
    app::Radio demo(app::makeDemoSource(2048000, 100e6), audio::AudioOutput::createNull());
    demo.setRetrySeconds(0.2);
    check(demo.start(s, error), "the demo band starts");
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    check(!snapOf(demo).sourceDown && snapOf(demo).reconnects == 0, "the demo band is never reopened");
    demo.stop();

    // ---- the centre spike, flattened in the picture only
    {
        const double binHz = 1000;  // 2048 bins over 2.048 MHz
        std::vector<float> db(2048, -80.f);
        const std::size_t c = 1024;
        for (int i = -8; i <= 8; ++i) db[c + i] = -65.f + static_cast<float>(-std::abs(i));  // a hump +15 dB, +-8 kHz
        db[c + 15] = -60.f;   // a real signal just outside +-12 kHz
        db[c + 300] = -50.f;  // and one far away
        std::vector<float> before = db;
        app::Radio::flattenCentre(db, binHz);
        bool flat = true;
        for (int i = -8; i <= 8; ++i) flat = flat && db[c + i] <= -79.f;
        check(flat, "centre spike: the hump around DC drawn at the floor");
        check(db[c + 15] == -60.f && db[c + 300] == -50.f, "centre spike: signals elsewhere (even 15 kHz away) untouched");
        std::vector<float> quiet(2048, -80.f);
        quiet[c + 5] = -40.f;  // a signal 5 kHz off a quiet centre
        app::Radio::flattenCentre(quiet, binHz);
        check(quiet[c + 5] == -40.f, "centre spike: nothing changes when the centre itself is quiet");
        std::vector<float> tiny(8, -80.f);
        app::Radio::flattenCentre(tiny, binHz);
        check(tiny == std::vector<float>(8, -80.f), "centre spike: tiny spectra left alone");
        (void)before;
    }

    // ---- baseband recording: the bytes as they arrive
    {
        char tmpl[] = "/tmp/tuiradio-iq-XXXXXX";
        const char* dir = mkdtemp(tmpl);
        FakeSource* rec = new FakeSource;
        rec->plugged = true;
        app::Radio r(std::unique_ptr<app::Source>(rec), audio::AudioOutput::createNull());
        check(dir && r.start(s, error), "a source for the baseband recording starts");
        std::string path;
        check(r.startBasebandRecording(std::string(dir ? dir : "/tmp") + "/iq", error, true, &path) && r.basebandRecording(),
              "baseband recording starts (" + path + ")");
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
        r.stopBasebandRecording();
        struct stat st;
        bool same = false;
        if (::stat(path.c_str(), &st) == 0 && st.st_size > 0) {
            std::FILE* f = std::fopen(path.c_str(), "rb");
            std::vector<unsigned char> data(static_cast<std::size_t>(st.st_size));
            same = f && std::fread(&data[0], 1, data.size(), f) == data.size() && data.size() % 2 == 0;
            for (std::size_t i = 0; same && i < data.size(); ++i) same = data[i] == 128;  // (FakeSource sends 128s)
            if (f) std::fclose(f);
        }
        check(same && path.size() > 4 && path.compare(path.size() - 4, 4, ".cu8") == 0 && !r.basebandRecording(),
              "baseband recording: a .cu8 with exactly the samples that arrived, closed on stop");
        r.stop();
        std::remove(path.c_str());
        if (dir) ::rmdir(dir);
    }

    // ---- the DC offset: removed before the spectrum (no spike at the centre)
    app::Radio dcRadio(std::unique_ptr<app::Source>(new OffsetSource), audio::AudioOutput::createNull());
    check(dcRadio.start(s, error), "a receiver with a DC offset starts");
    bool flat = false;
    double spike = 0;
    for (int tries = 0; tries < 40 && !flat; ++tries) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        app::Snapshot sn2 = snapOf(dcRadio);
        const std::vector<float>& sp = sn2.spectrum;
        if (sp.size() < 256) continue;
        const std::size_t c = sp.size() / 2;
        float centre = -1e9f;
        for (std::size_t i = c - 2; i <= c + 2; ++i) centre = std::max(centre, sp[i]);
        std::vector<float> around(sp.begin() + static_cast<long>(c - 120), sp.begin() + static_cast<long>(c - 20));
        around.insert(around.end(), sp.begin() + static_cast<long>(c + 20), sp.begin() + static_cast<long>(c + 120));
        std::sort(around.begin(), around.end());
        spike = centre - around[around.size() / 2];
        flat = spike < 6;
    }
    check(flat, "the DC offset is removed: no spike at the centre of the spectrum (" + std::to_string(spike) + " dB)");
    dcRadio.stop();

    // D59 / P47: a receiver that delivers less than asked is reported.
    {
        double got = 0;
        check(everShort(0.69, 5, got), "a receiver delivering 69 % of 2.048 MS/s is reported short (" + std::to_string(got / 1e6) + " MS/s)");
        check(!everShort(1.0, 5, got), "one delivering all of it is not (" + std::to_string(got / 1e6) + " MS/s)");
        check(app::Radio::kShortWindows == 3 && app::Radio::kShortRatio == 0.95, "short: 3 windows under 95 %");
    }

    std::printf("%d checks, %d failed\n", g_pass + g_fail, g_fail);
    return g_fail ? 1 : 0;
}
