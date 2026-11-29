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
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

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

int main() {
    check(app::Radio::kRetrySeconds == 5, "the default retry interval is 5 s");
    // Every driver is under the same rule; only what cannot fail is not.
    check(app::makeRtlSource(0)->reconnectable() && app::makeHackRfSource(0)->reconnectable() &&
              app::makeSdrConnectSource("127.0.0.1:1")->reconnectable() && app::makeTcpSource("127.0.0.1:1")->reconnectable(),
          "RTL-SDR, HackRF, SDRconnect and rtl_tcp are reopened by the Radio");
    check(!app::makeDemoSource(2048000, 100e6)->reconnectable() &&
              !app::makeFileSource("/nonexistent.cu8", 2048000, 100e6)->reconnectable(),
          "the demo band and files are not (they cannot fail)");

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

    std::printf("%d checks, %d failed\n", g_pass + g_fail, g_fail);
    return g_fail ? 1 : 0;
}
