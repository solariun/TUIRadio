// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/ServerRadio.cpp
//  Layer:  Application (the receiver shared on the network)
//
//  What this file does
//  -------------------
//  SharedRadio (ServerRadio.h): an IqServer and a DiscoveryBeacon bound to a
//  Radio.
// ============================================================================
#include "ServerRadio.h"

#include <algorithm>

#include "Options.h"

namespace app {

bool SharedRadio::start(int port, int maxClients, const std::string& name, const std::string& bindAddress, bool biasTeeOn,
                        std::string& error) {
    stop();
    name_ = name;
    Radio& r = radio_;
    ServerControl c;
    c.setCenter = [&r](double hz) { r.tuneCenter(hz); };
    c.setSampleRate = [this](double hz) { setClientRate(hz); };
    c.setGain = [&r](double dB) { r.setGain(dB); };
    c.setPpm = [&r](double ppm) { r.setPpm(ppm); };
    c.setBiasTee = [&r](bool on) { r.setBiasTee(on); };
    c.biasTeeOn = biasTeeOn;
    c.setDirectSampling = [&r](int m) { r.setDirectSampling(m); };
    c.setAgc = [&r](bool on) { r.setRtlAgc(on); };
    const std::string myName = name;
    c.info = [this, &r, myName]() {
        ServerInfo i;
        Snapshot s;
        r.snapshot(s);
        i.name = myName;
        i.device = r.sourceName();
        i.centerHz = s.centerHz;
        i.sampleRate = streamRate_ > 0 ? streamRate_.load() : s.sampleRate;
        i.minHz = 24e3;
        i.maxHz = r.maxFrequency();
        const std::vector<Source::RateRange> ranges = r.sampleRateRanges();
        for (size_t k = 0; k < ranges.size(); ++k) i.maxRate = std::max(i.maxRate, ranges[k].high);
        i.minRate = i.maxRate > 0 ? kMinNetworkRate : 0;
        i.version = versionString();
        return i;
    };
    if (!server_.start(port, maxClients, c, error, bindAddress)) return false;
    IqServer& srv = server_;
    radio_.setIqTap([this](const std::uint8_t* p, std::size_t n, double rate) { tap(p, n, rate); });
    if (!beacon_.start([&srv]() { return srv.beaconInfo(); }, error)) {
        // (served all the same; only not announced)
        error = "sharing, but not announced: " + error;
    }
    return true;
}

void SharedRadio::setClientRate(double hz) {
    const ServerRatePlan plan = planServerRate(hz, radio_.sampleRateRanges());
    if (plan.decimation == 0) return;  // (no whole multiple the device runs: ignored, as an out-of-range rate)
    {
        std::lock_guard<std::mutex> lock(rateMutex_);
        decimator_.setup(plan.decimation, plan.deviceRate);
        decimator_.reset();
        planned_ = plan.deviceRate;
    }
    radio_.setSampleRate(plan.deviceRate);
}

// Every block from the device: decimated while it comes at the rate planned
// for; as it is otherwise (the old rate while the device switches, or a rate
// set another way: the interface, a decoder).
void SharedRadio::tap(const std::uint8_t* p, std::size_t n, double rate) {
    std::lock_guard<std::mutex> lock(rateMutex_);
    if (decimator_.decimation() > 1 && rate == planned_) {
        decimator_.process(p, n, out_);
        streamRate_ = rate / decimator_.decimation();
        decimation_ = decimator_.decimation();
        if (!out_.empty()) server_.feed(&out_[0], out_.size());
        return;
    }
    streamRate_ = rate;
    decimation_ = 1;
    server_.feed(p, n);
}

void SharedRadio::stop() {
    radio_.setIqTap(std::function<void(const std::uint8_t*, std::size_t, double)>());
    beacon_.stop();
    server_.stop();
}

}  // namespace app
