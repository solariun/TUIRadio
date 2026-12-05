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

#include "Options.h"

namespace app {

bool SharedRadio::start(int port, int maxClients, const std::string& name, const std::string& bindAddress, std::string& error) {
    stop();
    name_ = name;
    Radio& r = radio_;
    ServerControl c;
    c.setCenter = [&r](double hz) { r.tuneCenter(hz); };
    c.setSampleRate = [&r](double hz) { r.setSampleRate(hz); };
    c.setGain = [&r](double dB) { r.setGain(dB); };
    c.setPpm = [&r](double ppm) { r.setPpm(ppm); };
    c.setBiasTee = [&r](bool on) { r.setBiasTee(on); };
    c.setDirectSampling = [&r](int m) { r.setDirectSampling(m); };
    c.setAgc = [&r](bool on) { r.setRtlAgc(on); };
    const std::string myName = name;
    c.info = [&r, myName]() {
        ServerInfo i;
        Snapshot s;
        r.snapshot(s);
        i.name = myName;
        i.device = r.sourceName();
        i.centerHz = s.centerHz;
        i.sampleRate = s.sampleRate;
        i.minHz = 24e3;
        i.maxHz = r.maxFrequency();
        i.version = versionString();
        return i;
    };
    if (!server_.start(port, maxClients, c, error, bindAddress)) return false;
    IqServer& srv = server_;
    radio_.setIqTap([&srv](const std::uint8_t* p, std::size_t n) { srv.feed(p, n); });
    if (!beacon_.start([&srv]() { return srv.beaconInfo(); }, error)) {
        // (served all the same; only not announced)
        error = "sharing, but not announced: " + error;
    }
    return true;
}

void SharedRadio::stop() {
    radio_.setIqTap(std::function<void(const std::uint8_t*, std::size_t)>());
    beacon_.stop();
    server_.stop();
}

}  // namespace app
