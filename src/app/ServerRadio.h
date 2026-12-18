// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/ServerRadio.h
//  Layer:  Application (the receiver shared on the network)
//
//  What this file does
//  -------------------
//  SharedRadio: a Radio served on the network (Server.h), with its beacon:
//
//      app::SharedRadio share(radio);
//      share.start(1234, 4, "shack-pi", "", false, error);   // port, clients, name, bind, bias-tee on
//      share.clients();  share.stop();
//
//  The clients' commands drive the Radio (a client's frequency becomes the
//  stick's centre); the Radio's IQ goes to them as it arrives.  Used by the
//  interface (Device > Share this receiver) and by --server (no interface).
// ============================================================================
#ifndef TUIRADIO_APP_SERVERRADIO_H
#define TUIRADIO_APP_SERVERRADIO_H

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "IqDecimator.h"
#include "Radio.h"
#include "Server.h"

namespace app {

class SharedRadio {
public:
    explicit SharedRadio(Radio& radio) : radio_(radio), planned_(0), streamRate_(0), decimation_(1) {}
    ~SharedRadio() { stop(); }
    // biasTeeOn: a client may turn the antenna power on (--server-bias-tee, D71); off always.
    bool start(int port, int maxClients, const std::string& name, const std::string& bindAddress, bool biasTeeOn,
               std::string& error);
    void stop();
    bool running() const { return server_.running(); }
    int port() const { return server_.port(); }
    int clients() const { return server_.clients(); }
    std::vector<std::string> clientAddresses() const { return server_.clientAddresses(); }
    std::uint64_t bytesSent() const { return server_.bytesSent(); }
    std::uint64_t blocksOffered() const { return server_.blocksOffered(); }
    std::uint64_t blocksDropped() const { return server_.blocksDropped(); }
    std::string id() const { return server_.beaconInfo().id; }  // (its own beacon, to tell it apart)
    // The rate the clients get (the device's / N while decimating, D53) and N.
    double streamRate() const { return streamRate_; }
    int decimation() const { return decimation_; }
    // A client's rate: the device at a whole multiple it runs, decimated (D53).
    void setClientRate(double hz);

private:
    Radio& radio_;
    IqServer server_;
    DiscoveryBeacon beacon_;
    std::string name_;
    void tap(const std::uint8_t* p, std::size_t n, double rate);
    std::mutex rateMutex_;        // the plan and the decimator (server threads and the DSP thread)
    IqDecimator decimator_;
    double planned_;              // the device rate the decimator was set up for
    std::vector<std::uint8_t> out_;
    std::atomic<double> streamRate_;
    std::atomic<int> decimation_;
};

}  // namespace app

#endif
