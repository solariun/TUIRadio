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
//      share.start(1234, 4, "shack-pi", "", error);   // port, clients, name, bind
//      share.clients();  share.stop();
//
//  The clients' commands drive the Radio (a client's frequency becomes the
//  stick's centre); the Radio's IQ goes to them as it arrives.  Used by the
//  interface (Device > Share this receiver) and by --server (no interface).
// ============================================================================
#ifndef TUIRADIO_APP_SERVERRADIO_H
#define TUIRADIO_APP_SERVERRADIO_H

#include <string>

#include "Radio.h"
#include "Server.h"

namespace app {

class SharedRadio {
public:
    explicit SharedRadio(Radio& radio) : radio_(radio) {}
    ~SharedRadio() { stop(); }
    bool start(int port, int maxClients, const std::string& name, const std::string& bindAddress, std::string& error);
    void stop();
    bool running() const { return server_.running(); }
    int port() const { return server_.port(); }
    int clients() const { return server_.clients(); }
    std::vector<std::string> clientAddresses() const { return server_.clientAddresses(); }
    std::uint64_t bytesSent() const { return server_.bytesSent(); }
    std::uint64_t blocksOffered() const { return server_.blocksOffered(); }
    std::uint64_t blocksDropped() const { return server_.blocksDropped(); }
    std::string id() const { return server_.beaconInfo().id; }  // (its own beacon, to tell it apart)

private:
    Radio& radio_;
    IqServer server_;
    DiscoveryBeacon beacon_;
    std::string name_;
};

}  // namespace app

#endif
