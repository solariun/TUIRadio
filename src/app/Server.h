// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Server.h
//  Layer:  Application (the receiver shared on the network)
//
//  What this file does
//  -------------------
//  A receiver shared on the local network, and found there:
//
//    IqServer         the stick's IQ to clients over TCP, in the rtl_tcp
//                     protocol (port 1234 by default): TUIRadio's own client
//                     (Device > Network servers, --tcp) and any rtl_tcp program
//                     (SDR++, GQRX, SDR#, OpenWebRX ...) connect to it.  The
//                     clients' commands (frequency, rate, gain, ppm, bias tee,
//                     direct sampling) reach the receiver through ServerControl.
//    DiscoveryBeacon  says on the network every 2 s that a server is there: a
//                     UDP datagram to every IPv4 interface's broadcast address
//                     (and the loopback), port kDiscoveryPort (41235).
//    DiscoveryListener  hears those beacons: the servers on the network, each
//                     forgotten 7 s after its last beacon.
//
//      app::IqServer server;
//      app::ServerControl c;  c.setCenter = ...;  c.info = ...;
//      server.start(1234, 4, c, error);
//      server.feed(bytes, n);            // the stick's u8 IQ, from any thread
//      app::DiscoveryBeacon beacon;
//      beacon.start([&]() { return server.beaconInfo(); }, error);
//
//      app::DiscoveryListener l;  l.start(error);
//      std::vector<app::FoundServer> s = l.servers();   // host, port, name ...
//
//  The beacon (text, at most 1 KB):
//      TUIRADIO-IQ 1
//      id=8f3a61c2  name=shack-pi  port=1234  device=HackRF One
//      freq=145800000  rate=2400000  min=1000000  max=6000000000
//      clients=1  max_clients=4  version=0.6.0
//  (one key=value a line).  The listener takes the host from the datagram's
//  sender, never from its text; every value is checked and made printable.
//
//  Security
//  --------
//  rtl_tcp has no password: anyone who reaches the port receives the IQ and
//  can retune the receiver.  Serve on a network you trust (or bind it to an
//  address with --server-bind); at most max_clients at once (default 4); a
//  client that stops reading is dropped (its data never piles up).
// ============================================================================
#ifndef TUIRADIO_APP_SERVER_H
#define TUIRADIO_APP_SERVER_H

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace app {

const int kServerPort = 1234;       // rtl_tcp's
const int kDiscoveryPort = 41235;   // UDP, the beacons
const double kBeaconSeconds = 2;
const double kForgetSeconds = 7;

// What a server says about itself.
struct ServerInfo {
    ServerInfo() : port(kServerPort), centerHz(0), sampleRate(0), minHz(0), maxHz(0), minRate(0), maxRate(0), clients(0), maxClients(0) {}
    std::string id;      // random per run (two servers on one host stay apart)
    std::string name;    // the host's name, or --server-name
    int port;
    std::string device;  // "HackRF One", "RTL-SDR (R820T)" ...
    double centerHz, sampleRate, minHz, maxHz;
    double minRate, maxRate;  // the rates a client may ask for (D53; 0 = not told: an older server)
    int clients, maxClients;
    std::string version;
};
std::string beaconText(const ServerInfo& info);
// Reads a beacon: false if it is not one (or is malformed).  host is not in it.
bool parseBeacon(const char* data, std::size_t n, ServerInfo& out);

// The receiver behind the server.  Any member may be empty (that command is ignored).
// Called from the server's threads.
struct ServerControl {
    std::function<void(double)> setCenter;      // Hz
    std::function<void(double)> setSampleRate;  // S/s
    std::function<void(double)> setGain;        // dB, < 0 = automatic
    std::function<void(double)> setPpm;
    std::function<void(bool)> setBiasTee;
    std::function<void(int)> setDirectSampling;  // 0 off, 1 I, 2 Q
    std::function<void(bool)> setAgc;
    std::function<ServerInfo()> info;           // device, frequency, rate, range
    bool biasTeeOn = false;  // a client may turn the antenna power on (--server-bias-tee, D71); off always
};

// The status line's drop text for one round: "dropped 892 of 1250 (71.4 %),
// 2216 total"; a round with nothing offered: "dropped 0 of 0 (-), 2216 total".
std::string dropStatus(std::uint64_t dropped, std::uint64_t offered, std::uint64_t total);

class IqServer {
public:
    IqServer();
    ~IqServer();
    // Listens on port (bindAddress "" = every interface, IPv4 and IPv6).
    bool start(int port, int maxClients, const ServerControl& control, std::string& error,
               const std::string& bindAddress = std::string());
    void stop();
    bool running() const { return running_; }
    int port() const { return port_; }
    // The stick's bytes (unsigned 8-bit I, Q, I, Q ...), to every client.  Cheap when none.
    void feed(const std::uint8_t* data, std::size_t n);
    int clients() const;
    std::vector<std::string> clientAddresses() const;
    std::uint64_t bytesSent() const { return sent_; }
    // Blocks fed, counted once per client they were for, and of those the
    // ones dropped (a client reading too slowly), since start.
    std::uint64_t blocksOffered() const { return offered_; }
    std::uint64_t blocksDropped() const { return dropped_; }
    // The info for the beacon (control.info() with the port and clients filled in).
    ServerInfo beaconInfo() const;

private:
    struct Client;
    void acceptLoop();
    void reap();
    ServerControl control_;
    int fd_, port_, maxClients_;
    std::atomic<bool> running_;
    std::thread thread_;
    mutable std::mutex mutex_;
    std::vector<std::shared_ptr<Client> > clients_;
    std::atomic<std::uint64_t> sent_;
    std::atomic<std::uint64_t> offered_, dropped_;
    std::atomic<int> count_;
    std::string id_;
    IqServer(const IqServer&);
    IqServer& operator=(const IqServer&);
};

class DiscoveryBeacon {
public:
    DiscoveryBeacon();
    ~DiscoveryBeacon();
    // Every kBeaconSeconds: info() sent to the network.  discoveryPort: for tests.
    bool start(std::function<ServerInfo()> info, std::string& error, int discoveryPort = kDiscoveryPort);
    void stop();
    bool running() const { return running_; }
    unsigned sent() const { return sent_; }

private:
    void loop();
    std::function<ServerInfo()> info_;
    int fd_, port_;
    std::atomic<bool> running_;
    std::atomic<unsigned> sent_;
    std::thread thread_;
    std::mutex wait_;
};

// A server heard on the network.
struct FoundServer {
    std::string host;  // the beacon's sender (IPv4 dotted)
    ServerInfo info;
    double lastSeen;   // steady seconds
    std::string address() const;  // "host:port"
};

class DiscoveryListener {
public:
    DiscoveryListener();
    ~DiscoveryListener();
    bool start(std::string& error, int discoveryPort = kDiscoveryPort);
    void stop();
    bool running() const { return running_; }
    // The servers heard in the last kForgetSeconds, by name.
    std::vector<FoundServer> servers() const;

private:
    void loop();
    int fd_;
    std::atomic<bool> running_;
    std::thread thread_;
    mutable std::mutex mutex_;
    std::vector<FoundServer> found_;
};

// Steady clock, seconds (for lastSeen).
double serverClock();

}  // namespace app

#endif
