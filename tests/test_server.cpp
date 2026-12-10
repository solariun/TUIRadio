// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_server.cpp
//  Layer:  Tests (Application: the network server)
//
//  What this file does
//  -------------------
//  The network server (Server.h, ServerRadio.h) on this computer's loopback:
//    - the beacon's text round trip; garbage, oversize and hostile beacons
//      refused or made printable;
//    - an IqServer and TUIRadio's own rtl_tcp client (makeTcpSource): the
//      header, the bytes fed arriving in order, the client's frequency, rate
//      and gain reaching the control; the client limit; a client that leaves;
//    - a beacon heard by a DiscoveryListener (on a test port): host, port,
//      name, device; forgotten when it stops;
//    - a Radio on the demo band shared (SharedRadio): a client receives it.
// ============================================================================
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include "app/Radio.h"
#include "app/Server.h"
#include "app/ServerRadio.h"
#include "app/Source.h"
#include "audio/AudioOutput.h"

namespace {

int g_checks = 0, g_failures = 0;
void check(bool ok, const std::string& what, const std::string& detail = std::string()) {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", what.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}
void sleepMs(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

}  // namespace

int main() {
    using namespace app;
    // ---- the beacon's text
    {
        ServerInfo i;
        i.id = "1234abcd";
        i.name = "shack-pi";
        i.port = 1240;
        i.device = "HackRF One";
        i.centerHz = 145.8e6;
        i.sampleRate = 2.4e6;
        i.minHz = 1e6;
        i.maxHz = 6e9;
        i.clients = 1;
        i.maxClients = 4;
        i.version = "0.6.0";
        const std::string t = beaconText(i);
        ServerInfo r;
        check(parseBeacon(t.data(), t.size(), r) && r.id == i.id && r.name == i.name && r.port == 1240 && r.device == i.device &&
                  r.centerHz == 145.8e6 && r.sampleRate == 2.4e6 && r.maxHz == 6e9 && r.clients == 1 && r.maxClients == 4,
              "beacon: every field back", t);
        check(!parseBeacon("hello", 5, r) && !parseBeacon(t.data(), 0, r), "beacon: not one refused");
        const std::string noPort = "TUIRADIO-IQ 1\nname=x\n";
        check(!parseBeacon(noPort.data(), noPort.size(), r), "beacon: without a port refused");
        const std::string bad = "TUIRADIO-IQ 1\nport=99999\n";
        check(!parseBeacon(bad.data(), bad.size(), r), "beacon: a port out of range refused");
        const std::string hostile = std::string("TUIRADIO-IQ 1\nport=1234\nname=\x1b[2J\x1b]0;evil\x07") + std::string(200, 'A') +
                                    "\nfreq=nan\nrate=-5\nmax=1e400\n";
        check(parseBeacon(hostile.data(), hostile.size(), r) && r.name.find('\x1b') == std::string::npos && r.name.size() <= 64 &&
                  r.centerHz == 0 && r.sampleRate == 0 && r.maxHz == 0,
              "beacon: escapes dropped, a long name cut, bad numbers ignored");
        std::string big(2000, 'x');
        big.replace(0, 14, "TUIRADIO-IQ 1\n");
        check(!parseBeacon(big.data(), big.size(), r), "beacon: over 1 KB refused");
        unsigned seed = 7;
        bool fine = true;
        for (int k = 0; k < 20000; ++k) {  // random bytes after a good first line
            std::string f = "TUIRADIO-IQ 1\n";
            const int n = static_cast<int>((seed = seed * 1103515245u + 12345u) >> 16) % 300;
            for (int j = 0; j < n; ++j) f += static_cast<char>((seed = seed * 1103515245u + 12345u) >> 16);
            ServerInfo x;
            if (parseBeacon(f.data(), f.size(), x))
                for (size_t j = 0; j < x.name.size(); ++j)
                    if (static_cast<unsigned char>(x.name[j]) < 0x20 || x.name[j] == 0x7f) fine = false;
        }
        check(fine, "beacon: 20000 random beacons, names always printable");
    }

    // ---- IqServer + TUIRadio's rtl_tcp client
    {
        std::atomic<double> center(0), rate(0), gain(-2);
        ServerControl c;
        c.setCenter = [&center](double v) { center = v; };
        c.setSampleRate = [&rate](double v) { rate = v; };
        c.setGain = [&gain](double v) { gain = v; };
        c.info = []() {
            ServerInfo i;
            i.device = "test receiver";
            return i;
        };
        IqServer server;
        std::string error;
        const int port = 41391;
        check(server.start(port, 1, c, error), "server: listening", error);
        std::unique_ptr<Source> client = makeTcpSource("127.0.0.1:" + std::to_string(port), 6e9, 2.4e6, 433.92e6);
        check(client->start(error), "client: connected, the header read (RTL0)", error);
        sleepMs(300);
        check(server.clients() == 1, "server: one client");
        check(std::fabs(center - 433.92e6) < 1 && std::fabs(rate - 2.4e6) < 1, "the client's frequency and rate reach the receiver",
              std::to_string(center.load()) + " " + std::to_string(rate.load()));
        check(client->maxFrequency() == 6e9, "client: the range from the beacon (6 GHz)");
        {
            const std::string id = client->deviceId();
            const std::vector<DeviceChoice> devs = availableDevices(id, client->name());
            check(id == "tcp:127.0.0.1:" + std::to_string(port) && !devs.empty() && devs.back().kind == DeviceChoice::Network &&
                      devs.back().id == id && devs.back().label.find("Network: 127.0.0.1:") == 0,
                  "client: the Device list shows the network receiver (not the demo band)", id + " / " + (devs.empty() ? "" : devs.back().label));
        }
        // The sample rate chosen on the client reaches the server's receiver.
        client->setSampleRate(10e6);
        sleepMs(200);
        check(std::fabs(rate - 10e6) < 1 && client->sampleRate() == 10e6, "a rate chosen on the client (10 MS/s) reaches the receiver", std::to_string(rate.load()));
        client->setSampleRate(2.4e6);
        sleepMs(200);
        check(std::fabs(rate - 2.4e6) < 1, "and back to 2.4 MS/s", std::to_string(rate.load()));
        client->setGain(20.7);
        sleepMs(200);
        check(std::fabs(gain - 20.7) < 0.05, "gain in tenths of a dB reaches the receiver");
        client->setGain(app::kAutoGain);
        sleepMs(200);
        check(app::isAutoGain(gain), "automatic gain");
        // the IQ: a counting pattern, in order
        std::vector<std::uint8_t> block(16384);
        for (int b = 0; b < 40; ++b) {
            for (size_t k = 0; k < block.size(); ++k) block[k] = static_cast<std::uint8_t>((b * 16384 + k) & 0xff);
            server.feed(&block[0], block.size());
            sleepMs(2);
        }
        std::vector<std::uint8_t> got, part;
        for (int k = 0; k < 100 && got.size() < 40 * 16384; ++k) {
            while (got.size() < 40 * 16384 && client->queue().pop(part, 20)) got.insert(got.end(), part.begin(), part.end());
        }
        bool order = got.size() >= 16384;
        size_t first = 0;
        for (size_t k = 1; order && k < got.size(); ++k)
            if (got[k] != static_cast<std::uint8_t>(got[k - 1] + 1)) order = false;
        (void)first;
        check(order && got.size() == 40 * 16384, "the IQ arrives whole and in order", std::to_string(got.size()) + " bytes");
        // the limit: a second client is turned away
        std::unique_ptr<Source> second = makeTcpSource("127.0.0.1:" + std::to_string(port));
        std::string e2;
        const bool in = second->start(e2);
        sleepMs(300);
        check(!in && server.clients() == 1, "the client limit: a second client refused", e2);
        client->stop();
        sleepMs(500);
        check(server.clients() == 0, "a client that leaves is gone");
        server.stop();
        check(!server.running(), "server stopped");
    }

    // ---- Settings > Sample rate on a network receiver: the server's receiver's list
    {
        const std::string id = "tcp:192.168.1.10:1234";
        std::unique_ptr<Source> hack = makeTcpSource("192.168.1.10:1234", 6e9);
        std::unique_ptr<Source> msi = makeTcpSource("192.168.1.10:1234", 2e9);
        std::unique_ptr<Source> rtl = makeTcpSource("192.168.1.10:1234");
        const std::vector<double> h = sampleRateChoices(id, 2.048e6, hack->sampleRateRanges());
        const std::vector<double> m = sampleRateChoices(id, 2.048e6, msi->sampleRateRanges());
        const std::vector<double> r = sampleRateChoices(id, 2.048e6, rtl->sampleRateRanges());
        check(h.size() == 9 && h.front() == 2e6 && h.back() == 20e6, "network HackRF server: 2 ... 20 MS/s offered", std::to_string(h.size()) + " rates");
        check(m.size() == 10 && m.front() == 1.536e6 && m.back() == 10e6, "network MSi server: 1.536 ... 10 MS/s offered", std::to_string(m.size()) + " rates");
        check(r.size() == 12 && r.front() == 250000 && r.back() == 3.2e6, "plain rtl_tcp server: the RTL list", std::to_string(r.size()) + " rates");
        const std::vector<double> odd = sampleRateChoices(id, 9142857, hack->sampleRateRanges());
        check(odd.size() == 10 && std::find(odd.begin(), odd.end(), 9142857.0) != odd.end(), "a rate the list lacks (DVB-T2's) is added");
        check(sampleRateChoices("hackrf:0", 2e6, rtl->sampleRateRanges()).size() == 9, "a local receiver keeps its own list");
    }

    // ---- the status line's drop text, and the counters behind it
    {
        check(dropStatus(0, 0, 0) == "dropped 0 of 0 (-), 0 total", "drop text: a round with nothing to send has no percentage", dropStatus(0, 0, 0));
        check(dropStatus(0, 410, 3588) == "dropped 0 of 410 (0.0 %), 3588 total", "drop text: nothing dropped", dropStatus(0, 410, 3588));
        check(dropStatus(892, 1250, 2216) == "dropped 892 of 1250 (71.4 %), 2216 total", "drop text: 892 of 1250 is 71.4 %", dropStatus(892, 1250, 2216));
        check(dropStatus(1250, 1250, 5000000000ULL) == "dropped 1250 of 1250 (100.0 %), 5000000000 total", "drop text: all dropped, a total past 32 bits",
              dropStatus(1250, 1250, 5000000000ULL));

        // A client that connects and never reads: the kernel's buffers fill,
        // then the queue, then every block fed is dropped.
        ServerControl c;
        c.info = []() { return ServerInfo(); };
        IqServer server;
        std::string error;
        const int port = 41393;
        check(server.start(port, 1, c, error), "drops: server listening", error);
        const int fd = socket(AF_INET, SOCK_STREAM, 0);
        int small = 4096;
        setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &small, sizeof(small));
        sockaddr_in a;
        std::memset(&a, 0, sizeof(a));
        a.sin_family = AF_INET;
        a.sin_port = htons(static_cast<std::uint16_t>(port));
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        const bool connected = connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) == 0;
        for (int k = 0; k < 50 && server.clients() == 0; ++k) sleepMs(10);
        check(connected && server.clients() == 1, "drops: a client that never reads");
        const std::uint64_t offered0 = server.blocksOffered(), dropped0 = server.blocksDropped();
        const int kBlocks = 600;
        std::vector<std::uint8_t> block(32768, 0x80);
        for (int b = 0; b < kBlocks; ++b) {
            server.feed(&block[0], block.size());
            if (b % 50 == 0) sleepMs(5);  // (the writer fills the kernel's buffers)
        }
        const std::uint64_t offered = server.blocksOffered() - offered0, dropped = server.blocksDropped() - dropped0;
        check(offered == static_cast<std::uint64_t>(kBlocks) && dropped >= 300 && dropped <= offered,
              "drops: 600 blocks offered to the one client, most of them dropped", std::to_string(offered) + " offered, " + std::to_string(dropped) + " dropped");
        char pct[32];
        std::snprintf(pct, sizeof pct, "(%.1f %%)", 100.0 * static_cast<double>(dropped) / static_cast<double>(offered));
        const std::string text = dropStatus(dropped, offered, server.blocksDropped());
        check(text.find(pct) != std::string::npos && text.find("of 600 ") != std::string::npos, "drops: the round's text from the counters", text);
        ::close(fd);
        server.stop();
    }

    // ---- discovery on a test port
    {
        const int dport = 41399;
        DiscoveryListener listener;
        std::string error;
        check(listener.start(error, dport), "discovery: listening", error);
        DiscoveryBeacon beacon;
        ServerInfo info;
        info.id = "feedf00d";
        info.name = "test-server";
        info.port = 1250;
        info.device = "RTL-SDR";
        info.centerHz = 100e6;
        check(beacon.start([info]() { return info; }, error, dport), "beacon: sending", error);
        std::vector<FoundServer> s;
        for (int k = 0; k < 40 && s.empty(); ++k) {
            sleepMs(100);
            s = listener.servers();
        }
        check(s.size() == 1 && s[0].info.name == "test-server" && s[0].info.port == 1250 && s[0].info.device == "RTL-SDR" && !s[0].host.empty(),
              "discovery: the server found (name, port, device, host)", s.empty() ? std::string() : s[0].address());
        sleepMs(2300);
        check(beacon.sent() >= 2 && listener.servers().size() == 1, "beacon: again 2 s later, still one row");
        beacon.stop();
        sleepMs(static_cast<int>(kForgetSeconds * 1000) + 600);
        check(listener.servers().empty(), "discovery: forgotten 7 s after the last beacon");
        listener.stop();
    }

    // ---- a Radio on the demo band, shared
    {
        Radio radio(makeDemoSource(2048000, 100.3e6), audio::AudioOutput::createNull());
        RadioSettings rs;
        rs.frequency = 100.3e6;
        std::string error;
        check(radio.start(rs, error), "radio: the demo band", error);
        SharedRadio share(radio);
        const int port = 41393;
        check(share.start(port, 2, "demo-share", "127.0.0.1", error), "shared on 127.0.0.1", error);
        std::unique_ptr<Source> client = makeTcpSource("127.0.0.1:" + std::to_string(port), 0, 2048000, 100.3e6);
        check(client->start(error), "a client connects to the shared radio", error);
        std::vector<std::uint8_t> part;
        size_t bytes = 0;
        for (int k = 0; k < 100 && bytes < 2048000; ++k)
            while (bytes < 2048000 && client->queue().pop(part, 20)) bytes += part.size();
        check(bytes >= 2048000, "it receives the demo band's IQ", std::to_string(bytes) + " bytes");
        Snapshot sn;
        radio.snapshot(sn);
        check(std::fabs(sn.centerHz - 100.3e6) < 1, "the client's frequency is the stick's centre", std::to_string(sn.centerHz));
        client->stop();
        share.stop();
        radio.stop();
    }

    std::printf("%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
