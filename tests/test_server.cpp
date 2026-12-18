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

#include "app/Options.h"
#include "app/Radio.h"
#include "app/Server.h"
#include "app/ServerRadio.h"
#include "app/Source.h"
#include "app/IqDecimator.h"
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
        i.minRate = 500000;
        i.maxRate = 20e6;
        i.clients = 1;
        i.maxClients = 4;
        i.version = "0.6.0";
        const std::string t = beaconText(i);
        ServerInfo r;
        check(parseBeacon(t.data(), t.size(), r) && r.id == i.id && r.name == i.name && r.port == 1240 && r.device == i.device &&
                  r.centerHz == 145.8e6 && r.sampleRate == 2.4e6 && r.maxHz == 6e9 && r.minRate == 500000 && r.maxRate == 20e6 && r.clients == 1 && r.maxClients == 4,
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
        const int kBiasUntouched = -1;
        std::atomic<int> biasTee(kBiasUntouched);
        ServerControl c;
        c.setBiasTee = [&biasTee](bool on) { biasTee = on ? 1 : 0; };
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
        // D71: a client cannot put DC on the server's antenna; off is honoured
        client->setBiasTee(true);
        sleepMs(200);
        const int refused = biasTee;
        client->setBiasTee(false);
        sleepMs(200);
        check(refused == kBiasUntouched && biasTee == 0, "bias-tee: a client's on ignored by default, its off honoured (D71)",
              std::to_string(refused) + " then " + std::to_string(biasTee.load()));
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
        // --server-bias-tee: the owner allows it
        c.biasTeeOn = true;
        biasTee = kBiasUntouched;
        check(server.start(port, 1, c, error), "server: listening again, bias-tee allowed", error);
        std::unique_ptr<Source> allowed = makeTcpSource("127.0.0.1:" + std::to_string(port), 6e9, 2.4e6, 433.92e6);
        check(allowed->start(error), "client: connected", error);
        sleepMs(300);
        allowed->setBiasTee(true);
        sleepMs(200);
        const int on = biasTee;
        allowed->setBiasTee(false);
        sleepMs(200);
        check(on == 1 && biasTee == 0, "bias-tee: with --server-bias-tee a client's on and off both reach the receiver",
              std::to_string(on) + " then " + std::to_string(biasTee.load()));
        allowed->stop();
        server.stop();
        check(!server.running(), "server stopped");
    }

    // ---- Settings > Sample rate on a network receiver (D53, §6j)
    {
        const std::string id = "tcp:192.168.1.10:1234";
        // A server that tells its range: 0.5 MS/s up to its device's top.
        std::unique_ptr<Source> hack = makeTcpSource("192.168.1.10:1234", 6e9, 0, 0, 500000, 20e6);
        std::unique_ptr<Source> rtl = makeTcpSource("192.168.1.10:1234", 1.766e9, 0, 0, 500000, 3.2e6);
        const std::vector<double> h = sampleRateChoices(id, 2.048e6, hack->sampleRateRanges());
        const std::vector<double> r = sampleRateChoices(id, 2.048e6, rtl->sampleRateRanges());
        check(h.size() == 18 && h.front() == 500000 && h.back() == 20e6, "network HackRF server: 0.5 ... 20 MS/s offered", std::to_string(h.size()) + " rates");
        check(r.size() == 10 && r.front() == 500000 && r.back() == 3.2e6, "network RTL-SDR server: 0.5 ... 3.2 MS/s offered", std::to_string(r.size()) + " rates");
        const std::vector<double> odd = sampleRateChoices(id, 9142857, hack->sampleRateRanges());
        check(odd.size() == 19 && std::find(odd.begin(), odd.end(), 9142857.0) != odd.end(), "a rate the list lacks (DVB-T2's) is added");
        // An older server (no range in its beacon): its device guessed by its top frequency, as before.
        std::unique_ptr<Source> oldHack = makeTcpSource("192.168.1.10:1234", 6e9);
        std::unique_ptr<Source> plain = makeTcpSource("192.168.1.10:1234");
        check(sampleRateChoices(id, 2e6, oldHack->sampleRateRanges()).size() == 9, "an older HackRF server: the HackRF list");
        check(sampleRateChoices(id, 2.048e6, plain->sampleRateRanges()).size() == 12, "a plain rtl_tcp server: the RTL list");
        check(sampleRateChoices("hackrf:0", 2e6, plain->sampleRateRanges()).size() == 9, "a local receiver keeps its own list");
    }

    // ---- the server's plan: the device's rate and the decimation (D53)
    {
        std::vector<Source::RateRange> hackrf(1), rtl(2);
        hackrf[0].low = 2e6, hackrf[0].high = 20e6;
        rtl[0].low = 225001, rtl[0].high = 300000, rtl[1].low = 900001, rtl[1].high = 3.2e6;
        ServerRatePlan p = planServerRate(500000, hackrf);
        check(p.deviceRate == 2e6 && p.decimation == 4, "plan: HackRF 0.5 MS/s = 2 MS/s / 4", std::to_string(p.deviceRate) + " / " + std::to_string(p.decimation));
        p = planServerRate(1.024e6, hackrf);
        check(p.deviceRate == 2.048e6 && p.decimation == 2, "plan: HackRF 1.024 MS/s = 2.048 / 2");
        p = planServerRate(10e6, hackrf);
        check(p.deviceRate == 10e6 && p.decimation == 1, "plan: HackRF 10 MS/s as it is");
        p = planServerRate(25e6, hackrf);
        check(p.decimation == 0, "plan: above the device's top refused");
        p = planServerRate(500000, rtl);
        check(p.deviceRate == 1e6 && p.decimation == 2, "plan: RTL-SDR 0.5 MS/s (in its gap) = 1 MS/s / 2");
        p = planServerRate(250000, rtl);
        check(p.deviceRate == 250000 && p.decimation == 1, "plan: RTL-SDR 0.25 MS/s as it is");
    }

    // ---- the server's decimator: the band kept, what would fold in removed
    {
        const double in = 2e6;
        const int n = 4;
        IqDecimator d;
        d.setup(n, in);
        // A tone 50 kHz above the centre (inside 0.5 MS/s) and one at 600 kHz
        // (outside: kept one in 4, it would fold onto 100 kHz).
        const auto power = [&](double hz) {
            std::vector<std::uint8_t> iq(2 * 65536);
            for (std::size_t k = 0; k < iq.size() / 2; ++k) {
                const double ph = 2 * 3.14159265358979 * hz * static_cast<double>(k) / in;
                iq[2 * k] = static_cast<std::uint8_t>(std::lround(127.5 + 100 * std::cos(ph)));
                iq[2 * k + 1] = static_cast<std::uint8_t>(std::lround(127.5 + 100 * std::sin(ph)));
            }
            d.reset();
            std::vector<std::uint8_t> out;
            d.process(&iq[0], iq.size(), out);
            double e = 0;
            const std::size_t skip = 200;  // (the filter filling)
            for (std::size_t k = 2 * skip; k + 1 < out.size(); k += 2) {
                const double a = out[k] - 127.5, b = out[k + 1] - 127.5;
                e += a * a + b * b;
            }
            return std::make_pair(out.size(), e / static_cast<double>(out.size() / 2 - skip));
        };
        const std::pair<std::size_t, double> inBand = power(50e3), outBand = power(600e3);
        check(inBand.first == 2 * 65536 / n, "decimator: a quarter of the samples out", std::to_string(inBand.first));
        check(std::fabs(10 * std::log10(inBand.second / 10000.0)) < 0.5, "decimator: a tone inside the band keeps its level", std::to_string(10 * std::log10(inBand.second / 10000.0)) + " dB");
        check(10 * std::log10(outBand.second / inBand.second) < -40, "decimator: a tone outside it is down more than 40 dB",
              std::to_string(10 * std::log10(outBand.second / inBand.second)) + " dB");
        IqDecimator pass;
        pass.setup(1, in);
        std::vector<std::uint8_t> raw(1000, 77), out;
        pass.process(&raw[0], raw.size(), out);
        check(out == raw, "decimator: N = 1 passes the bytes as they are");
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
        check(share.start(port, 2, "demo-share", "127.0.0.1", false, error), "shared on 127.0.0.1", error);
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

    // ---- D56 (§6m): the converter offset is signed: > 0 an HF upconverter, < 0 an LNB
    {
        std::unique_ptr<Source> src = makeDemoSource(2.048e6, 100e6, false);
        Source* stick = src.get();
        Radio radio(std::move(src), audio::AudioOutput::createNull());
        RadioSettings rs;
        rs.frequency = 100e6;
        std::string e;
        const bool started = radio.start(rs, e);
        const double top = radio.maxFrequency();
        radio.setCenterOnDial(true);
        radio.setUpconverter(-9750e6);
        check(started && std::fabs(radio.maxFrequency() - (top + 9750e6)) < 1, "D56: an LNB raises the dial's top by its oscillator",
              std::to_string(top) + " -> " + std::to_string(radio.maxFrequency()));
        radio.tune(10491.5e6);
        check(std::fabs(radio.settings().frequency - 10491.5e6) < 1 && std::fabs(stick->centerFrequency() - 741.5e6) < 1,
              "D56: QO-100's 10491.5 MHz on the dial tunes the receiver to 741.5 MHz", std::to_string(stick->centerFrequency()));
        radio.tune(145e6);
        check(std::fabs(stick->centerFrequency() - 145e6) < 1, "D56: below the LNB's oscillator the receiver is tuned directly",
              std::to_string(stick->centerFrequency()));
        radio.setUpconverter(125e6);
        radio.tune(7.1e6);
        check(std::fabs(stick->centerFrequency() - 132.1e6) < 1 && std::fabs(radio.maxFrequency() - top) < 1,
              "D56: an upconverter as before: 7.1 MHz at 132.1 MHz, the top unchanged", std::to_string(stick->centerFrequency()));
        radio.tune(145e6);
        check(std::fabs(stick->centerFrequency() - 145e6) < 1, "D56: an upconverter leaves 65 MHz and up alone");
        radio.setUpconverter(-1e12);
        radio.tune(100e6);
        check(std::fabs(radio.maxFrequency() - top) < 1 && std::fabs(stick->centerFrequency() - 100e6) < 1,
              "D56: an offset out of range is none");
        radio.setUpconverter(std::nan(""));
        check(std::fabs(radio.maxFrequency() - top) < 1, "D56: a NaN offset is none");
        // The receiver's rate changed with an LNB: still tuned through it.
        radio.setUpconverter(-9750e6);
        radio.tune(10491.5e6);
        radio.setSampleRate(2.4e6);
        check(std::fabs(stick->centerFrequency() - 741.5e6) < 1 && std::fabs(radio.settings().frequency - 10491.5e6) < 1,
              "D56: a new sample rate with an LNB tunes through it", std::to_string(stick->centerFrequency()));
        Options o;
        const char* argv1[] = {"tuiradio", "--lnb", "9750M"};
        const std::string err1 = app::parse(3, const_cast<char**>(argv1), o);
        check(err1.empty() && std::fabs(o.upconverter + 9750e6) < 1, "D56: --lnb 9750M is an offset of -9750 MHz", err1);
        Options o2;
        const char* argv2[] = {"tuiradio", "--lnb", "-5M"};
        check(!app::parse(3, const_cast<char**>(argv2), o2).empty(), "D56: --lnb refuses a negative oscillator");
    }
    // D56: the converter set before start() (as main does with the saved
    // one): a saved QO-100 dial is kept, the receiver below the LNB.
    {
        std::unique_ptr<Source> src = makeDemoSource(2.048e6, 100e6, false);
        Source* stick = src.get();
        Radio radio(std::move(src), audio::AudioOutput::createNull());
        radio.setUpconverter(-9750e6);
        RadioSettings rs;
        rs.frequency = 10491.5e6;
        std::string e;
        const bool started = radio.start(rs, e);
        check(started && std::fabs(radio.settings().frequency - 10491.5e6) < 1 &&
                  std::fabs(stick->centerFrequency() - (741.5e6 - 2.048e6 / 4)) < 1,
              "D56: an LNB set before start keeps the saved dial; the receiver tuned through it",
              std::to_string(radio.settings().frequency) + " / " + std::to_string(stick->centerFrequency()));
    }
    // D56: a recording keeps its own centre when the converter changes.
    {
        char tmpl[] = "/tmp/tuiradio-d56-XXXXXX";
        const int fd = ::mkstemp(tmpl);
        const std::vector<unsigned char> zeros(2 * 48000, 127);
        const bool written = fd >= 0 && ::write(fd, &zeros[0], zeros.size()) == static_cast<ssize_t>(zeros.size());
        if (fd >= 0) ::close(fd);
        Radio radio(makeFileSource(tmpl, 48000, 100e6), audio::AudioOutput::createNull());
        RadioSettings rs;
        rs.frequency = 100e6;
        std::string e;
        const bool started = written && radio.start(rs, e);
        radio.setUpconverter(125e6);
        radio.setUpconverter(-9750e6);
        check(started && std::fabs(radio.settings().frequency - 100e6) < 48000,
              "D56: a recording's dial stays in its span when the converter changes", std::to_string(radio.settings().frequency));
        radio.stop();
        ::unlink(tmpl);
    }
    std::printf("%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
