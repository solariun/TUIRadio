// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/IcomSim.h
//  Layer:  Tests
//
//  What this file does
//  -------------------
//  A simulated ICOM radio on the loopback interface, speaking the network
//  remote protocol (docs/ICOM.md) from the radio's side: the control stream
//  (are you there / ready, login with a user and password, token,
//  capabilities, connection info, the stream request and its status), the
//  CI-V stream (open, frames both ways: read and set the frequency and the
//  mode, the S-meter, the ID) and the audio stream (a 1 kHz tone, 16-bit PCM,
//  little-endian, 20 ms per packet).  It records what the client did, for
//  the checks in tests/test_icom.cpp.
// ============================================================================
#ifndef TUIRADIO_TESTS_ICOMSIM_H
#define TUIRADIO_TESTS_ICOMSIM_H

#include "../src/icom/Civ.h"
#include "../src/icom/IcomLan.h"

#include <arpa/inet.h>
#include <atomic>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <mutex>
#include <netinet/in.h>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
#include <vector>

class IcomSim {
public:
    IcomSim()
        : user("ham"), password("secret"), name("IC-705"), address(0xA4), atu(true), quiet(false), freqHz(14074000), mode(icom::ModeUsb), meter(120),
          loggedIn(false), loginFailed(false), streamRequests(0), civOpened(false), civClosed(false), tokenReturned(false),
          disconnects(0), civFramesIn(0), tunes(0), rate(48000), hasScope(true), scopeHalfSpan(0), scopeOut(false), scopeRef(-9.5), deafMs(0), swrReading(48), running_(false) {
        for (int i = 0; i < 3; ++i) {
            fd_[i] = -1;
            seq_[i] = 1;
            peerOk_[i] = false;
            here_[i] = false;
            client_[i] = 0;
            port_[i] = 0;
        }
    }
    ~IcomSim() { stop(); }

    // The radio's settings (set before start()).
    std::string user, password, name;
    unsigned char address;
    bool atu;    // has an antenna tuner (default true): 1C 01 02 tunes for 0.8 s
    bool quiet;  // CI-V transceive off (an IC-7300MK2 as it comes): says nothing until asked
    // Its state (the test reads these).
    std::atomic<double> freqHz;
    std::atomic<int> mode, meter;
    std::atomic<bool> loggedIn, loginFailed;
    std::atomic<int> streamRequests;
    std::atomic<bool> civOpened, civClosed, tokenReturned;
    std::atomic<int> disconnects, civFramesIn, tunes;
    std::atomic<int> rate;
    // The band scope (27): its half span as set (27 15 00), its data sent
    // (27 11 01): a sweep every 100 ms, 475 levels, one piece (as the network
    // sends it), a peak 100 kHz above the dial.
    bool hasScope;  // (false: 27 answered NG, a radio without a scope)
    std::atomic<int> scopeHalfSpan;
    std::atomic<bool> scopeOut;
    // Its REF level (27 19 00, dB): levels are about 2 per dB, everything
    // under it drawn as 0, as the IC-7300MK2 does; the noise floor shows from
    // about -5 dB up (at the radio's -9.5 the sweep is nearly all 0).
    std::atomic<double> scopeRef;
    // A radio just connected that ignores scope commands for this long after
    // the CI-V stream opens (as the IC-7300MK2 did once), still sweeping.
    int deafMs;
    // The SWR meter (15 12) while the ATU tunes, 0000-0255 (48 = SWR 1.5); 0 otherwise.
    std::atomic<int> swrReading;

    int controlPort() const { return port_[0]; }

    bool start() {
        for (int i = 0; i < 3; ++i) {
            fd_[i] = socket(AF_INET, SOCK_DGRAM, 0);
            sockaddr_in a;
            std::memset(&a, 0, sizeof a);
            a.sin_family = AF_INET;
            a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            socklen_t sl = sizeof a;
            if (fd_[i] < 0 || bind(fd_[i], reinterpret_cast<sockaddr*>(&a), sizeof a) != 0 ||
                getsockname(fd_[i], reinterpret_cast<sockaddr*>(&a), &sl) != 0)
                return false;
            port_[i] = ntohs(a.sin_port);
            id_[i] = 0x7f000000u | port_[i];
        }
        running_ = true;
        thread_ = std::thread(&IcomSim::loop, this);
        return true;
    }
    void stop() {
        running_ = false;
        if (thread_.joinable()) thread_.join();
        for (int i = 0; i < 3; ++i) {
            if (fd_[i] >= 0) ::close(fd_[i]);
            fd_[i] = -1;
        }
    }
    // A CI-V frame sent unasked (the radio's dial turned: "transceive").
    void turnDial(double hz) {
        freqHz = hz;
        std::lock_guard<std::mutex> lock(m_);
        pending_.push_back(icom::civFrame(0x00, address, icom::CmdFreqTransceive, icom::freqToBcd(hz)));
    }

private:
    static void p16(std::vector<unsigned char>& b, std::size_t at, unsigned v) {
        b[at] = static_cast<unsigned char>(v);
        b[at + 1] = static_cast<unsigned char>(v >> 8);
    }
    static void p32(std::vector<unsigned char>& b, std::size_t at, std::uint32_t v) {
        for (int i = 0; i < 4; ++i) b[at + i] = static_cast<unsigned char>(v >> (8 * i));
    }
    static void p16be(std::vector<unsigned char>& b, std::size_t at, unsigned v) {
        b[at] = static_cast<unsigned char>(v >> 8);
        b[at + 1] = static_cast<unsigned char>(v);
    }
    static unsigned g16(const unsigned char* p) { return p[0] | p[1] << 8; }
    static std::uint32_t g32(const unsigned char* p) {
        return static_cast<std::uint32_t>(p[0]) | static_cast<std::uint32_t>(p[1]) << 8 | static_cast<std::uint32_t>(p[2]) << 16 |
               static_cast<std::uint32_t>(p[3]) << 24;
    }
    static std::uint32_t g32be(const unsigned char* p) {
        return static_cast<std::uint32_t>(p[0]) << 24 | static_cast<std::uint32_t>(p[1]) << 16 | static_cast<std::uint32_t>(p[2]) << 8 |
               static_cast<std::uint32_t>(p[3]);
    }

    std::vector<unsigned char> header(int s, std::size_t len, unsigned type, unsigned seq) {
        std::vector<unsigned char> d(len, 0);
        p32(d, 0, static_cast<std::uint32_t>(len));
        p16(d, 4, type);
        p16(d, 6, seq);
        p32(d, 8, id_[s]);
        p32(d, 12, client_[s]);
        return d;
    }
    void send(int s, const std::vector<unsigned char>& d) {
        if (peerOk_[s]) sendto(fd_[s], &d[0], d.size(), 0, reinterpret_cast<sockaddr*>(&peer_[s]), sizeof peer_[s]);
    }
    void sendData(int s, std::vector<unsigned char> d) {
        p16(d, 6, seq_[s]++);
        send(s, d);
    }
    void civOut(const std::vector<unsigned char>& frame) {
        std::vector<unsigned char> d = header(1, 0x15 + frame.size(), 0x00, 0);
        d[0x10] = 0xc1;
        p16(d, 0x11, static_cast<unsigned>(frame.size()));
        std::memcpy(&d[0x15], &frame[0], frame.size());
        sendData(1, d);
    }

    void common(int s, const unsigned char* p, std::size_t n) {
        const unsigned type = g16(p + 4);
        if (n == 0x10 && type == 0x03) {
            client_[s] = g32(p + 8);
            here_[s] = true;
            send(s, header(s, 0x10, 0x04, 0));
        } else if (n == 0x10 && type == 0x06) {
            send(s, header(s, 0x10, 0x06, 1));
        } else if (n == 0x10 && type == 0x05) {
            ++disconnects;
        } else if (n == 0x15 && type == 0x07 && p[0x10] == 0) {
            std::vector<unsigned char> d = header(s, 0x15, 0x07, g16(p + 6));
            d[0x10] = 1;
            std::memcpy(&d[0x11], p + 0x11, 4);
            send(s, d);
        }
    }

    void control(const unsigned char* p, std::size_t n) {
        if (n == 0x80) {
            const std::string u(reinterpret_cast<const char*>(p + 0x40), strnlen(reinterpret_cast<const char*>(p + 0x40), 16));
            const std::string pw(reinterpret_cast<const char*>(p + 0x50), strnlen(reinterpret_cast<const char*>(p + 0x50), 16));
            const bool ok = u == icom::passcode(user) && pw == icom::passcode(password);
            std::vector<unsigned char> d = header(0, 0x60, 0x00, 0);
            std::memcpy(&d[0x1a], p + 0x1a, 2);
            p32(d, 0x1c, 0x11223344);
            p32(d, 0x30, ok ? 0 : 0xfeffffffu);
            std::memcpy(&d[0x40], "FTTH", 4);
            sendData(0, d);
            if (!ok) {
                loginFailed = true;
                return;
            }
            loggedIn = true;
            std::vector<unsigned char> c = header(0, 0x42 + 0x66, 0x00, 0);
            c[0x40] = 1;
            unsigned char* r = &c[0x42];
            r[0x07] = 0x10;
            r[0x08] = 0x80;  // commoncap 0x8010: MAC addressing
            const unsigned char mac[6] = {0x00, 0x90, 0xc7, 0x01, 0x02, 0x03};
            std::memcpy(r + 0x0a, mac, 6);
            std::memcpy(r + 0x10, name.data(), name.size());
            r[0x52] = address;
            sendData(0, c);
            std::vector<unsigned char> ci = header(0, 0x90, 0x00, 0);
            sendData(0, ci);  // conninfo: not busy
        } else if (n == 0x40) {
            if (p[0x15] == 0x01) tokenReturned = true;
        } else if (n == 0x90 && p[0x15] == 0x03) {
            ++streamRequests;
            rate = static_cast<int>(g32be(p + 0x74));
            std::vector<unsigned char> d = header(0, 0x50, 0x00, 0);
            p16be(d, 0x42, port_[1]);
            p16be(d, 0x46, port_[2]);
            sendData(0, d);
        }
    }

    void civ(const unsigned char* p, std::size_t n) {
        if (n == 0x16 && g16(p + 0x10) == 0x01c0) {
            if (p[0x15] == 0x04) {
                if (!civOpened) {
                    civOpened = true;
                    civOpenedAt_ = std::chrono::steady_clock::now();
                    if (!quiet) civOut(icom::civFrame(0x00, address, icom::CmdFreqTransceive, icom::freqToBcd(freqHz)));
                }
            } else {
                civClosed = true;
            }
            return;
        }
        if (n <= 0x15 || p[0x10] != 0xc1) return;
        std::vector<icom::CivFrame> frames;
        parser_.feed(p + 0x15, n - 0x15, frames);
        for (std::size_t i = 0; i < frames.size(); ++i) {
            const icom::CivFrame& f = frames[i];
            if (f.to != address && f.to != 0x00) continue;
            ++civFramesIn;
            const unsigned char me = f.from;
            if (f.cmd == icom::CmdReadFreq) {
                civOut(icom::civFrame(me, address, icom::CmdReadFreq, icom::freqToBcd(freqHz)));
            } else if (f.cmd == icom::CmdSetFreq && f.data.size() >= 5) {
                double hz = 0;
                icom::bcdToFreq(&f.data[0], 5, hz);
                freqHz = hz;
                civOut(icom::civFrame(me, address, icom::CmdOk));
            } else if (f.cmd == icom::CmdReadMode) {
                std::vector<unsigned char> m(1, static_cast<unsigned char>(mode));
                m.push_back(1);
                civOut(icom::civFrame(me, address, icom::CmdReadMode, m));
            } else if (f.cmd == icom::CmdSetMode && !f.data.empty()) {
                mode = f.data[0];
                civOut(icom::civFrame(me, address, icom::CmdOk));
            } else if (f.cmd == icom::CmdMeter && !f.data.empty() && f.data[0] == 0x02) {
                std::vector<unsigned char> m(1, 0x02);
                const std::vector<unsigned char> v = icom::intToBcd2(meter);
                m.insert(m.end(), v.begin(), v.end());
                civOut(icom::civFrame(me, address, icom::CmdMeter, m));
            } else if (f.cmd == icom::CmdMeter && !f.data.empty() && f.data[0] == 0x12) {
                std::vector<unsigned char> m(1, 0x12);
                const std::vector<unsigned char> v = icom::intToBcd2(std::chrono::steady_clock::now() < tuneUntil_ ? swrReading.load() : 0);
                m.insert(m.end(), v.begin(), v.end());
                civOut(icom::civFrame(me, address, icom::CmdMeter, m));
            } else if (f.cmd == icom::CmdTuner && atu && !f.data.empty() && f.data[0] == 0x01) {
                const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
                if (f.data.size() >= 2 && f.data[1] == 0x02) {
                    ++tunes;
                    tuneUntil_ = now + std::chrono::milliseconds(800);
                    civOut(icom::civFrame(me, address, icom::CmdOk));
                } else {
                    std::vector<unsigned char> m(1, 0x01);
                    m.push_back(now < tuneUntil_ ? 0x02 : 0x01);
                    civOut(icom::civFrame(me, address, icom::CmdTuner, m));
                }
            } else if (f.cmd == icom::CmdScope && hasScope && deafMs > 0 &&
                       std::chrono::steady_clock::now() - civOpenedAt_ < std::chrono::milliseconds(deafMs)) {
                continue;  // (ignored, no answer)
            } else if (f.cmd == icom::CmdScope && hasScope && f.data.size() >= 2) {
                if (f.data[0] == 0x11) scopeOut = f.data[1] == 0x01;
                if (f.data[0] == 0x19 && f.data.size() == 2) {  // read the REF level
                    const double r = scopeRef, a = std::fabs(r);
                    const int w = static_cast<int>(a), h = static_cast<int>((a - w) * 100 + 0.5);
                    const unsigned char d[] = {0x19, 0x00, static_cast<unsigned char>(((w / 10) << 4) | (w % 10)),
                                               static_cast<unsigned char>(((h / 10) << 4) | (h % 10)), static_cast<unsigned char>(r < 0 ? 1 : 0)};
                    civOut(icom::civFrame(me, address, icom::CmdScope, std::vector<unsigned char>(d, d + 5)));
                    continue;
                }
                if (f.data[0] == 0x19 && f.data.size() >= 5) {
                    const int w = (f.data[2] >> 4) * 10 + (f.data[2] & 15), h = (f.data[3] >> 4) * 10 + (f.data[3] & 15);
                    scopeRef = (w + h / 100.0) * (f.data[4] ? -1 : 1);
                }
                if (f.data[0] == 0x15 && f.data.size() >= 7) {
                    double hz = 0;
                    icom::bcdToFreq(&f.data[2], 5, hz);
                    scopeHalfSpan = static_cast<int>(hz);
                }
                civOut(icom::civFrame(me, address, icom::CmdOk));
            } else if (f.cmd == icom::CmdReadId) {
                std::vector<unsigned char> m(1, 0x00);
                m.push_back(address);
                civOut(icom::civFrame(me, address, icom::CmdReadId, m));
            } else {
                civOut(icom::civFrame(me, address, icom::CmdNg));
            }
        }
    }

    void loop() {
        unsigned char buf[4096];
        double phase = 0;
        auto lastAudio = std::chrono::steady_clock::now();
        while (running_) {
            pollfd p[3];
            for (int i = 0; i < 3; ++i) {
                p[i].fd = fd_[i];
                p[i].events = POLLIN;
                p[i].revents = 0;
            }
            ::poll(p, 3, 5);
            for (int i = 0; i < 3; ++i) {
                if (!(p[i].revents & POLLIN)) continue;
                sockaddr_in from;
                socklen_t fl = sizeof from;
                const ssize_t n = recvfrom(fd_[i], buf, sizeof buf, 0, reinterpret_cast<sockaddr*>(&from), &fl);
                if (n < 0x10 || g32(buf) != static_cast<std::uint32_t>(n)) continue;
                peer_[i] = from;
                peerOk_[i] = true;
                common(i, buf, static_cast<std::size_t>(n));
                if (i == 0) control(buf, static_cast<std::size_t>(n));
                else if (i == 1) civ(buf, static_cast<std::size_t>(n));
            }
            {
                std::vector<std::vector<unsigned char> > out;
                {
                    std::lock_guard<std::mutex> lock(m_);
                    out.swap(pending_);
                }
                for (std::size_t i = 0; i < out.size(); ++i)
                    if (civOpened) civOut(out[i]);
            }
            // Audio: 20 ms packets of a 1 kHz tone once the audio stream is up.
            const auto now = std::chrono::steady_clock::now();
            if (scopeOut && civOpened && scopeHalfSpan > 0 && now - lastScope_ >= std::chrono::milliseconds(100)) {
                lastScope_ = now;
                const unsigned char head[] = {0x00, 0x00, 0x01, 0x01, 0x00};
                std::vector<unsigned char> d(head, head + 5);
                const std::vector<unsigned char> f = icom::freqToBcd(freqHz), sp = icom::freqToBcd(scopeHalfSpan);
                d.insert(d.end(), f.begin(), f.end());
                d.insert(d.end(), sp.begin(), sp.end());
                d.push_back(0x00);
                const int peak = static_cast<int>(475 * (0.5 + 100000.0 / (2.0 * scopeHalfSpan)));
                const double floorLevel = 2 * (scopeRef + 5);
                for (int k = 0; k < 475; ++k) {
                    const double v = floorLevel + (k * 7) % 5 + (k == peak ? 80 : 0);
                    d.push_back(static_cast<unsigned char>(std::max(0.0, std::min(160.0, v))));
                }
                civOut(icom::civFrame(0xE0, address, icom::CmdScope, d));
            }
            if (now - lastAudio >= std::chrono::milliseconds(20)) {
                lastAudio += std::chrono::milliseconds(20);
                if (now - lastAudio > std::chrono::milliseconds(100)) lastAudio = now;
                if (here_[2] && peerOk_[2]) {
                    const int r = rate;
                    const std::size_t samples = static_cast<std::size_t>(r / 50);
                    std::vector<unsigned char> d = header(2, 0x18 + samples * 2, 0x00, 0);
                    for (std::size_t k = 0; k < samples; ++k) {
                        const short v = static_cast<short>(8000 * std::sin(phase));
                        phase += 2 * 3.14159265358979 * 1000.0 / r;
                        p16(d, 0x18 + 2 * k, static_cast<unsigned short>(v));
                    }
                    if (phase > 1e6) phase = std::fmod(phase, 2 * 3.14159265358979);
                    sendData(2, d);
                }
            }
        }
    }

    int fd_[3];
    int port_[3];
    std::uint32_t id_[3], client_[3];
    unsigned seq_[3];
    sockaddr_in peer_[3];
    bool peerOk_[3];
    std::chrono::steady_clock::time_point tuneUntil_, lastScope_, civOpenedAt_;
    bool here_[3];
    icom::CivParser parser_;
    std::mutex m_;
    std::vector<std::vector<unsigned char> > pending_;
    std::atomic<bool> running_;
    std::thread thread_;
};

#endif
