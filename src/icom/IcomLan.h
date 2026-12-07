// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/icom/IcomLan.h
//  Layer:  Library libtuiradio-icom (public header)
//
//  What this file does
//  -------------------
//  icom::IcomLan: a client of ICOM's network remote (the protocol of ICOM's
//  RS-BA1, built into the IC-705, IC-7300MK2, IC-7610, IC-9700, IC-R8600,
//  IC-905 ...; the original IC-7300 through a "RS-BA1 server" / wfserver).  Three UDP streams:
//
//    control (50001)  "are you there" / "I am ready", login with a user name
//                     and password, a token renewed every minute, the
//                     radio's capabilities, then a request for the CI-V and
//                     audio streams (the radio answers with their ports);
//    CI-V   (50002)   CI-V frames both ways (Civ.h);
//    audio  (50003)   the receiver's audio: 16-bit PCM, mono, at the rate
//                     asked for (8 / 16 / 24 / 48 kHz).
//
//  Every stream: tracked packets (a sequence number, kept for the radio's
//  retransmit requests), a ping every 500 ms, an idle packet every 100 ms
//  when nothing else went.  The layouts and the order are those of
//  Kappanhang (HA2NON, ES1AKOS, W6EL) and wfview (Phil Taylor M0VSE et al.,
//  GPL-3.0), re-written here; docs/ICOM.md describes them byte by byte.
//
//      icom::IcomLan lan;
//      icom::IcomLan::Settings s;  s.host = "192.168.1.50"; s.user = "..."; s.password = "...";
//      lan.onCiv = [](const unsigned char* b, size_t n) { ... };       // (its thread)
//      lan.onAudio = [](const short* pcm, size_t n, int rate) { ... }; // (its thread)
//      lan.start(s, error);            // returns at once; connects in the background
//      lan.waitStreaming(8000, error); // or poll state()
//      lan.sendCiv(icom::civFrame(...));
//
//  How it fits in
//  --------------
//  POSIX sockets and one thread.  The app's IcomSource uses it for an ICOM
//  "network" profile.  Tests: tests/test_icom.cpp (against a simulated
//  radio, tests/IcomSim.h).
// ============================================================================
#ifndef TUIRADIO_ICOM_ICOMLAN_H
#define TUIRADIO_ICOM_ICOMLAN_H

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <netinet/in.h>
#include <string>
#include <thread>
#include <vector>

namespace icom {

// ICOM's encoding of the user name and password on the wire (a fixed
// substitution, at most 16 characters).  Not a secret: anyone on the network
// path can reverse it; use the radio's remote only on a network you trust.
std::string passcode(const std::string& text);

class IcomLan {
public:
    struct Settings {
        Settings() : controlPort(50001), sampleRate(48000), clientName("TUIRadio") {}
        std::string host;        // name or IPv4 address
        int controlPort;         // 50001
        std::string user, password;
        int sampleRate;          // receive audio: 8000, 16000, 24000 or 48000
        std::string clientName;  // shown on the radio ("in use by ...")
    };
    enum class State { Off, Connecting, LoggingIn, Opening, Streaming, Failed };

    IcomLan();
    ~IcomLan();

    // Resolves the host and opens the sockets (false + error if that fails);
    // the rest goes on in the background (state(), message()).
    bool start(const Settings& s, std::string& error);
    // Waits until streaming (true) or failed / timed out (false + error).
    bool waitStreaming(int timeoutMs, std::string& error);
    // Closes the streams politely (CI-V close, token removal, disconnect).
    void stop();

    // A CI-V frame to the radio (queued; sent by the thread).
    void sendCiv(const std::vector<unsigned char>& frame);

    State state() const { return state_; }
    std::string message() const;       // "Logging in", "Invalid user name or password", ...
    std::string radioName() const;     // from the capabilities ("IC-705")
    unsigned char civAddress() const;  // from the capabilities (0: not known yet)
    int audioRate() const { return settings_.sampleRate; }
    unsigned packetsLost() const { return lost_; }

    // Called from the client's thread.
    std::function<void(const unsigned char*, std::size_t)> onCiv;
    std::function<void(const short*, std::size_t, int)> onAudio;  // mono samples, rate

private:
    struct Stream;
    void loop();
    void handleControl(const unsigned char* p, std::size_t n);
    void handleCiv(const unsigned char* p, std::size_t n);
    void handleAudio(const unsigned char* p, std::size_t n);
    bool handleCommon(Stream& s, const unsigned char* p, std::size_t n);  // true: consumed
    void sendLogin();
    void sendToken(unsigned char magic);
    void requestStream();
    void openCivData(bool close);
    void timers(double now);
    void setState(State s, const std::string& message);

    Settings settings_;
    std::thread thread_;
    std::atomic<bool> running_;
    std::atomic<State> state_;
    mutable std::mutex mutex_;  // message_, radioName_, outgoing_
    std::condition_variable changed_;
    std::string message_, radioName_;
    std::vector<std::vector<unsigned char> > outgoing_;
    std::atomic<unsigned> lost_;
    std::atomic<unsigned char> civAddress_;

    Stream* control_;
    Stream* civ_;
    Stream* audio_;
    // login
    std::uint16_t authSeq_, tokRequest_;
    unsigned char token_[4];
    bool authenticated_, streamRequested_, streamOpen_, haveRadio_;
    double streamRequestedAt_, tokenAt_, civDataAt_, civOpenAt_, startedAt_, capabilitiesAt_, civProbeAt_;
    sockaddr_in radioAddr_;
    bool useGuid_;
    unsigned char guid_[16], mac_[6];
    std::string devName_;
    std::uint16_t civSendSeq_;  // the CI-V stream's own (big-endian) count
    int audioOrder_;            // 0 unknown, 1 little-endian, 2 big-endian (worked out from the first packets)
    double audioLe_, audioBe_;
    int audioPackets_;
};

}  // namespace icom

#endif
