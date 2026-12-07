// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/icom/IcomLan.cpp
//  Layer:  Library libtuiradio-icom
//
//  What this file does
//  -------------------
//  The ICOM network remote client (IcomLan.h).  Packets are built byte by
//  byte (no packed structs): the header fields little-endian, the inner
//  fields the protocol sends big-endian (payload sizes, inner sequence
//  numbers, ports, sample rates, the CI-V stream's own count) marked so.
// ============================================================================
#include "IcomLan.h"

#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <map>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

namespace icom {

namespace {

// Packet sizes (fixed-size packets are told apart by their length).
const std::size_t kControl = 0x10, kPing = 0x15, kOpenClose = 0x16, kToken = 0x40, kStatus = 0x50, kLoginReply = 0x60,
                  kLogin = 0x80, kConnInfo = 0x90, kCapHeader = 0x42, kRadioCap = 0x66, kCivHeader = 0x15, kAudioHeader = 0x18;

double nowSeconds() {
    using namespace std::chrono;
    return duration_cast<duration<double> >(steady_clock::now().time_since_epoch()).count();
}

void put16le(std::vector<unsigned char>& b, std::size_t at, unsigned v) {
    b[at] = static_cast<unsigned char>(v);
    b[at + 1] = static_cast<unsigned char>(v >> 8);
}
void put32le(std::vector<unsigned char>& b, std::size_t at, std::uint32_t v) {
    for (int i = 0; i < 4; ++i) b[at + static_cast<std::size_t>(i)] = static_cast<unsigned char>(v >> (8 * i));
}
void put16be(std::vector<unsigned char>& b, std::size_t at, unsigned v) {
    b[at] = static_cast<unsigned char>(v >> 8);
    b[at + 1] = static_cast<unsigned char>(v);
}
void put32be(std::vector<unsigned char>& b, std::size_t at, std::uint32_t v) {
    for (int i = 0; i < 4; ++i) b[at + static_cast<std::size_t>(i)] = static_cast<unsigned char>(v >> (8 * (3 - i)));
}
unsigned get16le(const unsigned char* p) { return static_cast<unsigned>(p[0]) | static_cast<unsigned>(p[1]) << 8; }
unsigned get16be(const unsigned char* p) { return static_cast<unsigned>(p[0]) << 8 | static_cast<unsigned>(p[1]); }
std::uint32_t get32le(const unsigned char* p) {
    return static_cast<std::uint32_t>(p[0]) | static_cast<std::uint32_t>(p[1]) << 8 | static_cast<std::uint32_t>(p[2]) << 16 |
           static_cast<std::uint32_t>(p[3]) << 24;
}
// A NUL-terminated field of at most n bytes, printable ASCII only (from the network).
std::string field(const unsigned char* p, std::size_t n) {
    std::string s;
    for (std::size_t i = 0; i < n && p[i]; ++i) s += p[i] >= 0x20 && p[i] < 0x7F ? static_cast<char>(p[i]) : '?';
    return s;
}

// The substitution behind passcode() (printable ASCII 32 .. 126).
const unsigned char kPasscode[95] = {
    0x47, 0x5d, 0x4c, 0x42, 0x66, 0x20, 0x23, 0x46, 0x4e, 0x57, 0x45, 0x3d, 0x67, 0x76, 0x60, 0x41, 0x62, 0x39, 0x59, 0x2d,
    0x68, 0x7e, 0x7c, 0x65, 0x7d, 0x49, 0x29, 0x72, 0x73, 0x78, 0x21, 0x6e, 0x5a, 0x5e, 0x4a, 0x3e, 0x71, 0x2c, 0x2a, 0x54,
    0x3c, 0x3a, 0x63, 0x4f, 0x43, 0x75, 0x27, 0x79, 0x5b, 0x35, 0x70, 0x48, 0x6b, 0x56, 0x6f, 0x34, 0x32, 0x6c, 0x30, 0x61,
    0x6d, 0x7b, 0x2f, 0x4b, 0x64, 0x38, 0x2b, 0x2e, 0x50, 0x40, 0x3f, 0x55, 0x33, 0x37, 0x25, 0x77, 0x24, 0x26, 0x74, 0x6a,
    0x28, 0x53, 0x4d, 0x69, 0x22, 0x5c, 0x44, 0x31, 0x36, 0x58, 0x3b, 0x7a, 0x51, 0x5f, 0x52};

}  // namespace

std::string passcode(const std::string& text) {
    std::string out;
    for (std::size_t i = 0; i < text.size() && i < 16; ++i) {
        int p = static_cast<unsigned char>(text[i]) + static_cast<int>(i);
        if (p > 126) p = 32 + p % 127;
        out += p >= 32 && p <= 126 ? static_cast<char>(kPasscode[p - 32]) : '\0';
    }
    return out;
}

// ------------------------------------------------------------------ streams --

struct IcomLan::Stream {
    Stream() : fd(-1), connected(false), localPort(0), myId(0), remoteId(0), sendSeq(0), pingSeq(0), here(false), retransmit(true),
               idle(true), lastAyt(-1e9), lastPing(-1e9), lastSend(-1e9), lastHeard(-1e9), haveRx(false), rxLast(0), lastMissingAt(0) {}
    int fd;
    bool connected;
    unsigned localPort;
    std::uint32_t myId, remoteId;
    std::uint16_t sendSeq, pingSeq;
    bool here;        // "I am here" received
    bool retransmit;  // ask for missing packets (not for audio: late sound is no use)
    bool idle;        // send idle packets
    double lastAyt, lastPing, lastSend, lastHeard;
    std::map<std::uint16_t, std::vector<unsigned char> > sent;  // tracked packets, for retransmission
    bool haveRx;
    std::uint16_t rxLast;
    std::map<std::uint16_t, int> missing;  // seq -> requests made
    double lastMissingAt;

    void raw(const std::vector<unsigned char>& d) {
        if (fd >= 0 && connected) ::send(fd, &d[0], d.size(), 0);
    }
    void tracked(std::vector<unsigned char> d, double now) {
        put16le(d, 6, sendSeq);
        sent[sendSeq] = d;
        if (sent.size() > 300) sent.erase(sent.begin());
        ++sendSeq;
        lastSend = now;
        raw(d);
    }
    std::vector<unsigned char> header(std::size_t len, unsigned type) const {
        std::vector<unsigned char> d(len, 0);
        put32le(d, 0, static_cast<std::uint32_t>(len));
        put16le(d, 4, type);
        put32le(d, 8, myId);
        put32le(d, 12, remoteId);
        return d;
    }
    void control(unsigned type, unsigned seq) {  // untracked
        std::vector<unsigned char> d = header(kControl, type);
        put16le(d, 6, seq);
        raw(d);
    }
    void ping(double now) {
        std::vector<unsigned char> d = header(kPing, 0x07);
        put16le(d, 6, pingSeq);
        timeval tv;
        gettimeofday(&tv, 0);
        put32le(d, 0x11, static_cast<std::uint32_t>((tv.tv_sec % 86400) * 1000 + tv.tv_usec / 1000));
        lastPing = now;
        raw(d);
    }
};

IcomLan::IcomLan()
    : running_(false), state_(State::Off), lost_(0), civAddress_(0), control_(new Stream), civ_(new Stream), audio_(new Stream), authSeq_(0),
      tokRequest_(0), authenticated_(false), streamRequested_(false), streamOpen_(false), haveRadio_(false), streamRequestedAt_(0),
      tokenAt_(0), civDataAt_(-1e9), civOpenAt_(-1e9), startedAt_(0), capabilitiesAt_(0), civProbeAt_(-1e9), useGuid_(false), civSendSeq_(0), audioOrder_(0), audioLe_(0), audioBe_(0),
      audioPackets_(0) {
    std::memset(token_, 0, sizeof token_);
    std::memset(guid_, 0, sizeof guid_);
    std::memset(mac_, 0, sizeof mac_);
    std::memset(&radioAddr_, 0, sizeof radioAddr_);
    audio_->retransmit = false;
    audio_->idle = false;
}

IcomLan::~IcomLan() {
    stop();
    delete control_;
    delete civ_;
    delete audio_;
}

void IcomLan::setState(State s, const std::string& message) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        message_ = message;
        state_ = s;
    }
    changed_.notify_all();
}

std::string IcomLan::message() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return message_;
}

std::string IcomLan::radioName() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return radioName_;
}

unsigned char IcomLan::civAddress() const { return civAddress_; }

bool IcomLan::start(const Settings& s, std::string& error) {
    stop();
    settings_ = s;
    if (settings_.sampleRate != 8000 && settings_.sampleRate != 16000 && settings_.sampleRate != 24000) settings_.sampleRate = 48000;
    if (settings_.controlPort <= 0 || settings_.controlPort > 65535) settings_.controlPort = 50001;
    if (settings_.host.empty()) {
        error = "ICOM: no address";
        return false;
    }
    addrinfo hints;
    std::memset(&hints, 0, sizeof hints);
    hints.ai_family = AF_INET;  // (the radios speak IPv4)
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo* res = 0;
    const std::string port = std::to_string(settings_.controlPort);
    if (getaddrinfo(settings_.host.c_str(), port.c_str(), &hints, &res) != 0 || !res) {
        error = "ICOM: cannot resolve " + settings_.host;
        return false;
    }
    sockaddr_in radio;
    std::memcpy(&radio, res->ai_addr, sizeof radio);
    freeaddrinfo(res);
    Stream* all[3] = {control_, civ_, audio_};
    for (int i = 0; i < 3; ++i) {
        *all[i] = Stream();
        all[i]->fd = socket(AF_INET, SOCK_DGRAM, 0);
        if (all[i]->fd < 0) {
            error = "ICOM: no UDP socket";
            stop();
            return false;
        }
        fcntl(all[i]->fd, F_SETFD, FD_CLOEXEC);
        int big = 1 << 20;
        setsockopt(all[i]->fd, SOL_SOCKET, SO_RCVBUF, &big, sizeof big);
        sockaddr_in any;
        std::memset(&any, 0, sizeof any);
        any.sin_family = AF_INET;
        socklen_t sl = sizeof any;
        if (bind(all[i]->fd, reinterpret_cast<sockaddr*>(&any), sizeof any) != 0 ||
            getsockname(all[i]->fd, reinterpret_cast<sockaddr*>(&any), &sl) != 0) {
            error = "ICOM: cannot open a UDP port";
            stop();
            return false;
        }
        all[i]->localPort = ntohs(any.sin_port);
    }
    audio_->retransmit = false;
    audio_->idle = false;
    if (connect(control_->fd, reinterpret_cast<sockaddr*>(&radio), sizeof radio) != 0) {
        error = "ICOM: cannot reach " + settings_.host;
        stop();
        return false;
    }
    control_->connected = true;
    // Each stream's ID: the local address's last two bytes and the stream's port.
    sockaddr_in local;
    socklen_t sl = sizeof local;
    getsockname(control_->fd, reinterpret_cast<sockaddr*>(&local), &sl);
    const std::uint32_t ip = ntohl(local.sin_addr.s_addr);
    for (int i = 0; i < 3; ++i) all[i]->myId = ((ip >> 8) & 0xff) << 24 | (ip & 0xff) << 16 | (all[i]->localPort & 0xffff);
    std::memcpy(&radioAddr_, &radio, sizeof radio);
    authSeq_ = 0;
    tokRequest_ = static_cast<std::uint16_t>((std::rand() & 0xff) | (std::rand() & 0xff) << 8);
    authenticated_ = streamRequested_ = streamOpen_ = haveRadio_ = false;
    civDataAt_ = civOpenAt_ = civProbeAt_ = -1e9;
    civSendSeq_ = 0;
    audioOrder_ = 0;
    audioLe_ = audioBe_ = 0;
    audioPackets_ = 0;
    lost_ = 0;
    civAddress_ = 0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        radioName_.clear();
        outgoing_.clear();
    }
    startedAt_ = nowSeconds();
    setState(State::Connecting, "Looking for the radio at " + settings_.host);
    running_ = true;
    thread_ = std::thread(&IcomLan::loop, this);
    return true;
}

bool IcomLan::waitStreaming(int timeoutMs, std::string& error) {
    std::unique_lock<std::mutex> lock(mutex_);
    changed_.wait_for(lock, std::chrono::milliseconds(timeoutMs),
                      [this]() { return state_ == State::Streaming || state_ == State::Failed || state_ == State::Off; });
    if (state_ == State::Streaming) return true;
    error = "ICOM " + settings_.host + ": " + (state_ == State::Failed || !message_.empty() ? message_ : std::string("no answer"));
    if (state_ != State::Failed) error += " (timed out)";
    return false;
}

void IcomLan::stop() {
    running_ = false;
    if (thread_.joinable()) thread_.join();
    Stream* all[3] = {control_, civ_, audio_};
    for (int i = 0; i < 3; ++i) {
        if (all[i]->fd >= 0) ::close(all[i]->fd);
        all[i]->fd = -1;
        all[i]->connected = false;
    }
    if (state_ != State::Failed) state_ = State::Off;
    changed_.notify_all();
}

void IcomLan::sendCiv(const std::vector<unsigned char>& frame) {
    if (frame.empty() || frame.size() > 1024) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (outgoing_.size() < 256) outgoing_.push_back(frame);
}

// ---------------------------------------------------------------- the loop --

void IcomLan::loop() {
    unsigned char buf[4096];
    while (running_) {
        pollfd p[3];
        Stream* all[3] = {control_, civ_, audio_};
        for (int i = 0; i < 3; ++i) {
            p[i].fd = all[i]->connected ? all[i]->fd : -1;
            p[i].events = POLLIN;
            p[i].revents = 0;
        }
        ::poll(p, 3, 10);
        for (int i = 0; i < 3; ++i) {
            if (!(p[i].revents & POLLIN)) continue;
            for (int k = 0; k < 64; ++k) {  // (drain, but let the timers run)
                const ssize_t n = ::recv(all[i]->fd, buf, sizeof buf, MSG_DONTWAIT);
                if (n < static_cast<ssize_t>(kControl)) break;
                if (get32le(buf) != static_cast<std::uint32_t>(n)) continue;  // the length field must say the datagram's size
                all[i]->lastHeard = nowSeconds();
                if (i == 0) handleControl(buf, static_cast<std::size_t>(n));
                else if (i == 1) handleCiv(buf, static_cast<std::size_t>(n));
                else handleAudio(buf, static_cast<std::size_t>(n));
            }
        }
        std::vector<std::vector<unsigned char> > out;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            out.swap(outgoing_);
        }
        const double now = nowSeconds();
        for (std::size_t i = 0; i < out.size(); ++i) {
            if (!civ_->connected || !civ_->here) continue;  // (not open yet: dropped, the source asks again)
            std::vector<unsigned char> d = civ_->header(kCivHeader + out[i].size(), 0x00);
            d[0x10] = 0xc1;
            put16le(d, 0x11, static_cast<unsigned>(out[i].size()));
            put16be(d, 0x13, civSendSeq_++);
            std::memcpy(&d[kCivHeader], &out[i][0], out[i].size());
            civ_->tracked(d, now);
        }
        timers(now);
    }
    // Goodbye: the CI-V stream closed, the token given back, each stream disconnected.
    const double now = nowSeconds();
    if (streamOpen_ && civ_->connected) openCivData(true);
    if (authenticated_) sendToken(0x01);
    Stream* all[3] = {control_, civ_, audio_};
    for (int i = 0; i < 3; ++i)
        if (all[i]->connected && all[i]->here) all[i]->control(0x05, 0);
    (void)now;
}

void IcomLan::timers(double now) {
    Stream* all[3] = {control_, civ_, audio_};
    for (int i = 0; i < 3; ++i) {
        Stream& s = *all[i];
        if (!s.connected) continue;
        if (!s.here) {
            if (now - s.lastAyt >= 0.5) {  // "are you there?" until "I am here"
                s.control(0x03, 0);
                s.lastAyt = now;
            }
            continue;
        }
        if (now - s.lastPing >= 0.5) s.ping(now);
        if (s.idle && now - s.lastSend >= 0.1) s.tracked(s.header(kControl, 0x00), now);
        if (s.retransmit && !s.missing.empty() && now - s.lastMissingAt >= 0.1) {  // ask again for what is missing
            s.lastMissingAt = now;
            std::vector<std::uint16_t> want;
            for (std::map<std::uint16_t, int>::iterator it = s.missing.begin(); it != s.missing.end();) {
                if (it->second >= 4 || s.missing.size() > 50) {
                    s.missing.erase(it++);
                    continue;
                }
                ++it->second;
                want.push_back(it->first);
                ++it;
            }
            if (want.size() == 1) {
                s.control(0x01, want[0]);
            } else if (!want.empty()) {
                std::vector<unsigned char> d = s.header(kControl + want.size() * 4, 0x01);
                for (std::size_t k = 0; k < want.size(); ++k) {
                    put16le(d, kControl + 4 * k, want[k]);
                    put16le(d, kControl + 4 * k + 2, want[k]);
                }
                s.raw(d);
            }
        }
    }
    // The radio silent: at the start, or once streaming.
    if (!control_->here && now - startedAt_ > 10 && state_ == State::Connecting)
        setState(State::Failed, "the radio does not answer at " + settings_.host + ":" + std::to_string(settings_.controlPort) +
                                    " (is its network remote on? Menu > Set > WLAN/Network > Remote Settings)");
    if (control_->here && now - control_->lastHeard > 15 && state_ != State::Failed) setState(State::Failed, "the radio stopped answering");
    if (authenticated_ && now - tokenAt_ >= 60) {  // the token renewed every minute
        sendToken(0x05);
        tokenAt_ = now;
    }
    // The stream asked for once the radio is known (the radio's own "connection info" is the usual cue).
    if (authenticated_ && haveRadio_ && !streamOpen_ && (!streamRequested_ || now - streamRequestedAt_ > 3) &&
        now - capabilitiesAt_ > 1.0)
        requestStream();
    // CI-V: "open" until data flows (and again after 2 s without any).
    if (civ_->connected && civ_->here && civ_->remoteId != 0 && now - civDataAt_ > 2 && now - civOpenAt_ >= 0.1 &&
        (civDataAt_ < 0 || now - civOpenAt_ >= 0.5)) {
        openCivData(false);
        civOpenAt_ = now;
    }
    // A radio with CI-V transceive off (an IC-7300MK2 as it comes) says
    // nothing until asked: once the stream is open and still silent, ask for
    // the frequency (its address from the capabilities, else everyone's)
    // every second, so that "streaming" does not wait on the radio's dial.
    if (civ_->connected && civ_->here && civOpenAt_ > 0 && civDataAt_ < 0 && now - civProbeAt_ >= 1.0) {
        const unsigned char to = civAddress_ ? static_cast<unsigned char>(civAddress_) : 0x00;
        const unsigned char f[6] = {0xFE, 0xFE, to, 0xE0, 0x03, 0xFD};
        std::lock_guard<std::mutex> lock(mutex_);
        outgoing_.push_back(std::vector<unsigned char>(f, f + sizeof f));
        civProbeAt_ = now;
    }
}

// The parts every stream shares: retransmit requests, pings, "I am here",
// and the received-sequence bookkeeping.  True: the packet was one of those.
bool IcomLan::handleCommon(Stream& s, const unsigned char* p, std::size_t n) {
    const unsigned type = get16le(p + 4);
    const std::uint16_t seq = static_cast<std::uint16_t>(get16le(p + 6));
    if (type == 0x01) {  // the radio asks for packets again
        if (n == kControl) {
            std::map<std::uint16_t, std::vector<unsigned char> >::iterator it = s.sent.find(seq);
            if (it != s.sent.end()) s.raw(it->second);
        } else {
            for (std::size_t k = kControl; k + 1 < n; k += 2) {
                const std::uint16_t want = static_cast<std::uint16_t>(get16le(p + k));
                std::map<std::uint16_t, std::vector<unsigned char> >::iterator it = s.sent.find(want);
                if (it != s.sent.end()) s.raw(it->second);
                else s.control(0x00, want);  // gone: an idle in its place
            }
        }
        return true;
    }
    if (n == kControl && type == 0x04) {  // "I am here": "are you ready?"
        s.here = true;
        s.remoteId = get32le(p + 8);
        s.control(0x06, 1);
        return false;
    }
    if (n == kPing && type == 0x07) {
        if (p[0x10] == 0x00) {  // the radio's ping: answered with its own time
            std::vector<unsigned char> d = s.header(kPing, 0x07);
            put16le(d, 6, seq);
            d[0x10] = 0x01;
            std::memcpy(&d[0x11], p + 0x11, 4);
            s.raw(d);
        } else if (p[0x10] == 0x01 && seq == s.pingSeq) {
            ++s.pingSeq;
        }
        return true;
    }
    if (type == 0x00 && seq != 0 && n != kPing && s.retransmit) {
        if (!s.haveRx) {
            s.haveRx = true;
            s.rxLast = seq;
        } else {
            const int ahead = static_cast<std::int16_t>(static_cast<std::uint16_t>(seq - s.rxLast));
            if (ahead == 1) {
                s.rxLast = seq;
            } else if (ahead > 1 && ahead <= 50) {
                for (std::uint16_t f = static_cast<std::uint16_t>(s.rxLast + 1); f != seq; ++f) {
                    s.missing[f] = 0;
                    ++lost_;
                }
                s.rxLast = seq;
            } else if (ahead <= 0) {
                s.missing.erase(seq);  // a late one (or a retransmission)
            } else {  // a big jump: start again
                s.missing.clear();
                s.rxLast = seq;
            }
        }
    }
    return false;
}

void IcomLan::handleControl(const unsigned char* p, std::size_t n) {
    Stream& s = *control_;
    if (handleCommon(s, p, n)) return;
    const unsigned type = get16le(p + 4);
    if (n == kControl) {
        if (type == 0x04) setState(State::Connecting, "The radio answered");
        else if (type == 0x06 && !authenticated_ && state_ != State::LoggingIn) sendLogin();  // "I am ready": log in
        return;
    }
    if (type == 0x01) return;
    if (n == kLoginReply) {
        const std::uint32_t err = get32le(p + 0x30);
        if (err == 0xfeffffffu) {
            setState(State::Failed, "invalid user name or password (the radio's Network User settings)");
        } else if (!authenticated_ && static_cast<std::uint16_t>(get16le(p + 0x1a)) == tokRequest_) {
            std::memcpy(token_, p + 0x1c, 4);
            authenticated_ = true;
            sendToken(0x02);
            tokenAt_ = nowSeconds();
            setState(State::LoggingIn, "Logged in (" + field(p + 0x40, 16) + ")");
        }
        return;
    }
    if (n == kToken) {
        if (p[0x15] == 0x05 && p[0x14] == 0x02) {
            const std::uint32_t r = get32le(p + 0x30);
            if (r == 0xffffffffu) {  // the radio refused the renewal: log in to the stream again
                s.remoteId = get32le(p + 8);
                tokRequest_ = static_cast<std::uint16_t>(get16le(p + 0x1a));
                std::memcpy(token_, p + 0x1c, 4);
                streamOpen_ = false;
                streamRequested_ = false;
            }
        }
        return;
    }
    if (n == kStatus) {
        const std::uint32_t err = get32le(p + 0x30);
        if (err == 0xffffffffu && !streamOpen_) {
            setState(State::Failed, "the radio refused the connection (try again in a minute, or restart the radio)");
        } else if (err == 0 && p[0x40] == 0x01) {
            streamOpen_ = false;
            streamRequested_ = false;
            setState(State::Failed, "the radio closed the connection");
        } else {
            const unsigned civPort = get16be(p + 0x42), audioPort = get16be(p + 0x46);
            if (civPort == 0 || audioPort == 0) return;
            sockaddr_in a = radioAddr_;
            a.sin_port = htons(static_cast<std::uint16_t>(civPort));
            if (!civ_->connected && connect(civ_->fd, reinterpret_cast<sockaddr*>(&a), sizeof a) == 0) civ_->connected = true;
            a.sin_port = htons(static_cast<std::uint16_t>(audioPort));
            if (!audio_->connected && connect(audio_->fd, reinterpret_cast<sockaddr*>(&a), sizeof a) == 0) audio_->connected = true;
            streamOpen_ = true;
            setState(State::Opening, "Opening the CI-V and audio streams");
        }
        return;
    }
    if (n == kConnInfo) {
        const std::uint32_t busy = get32le(p + 0x60);
        const std::string computer = field(p + 0x64, 16);
        if (!streamOpen_ && haveRadio_) {
            if (busy && !computer.empty() && computer != settings_.clientName.substr(0, 16)) {
                setState(State::LoggingIn, "the radio is in use by " + computer);
            } else {
                requestStream();
            }
        }
        return;
    }
    if (n >= kCapHeader + kRadioCap && (n - kCapHeader) % kRadioCap == 0) {  // the radios behind this address (the first is used)
        const unsigned char* r = p + kCapHeader;
        const unsigned commoncap = get16le(r + 0x07);
        useGuid_ = commoncap != 0x8010;
        std::memcpy(guid_, r, 16);
        std::memcpy(mac_, r + 0x0a, 6);
        devName_ = field(r + 0x10, 32);
        civAddress_ = r[0x52];
        {
            std::lock_guard<std::mutex> lock(mutex_);
            radioName_ = devName_;
        }
        haveRadio_ = true;
        capabilitiesAt_ = nowSeconds();
        setState(State::LoggingIn, "Found " + (devName_.empty() ? std::string("the radio") : devName_));
    }
}

void IcomLan::handleCiv(const unsigned char* p, std::size_t n) {
    Stream& s = *civ_;
    if (handleCommon(s, p, n)) return;
    const unsigned type = get16le(p + 4);
    if (n == kControl) {
        if (type == 0x06) {  // "I am ready": open the CI-V data
            s.remoteId = get32le(p + 8);
            openCivData(false);
            civOpenAt_ = nowSeconds();
            if (civProbeAt_ < 0) civProbeAt_ = civOpenAt_ - 0.7;  // (the first ask 0.3 s on: a radio that announces has by then)
        }
        return;
    }
    if (type == 0x01 || n <= kCivHeader) return;
    const unsigned len = get16le(p + 0x11);
    if (len + kCivHeader != n) return;
    civDataAt_ = nowSeconds();
    if (state_ != State::Streaming) setState(State::Streaming, "Connected to " + (devName_.empty() ? settings_.host : devName_));
    if (onCiv) onCiv(p + kCivHeader, len);
}

void IcomLan::handleAudio(const unsigned char* p, std::size_t n) {
    Stream& s = *audio_;
    if (handleCommon(s, p, n)) return;
    const unsigned type = get16le(p + 4);
    if (type == 0x01 || n < 0x20) return;
    const std::size_t bytes = (n - kAudioHeader) & ~static_cast<std::size_t>(1);
    const unsigned char* d = p + kAudioHeader;
    if (audioOrder_ == 0) {
        // 16-bit PCM: its byte order worked out from the sound itself (the right
        // order is smooth: neighbouring samples close; the wrong one is noise).
        double le = 0, be = 0;
        for (std::size_t i = 2; i + 1 < bytes; i += 2) {
            le += std::fabs(static_cast<double>(static_cast<short>(get16le(d + i))) - static_cast<short>(get16le(d + i - 2)));
            be += std::fabs(static_cast<double>(static_cast<short>(get16be(d + i))) - static_cast<short>(get16be(d + i - 2)));
        }
        audioLe_ += le;
        audioBe_ += be;
        if (++audioPackets_ >= 10 && (audioLe_ > 0 || audioBe_ > 0)) audioOrder_ = audioLe_ <= audioBe_ ? 1 : 2;
    }
    std::vector<short> pcm(bytes / 2);
    for (std::size_t i = 0; i < pcm.size(); ++i)
        pcm[i] = static_cast<short>(audioOrder_ == 2 ? get16be(d + 2 * i) : get16le(d + 2 * i));
    if (onAudio && !pcm.empty()) onAudio(&pcm[0], pcm.size(), settings_.sampleRate);
}

// ------------------------------------------------------------ the requests --

void IcomLan::sendLogin() {
    Stream& s = *control_;
    std::vector<unsigned char> d = s.header(kLogin, 0x00);
    put32be(d, 0x10, kLogin - 0x10);
    d[0x14] = 0x01;  // a request
    d[0x15] = 0x00;  // login
    put16be(d, 0x16, authSeq_++);
    put16le(d, 0x1a, tokRequest_);
    const std::string u = passcode(settings_.user), pw = passcode(settings_.password);
    std::memcpy(&d[0x40], u.data(), std::min<std::size_t>(16, u.size()));
    std::memcpy(&d[0x50], pw.data(), std::min<std::size_t>(16, pw.size()));
    const std::string name = settings_.clientName.substr(0, 16);
    std::memcpy(&d[0x60], name.data(), name.size());
    s.tracked(d, nowSeconds());
    setState(State::LoggingIn, "Logging in as " + settings_.user);
}

void IcomLan::sendToken(unsigned char magic) {
    Stream& s = *control_;
    std::vector<unsigned char> d = s.header(kToken, 0x00);
    put32be(d, 0x10, kToken - 0x10);
    d[0x14] = 0x01;
    d[0x15] = magic;  // 0x02 confirm, 0x05 renew, 0x01 give back
    put16be(d, 0x16, authSeq_++);
    put16le(d, 0x1a, tokRequest_);
    std::memcpy(&d[0x1c], token_, 4);
    put16be(d, 0x24, 0x0798);
    s.tracked(d, nowSeconds());
}

void IcomLan::requestStream() {
    Stream& s = *control_;
    std::vector<unsigned char> d = s.header(kConnInfo, 0x00);
    put32be(d, 0x10, kConnInfo - 0x10);
    d[0x14] = 0x01;
    d[0x15] = 0x03;  // the stream request
    put16be(d, 0x16, authSeq_++);
    put16le(d, 0x1a, tokRequest_);
    std::memcpy(&d[0x1c], token_, 4);
    if (useGuid_) {
        std::memcpy(&d[0x20], guid_, 16);
    } else {
        put16le(d, 0x27, 0x8010);
        std::memcpy(&d[0x2a], mac_, 6);
    }
    std::memcpy(&d[0x40], devName_.data(), std::min<std::size_t>(32, devName_.size()));
    const std::string u = passcode(settings_.user);
    std::memcpy(&d[0x60], u.data(), std::min<std::size_t>(16, u.size()));
    d[0x70] = 1;     // receive
    d[0x71] = 0;     // no transmit
    d[0x72] = 0x04;  // receive codec: 16-bit PCM, one channel
    d[0x73] = 0;
    put32be(d, 0x74, static_cast<std::uint32_t>(settings_.sampleRate));
    put32be(d, 0x78, 0);
    put32be(d, 0x7c, civ_->localPort);
    put32be(d, 0x80, audio_->localPort);
    put32be(d, 0x84, 150);  // transmit buffer (ms; unused)
    d[0x88] = 1;
    s.tracked(d, nowSeconds());
    streamRequested_ = true;
    streamRequestedAt_ = nowSeconds();
    setState(State::Opening, "Asking " + (devName_.empty() ? std::string("the radio") : devName_) + " for CI-V and audio");
}

void IcomLan::openCivData(bool close) {
    Stream& s = *civ_;
    std::vector<unsigned char> d = s.header(kOpenClose, 0x00);
    put16le(d, 0x10, 0x01c0);
    put16be(d, 0x13, civSendSeq_++);
    d[0x15] = close ? 0x00 : 0x04;
    s.tracked(d, nowSeconds());
}

}  // namespace icom
