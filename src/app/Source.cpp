// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Source.cpp
//  Layer:  Application (where the IQ samples come from)
//
//  What this file does
//  -------------------
//  The sources of Source.h, the SampleQueue and the device list.
//
//  Protocol notes
//  --------------
//  rtl_tcp: the server first sends 12 bytes ("RTL0", tuner type and gain
//  count, big-endian), then raw u8 IQ forever.  Commands are 5 bytes: a
//  command byte and a big-endian 32-bit value: 0x01 frequency (Hz), 0x02
//  sample rate, 0x03 gain mode (0 auto, 1 manual), 0x04 gain (tenths of a
//  dB), 0x05 frequency correction (ppm), 0x09 direct sampling, 0x0e
//  bias-tee.
//
//  Contributing
//  ------------
//  A source thread must never block on the DSP: it pushes into the queue
//  (which drops the oldest block when full) and goes on.
//  The rtl_tcp server is an untrusted peer: connecting, the header and
//  every command have a timeout (a silent or stalled server never freezes
//  the interface, which tunes under the Radio's lock), sends never raise
//  SIGPIPE, sockets are close-on-exec (the audio player child must not
//  inherit them), and values sent are clamped to the protocol's 32 bits
//  (a double out of range converted to an integer is undefined).  Names
//  that come from a peer (SDRconnect's device) go through printable().
// ============================================================================
#include "Source.h"

#include "IqDecimator.h"
#include "SafeText.h"

#include <cerrno>
#include <climits>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/stat.h>

#include <complex>
#include <map>
#include <sys/time.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "../decoders/Ais.h"
#include "../decoders/AisEncoders.h"
#include "../decoders/Adsb.h"
#include "../decoders/AdsbEncoders.h"
#include "../decoders/Ax25Encoders.h"
#include "../decoders/SpeedX.h"
#include "../decoders/AviationEncoders.h"
#include "../decoders/DabEncoders.h"
#include "../dtv/IsdbtDemo.h"
#include "../decoders/DrmEncoders.h"
#include "../decoders/Ax25Encoders.h"
#include "../decoders/WsprEncoders.h"
#include "../decoders/FskEncoders.h"
#include "../decoders/Ftx.h"
#include "../decoders/PictureEncoders.h"
#include "../decoders/TimeEncoders.h"
#include "../decoders/PskEncoders.h"
#include "Emergency.h"
#include "../dsp/Filters.h"
#include "../dsp/Receiver.h"
#include "../audio/AudioFile.h"
#include "../decoders/vara/Vara.h"
#include "../hackrf/HackRf.h"
#include "../msisdr/MsiSdr.h"
#include "../icom/Profiles.h"
#include "IcomSource.h"
#include "../rtlsdr/RtlSdr.h"
#include "../sdrconnect/SdrConnect.h"

namespace app {

namespace {
// Source::deviceId() of the USB receivers (followed by the serial).
const std::string kRtlIdPrefix = "rtl:";
const std::string kHackRfIdPrefix = "hackrf:";
const std::string kMsiIdPrefix = "msi:";
}  // namespace

// ------------------------------------------------------------- SampleQueue --

SampleQueue::SampleQueue(std::size_t maxBlocks) : maxBlocks_(maxBlocks), dropped_(0) {}

void SampleQueue::push(const std::uint8_t* data, std::size_t length) {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::uint8_t> block;
    if (!spare_.empty()) {
        block.swap(spare_.back());
        spare_.pop_back();
    }
    block.assign(data, data + length);
    if (blocks_.size() >= maxBlocks_) {
        spare_.push_back(std::vector<std::uint8_t>());
        spare_.back().swap(blocks_.front());
        blocks_.pop_front();
        times_.pop_front();
        ++dropped_;
    }
    blocks_.push_back(std::vector<std::uint8_t>());
    blocks_.back().swap(block);
    timeval tv;
    gettimeofday(&tv, 0);
    times_.push_back(tv.tv_sec + tv.tv_usec * 1e-6);
    ready_.notify_one();
}

bool SampleQueue::pop(std::vector<std::uint8_t>& block, int timeoutMs, double* arrived) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (blocks_.empty()) ready_.wait_for(lock, std::chrono::milliseconds(timeoutMs));
    if (blocks_.empty()) return false;
    if (spare_.size() < 8) {  // give the caller's old buffer back for reuse
        spare_.push_back(std::vector<std::uint8_t>());
        spare_.back().swap(block);
    }
    block.swap(blocks_.front());
    blocks_.pop_front();
    if (arrived) *arrived = times_.front();
    times_.pop_front();
    return true;
}

void SampleQueue::clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    blocks_.clear();
    times_.clear();
}

std::size_t SampleQueue::size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return blocks_.size();
}

namespace {

// --------------------------------------------------------------- RtlSource --

const std::uint32_t kDefaultRate = 2048000;  // a new stick's rate, S/s

// The RTL2832U's rates (librtlsdr's ranges; RtlSdr::supportsRate).
std::vector<Source::RateRange> rtlRanges() {
    const Source::RateRange a = {225001, 300000}, b = {900001, 3200000};
    std::vector<Source::RateRange> r;
    r.push_back(a);
    r.push_back(b);
    return r;
}

std::vector<Source::RateRange> oneRange(double low, double high) {
    const Source::RateRange r = {low, high};
    return std::vector<Source::RateRange>(1, r);
}

class RtlSource : public Source {
public:
    explicit RtlSource(int index) : index_(index), rate_(kDefaultRate), center_(100e6) {}
    ~RtlSource() { stop(); }

    bool start(std::string& error) {
        std::vector<usb::DeviceInfo> sticks = rtlsdr::RtlSdr::find();
        if (sticks.empty()) {
            error = "no RTL-SDR stick found (plug one in, or use --demo)";
            return false;
        }
        if (index_ < 0 || index_ >= static_cast<int>(sticks.size())) {
            error = "no stick number " + std::to_string(index_) + " (" + std::to_string(sticks.size()) + " found; see --list)";
            return false;
        }
        info_ = sticks[static_cast<size_t>(index_)];
        if (!rtl_.open(info_)) {
            error = rtl_.error();
            return false;
        }
        // (setSampleRate let only the stick's rates through; should the stick
        // still refuse, its default: never a rate of 0, D41)
        if (!rtl_.setSampleRate(static_cast<std::uint32_t>(rate_))) rtl_.setSampleRate(kDefaultRate);
        rtl_.setCenterFrequency(static_cast<std::uint64_t>(center_));
        rate_ = rtl_.sampleRate() > 0 ? rtl_.sampleRate() : kDefaultRate;
        SampleQueue* q = &queue_;
        if (!rtl_.start([q](const std::uint8_t* data, std::size_t n) { q->push(data, n); }, 32768, 16)) {
            error = rtl_.error();
            rtl_.close();
            return false;
        }
        return true;
    }

    void stop() {
        if (!rtl_.isOpen()) return;
        rtl_.stop();
        rtl_.close();
    }

    std::string name() const {
        std::string n = info_.product.empty() ? "RTL-SDR" : info_.product;
        return n + " (" + rtl_.tunerName() + (rtl_.isBlogV4() ? ", Blog V4" : "") + ")";
    }
    double sampleRate() const { return rate_; }
    bool setSampleRate(double hz) {
        // A rate the stick cannot run (a HackRF's, say) is refused and the
        // rate in use kept (D41).
        if (!(hz > 0 && hz < 4e9) || !rtlsdr::RtlSdr::supportsRate(static_cast<std::uint32_t>(hz))) return false;
        if (!rtl_.isOpen()) {
            rate_ = hz;
            return true;
        }
        bool ok = rtl_.setSampleRate(static_cast<std::uint32_t>(hz));
        if (rtl_.sampleRate() > 0) rate_ = rtl_.sampleRate();
        queue_.clear();
        return ok;
    }
    double centerFrequency() const { return rtl_.isOpen() ? static_cast<double>(rtl_.centerFrequency()) : center_; }
    bool setCenterFrequency(double hz) {
        if (!(hz > 0 && hz < 1e10)) return false;  // (never a negative or NaN double cast to an integer)
        center_ = hz;
        if (!rtl_.isOpen()) return true;
        bool ok = rtl_.setCenterFrequency(static_cast<std::uint64_t>(hz + 0.5));
        queue_.clear();  // samples from the old frequency are useless now
        return ok;
    }
    bool setGain(double dB) { return isAutoGain(dB) ? rtl_.setAutoGain() : rtl_.setGain(dB); }
    // Every step, negative ones too (automatic is kAutoGain, D52): the
    // FC0013's -29.2 ... -5.4 dB, the E4000's -1 dB.
    std::vector<double> gains() const { return rtl_.gains(); }
    std::string deviceId() const { return rtl_.isOpen() ? kRtlIdPrefix + info_.serial : std::string(); }
    std::vector<RateRange> sampleRateRanges() const { return rtlRanges(); }
    double maxFrequency() const {
        return rtl_.isOpen() && rtl_.maximumFrequency() > 0 ? static_cast<double>(rtl_.maximumFrequency()) : 1.766e9;
    }
    bool setPpm(double ppm) { return rtl_.setFrequencyCorrection(ppm); }
    bool setBiasTee(bool on) { return rtl_.setBiasTee(on); }
    bool setDirectSampling(int mode) { return rtl_.setDirectSampling(mode); }
    bool setOffsetTuning(bool on) { return rtl_.setOffsetTuning(on); }
    bool setRtlAgc(bool on) { return rtl_.setRtlAgc(on); }
    std::string lastError() const { return rtl_.error(); }

private:
    int index_;
    usb::DeviceInfo info_;
    rtlsdr::RtlSdr rtl_;
    double rate_, center_;
};

// --------------------------------------------------------------- TcpSource --

class TcpSource : public Source {
public:
    explicit TcpSource(const std::string& hostPort, double maxHz = 0, double rate = 0, double center = 0, double minRate = 0, double maxRate = 0)
        : hostPort_(hostPort), fd_(-1), running_(false), rate_(rate > 0 ? rate : 2048000), center_(center > 0 ? center : 100e6), gains_(0),
          maxHz_(maxHz), minRate_(minRate), maxRate_(maxRate) {}
    // A TUIRadio server's beacon says how far its receiver tunes (a HackRF: 6 GHz).
    double maxFrequency() const { return maxHz_ > 0 ? maxHz_ : 1.766e9; }
    // rtl_tcp: an RTL-SDR's rates; a TUIRadio server tells its receiver by
    // how far it tunes (a HackRF 6 GHz, an MSi 2 GHz).
    std::vector<RateRange> sampleRateRanges() const {
        if (maxRate_ > 0) return oneRange(minRate_ > 0 ? minRate_ : kMinNetworkRate, maxRate_);  // its beacon told (D53)
        if (maxHz_ >= static_cast<double>(hackrf::HackRf::kMaxFrequency) - 1)
            return oneRange(hackrf::HackRf::kMinSampleRate, hackrf::HackRf::kMaxSampleRate);
        if (std::fabs(maxHz_ - static_cast<double>(msisdr::MsiSdr::kMaxFrequency)) < 1)
            return oneRange(msisdr::MsiSdr::kMinSampleRate, msisdr::MsiSdr::kMaxSampleRate);
        return rtlRanges();
    }
    ~TcpSource() { stop(); }

    bool start(std::string& error) {
        std::string host, port;
        if (!splitHostPort(hostPort_, host, port)) {
            error = "rtl_tcp: not HOST[:PORT] or [IPv6]:PORT: " + hostPort_;
            return false;
        }
        addrinfo hints;
        std::memset(&hints, 0, sizeof(hints));
        hints.ai_family = AF_UNSPEC;
        hints.ai_socktype = SOCK_STREAM;
        addrinfo* res = 0;
        if (getaddrinfo(host.c_str(), port.c_str(), &hints, &res) != 0 || !res) {
            error = "rtl_tcp: cannot resolve " + hostPort_;
            return false;
        }
        for (addrinfo* a = res; a && fd_ < 0; a = a->ai_next) fd_ = connectWithTimeout(a, kConnectTimeoutMs);
        freeaddrinfo(res);
        if (fd_ < 0) {
            error = "rtl_tcp: cannot connect to " + hostPort_;
            return false;
        }
        int one = 1;
        setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        // A big receive buffer and a deeper queue ride out the network's bursts
        // (Wi-Fi stalls of 100-250 ms; at 2.4 MS/s that is up to 1.2 MB).
        int big = 4 << 20;
        setsockopt(fd_, SOL_SOCKET, SO_RCVBUF, &big, sizeof(big));
        queue_.setMaxBlocks(depth(rate_));
#ifdef SO_NOSIGPIPE
        setsockopt(fd_, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
        // Commands are sent from the interface thread (under the Radio's
        // lock): a server that stops reading must not stall it.
        timeval tv;
        tv.tv_sec = kIoTimeoutMs / 1000;
        tv.tv_usec = 0;
        setsockopt(fd_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
        setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));  // the header, and a silent server
        unsigned char header[12];
        if (!readAll(header, 12) || std::memcmp(header, "RTL0", 4) != 0) {
            error = "rtl_tcp: " + hostPort_ + " is not an rtl_tcp server (or it did not answer)";
            ::close(fd_);
            fd_ = -1;
            return false;
        }
        tuner_ = be32(header + 4);
        gains_ = be32(header + 8);
        command(0x02, toU32(rate_));
        command(0x01, toU32(center_ + 0.5));
        running_ = true;
        thread_ = std::thread(&TcpSource::loop, this);
        return true;
    }

    // "host", "host:port", "[v6]:port", "[v6]", or a bare IPv6 address.
    static bool splitHostPort(const std::string& text, std::string& host, std::string& port) {
        port = "1234";
        if (text.empty()) return false;
        if (text[0] == '[') {
            size_t close = text.find(']');
            if (close == std::string::npos || close == 1) return false;
            host = text.substr(1, close - 1);
            if (close + 1 < text.size()) {
                if (text[close + 1] != ':' || close + 2 >= text.size()) return false;
                port = text.substr(close + 2);
            }
        } else {
            size_t colon = text.find(':');
            if (colon != std::string::npos && text.find(':', colon + 1) == std::string::npos) {
                host = text.substr(0, colon);
                port = text.substr(colon + 1);
            } else {
                host = text;  // a name, IPv4, or a bare IPv6 address (no port)
            }
        }
        if (host.empty() || port.empty() || port.size() > 5) return false;
        for (size_t i = 0; i < port.size(); ++i)
            if (port[i] < '0' || port[i] > '9') return false;
        long p = std::strtol(port.c_str(), 0, 10);
        return p >= 1 && p <= 65535;
    }
    // A double as rtl_tcp's unsigned 32-bit value (clamped, never UB).
    static std::uint32_t toU32(double v) {
        if (!(v > 0)) return 0;
        return v >= 4294967295.0 ? 0xFFFFFFFFu : static_cast<std::uint32_t>(v);
    }
    static unsigned be32(const unsigned char* p) {
        return (static_cast<unsigned>(p[0]) << 24) | (static_cast<unsigned>(p[1]) << 16) |
               (static_cast<unsigned>(p[2]) << 8) | static_cast<unsigned>(p[3]);
    }
    // Non-blocking connect with a timeout; the socket is close-on-exec.
    static int connectWithTimeout(const addrinfo* a, int timeoutMs) {
        int fd = socket(a->ai_family, a->ai_socktype, a->ai_protocol);
        if (fd < 0) return -1;
        fcntl(fd, F_SETFD, FD_CLOEXEC);
        int fl = fcntl(fd, F_GETFL, 0);
        fcntl(fd, F_SETFL, fl | O_NONBLOCK);
        int r = connect(fd, a->ai_addr, a->ai_addrlen);
        if (r != 0 && errno == EINPROGRESS) {
            pollfd p;
            p.fd = fd;
            p.events = POLLOUT;
            p.revents = 0;
            int soErr = 0;
            socklen_t sl = sizeof(soErr);
            r = (poll(&p, 1, timeoutMs) == 1 && getsockopt(fd, SOL_SOCKET, SO_ERROR, &soErr, &sl) == 0 && soErr == 0) ? 0 : -1;
        }
        if (r != 0) {
            ::close(fd);
            return -1;
        }
        fcntl(fd, F_SETFL, fl & ~O_NONBLOCK);  // blocking again (with SO_SNDTIMEO / SO_RCVTIMEO)
        return fd;
    }

    void stop() {
        running_ = false;
        if (fd_ >= 0) shutdown(fd_, SHUT_RDWR);
        if (thread_.joinable()) thread_.join();
        if (fd_ >= 0) ::close(fd_);
        fd_ = -1;
    }

    std::string name() const { return "rtl_tcp " + hostPort_; }
    std::string deviceId() const { return "tcp:" + hostPort_; }
    double sampleRate() const { return rate_; }
    bool setSampleRate(double hz) {
        rate_ = hz;
        queue_.clear();
        queue_.setMaxBlocks(depth(hz));
        return fd_ < 0 || command(0x02, toU32(hz));
    }
    // The queue: about 1 s of 32 KB blocks (160 at 2.4 MS/s; at a HackRF's
    // 20 MS/s 160 blocks would be 0.13 s), at least 160.
    static std::size_t depth(double hz) {
        return std::max<std::size_t>(160, static_cast<std::size_t>(std::ceil(1.0 * 2 * std::max(0.0, hz) / 32768)));
    }
    double centerFrequency() const { return center_; }
    bool setCenterFrequency(double hz) {
        center_ = hz;
        queue_.clear();
        return fd_ < 0 || command(0x01, toU32(hz + 0.5));
    }
    bool setGain(double dB) {
        if (isAutoGain(dB)) return command(0x03, 0);
        // (tenths of a dB as rtl_tcp's int, two's complement for a negative gain)
        const double tenths = std::floor(std::max(kMinGainDb, std::min(dB, 100.0)) * 10 + 0.5);
        return command(0x03, 1) && command(0x04, static_cast<std::uint32_t>(static_cast<std::int32_t>(tenths)));
    }
    std::vector<double> gains() const {
        // The steps of the tuner the header names (rtl_tcp does not send
        // them): 1 = E4000 (without its -1 dB step: below 0 means
        // automatic here), else the R820T's.
        if (tuner_ == 1) {
            static const double e4k[] = {1.5, 4.0, 6.5, 9.0, 11.5, 14.0, 16.5, 19.0, 21.5, 24.0, 29.0, 34.0, 42.0};
            return std::vector<double>(e4k, e4k + 13);
        }
        static const double steps[] = {0, 0.9, 1.4, 2.7, 3.7, 7.7, 8.7, 12.5, 14.4, 15.7, 16.6, 19.7, 20.7, 22.9, 25.4,
                                       28.0, 29.7, 32.8, 33.8, 36.4, 37.2, 38.6, 40.2, 42.1, 43.4, 43.9, 44.5, 48.0, 49.6};
        return std::vector<double>(steps, steps + 29);
    }
    bool setPpm(double ppm) {
        if (!std::isfinite(ppm)) return false;
        const double p = std::max(-1000.0, std::min(1000.0, std::floor(ppm + 0.5)));
        return command(0x05, static_cast<std::uint32_t>(static_cast<std::int32_t>(p)));
    }
    bool setBiasTee(bool on) { return command(0x0e, on ? 1 : 0); }
    bool setDirectSampling(int mode) { return command(0x09, static_cast<std::uint32_t>(mode)); }

private:
    enum { kConnectTimeoutMs = 5000, kIoTimeoutMs = 3000 };

    bool readAll(unsigned char* p, size_t n) {
        while (n > 0) {
            ssize_t r = recv(fd_, p, n, 0);
            if (r < 0 && errno == EINTR) continue;
            if (r <= 0) return false;  // (EAGAIN: SO_RCVTIMEO ran out)
            p += r;
            n -= static_cast<size_t>(r);
        }
        return true;
    }
    bool command(unsigned char cmd, std::uint32_t value) {
        if (fd_ < 0) return false;
        unsigned char b[5] = {cmd, static_cast<unsigned char>(value >> 24), static_cast<unsigned char>(value >> 16),
                              static_cast<unsigned char>(value >> 8), static_cast<unsigned char>(value)};
        std::lock_guard<std::mutex> lock(sendMutex_);
#ifdef MSG_NOSIGNAL
        const int flags = MSG_NOSIGNAL;
#else
        const int flags = 0;  // macOS: SO_NOSIGPIPE on the socket
#endif
        ssize_t r;
        do {
            r = send(fd_, b, 5, flags);
        } while (r < 0 && errno == EINTR);
        return r == 5;  // (a 5-byte send is never split; a timeout fails it)
    }
    void loop() {
        std::vector<unsigned char> buf(32768);  // even: a block never splits an I/Q pair
        size_t have = 0;
        while (running_) {
            ssize_t r = recv(fd_, &buf[have], buf.size() - have, 0);
            if (r < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) continue;  // (quiet: wait on)
            if (r <= 0) break;
            have += static_cast<size_t>(r);
            if (have == buf.size()) {
                queue_.push(&buf[0], have);
                have = 0;
            }
        }
        running_ = false;
    }

    std::string hostPort_;
    int fd_;
    std::atomic<bool> running_;
    std::thread thread_;
    std::mutex sendMutex_;
    double rate_, center_;
    unsigned tuner_ = 0;
    unsigned gains_;
    double maxHz_, minRate_, maxRate_;
};

// ---------------------------------------------------------- SdrConnectSource --

// An SDRplay RSP through SDRconnect (libtuiradio-sdrconnect): the full IQ
// stream, converted to the u8 samples every other source gives.
class SdrConnectSource : public Source {
public:
    // Reopened by the Radio like every receiver (every 5 s, Radio::watchLoop);
    // the client's own reconnection is off so there is one mechanism, one
    // interval, one status line for all of them.
    explicit SdrConnectSource(const std::string& address) : address_(address), rate_(2048000), center_(100e6) {
        client_.setAutoReconnect(false);
    }
    std::string lastError() const {
        return client_.isConnected() ? std::string() : "lost the connection to SDRconnect at " + printable(address_, false, 80);
    }
    ~SdrConnectSource() { stop(); }
    bool start(std::string& error) {
        if (!client_.connect(address_, error)) {
            error = "SDRconnect: " + error + " (is SDRconnect running there with its WebSocket API on?)";
            return false;
        }
        client_.setSampleRate(rate_);
        client_.setFrequency(center_);
        if (!client_.startDevice(error)) return false;
        SampleQueue* q = &queue_;
        std::vector<std::uint8_t>* buf = &u8_;
        return client_.startIq([q, buf](const std::complex<float>* iq, std::size_t n) {
            if (n == 0) return;
            buf->resize(n * 2);
            sdrc::Client::toU8(iq, n, &(*buf)[0]);
            // In blocks of 64 kB, as the other sources: the queue holds a bounded
            // number of blocks, so the peer's message size never sets its memory.
            const std::size_t kBlock = 65536;
            for (std::size_t at = 0; at < buf->size(); at += kBlock)
                q->push(&(*buf)[at], std::min(kBlock, buf->size() - at));
        }, error);
    }
    void stop() {
        client_.stop();
        client_.disconnect();
    }
    std::string name() const {
        const std::string dev = client_.device();  // (the peer's text)
        return "SDRconnect " + printable(dev.empty() ? address_ : dev, false, 80);
    }
    double sampleRate() const { return rate_; }
    bool setSampleRate(double hz) {
        rate_ = hz;
        queue_.clear();
        return client_.setSampleRate(hz);
    }
    double centerFrequency() const { return center_; }
    bool setCenterFrequency(double hz) {
        center_ = hz;
        queue_.clear();
        return client_.setFrequency(hz);
    }
    bool setGain(double dB) { return isAutoGain(dB) ? client_.setGainAuto() : client_.setGainFraction(std::max(0.0, dB) / 49.6); }
    std::vector<double> gains() const {
        std::vector<double> g;
        for (int i = 0; i <= 31; ++i) g.push_back(i * 49.6 / 31);
        return g;
    }

private:
    std::string address_;
    sdrc::Client client_;
    double rate_, center_;
    std::vector<std::uint8_t> u8_;  // conversion buffer (client thread only)
};

// ---------------------------------------------- paced sources (file, demo) --

// Base for sources that make their own samples: a thread that delivers
// rate * 2 bytes per second of wall-clock time, in ~8 ms blocks.
class PacedSource : public Source {
public:
    PacedSource(double rate, double center) : rate_(rate > 0 ? rate : 2048000), center_(center), running_(false), realTime_(true) {
        queue_.setMaxBlocks(depth(rate_));
    }
    // false: as fast as the Radio takes the blocks (a few queued at most),
    // not at the sample rate (tests: decoders at 20 MS/s on any computer).
    void setRealTime(bool on) { realTime_ = on; }
    ~PacedSource() { stopThread(); }

    void stop() { stopThread(); }
    double sampleRate() const { return rate_; }
    bool setSampleRate(double hz) {
        if (!(hz > 0) || !std::isfinite(hz)) return false;
        rate_ = hz;
        queue_.clear();
        queue_.setMaxBlocks(depth(hz));
        return true;
    }
    // The queue: about half a second of 16384-sample blocks whatever the
    // rate (64 at 2.048 MS/s; at 20 MS/s 64 would be 52 ms, and any hiccup
    // of the DSP thread longer than that lost samples).
    static std::size_t depth(double hz) { return std::max<std::size_t>(64, static_cast<std::size_t>(std::ceil(0.5 * hz / 16384))); }
    double centerFrequency() const { return center_; }
    bool setCenterFrequency(double hz) {
        center_ = hz;
        queue_.clear();
        centerChanged(hz);
        return true;
    }
    bool setGain(double) { return true; }
    std::vector<double> gains() const { return std::vector<double>(); }

protected:
    virtual void produce(std::size_t samples, std::vector<std::uint8_t>& bytes) = 0;
    virtual void centerChanged(double) {}

    bool startThread() {
        running_ = true;
        thread_ = std::thread(&PacedSource::loop, this);
        return true;
    }
    void stopThread() {
        running_ = false;
        if (thread_.joinable()) thread_.join();
    }

    // (atomic: set by the interface thread, read by the source's thread)
    std::atomic<double> rate_, center_;

private:
    void loop() {
        typedef std::chrono::steady_clock Clock;
        Clock::time_point begin = Clock::now();
        double sent = 0;  // samples delivered since begin
        std::vector<std::uint8_t> bytes;
        while (running_) {
            if (!realTime_) {
                if (queue_.size() >= 4) {
                    std::this_thread::sleep_for(std::chrono::microseconds(200));
                    continue;
                }
                produce(16384, bytes);
                queue_.push(&bytes[0], bytes.size());
                continue;
            }
            const double rate = rate_;
            double elapsed = std::chrono::duration<double>(Clock::now() - begin).count();
            double due = elapsed * rate - sent;
            if (due < 8192) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                continue;
            }
            if (due > rate) {  // fell far behind (suspend, debugger): skip ahead
                sent = elapsed * rate - 16384;
                continue;
            }
            std::size_t n = 16384;
            produce(n, bytes);
            queue_.push(&bytes[0], bytes.size());
            sent += n;
        }
    }

    std::atomic<bool> running_, realTime_;
    std::thread thread_;
};

class FileSource : public PacedSource {
public:
    bool reconnectable() const { return false; }
    FileSource(const std::string& path, double rate, double center)
        : PacedSource(rate, center), path_(path), file_(0), usable_(0), pos_(0) {}
    ~FileSource() {
        stopThread();
        if (file_) std::fclose(file_);
    }
    bool start(std::string& error) {
        file_ = std::fopen(path_.c_str(), "rb");
        if (!file_) {
            error = "cannot open " + path_ + ": " + std::strerror(errno);
            return false;
        }
        fcntl(fileno(file_), F_SETFD, FD_CLOEXEC);
        // A regular file of whole I/Q pairs: an odd last byte is left out, so
        // looping never swaps I and Q; a directory or an empty file is
        // refused.  (A FIFO or device is read as a stream, without looping.)
        struct stat st;
        bool regular = fstat(fileno(file_), &st) == 0 && S_ISREG(st.st_mode);
        if (!regular && (fstat(fileno(file_), &st) != 0 || S_ISDIR(st.st_mode))) st.st_size = 0;
        else if (!regular) st.st_size = 2;
        if (st.st_size < 2) {
            error = path_ + ": not an IQ recording (a file of unsigned 8-bit I/Q pairs)";
            std::fclose(file_);
            file_ = 0;
            return false;
        }
        usable_ = regular ? static_cast<unsigned long long>(st.st_size) & ~1ull : ~0ull;
        pos_ = 0;
        return startThread();
    }
    std::string name() const { return "file " + path_.substr(path_.find_last_of('/') == std::string::npos ? 0 : path_.find_last_of('/') + 1); }
    bool tunable() const { return false; }
    bool setCenterFrequency(double) { return false; }  // a recording stays where it was made

protected:
    void produce(std::size_t samples, std::vector<std::uint8_t>& bytes) {
        bytes.resize(samples * 2);
        size_t got = 0;
        for (int pass = 0; pass < 2 && got < bytes.size(); ++pass) {  // to the end, then from the start (loop)
            if (pos_ >= usable_) {
                std::rewind(file_);
                pos_ = 0;
            }
            size_t want = static_cast<size_t>(std::min<unsigned long long>(bytes.size() - got, usable_ - pos_));
            size_t n = std::fread(&bytes[got], 1, want, file_);
            got += n;
            pos_ += n;
            if (n < want) pos_ = usable_;  // (shorter than it was: start again next time)
        }
        if (got < bytes.size()) std::fill(bytes.begin() + static_cast<long>(got), bytes.end(), 127);
    }

private:
    std::string path_;
    FILE* file_;
    unsigned long long usable_, pos_;  // bytes of whole pairs; read position
};

// The decoder stations of the demo band, where the browser version's demo
// puts them (signal frequencies; each is sent as USB audio with its tones
// at the usual audio centre, so the decoder modes find them on the dial).
void addDecoderStations(dsp::DemoSource& demo) {
    const double r = 12000;  // audio rate of the generated programmes
    // VARA HF on 40 m (dial 7.105 MHz, the signal centred 1.5 kHz above):
    // a real recording of three stations' beacons (vara-by-ear's sample),
    // when it is with the program.
    {
        const std::string path = dec::vara::dataFile("sample.flac");
        audio::Recording rec;
        std::string error;
        if (!path.empty() && audio::readAudioFile(path, rec, error) && rec.rate > 0) {
            std::vector<float> v = rec.channel(0);
            v.insert(v.end(), static_cast<std::size_t>(rec.rate * 3), 0.0f);
            // (quiet: the recording's own receiver noise then sits under the band's, and its 3 kHz passband does
            //  not show as a block of its own; the frames stand 5-15 dB above the band, as off air)
            demo.addAudioStation(7105000, v, rec.rate, -50, dsp::Mode::USB, "VARA HF");
        }
    }
    using namespace dec::enc;
    // RTTY: weather-style 50 Bd / 450 Hz and amateur 45.45 Bd / 170 Hz.
    std::vector<float> a = rttyAudio("\nWEATHER BULLETIN TUIRADIO MET 1200 UTC WIND SW 4 TO 5 SEA MODERATE VIS GOOD\n", 50, 450, 1500, r);
    append(a, silence(2, r));
    demo.addAudioStation(7355000 - 1500, a, r, -38, dsp::Mode::USB, "RTTY 50/450");
    a = rttyAudio("\nCQ CQ CQ DE TUIRADIO TUIRADIO PSE K\n", 45.45, 170, 1500, r);
    append(a, silence(3, r));
    demo.addAudioStation(7312000 - 1500, a, r, -40, dsp::Mode::USB, "RTTY 45/170");
    // CW 20 WPM (tone 700 Hz above the carrier).
    a = cwAudio("CQ CQ DE TUIRADIO TUIRADIO K", 20, 700, r, 0.5, 0.5, 3.0);
    demo.addAudioStation(7275000 - 700, a, r, -40, dsp::Mode::CW, "CW 20 WPM");
    // NAVTEX 518 kHz (real phasing length, so the decoder catches ZCZC).
    a = navtexAudio("ZCZC SA23\nNITON NAVTEX DEMO\nGALE WARNING SOLE FITZROY SOUTHWEST GALE 8 EXPECTED\nNNNN\n", r, 1500);
    append(a, silence(5, r));
    demo.addAudioStation(518000 - 1500, a, r, -36, dsp::Mode::USB, "NAVTEX 518");
    // DSC 8414.5 kHz: a safety call, then a distress call.
    std::vector<int> bits = dscBits(dscAllShipsFields(108, "232123456"));
    for (int i = 0; i < 300; ++i) bits.push_back(i & 1);  // dot pattern between calls
    std::vector<int> distress = dscBits(dscDistressFields("244567890", 105));
    bits.insert(bits.end(), distress.begin(), distress.end());
    a = dscAudio(bits, r, 1500);
    append(a, silence(6, r));
    demo.addAudioStation(8414500 - 1500, a, r, -38, dsp::Mode::USB, "DSC 8414.5");
    // PSK31, PSK63 and Feld Hell (tone at 1000 Hz).
    a.clear();
    dec::synthPsk("CQ CQ CQ de TUIRADIO TUIRADIO pse k\n", 31.25, r, a);
    append(a, silence(3, r));
    demo.addAudioStation(14071000 - 1000, a, r, -40, dsp::Mode::USB, "PSK31");
    a.clear();
    dec::synthPsk("TUIRADIO PSK63 test: the quick brown fox jumps over the lazy dog\n", 62.5, r, a);
    append(a, silence(3, r));
    demo.addAudioStation(7042500 - 1000, a, r, -40, dsp::Mode::USB, "PSK63");
    // Emergency (D61): PSK125 on the 20 m centre of activity, a short
    // ICS-213 wrapped as flmsg wraps it (the emergency panel saves it).
    a.clear();
    dec::synthPsk("CQ EMCOMM de TUIRADIO\n" +
                      app::emergency::wrap("ics213-demo.k2s", "<flmsg>4.0.20\n<ics213>\n:inc:FLOOD\n:to:EOC\n:fm:SHELTER 3\n:sb:WATER\n:mg:NEED 200 L WATER AT SCHOOL\n") +
                      "\n",
                  125, r, a);
    append(a, silence(3, r));
    demo.addAudioStation(14300000, a, r, -40, dsp::Mode::USB, "PSK125 EMCOMM");
    a.clear();
    dec::synthHell("TUIRADIO HELL 73", r, a);
    append(a, silence(2, r));
    demo.addAudioStation(14063500 - 1000, a, r, -38, dsp::Mode::USB, "HELL");

    // Phase 3. Weather fax on 7880 kHz (dial 1.9 kHz below): a test chart.
    {
        std::vector<unsigned char> grey;
        dec::testChartGrey(dec::faxWidth, 200, grey);
        a.clear();
        dec::synthFax(grey, dec::faxWidth, 200, r, a);
        append(a, silence(10, r));
        demo.addAudioStation(7880000 - 1900, a, r, -36, dsp::Mode::USB, "FAX 120 LPM");
    }
    // SSTV on 14.230 MHz (USB, dial on the frequency): Martin M1 test card.
    {
        std::vector<unsigned char> rgb;
        dec::testCardRgb(320, 256, rgb);
        a.clear();
        dec::synthSstv(44, rgb, r, a);
        append(a, silence(8, r));
        demo.addAudioStation(14230000, a, r, -38, dsp::Mode::USB, "SSTV Martin M1");
    }
    // APRS on 144.800 MHz (NFM, 1200 Bd): the browser demo's packets.
    {
        std::vector<dec::AprsSample> packets = dec::aprsDemoPackets();
        a.clear();
        for (size_t i = 0; i < packets.size(); ++i) {
            dec::synthAx25(dec::ax25UiFrame(packets[i].source, packets[i].destination, packets[i].path, packets[i].info), r, a);
            append(a, silence(1.5, r));
        }
        demo.addAudioStation(144800000, a, r, -40, dsp::Mode::NFM, "APRS");
    }
    // Phase 4. ACARS on 131.550 MHz (AM, bursts under a carrier gate).
    {
        std::vector<float> audio, gate;
        dec::acarsDemoLoop(r, audio, gate);
        std::vector<float> env(audio.size());
        for (size_t i = 0; i < env.size(); ++i) env[i] = (i < gate.size() ? gate[i] : 0.0f) * (1.0f + 0.8f * audio[i]);
        demo.addAudioStation(131550000, env, r, -36, dsp::Mode::AM, "ACARS");
    }
    // VDL2 bursts on 136.975, 136.675 and 136.775 MHz (30 s loop).
    {
        const double br = 105000;  // 10 samples a symbol
        std::vector<dec::Vdl2DemoBurst> plan = dec::vdl2DemoBursts();
        std::map<double, std::vector<dsp::DemoSource::Burst> > byChannel;
        for (size_t i = 0; i < plan.size(); ++i) {
            dsp::DemoSource::Burst b;
            b.at = plan[i].at;
            std::vector<std::complex<float> > iq;
            dec::vdl2Modulate(dec::vdl2BurstSymbols(plan[i].frames), br, 0, 1.0, iq);
            b.iq.assign(iq.begin(), iq.end());
            byChannel[plan[i].freqHz].push_back(b);
        }
        for (std::map<double, std::vector<dsp::DemoSource::Burst> >::iterator c = byChannel.begin(); c != byChannel.end(); ++c)
            demo.addBurstStation(c->first, c->second, br, 30, -36, "VDL2");
    }
    // AIS on both channels (161.975 / 162.025 MHz): the Liverpool Bay
    // cycle, 30 s, as GMSK bursts.
    {
        const double br = 96000;
        std::vector<dec::AisDemoBurst> plan = dec::aisDemoPlan();
        std::vector<dsp::DemoSource::Burst> a, b;
        for (size_t i = 0; i < plan.size(); ++i) {
            std::vector<std::complex<float> > iq(static_cast<size_t>(plan[i].burst.seconds() * br) + 2);
            dec::aisAddBurst(&iq[0], iq.size(), br, 0.0, 0.0, 1.0, plan[i].burst);
            dsp::DemoSource::Burst burst;
            burst.at = plan[i].t;
            burst.iq.assign(iq.begin(), iq.end());
            (plan[i].channel == 'A' ? a : b).push_back(burst);
        }
        demo.addBurstStation(dec::kAisChannelA, a, br, 30, -40, "AIS A");
        demo.addBurstStation(dec::kAisChannelB, b, br, 30, -40, "AIS B");
    }
    // ADS-B on 1090 MHz: six aircraft around Schiphol (dec::enc::adsbDemoTraffic),
    // a minute of their squitters and replies as 1 us pulses, looped.
    {
        const double br = 4e6;
        const std::vector<dec::enc::ModeSBurst> air = dec::enc::adsbDemoTraffic(0, 60, 7);
        std::vector<dsp::DemoSource::Burst> bursts;
        for (size_t i = 0; i < air.size(); ++i) {
            std::vector<dec::enc::ModeSBurst> one(1, air[i]);
            one[0].start = 2e-6;
            const std::vector<std::complex<float> > iq = dec::enc::modesIq(one, br, 2e-6 + (8 + air[i].frame.size() * 8 + 2) * 1e-6, 0, 1);
            dsp::DemoSource::Burst b;
            b.at = air[i].start - 2e-6;
            b.iq.assign(iq.begin(), iq.end());
            bursts.push_back(b);
        }
        demo.addWidebandBurstStation(dec::kAdsbFrequency, bursts, br, 60, -6, "ADS-B");
    }
    // SpeedX on 20 m (14.110 MHz, USB): a conversation made by SpeedX's own link
    // engines (CALL, ACCEPT, data both ways with an APRS frame inside, ACKs, a
    // broadcast, BYE), looped.
    {
        const std::vector<unsigned char> aprs = dec::ax25UiFrame("N0TUI-9", "APRS", std::vector<std::string>(1, "WIDE2-1"),
                                                                 "!5218.60N/00445.60E-SpeedX demo station");
        const std::string hello = "Hello from the TUIRadio demo over SpeedX", reply = "73 from N1TUI", cq = "CQ SPEEDX DE N0TUI";
        std::vector<std::vector<std::uint8_t> > ab, ba;
        ab.push_back(std::vector<std::uint8_t>(aprs.begin(), aprs.end()));
        ab.push_back(std::vector<std::uint8_t>(hello.begin(), hello.end()));
        ba.push_back(std::vector<std::uint8_t>(reply.begin(), reply.end()));
        dec::SpeedxConversation c = dec::speedxConversation("N0TUI", "N1TUI", ab, ba, std::vector<std::uint8_t>(cq.begin(), cq.end()), 8, 5, false);
        c.audio.resize(c.audio.size() + 20 * 48000, 0.0f);  // (a quiet channel between: SpeedX's receiver needs the time, spec P43)
        demo.addAudioStation(14110000, c.audio, 48000, -30, dsp::Mode::USB, "SpeedX");
    }
    // WSPR on the 20 m dial (14.0956 MHz): the demo stations every even
    // minute, locked to the clock (the 4-minute buffer starts on an even
    // minute, so its loop stays in step with the slots).
    {
        timeval tv;
        gettimeofday(&tv, 0);
        const double t0 = std::floor(tv.tv_sec / 120.0) * 120.0, wr = 12000;
        std::vector<float> air(static_cast<size_t>(240 * wr), 0.0f);
        std::vector<dec::enc::WsprStation> st = dec::enc::demoWsprStations();
        for (size_t k = 0; k < st.size(); ++k) {
            std::vector<float> tx = dec::enc::wsprTransmission(st[k], wr);
            // Transmissions start 1 s into the slot.
            for (int slot = 0; slot < 2; ++slot) {
                const size_t at = static_cast<size_t>((slot * 120 + 1) * wr);
                for (size_t i = 0; i < tx.size() && at + i < air.size(); ++i) air[at + i] += tx[i];
            }
        }
        demo.addAudioStation(14095600, air, wr, -50, dsp::Mode::USB, "WSPR", t0);
    }
    // FT8 on the 20 m dial (14.074 MHz) and FT4 (14.080 MHz): a QSO or two
    // and some CQs, slot by slot, locked to the clock (the loops start on a
    // whole minute, so they stay in step with the slots).
    {
        timeval tv;
        gettimeofday(&tv, 0);
        const double t0 = std::floor(tv.tv_sec / 60.0) * 60.0, fr = 12000;
        struct Tx {
            int slot;
            const char* text;
            double f0, amp;
        };
        const Tx ft8[] = {
            {0, "CQ G4OGR IO91", 820, 0.5},  {0, "CQ DL1OGS JO62", 1410, 0.25}, {0, "CQ EA8OGR IL18", 2150, 0.1},
            {1, "G4OGR K1OGS FN42", 860, 0.15}, {1, "CQ VK2OGS QF56", 1720, 0.06},
            {2, "K1OGS G4OGR -12", 820, 0.5},  {2, "DL1OGS PA3OGR JO21", 1410, 0.2},
            {3, "G4OGR K1OGS R-08", 860, 0.15}, {3, "PA3OGR DL1OGS -05", 1450, 0.25}, {3, "CQ JA1OGR PM95", 2400, 0.04},
        };
        std::vector<float> air(static_cast<size_t>(60 * fr), 0.0f);
        for (size_t i = 0; i < sizeof(ft8) / sizeof(ft8[0]); ++i) {
            std::vector<float> tx;
            if (!dec::ftx::synthesizeFt8(ft8[i].text, ft8[i].f0, fr, ft8[i].amp, tx)) continue;
            const size_t at = static_cast<size_t>((ft8[i].slot * 15 + 0.5) * fr);  // 0.5 s into the slot
            for (size_t k = 0; k < tx.size() && at + k < air.size(); ++k) air[at + k] += tx[k];
        }
        demo.addAudioStation(14074000, air, fr, -46, dsp::Mode::USB, "FT8", t0);

        const Tx ft4[] = {
            {0, "CQ TEST G4OGR IO91", 900, 0.4}, {1, "G4OGR SP9OGS 599 0012", 1300, 0.2},
            {2, "SP9OGS G4OGR R 599 0451", 900, 0.4}, {3, "CQ TEST OH2OGR KP20", 1900, 0.15},
        };
        std::vector<float> air4(static_cast<size_t>(30 * fr), 0.0f);
        for (size_t i = 0; i < sizeof(ft4) / sizeof(ft4[0]); ++i) {
            std::vector<float> tx;
            if (!dec::ftx::synthesizeFt4(ft4[i].text, ft4[i].f0, fr, ft4[i].amp, tx)) continue;
            const size_t at = static_cast<size_t>((ft4[i].slot * 7.5 + 0.5) * fr);
            for (size_t k = 0; k < tx.size() && at + k < air4.size(); ++k) air4[at + k] += tx[k];
        }
        demo.addAudioStation(14080000, air4, fr, -46, dsp::Mode::USB, "FT4", t0);
    }
    // DRM on 25 m (11.700 MHz "TUIRadio", AAC with text, a slide and
    // Journaline; 11.750 MHz "TUIRadio X", xHE-AAC: no sound yet): the
    // browser version's demo loops, 48 kS/s IQ with DRM's k=0 at 0 Hz.
    for (int which = 0; which < 2; ++which) {
        std::vector<std::complex<float> > iq;
        if (!dec::drmSignal(dec::drmDemoStation(which), iq) || iq.empty()) continue;
        dsp::DemoSource::Burst b;
        b.at = 0;
        b.iq.assign(iq.begin(), iq.end());
        demo.addBurstStation(dec::drmDemoStationHz(which), std::vector<dsp::DemoSource::Burst>(1, b), 48000,
                             iq.size() / 48000.0, -30, which ? "DRM xHE" : "DRM");
    }
    // Time stations, locked to the computer's clock: their code starts at
    // `now` and every (re)build plays the sample for the present moment
    // (5 minutes, then the code repeats and no longer matches the clock).
    {
        timeval tv;
        gettimeofday(&tv, 0);
        const double now = tv.tv_sec + tv.tv_usec * 1e-6, tr = 8000;
        demo.addAudioStation(7850000 - 1000, dec::enc::timeSignalAudio(dec::TimeStation::Chu, now, 300, tr), tr, -34,
                             dsp::Mode::USB, "CHU", now);
        demo.addAudioStation(10000000 - 1000, dec::enc::timeSignalAudio(dec::TimeStation::Wwv, now, 300, tr), tr, -34,
                             dsp::Mode::USB, "WWV", now);
    }
}

class DemoSourceImpl : public PacedSource {
public:
    bool reconnectable() const { return false; }
    DemoSourceImpl(double rate, double center) : PacedSource(rate, center), demo_(rate, center), stickHz_(center), dabPhase_(0) {
        // Fast rates: about one helper thread per 5 MS/s (a HackRF's 20 MS/s
        // has ~50 stations in view), leaving cores for the receiver.
        const int cores = static_cast<int>(std::thread::hardware_concurrency());
        demo_.setWorkers(std::max(0, std::min(static_cast<int>(std::ceil(rate / 5e6)) - 1, cores - 2)));
    }
    ~DemoSourceImpl() { stopThread(); }
    std::string deviceId() const { return "demo"; }
    bool start(std::string&) {
        // Built now, just before the first sample: the time stations' code
        // then starts at the computer's present time.
        addDecoderStations(demo_);
        demo_.keepClear(tvHz() - 3e6, tvHz() + 3e6);  // the TV channel holds only TV
        return startThread();
    }
    std::string name() const { return "demo (simulated stations)"; }
    bool setSampleRate(double) { return false; }  // the demo runs at one rate

protected:
    void produce(std::size_t samples, std::vector<std::uint8_t>& bytes) {
        std::lock_guard<std::mutex> lock(mutex_);
        demo_.generate(samples, bytes);
        addDab(samples, bytes);
        addTv(samples, bytes);
    }
    void centerChanged(double hz) {
        std::lock_guard<std::mutex> lock(mutex_);
        demo_.setCenter(hz);
        stickHz_ = hz;
    }

private:
    // DAB: the browser version's demo multiplex ("TUIRadio DAB": a DAB+ and
    // an MP2 station, text, slides, logos) on 12A, 223.936 MHz.  Made only
    // while the stick has it in view (it is 1.5 MHz wide, made on the fly at
    // 2.048 MS/s, about 2 % of a core), resampled to the stick's rate when
    // that is another (a HackRF's 20 MS/s: DAB works at any rate) and mixed
    // in at the stick's offset.
    static double dabHz() { return 223936e3; }
    void addDab(std::size_t samples, std::vector<std::uint8_t>& bytes) {
        const double off = dabHz() - stickHz_, fs = sampleRate(), base = dec::DabDemoMultiplex::sampleRate();
        if (std::fabs(off) > std::max(300e3, fs / 2 - 800e3)) {
            dab_.reset();
            dabPhase_ = 0;
            return;
        }
        const bool direct = std::fabs(fs - base) < 1;
        if (!dab_) {
            dab_.reset(new dec::DabDemoMultiplex());
            dabFifo_.clear();
            dabAt_ = 0;
            if (!direct) dabResample_.setup(base, fs, 0.78e6, 1.0e6, 60);
        }
        // Enough samples at the stick's rate in the queue.
        while (dabFifo_.size() - dabAt_ < samples) {
            const std::size_t m = direct ? samples : 4096;
            dabBuf_.resize(m);
            dab_->generate(&dabBuf_[0], m);
            if (direct) {
                dabFifo_.insert(dabFifo_.end(), dabBuf_.begin(), dabBuf_.end());
                continue;
            }
            dabRe_.resize(m);
            dabIm_.resize(m);
            for (std::size_t i = 0; i < m; ++i) {
                dabRe_[i] = dabBuf_[i].real();
                dabIm_[i] = dabBuf_[i].imag();
            }
            dabORe_.resize(dabResample_.maxOutput(m) + 1);
            dabOIm_.resize(dabResample_.maxOutput(m) + 1);
            const std::size_t k = dabResample_.process(&dabRe_[0], &dabIm_[0], m, &dabORe_[0], &dabOIm_[0]);
            for (std::size_t i = 0; i < k; ++i) dabFifo_.push_back(std::complex<float>(dabORe_[i], dabOIm_[i]));
        }
        // Rotated to the offset (a recurrence, renormalised: no sin / cos per sample at 20 MS/s).
        const double step = 2 * 3.14159265358979 * off / fs, amp = 0.12 * 127.5;
        const double sc = std::cos(step), ss = std::sin(step);
        double c = std::cos(dabPhase_), sn = std::sin(dabPhase_);
        for (std::size_t i = 0; i < samples && 2 * i + 1 < bytes.size(); ++i) {
            const std::complex<float> v = dabFifo_[dabAt_ + i] * std::complex<float>(static_cast<float>(c), static_cast<float>(sn));
            const double t = c * sc - sn * ss;
            sn = c * ss + sn * sc;
            c = t;
            const double re = bytes[2 * i] + amp * v.real(), im = bytes[2 * i + 1] + amp * v.imag();
            bytes[2 * i] = static_cast<std::uint8_t>(std::max(0.0, std::min(255.0, re + 0.5)));
            bytes[2 * i + 1] = static_cast<std::uint8_t>(std::max(0.0, std::min(255.0, im + 0.5)));
        }
        dabPhase_ = std::atan2(sn, c);
        dabAt_ += samples;
        if (dabAt_ > 1 << 20) {  // drop what was used
            dabFifo_.erase(dabFifo_.begin(), dabFifo_.begin() + static_cast<long>(dabAt_));
            dabAt_ = 0;
        }
    }

    // ISDB-T: a one-seg station (dtv::IsdbtDemoStation: a test card with a
    // clock, the SI, no sound) on channel 14, 473.143 MHz.  Made only while
    // the stick has it in view (about 15 % of a core), started afresh when
    // it comes back into view.
    static double tvHz() { return 473e6 + 1e6 / 7; }
    void addTv(std::size_t samples, std::vector<std::uint8_t>& bytes) {
        const double off = tvHz() - stickHz_;
        if (std::fabs(off) > sampleRate() / 2 - 250e3) {
            tv_.reset();
            tvPhase_ = 0;
            return;
        }
        if (!tv_) {
            timeval now;
            gettimeofday(&now, 0);
            tv_.reset(new dtv::IsdbtDemoStation(sampleRate(), now.tv_sec));
        }
        tvBuf_.resize(samples);
        tv_->generate(&tvBuf_[0], samples);
        const double step = 2 * 3.14159265358979 * off / sampleRate(), amp = 0.1 * 127.5;
        for (std::size_t i = 0; i < samples && 2 * i + 1 < bytes.size(); ++i) {
            const std::complex<float> v = tvBuf_[i] * std::complex<float>(static_cast<float>(std::cos(tvPhase_)),
                                                                           static_cast<float>(std::sin(tvPhase_)));
            tvPhase_ += step;
            if (tvPhase_ > 3.14159265358979) tvPhase_ -= 2 * 3.14159265358979;
            if (tvPhase_ < -3.14159265358979) tvPhase_ += 2 * 3.14159265358979;
            const double re = bytes[2 * i] + amp * v.real(), im = bytes[2 * i + 1] + amp * v.imag();
            bytes[2 * i] = static_cast<std::uint8_t>(std::max(0.0, std::min(255.0, re + 0.5)));
            bytes[2 * i + 1] = static_cast<std::uint8_t>(std::max(0.0, std::min(255.0, im + 0.5)));
        }
    }

    std::mutex mutex_;
    dsp::DemoSource demo_;
    std::unique_ptr<dtv::IsdbtDemoStation> tv_;
    std::vector<std::complex<float> > tvBuf_;
    double tvPhase_ = 0;
    double stickHz_;
    std::unique_ptr<dec::DabDemoMultiplex> dab_;
    std::vector<std::complex<float> > dabBuf_, dabFifo_;
    std::size_t dabAt_ = 0;  // next unused sample in dabFifo_
    dsp::detail::Resampler dabResample_;
    std::vector<float> dabRe_, dabIm_, dabORe_, dabOIm_;
    double dabPhase_;
};

}  // namespace

// ----------------------------------------------------------------- HackRF --

class HackRfSource : public Source {
public:
    explicit HackRfSource(int index) : index_(index), rate_(2048000), center_(100e6) {}
    ~HackRfSource() { stop(); }

    bool start(std::string& error) {
        std::vector<usb::DeviceInfo> boards = hackrf::HackRf::find();
        if (index_ < 0 || index_ >= static_cast<int>(boards.size())) {
            error = boards.empty() ? std::string("no HackRF found") : "no HackRF number " + std::to_string(index_);
            return false;
        }
        info_ = boards[static_cast<size_t>(index_)];
        if (!rf_.open(info_)) {
            error = rf_.error();
            return false;
        }
        if (!rf_.setSampleRate(clampRate(rate_)) || !rf_.setCenterFrequency(clampHz(center_))) {
            error = rf_.error();
            rf_.close();
            return false;
        }
        rate_ = rf_.sampleRate();
        SampleQueue* q = &queue_;
        std::vector<std::uint8_t>* buf = &convert_;
        // Signed I/Q to the unsigned form the rest of the program uses
        // (one buffer: the stream thread is the only caller).
        if (!rf_.start(
                [q, buf](const std::int8_t* data, std::size_t n) {
                    if (buf->size() < n) buf->resize(n);
                    hackrf::HackRf::toUnsigned(data, &(*buf)[0], n);
                    q->push(&(*buf)[0], n);
                },
                32768, 16)) {
            error = rf_.error();
            rf_.close();
            return false;
        }
        return true;
    }
    void stop() {
        if (!rf_.isOpen()) return;
        rf_.stop();
        rf_.close();
    }
    std::string name() const {
        std::string n = rf_.boardName().empty() ? std::string("HackRF") : rf_.boardName();
        return n + (rf_.firmwareVersion().empty() ? std::string() : " (" + printable(rf_.firmwareVersion()) + ")");
    }
    double sampleRate() const { return rate_; }
    bool setSampleRate(double hz) {
        if (!(hz > 0 && hz < 1e9)) return false;
        rate_ = clampRate(hz);
        if (!rf_.isOpen()) return true;
        bool ok = rf_.setSampleRate(static_cast<std::uint32_t>(rate_));
        queue_.clear();
        return ok;
    }
    double centerFrequency() const { return rf_.isOpen() ? static_cast<double>(rf_.centerFrequency()) : center_; }
    bool setCenterFrequency(double hz) {
        if (!(hz > 0 && hz < 1e10)) return false;
        center_ = hz;
        if (!rf_.isOpen()) return true;
        bool ok = rf_.setCenterFrequency(clampHz(hz));
        queue_.clear();
        return ok;
    }
    bool setGain(double dB) { return isAutoGain(dB) ? rf_.setAutoGain() : rf_.setGain(std::max(0.0, dB)); }
    std::vector<double> gains() const { return rf_.gains(); }
    bool hasGainStages() const { return true; }
    bool setGainStages(const GainStages& g) { return rf_.setAmp(g.amp) && rf_.setLnaGain(g.lna) && rf_.setVgaGain(g.vga); }
    GainStages gainStages() const {
        GainStages g = {rf_.lnaGain(), rf_.vgaGain(), rf_.amp(), hackrf::HackRf::kAmpGain};
        return g;
    }
    GainStageLimits gainStageLimits() const {
        GainStageLimits l = {hackrf::HackRf::kMaxLnaGain, kLnaStepDb, hackrf::HackRf::kMaxVgaGain, kVgaStepDb, std::string(), std::string()};
        return l;
    }
    bool setBasebandFilter(double hz) {
        return hz >= 0 && hz < hackrf::HackRf::kMaxSampleRate * 2.0 && rf_.setBasebandFilter(static_cast<std::uint32_t>(hz));
    }
    std::vector<double> basebandFilters() const {
        const std::vector<std::uint32_t> f = hackrf::HackRf::basebandFilters();
        return std::vector<double>(f.begin(), f.end());
    }
    bool setPpm(double ppm) { return rf_.setFrequencyCorrection(ppm); }
    bool setBiasTee(bool on) { return rf_.setAntennaPower(on); }  // (the antenna port's 3.3 V)
    double maxFrequency() const { return static_cast<double>(hackrf::HackRf::kMaxFrequency); }
    std::string deviceId() const { return rf_.isOpen() ? kHackRfIdPrefix + info_.serial : std::string(); }
    std::string advice() const { return rf_.isOpen() ? rf_.firmwareAdvice() : std::string(); }
    double minSampleRate() const { return hackrf::HackRf::kMinSampleRate; }
    std::vector<RateRange> sampleRateRanges() const { return oneRange(hackrf::HackRf::kMinSampleRate, hackrf::HackRf::kMaxSampleRate); }
    std::string lastError() const { return rf_.error(); }

private:
    static const int kLnaStepDb = 8;  // the MAX2837's steps
    static const int kVgaStepDb = 2;
    static std::uint32_t clampRate(double hz) {
        return static_cast<std::uint32_t>(std::max<double>(hackrf::HackRf::kMinSampleRate,
                                                           std::min<double>(hackrf::HackRf::kMaxSampleRate, hz)));
    }
    static std::uint64_t clampHz(double hz) {
        return static_cast<std::uint64_t>(std::max<double>(hackrf::HackRf::kMinFrequency,
                                                           std::min<double>(hackrf::HackRf::kMaxFrequency, hz + 0.5)));
    }

    int index_;
    double rate_, center_;
    usb::DeviceInfo info_;
    hackrf::HackRf rf_;
    std::vector<std::uint8_t> convert_;
};

// ------------------------------------------------------------ MSi2500 --

// An MSi2500 / MSi001 board (MSI.SDR, SDRplay RSP1).  Its three stages are
// shown as the HackRF's: LNA (0 / 24 dB), "IF gain" (0-59 dB) for the VGA,
// "Mixer (+19 dB)" for the amplifier.  The board has no gain control of its
// own: "auto" is ours, a thread that looks at the level four times a
// second and moves the total gain (down 6 dB at once when it clips, 2 dB
// at a time towards -30 dBFS otherwise).
class MsiSource : public Source {
public:
    explicit MsiSource(int index)
        : index_(index), rate_(2048000), center_(100e6), auto_(false), stopAgc_(false), peak_(0), sumSq_(0), count_(0) {}
    ~MsiSource() { stop(); }

    bool start(std::string& error) {
        std::vector<usb::DeviceInfo> boards = msisdr::MsiSdr::find();
        if (index_ < 0 || index_ >= static_cast<int>(boards.size())) {
            error = boards.empty() ? std::string("no MSi2500 board found") : "no MSi2500 board number " + std::to_string(index_);
            return false;
        }
        info_ = boards[static_cast<size_t>(index_)];
        if (!rf_.open(info_)) {
            error = rf_.error();
            return false;
        }
        if (!rf_.setSampleRate(clampRate(rate_)) || !rf_.setCenterFrequency(clampHz(center_))) {
            error = rf_.error();
            rf_.close();
            return false;
        }
        rate_ = rf_.sampleRate();
        SampleQueue* q = &queue_;
        std::vector<std::uint8_t>* buf = &convert_;
        MsiSource* self = this;
        if (!rf_.start([q, buf, self](const std::int16_t* iq, std::size_t n) {
                if (buf->size() < 2 * n) buf->resize(2 * n);
                msisdr::MsiSdr::toUnsigned(iq, &(*buf)[0], 2 * n);
                q->push(&(*buf)[0], 2 * n);
                self->measure(iq, 2 * n);
            })) {
            error = rf_.error();
            rf_.close();
            return false;
        }
        stopAgc_.store(false);
        agc_ = std::thread(&MsiSource::agcLoop, this);
        return true;
    }
    void stop() {
        stopAgc_.store(true);
        if (agc_.joinable()) agc_.join();
        if (!rf_.isOpen()) return;
        rf_.stop();
        rf_.close();
    }
    std::string name() const { return rf_.boardName(); }
    double sampleRate() const { return rate_; }
    bool setSampleRate(double hz) {
        if (!(hz > 0 && hz < 1e9)) return false;
        rate_ = clampRate(hz);
        if (!rf_.isOpen()) return true;
        bool ok = rf_.setSampleRate(static_cast<std::uint32_t>(rate_));
        queue_.clear();
        return ok;
    }
    double centerFrequency() const { return rf_.isOpen() ? static_cast<double>(rf_.centerFrequency()) : center_; }
    bool setCenterFrequency(double hz) {
        if (!(hz > 0 && hz < 1e10)) return false;
        center_ = hz;
        if (!rf_.isOpen()) return true;
        bool ok = rf_.setCenterFrequency(clampHz(hz));
        queue_.clear();
        return ok;
    }
    bool setGain(double dB) {
        auto_.store(isAutoGain(dB));
        if (isAutoGain(dB)) return true;  // (the thread takes it from here)
        return rf_.setGain(std::max(0.0, dB));
    }
    std::vector<double> gains() const { return rf_.gains(); }
    bool hasGainStages() const { return true; }
    bool setGainStages(const GainStages& g) {
        auto_.store(false);
        return rf_.setLnaGain(g.lna >= msisdr::MsiSdr::kLnaGain / 2) && rf_.setMixerGain(g.amp) &&
               rf_.setIfGain(std::max(0, std::min(msisdr::MsiSdr::kMaxIfGain, g.vga)));
    }
    GainStages gainStages() const {
        GainStages g = {rf_.lnaGain() ? msisdr::MsiSdr::kLnaGain : 0, rf_.ifGain(), rf_.mixerGain(),
                        msisdr::MsiSdr::kMixerGain};
        return g;
    }
    GainStageLimits gainStageLimits() const {
        GainStageLimits l = {msisdr::MsiSdr::kLnaGain, msisdr::MsiSdr::kLnaGain, msisdr::MsiSdr::kMaxIfGain, 1,
                             "IF gain", "Mixer (+19 dB)"};
        return l;
    }
    bool setBasebandFilter(double hz) { return hz >= 0 && hz < 1e8 && rf_.setBasebandFilter(static_cast<std::uint32_t>(hz)); }
    std::vector<double> basebandFilters() const {
        const std::vector<std::uint32_t> f = msisdr::MsiSdr::basebandFilters();
        return std::vector<double>(f.begin(), f.end());
    }
    bool setPpm(double ppm) { return rf_.setFrequencyCorrection(ppm); }
    double maxFrequency() const { return static_cast<double>(msisdr::MsiSdr::kMaxFrequency); }
    std::string deviceId() const {
        return rf_.isOpen() ? kMsiIdPrefix + (info_.serial.empty() ? info_.path : info_.serial) : std::string();
    }
    double minSampleRate() const { return msisdr::MsiSdr::kMinSampleRate; }
    std::vector<RateRange> sampleRateRanges() const { return oneRange(msisdr::MsiSdr::kMinSampleRate, msisdr::MsiSdr::kMaxSampleRate); }
    std::string lastError() const { return rf_.error(); }

private:
    static std::uint32_t clampRate(double hz) {
        return static_cast<std::uint32_t>(std::max<double>(msisdr::MsiSdr::kMinSampleRate,
                                                           std::min<double>(msisdr::MsiSdr::kMaxSampleRate, hz)));
    }
    static std::uint64_t clampHz(double hz) {
        return static_cast<std::uint64_t>(std::max<double>(msisdr::MsiSdr::kMinFrequency,
                                                           std::min<double>(msisdr::MsiSdr::kMaxFrequency, hz + 0.5)));
    }
    // On the USB thread: the level since the gain thread last looked.
    void measure(const std::int16_t* v, std::size_t n) {
        if (!auto_.load()) return;
        int p = 0;
        double s = 0;
        for (std::size_t i = 0; i < n; i += 4) {
            p = std::max(p, std::abs(static_cast<int>(v[i])));
            s += static_cast<double>(v[i]) * v[i];
        }
        std::lock_guard<std::mutex> lock(levelMutex_);
        peak_ = std::max(peak_, p);
        sumSq_ += s;
        count_ += (n + 3) / 4;
    }
    void agcLoop() {
        while (!stopAgc_.load()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
            if (!auto_.load()) continue;
            int peak;
            double rms;
            {
                std::lock_guard<std::mutex> lock(levelMutex_);
                peak = peak_;
                rms = count_ ? std::sqrt(sumSq_ / count_) : 0;
                peak_ = 0, sumSq_ = 0, count_ = 0;
            }
            if (rms <= 0) continue;
            const double dbfs = 20 * std::log10(rms / 32768.0);
            const int gain = rf_.currentGain();
            int want = gain;
            if (peak > 30000) want = gain - 6;  // clipping: back off at once
            else if (dbfs < -33) want = gain + 2;
            else if (dbfs > -27) want = gain - 2;
            want = std::max(0, std::min(msisdr::MsiSdr::kLnaGain + msisdr::MsiSdr::kMixerGain + msisdr::MsiSdr::kMaxIfGain, want));
            if (want != gain && auto_.load()) rf_.setGain(want);
        }
    }

    int index_;
    double rate_, center_;
    usb::DeviceInfo info_;
    msisdr::MsiSdr rf_;
    std::vector<std::uint8_t> convert_;
    std::atomic<bool> auto_, stopAgc_;
    std::thread agc_;
    std::mutex levelMutex_;
    int peak_;
    double sumSq_;
    std::size_t count_;
};

std::unique_ptr<Source> makeRtlSource(int index) { return std::unique_ptr<Source>(new RtlSource(index)); }
std::unique_ptr<Source> makeHackRfSource(int index) { return std::unique_ptr<Source>(new HackRfSource(index)); }
std::unique_ptr<Source> makeMsiSource(int index) { return std::unique_ptr<Source>(new MsiSource(index)); }
std::vector<double> sampleRateChoices(const std::string& id, double current, const std::vector<Source::RateRange>& ranges) {
    static const double kRtl[] = {250000, 1024000, 1536000, 1792000, 1920000, 2031746, 2048000, 2160000, 2400000, 2560000, 2880000, 3200000};
    static const double kHackRf[] = {2000000, 2031746, 2048000, 4000000, 8000000, 10000000, 12500000, 16000000, 20000000};
    // (14-bit samples up to 6 MS/s, 8-bit above)
    static const double kMsi[] = {1536000, 2000000, 2048000, 2400000, 3000000, 4000000, 5000000, 6000000, 8000000, 10000000};
    // A network receiver whose server told its range (D53): the ladder inside it.
    static const double kLadder[] = {500000,  1000000, 1024000, 1536000, 2000000,  2048000,  2400000,  2560000,  2880000,
                                     3200000, 4000000, 5000000, 6000000, 8000000, 10000000, 12500000, 16000000, 20000000};
    std::string kind = id.substr(0, id.find(':') + 1);
    if (kind == "tcp:" && ranges.size() == 1 && ranges[0].low == kMinNetworkRate) kind = "ladder";
    if (kind == "tcp:") {  // the server's receiver, by the range its beacon told (TcpSource::sampleRateRanges)
        const bool one = ranges.size() == 1;
        if (one && ranges[0].low == hackrf::HackRf::kMinSampleRate && ranges[0].high == hackrf::HackRf::kMaxSampleRate) kind = "hackrf:";
        else if (one && ranges[0].low == msisdr::MsiSdr::kMinSampleRate && ranges[0].high == msisdr::MsiSdr::kMaxSampleRate) kind = "msi:";
        else kind = "rtl:";
    }
    std::vector<double> r;
    if (kind == "rtl:") r.assign(kRtl, kRtl + sizeof kRtl / sizeof kRtl[0]);
    else if (kind == "hackrf:") r.assign(kHackRf, kHackRf + sizeof kHackRf / sizeof kHackRf[0]);
    else if (kind == "msi:") r.assign(kMsi, kMsi + sizeof kMsi / sizeof kMsi[0]);
    else if (kind == "ladder")
        for (std::size_t i = 0; i < sizeof kLadder / sizeof kLadder[0]; ++i)
            if (kLadder[i] >= ranges[0].low && kLadder[i] <= ranges[0].high) r.push_back(kLadder[i]);
    bool listed = false;
    for (size_t i = 0; i < r.size() && !listed; ++i) listed = std::fabs(r[i] - current) < 1;
    if (!listed && current > 0) {
        r.push_back(current);
        std::sort(r.begin(), r.end());
    }
    return r;
}

std::unique_ptr<Source> makeTcpSource(const std::string& hostPort, double maxHz, double rate, double center, double minRate, double maxRate) {
    return std::unique_ptr<Source>(new TcpSource(hostPort, maxHz, rate, center, minRate, maxRate));
}
std::unique_ptr<Source> makeSdrConnectSource(const std::string& hostPort) {
    return std::unique_ptr<Source>(new SdrConnectSource(hostPort));
}
std::unique_ptr<Source> makeFileSource(const std::string& path, double rate, double center) {
    return std::unique_ptr<Source>(new FileSource(path, rate, center));
}
std::unique_ptr<Source> makeDemoSource(double rate, double center, bool realTime) {
    DemoSourceImpl* d = new DemoSourceImpl(rate, center);
    d->setRealTime(realTime);
    return std::unique_ptr<Source>(d);
}

// ------------------------------------------------------------ device list --

namespace {

std::string usbLabel(const char* kind, const usb::DeviceInfo& d) {
    std::string name = printable(d.product.empty() ? d.manufacturer : d.product, false, 48);
    std::string serial = printable(d.serial, false, 40);
    return std::string(kind) + ": " + (name.empty() ? std::string("(unnamed)") : name) +
           (serial.empty() ? std::string() : " (serial " + serial + ")");
}

}  // namespace

std::vector<DeviceChoice> availableDevices() {
    std::vector<DeviceChoice> out;
    std::vector<usb::DeviceInfo> rtl = rtlsdr::RtlSdr::find();
    for (size_t i = 0; i < rtl.size(); ++i) {
        DeviceChoice c = {DeviceChoice::Rtl, static_cast<int>(i), usbLabel("RTL-SDR", rtl[i]), kRtlIdPrefix + rtl[i].serial};
        out.push_back(c);
    }
    std::vector<usb::DeviceInfo> rf = hackrf::HackRf::find();
    for (size_t i = 0; i < rf.size(); ++i) {
        DeviceChoice c = {DeviceChoice::HackRf, static_cast<int>(i), usbLabel("HackRF", rf[i]), kHackRfIdPrefix + rf[i].serial};
        out.push_back(c);
    }
    std::vector<usb::DeviceInfo> msi = msisdr::MsiSdr::find();
    for (size_t i = 0; i < msi.size(); ++i) {
        DeviceChoice c = {DeviceChoice::Msi, static_cast<int>(i), usbLabel("MSi2500", msi[i]),
                          kMsiIdPrefix + (msi[i].serial.empty() ? msi[i].path : msi[i].serial)};
        if (msi[i].product.empty() && msi[i].manufacturer.empty()) c.label = "MSi2500: MSI.SDR / SDRplay RSP1";
        out.push_back(c);
    }
    DeviceChoice demo = {DeviceChoice::Demo, 0, "Demo band (simulated stations)", "demo"};
    out.push_back(demo);
    return out;
}

std::vector<DeviceChoice> availableDevices(const std::string& currentId, const std::string& currentName) {
    std::vector<DeviceChoice> v = availableDevices();
    // The ICOM radios set up in Settings > ICOM radios.
    icom::Profiles profiles;
    std::string err;
    if (profiles.load(icomProfilesPath(), err))
        for (std::size_t i = 0; i < profiles.all().size(); ++i) {
            const icom::Profile& p = profiles.all()[i];
            DeviceChoice c = {DeviceChoice::Icom, static_cast<int>(i),
                              "ICOM: " + printable(p.name, false, 32) + " (" +
                                  (p.network ? "network " + printable(p.host, false, 64) : std::string("USB")) + ")",
                              "icom:" + p.name};
            v.push_back(c);
        }
    if (currentId.compare(0, 4, "tcp:") == 0) {
        DeviceChoice c = {DeviceChoice::Network, -1, "Network: " + currentId.substr(4), currentId};
        if (!currentName.empty() && currentName.find(currentId.substr(4)) == std::string::npos) c.label += " (" + currentName + ")";
        v.push_back(c);
    }
    return v;
}

bool isHackRfId(const std::string& id) { return id.compare(0, kHackRfIdPrefix.size(), kHackRfIdPrefix) == 0; }

bool rememberDevice(const std::string& id) {
    return id.compare(0, kRtlIdPrefix.size(), kRtlIdPrefix) == 0 ||
           id.compare(0, kHackRfIdPrefix.size(), kHackRfIdPrefix) == 0 ||
           id.compare(0, kMsiIdPrefix.size(), kMsiIdPrefix) == 0;
}

int startDevice(const std::vector<DeviceChoice>& on, const std::string& savedId) {
    if (!rememberDevice(savedId)) return -1;
    for (size_t i = 0; i < on.size(); ++i)
        if (on[i].kind != DeviceChoice::Demo && on[i].id == savedId) return static_cast<int>(i);
    return -1;
}

std::unique_ptr<Source> makeSource(const DeviceChoice& c, double sampleRate, double centerHz) {
    switch (c.kind) {
        case DeviceChoice::Rtl: return makeRtlSource(c.index);
        case DeviceChoice::HackRf: return makeHackRfSource(c.index);
        case DeviceChoice::Msi: return makeMsiSource(c.index);
        case DeviceChoice::Network: return makeTcpSource(c.id.substr(4));
        case DeviceChoice::Icom: {
            icom::Profiles profiles;
            std::string err;
            profiles.load(icomProfilesPath(), err);
            const int i = profiles.find(c.id.substr(5));
            if (i >= 0) return makeIcomSource(profiles.all()[static_cast<std::size_t>(i)]);
            return std::unique_ptr<Source>();  // (deleted since the list was made: "no receiver")
        }
        default: return makeDemoSource(sampleRate, centerHz);
    }
}

}  // namespace app
