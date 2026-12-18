// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Server.cpp
//  Layer:  Application (the receiver shared on the network)
//
//  What this file does
//  -------------------
//  Server.h: the rtl_tcp server, the discovery beacon and its listener.
//
//  How it works
//  ------------
//  IqServer: one thread accepts (poll, 200 ms, so stop() is prompt); each
//  client has two threads, one reading its 5-byte commands (command byte,
//  32-bit big-endian value, as rtl_tcp) and one writing: the 12-byte header
//  ("RTL0", tuner type 5 = R820T, 29 gain steps) and then the blocks feed()
//  queued for it.  A client's queue holds at most kQueueBlocks: when it reads
//  too slowly the oldest are dropped (counted); a send that stalls for 3 s
//  ends it.  The DiscoveryBeacon sends to each interface's broadcast address
//  (getifaddrs; 255.255.255.255 alone leaves by one interface on macOS) and
//  to 127.0.0.1, so a client on the same computer sees it too.
// ============================================================================
#include "Server.h"
#include "Source.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <random>

#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include "SafeText.h"

namespace app {

double serverClock() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

namespace {

const std::size_t kQueueBlocks = 120;  // per client (~1.5 s at 2.4 MS/s with the usual blocks: a Wi-Fi stall)
const int kIoTimeoutMs = 3000;
const std::size_t kMaxBeacon = 1024;

std::string num(double v) {
    char b[48];
    std::snprintf(b, sizeof b, "%.0f", v);
    return b;
}

void noSigpipe(int fd) {
#ifdef SO_NOSIGPIPE
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#else
    (void)fd;
#endif
}

bool sendAll(int fd, const std::uint8_t* p, std::size_t n) {
    while (n > 0) {
#ifdef MSG_NOSIGNAL
        ssize_t w = ::send(fd, p, n, MSG_NOSIGNAL);
#else
        ssize_t w = ::send(fd, p, n, 0);
#endif
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0) return false;  // (EAGAIN: SO_SNDTIMEO ran out: the client stopped reading)
        p += w;
        n -= static_cast<std::size_t>(w);
    }
    return true;
}

bool recvAll(int fd, std::uint8_t* p, std::size_t n, const std::atomic<bool>& alive) {
    while (n > 0 && alive) {
        pollfd q;
        q.fd = fd;
        q.events = POLLIN;
        q.revents = 0;
        const int r = poll(&q, 1, 200);
        if (r < 0 && errno == EINTR) continue;
        if (r < 0) return false;
        if (r == 0) continue;
        ssize_t got = ::recv(fd, p, n, 0);
        if (got < 0 && (errno == EINTR || errno == EAGAIN)) continue;
        if (got <= 0) return false;
        p += got;
        n -= static_cast<std::size_t>(got);
    }
    return n == 0;
}

std::string randomId() {
    std::random_device rd;
    char b[16];
    std::snprintf(b, sizeof b, "%08x", static_cast<unsigned>(rd()));
    return b;
}

std::string hostName() {
    char b[256] = {0};
    if (gethostname(b, sizeof(b) - 1) != 0) return "tuiradio";
    std::string s(b);
    const std::size_t dot = s.find('.');
    if (dot != std::string::npos && dot > 0) s = s.substr(0, dot);  // "shack-pi.local" -> "shack-pi"
    return s.empty() ? std::string("tuiradio") : s;
}

// A value from the air: printable, one line, at most 64 bytes.
std::string clean(const std::string& v) { return printable(v, false, 64); }

bool toNumber(const std::string& v, double lo, double hi, double& out) {
    if (v.empty() || v.size() > 20) return false;
    char* end = 0;
    const double d = std::strtod(v.c_str(), &end);
    if (!end || *end || !std::isfinite(d) || d < lo || d > hi) return false;
    out = d;
    return true;
}

}  // namespace

// ------------------------------------------------------------------ beacon --

std::string beaconText(const ServerInfo& i) {
    std::string s = "TUIRADIO-IQ 1\n";
    s += "id=" + clean(i.id) + "\n";
    s += "name=" + clean(i.name) + "\n";
    s += "port=" + std::to_string(i.port) + "\n";
    s += "device=" + clean(i.device) + "\n";
    s += "freq=" + num(i.centerHz) + "\n";
    s += "rate=" + num(i.sampleRate) + "\n";
    s += "min=" + num(i.minHz) + "\n";
    s += "max=" + num(i.maxHz) + "\n";
    s += "rate_min=" + num(i.minRate) + "\n";
    s += "rate_max=" + num(i.maxRate) + "\n";
    s += "clients=" + std::to_string(i.clients) + "\n";
    s += "max_clients=" + std::to_string(i.maxClients) + "\n";
    s += "version=" + clean(i.version) + "\n";
    if (s.size() > kMaxBeacon) s.resize(kMaxBeacon);
    return s;
}

bool parseBeacon(const char* data, std::size_t n, ServerInfo& out) {
    if (!data || n < 14 || n > kMaxBeacon) return false;
    const std::string text(data, n);
    if (text.compare(0, 14, "TUIRADIO-IQ 1\n") != 0) return false;
    ServerInfo r;
    r.port = 0;
    std::size_t pos = 14;
    while (pos < text.size()) {
        std::size_t end = text.find('\n', pos);
        if (end == std::string::npos) end = text.size();
        const std::string line = text.substr(pos, end - pos);
        pos = end + 1;
        const std::size_t eq = line.find('=');
        if (eq == std::string::npos || eq == 0) continue;
        const std::string k = line.substr(0, eq), v = line.substr(eq + 1);
        double d = 0;
        if (k == "id") r.id = clean(v);
        else if (k == "name") r.name = clean(v);
        else if (k == "device") r.device = clean(v);
        else if (k == "version") r.version = clean(v);
        else if (k == "port" && toNumber(v, 1, 65535, d)) r.port = static_cast<int>(d);
        else if (k == "freq" && toNumber(v, 0, 1e11, d)) r.centerHz = d;
        else if (k == "rate" && toNumber(v, 0, 1e9, d)) r.sampleRate = d;
        else if (k == "min" && toNumber(v, 0, 1e11, d)) r.minHz = d;
        else if (k == "max" && toNumber(v, 0, 1e11, d)) r.maxHz = d;
        else if (k == "rate_min" && toNumber(v, 0, 1e9, d)) r.minRate = d;
        else if (k == "rate_max" && toNumber(v, 0, 1e9, d)) r.maxRate = d;
        else if (k == "clients" && toNumber(v, 0, 1000, d)) r.clients = static_cast<int>(d);
        else if (k == "max_clients" && toNumber(v, 0, 1000, d)) r.maxClients = static_cast<int>(d);
    }
    if (r.port <= 0) return false;
    if (r.name.empty()) r.name = "tuiradio";
    out = r;
    return true;
}

// --------------------------------------------------------------- IqServer --

struct IqServer::Client {
    Client() : fd(-1), alive(true) {}
    int fd;
    std::string address;
    std::atomic<bool> alive;
    std::mutex mutex;
    std::condition_variable ready;
    std::deque<std::vector<std::uint8_t> > queue;
    std::vector<std::vector<std::uint8_t> > spare;
    std::thread reader, writer;
};

std::string dropStatus(std::uint64_t dropped, std::uint64_t offered, std::uint64_t total) {
    char b[128];
    if (offered == 0) {
        std::snprintf(b, sizeof b, "dropped %llu of 0 (-), %llu total", static_cast<unsigned long long>(dropped), static_cast<unsigned long long>(total));
    } else {
        std::snprintf(b, sizeof b, "dropped %llu of %llu (%.1f %%), %llu total", static_cast<unsigned long long>(dropped),
                      static_cast<unsigned long long>(offered), 100.0 * static_cast<double>(dropped) / static_cast<double>(offered),
                      static_cast<unsigned long long>(total));
    }
    return b;
}

IqServer::IqServer() : fd_(-1), port_(0), maxClients_(4), running_(false), sent_(0), offered_(0), dropped_(0), count_(0) {}
IqServer::~IqServer() { stop(); }

bool IqServer::start(int port, int maxClients, const ServerControl& control, std::string& error, const std::string& bindAddress) {
    stop();
    if (port < 1 || port > 65535) {
        error = "server: port 1-65535";
        return false;
    }
    control_ = control;
    maxClients_ = std::max(1, std::min(32, maxClients));
    addrinfo hints;
    std::memset(&hints, 0, sizeof(hints));
    hints.ai_family = bindAddress.empty() ? AF_INET6 : AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_flags = AI_PASSIVE;
    const std::string service = std::to_string(port);
    addrinfo* res = 0;
    int fd = -1;
    if (getaddrinfo(bindAddress.empty() ? 0 : bindAddress.c_str(), service.c_str(), &hints, &res) == 0 && res) {
        for (addrinfo* a = res; a && fd < 0; a = a->ai_next) {
            fd = socket(a->ai_family, a->ai_socktype, a->ai_protocol);
            if (fd < 0) continue;
            int one = 1, zero = 0;
            setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
            if (a->ai_family == AF_INET6 && bindAddress.empty()) setsockopt(fd, IPPROTO_IPV6, IPV6_V6ONLY, &zero, sizeof(zero));
            if (bind(fd, a->ai_addr, a->ai_addrlen) != 0 || listen(fd, 8) != 0) {
                ::close(fd);
                fd = -1;
            }
        }
        freeaddrinfo(res);
    }
    if (fd < 0 && bindAddress.empty()) {  // no IPv6 here: IPv4 alone
        fd = socket(AF_INET, SOCK_STREAM, 0);
        if (fd >= 0) {
            int one = 1;
            setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
            sockaddr_in a;
            std::memset(&a, 0, sizeof(a));
            a.sin_family = AF_INET;
            a.sin_port = htons(static_cast<std::uint16_t>(port));
            a.sin_addr.s_addr = htonl(INADDR_ANY);
            if (bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0 || listen(fd, 8) != 0) {
                ::close(fd);
                fd = -1;
            }
        }
    }
    if (fd < 0) {
        error = "server: cannot listen on port " + service + (bindAddress.empty() ? std::string() : " of " + bindAddress) + ": " +
                std::strerror(errno) + " (another server on it?)";
        return false;
    }
    fcntl(fd, F_SETFD, FD_CLOEXEC);
    fd_ = fd;
    port_ = port;
    if (id_.empty()) id_ = randomId();
    running_ = true;
    thread_ = std::thread(&IqServer::acceptLoop, this);
    return true;
}

void IqServer::stop() {
    if (!running_ && !thread_.joinable()) return;
    running_ = false;
    if (thread_.joinable()) thread_.join();
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
    std::vector<std::shared_ptr<Client> > all;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        all.swap(clients_);
    }
    for (size_t i = 0; i < all.size(); ++i) {
        all[i]->alive = false;
        all[i]->ready.notify_all();
        shutdown(all[i]->fd, SHUT_RDWR);
        if (all[i]->reader.joinable()) all[i]->reader.join();
        if (all[i]->writer.joinable()) all[i]->writer.join();
        ::close(all[i]->fd);
    }
    count_ = 0;
}

void IqServer::feed(const std::uint8_t* data, std::size_t n) {
    if (!data || n == 0 || count_ == 0) return;
    std::lock_guard<std::mutex> lock(mutex_);
    for (size_t i = 0; i < clients_.size(); ++i) {
        Client& c = *clients_[i];
        if (!c.alive) continue;
        std::lock_guard<std::mutex> cl(c.mutex);
        ++offered_;
        if (c.queue.size() >= kQueueBlocks) {  // reading too slowly: the oldest go
            c.spare.push_back(std::vector<std::uint8_t>());
            c.spare.back().swap(c.queue.front());
            c.queue.pop_front();
            ++dropped_;
        }
        std::vector<std::uint8_t> b;
        if (!c.spare.empty()) {
            b.swap(c.spare.back());
            c.spare.pop_back();
        }
        b.assign(data, data + n);
        c.queue.push_back(std::vector<std::uint8_t>());
        c.queue.back().swap(b);
        c.ready.notify_one();
    }
}

int IqServer::clients() const { return count_; }

std::vector<std::string> IqServer::clientAddresses() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::string> v;
    for (size_t i = 0; i < clients_.size(); ++i)
        if (clients_[i]->alive) v.push_back(clients_[i]->address);
    return v;
}

ServerInfo IqServer::beaconInfo() const {
    ServerInfo i;
    if (control_.info) i = control_.info();
    i.id = id_;
    if (i.name.empty()) i.name = hostName();
    i.port = port_;
    i.clients = count_;
    i.maxClients = maxClients_;
    return i;
}

void IqServer::reap() {
    std::vector<std::shared_ptr<Client> > dead;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (size_t i = 0; i < clients_.size();) {
            if (!clients_[i]->alive) {
                dead.push_back(clients_[i]);
                clients_.erase(clients_.begin() + static_cast<std::ptrdiff_t>(i));
            } else {
                ++i;
            }
        }
        count_ = static_cast<int>(clients_.size());
    }
    for (size_t i = 0; i < dead.size(); ++i) {
        dead[i]->ready.notify_all();
        shutdown(dead[i]->fd, SHUT_RDWR);
        if (dead[i]->reader.joinable()) dead[i]->reader.join();
        if (dead[i]->writer.joinable()) dead[i]->writer.join();
        ::close(dead[i]->fd);
    }
}

void IqServer::acceptLoop() {
    while (running_) {
        reap();
        pollfd q;
        q.fd = fd_;
        q.events = POLLIN;
        q.revents = 0;
        if (poll(&q, 1, 200) <= 0) continue;
        sockaddr_storage from;
        socklen_t len = sizeof(from);
        const int cfd = accept(fd_, reinterpret_cast<sockaddr*>(&from), &len);
        if (cfd < 0) continue;
        fcntl(cfd, F_SETFD, FD_CLOEXEC);
        char host[INET6_ADDRSTRLEN + 8] = "?";
        char serv[16] = "";
        getnameinfo(reinterpret_cast<sockaddr*>(&from), len, host, sizeof(host), serv, sizeof(serv), NI_NUMERICHOST | NI_NUMERICSERV);
        std::string address = host;
        if (address.compare(0, 7, "::ffff:") == 0) address = address.substr(7);  // (IPv4 on the dual-stack socket)
        if (count_ >= maxClients_) {  // full: refused at once (the client sees the connection close)
            ::close(cfd);
            continue;
        }
        int one = 1;
        setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        int big = 4 << 20;  // a big send buffer: the network's stalls absorbed by the kernel first
        setsockopt(cfd, SOL_SOCKET, SO_SNDBUF, &big, sizeof(big));
        noSigpipe(cfd);
        timeval tv;
        tv.tv_sec = kIoTimeoutMs / 1000;
        tv.tv_usec = 0;
        setsockopt(cfd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
        std::shared_ptr<Client> c(new Client);
        c->fd = cfd;
        c->address = address + ":" + serv;
        Client* cp = c.get();
        // The writer: the header, then the IQ.
        c->writer = std::thread([this, cp]() {
            std::uint8_t header[12] = {'R', 'T', 'L', '0', 0, 0, 0, 5, 0, 0, 0, 29};
            if (!sendAll(cp->fd, header, sizeof(header))) {
                cp->alive = false;
                return;
            }
            std::vector<std::uint8_t> b;
            while (cp->alive && running_) {
                {
                    std::unique_lock<std::mutex> lock(cp->mutex);
                    cp->ready.wait_for(lock, std::chrono::milliseconds(200), [cp]() { return !cp->queue.empty() || !cp->alive; });
                    if (cp->queue.empty()) continue;
                    b.swap(cp->queue.front());
                    cp->queue.pop_front();
                }
                if (!sendAll(cp->fd, &b[0], b.size())) {
                    cp->alive = false;
                    break;
                }
                sent_ += b.size();
                std::lock_guard<std::mutex> lock(cp->mutex);
                if (cp->spare.size() < 8) {
                    cp->spare.push_back(std::vector<std::uint8_t>());
                    cp->spare.back().swap(b);
                }
            }
        });
        // The reader: rtl_tcp's commands.
        c->reader = std::thread([this, cp]() {
            std::uint8_t cmd[5];
            while (cp->alive && running_) {
                if (!recvAll(cp->fd, cmd, 5, cp->alive)) {
                    cp->alive = false;
                    break;
                }
                const std::uint32_t v = (static_cast<std::uint32_t>(cmd[1]) << 24) | (static_cast<std::uint32_t>(cmd[2]) << 16) |
                                        (static_cast<std::uint32_t>(cmd[3]) << 8) | cmd[4];
                switch (cmd[0]) {
                    case 0x01: if (control_.setCenter && v > 0) control_.setCenter(static_cast<double>(v)); break;
                    case 0x02: if (control_.setSampleRate && v >= 225001 && v <= 20000000) control_.setSampleRate(static_cast<double>(v)); break;
                    case 0x03: if (control_.setGain && v == 0) control_.setGain(kAutoGain); break;  // automatic gain
                    case 0x04: {  // tenths of a dB, rtl_tcp's int (negative: an FC0013's lowest steps, D52)
                        const std::int32_t t = static_cast<std::int32_t>(v);
                        if (control_.setGain && t >= kMinGainDb * 10 && t <= 1000) control_.setGain(t / 10.0);
                        break;
                    }
                    case 0x05: {
                        const std::int32_t p = static_cast<std::int32_t>(v);
                        if (control_.setPpm && p >= -1000 && p <= 1000) control_.setPpm(p);
                        break;
                    }
                    case 0x08: if (control_.setAgc) control_.setAgc(v != 0); break;
                    case 0x09: if (control_.setDirectSampling && v <= 2) control_.setDirectSampling(static_cast<int>(v)); break;
                    case 0x0e:  // (D71: on only when the server's owner allowed it; off always)
                        if (control_.setBiasTee && (v == 0 || control_.biasTeeOn)) control_.setBiasTee(v != 0);
                        break;
                    default: break;  // (offset tuning, IF gains, gain by index ...: not needed)
                }
            }
        });
        std::lock_guard<std::mutex> lock(mutex_);
        clients_.push_back(c);
        count_ = static_cast<int>(clients_.size());
    }
}

// --------------------------------------------------------- DiscoveryBeacon --

DiscoveryBeacon::DiscoveryBeacon() : fd_(-1), port_(kDiscoveryPort), running_(false), sent_(0) {}
DiscoveryBeacon::~DiscoveryBeacon() { stop(); }

bool DiscoveryBeacon::start(std::function<ServerInfo()> info, std::string& error, int discoveryPort) {
    stop();
    fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) {
        error = std::string("discovery: no UDP socket: ") + std::strerror(errno);
        return false;
    }
    fcntl(fd_, F_SETFD, FD_CLOEXEC);
    int one = 1;
    setsockopt(fd_, SOL_SOCKET, SO_BROADCAST, &one, sizeof(one));
    info_ = info;
    port_ = discoveryPort;
    running_ = true;
    thread_ = std::thread(&DiscoveryBeacon::loop, this);
    return true;
}

void DiscoveryBeacon::stop() {
    running_ = false;
    if (thread_.joinable()) thread_.join();
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
}

void DiscoveryBeacon::loop() {
    double next = 0;
    while (running_) {
        const double now = serverClock();
        if (now < next) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }
        next = now + kBeaconSeconds;
        if (!info_) continue;
        const std::string text = beaconText(info_());
        std::vector<in_addr> to;
        in_addr lo;
        lo.s_addr = htonl(INADDR_LOOPBACK);
        to.push_back(lo);
        ifaddrs* list = 0;
        if (getifaddrs(&list) == 0) {
            for (ifaddrs* i = list; i; i = i->ifa_next) {
                if (!i->ifa_addr || i->ifa_addr->sa_family != AF_INET) continue;
                if (!(i->ifa_flags & IFF_UP) || (i->ifa_flags & IFF_LOOPBACK) || !(i->ifa_flags & IFF_BROADCAST)) continue;
                if (!i->ifa_broadaddr) continue;
                to.push_back(reinterpret_cast<sockaddr_in*>(i->ifa_broadaddr)->sin_addr);
            }
            freeifaddrs(list);
        }
        if (to.size() == 1) {  // (no interface told its broadcast address: the limited one)
            in_addr all;
            all.s_addr = htonl(INADDR_BROADCAST);
            to.push_back(all);
        }
        for (size_t k = 0; k < to.size() && k < 32; ++k) {
            sockaddr_in a;
            std::memset(&a, 0, sizeof(a));
            a.sin_family = AF_INET;
            a.sin_port = htons(static_cast<std::uint16_t>(port_));
            a.sin_addr = to[k];
            if (sendto(fd_, text.data(), text.size(), 0, reinterpret_cast<sockaddr*>(&a), sizeof(a)) > 0) ++sent_;
        }
    }
}

// ------------------------------------------------------- DiscoveryListener --

std::string FoundServer::address() const { return host + ":" + std::to_string(info.port); }

DiscoveryListener::DiscoveryListener() : fd_(-1), running_(false) {}
DiscoveryListener::~DiscoveryListener() { stop(); }

bool DiscoveryListener::start(std::string& error, int discoveryPort) {
    stop();
    fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) {
        error = std::string("discovery: no UDP socket: ") + std::strerror(errno);
        return false;
    }
    fcntl(fd_, F_SETFD, FD_CLOEXEC);
    int one = 1;
    setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
#ifdef SO_REUSEPORT
    setsockopt(fd_, SOL_SOCKET, SO_REUSEPORT, &one, sizeof(one));  // (several clients on one computer)
#endif
    sockaddr_in a;
    std::memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_port = htons(static_cast<std::uint16_t>(discoveryPort));
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(fd_, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0) {
        error = "discovery: cannot listen on UDP port " + std::to_string(discoveryPort) + ": " + std::strerror(errno);
        ::close(fd_);
        fd_ = -1;
        return false;
    }
    running_ = true;
    thread_ = std::thread(&DiscoveryListener::loop, this);
    return true;
}

void DiscoveryListener::stop() {
    running_ = false;
    if (thread_.joinable()) thread_.join();
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
}

std::vector<FoundServer> DiscoveryListener::servers() const {
    const double now = serverClock();
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<FoundServer> v;
    for (size_t i = 0; i < found_.size(); ++i)
        if (now - found_[i].lastSeen <= kForgetSeconds) v.push_back(found_[i]);
    std::sort(v.begin(), v.end(), [](const FoundServer& a, const FoundServer& b) {
        return a.info.name != b.info.name ? a.info.name < b.info.name : a.address() < b.address();
    });
    return v;
}

void DiscoveryListener::loop() {
    char buf[kMaxBeacon + 1];
    while (running_) {
        pollfd q;
        q.fd = fd_;
        q.events = POLLIN;
        q.revents = 0;
        if (poll(&q, 1, 200) <= 0) continue;
        sockaddr_in from;
        socklen_t len = sizeof(from);
        const ssize_t n = recvfrom(fd_, buf, sizeof(buf), 0, reinterpret_cast<sockaddr*>(&from), &len);
        if (n <= 0 || static_cast<std::size_t>(n) > kMaxBeacon || from.sin_family != AF_INET) continue;
        ServerInfo info;
        if (!parseBeacon(buf, static_cast<std::size_t>(n), info)) continue;
        char host[INET_ADDRSTRLEN] = "";
        if (!inet_ntop(AF_INET, &from.sin_addr, host, sizeof(host))) continue;
        FoundServer f;
        f.host = host;
        f.info = info;
        f.lastSeen = serverClock();
        std::lock_guard<std::mutex> lock(mutex_);
        bool known = false;
        for (size_t i = 0; i < found_.size(); ++i) {
            // One server heard by several routes (its LAN address and the loopback): one row, the LAN one kept.
            if (found_[i].info.id == f.info.id && found_[i].info.port == f.info.port) {
                const bool loop = f.host.compare(0, 4, "127.") == 0, wasLoop = found_[i].host.compare(0, 4, "127.") == 0;
                if (!loop || wasLoop || f.lastSeen - found_[i].lastSeen > kBeaconSeconds * 2) found_[i].host = f.host;
                found_[i].info = f.info;
                found_[i].lastSeen = f.lastSeen;
                known = true;
                break;
            }
        }
        if (!known && found_.size() < 64) found_.push_back(f);
        for (size_t i = 0; i < found_.size();) {  // (the long gone)
            if (f.lastSeen - found_[i].lastSeen > kForgetSeconds * 4) found_.erase(found_.begin() + static_cast<std::ptrdiff_t>(i));
            else ++i;
        }
    }
}

}  // namespace app
