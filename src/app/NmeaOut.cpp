// ============================================================================
//  TUIRadio - a terminal software-defined radio in C++11
//  (https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/NmeaOut.cpp
//  Layer:  Application (the GNSS fix for other programs, D66)
//
//  What this file does
//  -------------------
//  NmeaOut (NmeaOut.h): the PTY or the TCP listener, and sending.
//
//  Contributing
//  ------------
//  Every descriptor is non-blocking and close-on-exec; SIGPIPE never fires
//  (SO_NOSIGPIPE / MSG_NOSIGNAL).
// ============================================================================
#include "NmeaOut.h"

#include <arpa/inet.h>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

namespace app {

namespace {

const int kMaxPort = 65535;
const int kListenBacklog = 4;

#ifdef MSG_NOSIGNAL
const int kSendFlags = MSG_NOSIGNAL;
#else
const int kSendFlags = 0;
#endif

void quiet(int fd) {
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
    fcntl(fd, F_SETFD, FD_CLOEXEC);
#ifdef SO_NOSIGPIPE
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof one);
#endif
}

}  // namespace

bool parseNmeaTarget(const std::string& spec, bool& pty, std::string& address, int& port, std::string& error) {
    pty = false;
    address.clear();
    port = 0;
    if (spec == "pty") {
        pty = true;
        return true;
    }
    if (spec.compare(0, 4, "tcp:") != 0) {
        error = "pty, tcp:PORT or tcp:ADDRESS:PORT: " + spec;
        return false;
    }
    std::string rest = spec.substr(4);
    const std::string::size_type colon = rest.rfind(':');
    if (colon != std::string::npos) {
        address = rest.substr(0, colon);
        rest = rest.substr(colon + 1);
        in_addr a;
        if (inet_pton(AF_INET, address.c_str(), &a) != 1) {
            error = "the address is an IPv4 address (127.0.0.1, 0.0.0.0 ...): " + address;
            return false;
        }
    }
    char* end = 0;
    const long p = rest.empty() ? 0 : std::strtol(rest.c_str(), &end, 10);
    if (rest.empty() || !end || *end != '\0' || p < 1 || p > kMaxPort) {
        error = "the port is 1 to 65535: " + rest;
        return false;
    }
    port = static_cast<int>(p);
    return true;
}

NmeaOut::NmeaOut() : master_(-1), slave_(-1), listen_(-1) { wake_[0] = wake_[1] = -1; }

NmeaOut::~NmeaOut() { close(); }

bool NmeaOut::open(const std::string& spec, std::string& error) {
    close();
    bool pty = false;
    std::string address;
    int port = 0;
    if (!parseNmeaTarget(spec, pty, address, port, error)) return false;
    if (pty) {
        int m = posix_openpt(O_RDWR | O_NOCTTY);
        if (m < 0 || grantpt(m) != 0 || unlockpt(m) != 0 || !ptsname(m)) {
            error = std::string("no pseudo-terminal: ") + std::strerror(errno);
            if (m >= 0) ::close(m);
            return false;
        }
        const std::string path = ptsname(m);
        // The far end held open, raw (no echo, no line editing): the
        // sentences wait there for a reader (flushed when nobody reads).
        int s = ::open(path.c_str(), O_RDWR | O_NOCTTY);
        if (s < 0) {
            error = "cannot open " + path + ": " + std::strerror(errno);
            ::close(m);
            return false;
        }
        termios t;
        if (tcgetattr(s, &t) == 0) {
            cfmakeraw(&t);
            tcsetattr(s, TCSANOW, &t);
        }
        quiet(m);
        quiet(s);
        std::lock_guard<std::mutex> lock(mutex_);
        master_ = m;
        slave_ = s;
        where_ = path;
        return true;
    }
    int l = socket(AF_INET, SOCK_STREAM, 0);
    if (l < 0) {
        error = std::string("no socket: ") + std::strerror(errno);
        return false;
    }
    int one = 1;
    setsockopt(l, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    sockaddr_in sa;
    std::memset(&sa, 0, sizeof sa);
    sa.sin_family = AF_INET;
    sa.sin_port = htons(static_cast<uint16_t>(port));
    const std::string bindTo = address.empty() ? std::string("127.0.0.1") : address;
    inet_pton(AF_INET, bindTo.c_str(), &sa.sin_addr);
    if (bind(l, reinterpret_cast<sockaddr*>(&sa), sizeof sa) != 0 || listen(l, kListenBacklog) != 0 || pipe(wake_) != 0) {
        error = "cannot listen on " + bindTo + ":" + std::to_string(port) + ": " + std::strerror(errno);
        ::close(l);
        wake_[0] = wake_[1] = -1;
        return false;
    }
    quiet(l);
    quiet(wake_[0]);
    quiet(wake_[1]);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        listen_ = l;
        where_ = bindTo + ":" + std::to_string(port);
    }
    thread_ = std::thread(&NmeaOut::acceptLoop, this);
    return true;
}

void NmeaOut::acceptLoop() {
    for (;;) {
        pollfd p[2];
        p[0].fd = listen_;
        p[0].events = POLLIN;
        p[1].fd = wake_[0];
        p[1].events = POLLIN;
        if (poll(p, 2, -1) < 0) {
            if (errno == EINTR) continue;
            return;
        }
        if (p[1].revents) return;  // close()
        if (!(p[0].revents & POLLIN)) continue;
        int c = accept(listen_, 0, 0);
        if (c < 0) continue;
        quiet(c);
        std::lock_guard<std::mutex> lock(mutex_);
        if (static_cast<int>(clients_.size()) >= kNmeaMaxClients) ::close(c);
        else clients_.push_back(c);
    }
}

void NmeaOut::close() {
    if (thread_.joinable()) {
        const char x = 1;
        if (write(wake_[1], &x, 1) < 0) {}
        thread_.join();
    }
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t i = 0; i < clients_.size(); ++i) ::close(clients_[i]);
    clients_.clear();
    int* fds[] = {&master_, &slave_, &listen_, &wake_[0], &wake_[1]};
    for (std::size_t i = 0; i < sizeof fds / sizeof fds[0]; ++i)
        if (*fds[i] >= 0) {
            ::close(*fds[i]);
            *fds[i] = -1;
        }
    where_.clear();
}

bool NmeaOut::isOpen() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return master_ >= 0 || listen_ >= 0;
}

std::string NmeaOut::where() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return where_;
}

int NmeaOut::clients() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<int>(clients_.size());
}

void NmeaOut::send(const std::vector<std::string>& sentences) {
    std::string all;
    for (std::size_t i = 0; i < sentences.size(); ++i) all += sentences[i];
    if (all.empty()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (master_ >= 0) {
        const ssize_t n = write(master_, all.data(), all.size());
        if (n != static_cast<ssize_t>(all.size())) tcflush(slave_, TCIFLUSH);  // nobody reads: the old ones go
    }
    for (std::size_t i = 0; i < clients_.size();) {
        const ssize_t n = ::send(clients_[i], all.data(), all.size(), kSendFlags);
        if (n == static_cast<ssize_t>(all.size())) {
            ++i;
            continue;
        }
        ::close(clients_[i]);  // gone, or not keeping up
        clients_.erase(clients_.begin() + static_cast<long>(i));
    }
}

}  // namespace app
