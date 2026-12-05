// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/icom/Serial.cpp
//  Layer:  Library libtuiradio-icom
//
//  What this file does
//  -------------------
//  The serial port (Serial.h): termios raw mode, RTS / DTR low, poll() reads.
// ============================================================================
#include "Serial.h"

#include <algorithm>
#include <cerrno>
#include <dirent.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace icom {

namespace {

speed_t speedOf(int baud) {
    switch (baud) {
        case 4800: return B4800;
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        default: return B115200;
    }
}

std::vector<std::string> listDir(const std::string& dir) {
    std::vector<std::string> names;
    DIR* d = opendir(dir.c_str());
    if (!d) return names;
    while (dirent* e = readdir(d)) {
        const std::string n = e->d_name;
        if (n != "." && n != "..") names.push_back(n);
    }
    closedir(d);
    std::sort(names.begin(), names.end());
    return names;
}

bool startsWith(const std::string& s, const char* p) { return s.compare(0, std::string(p).size(), p) == 0; }

}  // namespace

std::vector<SerialPortInfo> serialPorts() {
    std::vector<SerialPortInfo> out;
#ifdef __APPLE__
    const std::vector<std::string> dev = listDir("/dev");
    for (std::size_t i = 0; i < dev.size(); ++i) {
        const std::string& n = dev[i];
        if (!startsWith(n, "cu.") || n.find("Bluetooth") != std::string::npos || n.find("debug-console") != std::string::npos) continue;
        SerialPortInfo p;
        p.path = "/dev/" + n;
        p.label = n.substr(3);
        out.push_back(p);
    }
#else
    const std::vector<std::string> ids = listDir("/dev/serial/by-id");
    for (std::size_t i = 0; i < ids.size(); ++i) {
        SerialPortInfo p;
        p.path = "/dev/serial/by-id/" + ids[i];
        p.label = ids[i];
        out.push_back(p);
    }
    if (out.empty()) {
        const std::vector<std::string> dev = listDir("/dev");
        for (std::size_t i = 0; i < dev.size(); ++i)
            if (startsWith(dev[i], "ttyUSB") || startsWith(dev[i], "ttyACM")) {
                SerialPortInfo p;
                p.path = "/dev/" + dev[i];
                p.label = dev[i];
                out.push_back(p);
            }
    }
#endif
    return out;
}

bool Serial::open(const std::string& path, int baud, std::string& error) {
    close();
    if (path.empty()) {
        error = "no serial port chosen";
        return false;
    }
    fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
        error = "cannot open " + path + (errno == EACCES ? " (permission: on Linux, join the dialout group)" : errno == EBUSY ? " (in use)" : "");
        return false;
    }
    fcntl(fd_, F_SETFD, FD_CLOEXEC);
    termios t;
    if (tcgetattr(fd_, &t) != 0) {
        error = path + " is not a serial port";
        close();
        return false;
    }
    cfmakeraw(&t);
    t.c_cflag |= CLOCAL | CREAD;
    t.c_cflag &= ~(CSTOPB | PARENB | HUPCL);
#ifdef CRTSCTS
    t.c_cflag &= ~CRTSCTS;
#endif
    t.c_iflag &= ~(IXON | IXOFF | IXANY);
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    cfsetispeed(&t, speedOf(baud));
    cfsetospeed(&t, speedOf(baud));
    if (tcsetattr(fd_, TCSANOW, &t) != 0) {
        error = "cannot set " + path + " to " + std::to_string(baud) + " baud";
        close();
        return false;
    }
    int lines = TIOCM_RTS | TIOCM_DTR;  // low: no keying (see Serial.h)
    ioctl(fd_, TIOCMBIC, &lines);
    tcflush(fd_, TCIOFLUSH);
    return true;
}

void Serial::close() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
}

int Serial::read(unsigned char* buf, std::size_t n, int timeoutMs) {
    if (fd_ < 0) return -1;
    pollfd p;
    p.fd = fd_;
    p.events = POLLIN;
    p.revents = 0;
    const int r = ::poll(&p, 1, timeoutMs);
    if (r <= 0) return r < 0 && errno != EINTR ? -1 : 0;
    if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) return -1;
    const ssize_t got = ::read(fd_, buf, n);
    if (got < 0) return errno == EAGAIN || errno == EINTR ? 0 : -1;
    if (got == 0) return -1;  // (POLLIN with nothing: the device is gone)
    return static_cast<int>(got);
}

bool Serial::write(const std::vector<unsigned char>& bytes) {
    std::size_t done = 0;
    for (int tries = 0; fd_ >= 0 && done < bytes.size() && tries < 50; ++tries) {
        const ssize_t w = ::write(fd_, &bytes[done], bytes.size() - done);
        if (w > 0) {
            done += static_cast<std::size_t>(w);
        } else if (w < 0 && errno != EAGAIN && errno != EINTR) {
            return false;
        } else {
            pollfd p;
            p.fd = fd_;
            p.events = POLLOUT;
            p.revents = 0;
            ::poll(&p, 1, 20);
        }
    }
    return done == bytes.size();
}

}  // namespace icom
