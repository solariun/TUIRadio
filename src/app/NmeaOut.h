// ============================================================================
//  TUIRadio - a terminal software-defined radio in C++11
//  (https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/NmeaOut.h
//  Layer:  Application (the GNSS fix for other programs, D66)
//
//  What this file does
//  -------------------
//  Sends the GNSS receiver's NMEA 0183 sentences (gnss/Nmea.h) to other
//  programs (gpsd, a logger, a chart plotter), one of two ways:
//
//      pty                 a pseudo-terminal: its /dev path is printed;
//                          open it like a serial GPS (gpsd /dev/ttys012)
//      tcp:PORT            a TCP port on 127.0.0.1 (this computer only)
//      tcp:ADDRESS:PORT    on ADDRESS (0.0.0.0: every interface, by choice)
//
//      NmeaOut out;
//      std::string error;
//      if (!out.open("tcp:10110", error)) ...;
//      out.send(gnss::nmeaSentences(view));   // once a second
//
//  It only writes: what clients send is never read.  A client that does
//  not keep up (its socket full) is dropped; nobody reading the PTY drops
//  the old sentences, so a reader that opens it later gets fresh ones.
//  At most kNmeaMaxClients at once.
//
//  How it fits in
//  --------------
//  Ui and the headless loop (main.cpp) own one when --gnss-nmea is given.
//  A thread waits in poll() for connections (and a pipe that wakes it at
//  close()); send() runs on the caller's thread.
// ============================================================================
#ifndef TUIRADIO_APP_NMEAOUT_H
#define TUIRADIO_APP_NMEAOUT_H

#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace app {

const int kNmeaMaxClients = 4;
const int kNmeaDefaultPort = 10110;  // the port NMEA-over-TCP programs expect

// "pty", "tcp:PORT" or "tcp:ADDRESS:PORT" taken apart (address "" = 127.0.0.1).
bool parseNmeaTarget(const std::string& spec, bool& pty, std::string& address, int& port, std::string& error);

class NmeaOut {
public:
    NmeaOut();
    ~NmeaOut();
    bool open(const std::string& spec, std::string& error);
    void close();
    bool isOpen() const;
    std::string where() const;  // the PTY's path, or "127.0.0.1:10110"
    int clients() const;
    void send(const std::vector<std::string>& sentences);

private:
    NmeaOut(const NmeaOut&);
    NmeaOut& operator=(const NmeaOut&);
    void acceptLoop();
    mutable std::mutex mutex_;
    int master_, slave_, listen_;
    int wake_[2];
    std::vector<int> clients_;  // mutex_
    std::string where_;
    std::thread thread_;
};

}  // namespace app

#endif
