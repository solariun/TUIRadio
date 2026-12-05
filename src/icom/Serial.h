// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/icom/Serial.h
//  Layer:  Library libtuiradio-icom (public header)
//
//  What this file does
//  -------------------
//  icom::Serial: a serial port for CI-V over USB (the radio's USB "COM"
//  port: a CP210x bridge or the radio's own CDC port), POSIX termios, raw
//  8N1, no flow control.  RTS and DTR are held low: on many ICOM radios
//  they key the transmitter or send CW when "USB SEND" / "USB Keying" is set
//  to them; TUIRadio only receives.
//
//  serialPorts(): the candidates, named for people (macOS /dev/cu.* without
//  Bluetooth; Linux /dev/serial/by-id links, which carry the radio's name,
//  then /dev/ttyUSB* and /dev/ttyACM*).
// ============================================================================
#ifndef TUIRADIO_ICOM_SERIAL_H
#define TUIRADIO_ICOM_SERIAL_H

#include <cstddef>
#include <string>
#include <vector>

namespace icom {

struct SerialPortInfo {
    std::string path;   // to open
    std::string label;  // to show
};
std::vector<SerialPortInfo> serialPorts();

class Serial {
public:
    Serial() : fd_(-1) {}
    ~Serial() { close(); }
    bool open(const std::string& path, int baud, std::string& error);  // 4800 .. 115200
    void close();
    bool isOpen() const { return fd_ >= 0; }
    // Waits up to timeoutMs for bytes; returns how many were read (0: none,
    // -1: the port went away, e.g. the cable was pulled).
    int read(unsigned char* buf, std::size_t n, int timeoutMs);
    bool write(const std::vector<unsigned char>& bytes);

private:
    Serial(const Serial&);
    Serial& operator=(const Serial&);
    int fd_;
};

}  // namespace icom

#endif
