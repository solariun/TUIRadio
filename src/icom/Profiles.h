// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/icom/Profiles.h
//  Layer:  Library libtuiradio-icom (public header)
//
//  What this file does
//  -------------------
//  icom::Profile: one ICOM radio as the user set it up (a name, network or
//  USB, the address / port, the user name and password, the serial port
//  and sound input, the CI-V address), and icom::Profiles: the list, kept
//  in a small INI file the owner alone may read (0600: it holds passwords).
//
//      [IC-705 shack]
//      link = network            ; or usb
//      host = 192.168.1.50
//      port = 50001
//      user = ham
//      password = ...
//      rate = 48000
//      serial = /dev/cu.usbmodem1101
//      baud = 115200
//      audio = AppleUSBAudioEngine:...   ; "" = the default input
//      model = IC-705
//      civ = A4                          ; hex, 00 = from the model / the radio
//
//  Names are unique (case ignored), printable, at most 32 characters, and
//  hold no '[' or ']'.  Values are one line each (no newline, no NUL).
// ============================================================================
#ifndef TUIRADIO_ICOM_PROFILES_H
#define TUIRADIO_ICOM_PROFILES_H

#include <string>
#include <vector>

namespace icom {

struct Profile {
    Profile() : network(true), port(50001), rate(48000), baud(115200), civ(0) {}
    std::string name;
    bool network;  // false: USB
    std::string host;
    int port;
    std::string user, password;
    int rate;  // receive audio, Hz
    std::string serial;
    int baud;
    std::string audio;  // sound input id ("" = default)
    std::string model;  // "IC-705" ("" = not known)
    unsigned char civ;  // CI-V address (0 = from the model, or asked)
    // The CI-V address to use: civ, else the model's, else 0 (broadcast).
    unsigned char address() const;
    // "" if it can be used, else why not ("no address", ...).
    std::string problem() const;
};

class Profiles {
public:
    // Loads path (missing: empty, true).  False + error if unreadable.
    bool load(const std::string& path, std::string& error);
    // Writes the file (atomically, mode 0600).
    bool save(const std::string& path, std::string& error) const;

    const std::vector<Profile>& all() const { return list_; }
    int find(const std::string& name) const;  // index, or -1 (case ignored)
    // Adds or replaces (by oldName; "" = a new one).  False + error if the
    // name is not valid or is taken by another profile.
    bool put(const std::string& oldName, const Profile& p, std::string& error);
    bool remove(const std::string& name);

    static bool validName(const std::string& name);

private:
    std::vector<Profile> list_;
};

}  // namespace icom

#endif
