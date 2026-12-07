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
//      model = IC-705                    ; AUTO = the radio says which
//      civ = A4                          ; hex; AUTO = found by asking the radio
//
//  Names are unique (case ignored), printable, at most 32 characters, and
//  hold no '[' or ']'.  Values are one line each (no newline, no NUL).
//
//  icom::ProfileStore is the file as an API: list, get, add, update (and
//  rename), remove.  Each call reads the file as it is on disk and each
//  change is written back at once, so the TUI, a second TUIRadio and a
//  hand edit never undo one another:
//
//      icom::ProfileStore radios(path);
//      std::string error;
//      icom::Profile p;  p.name = "IC-705";  p.host = "192.168.1.50";
//      radios.add(p, error);                    // [IC-705] appears in the file
//      p.host = "192.168.1.51";
//      radios.update("IC-705", p, error);       // edited in place
//      radios.remove("IC-705", error);          // gone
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
    std::string model;  // "IC-705" ("" = AUTO: the radio says which)
    unsigned char civ;  // CI-V address (0 = AUTO: the radio's own, found by asking)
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

class ProfileStore {
public:
    explicit ProfileStore(const std::string& path) : path_(path) {}
    const std::string& path() const { return path_; }

    // Every profile in the file now (a missing file: none, true).
    bool list(std::vector<Profile>& out, std::string& error) const;
    // The profile called name (case ignored); false + error if none.
    bool get(const std::string& name, Profile& out, std::string& error) const;
    // A new profile (its name not taken).  Refused, with the reason, if
    // the name is not valid or the profile cannot be used (problem()).
    bool add(const Profile& p, std::string& error);
    // Replaces the profile called name with p (p.name may rename it).
    bool update(const std::string& name, const Profile& p, std::string& error);
    // Removes it; false + error if there is none.
    bool remove(const std::string& name, std::string& error);

private:
    bool write(const Profiles& ps, std::string& error) const;
    std::string path_;
};

}  // namespace icom

#endif
