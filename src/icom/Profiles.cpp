// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/icom/Profiles.cpp
//  Layer:  Library libtuiradio-icom
//
//  What this file does
//  -------------------
//  The ICOM profiles file (Profiles.h): read, written atomically (a temporary
//  file created 0600, then renamed), validated.
// ============================================================================
#include "Profiles.h"

#include "Civ.h"

#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <sstream>
#include <sys/stat.h>
#include <unistd.h>

namespace icom {

namespace {

std::string trim(const std::string& s) {
    std::size_t a = 0, b = s.size();
    while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

std::string lower(const std::string& s) {
    std::string o;
    for (std::size_t i = 0; i < s.size(); ++i) o += static_cast<char>(std::tolower(static_cast<unsigned char>(s[i])));
    return o;
}

// One line, printable (tabs and control characters dropped).
std::string clean(const std::string& s, std::size_t max = 256) {
    std::string o;
    for (std::size_t i = 0; i < s.size() && o.size() < max; ++i)
        if (static_cast<unsigned char>(s[i]) >= 0x20 && s[i] != 0x7F) o += s[i];
    return o;
}

int toInt(const std::string& s, int def, int lo, int hi) {
    char* end = 0;
    const long v = std::strtol(s.c_str(), &end, 10);
    if (end == s.c_str() || v < lo || v > hi) return def;
    return static_cast<int>(v);
}

}  // namespace

unsigned char Profile::address() const {
    if (civ) return civ;
    const Model* m = modelByName(model);
    return m ? m->address : 0;
}

std::string Profile::problem() const {
    if (!Profiles::validName(name)) return "the profile needs a name (letters, digits, spaces; at most 32)";
    if (network) {
        if (host.empty()) return "no radio address (its IP address or name)";
        if (port <= 0 || port > 65535) return "the control port is not valid (50001)";
        if (user.empty()) return "no user name (the radio's Network User)";
    } else if (serial.empty()) {
        return "no serial port chosen";
    }
    return std::string();
}

bool Profiles::validName(const std::string& name) {
    if (name.empty() || name.size() > 32 || trim(name) != name) return false;
    for (std::size_t i = 0; i < name.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(name[i]);
        if (c < 0x20 || c == 0x7F || c == '[' || c == ']' || c == '=' || c == ';' || c == '#') return false;
    }
    return true;
}

int Profiles::find(const std::string& name) const {
    for (std::size_t i = 0; i < list_.size(); ++i)
        if (lower(list_[i].name) == lower(name)) return static_cast<int>(i);
    return -1;
}

bool Profiles::put(const std::string& oldName, const Profile& in, std::string& error) {
    Profile p = in;
    p.host = clean(trim(p.host), 255);
    p.user = clean(p.user, 16);
    p.password = clean(p.password, 16);
    p.serial = clean(trim(p.serial), 255);
    p.audio = clean(p.audio, 255);
    p.model = clean(trim(p.model), 32);
    if (!validName(p.name)) {
        error = "the name must be 1-32 printable characters, without [ ] = ; #";
        return false;
    }
    const int same = find(p.name);
    const int old = oldName.empty() ? -1 : find(oldName);
    if (same >= 0 && same != old) {
        error = "there is already a profile called " + list_[static_cast<std::size_t>(same)].name;
        return false;
    }
    if (old >= 0) list_[static_cast<std::size_t>(old)] = p;
    else list_.push_back(p);
    return true;
}

bool Profiles::remove(const std::string& name) {
    const int i = find(name);
    if (i < 0) return false;
    list_.erase(list_.begin() + i);
    return true;
}

bool Profiles::load(const std::string& path, std::string& error) {
    list_.clear();
    std::ifstream f(path.c_str());
    if (!f) return true;  // none yet
    std::string line;
    Profile* cur = 0;
    std::vector<Profile> out;
    int lines = 0;
    while (std::getline(f, line)) {
        if (++lines > 10000) break;
        const std::string t = trim(line);
        if (t.empty() || t[0] == ';' || t[0] == '#') continue;
        if (t[0] == '[') {
            const std::size_t rb = t.find(']');
            const std::string name = rb == std::string::npos ? std::string() : trim(t.substr(1, rb - 1));
            cur = 0;
            if (!validName(name)) continue;
            bool dup = false;
            for (std::size_t i = 0; i < out.size(); ++i) dup = dup || lower(out[i].name) == lower(name);
            if (dup) continue;
            out.push_back(Profile());
            cur = &out.back();
            cur->name = name;
            continue;
        }
        const std::size_t eq = t.find('=');
        if (!cur || eq == std::string::npos) continue;
        const std::string k = lower(trim(t.substr(0, eq)));
        const std::string v = line.substr(line.find('=') + 1);  // (a password may start or end with a space)
        const std::string tv = trim(v);
        if (k == "link") cur->network = lower(tv) != "usb";
        else if (k == "host") cur->host = clean(tv);
        else if (k == "port") cur->port = toInt(tv, 50001, 1, 65535);
        else if (k == "user") cur->user = clean(tv, 16);
        else if (k == "password") cur->password = clean(v.size() && v[0] == ' ' ? v.substr(1) : v, 16);
        else if (k == "rate") cur->rate = toInt(tv, 48000, 8000, 48000);
        else if (k == "serial") cur->serial = clean(tv);
        else if (k == "baud") cur->baud = toInt(tv, 115200, 1200, 115200);
        else if (k == "audio") cur->audio = clean(tv);
        else if (k == "model") cur->model = lower(tv) == "auto" ? std::string() : clean(tv, 32);
        else if (k == "civ") cur->civ = lower(tv) == "auto" ? 0 : static_cast<unsigned char>(std::strtoul(tv.c_str(), 0, 16) & 0xFF);
    }
    if (f.bad()) {
        error = "cannot read " + path;
        return false;
    }
    list_.swap(out);
    return true;
}

bool Profiles::save(const std::string& path, std::string& error) const {
    std::ostringstream o;
    o << "; TUIRadio's ICOM radios (Settings > ICOM radios). It holds passwords: keep it private (mode 0600).\n";
    for (std::size_t i = 0; i < list_.size(); ++i) {
        const Profile& p = list_[i];
        char civ[8] = "AUTO";
        if (p.civ) std::snprintf(civ, sizeof civ, "%02X", p.civ);
        o << "\n[" << p.name << "]\n"
          << "link = " << (p.network ? "network" : "usb") << "\n"
          << "host = " << p.host << "\n"
          << "port = " << p.port << "\n"
          << "user = " << p.user << "\n"
          << "password = " << p.password << "\n"
          << "rate = " << p.rate << "\n"
          << "serial = " << p.serial << "\n"
          << "baud = " << p.baud << "\n"
          << "audio = " << p.audio << "\n"
          << "model = " << (p.model.empty() ? std::string("AUTO") : p.model) << "\n"
          << "civ = " << civ << "\n";
    }
    const std::string text = o.str(), tmp = path + ".tmp";
    ::unlink(tmp.c_str());
    const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_TRUNC, 0600);
    if (fd < 0) {
        error = "cannot write " + tmp;
        return false;
    }
    fchmod(fd, 0600);
    std::size_t done = 0;
    while (done < text.size()) {
        const ssize_t w = ::write(fd, text.data() + done, text.size() - done);
        if (w <= 0) break;
        done += static_cast<std::size_t>(w);
    }
    const bool ok = done == text.size() && ::fsync(fd) == 0;
    ::close(fd);
    if (!ok || std::rename(tmp.c_str(), path.c_str()) != 0) {
        ::unlink(tmp.c_str());
        error = "cannot write " + path;
        return false;
    }
    return true;
}

// ---------------------------------------------------------------- ProfileStore

bool ProfileStore::list(std::vector<Profile>& out, std::string& error) const {
    Profiles ps;
    if (!ps.load(path_, error)) return false;
    out = ps.all();
    return true;
}

bool ProfileStore::get(const std::string& name, Profile& out, std::string& error) const {
    Profiles ps;
    if (!ps.load(path_, error)) return false;
    const int i = ps.find(name);
    if (i < 0) {
        error = "there is no profile called " + name;
        return false;
    }
    out = ps.all()[static_cast<std::size_t>(i)];
    return true;
}

bool ProfileStore::add(const Profile& p, std::string& error) {
    Profiles ps;
    if (!ps.load(path_, error)) return false;
    const std::string problem = p.problem();
    if (!problem.empty()) {
        error = problem;
        return false;
    }
    return ps.put(std::string(), p, error) && write(ps, error);
}

bool ProfileStore::update(const std::string& name, const Profile& p, std::string& error) {
    Profiles ps;
    if (!ps.load(path_, error)) return false;
    if (ps.find(name) < 0) {
        error = "there is no profile called " + name;
        return false;
    }
    const std::string problem = p.problem();
    if (!problem.empty()) {
        error = problem;
        return false;
    }
    return ps.put(name, p, error) && write(ps, error);
}

bool ProfileStore::remove(const std::string& name, std::string& error) {
    Profiles ps;
    if (!ps.load(path_, error)) return false;
    if (!ps.remove(name)) {
        error = "there is no profile called " + name;
        return false;
    }
    return write(ps, error);
}

// The file's folder is made (0700) if it is not there yet.
bool ProfileStore::write(const Profiles& ps, std::string& error) const {
    const std::size_t slash = path_.rfind('/');
    if (slash != std::string::npos && slash > 0) ::mkdir(path_.substr(0, slash).c_str(), 0700);
    return ps.save(path_, error);
}

}  // namespace icom
