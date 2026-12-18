// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Store.cpp
//  Layer:  Application (what is kept between runs)
//
//  What this file does
//  -------------------
//  Implementation of Store.h: the settings file (a small INI reader and
//  writer) and the CSV logbook.  Saving writes a new temporary file (O_EXCL,
//  0600) and renames it over the old one, so a crash never leaves a
//  half-written file and a symbolic link planted at the temporary's name is
//  never followed.  Also --backup / --restore and the other files of the
//  settings directory (clock.txt).
//
//  Contributing
//  ------------
//  Everything read from these files is untrusted (hand-edited, restored
//  from a backup someone sent): numbers must be finite and in range, text
//  goes through clean()/printable(), sizes are capped (kMaxFileBytes), and
//  a backup may only ever name the files in kConfigFiles: never a path.
//  Logbook fields go through csvText() (no formula injection).  Files are
//  created 0600 in a 0700 directory, never through a plain std::ofstream.
// ============================================================================
#include "Store.h"

#include "SafeText.h"

#include <sys/stat.h>
#include <fcntl.h>
#include <pwd.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <fstream>
#include <sstream>

#ifndef O_NOFOLLOW
#define O_NOFOLLOW 0
#endif
#ifndef O_CLOEXEC
#define O_CLOEXEC 0
#endif

namespace app {

namespace {

// No settings file, backup or clock file is anywhere near this big; a
// bigger one is refused instead of being read into memory.
const std::size_t kMaxFileBytes = 4u * 1024u * 1024u;
const std::size_t kMaxEntries = kMaxMemories;  // memories, labels, bands, settings
const std::size_t kMaxText = 256;       // bytes of one name, label or value

// The only files a backup may carry (and readConfigFile may read).
const char* const kConfigFiles[] = {"settings.ini", "clock.txt", "gnss.ini"};

bool isConfigFile(const std::string& name) {
    for (std::size_t i = 0; i < sizeof kConfigFiles / sizeof kConfigFiles[0]; ++i)
        if (name == kConfigFiles[i]) return true;
    return false;
}

std::string trim(const std::string& s) {
    size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n");
    return a == std::string::npos ? std::string() : s.substr(a, b - a + 1);
}

std::vector<std::string> split(const std::string& s, char sep) {
    std::vector<std::string> out;
    std::string cur;
    for (size_t i = 0; i < s.size(); ++i) {
        if (s[i] == sep) {
            out.push_back(cur);
            cur.clear();
        } else {
            cur += s[i];
        }
    }
    out.push_back(cur);
    return out;
}

std::string number(double v) {
    char b[32];
    if (!std::isfinite(v)) v = 0;
    if (v == std::floor(v) && std::fabs(v) < 1e15) std::snprintf(b, sizeof(b), "%.0f", v);
    else std::snprintf(b, sizeof(b), "%.6g", v);
    return b;
}

// A finite number, the whole text (else false).
bool parseFinite(const std::string& text, double& out) {
    std::string t = trim(text);
    if (t.empty()) return false;
    char* end = 0;
    double v = std::strtod(t.c_str(), &end);
    if (!end || *end != '\0' || !std::isfinite(v)) return false;
    out = v;
    return true;
}

// A frequency read from the file: finite, above 0, below 1 THz.
bool parseHz(const std::string& text, double& hz) { return parseFinite(text, hz) && hz > 0 && hz < 1e12; }

// mkdir -p, the directories private to the user (0700).
void makeDirs(const std::string& path) {
    for (size_t i = 1; i <= path.size(); ++i) {
        if (i == path.size() || path[i] == '/') ::mkdir(path.substr(0, i).c_str(), 0700);
    }
}

// Reads a whole (small) file; false if missing, unreadable or too big.
bool readSmallFile(const std::string& path, std::string& out, std::string& error) {
    // (O_NONBLOCK: a FIFO planted at the name can't block the open; only
    //  regular files are read)
    int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC | O_NONBLOCK);
    if (fd < 0) {
        error = "cannot read " + path + ": " + std::strerror(errno);
        return false;
    }
    struct stat st;
    if (::fstat(fd, &st) != 0 || !S_ISREG(st.st_mode)) {
        ::close(fd);
        error = path + " is not a regular file";
        return false;
    }
    if (static_cast<unsigned long long>(st.st_size) > kMaxFileBytes) {
        ::close(fd);
        error = path + " is too big (more than 4 MB): not a tuiradio file";
        return false;
    }
    out.clear();
    char buf[16384];
    for (;;) {
        ssize_t n = ::read(fd, buf, sizeof buf);
        if (n < 0 && errno == EINTR) continue;
        if (n < 0) {
            ::close(fd);
            error = "cannot read " + path + ": " + std::strerror(errno);
            return false;
        }
        if (n == 0) break;
        out.append(buf, static_cast<size_t>(n));
        if (out.size() > kMaxFileBytes) {
            ::close(fd);
            error = path + " is too big (more than 4 MB): not a tuiradio file";
            return false;
        }
    }
    ::close(fd);
    return true;
}

// $HOME, or the password database's home when $HOME is unset or relative.
std::string homeDirectory() {
    const char* home = std::getenv("HOME");
    if (home && home[0] == '/') return home;
    if (struct passwd* pw = ::getpwuid(::getuid()))
        if (pw->pw_dir && pw->pw_dir[0] == '/') return pw->pw_dir;
    return ".";
}

}  // namespace

std::string clean(const std::string& text) {
    std::string s = printable(text, false, kMaxText);
    for (size_t i = 0; i < s.size(); ++i)
        if (s[i] == '|' || s[i] == ',' || s[i] == '"') s[i] = ' ';
    return trim(s);
}

// clean(), and no leading '#', ';' or '[': text that starts a line of
// the file (a key, a memory's name) must not read back as a comment or a
// section.
std::string cleanLead(const std::string& text) {
    std::string s = clean(text);
    size_t i = 0;
    while (i < s.size() && (s[i] == '#' || s[i] == ';' || s[i] == '[' || s[i] == ' ')) ++i;
    return s.substr(i);
}

std::string utcNow() {
    std::time_t now = std::time(0);
    char b[32];
    std::tm t;
    if (!::gmtime_r(&now, &t)) return "1970-01-01 00:00:00";
    std::strftime(b, sizeof(b), "%Y-%m-%d %H:%M:%S", &t);
    return b;
}

// TUIRADIO_CONFIG (tests), else $XDG_CONFIG_HOME/tuiradio (an absolute
// path only, as the XDG spec says), else ~/.config/tuiradio.  An empty
// variable counts as unset (never "/settings.ini" at the root).
std::string Store::directory() {
    if (const char* o = std::getenv("TUIRADIO_CONFIG"))
        if (*o) return o;
    if (const char* x = std::getenv("XDG_CONFIG_HOME"))
        if (x[0] == '/') return std::string(x) + "/tuiradio";
    return homeDirectory() + "/.config/tuiradio";
}

std::string Store::logPath() { return directory() + "/logbook.csv"; }

bool Store::loadText(const std::string& text, std::string& error) {
    std::istringstream in(text);
    std::string line, section;
    int lineNo = 0;
    while (std::getline(in, line)) {
        ++lineNo;
        line = trim(line);
        if (line.empty() || line[0] == '#' || line[0] == ';') continue;
        if (line[0] == '[') {
            size_t close = line.find(']');
            section = line.substr(1, close == std::string::npos ? std::string::npos : close - 1);
            continue;
        }
        if (section == "settings") {
            size_t eq = line.find('=');
            if (eq == std::string::npos || values.size() >= kMaxEntries) continue;
            std::string key = clean(line.substr(0, eq));
            if (!key.empty()) values[key] = clean(line.substr(eq + 1));
        } else if (section == "bands") {
            size_t eq = line.find('=');
            double hz;
            if (eq == std::string::npos || bandMemory.size() >= kMaxEntries || !parseHz(line.substr(eq + 1), hz)) continue;
            std::string key = clean(line.substr(0, eq));
            if (!key.empty()) bandMemory[key] = hz;
        } else if (section == "memories") {
            std::vector<std::string> f = split(line, '|');
            if (f.size() < 3 || memories.size() >= kMaxEntries) continue;
            Memory m;
            m.name = clean(f[0]);
            if (!parseHz(f[1], m.hz)) continue;
            if (!dsp::parseMode(trim(f[2]), m.mode)) m.mode = dsp::Mode::AM;
            m.bandwidth = 0;
            double bw;
            if (f.size() > 3 && parseFinite(f[3], bw) && bw > 0 && bw < 1e9) m.bandwidth = bw;
            m.list = f.size() > 4 ? cleanLead(f[4]) : std::string();
            if (m.list.empty()) m.list = kDefaultList;
            if (!findList(m.list) && lists.size() >= kMaxLists) continue;
            ensureList(m.list);
            memories.push_back(m);
        } else if (section == "lists") {
            std::vector<std::string> f = split(line, '|');
            const std::string name = cleanLead(f[0]);
            if (name.empty() || lists.size() >= kMaxLists) continue;
            ensureList(name);
            findList(name)->shown = !(f.size() > 1 && trim(f[1]) == "0");
        } else if (section == "labels") {
            size_t bar = line.find('|');
            if (bar == std::string::npos || labels.size() >= kMaxEntries) continue;
            Label l;
            if (!parseHz(line.substr(0, bar), l.hz)) continue;
            l.text = clean(line.substr(bar + 1));
            if (!l.text.empty()) labels.push_back(l);
        } else {
            error = "settings.ini line " + std::to_string(lineNo) + ": outside a known section (ignored)";
        }
    }
    std::sort(labels.begin(), labels.end(), [](const Label& a, const Label& b) { return a.hz < b.hz; });
    ensureList(kDefaultList);
    return true;
}

bool Store::load(std::string& error) {
    std::string path = directory() + "/settings.ini", text, readError;
    if (::access(path.c_str(), F_OK) != 0) return true;  // first run
    if (!readSmallFile(path, text, readError)) {
        error = readError;
        return false;
    }
    return loadText(text, error);
}

std::string Store::saveText() const {
    std::ostringstream out;
    out << "# tuiradio settings (written on exit; safe to edit while tuiradio is closed)\n\n[settings]\n";
    for (std::map<std::string, std::string>::const_iterator i = values.begin(); i != values.end(); ++i)
        out << clean(i->first) << "=" << clean(i->second) << "\n";
    out << "\n[bands]\n";
    for (std::map<std::string, double>::const_iterator i = bandMemory.begin(); i != bandMemory.end(); ++i)
        out << clean(i->first) << "=" << number(i->second) << "\n";
    out << "\n[lists]\n# name|shown on the spectrum (1/0)\n";
    for (size_t i = 0; i < lists.size(); ++i) out << cleanLead(lists[i].name) << "|" << (lists[i].shown ? 1 : 0) << "\n";
    out << "\n[memories]\n# name|frequency Hz|mode|filter Hz (0 = default)|list\n";
    for (size_t i = 0; i < memories.size(); ++i)
        out << clean(memories[i].name) << "|" << number(memories[i].hz) << "|" << dsp::modeName(memories[i].mode) << "|"
            << number(memories[i].bandwidth) << "|"
            << cleanLead(memories[i].list.empty() ? std::string(kDefaultList) : memories[i].list) << "\n";
    out << "\n[labels]\n# frequency Hz|text\n";
    for (size_t i = 0; i < labels.size(); ++i) out << number(labels[i].hz) << "|" << clean(labels[i].text) << "\n";
    return out.str();
}

bool Store::save(std::string& error) const {
    std::string dir = directory();
    makeDirs(dir);
    return writeFileAtomic(dir + "/settings.ini", saveText(), 0600, error);
}

std::string Store::get(const std::string& key, const std::string& fallback) const {
    std::map<std::string, std::string>::const_iterator i = values.find(key);
    return i == values.end() ? fallback : i->second;
}

double Store::getNumber(const std::string& key, double fallback) const {
    std::map<std::string, std::string>::const_iterator i = values.find(key);
    double v;
    if (i == values.end() || !parseFinite(i->second, v)) return fallback;
    return v;
}

int Store::getInt(const std::string& key, int lo, int hi, int fallback) const {
    double v = getNumber(key, fallback);
    v = std::max(static_cast<double>(lo), std::min(static_cast<double>(hi), v));
    return static_cast<int>(v);
}

void Store::set(const std::string& key, const std::string& value) { values[cleanLead(key)] = clean(value); }
void Store::setNumber(const std::string& key, double value) { values[cleanLead(key)] = number(value); }

void Store::addMemory(const Memory& m) {
    Memory c = m;
    c.name = cleanLead(m.name);
    c.list = cleanLead(m.list);
    if (c.list.empty()) c.list = kDefaultList;
    if (!findList(c.list) && lists.size() >= kMaxLists) return;
    ensureList(c.list);
    for (size_t i = 0; i < memories.size(); ++i) {
        if (memories[i].name == c.name && memories[i].list == c.list) {
            memories[i] = c;
            return;
        }
    }
    if (memories.size() < kMaxEntries) memories.push_back(c);
}

MemoryList* Store::findList(const std::string& name) {
    for (size_t i = 0; i < lists.size(); ++i)
        if (lists[i].name == name) return &lists[i];
    return 0;
}

void Store::ensureList(const std::string& name) {
    const std::string n = cleanLead(name);
    if (n.empty() || findList(n) || lists.size() >= kMaxLists) return;
    MemoryList l = {n, true};
    lists.push_back(l);
}

bool Store::renameList(const std::string& from, const std::string& to) {
    const std::string n = cleanLead(to);
    MemoryList* l = findList(from);
    if (!l || n.empty() || findList(n)) return false;
    l->name = n;
    for (size_t i = 0; i < memories.size(); ++i)
        if (memories[i].list == from) memories[i].list = n;
    return true;
}

bool Store::removeList(const std::string& name) {
    if (lists.size() <= 1 || !findList(name)) return false;
    for (size_t i = 0; i < lists.size(); ++i)
        if (lists[i].name == name) {
            lists.erase(lists.begin() + static_cast<std::ptrdiff_t>(i));
            break;
        }
    std::vector<Memory> kept;
    for (size_t i = 0; i < memories.size(); ++i)
        if (memories[i].list != name) kept.push_back(memories[i]);
    memories.swap(kept);
    return true;
}

std::vector<std::size_t> Store::memoriesIn(const std::string& list) const {
    std::vector<std::size_t> out;
    for (size_t i = 0; i < memories.size(); ++i)
        if (memories[i].list == list) out.push_back(i);
    return out;
}

bool Store::readFile(const std::string& path, std::string& content, std::string& error) {
    return readSmallFile(path, content, error);
}

void Store::addLabel(double hz, const std::string& text) {
    removeLabelNear(hz, 500);
    Label l = {hz, clean(text)};
    if (l.text.empty() || !std::isfinite(hz) || labels.size() >= kMaxEntries) return;
    labels.push_back(l);
    std::sort(labels.begin(), labels.end(), [](const Label& a, const Label& b) { return a.hz < b.hz; });
}

bool Store::removeLabelNear(double hz, double within) {
    for (size_t i = 0; i < labels.size(); ++i) {
        if (std::fabs(labels[i].hz - hz) <= within) {
            labels.erase(labels.begin() + static_cast<long>(i));
            return true;
        }
    }
    return false;
}

std::string Store::logLine(const LogEntry& e) {
    char nums[96];
    std::snprintf(nums, sizeof(nums), "%.0f,%s,%.1f,%.1f", std::isfinite(e.hz) ? e.hz : 0.0, csvText(e.mode).c_str(),
                  std::isfinite(e.levelDb) ? e.levelDb : 0.0, std::isfinite(e.snrDb) ? e.snrDb : 0.0);
    return csvText(e.utc) + "," + nums + "," + csvText(e.station) + "," + csvText(e.notes) + "\n";
}

bool Store::appendLog(const LogEntry& e, std::string& error) {
    std::string dir = directory();
    makeDirs(dir);
    std::string path = logPath();
    // Appended, never rewritten; never through a symbolic link.
    int fd = ::open(path.c_str(), O_WRONLY | O_APPEND | O_CREAT | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (fd < 0) {
        error = "cannot write " + path + ": " + std::strerror(errno);
        return false;
    }
    struct stat st;
    std::string text;
    if (::fstat(fd, &st) == 0 && st.st_size == 0) text = "utc,frequency_hz,mode,level_dbfs,snr_db,station,notes\n";
    text += logLine(e);
    const char* p = text.data();
    size_t left = text.size();
    bool ok = true;
    while (left > 0) {
        ssize_t w = ::write(fd, p, left);
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0) {
            ok = false;
            break;
        }
        p += w;
        left -= static_cast<size_t>(w);
    }
    if (::close(fd) != 0) ok = false;
    if (!ok) error = "cannot write " + path;
    return ok;
}

std::vector<LogEntry> Store::parseLog(std::istream& in, std::size_t newestCount) {
    std::deque<LogEntry> all;  // only the newest are kept: a huge logbook costs no memory
    std::string line;
    bool header = true;
    while (std::getline(in, line)) {
        if (header) {
            header = false;
            if (line.compare(0, 4, "utc,") == 0) continue;
        }
        if (line.size() > 4096) continue;
        std::vector<std::string> f = split(line, ',');
        if (f.size() < 7) continue;
        LogEntry e;
        e.utc = printable(csvUnguard(f[0]), false, kMaxText);
        double v;
        e.hz = parseFinite(f[1], v) ? v : 0;
        e.mode = printable(csvUnguard(f[2]), false, kMaxText);
        e.levelDb = parseFinite(f[3], v) ? v : 0;
        e.snrDb = parseFinite(f[4], v) ? v : 0;
        e.station = printable(csvUnguard(f[5]), false, kMaxText);
        e.notes = printable(csvUnguard(f[6]), false, kMaxText);
        all.push_back(e);
        if (all.size() > newestCount) all.pop_front();
    }
    return std::vector<LogEntry>(all.rbegin(), all.rend());  // newest first
}

std::vector<LogEntry> Store::readLog(std::size_t newestCount) {
    std::ifstream in(logPath().c_str());
    return parseLog(in, newestCount);
}

bool Store::readConfigFile(const std::string& name, std::string& content, std::string& error) {
    if (!isConfigFile(name)) {
        error = "not a tuiradio settings file: " + name;
        return false;
    }
    return readSmallFile(directory() + "/" + name, content, error);
}

bool Store::writeConfigFile(const std::string& name, const std::string& content, std::string& error) {
    if (!isConfigFile(name)) {
        error = "not a tuiradio settings file: " + name;
        return false;
    }
    if (content.size() > kMaxFileBytes) {
        error = name + ": too big";
        return false;
    }
    std::string dir = directory();
    makeDirs(dir);
    return writeFileAtomic(dir + "/" + name, content, 0600, error);
}

bool Store::backup(const std::string& path, std::string& error) {
    std::string out;
    for (std::size_t i = 0; i < sizeof kConfigFiles / sizeof kConfigFiles[0]; ++i) {
        std::string text, ignored;
        if (!readConfigFile(kConfigFiles[i], text, ignored)) continue;  // (missing: nothing to keep)
        if (!text.empty() && text[text.size() - 1] != '\n') text += '\n';
        out += std::string(kBackupTag) + kConfigFiles[i] + "\n" + text;
    }
    return writeFileAtomic(path, out, 0600, error);
}

bool Store::parseBackup(const std::string& text, std::map<std::string, std::string>& files, std::string& error) {
    files.clear();
    std::istringstream in(text);
    std::string line, current;
    bool any = false;
    const std::string tag = kBackupTag;
    while (std::getline(in, line)) {
        if (!line.empty() && line[line.size() - 1] == '\r') line.erase(line.size() - 1);
        if (line.compare(0, tag.size(), tag) == 0) {
            std::string name = line.substr(tag.size());
            // Only the names tuiradio writes: never a path ("../x", "/etc/x", "a/b").
            if (!isConfigFile(name)) {
                error = "the backup names a file tuiradio never writes (\"" + printable(name, false, 80) +
                        "\"): not restored";
                files.clear();
                return false;
            }
            if (files.count(name)) {
                error = "the backup has " + name + " twice: not restored";
                files.clear();
                return false;
            }
            current = name;
            files[current];
            any = true;
            continue;
        }
        if (current.empty()) {
            if (trim(line).empty()) continue;
            error = "not a tuiradio backup (it must start with \"" + tag + "settings.ini\")";
            return false;
        }
        files[current] += line + "\n";
    }
    if (!any) {
        error = "not a tuiradio backup (no \"" + tag + "\" line)";
        return false;
    }
    return true;
}

bool Store::restore(const std::string& path, std::string& error) {
    std::string text;
    if (!readSmallFile(path, text, error)) return false;
    std::map<std::string, std::string> files;
    if (!parseBackup(text, files, error)) return false;
    // settings.ini must at least read as one (the clock file is checked by its own reader).
    std::map<std::string, std::string>::const_iterator s = files.find("settings.ini");
    if (s != files.end()) {
        Store probe;
        std::string ignored;
        probe.loadText(s->second, ignored);
        files["settings.ini"] = probe.saveText();  // rewritten clean: nothing unexpected gets through
    }
    for (std::map<std::string, std::string>::const_iterator i = files.begin(); i != files.end(); ++i)
        if (!writeConfigFile(i->first, i->second, error)) return false;
    return true;
}

}  // namespace app
