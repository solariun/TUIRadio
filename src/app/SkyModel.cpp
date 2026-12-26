// ============================================================================
//  TUIRadio - a software-defined radio receiver in the terminal.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/SkyModel.cpp
//  Layer:  Application
//
//  See SkyModel.h.
// ============================================================================
#include "SkyModel.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>

#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include "Store.h"

extern char** environ;

namespace app {

namespace {

const double kUpdateSeconds = 1, kRingSeconds = 60;
const std::size_t kRings = 24;          // orbits drawn at once
const double kRingElevation = 20;       // of satellites this high
const double kOldOrbitDays = 7;         // low orbits drift off after about a week
const double kDaySeconds = 86400;
const double kHeardKeep = 3600;
const mode_t kFileMode = 0600;
const double kRenewedSeconds = 7200, kAskAgainSeconds = 300;
const char kConnectSeconds[] = "10";
const char kFetchSeconds[] = "40";      // for each address
const char kFetchBytes[] = "8388608";

// CelesTrak's sets: the telephones' Starlinks, then what else is worth seeing.
const char* const kSources[] = {"https://celestrak.org/NORAD/elements/gp.php?NAME=%5BDTC%5D&FORMAT=tle",
                                "https://celestrak.org/NORAD/elements/gp.php?GROUP=stations&FORMAT=tle",
                                "https://celestrak.org/NORAD/elements/gp.php?GROUP=weather&FORMAT=tle",
                                "https://celestrak.org/NORAD/elements/gp.php?GROUP=amateur&FORMAT=tle",
                                "https://celestrak.org/NORAD/elements/gp.php?GROUP=iridium-NEXT&FORMAT=tle",
                                "https://celestrak.org/NORAD/elements/gp.php?GROUP=gnss&FORMAT=tle",
                                "https://celestrak.org/NORAD/elements/gp.php?GROUP=geo&FORMAT=tle"};

std::string dateOf(double t) {
    const std::time_t s = static_cast<std::time_t>(t);
    std::tm tm;
    char b[16] = "";
    if (gmtime_r(&s, &tm)) std::strftime(b, sizeof b, "%Y-%m-%d", &tm);
    return b;
}

}  // namespace

SkyModel::SkyModel() : updated_(-1e9), ringed_(-1e9), dialHz_(0), asked_(0), child_(0) { state_.note = "no orbits yet: Orbits fetches them from celestrak.org"; }

SkyModel::~SkyModel() {
    if (child_ > 0) {
        ::kill(child_, SIGTERM);
        ::waitpid(child_, 0, 0);
        ::unlink(partial_.c_str());
    }
}

std::string SkyModel::path() { return Store::directory() + "/satellites.tle"; }

void SkyModel::load() {
    updated_ = ringed_ = -1e9;
    struct stat st;
    if (::stat(path().c_str(), &st) != 0) return;
    std::vector<Satellite> list;
    OrbitsReport report;
    std::string error;
    if (!readOrbits(path(), list, report, error) || list.empty()) {
        state_.note = "orbits not read: " + (error.empty() ? std::string("nothing in the file") : error);
        return;
    }
    satellites_.swap(list);
    state_.satellites = satellites_.size();
    double newest = 0;
    for (std::size_t i = 0; i < satellites_.size(); ++i) newest = std::max(newest, satellites_[i].elements().epoch);
    state_.note = "orbits of " + dateOf(newest);
    if (std::time(0) - newest > kOldOrbitDays * kDaySeconds) state_.note += " (old: fetch new ones)";
}

void SkyModel::update(double now, bool haveObserver, double latDeg, double lonDeg, SkyGlobe& globe) {
    if (std::fabs(now - updated_) < kUpdateSeconds) return;
    updated_ = now;
    state_.haveObserver = haveObserver;
    if (haveObserver) globe.setObserver(latDeg, lonDeg);
    else globe.clearObserver();
    const Observer here(latDeg, lonDeg, 0);
    for (std::map<int, double>::iterator i = heard_.begin(); i != heard_.end();)
        if (now - i->second > kHeardKeep) heard_.erase(i++);
        else ++i;
    std::vector<GlobeSatellite> list;
    list.reserve(satellites_.size());
    state_.overhead.clear();
    const bool rings = std::fabs(now - ringed_) >= kRingSeconds;
    std::vector<std::pair<double, std::size_t> > high;
    for (std::size_t i = 0; i < satellites_.size(); ++i) {
        GlobeSatellite g;
        if (!satellites_[i].at(now, g.state)) continue;
        g.id = satellites_[i].elements().catalog;
        g.name = satellites_[i].name();
        g.constellation = satellites_[i].constellation();
        if (haveObserver) {
            const LookAngles a = look(here, g.state);
            g.elevation = a.elevation;
            if (a.elevation > 0) {
                const std::map<int, double>::const_iterator h = heard_.find(g.id);
                const OverheadRow r = {g.id, g.name, a.elevation, a.azimuth, a.rangeKm, app::dopplerHz(a, dialHz_), h == heard_.end() ? 0 : h->second};
                state_.overhead.push_back(r);
                if (rings && a.elevation > kRingElevation) high.push_back(std::make_pair(-a.elevation, i));
            }
        }
        list.push_back(g);
    }
    globe.setSatellites(list);
    std::sort(state_.overhead.begin(), state_.overhead.end(), [](const OverheadRow& a, const OverheadRow& b) {
        return (a.heard > 0) != (b.heard > 0) ? a.heard > 0 : a.elevation > b.elevation;
    });
    if (rings) {
        ringed_ = now;
        std::sort(high.begin(), high.end());
        std::vector<GlobeOrbit> orbits;
        for (std::size_t i = 0; i < high.size() && i < kRings; ++i) {
            GlobeOrbit o;
            o.constellation = satellites_[high[i].second].constellation();
            o.time = now;
            o.ring = satellites_[high[i].second].ring(now);
            if (!o.ring.empty()) orbits.push_back(o);
        }
        globe.setOrbits(orbits);
    }
}

void SkyModel::heard(unsigned number, double now, SkyGlobe& globe) {
    const std::string name = "STARLINK-" + std::to_string(number);
    for (std::size_t i = 0; i < satellites_.size(); ++i) {
        const std::string& n = satellites_[i].name();
        if (n.compare(0, name.size(), name) != 0 || (n.size() > name.size() && n[name.size()] != ' ')) continue;
        heard_[satellites_[i].elements().catalog] = now;
        globe.heard(satellites_[i].elements().catalog, now);
        return;
    }
}

bool SkyModel::fetch(std::string& why) {
    if (child_ > 0) {
        why = "the orbits are on their way";
        return false;
    }
    // CelesTrak renews its sets every 2 hours, and shuts out who asks more.
    const double now = static_cast<double>(std::time(0));
    struct stat st;
    if (::stat(path().c_str(), &st) == 0 && std::fabs(now - static_cast<double>(st.st_mtime)) < kRenewedSeconds) {
        why = "the orbits here are less than 2 hours old: celestrak.org has no newer ones";
        return false;
    }
    if (std::fabs(now - asked_) < kAskAgainSeconds) {
        why = "celestrak.org was asked a moment ago: again in a few minutes";
        return false;
    }
    asked_ = now;
    partial_ = path() + ".part";
    ::unlink(partial_.c_str());  // (never through a link left there)
    // Opened here, not by posix_spawnp: it runs the file actions again for
    // each folder of PATH it tries (macOS), and O_EXCL fails the second time.
    const int out = ::open(partial_.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, kFileMode);
    if (out < 0) {
        why = "cannot write " + partial_ + ": " + std::strerror(errno);
        return false;
    }
    posix_spawn_file_actions_t files;
    posix_spawn_file_actions_init(&files);
    posix_spawn_file_actions_addopen(&files, 0, "/dev/null", O_RDONLY, 0);
    posix_spawn_file_actions_adddup2(&files, out, 1);
    posix_spawn_file_actions_addopen(&files, 2, "/dev/null", O_WRONLY, 0);
    // -q: no ~/.curlrc; https only, also after a redirection.
    std::vector<std::string> args = {"curl", "-q", "--silent", "--fail", "--location", "--proto", "=https", "--connect-timeout", kConnectSeconds, "--max-time", kFetchSeconds, "--max-filesize", kFetchBytes};
    for (std::size_t i = 0; i < sizeof kSources / sizeof kSources[0]; ++i) args.push_back(kSources[i]);
    std::vector<char*> argv;
    for (std::size_t i = 0; i < args.size(); ++i) argv.push_back(&args[i][0]);
    argv.push_back(0);
    pid_t pid = 0;
    const int failed = ::posix_spawnp(&pid, "curl", &files, 0, &argv[0], environ);
    posix_spawn_file_actions_destroy(&files);
    ::close(out);
    if (failed) {
        ::unlink(partial_.c_str());
        why = std::string("curl did not start: ") + std::strerror(failed);
        return false;
    }
    child_ = pid;
    return true;
}

bool SkyModel::poll(std::string& text) {
    if (child_ <= 0) return false;
    int status = 0;
    const pid_t r = ::waitpid(child_, &status, WNOHANG);
    if (r == 0 || (r < 0 && errno == EINTR)) return false;
    child_ = 0;
    // (one set refused, curl's last status: the others may still be there)
    std::vector<Satellite> list;
    OrbitsReport report;
    std::string error;
    const bool read = readOrbits(partial_, list, report, error) && !list.empty();
    // (curl failed for one set, or the answer is a stub: under half of what is here)
    if (read && list.size() < (status != 0 ? satellites_.size() : satellites_.size() / 2)) {
        ::unlink(partial_.c_str());
        text = "celestrak.org sent only part of the orbits: the ones here are kept";
        return true;
    }
    if (read && std::rename(partial_.c_str(), path().c_str()) == 0) {
        load();
        text = "orbits of " + std::to_string(list.size()) + " satellites from celestrak.org";
        return true;
    }
    ::unlink(partial_.c_str());
    text = "no orbits received (no connection, or celestrak.org is busy: try later); " + path() + " can also be put there by hand";
    return true;
}

}  // namespace app
