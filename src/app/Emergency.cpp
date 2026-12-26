// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Emergency.cpp
//  Layer:  App (no screen)
//
//  The emergency panel's logic (see Emergency.h, spec 6p).
// ============================================================================
#include "Emergency.h"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include "../decoders/Decoder.h"
#include "../dsp/Propagation.h"
#include "Store.h"

namespace app {
namespace emergency {

namespace {

const int R1 = kRegion1, R2 = kRegion2, R3 = kRegion3, ALL = kAllRegions;
const dsp::Mode USB = dsp::Mode::USB, LSB = dsp::Mode::LSB, NFM = dsp::Mode::NFM, AM = dsp::Mode::AM;

// Sources: IARU Centres of Activity (iaru-r1.org; "+-20 kHz, not a channel"),
// ARRL band plan (146.520, 446.000), 47 CFR 97.401 (5167.5 kHz), NWS (NOAA
// Weather Radio), ITU / USCG (maritime, aviation).  Most useful first: the
// first nine of any region are on the keys 1-9.
const Channel kChannels[] = {
    {14300000, USB, "20 m CoA; Maritime Mobile net", ALL, ""},
    {7110000, LSB, "40 m CoA", R1 | R3, ""},
    {7060000, LSB, "40 m CoA", R2, ""},
    {3760000, LSB, "80 m CoA", R1, ""},
    {3750000, LSB, "80 m CoA", R2, ""},
    {3600000, LSB, "80 m CoA", R3, ""},
    {145500000, NFM, "2 m FM calling", R1, ""},
    {146520000, NFM, "2 m FM calling (US)", R2, ""},
    {433500000, NFM, "70 cm FM calling", R1, ""},
    {162550000, NFM, "NOAA Weather WX1", R2, ""},
    {156800000, NFM, "Marine ch 16", ALL, ""},
    {121500000, AM, "Aviation distress", ALL, ""},
    {27065000, AM, "CB ch 9 emergency", ALL, ""},
    {18160000, USB, "17 m CoA", ALL, ""},
    {21360000, USB, "15 m CoA", ALL, ""},
    {7240000, LSB, "40 m CoA", R2, ""},
    {7275000, LSB, "40 m CoA", R2, ""},
    {3985000, LSB, "80 m CoA", R2, ""},
    {446000000, NFM, "70 cm FM simplex (US)", R2, ""},
    {162400000, NFM, "NOAA Weather WX2", R2, ""},
    {162475000, NFM, "NOAA Weather WX3", R2, ""},
    {162425000, NFM, "NOAA Weather WX4", R2, ""},
    {162450000, NFM, "NOAA Weather WX5", R2, ""},
    {162500000, NFM, "NOAA Weather WX6", R2, ""},
    {162525000, NFM, "NOAA Weather WX7", R2, ""},
    {144800000, NFM, "APRS", R1, "AX25"},
    {144390000, NFM, "APRS (US)", R2, "AX25"},
    {5167500, USB, "Alaska emergency", R2, ""},
    {2182000, USB, "Maritime distress MF", ALL, ""},
    {4125000, USB, "Maritime distress 4 MHz", ALL, ""},
    {6215000, USB, "Maritime distress 6 MHz", ALL, ""},
    {8291000, USB, "Maritime distress 8 MHz", ALL, ""},
    {12290000, USB, "Maritime distress 12 MHz", ALL, ""},
    {16420000, USB, "Maritime distress 16 MHz", ALL, ""},
    {446006250, NFM, "PMR446 ch 1", R1, ""},
    {462675000, NFM, "GMRS / FRS ch 20", R2, ""},
    // What the decoders of D75 and the distress systems on data bring.
    {169650000, NFM, "Fire, ambulance pagers (NL P2000)", R1, "PAGER"},
    {769243750, NFM, "7CALL50 public safety P25", R2, "P25"},
    {155752500, NFM, "VCALL10 public safety", R2, ""},
    {453212500, NFM, "UCALL40 public safety", R2, ""},
    {518000, USB, "NAVTEX distress, weather", ALL, "NAVTEX"},
    {2187500, USB, "DSC distress 2 MHz", ALL, "DSC"},
    {8414500, USB, "DSC distress 8 MHz", ALL, "DSC"},
    {162000000, NFM, "AIS ships, rescue beacons", ALL, "AIS"},
};
const std::size_t kChannelCount = sizeof(kChannels) / sizeof(kChannels[0]);

// Region borders (spec 6p): by longitude, roughly.
const double kRegion2EastLon = -30;   // west of 30 W: the Americas
const double kRegion1EastLon = 60;    // 30 W ... 60 E: Europe, Africa, Middle East
const double kRegion1NorthLat = 50;   // east of 60 E, north of 50 N: Russia

const char kBeg[] = "[WRAP:beg]";
const char kEnd[] = "[WRAP:end]";
const char kLf[] = "[WRAP:lf]";
const char kCrlf[] = "[WRAP:crlf]";
const char kFn[] = "[WRAP:fn ";
const char kSum[] = "[WRAP:chksum ";
const char kCompressed[] = "[b64:start]";
const std::size_t kBegLen = sizeof(kBeg) - 1;
const std::size_t kEndLen = sizeof(kEnd) - 1;

const unsigned kCrcInit = 0xFFFF;
const unsigned kCrcPoly = 0xA001;
const int kBitsPerByte = 8;

const mode_t kDirMode = 0700;
const mode_t kFileMode = 0600;
const int kMaxSameName = 1000;  // "-2" ... before giving up

bool startsWith(const std::string& s, std::size_t at, const char* prefix) {
    return s.compare(at, std::strlen(prefix), prefix) == 0;
}

std::string upper(std::string s) {
    for (std::size_t i = 0; i < s.size(); ++i)
        if (s[i] >= 'a' && s[i] <= 'z') s[i] = static_cast<char>(s[i] - 'a' + 'A');
    return s;
}

// Every '\r' just before a '\n' removed (flmsg's second try).
std::string dropCr(const std::string& s) {
    std::string r;
    r.reserve(s.size());
    for (std::size_t i = 0; i < s.size(); ++i)
        if (!(s[i] == '\r' && i + 1 < s.size() && s[i + 1] == '\n')) r += s[i];
    return r;
}

// One block, "[WRAP:beg]" ... "[WRAP:end]" included.
WrapBlock parseBlock(const std::string& block) {
    WrapBlock b;
    std::size_t p1 = kBegLen;
    if (startsWith(block, p1, kCrlf)) p1 += sizeof(kCrlf) - 1;
    else if (startsWith(block, p1, kLf)) p1 += sizeof(kLf) - 1;
    const std::size_t stop = block.size() - kEndLen;
    std::size_t p2 = block.find(kSum, p1);
    std::string sum;
    if (p2 == std::string::npos || p2 > stop) p2 = stop;
    else {
        b.hasSum = true;
        const std::size_t close = block.find(']', p2);
        if (close != std::string::npos && close <= stop) sum = upper(block.substr(p2 + sizeof(kSum) - 1, close - p2 - (sizeof(kSum) - 1)));
    }
    // The checksum covers [WRAP:fn ...] onwards (flmsg): noise between the
    // line-end marker and it does not spoil a good form.
    const std::size_t fn = block.find(kFn, kBegLen);
    if (fn != std::string::npos && fn < p2) p1 = fn;
    std::string text = block.substr(p1, p2 - p1);
    b.ok = !sum.empty() && crc16Hex(text) == sum;
    if (!b.ok && !sum.empty()) {
        text = dropCr(text);
        b.ok = crc16Hex(text) == sum;
    }
    std::size_t body = 0;
    if (startsWith(text, 0, kFn)) {
        const std::size_t close = text.find(']');
        if (close != std::string::npos) {
            b.name = text.substr(sizeof(kFn) - 1, close - (sizeof(kFn) - 1));
            body = close + 1;
        }
    }
    b.body = text.substr(body);
    b.compressed = startsWith(b.body, 0, kCompressed);
    return b;
}

bool makeDir(const std::string& path) { return ::mkdir(path.c_str(), kDirMode) == 0 || errno == EEXIST; }

bool writeAll(int fd, const std::string& text) {
    const char* p = text.data();
    std::size_t left = text.size();
    while (left > 0) {
        const ssize_t w = ::write(fd, p, left);
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0) return false;
        p += w;
        left -= static_cast<std::size_t>(w);
    }
    return true;
}

std::string strf(std::time_t t, const char* format) {
    std::tm tm;
    char b[32] = "";
    if (gmtime_r(&t, &tm)) std::strftime(b, sizeof b, format, &tm);
    return b;
}

// The first n bytes of valid UTF-8 s, not cutting a character (at least one).
std::size_t cutAt(const std::string& s, std::size_t n) {
    if (s.size() <= n) return s.size();
    std::size_t k = n;
    while (k > 0 && (static_cast<unsigned char>(s[k]) & 0xC0) == 0x80) --k;
    return k > 0 ? k : n;
}

}  // namespace

std::vector<Channel> channels(int region) {
    std::vector<Channel> r;
    for (std::size_t i = 0; i < kChannelCount; ++i)
        if (region == 0 || (kChannels[i].regions & region)) r.push_back(kChannels[i]);
    return r;
}

std::vector<Channel> reachableFirst(const std::vector<Channel>& list, double lowHz, double highHz, std::size_t& reachable) {
    std::vector<Channel> in, out;
    for (std::size_t i = 0; i < list.size(); ++i)
        (list[i].hz >= lowHz && list[i].hz <= highHz ? in : out).push_back(list[i]);
    reachable = in.size();
    in.insert(in.end(), out.begin(), out.end());
    return in;
}

int regionOf(double lat, double lon) {
    if (lon < kRegion2EastLon) return kRegion2;
    if (lon < kRegion1EastLon) return kRegion1;
    return lat >= kRegion1NorthLat ? kRegion1 : kRegion3;
}

int regionChoiceIndex(const std::string& choice) {
    for (int i = 0; i < kRegionChoiceCount; ++i)
        if (choice == kRegionChoices[i]) return i;
    return 0;
}

int regionFor(const std::string& choice, const std::string& locator) {
    static const int byChoice[kRegionChoiceCount] = {-1, kRegion1, kRegion2, kRegion3, 0};
    const int r = byChoice[regionChoiceIndex(choice)];
    if (r >= 0) return r;
    double lat = 0, lon = 0;
    return dsp::locatorToLatLon(locator, &lat, &lon) ? regionOf(lat, lon) : 0;
}

std::string regionName(int region) {
    if (region == kRegion1) return "Region 1";
    if (region == kRegion2) return "Region 2";
    if (region == kRegion3) return "Region 3";
    return "All regions";
}

unsigned crc16(const std::string& bytes) {
    unsigned crc = kCrcInit;
    for (std::size_t i = 0; i < bytes.size(); ++i) {
        crc ^= static_cast<unsigned char>(bytes[i]);
        for (int b = 0; b < kBitsPerByte; ++b) crc = (crc & 1) ? (crc >> 1) ^ kCrcPoly : crc >> 1;
    }
    return crc & kCrcInit;
}

std::string crc16Hex(const std::string& bytes) {
    char b[8];
    std::snprintf(b, sizeof b, "%04X", crc16(bytes));
    return b;
}

std::string wrap(const std::string& fileName, const std::string& body) {
    const std::string text = std::string(kFn) + fileName + "]" + body;
    return std::string(kBeg) + kLf + text + kSum + crc16Hex(text) + "]" + kEnd;
}

// One pass: each [WRAP:end] closes the last [WRAP:beg] before it (an earlier
// one was cut off); the buffer is cut once at the end, so hostile text full
// of markers costs time in proportion to its length.
void WrapScanner::feed(const std::string& text, std::vector<WrapBlock>& out) {
    buf_ += text;
    std::size_t pos = 0;
    for (;;) {
        const std::size_t end = buf_.find(kEnd, pos);
        if (end == std::string::npos) break;
        const std::size_t beg = end >= kBegLen ? buf_.rfind(kBeg, end - kBegLen) : std::string::npos;
        if (beg != std::string::npos && beg >= pos && end + kEndLen - beg <= kWrapMaxBytes)
            out.push_back(parseBlock(buf_.substr(beg, end + kEndLen - beg)));
        pos = end + kEndLen;
    }
    const std::size_t beg = buf_.rfind(kBeg);
    if (beg != std::string::npos && beg >= pos) {
        pos = beg;  // an open block: kept, unless already too long
        if (buf_.size() - pos > kWrapMaxBytes) pos = buf_.size();
    } else if (buf_.size() - pos > kBegLen - 1) {
        pos = buf_.size() - (kBegLen - 1);  // only what could start a marker
    }
    buf_.erase(0, pos);
}

bool RateLimit::allow(double now) {
    if (now - start_ >= window_ || now < start_) {
        start_ = now;
        used_ = 0;
    }
    if (used_ < count_) {
        ++used_;
        return true;
    }
    ++dropped_;
    return false;
}

int RateLimit::takeDropped() {
    const int d = dropped_;
    dropped_ = 0;
    return d;
}

void LineGatherer::feed(const std::string& text, double now, std::vector<std::string>& out) {
    for (std::size_t i = 0; i < text.size(); ++i) {
        if (text[i] == '\n' || text[i] == '\r') {
            if (!line_.empty()) out.push_back(line_);
            line_.clear();
            continue;
        }
        line_ += text[i];
        if (line_.size() > kRxLineBytes) {
            const std::size_t k = cutAt(line_, kRxLineBytes);
            out.push_back(line_.substr(0, k));
            line_.erase(0, k);
        }
    }
    if (!text.empty()) last_ = now;
}

void LineGatherer::flush(double now, std::vector<std::string>& out, bool force) {
    if (line_.empty() || (!force && now - last_ < kRxIdleSeconds)) return;
    out.push_back(line_);
    line_.clear();
}

std::string directory() { return Store::directory() + "/emergency"; }
std::string formsDirectory() { return directory() + "/forms"; }
std::string utcStamp(std::time_t t) { return strf(t, "%Y-%m-%d %H:%M:%SZ"); }
std::string logPath(std::time_t t) { return directory() + "/emergency-" + strf(t, "%Y%m%d") + ".log"; }

bool appendLog(const std::string& tag, const std::string& text, std::time_t t, std::string& error) {
    makeDir(Store::directory());
    makeDir(directory());
    const std::string path = logPath(t);
    std::string clean = dec::safeText(text);
    std::string lines;
    const std::string head = utcStamp(t) + " " + tag;
    do {
        const std::size_t k = cutAt(clean, kRxLineBytes);
        lines += head + (k ? " " + clean.substr(0, k) : std::string()) + "\n";
        clean.erase(0, k);
    } while (!clean.empty());
    // Appended, never rewritten; never through a symbolic link.
    const int fd = ::open(path.c_str(), O_WRONLY | O_APPEND | O_CREAT | O_NOFOLLOW | O_CLOEXEC, kFileMode);
    if (fd < 0) {
        error = "cannot write " + path + ": " + std::strerror(errno);
        return false;
    }
    bool ok = writeAll(fd, lines);
    if (::close(fd) != 0) ok = false;
    if (!ok) error = "cannot write " + path;
    return ok;
}

bool saveForm(const std::string& name, const std::string& content, std::time_t t, std::string& path, std::string& error) {
    makeDir(Store::directory());
    makeDir(directory());
    makeDir(formsDirectory());
    std::string safe = dec::safeName(name);
    if (safe.empty()) safe = "form";
    const std::string base = formsDirectory() + "/" + strf(t, "%Y%m%d-%H%M%S") + "-";
    for (int n = 1; n <= kMaxSameName; ++n) {
        path = base + (n == 1 ? safe : std::to_string(n) + "-" + safe);
        // A new file only: never over another one, never through a link.
        const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, kFileMode);
        if (fd < 0) {
            if (errno == EEXIST) continue;
            error = "cannot write " + path + ": " + std::strerror(errno);
            return false;
        }
        bool ok = writeAll(fd, content);
        if (::close(fd) != 0) ok = false;
        if (!ok) error = "cannot write " + path;
        return ok;
    }
    error = "too many files named " + safe;
    return false;
}

Ics213 ics213Now(std::time_t t) {
    Ics213 f;
    f.date = strf(t, "%Y-%m-%d");
    f.time = strf(t, "%H:%MZ");
    return f;
}

std::string ics213Text(const Ics213& f) {
    const std::string fields[][2] = {{"Incident name", f.incident}, {"To", f.to},          {"From", f.from},
                                     {"Subject", f.subject},        {"Date", f.date},      {"Time", f.time},
                                     {"Message", f.message},        {"Approved by", f.approvedBy}, {"Reply", f.reply}};
    std::string r = "ICS-213 GENERAL MESSAGE (copied by hand in TUIRadio)\n";
    for (std::size_t i = 0; i < sizeof(fields) / sizeof(fields[0]); ++i)
        r += fields[i][0] + ": " + dec::safeText(fields[i][1], &fields[i][1] == &fields[6][1]) + "\n";  // (the message keeps its lines)
    return r;
}

}  // namespace emergency
}  // namespace app
