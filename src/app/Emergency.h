// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Emergency.h
//  Layer:  App (no screen)
//
//  What this file does
//  -------------------
//  The emergency panel's logic (D61, spec 6p), with no drawing:
//    - the built-in emergency and calling channels, by IARU region, most
//      useful first, and the region worked out from a locator;
//    - flmsg's wrapped forms found in received text ([WRAP:beg] ...
//      [WRAP:end]) and checked by their CRC-16 (CRC-16/MODBUS, as flmsg);
//    - received text gathered into whole lines for the log;
//    - the emergency log and the saved forms, in Store::directory()/emergency:
//      appended, never overwritten, never through a symbolic link.
//
//  How it fits in
//  --------------
//  Ui owns one WrapScanner and one LineGatherer while the emergency session
//  runs and feeds them the decoder's text; it shows the channels and calls
//  appendLog() / saveForm().  Text from the air is untrusted: every line
//  written passes dec::safeText, every file name dec::safeName.
// ============================================================================
#ifndef TUIRADIO_APP_EMERGENCY_H
#define TUIRADIO_APP_EMERGENCY_H

#include <cstddef>
#include <ctime>
#include <string>
#include <vector>

#include "../dsp/Mode.h"

namespace app {
namespace emergency {

// IARU regions as bits; 0 (= kAllRegions for channels()) means every region.
const int kRegion1 = 1;
const int kRegion2 = 2;
const int kRegion3 = 4;
const int kAllRegions = kRegion1 | kRegion2 | kRegion3;

struct Channel {
    double hz;
    dsp::Mode mode;
    const char* what;     // "20 m CoA; Maritime Mobile net"
    int regions;          // kRegion1 | ...
    const char* decoder;  // a decoder to start ("AX25"), or "" (none)
};

// The channels of `region` (one of kRegion1..3; 0 or kAllRegions = all), in
// the table's order (the most useful first).
std::vector<Channel> channels(int region);

// The receiver tunes lowHz..highHz: the channels it reaches first (table
// order kept), then the rest; `reachable` = how many it reaches.
std::vector<Channel> reachableFirst(const std::vector<Channel>& list, double lowHz, double highHz, std::size_t& reachable);

// The region at a place (approximate: by longitude, see spec 6p).
int regionOf(double latDeg, double lonDeg);

// The region choice saved as "emergency_region": "auto", "r1", "r2", "r3",
// "all" (anything else = "auto").  Auto = from the locator; no locator = all.
const char* const kRegionChoices[] = {"auto", "r1", "r2", "r3", "all"};
const int kRegionChoiceCount = 5;
int regionChoiceIndex(const std::string& choice);  // 0 ... kRegionChoiceCount-1
int regionFor(const std::string& choice, const std::string& locator);  // 0 = all
std::string regionName(int region);  // "Region 2", "All regions"

// ---- flmsg wrap
// CRC-16/MODBUS (init 0xFFFF, reflected polynomial 0xA001, no final XOR).
unsigned crc16(const std::string& bytes);
std::string crc16Hex(const std::string& bytes);  // 4 upper-case hex digits
// A wrapped block as flmsg writes it (LF line ends): for the demo and tests.
std::string wrap(const std::string& fileName, const std::string& body);

// At most this many bytes from [WRAP:beg] to [WRAP:end]; more drops the block.
const std::size_t kWrapMaxBytes = 64 * 1024;

struct WrapBlock {
    WrapBlock() : ok(false), compressed(false), hasSum(false) {}
    std::string name;  // as sent (untrusted: pass it through dec::safeName)
    std::string body;  // the file's content, as sent
    bool ok;           // the checksum matched
    bool compressed;   // flmsg's compressed form ([b64:start]): not read here
    bool hasSum;       // it carried a [WRAP:chksum ...] (else: noise, not saved)
};

// At most kMaxFormsPerWindow forms saved per kFormWindowSeconds; the rest
// are counted (a flood of tiny blocks must not fill the disk).
const int kMaxFormsPerWindow = 20;
const double kFormWindowSeconds = 60;

class RateLimit {
public:
    RateLimit(int count, double windowSeconds) : count_(count), window_(windowSeconds), start_(-1e300), used_(0), dropped_(0) {}
    // True when one more fits in the window that `now` is in.
    bool allow(double now);
    // How many were refused since the last call (then 0).
    int takeDropped();

private:
    int count_;
    double window_, start_;
    int used_, dropped_;
};

class WrapScanner {
public:
    // Text as it arrives (any pieces); whole blocks found are appended to out.
    void feed(const std::string& text, std::vector<WrapBlock>& out);
    void reset() { buf_.clear(); }
    std::size_t buffered() const { return buf_.size(); }

private:
    std::string buf_;
};

// ---- received text in lines
// At most this many bytes in a log line (longer text is cut into lines).
const std::size_t kRxLineBytes = 200;
// A line with no '\n' is written after this many seconds of quiet.
const double kRxIdleSeconds = 5;

class LineGatherer {
public:
    LineGatherer() : last_(0) {}
    // Text as it arrives at time `now` (seconds); whole lines to out.
    void feed(const std::string& text, double now, std::vector<std::string>& out);
    // A pending line, once quiet for kRxIdleSeconds (or at once with force).
    void flush(double now, std::vector<std::string>& out, bool force = false);

private:
    std::string line_;
    double last_;
};

// ---- files
std::string directory();                 // Store::directory() + "/emergency"
std::string formsDirectory();            // directory() + "/forms"
std::string utcStamp(std::time_t t);     // "2026-12-12 14:31:02Z"
std::string logPath(std::time_t t);      // directory()/emergency-YYYYMMDD.log (UTC)
// Appends "YYYY-MM-DD HH:MM:SSZ TAG text" lines: text through dec::safeText
// (one line), cut at kRxLineBytes on character boundaries.
bool appendLog(const std::string& tag, const std::string& text, std::time_t t, std::string& error);
// formsDirectory()/YYYYMMDD-HHMMSS-NAME (NAME through dec::safeName, "form"
// when empty), "-2", "-3" ... rather than over another file.  path = where.
bool saveForm(const std::string& name, const std::string& content, std::time_t t, std::string& path, std::string& error);

// ---- ICS-213 (General Message), copied by hand
struct Ics213 {
    std::string incident, to, from, subject, date, time, message, approvedBy, reply;
};
Ics213 ics213Now(std::time_t t);                // date and time filled in (UTC)
// "Label: value" lines, values through dec::safeText (the message keeps its line breaks).
std::string ics213Text(const Ics213& form);

}  // namespace emergency
}  // namespace app

#endif
