// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Store.h
//  Layer:  Application (what is kept between runs)
//
//  What this file does
//  -------------------
//  app::Store keeps, in $XDG_CONFIG_HOME/tuiradio (or ~/.config/tuiradio):
//    settings.ini   the last frequency, mode, volume, theme ... ([settings]),
//                   the memories ([memories]), the frequency labels
//                   ([labels]) and each band's last frequency ([bands])
//    logbook.csv    the log, one line per entry (UTC time, frequency, mode,
//                   level, SNR, station, notes), appended, never rewritten,
//                   readable by any spreadsheet
//
//  Format of settings.ini (plain text, safe to edit by hand):
//      [settings]
//      frequency=94000000
//      mode=WFM
//      [memories]
//      GLOW FM|94000000|WFM|0
//      [labels]
//      99400000|Veronica
//  Text fields never contain '|' or line breaks (they are replaced by
//  spaces on the way in).
//
//  Contributing
//  ------------
//  These files are untrusted input (hand-edited, or restored from a backup
//  someone sent): see Store.cpp's rules (sizes capped, numbers finite, text
//  printable, a backup names only kConfigFiles, files 0600 written
//  atomically).
// ============================================================================
#ifndef TUIRADIO_APP_STORE_H
#define TUIRADIO_APP_STORE_H

#include <istream>
#include <map>
#include <string>
#include <vector>

#include "../dsp/Receiver.h"

namespace app {

struct Memory {
    std::string name;
    double hz;
    dsp::Mode mode;
    double bandwidth;  // 0 = the mode's default
    std::string list;  // the Frequency Manager's list ("" = kDefaultList, D36)
};

// A named list of memories (bookmarks); shown = drawn on the spectrum.
struct MemoryList {
    std::string name;
    bool shown;
};
const char* const kDefaultList = "General";
const std::size_t kMaxMemories = 10000;  // memories in all lists (more are dropped)
const std::size_t kMaxLists = 256;

struct Label {
    double hz;
    std::string text;
};

struct LogEntry {
    std::string utc;      // "2026-11-25 14:03:07"
    double hz;
    std::string mode;     // "WFM", or "RTTY" etc. when a decoder was on
    double levelDb, snrDb;
    std::string station;  // RDS name, or what the user typed
    std::string notes;
};

// The line that starts each file in a --backup file.
const char* const kBackupTag = "#tuiradio-backup ";

class Store {
public:
    // The directory (created on save).  TUIRADIO_CONFIG overrides it (tests).
    static std::string directory();

    // Reads settings.ini; a missing file is not an error.
    bool load(std::string& error);
    bool save(std::string& error) const;
    // The same, from / to text (load() and save() use them; tests too).
    bool loadText(const std::string& text, std::string& error);
    std::string saveText() const;

    // [settings] values.
    std::string get(const std::string& key, const std::string& fallback = std::string()) const;
    double getNumber(const std::string& key, double fallback) const;
    // A whole number in [lo, hi]: the saved value clamped (as a double, so
    // 1e300 never overflows an int), fallback when missing or not a number.
    int getInt(const std::string& key, int lo, int hi, int fallback) const;
    void set(const std::string& key, const std::string& value);
    void setNumber(const std::string& key, double value);
    bool has(const std::string& key) const { return values.count(key) != 0; }

    std::map<std::string, std::string> values;
    std::map<std::string, double> bandMemory;  // band name -> last frequency
    std::vector<Memory> memories;              // in the order added
    std::vector<MemoryList> lists;             // in the order made (at least kDefaultList after load)
    std::vector<Label> labels;                 // sorted by frequency

    // Memories and labels helpers.
    void addMemory(const Memory& m);           // replaces one with the same name in the same list
    // Lists (D36): a missing one is made (shown); renaming moves its
    // memories (false if the new name is taken or empty); removing a list
    // removes its memories (the last list is never removed).
    MemoryList* findList(const std::string& name);
    void ensureList(const std::string& name);
    bool renameList(const std::string& from, const std::string& to);
    bool removeList(const std::string& name);
    std::vector<std::size_t> memoriesIn(const std::string& list) const;  // indices into memories
    void addLabel(double hz, const std::string& text);  // replaces one within 500 Hz
    bool removeLabelNear(double hz, double within);

    // The logbook.
    static bool appendLog(const LogEntry& entry, std::string& error);
    static std::vector<LogEntry> readLog(std::size_t newestCount);
    static std::vector<LogEntry> parseLog(std::istream& in, std::size_t newestCount);
    static std::string logLine(const LogEntry& entry);  // one CSV line (with '\n')
    static std::string logPath();

    // The other files of the directory, by name: only "settings.ini" and
    // "clock.txt" (anything else, a path included, is refused).  Read: at
    // most 4 MB.  Written atomically, 0600.
    static bool readConfigFile(const std::string& name, std::string& content, std::string& error);
    // Any file the user names (an import): a regular file of at most 4 MB.
    static bool readFile(const std::string& path, std::string& content, std::string& error);
    static bool writeConfigFile(const std::string& name, const std::string& content, std::string& error);

    // --backup FILE: settings.ini and clock.txt as one text file (0600).
    static bool backup(const std::string& path, std::string& error);
    // --restore FILE: only the files above, each written atomically; a
    // backup naming anything else (a path, "../x") is refused as a whole.
    static bool restore(const std::string& path, std::string& error);
    // A backup's text split into its files (false + error if it is not one).
    static bool parseBackup(const std::string& text, std::map<std::string, std::string>& files, std::string& error);
};

// "2026-11-25 14:03:07" (UTC now).
std::string utcNow();
// A field made safe for the files and the screen: printable (no control
// characters), no '|', ',', '"', at most 256 bytes, trimmed.
std::string clean(const std::string& text);
// clean() without a leading "#", ";" or "[" (keys and memory names: they
// start a line of the file).
std::string cleanLead(const std::string& text);

}  // namespace app

#endif
