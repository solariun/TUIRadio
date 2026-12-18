// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Store.h
//  Layer:  Library libtuiradio-gnss (public header)
//
//  What this file does
//  -------------------
//  What the receiver remembers between runs, for warm and hot starts
//  (spec R6q.9): ephemerides, almanacs, the ionosphere and UTC parameters,
//  the last fix and each receiver's clock drift.  A plain text file
//  (`gnss.ini`), one `key=values` per line, written by write-then-rename
//  and read as hostile input (D31): line and file lengths bounded, every
//  number checked to be finite and in range, unknown keys ignored, a bad
//  line skipped (never the whole file trusted half-read).
//
//  How it fits in
//  --------------
//  TUIRadio loads it when GNSS starts and saves it when GNSS stops and
//  every few minutes; Receiver::load / Receiver::store convert.
//
//  Contributing
//  ------------
//  Keep the format line-oriented and versioned (`version=1`).  Fuzzed in
//  tests/test_security_decoders.cpp; round trip in tests/test_gnss.cpp.
// ============================================================================
#ifndef TUIRADIO_GNSS_STORE_H
#define TUIRADIO_GNSS_STORE_H

#include <map>
#include <string>
#include <vector>

#include "gnss/Gnss.h"

namespace gnss {

struct StoreData {
    StoreData();
    std::vector<Ephemeris> ephemerides;
    std::vector<Almanac> almanacs;
    Iono iono;
    Utc utc;
    bool haveFix;
    double fixEcef[3];
    double fixUnix;                        // when the fix was made (UTC)
    std::map<std::string, double> drifts;  // receiver id -> ppm (positive: fast)
};

const std::size_t kStoreMaxBytes = 256 * 1024;
const std::size_t kStoreMaxLine = 1024;

std::string formatStore(const StoreData& d);
// Every number of `e` finite and inside what the LNAV message can carry (the
// store's and the RINEX reader's check on untrusted orbits).
bool ephemerisPlausible(const Ephemeris& e);
// Reads what it can; false (and nothing changed) only when the text is not
// a store at all (no `version=1`, or too large).
bool parseStore(const std::string& text, StoreData& d);
bool saveStore(const std::string& path, const StoreData& d);
bool loadStore(const std::string& path, StoreData& d);

}  // namespace gnss

#endif
