// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Bookmarks.h
//  Layer:  Application (the Frequency Manager's files, D36)
//
//  What this file does
//  -------------------
//  Moves bookmark lists between TUIRadio's memories (app::Store) and SDR++'s
//  Frequency Manager JSON:
//    importBookmarks()  a list export {"bookmarks": {...}} into one list, or
//                       SDR++'s frequency_manager_config.json {"lists": ...}
//                       (every list, merged by name);
//    exportBookmarks()  one list as {"bookmarks": {...}}.
//  SDR++'s mode numbers: 0 NFM, 1 WFM, 2 AM, 3 DSB, 4 USB, 5 CW, 6 LSB, 7 RAW.
//  The file is untrusted (D31): read with app::Json, names cleaned, a
//  bookmark with no usable frequency skipped, counts capped by the Store.
// ============================================================================
#ifndef TUIRADIO_APP_BOOKMARKS_H
#define TUIRADIO_APP_BOOKMARKS_H

#include <string>

#include "Store.h"

namespace app {

struct ImportResult {
    int added;      // bookmarks added or replaced
    int skipped;    // bookmarks without a usable frequency
    int lists;      // lists touched
};

// false + error when the text is not JSON or not an SDR++ bookmark file.
bool importBookmarks(const std::string& text, const std::string& intoList, Store& store, ImportResult& result,
                     std::string& error);
std::string exportBookmarks(const Store& store, const std::string& list);

// SDR++'s mode number for a mode, and back (false for an unknown number).
int sdrppMode(dsp::Mode m);
bool fromSdrppMode(int n, dsp::Mode& m);

// Where SDR++ keeps its Frequency Manager (to offer it as the import path).
std::string sdrppBookmarksPath();

}  // namespace app

#endif
