// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/SafeText.h
//  Layer:  Application (text and files from untrusted sources)
//
//  What this file does
//  -------------------
//  The few helpers every path from "outside" goes through:
//    printable()      text from the air (RDS PS/RT, DAB/DRM labels, AIS
//                     names, decoded text), from a network peer (SDRconnect
//                     device names) or from a file: no control characters
//                     (C0, DEL, C1), no invalid UTF-8, no bidirectional
//                     overrides, so it can't move the cursor, change the
//                     terminal's title or colours, or reorder what is shown;
//    csvText()        a field for a spreadsheet-readable file: printable,
//                     no separators, and never read as a formula
//                     (= + - @ at the start get a leading ');
//    fileNamePart()   a piece of a file name from data: [A-Za-z0-9._-] only,
//                     never "." or "..", never a '/';
//    writeFileAtomic() a whole file written to a new temporary in the same
//                     directory (O_EXCL, the mode asked) and renamed over
//                     the old one: never half-written, never through a
//                     symbolic link planted at the temporary's name;
//    createNewFile()  a new file for writing that must not exist yet
//                     (O_EXCL | O_NOFOLLOW): saved pictures, CSV, IQ.
//
//  Contributing
//  ------------
//  Any string that did not come from this program's own constants must go
//  through printable() before it reaches the terminal, a status line, a
//  log line or stdout; through csvText() before a CSV field; through
//  fileNamePart() before it is part of a path.  Files in the settings
//  directory are written with writeFileAtomic() (0600), never with a plain
//  std::ofstream.
// ============================================================================
#ifndef TUIRADIO_APP_SAFETEXT_H
#define TUIRADIO_APP_SAFETEXT_H

#include <cstdio>
#include <ctime>
#include <string>

namespace app {

// Text safe to show on a terminal.  keepNewlines: '\n' stays (decoded text,
// multi-line lists); otherwise it becomes a space.  A tab becomes a space;
// every other control character, invalid UTF-8 byte and bidi control
// becomes '?'.  maxBytes (0 = no limit) cuts the result (on a character
// boundary).
std::string printable(const std::string& text, bool keepNewlines = false, std::size_t maxBytes = 0);

// A CSV field (unquoted): printable(), with ',', '"', '|', ';' turned into
// spaces, trimmed, and a leading ' added when it would start with = + - @
// (formula injection in spreadsheets).  Use csvUnguard() when reading back.
std::string csvText(const std::string& text);
std::string csvUnguard(const std::string& field);

// A safe file-name component: only [A-Za-z0-9._-] (anything else -> '_'),
// no leading '.', at most maxBytes long, "x" when nothing is left.
std::string fileNamePart(const std::string& text, std::size_t maxBytes = 48);

// Writes content to path atomically (temporary + rename), mode e.g. 0600.
bool writeFileAtomic(const std::string& path, const std::string& content, int mode, std::string& error);

// A recording's file name from a template (SDR++'s): $t the type ("audio"
// or "baseband"), $f the frequency in Hz, $h $m $s the time, $d $M $y the
// date (local), $$ a dollar sign; anything else kept.  The result is one
// file-name component (fileNamePart: never a path, never hidden), without
// an extension; an empty template gives "tuiradio".
std::string recordingName(const std::string& tmpl, const std::string& type, double frequencyHz, const std::tm& when);

// True when `dir` is an existing directory (a recording's folder).
bool isDirectory(const std::string& dir);

// Opens a NEW file for writing ("wb"): fails if it already exists or is a
// symbolic link.  0 on failure (errno set).
std::FILE* createNewFile(const std::string& path, int mode = 0644);

// Writes content to a new file base + ext, or base-2 + ext, base-3 ... if
// that exists (never over an existing file or through a link); path gets
// the name used.  For files named from the clock (pictures, CSV).
// Opens a new file base + ext, or base-2 + ext ... (as writeNewFile);
// path gets the name used.  0 on failure (errno set).
std::FILE* createNumberedFile(const std::string& base, const std::string& ext, std::string& path);

bool writeNewFile(const std::string& base, const std::string& ext, const std::string& content, std::string& path,
                  std::string& error);

// Opens path for writing, truncating a regular file but never following a
// symbolic link at its last component ("wb"); anything but a regular file
// (FIFO, device, directory) is refused without blocking (errno EINVAL).
// 0 on failure (errno set).
std::FILE* openForWriting(const std::string& path, int mode = 0644);

}  // namespace app

#endif
