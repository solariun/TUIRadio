// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Rinex.h
//  Layer:  Library libtuiradio-gnss
//
//  What this file does
//  -------------------
//  Reads GPS (and QZSS) broadcast orbits from a RINEX navigation file,
//  versions 2.xx and 3.xx (R6q.19).  Such a file, downloaded on another
//  computer (an IGS daily BRDC file, for example), gives the receiver the
//  ephemerides it cannot read from the sky when the signal is too weak for
//  the 50 bit/s message: with them and a rough time and place, the
//  coarse-time fix (CoarseTime.h) needs only the codes.
//
//      std::vector<gnss::Ephemeris> all;
//      std::string why;
//      if (gnss::parseRinexNav(text, all, why))
//          std::vector<gnss::Ephemeris> now = gnss::nearestEphemerides(all, week, tow);
//
//  How it fits in
//  --------------
//  TUIRadio's --gnss-ephemeris FILE (src/app/DecoderPlan.cpp) reads the file
//  through this parser and loads the result like the warm-start store.
//
//  Contributing
//  ------------
//  The file is untrusted input: its size and lines are capped, every number
//  must parse whole and be finite, and every orbit passes the store's range
//  check (ephemerisPlausible).  A bad record is skipped, never half used.
// ============================================================================
#ifndef TUIRADIO_GNSS_RINEX_H
#define TUIRADIO_GNSS_RINEX_H

#include <cstddef>
#include <string>
#include <vector>

#include "gnss/Gnss.h"

namespace gnss {

const std::size_t kRinexMaxBytes = 8 * 1024 * 1024;  // a day's BRDC file is about 1 MB
const std::size_t kRinexMaxLine = 256;
const std::size_t kRinexMaxRecords = 20000;
const std::size_t kRinexMaxLines = 8 * kRinexMaxRecords + 2000;  // records of 8 lines and a header

// The GPS / QZSS orbits of `text` into `out`.  False (with `why`) when the
// text is not a RINEX 2/3 navigation file or holds no usable orbit; `skipped`
// counts records refused or of other systems.
bool parseRinexNav(const std::string& text, std::vector<Ephemeris>& out, std::string& why, int* skipped = 0);

// `eph` as a RINEX navigation file, version 2 (GPS only) or 3 (GPS and
// QZSS): what gnss-probe simulate writes beside its sky, and the tests' input.
std::string formatRinexNav(const std::vector<Ephemeris>& eph, int major);

// For each PRN, the orbit whose toe is nearest to (week, tow), if within its
// fit interval's reach (4 hours).
std::vector<Ephemeris> nearestEphemerides(const std::vector<Ephemeris>& all, int week, double tow);

// Each orbit of `add` replaces the one of its PRN in `into`, or is appended.
void mergeEphemerides(std::vector<Ephemeris>& into, const std::vector<Ephemeris>& add);

}  // namespace gnss

#endif
