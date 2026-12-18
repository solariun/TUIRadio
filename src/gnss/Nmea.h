// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Nmea.h
//  Layer:  Library libtuiradio-gnss (public header)
//
//  What this file does
//  -------------------
//  NMEA 0183 sentences from a receiver View (spec R6q.10): GGA, RMC, GSA,
//  GSV, VTG and ZDA, each with its checksum and CR LF, the talker "GP".
//  Heights: the receiver has no geoid model, so GGA's altitude is the
//  WGS-84 ellipsoidal height and the geoid separation is written as 0.0
//  (altitude + separation is then right for any reader).  SBAS satellites
//  are numbered 33-64 (PRN - 87), as NMEA does.
//
//      std::vector<std::string> lines = gnss::nmeaSentences(*rx.view());
//
//  How it fits in
//  --------------
//  TUIRadio's NMEA output (a pseudo-terminal or a TCP listener) writes
//  these once a second.
//
//  Contributing
//  ------------
//  Field formats follow NMEA 0183 4.10.  Tests: tests/test_gnss.cpp.
// ============================================================================
#ifndef TUIRADIO_GNSS_NMEA_H
#define TUIRADIO_GNSS_NMEA_H

#include <string>
#include <vector>

#include "gnss/Receiver.h"

namespace gnss {

// "$GPGGA,...*hh\r\n" from a body without '$' and '*'.
std::string nmeaWrap(const std::string& body);
// The sentences of one second.
std::vector<std::string> nmeaSentences(const View& v);
// True when `line` has a valid checksum.
bool nmeaChecksumOk(const std::string& line);

}  // namespace gnss

#endif
