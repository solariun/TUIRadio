// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Channels.h
//  Layer:  Application (where each decoder's signals are)
//
//  What this file does
//  -------------------
//  app::channelsFor(kind): the frequencies known to carry what a decoder
//  reads, to tune to with a click (the side list's decoder tab):
//      const std::vector<app::Channel>& c = app::channelsFor(dec::Kind::Ft8);
//      // c[5].name "20 m", c[5].hz 14.074e6
//  Each frequency is where the dial goes for that decoder (planDecoder()
//  sets the mode and shift from it): the FT8 / FT4 / WSPR dial, a fax or
//  NAVTEX station's assigned frequency, an ACARS channel, an amateur band's
//  dial for RTTY / PSK / Hell / VARA, the broadcast bands DRM is in.  Only
//  SpeedX and MTX have none yet; channelsNote() says what a list is.
//
//  Contributing
//  ------------
//  One line a channel; keep a decoder's list in a useful order (by band, or
//  the most used first) and the names short (the side list is narrow).
// ============================================================================
#ifndef TUIRADIO_APP_CHANNELS_H
#define TUIRADIO_APP_CHANNELS_H

#include <string>
#include <vector>

#include "../decoders/Decoder.h"

namespace app {

struct Channel {
    std::string name;  // "20 m", "DWD Hamburg", "Europe", "5A" ...
    double hz;         // the dial
};

// The channels known for a decoder (empty: none fixed).
const std::vector<Channel>& channelsFor(dec::Kind kind);
// A line for the top of the list: what the channels are, or where to look when there are none.
std::string channelsNote(dec::Kind kind);

}  // namespace app

#endif
