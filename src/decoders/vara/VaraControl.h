// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraControl.h
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  Everything of a VARA HF exchange that is not a data frame:
//    control frames   short codewords of single tones (formats 0 and 1:
//                     31 or 15 symbols) or tone pairs (format 2: 7 symbols)
//                     on a 23.4375 Hz grid.  Each codeword is drawn from the
//                     protocol's generator; a single-tone frame is found
//                     with no codeword known in advance by trying all 2^24
//                     generator states against a run of 12 received tones.
//    sessions         the codewords of one connection are drawn from
//                     reseeds with (session key + a known constant), so the
//                     states behind two or more frames give the session key,
//                     and with it the meaning (ACK, NACK, BREAK, ...) of every
//                     frame and the two-tone frames, which are then looked
//                     for directly;
//    connect requests drawn from the called station's key (its callsign's
//                     hash), so a callsign heard elsewhere names them;
//    Morse identification and the tuning tone   a plain 1500 Hz tone, keyed
//                     at 20 words per minute or held for about three seconds.
//  A control frame no session explains is named from what follows it (a
//  data frame: a broadcast announcement; a callsign frame: a CQ).
//
//  How it fits in
//  --------------
//  A C++11 port of the control-frame part of vara-by-ear's
//  vara_turbo_decode.py (MIT, github.com/whatthebaud/vara-by-ear): its
//  CONTROL_FORMATS, FAMILIES, CODE_NAMES, session_book, ControlTrack,
//  find_control_frames, solve_sessions, find_two_tone, keyed_tone and the
//  control block of decode_all.  Vara.cpp calls controlEvents() after the
//  data receivers (VaraFsk, VaraPsk, VaraOfdm) and the callsign frames.
//
//  Contributing
//  ------------
//  The texts are those of the original, word for word: the panel and the
//  transcript read them.  The 2^24 search is split over threads by fixed
//  chunks and the chunks' results combined in order, so the answer never
//  depends on the thread count.
// ============================================================================
#ifndef TUIRADIO_DECODERS_VARA_VARACONTROL_H
#define TUIRADIO_DECODERS_VARA_VARACONTROL_H

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "VaraTypes.h"

namespace dec {
namespace vara {

// Control, Morse and tuning-tone events in a stretch of audio.
//   x           48 kHz audio, normally with quiet padding at both ends (the
//               decoder pads 5.5 s each side); every `when` returned is in
//               seconds of x as given.
//   dataEvents  the data and callsign events already found in x (kind
//               "data" / "callsign", when, span, level).  Single tones that
//               overlap one of them are not looked at as control frames,
//               and an unexplained control frame takes its meaning from the
//               first of them within 6 s after it.
//   heard       the callsigns heard in x, in the order heard: the caller of
//               every connection header ("connection header from CALL,")
//               and the CALL of every callsign frame (": CALL, calling
//               on").  The original reads them out of the events' texts
//               with a regular expression; here the caller passes them.
//               They name connect requests and the called station of a
//               session (its key is the callsign's hash).
//   raw         also add, under each control frame, the tones received and
//               those of the codeword it matched (the original's --raw).
//   progress    told what stage is being worked on.
// Returns, sorted by time: kind "control" (key: the generator state at the
// codeword's start, or for a two-tone frame the session key; named: its
// meaning is known from a session or it is a connect request; format;
// code once named), "morse" and "tuning".  Control frames that are not
// named have the meaning read from what follows them appended to their
// first line ("  = broadcast announcement, level 2", "  = meaning not
// established").
std::vector<Event> controlEvents(const Audio& x, const std::vector<Event>& dataEvents,
                                 const std::vector<std::string>& heard, bool raw = false,
                                 std::function<void(const std::string&)> progress =
                                     std::function<void(const std::string&)>());

// The Morse identifications and tuning tones (kind "morse" / "tuning",
// text as shown, when in seconds of x).
std::vector<Event> keyedTone(const Audio& x);

// The name of a control code ("ACK, stay at level", ...), or nullptr for a
// number that is not one.
const char* codeName(int code);

// A station's 24-bit key: the checksum of its callsign (upper case), with
// the high byte of the checksum of its last three characters above it.
std::uint32_t stationHash(const std::string& callsign);

}  // namespace vara
}  // namespace dec

#endif
