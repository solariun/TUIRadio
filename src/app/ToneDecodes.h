// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/ToneDecodes.h
//  Layer:  App (no screen)
//
//  What this file does
//  -------------------
//  What a decode means for the tone waterfall and the decoder panel (D58):
//    - its class: a CQ (also QRZ, a JS8 heartbeat), a call to you, a
//      goodbye (RR73 / 73 / RRR), or anything else; the interface gives
//      each class a colour of the theme (good, bad, dim, text);
//    - its label: the caller, or the first word of free text, written on
//      the tone waterfall at its audio frequency on the row of its slot's
//      end;
//    - its line, as the decoder panel shows it.
//  safeToneDecode() makes one safe to show: text from the air never
//  carries a control character, and the label is short.
//
//  How it fits in
//  --------------
//  Radio turns each FT8 / FT4 decode (dec::FtxDecode) and each JS8 line
//  (dec::Js8Line) into a ToneDecode; the interface takes them.
// ============================================================================
#ifndef TUIRADIO_APP_TONEDECODES_H
#define TUIRADIO_APP_TONEDECODES_H

#include <cstddef>
#include <string>

#include "../decoders/Ft8.h"
#include "../decoders/Js8.h"

namespace app {

enum class DecodeClass { Cq, ToMe, Bye, Other };

// A label is a callsign or a word: at most this long.
const std::size_t kMaxToneLabelBytes = 16;

struct ToneDecode {
    ToneDecode() : cls(DecodeClass::Other), hz(0), slotEnd(0) {}
    std::string line;    // the decoder panel's line, without '\n'
    DecodeClass cls;
    std::string label;   // "" = no label on the tone waterfall
    double hz;           // audio frequency of tone 0
    double slotEnd;      // its slot's end, true UTC seconds (0 = unknown: no label)
};

DecodeClass ftxClass(const dec::FtxDecode& d);
ToneDecode ftxToneDecode(const dec::FtxDecode& d);
// JS8: CQs and heartbeats, and lines to your call; a frame's line labels
// its offset with its sender (or its first word), a message's line does not.
ToneDecode js8ToneDecode(const dec::Js8Line& l);
// The first word of text ("" if none).
std::string firstWord(const std::string& text);
// Printable line and label; the label cut to kMaxToneLabelBytes.
ToneDecode safeToneDecode(const ToneDecode& d);

}  // namespace app

#endif
