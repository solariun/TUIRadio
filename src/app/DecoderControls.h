// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/DecoderControls.h
//  Layer:  Application (Settings > Decoder, D39)
//
//  What this file does
//  -------------------
//  Each decoder's user controls, as data: what the Settings panel's Decoder
//  section shows while that decoder runs, how the values reach the
//  decoder, and the markers its audio frequencies get on the audio
//  spectrum (dragged to tune).  RTTY has its own (Ui.cpp, RttyTuning).
//
//      std::vector<app::DecoderControl> c = app::decoderControls(dec::Kind::Cw);
//      app::DecoderValues v;                        // key -> value; missing = Auto
//      v.numbers["cw_tone"] = 700;
//      app::applyDecoderControls(dec::Kind::Cw, v, decoder);
//
//  The rule: Auto (index 0 of a choice, 0 of a "0 = Auto" number, an empty
//  text) never calls the decoder's setter, so each decoder keeps its own
//  default and nothing regresses; any other value is applied, and kept
//  through the decoder's resets (the caller re-applies them).
// ============================================================================
#ifndef TUIRADIO_APP_DECODERCONTROLS_H
#define TUIRADIO_APP_DECODERCONTROLS_H

#include <functional>
#include <map>
#include <string>
#include <vector>

#include "../decoders/Decoder.h"

namespace app {

// An on / off choice's values (index 0 is Auto: no value).
const double kChoiceOn = 1, kChoiceOff = 2;

struct DecoderControl {
    enum Type { Choice, Number, Text, Button };
    Type type;
    std::string key;     // the value's name (saved as "dec_" + key)
    std::string label;   // the panel's label (unique in the whole panel)
    // Choice: the labels and the values they stand for (index 0 = Auto).
    std::vector<std::string> options;
    std::vector<double> values;
    // Number: whole numbers in [min, max] by step; zeroIsAuto: 0 = Auto.
    int min, max, step;
    bool zeroIsAuto;
};

// The values the user set (missing = Auto).
struct DecoderValues {
    std::map<std::string, double> numbers;   // choices hold their value (not index); numbers their number
    std::map<std::string, std::string> texts;
};

// A frequency on the audio spectrum: drawn at hz, labelled; dragging it to x
// sets numbers[key] = x - offset (Hz).  key "" = not draggable.
struct AudioMarker {
    std::string label;
    double hz;
    std::string key;
    double offset;
};

std::vector<DecoderControl> decoderControls(dec::Kind kind);
// The values onto a decoder of that kind (others ignored).
void applyDecoderControls(dec::Kind kind, const DecoderValues& v, dec::Decoder& d);
// What a Button control does (on the decoder's thread), given the values
// (e.g. SSTV's "Start mode now" uses the mode chosen); empty if none.
std::function<void(dec::Decoder&)> decoderButton(dec::Kind kind, const std::string& key, const DecoderValues& v);
// The markers for the audio spectrum: the values set, else what the decoder
// reports (status), else nothing.
std::vector<AudioMarker> audioMarkers(dec::Kind kind, const DecoderValues& v, const dec::Status& status);
// A dragged marker's new value, kept within its control's range.
double clampDecoderValue(dec::Kind kind, const std::string& key, double value);
// JS8's submodes switched on (bit 1 << js8::Submode; Auto counts as on).
unsigned js8Submodes(const DecoderValues& v);

}  // namespace app

#endif
