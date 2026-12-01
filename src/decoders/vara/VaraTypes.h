// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraTypes.h
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  What the parts of the VARA HF receiver hand each other:
//    Audio     48 kHz mono float samples (the receiver's USB audio, the
//              signal centred on 1500 Hz);
//    Frame     a data frame one of the receivers found (tone-shift, PSK,
//              OFDM): where, how well, its bytes, and what the panel draws
//              of it (tone trace or constellation);
//    Event     one thing heard, in time order: a data frame, a callsign
//              frame, a control frame, a Morse identification, a tuning
//              tone; with the text shown for it.
//
//  How it fits in
//  --------------
//  VaraFsk, VaraPsk, VaraOfdm and VaraControl produce Frames and Events;
//  VaraPayload explains frames (describe) and joins them (broadcasts,
//  messages, files); Vara.cpp runs them all over a stretch of audio
//  (decodeAll) and as a live decoder (dec::Decoder).
// ============================================================================
#ifndef TUIRADIO_DECODERS_VARA_VARATYPES_H
#define TUIRADIO_DECODERS_VARA_VARATYPES_H

#include <complex>
#include <cstdint>
#include <string>
#include <vector>

namespace dec {
namespace vara {

typedef std::vector<float> Audio;   // 48 kHz mono, -1..1
const double kRate = 48000.0;

// A data frame found by a receiver.
struct Frame {
    Frame() : when(0), offsetHz(0), quality(0), bandwidth(500), level(0), span(0), verified(true) {}
    double when;          // seconds from the start of the audio given
    double offsetHz;      // tuning offset found
    double quality;       // tone-shift: pilots matched (of 24); PSK/OFDM: sync quality 0..1
    int bandwidth, level; // which table and row
    double span;          // seconds the frame lasts
    std::vector<std::uint8_t> bytes;  // the frame, checksum included
    bool verified;        // checksum valid (false: received exactly but its checksum breaks the rule)
    std::string how;      // OFDM: the receiver path that succeeded ("plain", ...), else empty
    // For the panel (at most a few thousand of each):
    std::vector<int> tones;                        // tone-shift: the tone bin received per symbol (-1 none)
    std::vector<std::complex<float> > points;      // PSK / OFDM: the received cells after equalisation
};

// One thing heard.
struct Event {
    Event() : when(0), span(0), bandwidth(0), level(0), key(0), named(false), format(-1), code(-1) {}
    double when;          // seconds from the start of the audio
    std::string kind;     // "data", "callsign", "control", "morse", "tuning", "broadcast", "message", "file"
    double span;          // seconds
    int bandwidth, level; // data / callsign
    std::vector<std::uint8_t> bytes;  // data / callsign: the frame
    std::uint32_t key;    // control: generator state of the codeword, or the session key once named
    bool named;           // control: meaning known
    int format;           // control: format 0, 1, 2
    int code;             // control: the code number once named (-1 unknown)
    std::string text;     // the line shown for it (more lines after '\n')
    Frame frame;          // data: the receiver's frame (for the panel)
};

}  // namespace vara
}  // namespace dec

#endif
