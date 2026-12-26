// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/GsmEncoders.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  A GSM broadcast carrier for tests and demos, as samples (never sent
//  anywhere): the 51-multiframe on slot 0 (frequency correction,
//  synchronisation, broadcast and common blocks), dummy bursts elsewhere, as
//  a receiver with a given tuning and clock error hears it.
//
//      dec::gsm::Transmission t;
//      t.hz = 947.4e6;  t.bcc = 3;
//      t.messages.push_back(dec::gsm::buildInfo3(info));
//      std::vector<std::complex<float> > iq(5200000);          // 1.2 s
//      dec::gsm::addIq(iq, 13e6 / 3, 947e6, 2.0, t);           // 2 ppm off
//
//  How it fits in
//  --------------
//  The inverse of GsmRx.h, sharing its coding.  Bursts are GMSK (BT 0.3) at
//  their exact radio frequency and time.  The same input always gives the
//  same samples.
// ============================================================================
#ifndef TUIRADIO_DECODERS_GSM_ENCODERS_H
#define TUIRADIO_DECODERS_GSM_ENCODERS_H

#include <vector>

#include "GsmRx.h"

namespace dec {
namespace gsm {

struct Transmission {
    Transmission() : hz(947.4e6), ncc(0), bcc(0), frame(0), startSeconds(0), amplitude(1), echoSymbols(0), echo(0) {}
    double hz;
    int ncc, bcc;
    unsigned frame;                 // of the frame at startSeconds
    double startSeconds;            // may be negative
    double amplitude;
    std::vector<Message> messages;  // broadcast one a multiframe, in turn; empty: dummy bursts
    std::vector<Message> common;    // the same, in the paging and access grant blocks
    double echoSymbols;             // a second path, so much later
    float echo;                     // and its strength (0: none)
};

// Adds the carrier to all of `iq`, for a receiver tuned to carrierHz whose
// clock runs clockPpm fast.
void addIq(std::vector<Cf>& iq, double rate, double carrierHz, double clockPpm, const Transmission& t);
void addNoise(std::vector<Cf>& iq, double power, unsigned seed);  // power a sample
Message buildInfo3(const Info& i);
Message buildInfo4(const Info& i);

}  // namespace gsm
}  // namespace dec

#endif
