// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/NrEncoders.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  A 5G NR cell for tests and demos, as samples (never sent anywhere): the
//  SS block (PSS, SSS, PBCH with the MIB) every 20 ms and SIB1 (the
//  announcement in CORESET#0 and its data), as a receiver with a given
//  tuning and clock error hears them.
//
//      dec::nr::Transmission t;
//      t.cell = 321;  t.ssbHz = 778.05e6;
//      t.sib1 = dec::nr::buildSib1(s);
//      std::vector<std::complex<float> > iq(1536000);          // 100 ms
//      dec::nr::addIq(iq, 778e6, 2.0, t);                      // 2 ppm off
//
//  How it fits in
//  --------------
//  The inverse of NrRx.h, sharing its coding (NrPhy.h).  Every carrier is
//  made at its exact radio frequency and time, so offsets, fractional
//  delays, echoes and clock errors are what a real receiver meets.  The
//  same input always gives the same samples.
// ============================================================================
#ifndef TUIRADIO_DECODERS_NR_ENCODERS_H
#define TUIRADIO_DECODERS_NR_ENCODERS_H

#include <vector>

#include "NrRx.h"

namespace dec {
namespace nr {

struct Transmission {
    Transmission() : cell(0), scsKHz(15), ssbHz(0), blockIndex(0), blocks(4), caseB(false), level(8), mcs(4), time(0), interleaved(false),
                     otherSi(false), startSeconds(0), amplitude(1) {}
    int cell;             // 0..1007
    int scsKHz;           // 15 or 30
    double ssbHz;         // the SS block's centre
    int blockIndex;       // 0 .. blocks - 1
    int blocks;           // possible in a half frame: 4 or 8
    bool caseB;           // the other 30 kHz pattern (n5, n66)
    Mib mib;              // frameNumber: of the frame at startSeconds
    std::vector<unsigned char> sib1;  // empty: not sent
    int level;            // control channel elements of the announcement: 4, 8, 16
    int mcs, time;        // 0..9; the row of the time table (0-4, 11-13)
    bool interleaved;
    bool otherSi;         // announce it as another message than SIB1
    double startSeconds;  // where the first frame begins (may be negative)
    double amplitude;     // of each carrier (noise of power p a sample: SNR = usefulSamples x amplitude^2 / p)
};

// Adds the cell to all of `iq` (kRate, already sized), for a receiver tuned
// to carrierHz whose clock runs clockPpm fast.
void addIq(std::vector<Cf>& iq, double carrierHz, double clockPpm, const Transmission& t);
// Adds complex noise of `power` a sample (seeded: the same every time).
void addNoise(std::vector<Cf>& iq, double power, unsigned seed);
// SIB1 with the fields of `s`; what comes after them is left out.
std::vector<unsigned char> buildSib1(const Sib1& s);

}  // namespace nr
}  // namespace dec

#endif
