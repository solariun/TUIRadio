// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dsp/Mode.h
//  Layer:  Library libtuiradio-dsp
//
//  What this file does
//  -------------------
//  dsp::Mode, the receiver's demodulators, on its own so that code that only
//  names a modulation (the decoders' InputSpec, D48) need not include the
//  whole receiver.  Receiver.h includes it.
// ============================================================================
#ifndef TUIRADIO_DSP_MODE_H
#define TUIRADIO_DSP_MODE_H

#include <string>

namespace dsp {

// DSB: both sidebands, product-detected (no carrier needed).  RAW: the
// channel's I and Q, unfiltered by any demodulator, as left and right.
// (New modes go at the end: saved settings keep their meaning.)
enum class Mode { WFM, NFM, AM, SAM, USB, LSB, CW, DSB, RAW };
const char* modeName(Mode mode);              // "WFM", "NFM", ...
bool parseMode(const std::string& name, Mode& mode);
double defaultBandwidth(Mode mode);           // Hz: WFM 150k, NFM 12.5k, AM 10k, SAM 10k, SSB 2.8k, CW 500, DSB 6k, RAW 40k

}  // namespace dsp

#endif
