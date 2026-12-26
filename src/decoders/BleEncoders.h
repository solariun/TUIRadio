// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/BleEncoders.h
//  Layer:  Library libtuiradio-decoders (tests and the demo)
//
//  Bluetooth LE advertising packets as IQ at 4 MS/s.  Only samples: TUIRadio
//  has no way to send them.
// ============================================================================
#ifndef TUIRADIO_DECODERS_BLEENCODERS_H
#define TUIRADIO_DECODERS_BLEENCODERS_H

#include <complex>
#include <vector>

namespace dec {

// An advertising PDU: type, a random address from `sender`, the AD structures.
std::vector<unsigned char> blePdu(int type, unsigned sender, const std::vector<unsigned char>& data);
// One AD structure appended.
void bleAd(std::vector<unsigned char>& data, int type, const std::vector<unsigned char>& value);
// The packets with `gap` quiet samples around each; the carrier's amplitude
// is 1, noise: standard deviation of I and Q.
std::vector<std::complex<float> > bleIq(const std::vector<std::vector<unsigned char> >& pdus, int channel, double offsetHz, float noise, int gap, unsigned seed);

}  // namespace dec

#endif
