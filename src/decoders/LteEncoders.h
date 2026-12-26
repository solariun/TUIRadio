// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/LteEncoders.h
//  Layer:  Library libtuiradio-decoders (tests and the demo)
//
//  A synthetic LTE cell: sync, reference, broadcast and control channels and
//  SIB1, FDD or TDD, 1 / 2 / 4 antennas, normal or extended prefix.  It only
//  makes samples; TUIRadio has no way to send them.
// ============================================================================
#ifndef TUIRADIO_DECODERS_LTEENCODERS_H
#define TUIRADIO_DECODERS_LTEENCODERS_H

#include <vector>

#include "LteRx.h"

namespace dec {
namespace lte {

struct CellSetup {
    CellSetup() : cfi(2), firstFrame(0) {}
    CellShape shape;   // cell, prb, ports, symbols, tdd, phich
    int cfi, firstFrame;
    Sib1 sib1;
};
std::vector<unsigned char> buildSib1(const Sib1& s);  // unaligned PER, not padded
// `frames` x 10 ms at 1.92 MS/s x factor, unit power in the carriers.
std::vector<Cf> transmit(const CellSetup& c, int frames, int factor);
// What a receiver makes of it: off by offsetHz (and its clock with it, at
// carrierHz), noise snrDb below the signal within the cell's width.
std::vector<Cf> receive(const std::vector<Cf>& x, double rate, double offsetHz, double carrierHz, double snrDb, double widthHz, unsigned seed);

}  // namespace lte
}  // namespace dec

#endif
