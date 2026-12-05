// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/DstarEncoders.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  A D-STAR digital voice transmitter, for tests (Dstar.h is the receiver):
//  a whole transmission's bits and their GMSK IQ.
//
//      dec::DstarTx tx;
//      tx.my = "M0ABC"; tx.suffix = "ID51"; tx.ur = "CQCQCQ";
//      tx.rpt1 = "GB3XX  B"; tx.rpt2 = "GB3XX  G"; tx.flags[0] = 0x40;
//      tx.message = "Hello from Bolton";
//      tx.gps.push_back(dec::dstarNmea("GPRMC,..."));
//      tx.gps.push_back(dec::dstarDprs("M0ABC-7>API51,DSTAR*:!5328.50N/..."));
//      std::vector<unsigned char> bits = dec::dstarBits(tx);
//      std::vector<std::complex<float> > iq =
//          dec::dstarModulate(bits, 2.4e6, -250000 + 1500, false, 0.1, 0.1);
//
//  The transmission: bit sync (1010..., preambleBits), frame sync
//  111011001010000, the radio header (41 bytes with the CRC, + 2 tail bits,
//  convolutional K = 3 (1+D+D², 1+D²) -> 660 bits, interleaved, scrambled
//  x^7+x^4+1), `frames` voice frames (72 bits AMBE: the silence pattern
//  9E 8D 32 88 26 1A 3F 61 E8; 24 bits slow data, XOR 70 4F 93; every 21st
//  frame, from the first, the sync 55 2D 16), then the end pattern
//  55 55 55 55 C8 7A.  Bytes go least significant bit first.  The slow
//  data cycles through: the message (4 blocks 0x40-0x43), the GPS lines
//  (0x3n blocks, each line ending in CR), the header (0x5n blocks, if
//  headerRepeat), filler (0x66) to whole superframes.
//
//  GMSK: BT 0.5, h = 0.5 (±1.2 kHz), a 1 = the higher frequency (unless
//  inverted), amplitude 1.
//
//  How it fits in
//  --------------
//  Used by tests/test_decoders_dstar.cpp.  Standard library only.
// ============================================================================
#ifndef TUIRADIO_DECODERS_DSTARENCODERS_H
#define TUIRADIO_DECODERS_DSTARENCODERS_H

#include <complex>
#include <cstddef>
#include <string>
#include <vector>

namespace dec {

struct DstarTx {
    DstarTx() : preambleBits(64), frames(150), headerRepeat(true), header(true), end(true) {
        flags[0] = flags[1] = flags[2] = 0;
    }
    unsigned char flags[3];
    std::string rpt2, rpt1, ur, my, suffix;   // padded with spaces to 8 (suffix 4)
    std::string message;                      // up to 20 characters ("" none)
    std::vector<std::string> gps;             // lines, without the CR
    int preambleBits;
    int frames;                               // voice frames
    bool headerRepeat;                        // the header in the slow data too
    bool header;                              // the radio header (false: none)
    bool end;                                 // the end pattern
    std::vector<unsigned char> headerBytes;   // 41 bytes: sent instead (any CRC)
};

// The 41 header bytes (CRC included).
std::vector<unsigned char> dstarHeaderBytes(const DstarTx& tx);
// 41 header bytes -> the 660 bits on the air (0/1).
std::vector<unsigned char> dstarHeaderAirBits(const unsigned char* header41);
// The slow data's 6-byte blocks of one cycle (a whole number of superframes).
std::vector<unsigned char> dstarSlowBlocks(const DstarTx& tx);
// The whole transmission's bits (0/1).
std::vector<unsigned char> dstarBits(const DstarTx& tx);
// Where the header's 660 bits start in dstarBits() (preamble + frame sync).
inline std::size_t dstarHeaderStart(const DstarTx& tx) { return static_cast<std::size_t>(tx.preambleBits) + 15; }
// Where voice frame k starts in dstarBits().
std::size_t dstarFrameStart(const DstarTx& tx, int k);

// GMSK (BT 0.5, ±1.2 kHz) at `rate`, `offsetHz` from 0 Hz, with leadSec /
// tailSec of zeros before / after.
std::vector<std::complex<float> > dstarModulate(const std::vector<unsigned char>& bits, double rate, double offsetHz,
                                                bool invert, double leadSec, double tailSec);

// "$" + body + "*HH" (the NMEA checksum).
std::string dstarNmea(const std::string& body);
// "$$CRCxxxx," + tnc2 (the CRC of tnc2 and its CR, as dstarCrc()).
std::string dstarDprs(const std::string& tnc2);

}  // namespace dec

#endif
