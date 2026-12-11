// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/H264CabacEngine.h
//  Layer:  Library libtuiradio-dtv (internal header)
//
//  What this file does
//  -------------------
//  The binary arithmetic decoding engine of CABAC, as ITU-T H.264 defines it
//  (9.3.1.2 initialisation, 9.3.3.2 DecodeDecision / DecodeBypass /
//  DecodeTerminate, Tables 9-44 and 9-45).  H.265 took it unchanged (its
//  9.3.4.3, Tables 9-52 and 9-53), so the H.264 and the HEVC decoders share
//  this one engine; each keeps its own context variables and syntax.
//
//  It is kept bit-exact with the standard's bit-by-bit model, so the decoder
//  always knows the bit position: PCM samples and new substreams start right
//  after a terminating bin.  Reading past the data gives zeros and sets
//  `over` (a damaged slice stops there).
// ============================================================================
#ifndef TUIRADIO_DTV_H264CABACENGINE_H
#define TUIRADIO_DTV_H264CABACENGINE_H

#include <cstddef>
#include <cstdint>

namespace dtv {

// Table 9-44 (H.265: 9-52): rangeTabLPS[pStateIdx][qCodIRangeIdx].
extern const std::uint8_t kCabacRangeLps[64][4];
// Table 9-45 (H.265: 9-53): transIdxLPS[pStateIdx].
extern const std::uint8_t kCabacNextLps[64];

// A context variable is one byte: (pStateIdx << 1) | valMPS.
struct CabacEngine {
    static const int kMaxState = 62;       // pStateIdx 63 is the terminating state
    static const int kMaxQp = 51;
    static const std::uint32_t kInitRange = 510;
    static const std::uint32_t kRenormLimit = 256;
    static const int kOffsetBits = 9;

    const std::uint8_t* p = 0;
    std::size_t size = 0;  // bytes
    std::size_t pos = 0;   // bits read into the 9-bit window
    std::uint32_t range = kInitRange, offset = 0;
    bool over = false;

    // Starts at bit bitPos of data (9.3.1.2).
    void start(const std::uint8_t* data, std::size_t bytes, std::size_t bitPos);
    // A context variable's initial state from its (m, n) and SliceQP (9.3.1.1).
    static std::uint8_t initState(int m, int n, int qp);

    int decision(std::uint8_t& s) {
        const int pState = s >> 1, mps = s & 1;
        const std::uint32_t lps = kCabacRangeLps[pState][(range >> 6) & 3];
        range -= lps;
        int bin;
        if (offset >= range) {
            bin = !mps;
            offset -= range;
            range = lps;
            s = static_cast<std::uint8_t>((kCabacNextLps[pState] << 1) | (pState == 0 ? !mps : mps));
        } else {
            bin = mps;
            if (pState < kMaxState) s = static_cast<std::uint8_t>(((pState + 1) << 1) | mps);
        }
        while (range < kRenormLimit) {
            range <<= 1;
            offset = (offset << 1) | readBit();
        }
        return bin;
    }
    int bypass() {
        offset = (offset << 1) | readBit();
        if (offset >= range) {
            offset -= range;
            return 1;
        }
        return 0;
    }
    unsigned bypassBits(int n);
    int terminate();
    // Where PCM samples or the next substream start after a terminating bin
    // of 1: the engine has read up to and including the encoder's final '1'
    // (its 9-bit window reaches one bit past the flushed bits), so the next
    // byte boundary from here.
    std::size_t alignedAfterTerminate() const { return ((pos + 7) >> 3) << 3; }
    unsigned readBit() {
        if (pos >= size * 8) {
            over = true;
            ++pos;
            return 0;
        }
        const unsigned b = (p[pos >> 3] >> (7 - (pos & 7))) & 1;
        ++pos;
        return b;
    }
    unsigned readBits(int n) {
        unsigned v = 0;
        for (int i = 0; i < n; ++i) v = (v << 1) | readBit();
        return v;
    }
};

}  // namespace dtv

#endif
