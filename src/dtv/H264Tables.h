// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/H264Tables.h
//  Layer:  Library libtuiradio-dtv (internal header)
//
//  The H.264 decoder's tables (H264Tables.cpp).
// ============================================================================
#ifndef TUIRADIO_DTV_H264TABLES_H
#define TUIRADIO_DTV_H264TABLES_H

namespace dtv {
namespace h264 {

// A variable-length code: `len` bits equal to `code` mean `value`.  Each
// table ends with len 0.
struct Vlc {
    unsigned short value;
    unsigned char pad, len;
    unsigned short code;
};

extern const Vlc kCoeffToken0[], kCoeffToken2[], kCoeffToken4[], kCoeffToken8[], kCoeffTokenChromaDc[];
extern const Vlc* const kTotalZeros[16];
extern const Vlc* const kTotalZerosDc[4];
extern const Vlc* const kRunBefore[8];
extern const unsigned char kCbpIntra[48], kCbpInter[48];
extern const unsigned char kAlpha[52], kBeta[52], kTc0[52][3];
extern const unsigned char kChromaQp[22];

}  // namespace h264
}  // namespace dtv

#endif
