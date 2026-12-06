// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/HevcCabac.cpp
//  Layer:  Library libtuiradio-dtv (internal)
//
//  What this file does
//  -------------------
//  HEVC's context-adaptive binary arithmetic decoder (ITU-T H.265 9.3):
//  the engine (9.3.4.3), kept bit-exact with the specification's bit-by-bit
//  model so the decoder always knows the bit position (PCM samples and new
//  substreams start right after a terminating bin), and the context
//  variables' initial values (Tables 9-5 to 9-37) for the three
//  initialization types.
// ============================================================================
#include "HevcInternal.h"

namespace dtv {
namespace hevc {

namespace {

// Table 9-52: rangeTabLps[pStateIdx][qRangeIdx].
const std::uint8_t kRangeLps[64][4] = {
    {128, 176, 208, 240}, {128, 167, 197, 227}, {128, 158, 187, 216}, {123, 150, 178, 205}, {116, 142, 169, 195},
    {111, 135, 160, 185}, {105, 128, 152, 175}, {100, 122, 144, 166}, {95, 116, 137, 158},  {90, 110, 130, 150},
    {85, 104, 123, 142},  {81, 99, 117, 135},   {77, 94, 111, 128},   {73, 89, 105, 122},   {69, 85, 100, 116},
    {66, 80, 95, 110},    {62, 76, 90, 104},    {59, 72, 86, 99},     {56, 69, 81, 94},     {53, 65, 77, 89},
    {51, 62, 73, 85},     {48, 59, 69, 80},     {46, 56, 66, 76},     {43, 53, 63, 72},     {41, 50, 59, 69},
    {39, 48, 56, 65},     {37, 45, 54, 62},     {35, 43, 51, 59},     {33, 41, 48, 56},     {32, 39, 46, 53},
    {30, 37, 43, 50},     {29, 35, 41, 48},     {27, 33, 39, 45},     {26, 31, 37, 43},     {24, 30, 35, 41},
    {23, 28, 33, 39},     {22, 27, 32, 37},     {21, 26, 30, 35},     {20, 24, 29, 33},     {19, 23, 27, 31},
    {18, 22, 26, 30},     {17, 21, 25, 28},     {16, 20, 23, 27},     {15, 19, 22, 25},     {14, 18, 21, 24},
    {14, 17, 20, 23},     {13, 16, 19, 22},     {12, 15, 18, 21},     {12, 14, 17, 20},     {11, 14, 16, 19},
    {11, 13, 15, 18},     {10, 12, 15, 17},     {10, 12, 14, 16},     {9, 11, 13, 15},      {9, 11, 12, 14},
    {8, 10, 12, 14},      {8, 9, 11, 13},       {7, 9, 11, 12},       {7, 9, 10, 12},       {7, 8, 10, 11},
    {6, 8, 9, 11},        {6, 7, 9, 10},        {6, 7, 8, 9},         {2, 2, 2, 2}};

// Table 9-53: transIdxLps.
const std::uint8_t kNextLps[64] = {0,  0,  1,  2,  2,  4,  4,  5,  6,  7,  8,  9,  9,  11, 11, 12, 13, 13, 15, 15, 16, 16,
                                   18, 18, 19, 19, 21, 21, 22, 22, 23, 24, 24, 25, 26, 26, 27, 27, 28, 29, 29, 30, 30, 30,
                                   31, 32, 32, 33, 33, 33, 34, 34, 35, 35, 35, 36, 36, 36, 37, 37, 37, 38, 38, 63};

const std::uint8_t CNU = 154;

// initValue per context, for initType 0 (I), 1 and 2, in CtxOffsets order.
const std::uint8_t kInit[3][CTX_COUNT] = {
    {
        153,                                                                   // sao_merge
        200,                                                                   // sao_type_idx
        139, 141, 157,                                                         // split_cu_flag
        154,                                                                   // cu_transquant_bypass_flag
        CNU, CNU, CNU,                                                         // cu_skip_flag
        CNU,                                                                   // pred_mode_flag
        184, CNU, CNU, CNU,                                                    // part_mode
        184,                                                                   // prev_intra_luma_pred_flag
        63,                                                                    // intra_chroma_pred_mode
        CNU,                                                                   // rqt_root_cbf
        CNU,                                                                   // merge_flag
        CNU,                                                                   // merge_idx
        CNU, CNU, CNU, CNU, CNU,                                               // inter_pred_idc
        CNU, CNU,                                                              // ref_idx
        CNU,                                                                   // mvp_flag
        153, 138, 138,                                                         // split_transform_flag
        111, 141,                                                              // cbf_luma
        94, 138, 182, 154, 154,                                                // cbf_cb / cbf_cr
        CNU,                                                                   // abs_mvd_greater0
        CNU,                                                                   // abs_mvd_greater1
        154, 154,                                                              // cu_qp_delta_abs
        139, 139,                                                              // transform_skip_flag
        110, 110, 124, 125, 140, 153, 125, 127, 140, 109, 111, 143, 127, 111, 79, 108, 123, 63,  // last_x_prefix
        110, 110, 124, 125, 140, 153, 125, 127, 140, 109, 111, 143, 127, 111, 79, 108, 123, 63,  // last_y_prefix
        91, 171, 134, 141,                                                     // coded_sub_block_flag
        111, 111, 125, 110, 110, 94, 124, 108, 124, 107, 125, 141, 179, 153, 125, 107, 125, 141, 179, 153, 125, 107,
        125, 141, 179, 153, 125, 140, 139, 182, 182, 152, 136, 152, 136, 153, 136, 139, 111, 136, 139, 111, 141, 111,  // sig
        140, 92, 137, 138, 140, 152, 138, 139, 153, 74, 149, 92, 139, 107, 122, 152, 140, 179, 166, 182, 140, 227, 122,
        197,                                                                   // greater1
        138, 153, 136, 167, 152, 152,                                          // greater2
    },
    {
        153, 185, 107, 139, 126, 154, 197, 185, 201, 149, 154, 139, 154, 154, 154, 152, 79, 110, 122, 95, 79, 63, 31, 31,
        153, 153, 168, 124, 138, 94, 153, 111, 149, 107, 167, 154, 154, 140, 198, 154, 154, 139, 139,
        125, 110, 94, 110, 95, 79, 125, 111, 110, 78, 110, 111, 111, 95, 94, 108, 123, 108,
        125, 110, 94, 110, 95, 79, 125, 111, 110, 78, 110, 111, 111, 95, 94, 108, 123, 108,
        121, 140, 61, 154,
        155, 154, 139, 153, 139, 123, 123, 63, 153, 166, 183, 140, 136, 153, 154, 166, 183, 140, 136, 153, 154, 166,
        183, 140, 136, 153, 154, 170, 153, 123, 123, 107, 121, 107, 121, 167, 151, 183, 140, 151, 183, 140, 140, 140,
        154, 196, 196, 167, 154, 152, 167, 182, 182, 134, 149, 136, 153, 121, 136, 137, 169, 194, 166, 167, 154, 167, 137,
        182,
        107, 167, 91, 122, 107, 167,
    },
    {
        153, 160, 107, 139, 126, 154, 197, 185, 201, 134, 154, 139, 154, 154, 183, 152, 79, 154, 137, 95, 79, 63, 31, 31,
        153, 153, 168, 224, 167, 122, 153, 111, 149, 92, 167, 154, 154, 169, 198, 154, 154, 139, 139,
        125, 110, 124, 110, 95, 94, 125, 111, 111, 79, 125, 126, 111, 111, 79, 108, 123, 93,
        125, 110, 124, 110, 95, 94, 125, 111, 111, 79, 125, 126, 111, 111, 79, 108, 123, 93,
        121, 140, 61, 154,
        170, 154, 139, 153, 139, 123, 123, 63, 124, 166, 183, 140, 136, 153, 154, 166, 183, 140, 136, 153, 154, 166,
        183, 140, 136, 153, 154, 170, 153, 138, 138, 122, 121, 122, 121, 167, 151, 183, 140, 151, 183, 140, 140, 140,
        154, 196, 167, 167, 154, 152, 167, 182, 182, 134, 149, 136, 153, 121, 136, 122, 169, 208, 166, 167, 154, 152, 167,
        182,
        107, 167, 91, 107, 107, 167,
    }};

}  // namespace

void Cabac::start(const std::uint8_t* data, std::size_t bytes, std::size_t bitPos) {
    p = data;
    size = bytes;
    pos = bitPos;
    over = false;
    range = 510;
    offset = readBits(9);
}

void Cabac::initContexts(int sliceType, bool cabacInitFlag, int qp) {
    int initType = 0;
    if (sliceType == SliceP) initType = cabacInitFlag ? 2 : 1;
    else if (sliceType == SliceB) initType = cabacInitFlag ? 1 : 2;
    const int q = clip3(0, 51, qp);
    for (int i = 0; i < CTX_COUNT; ++i) {
        const int v = kInit[initType][i];
        const int m = (v >> 4) * 5 - 45, n = ((v & 15) << 3) - 16;
        const int pre = clip3(1, 126, ((m * q) >> 4) + n);
        const int mps = pre <= 63 ? 0 : 1;
        const int st = mps ? pre - 64 : 63 - pre;
        state[i] = static_cast<std::uint8_t>((st << 1) | mps);
    }
}

int Cabac::decision(int ctx) {
    std::uint8_t& s = state[ctx];
    const int pState = s >> 1, mps = s & 1;
    const std::uint32_t lps = kRangeLps[pState][(range >> 6) & 3];
    range -= lps;
    int bin;
    if (offset >= range) {
        bin = !mps;
        offset -= range;
        range = lps;
        s = static_cast<std::uint8_t>((kNextLps[pState] << 1) | (pState == 0 ? !mps : mps));
    } else {
        bin = mps;
        if (pState < 62) s = static_cast<std::uint8_t>(((pState + 1) << 1) | mps);
    }
    while (range < 256) {
        range <<= 1;
        offset = (offset << 1) | readBit();
    }
    return bin;
}

int Cabac::bypass() {
    offset = (offset << 1) | readBit();
    if (offset >= range) {
        offset -= range;
        return 1;
    }
    return 0;
}

unsigned Cabac::bypassBits(int n) {
    unsigned v = 0;
    for (int i = 0; i < n; ++i) v = (v << 1) | static_cast<unsigned>(bypass());
    return v;
}

int Cabac::terminate() {
    range -= 2;
    if (offset >= range) return 1;
    while (range < 256) {
        range <<= 1;
        offset = (offset << 1) | readBit();
    }
    return 0;
}

}  // namespace hevc
}  // namespace dtv
