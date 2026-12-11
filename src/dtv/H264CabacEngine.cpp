// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/H264CabacEngine.cpp
//  Layer:  Library libtuiradio-dtv
//
//  The CABAC arithmetic decoding engine shared by the H.264 and HEVC
//  decoders (ITU-T H.264 9.3.1.2, 9.3.3.2; H.265 9.3.4.3).  See
//  H264CabacEngine.h.
// ============================================================================
#include "H264CabacEngine.h"

namespace dtv {

const std::uint8_t kCabacRangeLps[64][4] = {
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

const std::uint8_t kCabacNextLps[64] = {0,  0,  1,  2,  2,  4,  4,  5,  6,  7,  8,  9,  9,  11, 11, 12,
                                        13, 13, 15, 15, 16, 16, 18, 18, 19, 19, 21, 21, 22, 22, 23, 24,
                                        24, 25, 26, 26, 27, 27, 28, 29, 29, 30, 30, 30, 31, 32, 32, 33,
                                        33, 33, 34, 34, 35, 35, 35, 36, 36, 36, 37, 37, 37, 38, 38, 63};

namespace {
const int kMinPreState = 1, kMaxPreState = 126, kMpsSplit = 63, kMpsBase = 64;
}

void CabacEngine::start(const std::uint8_t* data, std::size_t bytes, std::size_t bitPos) {
    p = data;
    size = bytes;
    pos = bitPos;
    over = false;
    range = kInitRange;
    offset = readBits(kOffsetBits);
}

std::uint8_t CabacEngine::initState(int m, int n, int qp) {
    const int q = qp < 0 ? 0 : qp > kMaxQp ? kMaxQp : qp;
    int pre = ((m * q) >> 4) + n;
    pre = pre < kMinPreState ? kMinPreState : pre > kMaxPreState ? kMaxPreState : pre;
    const int mps = pre <= kMpsSplit ? 0 : 1;
    const int st = mps ? pre - kMpsBase : kMpsSplit - pre;
    return static_cast<std::uint8_t>((st << 1) | mps);
}

unsigned CabacEngine::bypassBits(int n) {
    unsigned v = 0;
    for (int i = 0; i < n; ++i) v = (v << 1) | static_cast<unsigned>(bypass());
    return v;
}

int CabacEngine::terminate() {
    range -= 2;
    if (offset >= range) return 1;
    while (range < kRenormLimit) {
        range <<= 1;
        offset = (offset << 1) | readBit();
    }
    return 0;
}

}  // namespace dtv
