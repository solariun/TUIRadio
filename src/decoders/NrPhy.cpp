// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/decoders/NrPhy.cpp
//  Layer:  Library libtuiradio-decoders (internal to the 5G NR decoder)
//
//  See NrPhy.h.  Section numbers in the comments are 3GPP's.
//
//  kReliability, kInputInterleaver and kBaseGraph are the tables of TS 38.212
//  as printed in NVIDIA Sionna (https://github.com/NVlabs/sionna),
//  Copyright (c) NVIDIA CORPORATION & AFFILIATES, licensed under the Apache
//  License, Version 2.0 (http://www.apache.org/licenses/LICENSE-2.0); here
//  as C++ arrays, the first cut to codes of 512 bits.
// ============================================================================
#include "NrPhy.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace dec {
namespace nr {

namespace {

const int kGoldSkip = 1600;
const int kInterleaverMax = 164;
const int kPayloadBits = 32;
const int kMaxList = 16;
const int kGraphEdges = 197, kGraphRows = 42, kGraphSystematic = 10;
const float kKnown = 1e4f;           // the soft value of a filler bit
const float kMinSumScale = 0.8f;
const int kInterleavedBundle = 2;    // resource blocks
const int kBlockCrc = 16, kControlCrc = 24;

// TS 38.212 5.3.1.2-1 (the positions below 512), 5.3.1.1-1, 5.4.1.1-1.
const short kReliability[kPolarSize] = {
    0, 1, 2, 4, 8, 16, 32, 3, 5, 64, 9, 6, 17, 10, 18, 128, 12, 33, 65, 20, 256, 34, 24, 36, 7, 129, 66, 11, 40, 68, 130, 19, 13, 48, 14, 72, 257,
    21, 132, 35, 258, 26, 80, 37, 25, 22, 136, 260, 264, 38, 96, 67, 41, 144, 28, 69, 42, 49, 74, 272, 160, 288, 192, 70, 44, 131, 81, 50, 73, 15,
    320, 133, 52, 23, 134, 384, 76, 137, 82, 56, 27, 97, 39, 259, 84, 138, 145, 261, 29, 43, 98, 88, 140, 30, 146, 71, 262, 265, 161, 45, 100, 51,
    148, 46, 75, 266, 273, 104, 162, 53, 193, 152, 77, 164, 268, 274, 54, 83, 57, 112, 135, 78, 289, 194, 85, 276, 58, 168, 139, 99, 86, 60, 280,
    89, 290, 196, 141, 101, 147, 176, 142, 321, 31, 200, 90, 292, 322, 263, 149, 102, 105, 304, 296, 163, 92, 47, 267, 385, 324, 208, 386, 150, 153,
    165, 106, 55, 328, 113, 154, 79, 269, 108, 224, 166, 195, 270, 275, 291, 59, 169, 114, 277, 156, 87, 197, 116, 170, 61, 281, 278, 177, 293, 388,
    91, 198, 172, 120, 201, 336, 62, 282, 143, 103, 178, 294, 93, 202, 323, 392, 297, 107, 180, 151, 209, 284, 94, 204, 298, 400, 352, 325, 155,
    210, 305, 300, 109, 184, 115, 167, 225, 326, 306, 157, 329, 110, 117, 212, 171, 330, 226, 387, 308, 216, 416, 271, 279, 158, 337, 118, 332, 389,
    173, 121, 199, 179, 228, 338, 312, 390, 174, 393, 283, 122, 448, 353, 203, 63, 340, 394, 181, 295, 285, 232, 124, 205, 182, 286, 299, 354, 211,
    401, 185, 396, 344, 240, 206, 95, 327, 402, 356, 307, 301, 417, 213, 186, 404, 227, 418, 302, 360, 111, 331, 214, 309, 188, 449, 217, 408, 229,
    159, 420, 310, 333, 119, 339, 218, 368, 230, 391, 313, 450, 334, 233, 175, 123, 341, 220, 314, 424, 395, 355, 287, 183, 234, 125, 342, 316, 241,
    345, 452, 397, 403, 207, 432, 357, 187, 236, 126, 242, 398, 346, 456, 358, 405, 303, 244, 189, 361, 215, 348, 419, 406, 464, 362, 409, 219, 311,
    421, 410, 231, 248, 369, 190, 364, 335, 480, 315, 221, 370, 422, 425, 451, 235, 412, 343, 372, 317, 222, 426, 453, 237, 433, 347, 243, 454, 318,
    376, 428, 238, 359, 457, 399, 434, 349, 245, 458, 363, 127, 191, 407, 436, 465, 246, 350, 460, 249, 411, 365, 440, 374, 423, 466, 250, 371, 481,
    413, 366, 468, 429, 252, 373, 482, 427, 414, 223, 472, 455, 377, 435, 319, 484, 430, 488, 239, 378, 459, 437, 380, 461, 496, 351, 467, 438, 251,
    462, 442, 441, 469, 247, 367, 253, 375, 444, 470, 483, 415, 485, 473, 474, 254, 379, 431, 489, 486, 476, 439, 490, 463, 381, 497, 492, 443, 382,
    498, 445, 471, 500, 446, 475, 487, 504, 255, 477, 491, 478, 383, 493, 499, 502, 494, 501, 447, 505, 506, 479, 508, 495, 503, 507, 509, 510, 511};
const unsigned char kInputInterleaver[kInterleaverMax] = {
    0, 2, 4, 7, 9, 14, 19, 20, 24, 25, 26, 28, 31, 34, 42, 45, 49, 50, 51, 53, 54, 56, 58, 59, 61, 62, 65, 66, 67, 69, 70, 71, 72, 76, 77, 81, 82,
    83, 87, 88, 89, 91, 93, 95, 98, 101, 104, 106, 108, 110, 111, 113, 115, 118, 119, 120, 122, 123, 126, 127, 129, 132, 134, 138, 139, 140, 1, 3,
    5, 8, 10, 15, 21, 27, 29, 32, 35, 43, 46, 52, 55, 57, 60, 63, 68, 73, 78, 84, 90, 92, 94, 96, 99, 102, 105, 107, 109, 112, 114, 116, 121, 124,
    128, 130, 133, 135, 141, 6, 11, 16, 22, 30, 33, 36, 44, 47, 64, 74, 79, 85, 97, 100, 103, 117, 125, 131, 136, 142, 12, 17, 23, 37, 48, 75, 80,
    86, 137, 143, 13, 18, 38, 144, 39, 145, 40, 146, 41, 147, 148, 149, 150, 151, 152, 153, 154, 155, 156, 157, 158, 159, 160, 161, 162, 163};
const unsigned char kSubBlock[32] = {0, 1, 2, 4, 3, 5, 6, 7, 8, 16, 9, 17, 10, 18, 11, 19, 12, 20, 13, 21, 14, 22, 15, 23, 24, 25, 26, 28, 27, 29, 30, 31};
// TS 38.212 5.3.2-3: row, column, the shift for each of the eight sets of lifting sizes.
const short kBaseGraph[kGraphEdges][10] = {
    {0, 0, 9, 174, 0, 72, 3, 156, 143, 145}, {0, 1, 117, 97, 0, 110, 26, 143, 19, 131}, {0, 2, 204, 166, 0, 23, 53, 14, 176, 71},
    {0, 3, 26, 66, 0, 181, 35, 3, 165, 21}, {0, 6, 189, 71, 0, 95, 115, 40, 196, 23}, {0, 9, 205, 172, 0, 8, 127, 123, 13, 112},
    {0, 10, 0, 0, 0, 1, 0, 0, 0, 1}, {0, 11, 0, 0, 0, 0, 0, 0, 0, 0}, {1, 0, 167, 27, 137, 53, 19, 17, 18, 142},
    {1, 3, 166, 36, 124, 156, 94, 65, 27, 174}, {1, 4, 253, 48, 0, 115, 104, 63, 3, 183}, {1, 5, 125, 92, 0, 156, 66, 1, 102, 27},
    {1, 6, 226, 31, 88, 115, 84, 55, 185, 96}, {1, 7, 156, 187, 0, 200, 98, 37, 17, 23}, {1, 8, 224, 185, 0, 29, 69, 171, 14, 9},
    {1, 9, 252, 3, 55, 31, 50, 133, 180, 167}, {1, 11, 0, 0, 0, 0, 0, 0, 0, 0}, {1, 12, 0, 0, 0, 0, 0, 0, 0, 0},
    {2, 0, 81, 25, 20, 152, 95, 98, 126, 74}, {2, 1, 114, 114, 94, 131, 106, 168, 163, 31}, {2, 3, 44, 117, 99, 46, 92, 107, 47, 3},
    {2, 4, 52, 110, 9, 191, 110, 82, 183, 53}, {2, 8, 240, 114, 108, 91, 111, 142, 132, 155}, {2, 10, 1, 1, 1, 0, 1, 1, 1, 0},
    {2, 12, 0, 0, 0, 0, 0, 0, 0, 0}, {2, 13, 0, 0, 0, 0, 0, 0, 0, 0}, {3, 1, 8, 136, 38, 185, 120, 53, 36, 239},
    {3, 2, 58, 175, 15, 6, 121, 174, 48, 171}, {3, 4, 158, 113, 102, 36, 22, 174, 18, 95}, {3, 5, 104, 72, 146, 124, 4, 127, 111, 110},
    {3, 6, 209, 123, 12, 124, 73, 17, 203, 159}, {3, 7, 54, 118, 57, 110, 49, 89, 3, 199}, {3, 8, 18, 28, 53, 156, 128, 17, 191, 43},
    {3, 9, 128, 186, 46, 133, 79, 105, 160, 75}, {3, 10, 0, 0, 0, 1, 0, 0, 0, 1}, {3, 13, 0, 0, 0, 0, 0, 0, 0, 0},
    {4, 0, 179, 72, 0, 200, 42, 86, 43, 29}, {4, 1, 214, 74, 136, 16, 24, 67, 27, 140}, {4, 11, 71, 29, 157, 101, 51, 83, 117, 180},
    {4, 14, 0, 0, 0, 0, 0, 0, 0, 0}, {5, 0, 231, 10, 0, 185, 40, 79, 136, 121}, {5, 1, 41, 44, 131, 138, 140, 84, 49, 41},
    {5, 5, 194, 121, 142, 170, 84, 35, 36, 169}, {5, 7, 159, 80, 141, 219, 137, 103, 132, 88}, {5, 11, 103, 48, 64, 193, 71, 60, 62, 207},
    {5, 15, 0, 0, 0, 0, 0, 0, 0, 0}, {6, 0, 155, 129, 0, 123, 109, 47, 7, 137}, {6, 5, 228, 92, 124, 55, 87, 154, 34, 72},
    {6, 7, 45, 100, 99, 31, 107, 10, 198, 172}, {6, 9, 28, 49, 45, 222, 133, 155, 168, 124}, {6, 11, 158, 184, 148, 209, 139, 29, 12, 56},
    {6, 16, 0, 0, 0, 0, 0, 0, 0, 0}, {7, 1, 129, 80, 0, 103, 97, 48, 163, 86}, {7, 5, 147, 186, 45, 13, 135, 125, 78, 186},
    {7, 7, 140, 16, 148, 105, 35, 24, 143, 87}, {7, 11, 3, 102, 96, 150, 108, 47, 107, 172}, {7, 13, 116, 143, 78, 181, 65, 55, 58, 154},
    {7, 17, 0, 0, 0, 0, 0, 0, 0, 0}, {8, 0, 142, 118, 0, 147, 70, 53, 101, 176}, {8, 1, 94, 70, 65, 43, 69, 31, 177, 169},
    {8, 12, 230, 152, 87, 152, 88, 161, 22, 225}, {8, 18, 0, 0, 0, 0, 0, 0, 0, 0}, {9, 1, 203, 28, 0, 2, 97, 104, 186, 167},
    {9, 8, 205, 132, 97, 30, 40, 142, 27, 238}, {9, 10, 61, 185, 51, 184, 24, 99, 205, 48}, {9, 11, 247, 178, 85, 83, 49, 64, 81, 68},
    {9, 19, 0, 0, 0, 0, 0, 0, 0, 0}, {10, 0, 11, 59, 0, 174, 46, 111, 125, 38}, {10, 1, 185, 104, 17, 150, 41, 25, 60, 217},
    {10, 6, 0, 22, 156, 8, 101, 174, 177, 208}, {10, 7, 117, 52, 20, 56, 96, 23, 51, 232}, {10, 20, 0, 0, 0, 0, 0, 0, 0, 0},
    {11, 0, 11, 32, 0, 99, 28, 91, 39, 178}, {11, 7, 236, 92, 7, 138, 30, 175, 29, 214}, {11, 9, 210, 174, 4, 110, 116, 24, 35, 168},
    {11, 13, 56, 154, 2, 99, 64, 141, 8, 51}, {11, 21, 0, 0, 0, 0, 0, 0, 0, 0}, {12, 1, 63, 39, 0, 46, 33, 122, 18, 124},
    {12, 3, 111, 93, 113, 217, 122, 11, 155, 122}, {12, 11, 14, 11, 48, 109, 131, 4, 49, 72}, {12, 22, 0, 0, 0, 0, 0, 0, 0, 0},
    {13, 0, 83, 49, 0, 37, 76, 29, 32, 48}, {13, 1, 2, 125, 112, 113, 37, 91, 53, 57}, {13, 8, 38, 35, 102, 143, 62, 27, 95, 167},
    {13, 13, 222, 166, 26, 140, 47, 127, 186, 219}, {13, 23, 0, 0, 0, 0, 0, 0, 0, 0}, {14, 1, 115, 19, 0, 36, 143, 11, 91, 82},
    {14, 6, 145, 118, 138, 95, 51, 145, 20, 232}, {14, 11, 3, 21, 57, 40, 130, 8, 52, 204}, {14, 13, 232, 163, 27, 116, 97, 166, 109, 162},
    {14, 24, 0, 0, 0, 0, 0, 0, 0, 0}, {15, 0, 51, 68, 0, 116, 139, 137, 174, 38}, {15, 10, 175, 63, 73, 200, 96, 103, 108, 217},
    {15, 11, 213, 81, 99, 110, 128, 40, 102, 157}, {15, 25, 0, 0, 0, 0, 0, 0, 0, 0}, {16, 1, 203, 87, 0, 75, 48, 78, 125, 170},
    {16, 9, 142, 177, 79, 158, 9, 158, 31, 23}, {16, 11, 8, 135, 111, 134, 28, 17, 54, 175}, {16, 12, 242, 64, 143, 97, 8, 165, 176, 202},
    {16, 26, 0, 0, 0, 0, 0, 0, 0, 0}, {17, 1, 254, 158, 0, 48, 120, 134, 57, 196}, {17, 5, 124, 23, 24, 132, 43, 23, 201, 173},
    {17, 11, 114, 9, 109, 206, 65, 62, 142, 195}, {17, 12, 64, 6, 18, 2, 42, 163, 35, 218}, {17, 27, 0, 0, 0, 0, 0, 0, 0, 0},
    {18, 0, 220, 186, 0, 68, 17, 173, 129, 128}, {18, 6, 194, 6, 18, 16, 106, 31, 203, 211}, {18, 7, 50, 46, 86, 156, 142, 22, 140, 210},
    {18, 28, 0, 0, 0, 0, 0, 0, 0, 0}, {19, 0, 87, 58, 0, 35, 79, 13, 110, 39}, {19, 1, 20, 42, 158, 138, 28, 135, 124, 84},
    {19, 10, 185, 156, 154, 86, 41, 145, 52, 88}, {19, 29, 0, 0, 0, 0, 0, 0, 0, 0}, {20, 1, 26, 76, 0, 6, 2, 128, 196, 117},
    {20, 4, 105, 61, 148, 20, 103, 52, 35, 227}, {20, 11, 29, 153, 104, 141, 78, 173, 114, 6}, {20, 30, 0, 0, 0, 0, 0, 0, 0, 0},
    {21, 0, 76, 157, 0, 80, 91, 156, 10, 238}, {21, 8, 42, 175, 17, 43, 75, 166, 122, 13}, {21, 13, 210, 67, 33, 81, 81, 40, 23, 11},
    {21, 31, 0, 0, 0, 0, 0, 0, 0, 0}, {22, 1, 222, 20, 0, 49, 54, 18, 202, 195}, {22, 2, 63, 52, 4, 1, 132, 163, 126, 44},
    {22, 32, 0, 0, 0, 0, 0, 0, 0, 0}, {23, 0, 23, 106, 0, 156, 68, 110, 52, 5}, {23, 3, 235, 86, 75, 54, 115, 132, 170, 94},
    {23, 5, 238, 95, 158, 134, 56, 150, 13, 111}, {23, 33, 0, 0, 0, 0, 0, 0, 0, 0}, {24, 1, 46, 182, 0, 153, 30, 113, 113, 81},
    {24, 2, 139, 153, 69, 88, 42, 108, 161, 19}, {24, 9, 8, 64, 87, 63, 101, 61, 88, 130}, {24, 34, 0, 0, 0, 0, 0, 0, 0, 0},
    {25, 0, 228, 45, 0, 211, 128, 72, 197, 66}, {25, 5, 156, 21, 65, 94, 63, 136, 194, 95}, {25, 35, 0, 0, 0, 0, 0, 0, 0, 0},
    {26, 2, 29, 67, 0, 90, 142, 36, 164, 146}, {26, 7, 143, 137, 100, 6, 28, 38, 172, 66}, {26, 12, 160, 55, 13, 221, 100, 53, 49, 190},
    {26, 13, 122, 85, 7, 6, 133, 145, 161, 86}, {26, 36, 0, 0, 0, 0, 0, 0, 0, 0}, {27, 0, 8, 103, 0, 27, 13, 42, 168, 64},
    {27, 6, 151, 50, 32, 118, 10, 104, 193, 181}, {27, 37, 0, 0, 0, 0, 0, 0, 0, 0}, {28, 1, 98, 70, 0, 216, 106, 64, 14, 7},
    {28, 2, 101, 111, 126, 212, 77, 24, 186, 144}, {28, 5, 135, 168, 110, 193, 43, 149, 46, 16}, {28, 38, 0, 0, 0, 0, 0, 0, 0, 0},
    {29, 0, 18, 110, 0, 108, 133, 139, 50, 25}, {29, 4, 28, 17, 154, 61, 25, 161, 27, 57}, {29, 39, 0, 0, 0, 0, 0, 0, 0, 0},
    {30, 2, 71, 120, 0, 106, 87, 84, 70, 37}, {30, 5, 240, 154, 35, 44, 56, 173, 17, 139}, {30, 7, 9, 52, 51, 185, 104, 93, 50, 221},
    {30, 9, 84, 56, 134, 176, 70, 29, 6, 17}, {30, 40, 0, 0, 0, 0, 0, 0, 0, 0}, {31, 1, 106, 3, 0, 147, 80, 117, 115, 201},
    {31, 13, 1, 170, 20, 182, 139, 148, 189, 46}, {31, 41, 0, 0, 0, 0, 0, 0, 0, 0}, {32, 0, 242, 84, 0, 108, 32, 116, 110, 179},
    {32, 5, 44, 8, 20, 21, 89, 73, 0, 14}, {32, 12, 166, 17, 122, 110, 71, 142, 163, 116}, {32, 42, 0, 0, 0, 0, 0, 0, 0, 0},
    {33, 2, 132, 165, 0, 71, 135, 105, 163, 46}, {33, 7, 164, 179, 88, 12, 6, 137, 173, 2}, {33, 10, 235, 124, 13, 109, 2, 29, 179, 106},
    {33, 43, 0, 0, 0, 0, 0, 0, 0, 0}, {34, 0, 147, 173, 0, 29, 37, 11, 197, 184}, {34, 12, 85, 177, 19, 201, 25, 41, 191, 135},
    {34, 13, 36, 12, 78, 69, 114, 162, 193, 141}, {34, 44, 0, 0, 0, 0, 0, 0, 0, 0}, {35, 1, 57, 77, 0, 91, 60, 126, 157, 85},
    {35, 5, 40, 184, 157, 165, 137, 152, 167, 225}, {35, 11, 63, 18, 6, 55, 93, 172, 181, 175}, {35, 45, 0, 0, 0, 0, 0, 0, 0, 0},
    {36, 0, 140, 25, 0, 1, 121, 73, 197, 178}, {36, 2, 38, 151, 63, 175, 129, 154, 167, 112}, {36, 7, 154, 170, 82, 83, 26, 129, 179, 106},
    {36, 46, 0, 0, 0, 0, 0, 0, 0, 0}, {37, 10, 219, 37, 0, 40, 97, 167, 181, 154}, {37, 13, 151, 31, 144, 12, 56, 38, 193, 114},
    {37, 47, 0, 0, 0, 0, 0, 0, 0, 0}, {38, 1, 31, 84, 0, 37, 1, 112, 157, 42}, {38, 5, 66, 151, 93, 97, 70, 7, 173, 41},
    {38, 11, 38, 190, 19, 46, 1, 19, 191, 105}, {38, 48, 0, 0, 0, 0, 0, 0, 0, 0}, {39, 0, 239, 93, 0, 106, 119, 109, 181, 167},
    {39, 7, 172, 132, 24, 181, 32, 6, 157, 45}, {39, 12, 34, 57, 138, 154, 142, 105, 173, 189}, {39, 49, 0, 0, 0, 0, 0, 0, 0, 0},
    {40, 2, 0, 103, 0, 98, 6, 160, 193, 78}, {40, 10, 75, 107, 36, 35, 73, 156, 163, 67}, {40, 13, 120, 163, 143, 36, 102, 82, 179, 180},
    {40, 50, 0, 0, 0, 0, 0, 0, 0, 0}, {41, 1, 129, 147, 0, 120, 48, 132, 191, 53}, {41, 5, 229, 7, 2, 101, 47, 6, 197, 215},
    {41, 11, 118, 60, 55, 81, 19, 8, 167, 230}, {41, 51, 0, 0, 0, 0, 0, 0, 0, 0}};
const int kLiftBase[8] = {2, 3, 5, 7, 9, 11, 13, 15};
const int kLiftMax = 384;
// TS 38.212 5.4.2.1-2: where each redundancy version starts, in lifting sizes.
const int kStart[4] = {0, 13, 25, 43};

// TS 38.213 13-1 (15 kHz) and 13-4 (30 kHz): resource blocks, symbols, offset.
const int kCoreset15[15][3] = {{24, 2, 0}, {24, 2, 2}, {24, 2, 4}, {24, 3, 0}, {24, 3, 2}, {24, 3, 4}, {48, 1, 12}, {48, 1, 16},
                               {48, 2, 12}, {48, 2, 16}, {48, 3, 12}, {48, 3, 16}, {96, 1, 38}, {96, 2, 38}, {96, 3, 38}};
const int kCoreset30[16][3] = {{24, 2, 0}, {24, 2, 1}, {24, 2, 2}, {24, 2, 3}, {24, 2, 4}, {24, 3, 0}, {24, 3, 1}, {24, 3, 2},
                               {24, 3, 3}, {24, 3, 4}, {48, 1, 12}, {48, 1, 14}, {48, 1, 16}, {48, 2, 12}, {48, 2, 14}, {48, 2, 16}};
// TS 38.213 13-11: offset (ms), 2 x M, the first symbol (-1: the second block
// of a slot comes after the first one's).
const int kSearchSpace[16][3] = {{0, 2, 0}, {0, 1, -1}, {2, 2, 0}, {2, 1, -1}, {5, 2, 0}, {5, 1, -1}, {7, 2, 0}, {7, 1, -1},
                                 {0, 4, 0}, {5, 4, 0}, {0, 2, 1}, {0, 2, 2}, {2, 2, 1}, {2, 2, 2}, {5, 2, 1}, {5, 2, 2}};

// TS 38.214 5.1.3.1-1, the QPSK rows: rate x 1024.
const int kMcsRate[10] = {120, 157, 193, 251, 308, 379, 449, 526, 602, 679};
// TS 38.214 5.1.3.2-1.
const int kBlockSizes[] = {24, 32, 40, 48, 56, 64, 72, 80, 88, 96, 104, 112, 120, 128, 136, 144, 152, 160, 168, 176, 184, 192, 208, 224,
                           240, 256, 272, 288, 304, 320, 336, 352, 368, 384, 408, 432, 456, 480, 504, 528, 552, 576, 608, 640, 672, 704, 736, 768,
                           808, 848, 888, 928, 984, 1032, 1064, 1128, 1160, 1192, 1224, 1256, 1288, 1320, 1352, 1416, 1480, 1544, 1608, 1672, 1736,
                           1800, 1864, 1928, 2024, 2088, 2152, 2216, 2280, 2408, 2472, 2536, 2600, 2664, 2728, 2792, 2856, 2976};
const int kBlockSizeCount = sizeof kBlockSizes / sizeof kBlockSizes[0];
const int kElementsMax = 156;  // counted per resource block
// TS 38.214 5.1.2.1.1-2: first symbol and length for the first reference
// symbol at 2 and at 3; the rows of mapping type B are 0 (not read).
const int kTimes[2][16][2] = {
    {{2, 12}, {2, 10}, {2, 9}, {2, 7}, {2, 5}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {1, 13}, {1, 6}, {2, 4}, {0, 0}, {0, 0}},
    {{3, 11}, {3, 9}, {3, 8}, {3, 6}, {3, 4}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {1, 13}, {1, 6}, {2, 4}, {0, 0}, {0, 0}}};

int rivBits(int prb) {
    int n = 0;
    while ((1 << n) < prb * (prb + 1) / 2) ++n;
    return n;
}

// Where bit i of the payload sits before the CRC (TS 38.212 7.1.1).
struct PayloadOrder {
    int at[kPayloadBits];
    PayloadOrder() {
        static const int kG[kPayloadBits] = {16, 23, 18, 17, 8, 30, 10, 6, 24, 7, 0, 5, 3, 2, 1, 4, 9, 11, 12, 13, 14, 15, 19, 20, 21, 22, 25, 26, 27, 28, 29, 31};
        int frame = 0, other = 14;
        for (int i = 0; i < kPayloadBits; ++i) {
            if ((i >= 1 && i <= 6) || (i >= 24 && i <= 27)) at[i] = kG[frame++];
            else if (i == 28) at[i] = kG[10];
            else if (i > 28) at[i] = kG[i - 18];
            else at[i] = kG[other++];
        }
    }
};
const PayloadOrder& payloadOrder() {
    static const PayloadOrder o;
    return o;
}
// The first scrambling: a sequence that the frame number's 2nd and 3rd bits
// choose, not on those bits nor on the half frame's.
void payloadMask(int cell, int v, Bits& m) {
    const PayloadOrder& o = payloadOrder();
    const int each = kPayloadBits - 3;
    Bits s;
    gold(static_cast<uint32_t>(cell), 4 * each, s);
    m.assign(kPayloadBits, 0);
    for (int i = 0, j = v * each; i < kPayloadBits; ++i)
        if (i != o.at[25] && i != o.at[26] && i != o.at[28]) m[i] = s[j++];
}

// Successive cancellation list decoding, min-sum.  A path keeps the soft
// values of the current node of every stage (the stage of size h at h) and
// the partial sums of the finished left halves.
struct Path {
    float l[2 * kPolarSize];
    unsigned char s[kPolarSize], u[kPolarSize];
    float metric;
};
void pathDown(Path& p, int i) {
    int h = kPolarSize;
    if (i) {
        for (h = 1; !(i & h);) h <<= 1;
        const float* a = p.l + 2 * h;
        for (int k = 0; k < h; ++k) p.l[h + k] = a[k + h] + (p.s[h + k] ? -a[k] : a[k]);
    }
    for (h >>= 1; h; h >>= 1) {
        const float* a = p.l + 2 * h;
        for (int k = 0; k < h; ++k) {
            const float x = a[k], y = a[k + h], q = std::min(std::fabs(x), std::fabs(y));
            p.l[h + k] = (x < 0) != (y < 0) ? -q : q;
        }
    }
}
void pathUp(Path& p, int i, int bit) {
    unsigned char c[kPolarSize];
    c[0] = p.u[i] = static_cast<unsigned char>(bit);
    int h = 1;
    for (; h < kPolarSize && (i & h); h <<= 1)
        for (int k = 0; k < h; ++k) {
            c[k + h] = c[k];
            c[k] ^= p.s[h + k];
        }
    if (h < kPolarSize) std::memcpy(p.s + h, c, h);
}

}  // namespace

int usefulStart(int l, int scsKHz) {
    const int symbol = symbolSamples(scsKHz), prefix = symbol - usefulSamples(scsKHz);
    return kLongPrefix * (l >= 7 && scsKHz == 15 ? 2 : 1) + prefix + l * symbol;
}

// ------------------------------------------------------------ sequences --

void gold(uint32_t init, int n, Bits& c) {
    c.resize(n);
    uint32_t a = 1, b = init & 0x7FFFFFFF;
    for (int i = 0; i < kGoldSkip + n; ++i) {
        if (i >= kGoldSkip) c[i - kGoldSkip] = static_cast<unsigned char>((a ^ b) & 1);
        const uint32_t na = ((a >> 3) ^ a) & 1, nb = ((b >> 3) ^ (b >> 2) ^ (b >> 1) ^ b) & 1;
        a = a >> 1 | na << 30;
        b = b >> 1 | nb << 30;
    }
}

void pss(int id2, std::vector<float>& d) {
    int x[kSyncCarriers + 7] = {0, 1, 1, 0, 1, 1, 1};
    for (int i = 0; i < kSyncCarriers; ++i) x[i + 7] = x[i + 4] ^ x[i];
    d.resize(kSyncCarriers);
    for (int n = 0; n < kSyncCarriers; ++n) d[n] = static_cast<float>(1 - 2 * x[(n + 43 * id2) % kSyncCarriers]);
}

void sss(int cell, std::vector<float>& d) {
    int a[kSyncCarriers + 7] = {1}, b[kSyncCarriers + 7] = {1};
    for (int i = 0; i < kSyncCarriers; ++i) {
        a[i + 7] = a[i + 4] ^ a[i];
        b[i + 7] = b[i + 1] ^ b[i];
    }
    const int id1 = cell / 3, id2 = cell % 3, m0 = 15 * (id1 / 112) + 5 * id2, m1 = id1 % 112;
    d.resize(kSyncCarriers);
    for (int n = 0; n < kSyncCarriers; ++n)
        d[n] = static_cast<float>((1 - 2 * a[(n + m0) % kSyncCarriers]) * (1 - 2 * b[(n + m1) % kSyncCarriers]));
}

void qpsk(const Bits& c, std::vector<Cf>& r) {
    const float a = static_cast<float>(std::sqrt(0.5));
    r.resize(c.size() / 2);
    for (std::size_t i = 0; i < r.size(); ++i) r[i] = Cf(c[2 * i] ? -a : a, c[2 * i + 1] ? -a : a);
}

void pbchReference(int cell, int index, std::vector<Cf>& r) {
    Bits c;
    gold((static_cast<uint32_t>(index + 1) * (cell / 4 + 1) << 11) + (static_cast<uint32_t>(index + 1) << 6) + cell % 4, 288, c);
    qpsk(c, r);
}

void controlReference(int cell, int slot, int l, int n, std::vector<Cf>& r) {
    Bits c;
    gold((static_cast<uint32_t>(kSlotSymbols * slot + l + 1) * (2 * cell + 1) << 17) + 2 * cell, 2 * n, c);  // (modulo 2^31 in gold)
    qpsk(c, r);
}

void pbchRes(int cell, std::vector<Re>& reference, std::vector<Re>& data) {
    reference.clear();
    data.clear();
    for (int l = 1; l < kBlockSymbols; ++l)
        for (int k = 0; k < kBlockCarriers; ++k) {
            if (l == 2 && k >= 48 && k < 192) continue;
            const Re e = {static_cast<short>(l), static_cast<short>(k)};
            (k % 4 == cell % 4 ? reference : data).push_back(e);
        }
}

int blockSymbol(int index, bool caseB) {
    static const int kB[4] = {4, 8, 16, 20};
    return caseB ? kB[index % 4] + 28 * (index / 4) : 2 + 6 * (index % 2) + kSlotSymbols * (index / 2);
}

// --------------------------------------------------------------- coding --

unsigned crcBits(const Bits& b, std::size_t n, unsigned poly, int width, unsigned start) {
    const unsigned top = 1u << (width - 1), mask = (top << 1) - 1;
    unsigned r = start;
    for (std::size_t i = 0; i < n; ++i) {
        const bool f = ((r & top) != 0) != (b[i] != 0);
        r = r << 1 & mask;
        if (f) r ^= poly;
    }
    return r;
}

void appendBits(Bits& b, unsigned v, int n) {
    for (int i = n - 1; i >= 0; --i) b.push_back(static_cast<unsigned char>(v >> i & 1));
}

unsigned field(const Bits& b, std::size_t at, int n) {
    unsigned v = 0;
    for (int i = 0; i < n; ++i) v = v << 1 | b[at + i];
    return v;
}

PolarCode::PolarCode(int k, int e) : k_(k), e_(e), place_(kPolarSize), frozen_(kPolarSize, 1) {
    const int n = kPolarSize;
    for (int i = 0; i < n; ++i) place_[i] = kSubBlock[32 * i / n] * (n / 32) + i % (n / 32);
    std::vector<char> unused(n, 0);
    if (e < n) {  // punctured (5.4.1.1): the first bits are not sent
        for (int i = 0; i < n - e; ++i) unused[place_[i]] = 1;
        const int first = 4 * e >= 3 * n ? (3 * n - 2 * e + 3) / 4 : (9 * n - 4 * e + 15) / 16;
        for (int i = 0; i < first; ++i) unused[i] = 1;
    }
    for (int i = n - 1; i >= 0 && static_cast<int>(info_.size()) < k; --i)
        if (!unused[kReliability[i]]) info_.push_back(kReliability[i]);
    std::sort(info_.begin(), info_.end());
    for (std::size_t i = 0; i < info_.size(); ++i) frozen_[info_[i]] = 0;
    for (int i = 0; i < kInterleaverMax; ++i)
        if (kInputInterleaver[i] >= kInterleaverMax - k) order_.push_back(kInputInterleaver[i] - (kInterleaverMax - k));
}

void PolarCode::encode(const Bits& word, Bits& sent) const {
    const int n = kPolarSize;
    Bits u(n, 0);
    for (int i = 0; i < k_; ++i) u[info_[i]] = word[order_[i]];
    for (int h = 1; h < n; h *= 2)
        for (int i = 0; i < n; i += 2 * h)
            for (int j = i; j < i + h; ++j) u[j] ^= u[j + h];
    sent.resize(e_);
    const int skip = e_ < n ? n - e_ : 0;
    for (int i = 0; i < e_; ++i) sent[i] = u[place_[(i + skip) % n]];
}

void PolarCode::decode(const std::vector<float>& soft, int list, std::vector<Bits>& words) const {
    const int n = kPolarSize, most = std::min(list, kMaxList), skip = e_ < n ? n - e_ : 0;
    std::vector<Path> now(most), next(most);
    std::fill(now[0].l + n, now[0].l + 2 * n, 0.f);
    for (int i = 0; i < e_; ++i) now[0].l[n + place_[(i + skip) % n]] += soft[i];
    now[0].metric = 0;
    int paths = 1;
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < paths; ++j) pathDown(now[j], i);
        if (frozen_[i]) {
            for (int j = 0; j < paths; ++j) {
                if (now[j].l[1] < 0) now[j].metric -= now[j].l[1];
                pathUp(now[j], i, 0);
            }
            continue;
        }
        std::pair<float, int> m[2 * kMaxList];
        for (int j = 0; j < paths; ++j) {
            const float x = now[j].l[1];
            m[2 * j] = std::make_pair(now[j].metric + std::max(0.f, -x), 2 * j);
            m[2 * j + 1] = std::make_pair(now[j].metric + std::max(0.f, x), 2 * j + 1);
        }
        std::sort(m, m + 2 * paths);
        const int keep = std::min(2 * paths, most);
        for (int j = 0; j < keep; ++j) {
            next[j] = now[m[j].second >> 1];
            next[j].metric = m[j].first;
            pathUp(next[j], i, m[j].second & 1);
        }
        now.swap(next);
        paths = keep;
    }
    std::vector<std::pair<float, int> > rank;
    for (int j = 0; j < paths; ++j) rank.push_back(std::make_pair(now[j].metric, j));
    std::sort(rank.begin(), rank.end());
    words.assign(paths, Bits(k_));
    for (int j = 0; j < paths; ++j)
        for (int i = 0; i < k_; ++i) words[j][order_[i]] = now[rank[j].second].u[info_[i]];
}

// ----------------------------------------------------- the PBCH's payload --

void mibBits(const Mib& m, Bits& p) {
    p.clear();
    appendBits(p, 0, 1);
    appendBits(p, static_cast<unsigned>(m.frameNumber) >> 4, 6);
    appendBits(p, m.scsCommonKHz == 30, 1);
    appendBits(p, static_cast<unsigned>(m.kSsb) & 15, 4);
    appendBits(p, m.dmrsPosition == 3, 1);
    appendBits(p, static_cast<unsigned>(m.coresetZero), 4);
    appendBits(p, static_cast<unsigned>(m.searchSpaceZero), 4);
    appendBits(p, !m.barred, 1);
    appendBits(p, !m.reselection, 1);
    appendBits(p, 0, 1);
    appendBits(p, static_cast<unsigned>(m.frameNumber) & 15, 4);
    appendBits(p, static_cast<unsigned>(m.halfFrame), 1);
    appendBits(p, static_cast<unsigned>(m.kSsb) >> 4, 1);
    appendBits(p, 0, 2);
}

bool parseMib(const Bits& p, Mib& m) {
    if (p.size() != static_cast<std::size_t>(kPayloadBits) || p[0]) return false;
    m.frameNumber = static_cast<int>(field(p, 1, 6) << 4 | field(p, 24, 4));
    m.scsCommonKHz = p[7] ? 30 : 15;
    m.kSsb = static_cast<int>(field(p, 8, 4)) | p[29] << 4;
    m.dmrsPosition = p[12] ? 3 : 2;
    m.coresetZero = static_cast<int>(field(p, 13, 4));
    m.searchSpaceZero = static_cast<int>(field(p, 17, 4));
    m.barred = !p[21];
    m.reselection = !p[22];
    m.halfFrame = p[28];
    return true;
}

void pbchWord(const Bits& payload, int cell, Bits& word) {
    const PayloadOrder& o = payloadOrder();
    Bits mask;
    payloadMask(cell, payload[25] << 1 | payload[26], mask);
    word.resize(kPayloadBits);
    for (int i = 0; i < kPayloadBits; ++i) word[o.at[i]] = payload[i] ^ mask[o.at[i]];
    appendBits(word, crcBits(word, kPayloadBits, kCrc24c, 24), 24);
}

bool pbchPayload(const Bits& word, int cell, Bits& payload) {
    if (word.size() != static_cast<std::size_t>(kPbchWord) || crcBits(word, kPbchWord, kCrc24c, 24) != 0) return false;
    if (std::find(word.begin(), word.end(), 1) == word.end()) return false;  // (all zeros satisfies any CRC)
    const PayloadOrder& o = payloadOrder();
    Bits mask;
    payloadMask(cell, word[o.at[25]] << 1 | word[o.at[26]], mask);
    payload.resize(kPayloadBits);
    for (int i = 0; i < kPayloadBits; ++i) payload[i] = word[o.at[i]] ^ mask[o.at[i]];
    return true;
}

void pbchScrambling(int cell, int v, Bits& c) {
    gold(static_cast<uint32_t>(cell), kPbchBits * (v + 1), c);
    c.erase(c.begin(), c.begin() + kPbchBits * v);
}

// ------------------------------------------------- the control channel --

bool coresetZero(int scsKHz, int index, Coreset& c) {
    if (index < 0 || index > 15 || (scsKHz == 15 && index > 14)) return false;
    const int* t = scsKHz == 15 ? kCoreset15[index] : kCoreset30[index];
    c = Coreset(t[0], t[1], t[2]);
    return true;
}

Occasion searchSpaceZero(int scsKHz, int index, int block, int coresetSymbols) {
    const int* t = kSearchSpace[index & 15];
    const int slots = slotsPerFrame(scsKHz), n = t[0] * scsKHz / 15 + block * t[1] / 2;
    Occasion o;
    o.slot = n % slots;
    o.oddFrame = n / slots % 2;
    o.symbol = t[2] >= 0 ? t[2] : block % 2 * coresetSymbols;
    return o;
}

void controlElements(const Coreset& c, int cell, std::vector<std::vector<Re> >& cce) {
    const int n = c.prb * c.symbols / 6, rows = n / 2;  // (bundles of 6 groups, interleaved over 2 rows)
    cce.assign(n, std::vector<Re>());
    for (int j = 0; j < n; ++j) {
        const int b = (j % 2 * rows + j / 2 + cell) % n;
        for (int r = 6 * b; r < 6 * b + 6; ++r) {
            const Re e = {static_cast<short>(r % c.symbols), static_cast<short>(r / c.symbols)};
            cce[j].push_back(e);
        }
    }
}

int dciBits(int prb) { return rivBits(prb) + 28; }

void dciWord(const Dci& d, int prb, Bits& w) {
    w.clear();
    appendBits(w, static_cast<unsigned>(d.riv), rivBits(prb));
    appendBits(w, static_cast<unsigned>(d.time), 4);
    appendBits(w, d.interleaved, 1);
    appendBits(w, static_cast<unsigned>(d.mcs), 5);
    appendBits(w, static_cast<unsigned>(d.rv), 2);
    appendBits(w, d.otherSi, 1);
    appendBits(w, 0, 15);
    const Bits ones(kControlCrc, 1);  // (7.3.2: 24 ones go before)
    appendBits(w, crcBits(w, w.size(), kCrc24c, kControlCrc, crcBits(ones, ones.size(), kCrc24c, kControlCrc)) ^ kSiRnti, kControlCrc);
}

bool parseDci(const Bits& w, int prb, Dci& d) {
    const int n = dciBits(prb), riv = rivBits(prb);
    if (w.size() != static_cast<std::size_t>(n + kControlCrc)) return false;
    const Bits ones(kControlCrc, 1);
    if ((crcBits(w, n, kCrc24c, kControlCrc, crcBits(ones, ones.size(), kCrc24c, kControlCrc)) ^ kSiRnti) != field(w, n, kControlCrc)) return false;
    d.riv = static_cast<int>(field(w, 0, riv));
    d.time = static_cast<int>(field(w, riv, 4));
    d.interleaved = w[riv + 4] != 0;
    d.mcs = static_cast<int>(field(w, riv + 5, 5));
    d.rv = static_cast<int>(field(w, riv + 10, 2));
    d.otherSi = w[riv + 12] != 0;
    return true;
}

// ---------------------------------------------------- the data channel --

int rivOf(int prb, int first, int count) {
    return count - 1 <= prb / 2 ? prb * (count - 1) + first : prb * (prb - count + 1) + prb - 1 - first;
}

bool allocation(const Dci& d, int prb, int dmrsPosition, Allocation& a) {
    int count = d.riv / prb + 1, first = d.riv % prb;
    if (first + count > prb) {
        count = prb - count + 2;
        first = prb - 1 - first;
    }
    if (count < 1 || first < 0 || first + count > prb || d.time < 0 || d.time > 15 || d.mcs < 0 || d.mcs > 9) return false;
    const int* t = kTimes[dmrsPosition == 3][d.time];
    const int from = t[0], end = t[0] + t[1];
    if (t[1] == 0 || end > kSlotSymbols || dmrsPosition < from || dmrsPosition >= end) return false;
    a.reference.assign(1, dmrsPosition);  // TS 38.211 7.4.1.1.2-3, up to two more
    if (end >= 13) {
        a.reference.push_back(7);
        a.reference.push_back(11);
    } else if (end >= 10) {
        a.reference.push_back(6);
        a.reference.push_back(9);
    } else if (end >= 8)
        a.reference.push_back(7);
    a.data.clear();
    for (int l = from; l < end; ++l)
        if (std::find(a.reference.begin(), a.reference.end(), l) == a.reference.end()) a.data.push_back(l);
    a.prbs.clear();
    const int bundles = (prb + kInterleavedBundle - 1) / kInterleavedBundle, columns = bundles / 2;
    for (int v = first; v < first + count; ++v) {  // TS 38.211 7.3.1.6
        const int j = v / kInterleavedBundle;
        const int to = !d.interleaved || j == bundles - 1 ? j : j % 2 * columns + j / 2;
        a.prbs.push_back(to * kInterleavedBundle + v % kInterleavedBundle);
    }
    const int symbols = static_cast<int>(a.data.size());
    a.codedBits = 24 * symbols * count;
    // TS 38.214 5.1.3.2
    const double info = static_cast<double>(std::min(kElementsMax, 12 * symbols)) * count * 2 * kMcsRate[d.mcs] / 1024;
    int step = 0;
    while (static_cast<double>(2 << step) <= info) ++step;
    step = std::max(3, step - 6);
    const int whole = std::max(24, static_cast<int>(info) >> step << step);
    a.blockBits = 0;
    for (int i = kBlockSizeCount - 1; i >= 0 && kBlockSizes[i] >= whole; --i) a.blockBits = kBlockSizes[i];
    return a.blockBits > 0;  // (SIB1 has at most 2976 bits)
}

LdpcCode::LdpcCode(int blockBits) : bits_(blockBits), z_(kLiftMax), rows_(kGraphRows) {
    const int b = blockBits + kBlockCrc, columns = b > 640 ? 10 : b > 560 ? 9 : b > 192 ? 8 : 6;
    int set = 1;
    for (int s = 0; s < 8; ++s)
        for (int z = kLiftBase[s]; z <= kLiftMax; z *= 2)
            if (columns * z >= b && z < z_) {
                z_ = z;
                set = s;
            }
    for (int i = 0; i < kGraphEdges; ++i) {
        const Edge e = {kBaseGraph[i][1], kBaseGraph[i][2 + set] % z_};
        rows_[kBaseGraph[i][0]].push_back(e);
    }
}

void LdpcCode::sentMap(int e, int rv, std::vector<int>& map) const {
    // The filler bits are left out; the first two columns are never sent.
    const int from = bits_ + kBlockCrc - 2 * z_, to = (kGraphSystematic - 2) * z_, n = circle();
    map.resize(e);
    int at = kStart[rv & 3] * z_;
    for (int i = 0; i < e; ++i) {
        if (at >= from && at < to) at = to;
        map[i] = at;
        at = (at + 1) % n;
    }
}

void LdpcCode::encode(const Bits& block, Bits& circle) const {
    Bits c(52 * z_, 0), sum(z_);
    std::copy(block.begin(), block.begin() + bits_, c.begin());
    const unsigned crc = crcBits(block, bits_, kCrc16, kBlockCrc);
    for (int i = 0; i < kBlockCrc; ++i) c[bits_ + i] = static_cast<unsigned char>(crc >> (kBlockCrc - 1 - i) & 1);
    // The sum of the first four rows leaves the first parity column alone,
    // with row 2's shift (rows 0 and 3 have the same one and cancel).
    int shift = 0;
    for (std::size_t i = 0; i < rows_[2].size(); ++i)
        if (rows_[2][i].column == kGraphSystematic) shift = rows_[2][i].shift;
    for (int r = 0; r < 4; ++r)
        for (std::size_t e = 0; e < rows_[r].size(); ++e)
            if (rows_[r][e].column < kGraphSystematic)
                for (int i = 0; i < z_; ++i) sum[i] ^= c[rows_[r][e].column * z_ + (i + rows_[r][e].shift) % z_];
    for (int i = 0; i < z_; ++i) c[kGraphSystematic * z_ + (i + shift) % z_] = sum[i];
    // Then every row gives one new column: rows 0, 1 the next two, row 3 the
    // fourth (row 2 holds by the sum), the others their own.
    static const int kCore[3][2] = {{0, 11}, {1, 12}, {3, 13}};
    for (int q = 0; q < 3 + kGraphRows - 4; ++q) {
        const int r = q < 3 ? kCore[q][0] : q + 1, own = q < 3 ? kCore[q][1] : kGraphSystematic + r;
        for (int i = 0; i < z_; ++i) {
            unsigned char v = 0;
            for (std::size_t e = 0; e < rows_[r].size(); ++e)
                if (rows_[r][e].column != own) v ^= c[rows_[r][e].column * z_ + (i + rows_[r][e].shift) % z_];
            c[own * z_ + i] = v;
        }
    }
    circle.assign(c.begin() + 2 * z_, c.end());
}

bool LdpcCode::decode(const std::vector<float>& soft, int iterations, Bits& block) const {
    std::vector<float> l(52 * z_, 0.f);
    std::copy(soft.begin(), soft.begin() + circle(), l.begin() + 2 * z_);
    std::fill(l.begin() + bits_ + kBlockCrc, l.begin() + kGraphSystematic * z_, kKnown);
    std::size_t edges = 0;
    for (int r = 0; r < kGraphRows; ++r) edges += rows_[r].size();
    std::vector<float> message(edges * z_, 0.f);
    std::vector<float> q;
    for (int it = 0; it < iterations; ++it) {
        float* m = &message[0];
        for (int r = 0; r < kGraphRows; ++r) {
            const std::vector<Edge>& row = rows_[r];
            const int n = static_cast<int>(row.size());
            q.resize(n);
            for (int i = 0; i < z_; ++i) {
                float least = kKnown * kKnown, second = least;
                int at = 0;
                bool sign = false;
                for (int e = 0; e < n; ++e) {
                    q[e] = l[row[e].column * z_ + (i + row[e].shift) % z_] - m[e * z_ + i];
                    const float a = std::fabs(q[e]);
                    sign ^= q[e] < 0;
                    if (a < least) {
                        second = least;
                        least = a;
                        at = e;
                    } else if (a < second)
                        second = a;
                }
                for (int e = 0; e < n; ++e) {
                    const float a = kMinSumScale * (e == at ? second : least), v = sign != (q[e] < 0) ? -a : a;
                    m[e * z_ + i] = v;
                    l[row[e].column * z_ + (i + row[e].shift) % z_] = q[e] + v;
                }
            }
            m += n * z_;
        }
        bool holds = true;
        for (int r = 0; r < kGraphRows && holds; ++r)
            for (int i = 0; i < z_ && holds; ++i) {
                bool odd = false;
                for (std::size_t e = 0; e < rows_[r].size(); ++e) odd ^= l[rows_[r][e].column * z_ + (i + rows_[r][e].shift) % z_] < 0;
                holds = !odd;
            }
        if (!holds) continue;
        block.resize(bits_ + kBlockCrc);
        bool any = false;
        for (std::size_t i = 0; i < block.size(); ++i) {
            block[i] = l[i] < 0;
            any |= block[i] != 0;
        }
        const bool good = any && crcBits(block, block.size(), kCrc16, kBlockCrc) == 0;
        block.resize(bits_);
        return good;
    }
    return false;
}

}  // namespace nr
}  // namespace dec
