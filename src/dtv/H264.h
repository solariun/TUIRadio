// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/H264.h
//  Layer:  Library libtuiradio-dtv (public header)
//
//  What this file does
//  -------------------
//  An H.264 / AVC video decoder (ITU-T H.264): Constrained Baseline (what
//  ISDB-T one-seg, ABNT NBR 15602-1, and mobile TV send), Main and High
//  (what most DATV and broadcast encoders send), progressive, 4:2:0, 8 bits:
//
//    Annex B byte stream (start codes, emulation prevention), SPS / PPS
//    (scaling matrices, VUI) / slice headers; CAVLC and CABAC; I, P and B
//    slices: I_4x4, I_8x8, I_16x16, I_PCM, every P and B partition down to
//    4x4, P_Skip, B_Skip / B_Direct (spatial and temporal direct); intra
//    prediction (all modes, the 8x8 reference filter, constrained intra),
//    quarter-pel luma and eighth-pel chroma motion compensation from
//    several reference frames in two lists, bi-prediction, explicit and
//    implicit weighted prediction; the 4x4 and 8x8 transforms, DC
//    transforms, scaling matrices (fall-back rules A and B); the deblocking
//    filter (offsets, per-slice disabling, 8x8 edges); picture order count
//    types 0, 1 and 2; reference marking (sliding window, MMCO 1-6, long-term
//    references), reference-list modification; frame cropping; output in
//    picture order (max_num_reorder_frames, else the DPB size).
//
//  Not decoded (refused cleanly, the reason in lastRefusal()): interlace
//  (field pictures, MBAFF), SP / SI slices, slice groups (FMO), data
//  partitioning, 4:2:2 / 4:4:4 or more than 8 bits, lossless.
//
//  Errors in the stream never crash it: a slice that goes wrong stops there,
//  and the macroblocks it did not reach are taken from the previous picture
//  (frozen patches, as a TV set shows them).
//
//  The output is bit-exact with the standard (the tests compare each
//  picture's MD5 with ffmpeg's).
//
//  Credits: written from ITU-T H.264; h264bsd (BSD license, Nokia / Hantro
//  and later contributors) was read as a reference, and its CAVLC tables
//  were converted by a script into H264Tables.cpp; the CABAC context
//  initialisation values (Tables 9-12 to 9-33) were taken by a script
//  (tools/h264-cabac-tables.py) from FFmpeg's h264_cabac.c (LGPL-2.1),
//  numbers only, into H264CabacTables.cpp.
// ============================================================================
#ifndef TUIRADIO_DTV_H264_H
#define TUIRADIO_DTV_H264_H

#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <vector>

namespace dtv {
namespace h264 {

// A decoded picture, cropped: Y width x height, U and V half that each way.
struct Picture {
    int width = 0, height = 0;
    std::vector<std::uint8_t> y, u, v;
    long long pts = -1;  // as given to decode() (90 kHz in a TS), -1 if none
    int poc = 0;
    bool idr = false;
    int concealedMbs = 0;  // macroblocks taken from an earlier picture
};

struct Stats {
    unsigned long long nals = 0, slices = 0, pictures = 0, refusedSlices = 0, errorSlices = 0, concealedMbs = 0;
};

class Decoder {
public:
    Decoder();
    ~Decoder();
    void reset();
    // Annex B bytes in any pieces; pts (if >= 0) belongs to the next picture
    // that starts in these bytes.
    void decode(const std::uint8_t* p, std::size_t n, long long pts = -1);
    // The end of the stream: decodes what is buffered and outputs it.
    void flush();
    // The next picture in output order.
    bool takePicture(Picture& out);
    const Stats& stats() const;
    // Why the last refused slice was refused ("" if none).
    const char* lastRefusal() const;

private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

// BT.601 (limited range) to packed RGB, width * height * 3 bytes.
void toRgb(const Picture& p, std::vector<std::uint8_t>& rgb);

}  // namespace h264
}  // namespace dtv

#endif
