// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/H264.h
//  Layer:  Library libtuiradio-dtv (public header)
//
//  What this file does
//  -------------------
//  An H.264 / AVC video decoder (ITU-T H.264) for the Baseline profile,
//  which is what ISDB-T one-seg (ABNT NBR 15602-1) and most mobile TV send:
//
//    Annex B byte stream (start codes, emulation prevention), SPS / PPS /
//    slice headers; CAVLC; I and P slices: I_4x4, I_16x16, I_PCM, P_16x16 /
//    16x8 / 8x16 / 8x8 / sub-partitions down to 4x4, P_Skip; intra
//    prediction (all modes, constrained intra), quarter-pel luma and
//    eighth-pel chroma motion compensation from several reference frames,
//    explicit weighted prediction; the 4x4 transforms and DC transforms;
//    the deblocking filter (offsets, per-slice disabling); picture order
//    count types 0, 1 and 2; reference marking (sliding window, MMCO 1-6),
//    reference-list modification; frame cropping.
//
//  Not decoded (refused cleanly, the picture concealed): CABAC, B / SP / SI
//  slices, interlace, slice groups (FMO), 8x8 transforms, 4:2:2 / 4:4:4 or
//  more than 8 bits.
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
//  were converted by a script into H264Tables.cpp.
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
