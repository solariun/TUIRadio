// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/Hevc.h
//  Layer:  Library libtuiradio-dtv
//
//  What this file does
//  -------------------
//  An HEVC (ITU-T H.265) picture decoder for the Main and Main 10 profiles,
//  4:2:0, as DVB-T2 broadcasters send it (the Netherlands' NPO, for one):
//  tiles, wavefronts, dependent slice segments, scaling lists, AMP, PCM,
//  transquant bypass, weighted prediction, SAO, the deblocking filter, long-
//  term references.  No library: every part is written from the
//  Recommendation.  The interface is the H.264 decoder's (dtv::h264):
//
//      dtv::hevc::Decoder d;
//      d.decode(pesBytes, n, pts);       // Annex B, any pieces
//      dtv::hevc::Picture p;
//      while (d.takePicture(p)) { ... }  // output order, cropped
//
//  To keep up on a slow computer it can skip the pictures nothing else is
//  predicted from (setSkipNonReference) - often half of a broadcast - and
//  decode the tiles of a picture on several threads (setThreads).
//
//  Thread-safety: one Decoder per thread; the threads it starts for tiles
//  finish inside decode().
// ============================================================================
#ifndef TUIRADIO_DTV_HEVC_H
#define TUIRADIO_DTV_HEVC_H

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace dtv {
namespace hevc {

struct Picture {
    int width = 0, height = 0;  // shown size (the conformance window applied)
    int bitDepth = 8;           // of the samples (8 or 10)
    // width x height luma, ((width + 1) / 2) x ((height + 1) / 2) chroma
    std::vector<std::uint16_t> y, u, v;
    long long pts = -1;  // as given to decode() (90 kHz in a TS), -1 if none
    int poc = 0;
    bool irap = false;       // a random access point (IDR, CRA, BLA)
    int concealedCtbs = 0;   // coding tree blocks taken from an earlier picture
    bool bt709 = true;       // the colour matrix (else BT.601)
    bool fullRange = false;
};

struct Stats {
    unsigned long long nals = 0, slices = 0, pictures = 0, skippedPictures = 0, refusedSlices = 0, errorSlices = 0,
                       concealedCtbs = 0;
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
    // Skip the non-reference pictures of the highest temporal sub-layer
    // (nothing is predicted from them): fewer pictures, every one of them right.
    void setSkipNonReference(bool on);
    // Decode the tiles of a picture on up to n threads (1: no threads).
    void setThreads(int n);

private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

// 8-bit RGB (3 bytes per pixel) of a picture, outW x outH (0: the picture's
// own size; else scaled, nearest sample).
void toRgb(const Picture& p, std::vector<std::uint8_t>& rgb, int outW = 0, int outH = 0);

}  // namespace hevc
}  // namespace dtv

#endif
