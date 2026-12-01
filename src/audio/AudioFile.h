// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/audio/AudioFile.h
//  Layer:  Audio (reading recordings)
//
//  What this file does
//  -------------------
//  Reads a sound recording into float samples (-1..1), with our own
//  readers and no libraries:
//    WAV   PCM 8, 16, 24 and 32-bit integer, 32 and 64-bit float
//          (WAVE_FORMAT_EXTENSIBLE too);
//    FLAC  every stream the reference encoder writes: fixed and LPC
//          predictors, Rice-coded residuals (both parameter widths,
//          escapes), wasted bits, the four channel decorrelations, any
//          bit depth up to 32; frame CRC-8 and CRC-16 checked.
//  The format is told by the file's first bytes, not its name.
//
//  How it fits in
//  --------------
//  The VARA HF decoder reads recordings with it (and the lesson recording
//  its phrase list is learned from); anything else may too.  FLAC follows
//  the format's specification (RFC 9639).
//
//  Contributing
//  ------------
//  Files are untrusted: every length, count and order is checked against
//  the data present before it is used, and a recording is refused past
//  kMaxSamples (a header must never make us allocate gigabytes).
// ============================================================================
#ifndef TUIRADIO_AUDIO_AUDIOFILE_H
#define TUIRADIO_AUDIO_AUDIOFILE_H

#include <cstddef>
#include <string>
#include <vector>

namespace audio {

struct Recording {
    Recording() : rate(0), channels(0) {}
    int rate;                   // samples per second
    int channels;
    std::vector<float> samples; // interleaved, -1..1
    // One channel (0 = first) as its own vector.
    std::vector<float> channel(int c) const;
};

// The most samples (all channels) a recording may have: about 2 hours of
// 48 kHz stereo.
const std::size_t kMaxSamples = 700u * 1000u * 1000u;

// From a file or from bytes already read.  false + error when the data is
// not a WAV or FLAC recording this reads, or is damaged.
bool readAudioFile(const std::string& path, Recording& out, std::string& error);
bool readAudio(const std::vector<unsigned char>& bytes, Recording& out, std::string& error);
bool readWav(const std::vector<unsigned char>& bytes, Recording& out, std::string& error);
bool readFlac(const std::vector<unsigned char>& bytes, Recording& out, std::string& error);

}  // namespace audio

#endif
