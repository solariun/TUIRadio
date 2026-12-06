// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/Latm.h
//  Layer:  Library libtuiradio-dtv (public header)
//
//  What this file does
//  -------------------
//  The audio framing of digital TV, from a PES payload to AAC access units
//  that codec::AacDecoder takes:
//
//    LatmParser  LOAS / LATM (ISO/IEC 14496-3 1.7; stream type 0x11), what
//                ISDB-T one-seg and full-seg send: the AudioSyncStream
//                (0x2B7 sync, 13-bit length) around AudioMuxElements with
//                in-band StreamMuxConfig (audioMuxVersion 0 and 1).  It
//                gives the AudioSpecificConfig (for AacDecoder::init) and
//                the raw access units.  One program and one layer (all
//                broadcasts); several sub-frames per element.
//    AdtsSplitter  ADTS frames (stream type 0x0f), whole, for
//                AacDecoder::initAdts / decode.
//
//  Both take bytes in any pieces, find their sync again after damage, and
//  never read past what they were given.
// ============================================================================
#ifndef TUIRADIO_DTV_LATM_H
#define TUIRADIO_DTV_LATM_H

#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

namespace dtv {

struct AudioConfig {
    int objectType = 0;      // 2 AAC-LC (the core, with SBR / PS signalled below)
    int sampleRate = 0;      // the core's
    int channels = 0;        // channelConfiguration
    bool sbr = false, ps = false;  // signalled explicitly (implicit SBR shows once decoding)
    std::string describe() const;  // "AAC-LC 48 kHz stereo", "HE-AAC v2 24 kHz ..."
};

struct LatmStats {
    unsigned long long frames = 0, units = 0, syncLosses = 0, badFrames = 0, configs = 0;
};

class LatmParser {
public:
    void reset();
    // Forgets the bytes still waiting (a frame left incomplete by a PES cut
    // short), keeping the configuration: the next bytes start afresh.
    void dropPending();
    void feed(const std::uint8_t* p, std::size_t n);
    // The next access unit; false when there is none.
    bool takeUnit(std::vector<std::uint8_t>& au);
    // The AudioSpecificConfig in force (empty until the first StreamMuxConfig),
    // and a count that goes up whenever it changes.
    const std::vector<std::uint8_t>& config() const { return asc_; }
    const AudioConfig& audioConfig() const { return cfg_; }
    unsigned configGeneration() const { return generation_; }
    const LatmStats& stats() const { return stats_; }
    // The reason the last StreamMuxConfig was refused ("" if none was).
    const char* refusal() const { return refusal_; }

private:
    bool element(const std::uint8_t* p, std::size_t n);

    std::vector<std::uint8_t> buf_, asc_;
    std::deque<std::vector<std::uint8_t> > units_;
    AudioConfig cfg_;
    unsigned generation_ = 0;
    bool haveConfig_ = false, synced_ = false;
    int muxVersion_ = 0, numSubFrames_ = 0, frameLengthType_ = 0;
    bool otherData_ = false, crc_ = false;
    unsigned otherDataBits_ = 0;
    LatmStats stats_;
    const char* refusal_ = "";
};

class AdtsSplitter {
public:
    void reset() { buf_.clear(); }
    void feed(const std::uint8_t* p, std::size_t n);
    bool takeFrame(std::vector<std::uint8_t>& frame);

private:
    std::vector<std::uint8_t> buf_;
    std::deque<std::vector<std::uint8_t> > frames_;
};

// Parses an AudioSpecificConfig; its length in bits, or -1 if it is not
// one AacDecoder can take (program_config_element, error-resilient tools).
int parseAudioSpecificConfig(const std::uint8_t* p, std::size_t bits, std::size_t startBit, AudioConfig& out);

}  // namespace dtv

#endif
