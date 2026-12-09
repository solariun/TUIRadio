// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Mtx.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  An MTX monitor (Kind::Mtx): every MTX frame heard, what its header says
//  (mode, sender), how many of its codewords decoded, the SNR, frequency
//  offset and clock error the receiver found, and what it carries: the link
//  report (who hears whom, at what SNR), the link frames (AX.25 frames read
//  as a monitor line, APRS included), or the on-air test pattern's ID line:
//
//      #include "decoders/Mtx.h"
//      dec::MtxDecoder m;
//      m.setProfile("ssb");                   // or nfm, wfm
//      m.process(usbAudio, n, 48000);         // the receiver's demodulated sound
//      std::string t; m.takeText(t);          // a line per frame and per link frame
//      std::vector<dec::MtxFrameInfo> f; m.takeFrames(f);
//
//  MTX is Gustavo Campos's multi-tone data modem (github.com/solariun/MTX,
//  MIT): FT8's Costas sync over 72-115 OFDM carriers, 14 modes from 8-FSK
//  to 1024-QAM with LDPC, profiles ssb (HF USB, 8 kHz), nfm (an FM radio's
//  audio, 8 kHz) and wfm (an FM radio's flat data port, 24 kHz).  The
//  physical layer, its streaming receiver and its link framing are MTX's own
//  code (external/MTX: src/mtx), linked as they are; this file adds the
//  listening station: the audio resampled to the profile's rate, the frames
//  out of mtx::StreamReceiver, and their payload read.
//
//  How it fits in
//  --------------
//  Implements dec::Decoder (Decoder.h).  Audio only: ssb wants USB, nfm and
//  wfm the FM demodulator's sound (input()).  Depends on libmtx (MIT,
//  external/MTX) and libtuiradio-dsp's resampler.
//
//  Contributing
//  ------------
//  Do not change MTX's code here: it is a submodule (fix it upstream).
//  Text from the air goes through safeText; counts kept are bounded.  Run
//  tests/test_mtx.cpp.
// ============================================================================
#ifndef TUIRADIO_DECODERS_MTX_H
#define TUIRADIO_DECODERS_MTX_H

#include "Decoder.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dec {

// The profiles by name, as MTX names them: "ssb", "nfm", "wfm".
std::vector<std::string> mtxProfiles();

// One frame heard.
struct MtxFrameInfo {
    MtxFrameInfo()
        : time(0), mode(-1), sender(0), codewords(0), codewordsOk(0), snrDb(0), offsetHz(0), clockPpm(0), linkFrames(0),
          reportFrom(0), test(false) {}
    double time;                 // when it began: seconds of input since reset(), or Unix after setTimestamp()
    int mode;                    // 0-13
    std::string modeName;        // "64QAM-5/6" ...
    int sender;                  // the header's sequence byte (the sender's id under ordered access)
    int codewords, codewordsOk;  // in the frame / whose CRC held
    double snrDb, offsetHz, clockPpm;
    unsigned linkFrames;         // link frames recovered from it
    unsigned reportFrom;         // the link report's sender id (0: none)
    bool test;                   // the on-air test pattern (its ID line in testId)
    std::string testId;          // "MTX TEST DE N0CALL ssb 64QAM-5/6 #9"
};

class MtxDecoder : public Decoder {
public:
    MtxDecoder();
    ~MtxDecoder();

    Kind kind() const { return Kind::Mtx; }
    void reset();  // forgets what was heard (settings kept)
    // The receiver's demodulated sound (USB for ssb, the FM radio's audio for
    // nfm / wfm), any rate from 8 kHz (wfm: from 16 kHz; 48 kHz best).
    void process(const float* audio, std::size_t n, double rate);
    // Its input (D48): ssb USB 3 kHz; nfm NFM 12.5 kHz; wfm NFM 25 kHz.
    InputSpec input(double dialHz) const;
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const;
    void setTimestamp(double unixSeconds);
    double clockErrorPpm() const;

    // --- settings (kept by reset(); a new profile starts the receiver again) ---
    // "ssb" (default), "nfm", "wfm"; false (nothing changed) for an unknown name.
    bool setProfile(const std::string& name);
    std::string profile() const;
    // Text: each link frame's bytes in hex too (default off).
    void setHexDump(bool on) { hex_ = on; }

    // --- results ---
    void takeFrames(std::vector<MtxFrameInfo>& out);
    unsigned frameCount() const { return frames_; }
    unsigned linkFrameCount() const { return linkFrames_; }

private:
    struct Impl;
    MtxDecoder(const MtxDecoder&);
    MtxDecoder& operator=(const MtxDecoder&);
    std::unique_ptr<Impl> impl_;
    bool hex_;
    unsigned frames_, linkFrames_;
};

}  // namespace dec

#endif
